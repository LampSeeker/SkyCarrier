#include "Carrier.h"
#include "BayLayout.h"

#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Drone.h"
#include "Effects.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "CollisionQueryParams.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include <sstream>
#include "Missile.h"
#include "Wreck.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	// Dimensions come from Art/build_models.py: rotor position and radius, cm.
	struct FEngine { FVector Rotor; double Radius; };
	const FEngine Engines[] = {
		{ FVector(-5800, 4725, 2300), 3800 },
		{ FVector(-7050, 18450, 2500), 3350 },
		{ FVector(-7850, 33200, 4000), 2850 },
		{ FVector(-8600, 48050, 6500), 2900 },
	};
	/** The flight model numbers its engines from the left tip to the right one. */
	int32 EngineOf(int32 Prop) { return Prop / 2 % 2 ? 4 + Prop / 4 : 3 - Prop / 4; }
	constexpr double Cuts[] = { 11500, 25800, 40500 }; // where the wing breaks, as in Art/build_wreck.py
	/** The middle of the wing's chord, cm. */
	FVector OnWing(double Y) { return FVector(1300 - FMath::Abs(Y) * 0.13, Y, Y * Y * 2.5e-6); }
}

void FCarrierDefense::ToggleShield()
{
	// Needs a quarter charge to start, so an empty shield cannot flicker on.
	bShield = !bShield && Energy >= 25;
}

bool FCarrierDefense::Hit(float Damage)
{
	if (bShield)
	{
		Energy = FMath::Max(0.f, Energy - Damage);
		bShield = Energy > 0;
		return true;
	}
	Hull = FMath::Max(0.f, Hull - Damage);
	return false;
}

void FCarrierDefense::Tick(float DeltaSeconds)
{
	Energy = FMath::Clamp(Energy + DeltaSeconds * (bShield ? -3.f : 5.f), 0.f, 100.f);
	bShield &= Energy > 0;
}

ACarrier::ACarrier()
{
	PrimaryActorTick.bCanEverTick = true;
	static ConstructorHelpers::FObjectFinder<UStaticMesh> HullMesh(TEXT("/Game/Models/Carrier"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> PropMesh(TEXT("/Game/Models/Propeller"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> DroneMesh(TEXT("/Game/Models/DroneFolded"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> ShieldMesh(TEXT("/Game/Models/Shield"));

	RootComponent = Hull = CreateDefaultSubobject<UStaticMeshComponent>("Hull");
	Hull->SetStaticMesh(HullMesh.Object);
	Hull->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	// The pieces it breaks into, left tip first, and a loose plate. Hidden while the ship is whole.
	const auto AddPiece = [this](const FString& Name)
	{
		UStaticMeshComponent* Piece = CreateDefaultSubobject<UStaticMeshComponent>(*Name);
		Piece->SetupAttachment(Hull);
		Piece->SetStaticMesh(ConstructorHelpers::FObjectFinder<UStaticMesh>(*(TEXT("/Game/Models/") + Name)).Object);
		Piece->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Piece->SetVisibility(false);
		return Piece;
	};
	for (int32 I = 0; I < 7; ++I) { Sections.Add(AddPiece(FString::Printf(TEXT("Wreck%d"), I))); }
	Plate = AddPiece(TEXT("Plate"));

	Docked = CreateDefaultSubobject<UInstancedStaticMeshComponent>("Docked");
	Docked->SetupAttachment(Hull);
	Docked->SetStaticMesh(DroneMesh.Object);
	Docked->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	Shield = CreateDefaultSubobject<UStaticMeshComponent>("Shield");
	Shield->SetupAttachment(Hull);
	Shield->SetStaticMesh(ShieldMesh.Object);
	Shield->SetRelativeLocation(Centimetres(flight::Ship::EnvelopeCentre));
	Shield->SetRelativeScale3D(Centimetres(flight::Ship::Envelope) / 100); // the mesh has a 1 m radius
	Shield->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Shield->SetCastShadow(false);
	Shield->SetVisibility(false);

	static ConstructorHelpers::FObjectFinder<UStaticMesh> BeamMesh(TEXT("/Engine/BasicShapes/Cylinder"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Glow(TEXT("/Game/Effects/M_Tracer"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> Blast(TEXT("/Game/Effects/NS_Blast"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> Hit(TEXT("/Game/Effects/NS_Hit"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> Burn(TEXT("/Game/Effects/NS_Burn"));
	BlastEffect = Blast.Object;
	HitEffect = Hit.Object;
	BurnEffect = Burn.Object;
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Hostile(TEXT("/Game/Materials/MI_Hostile"));
	HostileMaterial = Hostile.Object;
	GunBeam = CreateDefaultSubobject<UStaticMeshComponent>("GunBeam");
	GunBeam->SetupAttachment(Hull);
	GunBeam->SetStaticMesh(BeamMesh.Object);
	GunBeam->SetMaterial(0, Glow.Object);
	GunBeam->SetUsingAbsoluteLocation(true);
	GunBeam->SetUsingAbsoluteRotation(true);
	GunBeam->SetUsingAbsoluteScale(true);
	GunBeam->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	GunBeam->SetCastShadow(false);
	GunBeam->SetVisibility(false);
	for (int32 I = 0; I < 2; ++I)
	{
		Tracers[I] = CreateDefaultSubobject<UInstancedStaticMeshComponent>(I ? "HostileTracers" : "Tracers");
		Tracers[I]->SetupAttachment(Hull);
		Tracers[I]->SetStaticMesh(BeamMesh.Object);
		Tracers[I]->SetMaterial(0, Glow.Object);
		Tracers[I]->SetUsingAbsoluteLocation(true);
		Tracers[I]->SetUsingAbsoluteRotation(true);
		Tracers[I]->SetUsingAbsoluteScale(true);
		Tracers[I]->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Tracers[I]->SetCastShadow(false);
	}

	// Contra-rotating pairs: the smaller rear rotor is a mirrored copy.
	for (int32 I = 0; I < 16; ++I)
	{
		const FEngine& Engine = Engines[I / 4];
		const bool bRear = I % 2 == 1;
		const double Radius = Engine.Radius / 100 * (bRear ? 0.8 : 1);
		UStaticMeshComponent* Prop = CreateDefaultSubobject<UStaticMeshComponent>(*FString::Printf(TEXT("Prop%d"), I));
		Prop->SetupAttachment(Hull);
		Prop->SetStaticMesh(PropMesh.Object);
		Prop->SetRelativeLocation(Engine.Rotor * FVector(1, I / 2 % 2 ? 1 : -1, 1) - FVector(bRear ? 700 : 300, 0, 0));
		Prop->SetRelativeScale3D(FVector(Radius, bRear ? -Radius : Radius, Radius));
		Prop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Props.Add(Prop);
	}

	Boom = CreateDefaultSubobject<USpringArmComponent>("Boom");
	Boom->SetupAttachment(Hull);
	Boom->TargetArmLength = 95000;
	Boom->bDoCollisionTest = false;
	Boom->bUsePawnControlRotation = true;
	Camera = CreateDefaultSubobject<UCameraComponent>("Camera");
	Camera->SetupAttachment(Boom);
	Camera->SetFieldOfView(75);
}

void ACarrier::BeginPlay()
{
	Super::BeginPlay();
	for (TActorIterator<AStaticMeshActor> It(GetWorld()); It && !Foe; ++It)
	{
		if (It->ActorHasTag("Sea"))
		{
			Sea = *It;
		}
	}
	const FVector Start = GetActorLocation() / 100;
	Flight = MakeUnique<flight::FlightModel>(flight::Vec{ Start.X, Start.Y, Start.Z }, FMath::DegreesToRadians(GetActorRotation().Yaw), 150);
	for (int32 I = 0; I < Stock; ++I)
	{
		Docked->AddInstance(BaySlot(I));
	}
	Shield->CreateDynamicMaterialInstance(0);
	GunBeam->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", FLinearColor(30, 20, 9));
	if (Foe)
	{
		Flight->wind = Foe->Flight->wind;
		// The same ship in the enemy's livery: charcoal, with the wing edges and markings in red.
		const TPair<const TCHAR*, FLinearColor> Livery[] = { { TEXT("Hull"), FLinearColor(0.05f, 0.052f, 0.058f) }, { TEXT("Beige"), FLinearColor(0.028f, 0.029f, 0.033f) },
			{ TEXT("Edge"), FLinearColor(0.32f, 0.012f, 0.008f) }, { TEXT("Yellow"), FLinearColor(0.45f, 0.015f, 0.01f) }, { TEXT("Light"), FLinearColor(1, 0.05f, 0.02f) } };
		for (const auto& [Slot, Paint] : Livery)
		{
			TArray<UStaticMeshComponent*> Painted = { Hull };
			Painted.Append(Sections);
			for (UStaticMeshComponent* Part : Painted)
			{
				const int32 Index = Part->GetMaterialIndex(Slot);
				if (Index != INDEX_NONE) { Part->CreateDynamicMaterialInstance(Index)->SetVectorParameterValue("Color", Paint); }
			}
		}
		Docked->SetMaterial(0, HostileMaterial);
		return;
	}
	Battle = MakeUnique<flight::Battle>(FMath::Rand());
	if (FParse::Param(FCommandLine::Get(), TEXT("LearnedCommander"))) { Battle->commander.policy = flight::Commander::Learned; }
	if (FParse::Param(FCommandLine::Get(), TEXT("RobustStack"))) { Battle->useRobustStack(); }
	else if (FParse::Param(FCommandLine::Get(), TEXT("ScratchStack"))) { Battle->useScratchStack(); }
	else if (FParse::Param(FCommandLine::Get(), TEXT("PaceStack"))) { Battle->usePaceStack(); }
	else if (FParse::Param(FCommandLine::Get(), TEXT("JointStack")))
	{
		const bool bDuel = FParse::Param(FCommandLine::Get(), TEXT("Duel"));
		const bool bPreview = FParse::Param(FCommandLine::Get(), TEXT("Hierarchy"));
		if ((bDuel || bPreview) &&
			!FParse::Param(FCommandLine::Get(), TEXT("InterceptLab")) &&
			!FParse::Param(FCommandLine::Get(), TEXT("LegacyJoint")))
		{
			const bool bSilent = FParse::Param(FCommandLine::Get(), TEXT("NoPeerMessages"));
			FString File;
			const bool bExplicit = FParse::Value(FCommandLine::Get(), TEXT("FleetModel="), File);
			if (!bExplicit) { File = FPaths::ProjectSavedDir() / (bDuel ? TEXT("Hierarchy/fleet.txt") : TEXT("Hierarchy/defense/fleet.txt")); }
			if (!bExplicit && bPreview && !FPaths::FileExists(File))
			{
				File = FPaths::ProjectIntermediateDir() / (bDuel ? TEXT("TrainingHierarchy/run/fleet.txt") : TEXT("TrainingHierarchy/defense/fleet.txt"));
			}
			if (bExplicit || FPaths::FileExists(File))
			{
				FString Contents;
				flight::FleetModel Model;
				const bool bLoaded = FFileHelper::LoadFileToString(Contents, *File);
				std::istringstream Input{TCHAR_TO_UTF8(*Contents)};
				if (bLoaded && Model.read(Input)) { Battle->useHierarchy(&Model, bSilent); }
				else
				{
					UE_LOG(LogTemp, Warning, TEXT("Invalid hierarchy checkpoint %s. Using built-in hierarchy initialization."), *File);
					Battle->useHierarchy(nullptr, bSilent);
				}
			}
			else if (bPreview) { Battle->useHierarchy(nullptr, bSilent); }
			else { Battle->useFleet(bSilent); }
			bAutoHelm = Battle->hierarchy && !FParse::Param(FCommandLine::Get(), TEXT("ManualHelm"));
			if (Battle->hierarchy)
			{
				Battle->safety.rigid = !FParse::Param(FCommandLine::Get(), TEXT("LegacyFlight"));
				int32 Scenario = 41, Delay = 0;
				float Loss = 0.f;
				if (FParse::Value(FCommandLine::Get(), TEXT("FlightSeed="), Scenario))
				{
					Battle->safety.weather(static_cast<unsigned>(Scenario), 1.);
					Flight->wind = Battle->safety.wind;
				}
				FParse::Value(FCommandLine::Get(), TEXT("PeerDelay="), Delay);
				FParse::Value(FCommandLine::Get(), TEXT("PeerLoss="), Loss);
				auto& Link = Battle->team.link;
				Link.channel.seed(static_cast<unsigned>(Scenario) ^ 0xb33fu);
				Link.delayTicks = FMath::Clamp(Delay, 0, 12);
				Link.loss = FMath::IsFinite(Loss) ? FMath::Clamp(Loss, 0.f, 1.f) : 0.f;
				if (!FParse::Param(FCommandLine::Get(), TEXT("NoEarth")) &&
					!FParse::Param(FCommandLine::Get(), TEXT("NoTerrainSafety")))
				{
					Battle->safety.ground = [this](flight::Vec At)
					{
						const FIntPoint Cell(FMath::RoundToInt(At.x / 160.), FMath::RoundToInt(At.y / 160.));
						const FVector2D* Data = TerrainCells.Find(Cell);
						return Data ? Data->X : 0.;
					};
				}
			}
		}
		else { Battle->useJointStack(); }
	}
	else if (FParse::Param(FCommandLine::Get(), TEXT("LearnedStack"))) { Battle->useLearnedStack(); }
	if (FParse::Param(FCommandLine::Get(), TEXT("RulePilot"))) { Battle->pilot = {}; } // the stack's tactics without its motor network
	bInterceptLab = FParse::Param(FCommandLine::Get(), TEXT("InterceptLab"));
	if (bInterceptLab)
	{
		Battle->missileDefense = flight::MissileDefense::Shared;
		LaunchDrones();
	}
	else if (FParse::Param(FCommandLine::Get(), TEXT("Duel"))) { MeetRival(); }
	Tracers[0]->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", FLinearColor(9, 17, 34));
	Tracers[1]->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", FLinearColor(38, 13, 3));
	int32 First = 1;
	FParse::Value(FCommandLine::Get(), TEXT("Wave="), First); // -Wave=12 starts at the twelfth
	Wave = FMath::Clamp(First, 1, 1000) - 1;
	if (Battle->hierarchy && !Rival)
	{
		bAutoLaunch = !FParse::Param(FCommandLine::Get(), TEXT("ManualLaunch"));
		StartWave();
	}
}

void ACarrier::MeetRival()
{
	bAutoLaunch = !FParse::Param(FCommandLine::Get(), TEXT("ManualLaunch"));
	const FRotator Heading(0, GetActorRotation().Yaw, 0);
	const FTransform Where(Heading + FRotator(0, 90, 0), GetActorLocation() + Heading.RotateVector(FVector(flight::Captain::Start * 100, 0, 20000)));
	Rival = GetWorld()->SpawnActorDeferred<ACarrier>(GetClass(), Where);
	Rival->Foe = this;
	Rival->FinishSpawning(Where);
	AddTickPrerequisiteActor(Rival);
	Battle->startDuel(Rival->AsShip());
}

flight::Ship ACarrier::AsShip() const
{
	const FQuat Q = GetActorQuat();
	return { Metres(GetActorLocation()), Metres(Velocity), { Q.X, Q.Y, Q.Z, Q.W }, Defense.bShield, Defense.Hull > 0,
		Flight ? Flight->rates : flight::Vec{} };
}

void ACarrier::Sail(float DeltaSeconds)
{
	const bool bFights = Defense.Hull > 0 && !Foe->Outcome;
	Steer = FVector2D(flight::Captain::steer(AsShip(), Foe->AsShip()), 0);
	Throttle = float(flight::Captain::Throttle);
	Pending = bFights ? Pending + Captain.launch(DeltaSeconds, Foe->Battle->count(true) + Pending, Stock - Pending) : 0;
}

void ACarrier::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	Steer = FVector2D::ZeroVector;
	ReadInput(DeltaSeconds);
	if (Foe) { Sail(DeltaSeconds); }
	else if (Rival || Battle->hierarchy)
	{
		const bool bActive = !Outcome && Defense.Hull > 0 && (!Rival || Rival->Defense.Hull > 0);
		if (Battle->hierarchy && bActive)
		{
			Battle->ship = AsShip();
			if (Rival) { Battle->rival = Rival->AsShip(); }
			const double Helm = Rival ? flight::Captain::steer(Battle->ship, Battle->rival) : 0.;
			Battle->navigate(DeltaSeconds, Stock, Pending, Defense.Hull, Helm);
			if (bAutoHelm)
			{
				const auto& Policy = *Battle->hierarchy;
				Steer = FVector2D(Policy.bank, Policy.climb);
				Throttle = float(Policy.power);
			}
		}
		if (!bActive || bRecall)
		{
			Pending = 0;
		}
		else if (bAutoLaunch)
		{
			Pending += Battle->team.link.enabled
				? Battle->dispatch(DeltaSeconds, Stock, Pending, Defense.Hull)
				: Captain.launch(DeltaSeconds, Battle->count(false) + Pending, Stock - Pending);
		}
	}
	Fly(DeltaSeconds);
	Defense.Tick(DeltaSeconds);
	if (Sea)
	{
		// The sea is a flat disc under the ship whose rim sits on the round planet's horizon at this altitude.
		const FVector Here = GetActorLocation();
		const double Radius = FMath::Sqrt(FMath::Max(Here.Z, 10000.) * 6.36e8 / 2);
		Sea->SetActorLocation(FVector(Here.X, Here.Y, 0));
		Sea->SetActorScale3D(FVector(Radius / 50, Radius / 50, 0.01));
	}

	Flash = FMath::Max(0.f, Flash - DeltaSeconds * 2);
	Shield->SetVisibility(Defense.bShield);
	if (UMaterialInstanceDynamic* Material = Cast<UMaterialInstanceDynamic>(Shield->GetMaterial(0)))
	{
		Material->SetScalarParameterValue("Hit", Flash);
	}

	for (int32 I = 0; I < Props.Num(); ++I)
	{
		const int32 Engine = EngineOf(I);
		PropAngle[I] = FMath::Fmod(PropAngle[I] + DeltaSeconds * (20 + 330 * Flight->enginePower(Engine)), 360.f);
		Props[I]->SetRelativeRotation(FRotator(0, 0, I % 2 ? PropAngle[I] : -PropAngle[I]));
	}

	ShowDamage(DeltaSeconds);
	GunTime -= DeltaSeconds;
	if (GunTime < 0)
	{
		GunBeam->SetVisibility(false);
	}
	ReleaseTimer -= DeltaSeconds;
	if (Pending > 0 && ReleaseTimer <= 0)
	{
		ReleaseOne();
	}
	if (!Foe) { Fight(DeltaSeconds); }
}

void ACarrier::UpdateTerrain()
{
	TRACE_CPUPROFILER_EVENT_SCOPE(SkyCarrier_Terrain);
	// Bound game-thread work. MPC reads this snapshot and never performs a trace.
	if (!Battle->safety.ground || Drones.IsEmpty()) { return; }
	const double Time = GetWorld()->GetTimeSeconds();
	if (TerrainCells.Num() > 8192)
	{
		for (auto It = TerrainCells.CreateIterator(); It; ++It) { if (It.Value().Y < Time) { It.RemoveCurrent(); } }
	}
	TArray<int32, TInlineAllocator<96>> Keys;
	for (const auto& Pair : Drones) { Keys.Add(Pair.Key); }
	int32 Budget = 10;
	FCollisionQueryParams Params;
	Params.bTraceComplex = true;
	Params.AddIgnoredActor(this);
	if (Rival) { Params.AddIgnoredActor(Rival.Get()); }
	for (int32 I = 0; I < Keys.Num() && Budget > 0; ++I)
	{
		TerrainCursor %= Keys.Num();
		const flight::Body* Air = Battle->body(Keys[TerrainCursor++]);
		if (!Air) { continue; }
		for (int32 K = 0; K <= 4 && Budget > 0; ++K)
		{
			const auto Probe = Air->at + Air->velocity * (.5 * K);
			const FIntPoint Cell(FMath::RoundToInt(Probe.x / 160.), FMath::RoundToInt(Probe.y / 160.));
			const FVector2D* Old = TerrainCells.Find(Cell);
			if (Old && Old->Y > Time) { continue; }
			--Budget;
			FHitResult Hit;
			const FVector Top(Cell.X * 16000., Cell.Y * 16000., 1400000.);
			const bool bHit = GetWorld()->LineTraceSingleByObjectType(Hit, Top, FVector(Top.X,Top.Y,-100000.),
				FCollisionObjectQueryParams(ECC_WorldStatic), Params);
			const double Height = bHit ? Hit.ImpactPoint.Z / 100. : Old ? Old->X : 0.;
			TerrainCells.Add(Cell, FVector2D(Height, Time + (bHit ? 12. : 1.)));
		}
	}
}

void ACarrier::Fight(float DeltaSeconds)
{
	Battle->ship = AsShip();
	if (Rival) { Battle->rival = Rival->AsShip(); }
	if (Battle->hierarchy) { UpdateTerrain(); }
	Battle->advance(DeltaSeconds);

	for (const flight::Event& Event : Battle->events)
	{
		const TObjectPtr<ADrone>* Drone = Drones.Find(Event.id);
		ACarrier* Side = Event.hostile ? Rival.Get() : this;
		switch (Event.kind)
		{
		case flight::Event::ShipHit:
			Side->TakeHit(Event.damage);
			if (Event.id < 0 && !Side->Defense.bShield) { Effects::Burst(this, HitEffect, Centimetres(Event.to), 1, Side->Velocity); } // a gun round. Missiles and drones bring their own
			break;
		case flight::Event::Defended:
			ShowGun(Centimetres(Event.to));
			break;
		case flight::Event::Fired:
			ShowMissile(Event.id);
			break;
		case flight::Event::Landed:
			if (Side->Stock < MaxStock) { Side->Docked->AddInstance(BaySlot(Side->Stock++)); }
			if (Drone) { (*Drone)->Destroy(); }
			break;
		}
	}
	ShowRounds();
	if (Rival && !Outcome) { Outcome = Defense.Hull <= 0 ? -1 : Rival->Defense.Hull <= 0 ? 1 : 0; }
	for (auto It = Drones.CreateIterator(); It; ++It)
	{
		if (!Battle->drone(It.Key())) { It.RemoveCurrent(); }
	}
}

void ACarrier::ShowMissile(int32 Id)
{
	if (const flight::Body* Body = Battle->body(Id))
	{
		if (AMissile* Missile = GetWorld()->SpawnActor<AMissile>(Centimetres(Body->at), Centimetres(Body->velocity).Rotation())) { Missile->Init(this, Id); }
	}
}

void ACarrier::ShowRounds()
{
	TArray<FTransform> Streaks[2];
	for (const flight::Round& Round : Battle->rounds)
	{
		// Long and thick beyond reason, or nothing would be seen of it from here.
		Streaks[Round.hostile].Emplace(FRotationMatrix::MakeFromZ(Centimetres(Round.velocity)).ToQuat(), Centimetres(Round.at), FVector(1.1, 1.1, 32));
	}
	for (int32 I = 0; I < 2; ++I)
	{
		Tracers[I]->ClearInstances();
		Tracers[I]->AddInstances(Streaks[I], false, true);
	}
}

void ACarrier::ShowGun(const FVector& End)
{
	// Fires from the nacelle closest to the missile.
	FVector Start = GetActorLocation();
	double Closest = TNumericLimits<double>::Max();
	for (int32 I = 0; I < 8; ++I)
	{
		const FVector Gun = GetActorTransform().TransformPosition(Engines[I / 2].Rotor * FVector(0, I % 2 ? 1 : -1, 1));
		if (FVector::DistSquared(Gun, End) < Closest)
		{
			Closest = FVector::DistSquared(Gun, End);
			Start = Gun;
		}
	}
	GunBeam->SetWorldLocationAndRotation((Start + End) / 2, FRotationMatrix::MakeFromZ(End - Start).ToQuat());
	GunBeam->SetWorldScale3D(FVector(1.5, 1.5, FVector::Dist(Start, End) / 100));
	GunBeam->SetVisibility(true);
	GunTime = 0.12f;
}

int32 ACarrier::SectionAt(double Y)
{
	int32 Out = 0;
	for (const double Cut : Cuts) { Out += FMath::Abs(Y) > Cut; }
	return Y < 0 ? 3 - Out : 3 + Out;
}

void ACarrier::BreakOff(int32 Section)
{
	if (bTorn[Section]) { return; }
	bTorn[Section] = true;
	if (Hull->GetStaticMesh() && Hull->IsVisible())
	{
		// From now on the ship is the sum of its pieces.
		Hull->SetVisibility(false);
		for (UStaticMeshComponent* Piece : Sections) { Piece->SetVisibility(true); }
	}
	const FTransform Place = GetActorTransform();
	const double Side = FMath::Sign(Section - 3.);
	const FVector Out = Place.GetUnitAxis(EAxis::Y) * Side;
	// The tips are carried up and over by the air, the heavy middle only drops its nose.
	const flight::Vec& Rates = Flight->rates;
	const FVector Spin = Place.TransformVectorNoScale(FVector(Rates.x, Rates.y, Rates.z)) + (Section == 3 ? Place.GetUnitAxis(EAxis::Y) * 0.09 : Place.GetUnitAxis(EAxis::X) * -Side * FMath::FRandRange(0.12, 0.3) + FMath::VRand() * 0.08);
	AWreck* Wreck = AWreck::BreakOff(Sections[Section], Velocity * 0.95 + Out * 1500, Spin, 0.09f, BlastEffect);
	const auto Hang = [Wreck](USceneComponent* What) { if (What) { What->AttachToComponent(Wreck->Body, FAttachmentTransformRules::KeepWorldTransform); } };
	for (int32 I = 0; I < flight::FlightModel::Engines; ++I)
	{
		if ((I < 4 ? I : I - 1) == Section) { Hang(Fires[I]); }
	}
	for (UNiagaraComponent* Stump : Stumps)
	{
		if (Stump->GetAttachParent() == Hull && SectionAt(Stump->GetRelativeLocation().Y) == Section) { Hang(Stump); }
	}
	for (int32 I = 0; I < Docked->GetInstanceCount(); ++I)
	{
		// Shrunk to nothing, not removed: an instance's index is its place in the bays.
		const FVector Bay = BaySlot(I).GetLocation();
		if (SectionAt(Bay.Y) == Section) { Docked->UpdateInstanceTransform(I, FTransform(FQuat::Identity, Bay, FVector::ZeroVector), false, true); }
	}
	for (int32 I = 0; I < Props.Num(); ++I)
	{
		const int32 Engine = EngineOf(I);
		if ((Engine < 4 ? Engine : Engine - 1) == Section) { Hang(Props[I]); }
	}
	if (Section == 3)
	{
		Core = Wreck; // the ship is where its middle is
		Docked->SetVisibility(false);
		Shield->SetVisibility(false);
		return;
	}
	const double Cut = Cuts[FMath::Abs(Section - 3) - 1];
	Flight->tearOff(int(Side), Cut / 100);
	const FVector Edge = OnWing(Side * (Cut - 300)); // on the part that stays
	for (const double Along : { -2500., 2500. })
	{
		Effects::Burst(this, BlastEffect, Place.TransformPosition(Edge + FVector(Along, 0, 0)), FMath::FRandRange(0.8f, 1.2f), Velocity * 0.9);
	}
	for (int32 I = 0; I < 14; ++I)
	{
		Plate->SetWorldTransform(FTransform(FMath::VRand().Rotation(), Place.TransformPosition(Edge + FVector(FMath::FRandRange(-6000., 6000.), 0, FMath::FRandRange(-800., 800.))), FVector(FMath::FRandRange(0.6, 2.2))));
		AWreck::BreakOff(Plate, Velocity * 0.8 + FMath::VRand() * FMath::FRandRange(2000., 7000.), FMath::VRand() * FMath::FRandRange(2., 7.), 0.35f, nullptr);
	}
	UNiagaraComponent* Stump = UNiagaraFunctionLibrary::SpawnSystemAttached(BurnEffect, Hull, NAME_None, Edge, FRotator::ZeroRotator, EAttachLocation::KeepRelativeOffset, false);
	if (Stump)
	{
		Stump->SetVariableFloat("User.Scale", 1.2f);
		Stumps.Add(Stump);
	}
}

void ACarrier::ShowDamage(float DeltaSeconds)
{
	// Smoke starts with the speed of what is burning, which need not be the ship any more.
	const auto Drift = [this](UNiagaraComponent* Fire)
	{
		const USceneComponent* On = Fire->GetAttachParent();
		if (!On) { Fire->Deactivate(); return; } // the wreck it hung on is down
		const AWreck* Wreck = Cast<AWreck>(On->GetOwner());
		Fire->SetVariableVec3("User.Drift", Wreck ? Wreck->Velocity : Velocity);
	};
	const auto Engine = [](int32 I) { return Engines[I < 4 ? 3 - I : I - 4].Rotor * FVector(1, I < 4 ? -1 : 1, 1) + FVector(1500, 0, 0); }; // numbered like the flight model's
	for (int32 I = 0; I < flight::FlightModel::Engines; ++I)
	{
		if (!Flight->engineRunning[I] && !Fires[I])
		{
			Effects::Burst(this, BlastEffect, GetActorTransform().TransformPosition(Engine(I)), 0.8f, Velocity * 0.9);
			Fires[I] = UNiagaraFunctionLibrary::SpawnSystemAttached(BurnEffect, Hull, NAME_None, Engine(I), FRotator::ZeroRotator, EAttachLocation::KeepRelativeOffset, false);
			for (int32 P = 0; P < Props.Num(); ++P)
			{
				if (EngineOf(P) != I) { continue; }
				// Still turning, thrown back and off to one side.
				const FVector Axis = Props[P]->GetForwardVector();
				AWreck::BreakOff(Props[P], Velocity * 0.85 + Axis * -2500 + FMath::VRand() * 1800 + FVector(0, 0, P % 2 ? 2200 : 900), Axis * (P % 2 ? 5 : -5) + FMath::VRand() * 0.7, 0.1f, nullptr);
			}
		}
		if (Fires[I]) { Drift(Fires[I]); }
	}
	for (UNiagaraComponent* Stump : Stumps) { Drift(Stump); }
	if (Defense.Hull < 50) { BreakOff(6); }
	if (Defense.Hull < 30) { BreakOff(0); }
	if (Defense.Hull > 0) { return; }
	Pending = 0;
	LostTime += DeltaSeconds;
	NextBlast -= DeltaSeconds;
	// One wing goes, then the other, both from the tip inwards. What is left noses over and breaks last.
	const TPair<float, int32> Order[] = { { 0.7f, 5 }, { 1.8f, 4 }, { 3.4f, 1 }, { 4.4f, 2 }, { 8.f, 3 } };
	for (const auto& [When, Section] : Order)
	{
		if (LostTime > When) { BreakOff(Section); }
	}
	if (NextBlast < 0 && !bTorn[3])
	{
		const double Y = FMath::FRandRange(-40000., 40000.);
		if (bTorn[SectionAt(Y)]) { return; } // nothing there to blow up, another place next frame
		Effects::Burst(this, BlastEffect, GetActorTransform().TransformPosition(OnWing(Y) + FVector(FMath::FRandRange(-2500., 2500.), 0, 600)), FMath::FRandRange(0.6f, 1.3f), Velocity * 0.9);
		NextBlast = FMath::FRandRange(0.35f, 0.9f);
	}
}

void ACarrier::OrderWings(flight::Mission Mission)
{
	if (Mission == flight::Mission::Strike && !Rival) { return; } // no ship to go for
	int32 Focus = -1;
	const APlayerController* PC = Cast<APlayerController>(Controller);
	if (Mission == flight::Mission::Intercept && PC)
	{
		FVector Eye;
		FRotator View;
		PC->GetPlayerViewPoint(Eye, View);
		double Best = -2;
		for (const flight::Threat& Threat : Battle->commander.threats)
		{
			const double Facing = (Centimetres(Threat.at) - Eye).GetSafeNormal() | View.Vector();
			if (Facing > Best)
			{
				Best = Facing;
				Focus = *Threat.contacts.begin();
			}
		}
		if (Focus < 0) { return; } // nobody to intercept
	}
	for (int32 I = 0; I < Wings; ++I)
	{
		if (Selected < 0 || Selected == I) { Battle->order(I, Mission, Focus); }
	}
	if (Mission != flight::Mission::Return || Selected < 0) { bRecall = Mission == flight::Mission::Return; }
}

void ACarrier::Recall(bool bHome)
{
	bRecall = bHome;
	for (int32 I = 0; I < Wings; ++I) { Battle->order(I, bHome ? flight::Mission::Return : flight::Mission::Auto); }
}

void ACarrier::ReadInput(float DeltaSeconds)
{
	APlayerController* PC = Cast<APlayerController>(Controller);
	if (!PC)
	{
		return;
	}
	if ((Defense.Hull <= 0 || Outcome) && PC->WasInputKeyJustPressed(EKeys::Enter))
	{
		UGameplayStatics::OpenLevel(this, *UGameplayStatics::GetCurrentLevelName(this));
		return;
	}
	if (Defense.Hull <= 0) { return; }
	const auto Axis = [PC](const FKey& Plus, const FKey& Minus) { return float(PC->IsInputKeyDown(Plus)) - float(PC->IsInputKeyDown(Minus)); };
	Steer = FVector2D(Axis(EKeys::D, EKeys::A), Axis(EKeys::E, EKeys::Q));
	if (Battle && Battle->hierarchy)
	{
		if (PC->WasInputKeyJustPressed(EKeys::H)) { bAutoHelm = !bAutoHelm; }
		if (!Steer.IsNearlyZero() || PC->IsInputKeyDown(EKeys::W) || PC->IsInputKeyDown(EKeys::S)) { bAutoHelm = false; }
	}
	Throttle = FMath::Clamp(Throttle + Axis(EKeys::W, EKeys::S) * DeltaSeconds * 0.35f, 0.f, 1.f);

	if (PC->WasInputKeyJustPressed(EKeys::SpaceBar)) { LaunchDrones(); }
	if (PC->WasInputKeyJustPressed(EKeys::R)) { Recall(!bRecall); }
	const FKey Numbers[Wings] = { EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven, EKeys::Eight, EKeys::Nine, EKeys::Zero };
	for (int32 I = 0; I < Wings; ++I)
	{
		if (PC->WasInputKeyJustPressed(Numbers[I])) { Selected = Selected == I ? -1 : I; }
	}
	if (PC->WasInputKeyJustPressed(EKeys::Z)) { OrderWings(flight::Mission::Intercept); }
	if (PC->WasInputKeyJustPressed(EKeys::X)) { OrderWings(flight::Mission::Escort); }
	if (PC->WasInputKeyJustPressed(EKeys::C)) { OrderWings(flight::Mission::Return); }
	if (PC->WasInputKeyJustPressed(EKeys::V)) { OrderWings(flight::Mission::Auto); }
	if (PC->WasInputKeyJustPressed(EKeys::F)) { OrderWings(flight::Mission::Strike); }
	if (PC->WasInputKeyJustPressed(EKeys::T)) { bInterceptLab ? StartSalvo() : StartWave(); }
	if (bInterceptLab && PC->WasInputKeyJustPressed(EKeys::B)) { Battle->missileDefense = flight::MissileDefense((int32(Battle->missileDefense) + 1) % 3); }

	if (PC->WasInputKeyJustPressed(EKeys::F6) && Battle)
	{
		// Cycle to an alive friendly drone closest to an enemy (Ace Combat chase cam).
		int32 Pick = -1;
		double BestDist = TNumericLimits<double>::Max();
		for (const auto& Pair : Drones)
		{
			const ADrone* D = Pair.Value;
			if (!IsValid(D) || D->bHostile || !D->IsAlive()) { continue; }
			if (ChaseDroneId >= 0 && Pair.Key == ChaseDroneId) { continue; }
			double Near = 1e12;
			for (const auto& Other : Drones)
			{
				if (IsValid(Other.Value) && Other.Value->bHostile && Other.Value->IsAlive())
				{
					Near = FMath::Min(Near, FVector::Dist(D->GetActorLocation(), Other.Value->GetActorLocation()));
				}
			}
			if (Near < BestDist) { BestDist = Near; Pick = Pair.Key; }
		}
		if (Pick >= 0)
		{
			ChaseDroneId = Pick;
			if (!IsValid(ChaseCam))
			{
				ChaseCam = GetWorld()->SpawnActor<ACameraActor>();
			}
			if (IsValid(ChaseCam))
			{
				if (const TObjectPtr<ADrone>* Start = Drones.Find(ChaseDroneId); Start && IsValid(Start->Get()))
				{
					const FVector P = Start->Get()->GetActorLocation();
					const FVector F = Start->Get()->GetActorForwardVector().GetSafeNormal();
					ChaseCam->SetActorLocationAndRotation(P - F * 4200.0 + FVector::UpVector * 950.0, F.Rotation());
				}
				ChaseCam->GetCameraComponent()->SetFieldOfView(72.f);
				PC->SetViewTargetWithBlend(ChaseCam, 0.35f);
			}
		}
	}
	if (PC->WasInputKeyJustPressed(EKeys::F7))
	{
		ChaseDroneId = -1;
		PC->SetViewTargetWithBlend(this, 0.35f);
	}
	UpdateChaseCam(PC, DeltaSeconds);

	if (!bViewSet)
	{
		// Possession resets the control rotation, so the opening view is set on the first controlled frame.
		bViewSet = true;
		PC->SetControlRotation(GetActorRotation() + FRotator(-16, 28, 0));
	}
	if (PC->IsLookInputIgnored())
	{
		return;
	}
	float MouseX = 0, MouseY = 0;
	PC->GetInputMouseDelta(MouseX, MouseY);
	FRotator View = PC->GetControlRotation();
	View.Yaw += MouseX * 2;
	View.Pitch = FMath::Clamp(FRotator::NormalizeAxis(View.Pitch) + MouseY * 2, -80., 60.);
	PC->SetControlRotation(View);
	const float Zoom = float(PC->WasInputKeyJustPressed(EKeys::MouseScrollDown)) - float(PC->WasInputKeyJustPressed(EKeys::MouseScrollUp));
	Boom->TargetArmLength = FMath::Clamp(Boom->TargetArmLength * FMath::Pow(1.15f, Zoom), 20000.f, 250000.f);
}

void ACarrier::UpdateChaseCam(APlayerController* PC, float DeltaSeconds)
{
	if (ChaseDroneId < 0 || !IsValid(ChaseCam)) { return; }
	const TObjectPtr<ADrone>* Found = Drones.Find(ChaseDroneId);
	const ADrone* Drone = Found ? Found->Get() : nullptr;
	if (!IsValid(Drone) || !Drone->IsAlive())
	{
		// Auto-switch to the next alive friendly drone when the tracked one is destroyed.
		ChaseDroneId = -1;
		for (const auto& Pair : Drones)
		{
			if (IsValid(Pair.Value) && !Pair.Value->bHostile && Pair.Value->IsAlive())
			{
				ChaseDroneId = Pair.Key;
				Drone = Pair.Value.Get();
				break;
			}
		}
		if (!IsValid(Drone))
		{
			PC->SetViewTargetWithBlend(this, 0.35f);
			return;
		}
	}

	const FVector Pos = Drone->GetActorLocation();
	const FVector Fwd = Drone->GetActorForwardVector().GetSafeNormal();
	const FVector Up = FVector::UpVector;
	// 18m scaled drone: place camera 42m behind and 9.5m above for Ace Combat framing.
	const FVector TargetLoc = Pos - Fwd * 4200.0 + Up * 950.0;

	FVector LookAt = Pos + Fwd * 2200.0;
	double Best = 120000.0; // bias toward enemies within 1.2 km
	for (const auto& Pair : Drones)
	{
		if (IsValid(Pair.Value) && Pair.Value->bHostile && Pair.Value->IsAlive())
		{
			const double Dist = FVector::Dist(Pos, Pair.Value->GetActorLocation());
			if (Dist < Best)
			{
				Best = Dist;
				LookAt = FMath::Lerp(Pos + Fwd * 2000.0, Pair.Value->GetActorLocation(), 0.35);
			}
		}
	}
	const FRotator TargetRot = (LookAt - TargetLoc).Rotation();
	const float Blend = 1.f - FMath::Exp(-10.f * DeltaSeconds);
	ChaseCam->SetActorLocation(FMath::Lerp(ChaseCam->GetActorLocation(), TargetLoc, Blend));
	ChaseCam->SetActorRotation(FMath::RInterpTo(ChaseCam->GetActorRotation(), TargetRot, DeltaSeconds, 9.f));
}

void ACarrier::Fly(float DeltaSeconds)
{
	if (bTorn[3])
	{
		if (IsValid(Core)) { SetActorLocation(Core->GetActorLocation()); Velocity = Core->Velocity; }
		return;
	}
	const double Altitude = GetActorLocation().Z / 100;
	if (Altitude < 40)
	{
		Defense.Hull = 0;
		Velocity = FVector::ZeroVector;
		return; // ditched
	}
	const bool bLost = Defense.Hull <= 0;
	// Damage takes the engines out one by one from the tips inwards.
	const int32 LossOrder[] = { 7, 0, 6, 1, 5, 2, 4, 3 };
	for (int32 I = 0; I < flight::FlightModel::Engines; ++I)
	{
		Flight->engineRunning[LossOrder[I]] = !bLost && Defense.Hull > 88 - 12 * I;
	}
	Flight->computer = !bLost; // nobody flies a lost ship
	flight::Command Command;
	Command.bank = FMath::DegreesToRadians(Steer.X * 28);
	// Level off above Bukhansan's 836 m and below the ceiling.
	Command.climb = FMath::DegreesToRadians(FMath::Clamp(Steer.Y * 7., FMath::Clamp((1200 - Altitude) / 40, -7., 7.), FMath::Clamp((10500 - Altitude) / 80, -7., 7.)));
	Command.throttle = Throttle;
	Flight->advance(DeltaSeconds, Command);

	const double OldYaw = GetActorRotation().Yaw;
	const flight::FlightModel::Pose Pose = Flight->pose();
	const flight::Vec &At = Pose.origin, &Moving = Flight->velocity;
	const flight::Quat& Q = Pose.attitude;
	Velocity = FVector(Moving.x, Moving.y, Moving.z) * 100;
	SetActorLocationAndRotation(FVector(At.x, At.y, At.z) * 100, FQuat(Q.x, Q.y, Q.z, Q.w));
	if (Controller)
	{
		// The camera turns with the ship, the mouse orbits on top of that.
		Controller->SetControlRotation(Controller->GetControlRotation() + FRotator(0, FRotator::NormalizeAxis(GetActorRotation().Yaw - OldYaw), 0));
	}
}

void ACarrier::LaunchDrones()
{
	if (bRecall) { Recall(false); }
	Pending = FMath::Min(Pending + 8, Stock);
}

void ACarrier::ReleaseOne()
{
	const FTransform Bay = BaySlot(Stock - 1) * GetActorTransform();
	if (ADrone* Drone = GetWorld()->SpawnActor<ADrone>(Bay.GetLocation(), GetActorRotation()))
	{
		ACarrier* Player = Foe ? Foe.Get() : this;
		flight::Battle& Fought = *Player->Battle;
		(Foe ? Fought.rival : Fought.ship) = AsShip();
		const int32 Id = Fought.launch(Released, Metres(Bay.GetLocation()), Metres(BaySlot(Released % MaxStock).GetLocation()), Foe != nullptr, Foe && flight::Captain::striker(Released));
		++Released;
		Player->Drones.Add(Id, Drone);
		Drone->Init(Player, Id);
		Docked->RemoveInstance(--Stock);
		--Pending;
	}
	ReleaseTimer = 0.18f;
}

void ACarrier::StartWave()
{
	if (Defense.Hull <= 0 || Rival)
	{
		return;
	}
	++Wave;
	// Far enough to be detected, launch and form up before the pairs go out, which is Tactics::Forward further than the plans were drawn for.
	const FRotator Heading(0, GetActorRotation().Yaw, 0);
	std::mt19937 Random(FMath::Rand());
	int32 Slot = 0;
	for (const flight::Raider& Raider : flight::carrierWave(Wave, Random))
	{
		const FVector Offset = Heading.RotateVector(Centimetres(Raider.at));
		const FVector From = GetActorLocation() + Offset;
		if (ADrone* Drone = GetWorld()->SpawnActor<ADrone>(From, (-Offset).Rotation()))
		{
			const int32 Id = Battle->attack(Metres(From), Metres(-Offset), Raider.striker, Slot++);
			Drones.Add(Id, Drone);
			Drone->Init(this, Id);
		}
	}
}

void ACarrier::StartSalvo()
{
	if (Defense.Hull <= 0)
	{
		return;
	}
	std::mt19937 Random(FMath::Rand());
	for (const flight::Vec& From : flight::salvo(12, 8000, Random)) { ShowMissile(Battle->incoming(Metres(GetActorLocation()) + From)); }
}

void ACarrier::TakeHit(float Damage)
{
	if ((Foe ? Foe->Outcome : Outcome) != 0) { return; } // the duel is decided
	if (Defense.Hit(Foe || Rival ? Damage / float(flight::Captain::Armour) : Damage))
	{
		Flash = 1;
	}
}

FTransform ACarrier::BaySlot(int32 Slot)
{
	const auto Bay = flight::baySlot(Slot);
	const FVector Up(Bay.up.x,Bay.up.y,Bay.up.z);
	return FTransform(FRotationMatrix::MakeFromZX(Up,FVector::ForwardVector).ToQuat(),Centimetres(Bay.position));
}
