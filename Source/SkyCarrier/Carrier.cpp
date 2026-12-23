#include "Carrier.h"

#include "Camera/CameraComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Drone.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/SpringArmComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Missile.h"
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
	// Corners of the two bays on one wing, printed by the same script.
	const FVector Bays[2][4] = {
		{ FVector(1350, 7625, -839), FVector(350, 15225, -186), FVector(-2000, 15675, 102), FVector(-950, 7925, -546) },
		{ FVector(50, 20525, 415), FVector(-950, 28275, 1503), FVector(-3300, 28625, 1717), FVector(-2250, 20825, 633) },
	};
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
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Glow(TEXT("/Game/Materials/M_Glow"));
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
	GunBeam->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", FLinearColor(3, 12, 6));
	if (Foe)
	{
		// The same ship in the enemy's red.
		for (int32 I = 0; I < Hull->GetNumMaterials(); ++I)
		{
			FLinearColor Paint;
			UMaterialInstanceDynamic* Material = Hull->CreateDynamicMaterialInstance(I);
			if (Material && Material->GetVectorParameterValue(FHashedMaterialParameterInfo("Color"), Paint)) { Material->SetVectorParameterValue("Color", Paint * FLinearColor(0.3f, 0.025f, 0.02f)); }
		}
		Docked->SetMaterial(0, HostileMaterial);
		return;
	}
	Battle = MakeUnique<flight::Battle>(FMath::Rand());
	if (FParse::Param(FCommandLine::Get(), TEXT("LearnedCommander"))) { Battle->commander.policy = flight::Commander::Learned; }
	if (FParse::Param(FCommandLine::Get(), TEXT("RobustStack"))) { Battle->useRobustStack(); }
	else if (FParse::Param(FCommandLine::Get(), TEXT("ScratchStack"))) { Battle->useScratchStack(); }
	else if (FParse::Param(FCommandLine::Get(), TEXT("JointStack"))) { Battle->useJointStack(); }
	else if (FParse::Param(FCommandLine::Get(), TEXT("LearnedStack"))) { Battle->useLearnedStack(); }
	if (FParse::Param(FCommandLine::Get(), TEXT("RulePilot"))) { Battle->pilot = {}; } // the stack's tactics without its motor network
	bInterceptLab = FParse::Param(FCommandLine::Get(), TEXT("InterceptLab"));
	if (bInterceptLab)
	{
		Battle->missileDefense = flight::MissileDefense::Shared;
		LaunchDrones();
	}
	else if (FParse::Param(FCommandLine::Get(), TEXT("Duel"))) { MeetRival(); }
	Tracers[0]->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", FLinearColor(3, 10, 25));
	Tracers[1]->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", FLinearColor(25, 5, 0.8f));
	int32 First = 1;
	FParse::Value(FCommandLine::Get(), TEXT("Wave="), First); // -Wave=12 starts at the twelfth
	Wave = FMath::Clamp(First, 1, 1000) - 1;
}

void ACarrier::MeetRival()
{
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
	return { Metres(GetActorLocation()), Metres(Velocity), { Q.X, Q.Y, Q.Z, Q.W }, Defense.bShield, Defense.Hull > 0 };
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
		// The flight model numbers its engines from the left tip to the right one.
		const int32 Engine = I / 2 % 2 ? 4 + I / 4 : 3 - I / 4;
		PropAngle[I] = FMath::Fmod(PropAngle[I] + DeltaSeconds * (20 + 330 * Flight->enginePower(Engine)), 360.f);
		Props[I]->SetRelativeRotation(FRotator(0, 0, I % 2 ? PropAngle[I] : -PropAngle[I]));
	}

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

void ACarrier::Fight(float DeltaSeconds)
{
	Battle->ship = AsShip();
	if (Rival) { Battle->rival = Rival->AsShip(); }
	Battle->advance(DeltaSeconds);

	for (const flight::Event& Event : Battle->events)
	{
		const TObjectPtr<ADrone>* Drone = Drones.Find(Event.id);
		ACarrier* Side = Event.hostile ? Rival.Get() : this;
		switch (Event.kind)
		{
		case flight::Event::ShipHit:
			Side->TakeHit(Event.damage);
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
		// 25 m long and a metre thick, or nothing would be seen of it from here.
		Streaks[Round.hostile].Emplace(FRotationMatrix::MakeFromZ(Centimetres(Round.velocity)).ToQuat(), Centimetres(Round.at), FVector(1, 1, 25));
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
	GunBeam->SetWorldScale3D(FVector(2, 2, FVector::Dist(Start, End) / 100));
	GunBeam->SetVisibility(true);
	GunTime = 0.12f;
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

void ACarrier::Fly(float DeltaSeconds)
{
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
	flight::Command Command;
	Command.bank = FMath::DegreesToRadians(Steer.X * 28);
	// Level off above Bukhansan's 836 m and below the ceiling.
	Command.climb = FMath::DegreesToRadians(bLost ? -4 : FMath::Clamp(Steer.Y * 7., FMath::Clamp((1200 - Altitude) / 40, -7., 7.), FMath::Clamp((10500 - Altitude) / 80, -7., 7.)));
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
	// Far enough to be detected, launch and form up before the pairs go out at Tactics::CommitRange.
	const FRotator Heading(0, GetActorRotation().Yaw, 0);
	std::mt19937 Random(FMath::Rand());
	const flight::Plan Plan = Wave < 3 ? flight::Plan::Mass : flight::Plan(Random() % flight::Plans); // the first two keep it simple
	int32 Slot = 0;
	for (const flight::Raider& Raider : flight::raid(Plan, FMath::Min(6 + Wave * 2, 30), Random))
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
	// Fill the four bays evenly so launches stay symmetric.
	const FVector (&C)[4] = Bays[Slot / 2 % 2];
	const int32 Cell = Slot / 4 % 20;
	const double S = (Cell % 10 + 0.5) / 10, T = (Cell / 10 + 0.5) / 2;
	const FVector Along = C[1] - C[0], Aft = C[3] - C[0];
	FVector Location = FMath::Lerp(FMath::Lerp(C[0], C[1], S), FMath::Lerp(C[3], C[2], S), T) - FVector(0, 0, 110);
	FVector Up = (Aft ^ Along).GetSafeNormal();
	Up *= FMath::Sign(Up.Z);
	const FVector Side(1, Slot % 2 ? 1 : -1, 1);
	return FTransform(FRotationMatrix::MakeFromZX(Up * Side, FVector::ForwardVector).ToQuat(), Location * Side);
}
