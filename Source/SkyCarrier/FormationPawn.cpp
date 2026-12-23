#include "FormationPawn.h"
#include "FormationPolicy.h"
#include "SurveyTeamPolicy.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

AFormationPawn::AFormationPawn()
{
	PrimaryActorTick.bCanEverTick = true;
	auto* View = CreateDefaultSubobject<UCameraComponent>(TEXT("CourseCamera"));
	RootComponent = View;
	View->SetFieldOfView(74);
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Body(TEXT("/Game/Models/Drone"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Left(TEXT("/Game/Models/DroneWingL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Right(TEXT("/Game/Models/DroneWingR"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Pillar(TEXT("/Engine/BasicShapes/Cylinder"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Paint(TEXT("/Game/Materials/MI_Dark"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Band(TEXT("/Game/Materials/MI_Yellow"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Cap(TEXT("/Game/Materials/MI_Light"));
	const auto Make = [this](FName Name, UStaticMesh* Mesh, USceneComponent* Parent)
	{
		auto* Part = CreateDefaultSubobject<UStaticMeshComponent>(Name);
		Part->SetStaticMesh(Mesh);
		Part->SetupAttachment(Parent);
		Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		if (Parent == RootComponent) { Part->SetAbsolute(true,true,true); }
		return Part;
	};
	for (int32 I=0; I<formation::Count; ++I)
	{
		auto* Hull = Make(*FString::Printf(TEXT("Plane%d"),I), Body.Object, View);
		Planes.Add(Hull);
		Hull->SetWorldScale3D(FVector(2));
		Make(*FString::Printf(TEXT("Left%d"),I), Left.Object, Hull)->SetRelativeLocation({0,-367.5,10.5});
		Make(*FString::Printf(TEXT("Right%d"),I), Right.Object, Hull)->SetRelativeLocation({0,367.5,10.5});
	}
	for (int32 I=0; I<2; ++I)
	{
		auto* Tower = Make(*FString::Printf(TEXT("Obstacle%d"),I), Pillar.Object, View);
		Tower->SetMaterial(0,Paint.Object);
		for (int32 J=0; J<5; ++J)
		{
			auto* Stripe = Make(*FString::Printf(TEXT("Stripe%d_%d"),I,J), Pillar.Object, Tower);
			Stripe->SetRelativeLocation(FVector(0,0,49.1-J*4.5));
			Stripe->SetRelativeScale3D(FVector(1.006,1.006,J ? .019 : .0195));
			Stripe->SetMaterial(0,J % 2 ? Cap.Object : Band.Object);
		}
		Towers.Add(Tower);
	}
}

FVector AFormationPawn::WorldPoint(const flight::Vec& P) const
{
	return FVector(P.x,P.y,P.z+800)*100;
}

void AFormationPawn::BeginPlay()
{
	Super::BeginPlay();
	bTeam = FParse::Param(FCommandLine::Get(),TEXT("SurveyTeam"));
	bChoice = !bTeam && FParse::Param(FCommandLine::Get(),TEXT("FormationChoice"));
	if (bTeam) { Seed = 160000; }
	if (bChoice) { Seed = 90000; }
	FParse::Value(FCommandLine::Get(),TEXT("FormationSeed="),Seed);
	bStress = FParse::Param(FCommandLine::Get(),TEXT("FormationStress"));
	if (FParse::Param(FCommandLine::Get(),TEXT("FormationOutage"))) { ModeIndex = 4; }
	Restart();
}

formation::Mode AFormationPawn::ObservationMode() const
{
	using formation::Mode;
	constexpr Mode Modes[] = {Mode::Shared,Mode::Solo,Mode::NoBroadcast,Mode::Solo,
		Mode::Outage,Mode::Outage,Mode::Shared,Mode::NoBroadcast,Mode::Solo};
	return Modes[ModeIndex];
}

void AFormationPawn::Restart()
{
	Course = formation::Course(Seed,bStress);
	Motion = {};
	Course.pilot.audit = &Motion;
	if (bTeam)
	{
		Team.reset(Course,Seed,bStress);
		if (ProtocolIndex==2)
		{
			// During a comparison disable precisely the sensor lost in the connected run.
			auto Baseline = Team;
			Baseline.negotiate(Course,formation::team::trainedActor,formation::team::Protocol::LocalBids,nullptr,nullptr);
			for (int I=0;I<formation::Count;++I)
				if (Baseline.agents[I].role==Baseline.failureLane) { Team.forcedFailure=I; break; }
		}
	}
	if (bChoice) { Survey.reset(Course,Seed,bStress); }
	Accumulator = 0;
	bFrozen = false;
	for (int32 I=0; I<Towers.Num(); ++I)
	{
		Towers[I]->SetVisibility(!bChoice,true);
		if (bChoice) { continue; }
		const auto& O = Course.towers[I];
		Towers[I]->SetWorldLocation(WorldPoint(O.pos)-FVector(0,0,38000));
		Towers[I]->SetWorldScale3D(FVector(2*O.radius,2*O.radius,840));
	}
	Refresh();
}

void AFormationPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (auto* PC = Cast<APlayerController>(GetController()))
	{
		if (PC->WasInputKeyJustPressed(EKeys::SpaceBar)) { bFrozen = !bFrozen; }
		if (PC->WasInputKeyJustPressed(EKeys::R)) { Restart(); }
		if (PC->WasInputKeyJustPressed(EKeys::N)) { ++Seed; Restart(); }
		if (PC->WasInputKeyJustPressed(EKeys::H)) { bStress = !bStress; Restart(); }
		const FKey Keys[] = {EKeys::One,EKeys::Two,EKeys::Three,EKeys::Four,EKeys::Five,EKeys::Six,EKeys::Seven,EKeys::Eight,EKeys::Nine};
		for (int32 I=0; I<UE_ARRAY_COUNT(Keys); ++I)
		{
			if (!PC->WasInputKeyJustPressed(Keys[I])) { continue; }
			if (bTeam && I<3) { ProtocolIndex=I; Restart(); }
			else if (bChoice && I<3) { Selector=I; Restart(); }
			else if (!bTeam && !bChoice) { ModeIndex=I; Restart(); }
		}
	}
	if (bFrozen || Finished()) { return; }
	const auto Mode = ObservationMode();
	const auto& Weights = formation::trained((ModeIndex == 4 || ModeIndex >= 6) ? formation::Mode::Outage :
		ModeIndex == 1 ? formation::Mode::Solo : formation::Mode::Shared);
	Accumulator += FMath::Min(double(DeltaSeconds),.25);
	while (Accumulator >= formation::Dt && !Finished())
	{
		if (bTeam)
		{
			Team.advance(Course,formation::team::trainedActor,static_cast<formation::team::Protocol>(ProtocolIndex));
		}
		else if (bChoice)
		{
			if (Survey.ready(Course))
			{
				static constexpr formation::survey::Weights RandomStart = {
#include "../../Tests/policies/choice/B.txt"
				};
				static constexpr formation::survey::Weights Imitation = {
#include "../../Tests/policies/choice/C.txt"
				};
				const auto Options = Survey.options(Course);
				const auto* Net = Selector==0 ? nullptr : Selector==1 ? &RandomStart : &Imitation;
				Survey.accept(Course,Options[Survey.choose(Options,Net)]);
			}
			Survey.advance(Course);
		}
		else { Course.step(Weights, Mode); }
		Accumulator -= formation::Dt;
	}
	Refresh();
	if (bTeam && Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("SURVEY_TEAM seed %u mode %d pass %d measured %d returned %d forward %.3f reversed %lld"),
			Seed,ProtocolIndex,Team.success(Course),Team.observed,Team.returned,Motion.minForward,Motion.reversing);
	}
	else if (bChoice && Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("SURVEY seed %u model %d pass %d legs %d error %.4f gap %.4f"),
			Seed,Selector,Survey.pass(Course),Survey.valid,Survey.spanError,Course.stats.gap);
	}
	else if (Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("FORMATION seed %u mode %d success %d shape %.3f clearance %.3f recovery %.3f rejoined %d rejoin %.3f"),
			Seed,ModeIndex,Course.stats.passed(Mode),Course.stats.shape,Course.stats.clear,Course.stats.recovery,Course.stats.rejoined,Course.stats.rejoin);
	}
}

void AFormationPawn::Refresh()
{
	const auto Axis = [](const flight::Vec& V){ return FVector(V.x,V.y,V.z); };
	FVector Target = FVector::ZeroVector;
	int32 Number = 0;
	for (int32 I=0; I<Planes.Num(); ++I)
	{
		const auto& C = Course.craft[I];
		Planes[I]->SetVisibility(C.active,true);
		if (!C.active) { continue; }
		const FVector Here = WorldPoint(C.pos);
		const auto Nose = Course.tick ? Axis(C.attitude.nose) : FVector::ForwardVector;
		Planes[I]->SetWorldLocationAndRotation(Here, FRotationMatrix::MakeFromXZ(Nose,Axis(C.attitude.wing)).ToQuat());
		Target += Here;
		++Number;
	}
	Target /= Number;
	const FVector Eye = Target - Axis(Course.forward)*27500 + FVector(0,0,33000);
	SetActorLocationAndRotation(Eye,(Target-Eye).Rotation());
}
