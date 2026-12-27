#include "Drone.h"

#include "Carrier.h"
#include "Components/StaticMeshComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Effects.h"
#include "Wreck.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	// Drones are 9 m long, unreadable beside a 1.1 km ship, so they grow once clear of the bay.
	constexpr double FoldAngle = 140; // measured on the folded aircraft in the source FBX
	constexpr double FlightScale = 2;
	constexpr float TrailLife = 1.5f;
	constexpr double VapourPull = 38, VapourRange = 5e5; // m/s2, and cm from the camera
}

ADrone::ADrone()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = Hull = CreateDefaultSubobject<UStaticMeshComponent>("Hull");
	Hull->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	static ConstructorHelpers::FObjectFinder<UMaterialInterface> HostileFinder(TEXT("/Game/Materials/MI_Hostile"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Body(TEXT("/Game/Models/Drone"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> TrailFinder(TEXT("/Game/Effects/NS_Trail"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> BlastFinder(TEXT("/Game/Effects/NS_Blast"));
	Hull->SetStaticMesh(Body.Object);
	HostileMaterial = HostileFinder.Object;
	Blast = BlastFinder.Object;

	const auto Add = [this](const TCHAR* Name, UStaticMesh* Mesh)
	{
		UStaticMeshComponent* Component = CreateDefaultSubobject<UStaticMeshComponent>(Name);
		Component->SetupAttachment(Hull);
		Component->SetStaticMesh(Mesh);
		Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Component->SetCastShadow(false);
		return Component;
	};
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Left(TEXT("/Game/Models/DroneWingL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Right(TEXT("/Game/Models/DroneWingR"));
	WingL = Add(TEXT("WingL"), Left.Object);
	WingR = Add(TEXT("WingR"), Right.Object);
	WingL->SetRelativeLocation(FVector(0, -367.5, 10.5)); // hinge lines, as cut in Art/build_models.py
	WingR->SetRelativeLocation(FVector(0, 367.5, 10.5));
	WingL->SetCastShadow(true);
	WingR->SetCastShadow(true);
	SetFold(1);
	Trail = CreateDefaultSubobject<UNiagaraComponent>("Trail");
	Trail->SetupAttachment(Hull);
	Trail->SetRelativeLocation(FVector(-450, 0, 0));
	Trail->SetAsset(TrailFinder.Object);
	Trail->SetAutoActivate(false);
	const auto AddTip = [this](const TCHAR* Name, UStaticMeshComponent* Side, double Way)
	{
		UNiagaraComponent* Tip = CreateDefaultSubobject<UNiagaraComponent>(Name);
		Tip->SetupAttachment(Side);
		const FBox Box = Side->GetStaticMesh() ? Side->GetStaticMesh()->GetBoundingBox() : FBox(FVector(-1), FVector(1));
		Tip->SetRelativeLocation(FVector(Box.Min.X, Way < 0 ? Box.Min.Y : Box.Max.Y, Box.GetCenter().Z));
		Tip->SetAsset(TrailFinder.Object);
		Tip->SetAutoActivate(false);
		return Tip;
	};
	TipL = AddTip(TEXT("TipL"), WingL, -1);
	TipR = AddTip(TEXT("TipR"), WingR, 1);
}

void ADrone::Init(ACarrier* InCarrier, int32 InId)
{
	Carrier = InCarrier;
	Id = InId;
	AddTickPrerequisiteActor(Carrier); // the carrier advances the battle, show this frame's state
	bHostile = State()->hostile;
	Wing = State()->wing();
	if (bHostile)
	{
		for (UStaticMeshComponent* Part : { Hull.Get(), WingL.Get(), WingR.Get() })
		{
			Part->SetMaterial(0, HostileMaterial);
		}
		if (!Carrier->Battle->based(*State()))
		{
			SetFold(0);
			SetActorScale3D(FVector(FlightScale));
		}
	}
	Effects::ShapeTrail(Trail, 130, TrailLife, bHostile ? FLinearColor(1, 0.72f, 0.55f, 0.42f) : FLinearColor(0.9f, 0.97f, 1, 0.36f));
	for (UNiagaraComponent* Tip : { TipL.Get(), TipR.Get() }) { Effects::ShapeTrail(Tip, 26, 0.45f, FLinearColor(1, 1, 1, 0.55f)); }
}

const flight::Drone* ADrone::State() const { return Carrier ? Carrier->Battle->drone(Id) : nullptr; }

FVector ADrone::Post() const { return Centimetres(Carrier->Battle->post(*State())); }

void ADrone::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const flight::Drone* Now = State();
	if (!Now)
	{
		if (DeadTime == 0)
		{
			// Body and wings go their own ways, the body with a trail of smoke.
			const FVector Ahead = GetActorForwardVector();
			AWreck* Body = AWreck::BreakOff(Hull, Velocity * 0.8, Ahead * FMath::FRandRange(-6., 6.) + FMath::VRand() * 1.5, 0.12f, Blast);
			for (UStaticMeshComponent* Side : { WingL.Get(), WingR.Get() })
			{
				AWreck::BreakOff(Side, Velocity * 0.6 + FMath::VRand() * 2500, FMath::VRand() * FMath::FRandRange(3., 9.), 0.3f, nullptr);
			}
			if (UNiagaraComponent* Smoke = UNiagaraFunctionLibrary::SpawnSystemAttached(Trail->GetAsset(), Body->Body, NAME_None, FVector::ZeroVector, FRotator::ZeroRotator, EAttachLocation::KeepRelativeOffset, true))
			{
				Effects::ShapeTrail(Smoke, 420, 3.5f, FLinearColor(0.09f, 0.085f, 0.08f, 0.85f));
			}
			TipL->Deactivate();
			TipR->Deactivate();
			Trail->Deactivate(); // what is left of it hangs in the air until it fades
			Effects::Burst(this, Blast, GetActorLocation(), 1, Velocity * 0.6);
		}
		DeadTime += DeltaSeconds;
		if (DeadTime > TrailLife)
		{
			Destroy();
		}
		return;
	}

	Wing = Now->wing();
	const flight::Body& Body = *Carrier->Battle->body(Id);
	const FVector Here = Centimetres(Body.at);
	Velocity = Centimetres(Body.velocity);
	const bool bPowered = !Carrier->Battle->based(*Now) || Now->age > flight::EngineStart;
	if (bPowered && !Trail->IsActive()) { Trail->Activate(); }
	const APlayerCameraManager* Camera = GetWorld()->GetFirstPlayerController() ? GetWorld()->GetFirstPlayerController()->PlayerCameraManager.Get() : nullptr;
	const bool bVapour = Fold == 0 && Camera && FVector::DistSquared(Camera->GetCameraLocation(), Here) < FMath::Square(VapourRange) && flight::length(Now->pull) > VapourPull;
	for (UNiagaraComponent* Tip : { TipL.Get(), TipR.Get() })
	{
		if (bVapour != Tip->IsActive()) { if (bVapour) { Tip->Activate(); } else { Tip->Deactivate(); } }
	}
	if (Carrier->Battle->based(*Now))
	{
		SetActorScale3D(FMath::Lerp(FVector(1), FVector(FlightScale), FMath::Clamp(Now->age / 1.5, 0., 1.)));
		// Unfolds during the drop, folds again on the last metres to the bay.
		const flight::Battle& Battle = *Carrier->Battle;
		const bool bParking = Battle.returning(*Now) && Now->age > 5 && FVector::Dist(Here, Centimetres(Battle.base(bHostile).place(Now->spot))) < 9000;
		SetFold(FMath::FInterpConstantTo(Fold, bParking || Now->age < 0.25 ? 1.f : 0.f, DeltaSeconds, 1.1f));
	}
	const flight::Vec &Nose = Body.attitude.nose, &Up = Body.attitude.wing;
	SetActorLocationAndRotation(Here, FRotationMatrix::MakeFromXZ(Centimetres(Nose), Centimetres(Up)).ToQuat());
}

void ADrone::SetFold(float NewFold)
{
	Fold = NewFold;
	const double Angle = FMath::DegreesToRadians(FoldAngle * FMath::SmoothStep(0.f, 1.f, Fold));
	WingL->SetRelativeRotation(FQuat(FVector::ForwardVector, -Angle));
	WingR->SetRelativeRotation(FQuat(FVector::ForwardVector, Angle));
}
