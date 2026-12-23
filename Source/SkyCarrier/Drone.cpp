#include "Drone.h"

#include "Carrier.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	// Drones are 9 m long, unreadable beside a 1.1 km ship, so they grow once clear of the bay.
	constexpr double FoldAngle = 140; // measured on the folded aircraft in the source FBX
	constexpr double FlightScale = 2;
}

ADrone::ADrone()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = Hull = CreateDefaultSubobject<UStaticMeshComponent>("Hull");
	Hull->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cone(TEXT("/Engine/BasicShapes/Cone"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cylinder(TEXT("/Engine/BasicShapes/Cylinder"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> HostileFinder(TEXT("/Game/Materials/MI_Hostile"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Body(TEXT("/Game/Models/Drone"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> GlowFinder(TEXT("/Game/Materials/M_Glow"));
	Hull->SetStaticMesh(Body.Object);
	HostileMaterial = HostileFinder.Object;
	GlowMaterial = GlowFinder.Object;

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
	Trail = Add(TEXT("Trail"), Cone.Object);
	Trail->SetRelativeLocationAndRotation(FVector(-2450, 0, 0), FRotator(90, 0, 0)); // tip points backwards
	Trail->SetRelativeScale3D(FVector(0.8, 0.8, 40));
	Blast = Add(TEXT("Blast"), Sphere.Object);
	Blast->SetVisibility(false);
}

void ADrone::Glow(UStaticMeshComponent* Component, const FLinearColor& Color)
{
	Component->SetMaterial(0, GlowMaterial);
	Component->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", Color);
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
	const FLinearColor Tint = bHostile ? FLinearColor(6, 0.7f, 0.12f) : FLinearColor(0.3f, 2.2f, 6);
	Glow(Trail, Tint);
	Glow(Blast, FLinearColor(12, 4, 0.8f));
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
			for (UStaticMeshComponent* Part : { Hull.Get(), WingL.Get(), WingR.Get(), Trail.Get() })
			{
				Part->SetVisibility(false);
			}
			Blast->SetVisibility(true);
		}
		DeadTime += DeltaSeconds;
		Blast->SetWorldScale3D(FVector(20 + 110 * FMath::Sqrt(DeadTime)));
		Cast<UMaterialInstanceDynamic>(Blast->GetMaterial(0))->SetScalarParameterValue("Opacity", FMath::Max(0.f, 1 - DeadTime / 0.8f));
		if (DeadTime > 0.8f)
		{
			Destroy();
		}
		return;
	}

	const flight::Body& Body = *Carrier->Battle->body(Id);
	const FVector Here = Centimetres(Body.at);
	if (Carrier->Battle->based(*Now))
	{
		SetActorScale3D(FMath::Lerp(FVector(1), FVector(FlightScale), FMath::Clamp(Now->age / 1.5, 0., 1.)));
		Trail->SetVisibility(Now->age > flight::EngineStart);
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
