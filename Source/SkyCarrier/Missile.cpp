#include "Missile.h"

#include "Carrier.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"

AMissile::AMissile()
{
	PrimaryActorTick.bCanEverTick = true;
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cone(TEXT("/Engine/BasicShapes/Cone"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Glow(TEXT("/Game/Materials/M_Glow"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Model(TEXT("/Game/Models/Missile"));
	GlowMaterial = Glow.Object;
	RootComponent = CreateDefaultSubobject<USceneComponent>("Root");
	const auto Add = [this](const TCHAR* Name, UStaticMesh* Mesh)
	{
		UStaticMeshComponent* Component = CreateDefaultSubobject<UStaticMeshComponent>(Name);
		Component->SetupAttachment(RootComponent);
		Component->SetStaticMesh(Mesh);
		Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Component->SetCastShadow(false);
		return Component;
	};
	// Oversized like the drones, to be readable beside the ship.
	Body = Add(TEXT("Body"), Model.Object);
	Body->SetRelativeScale3D(FVector(6)); // 3.65 m long as imported
	Trail = Add(TEXT("Trail"), Cone.Object);
	Trail->SetRelativeLocationAndRotation(FVector(-7050, 0, 0), FRotator(90, 0, 0)); // tip backwards
	Trail->SetRelativeScale3D(FVector(1.5, 1.5, 120));
	Blast = Add(TEXT("Blast"), Sphere.Object);
	Blast->SetVisibility(false);
}

void AMissile::Init(ACarrier* InCarrier, int32 InId)
{
	Carrier = InCarrier;
	Id = InId;
	AddTickPrerequisiteActor(Carrier);
	const auto Glow = [this](UStaticMeshComponent* Component, const FLinearColor& Color)
	{
		Component->SetMaterial(0, GlowMaterial);
		Component->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", Color);
	};
	Glow(Trail, IsInterceptor() ? FLinearColor(0.5f, 5, 10) : FLinearColor(8, 5, 1.5f));
	Glow(Blast, FLinearColor(12, 4, 0.8f));
}

bool AMissile::IsLive() const { return Carrier && Carrier->Battle->body(Id); }

bool AMissile::IsInterceptor() const { return IsLive() && !Carrier->Battle->missile(Id); }

void AMissile::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (IsLive())
	{
		const flight::Body& Now = *Carrier->Battle->body(Id);
		SetActorLocationAndRotation(Centimetres(Now.at), Centimetres(Now.velocity).Rotation());
		if (!Carrier->Battle->rocket(Id)->burning())
		{
			// Only a glint left to follow it by once the motor is out.
			Trail->SetRelativeLocation(FVector(-1350, 0, 0));
			Trail->SetRelativeScale3D(FVector(0.6, 0.6, 12));
		}
		return;
	}
	if (BlastTime == 0)
	{
		Body->SetVisibility(false);
		Trail->SetVisibility(false);
		Blast->SetVisibility(true);
	}
	constexpr float BlastLength = 0.6f;
	BlastTime += DeltaSeconds;
	Blast->SetWorldScale3D(FVector(15 + 60 * FMath::Sqrt(BlastTime)));
	Cast<UMaterialInstanceDynamic>(Blast->GetMaterial(0))->SetScalarParameterValue("Opacity", FMath::Max(0.f, 1 - BlastTime / BlastLength));
	if (BlastTime > BlastLength)
	{
		Destroy();
	}
}
