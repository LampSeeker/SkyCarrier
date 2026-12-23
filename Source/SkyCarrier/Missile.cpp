#include "Missile.h"

#include "Carrier.h"
#include "Components/StaticMeshComponent.h"
#include "Effects.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	constexpr float TrailLife = 3.2f;
}

AMissile::AMissile()
{
	PrimaryActorTick.bCanEverTick = true;
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cone(TEXT("/Engine/BasicShapes/Cone"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> FlameFinder(TEXT("/Game/Effects/M_Flame"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> TrailFinder(TEXT("/Game/Effects/NS_Trail"));
	static ConstructorHelpers::FObjectFinder<UNiagaraSystem> BlastFinder(TEXT("/Game/Effects/NS_Blast"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Model(TEXT("/Game/Models/Missile"));
	Blast = BlastFinder.Object;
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
	Flame = Add(TEXT("Flame"), Cone.Object);
	Flame->SetMaterial(0, FlameFinder.Object);
	Flame->SetRelativeLocationAndRotation(FVector(-2100, 0, 0), FRotator(90, 0, 0)); // tip backwards
	Flame->SetRelativeScale3D(FVector(1.7, 1.7, 21));
	Trail = CreateDefaultSubobject<UNiagaraComponent>("Trail");
	Trail->SetupAttachment(RootComponent);
	Trail->SetRelativeLocation(FVector(-1300, 0, 0));
	Trail->SetAsset(TrailFinder.Object);
	Trail->SetAutoActivate(false);
}

void AMissile::Init(ACarrier* InCarrier, int32 InId)
{
	Carrier = InCarrier;
	Id = InId;
	AddTickPrerequisiteActor(Carrier);
	Flame->CreateDynamicMaterialInstance(0)->SetVectorParameterValue("Color", IsInterceptor() ? FLinearColor(10, 18, 34) : FLinearColor(40, 17, 5));
	Effects::ShapeTrail(Trail, 260, TrailLife, FLinearColor(0.95f, 0.95f, 0.95f, 0.7f));
	Trail->Activate();
}

bool AMissile::IsLive() const { return Carrier && Carrier->Battle->body(Id); }

bool AMissile::IsInterceptor() const { return IsLive() && !Carrier->Battle->missile(Id); }

void AMissile::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (IsLive())
	{
		const flight::Body& Now = *Carrier->Battle->body(Id);
		Velocity = Centimetres(Now.velocity);
		SetActorLocationAndRotation(Centimetres(Now.at), Velocity.Rotation());
		if (!Carrier->Battle->rocket(Id)->burning())
		{
			// Only a glint left to follow it by once the motor is out.
			Flame->SetRelativeLocation(FVector(-1350, 0, 0));
			Flame->SetRelativeScale3D(FVector(0.6, 0.6, 5));
			if (Trail->IsActive()) { Trail->Deactivate(); }
		}
		return;
	}
	if (DeadTime == 0)
	{
		Body->SetVisibility(false);
		Flame->SetVisibility(false);
		Trail->Deactivate();
		Effects::Burst(this, Blast, GetActorLocation(), 0.6f, Velocity * 0.2);
	}
	DeadTime += DeltaSeconds;
	if (DeadTime > TrailLife)
	{
		Destroy();
	}
}
