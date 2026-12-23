#include "Wreck.h"

#include "Components/StaticMeshComponent.h"
#include "Effects.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"

AWreck::AWreck()
{
	PrimaryActorTick.bCanEverTick = true;
	RootComponent = Body = CreateDefaultSubobject<UStaticMeshComponent>("Body");
	Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	InitialLifeSpan = 40;
}

AWreck* AWreck::BreakOff(UStaticMeshComponent* Part, const FVector& Velocity, const FVector& Spin, float Drag, UNiagaraSystem* Blast)
{
	const FTransform Place = Part->GetComponentTransform();
	AWreck* Wreck = Part->GetWorld()->SpawnActor<AWreck>();
	Wreck->Body->SetStaticMesh(Part->GetStaticMesh());
	for (int32 I = 0; I < Part->GetNumMaterials(); ++I) { Wreck->Body->SetMaterial(I, Part->GetMaterial(I)); }
	Wreck->SetActorTransform(Place);
	Wreck->Velocity = Velocity;
	Wreck->Spin = Spin;
	Wreck->Drag = Drag;
	Wreck->Impact = Blast;
	Part->SetVisibility(false);
	return Wreck;
}

void AWreck::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	Velocity = (Velocity - FVector(0, 0, 981 * DeltaSeconds)) * FMath::Exp(-Drag * DeltaSeconds);
	const FBoxSphereBounds Shape = Body->GetStaticMesh()->GetBounds();
	const FVector Middle = GetActorTransform().TransformPosition(Shape.Origin);
	const FQuat Turn(Spin.GetSafeNormal(), Spin.Size() * DeltaSeconds);
	SetActorLocationAndRotation(Middle + Turn.RotateVector(GetActorLocation() - Middle) + Velocity * DeltaSeconds, Turn * GetActorQuat());
	if (Middle.Z < 5000) // shortcut: the ground is flat at 50 m, near enough for Seoul. Trace the terrain if wrecks fall on the hills in view.
	{
		if (Impact) { Effects::Burst(this, Impact, Middle, FMath::Clamp(Shape.SphereRadius * GetActorScale3D().GetMax() / 2500, 0.3f, 3.f), FVector::ZeroVector); }
		Body->SetVisibility(false, true); // whatever was hung on it goes too
		Destroy();
	}
}
