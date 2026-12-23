#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Wreck.generated.h"

class UNiagaraSystem;
class UStaticMeshComponent;

/** Something torn off: it keeps its speed, tumbles about its own middle and falls until it hits the ground. */
UCLASS()
class AWreck : public AActor
{
	GENERATED_BODY()

public:
	AWreck();
	/** Takes the place of `Part`, which is hidden. Velocity in cm/s, spin in rad/s about a world axis, drag in 1/s. */
	static AWreck* BreakOff(UStaticMeshComponent* Part, const FVector& Velocity, const FVector& Spin, float Drag, UNiagaraSystem* Blast);
	virtual void Tick(float DeltaSeconds) override;

	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Body;
	FVector Velocity, Spin;
	float Drag = 0;

private:
	UPROPERTY() TObjectPtr<UNiagaraSystem> Impact;
};
