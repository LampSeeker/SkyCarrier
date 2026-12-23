#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Missile.generated.h"

class ACarrier;
class UNiagaraComponent;
class UNiagaraSystem;
class UStaticMeshComponent;

/** Shows one missile of the carrier's Battle, or an interceptor of its drones. */
UCLASS()
class AMissile : public AActor
{
	GENERATED_BODY()

public:
	AMissile();
	void Init(ACarrier* InCarrier, int32 InId);
	virtual void Tick(float DeltaSeconds) override;
	bool IsLive() const;
	bool IsInterceptor() const;
	int32 GetId() const { return Id; }

private:
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Body;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Flame;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UNiagaraComponent> Trail;
	UPROPERTY() TObjectPtr<UNiagaraSystem> Blast;
	UPROPERTY() TObjectPtr<ACarrier> Carrier;

	int32 Id = -1;
	float DeadTime = 0;
	FVector Velocity = FVector::ZeroVector;
};
