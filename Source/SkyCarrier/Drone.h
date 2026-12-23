#pragma once

#include "Battle.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Drone.generated.h"

class ACarrier;
class UStaticMeshComponent;

/** Shows one drone of the carrier's Battle, own or hostile. It decides nothing itself. */
UCLASS()
class ADrone : public AActor
{
	GENERATED_BODY()

public:
	ADrone();
	void Init(ACarrier* InCarrier, int32 InId);
	virtual void Tick(float DeltaSeconds) override;
	bool IsAlive() const { return State() != nullptr; }
	float GetFold() const { return Fold; }
	flight::Role GetRole() const { return State() ? State()->order.role : flight::Role::Form; }
	int32 GetId() const { return Id; }
	int32 GetWing() const { return Wing; }
	/** This drone's place in the formation around the ship. */
	FVector Post() const;

	bool bHostile = false;

private:
	/** Null once it is shot down. */
	const flight::Drone* State() const;
	void SetFold(float NewFold);
	void Glow(UStaticMeshComponent* Component, const FLinearColor& Color);

	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Hull;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> WingL;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> WingR;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Trail;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Blast;
	UPROPERTY() TObjectPtr<ACarrier> Carrier;
	UPROPERTY() TObjectPtr<UMaterialInterface> HostileMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> GlowMaterial;

	int32 Id = -1;
	int32 Wing = 0;
	float Fold = 1; // 0 spread, 1 folded over the back
	float DeadTime = 0;
};
