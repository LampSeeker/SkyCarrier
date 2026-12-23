#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Missile.generated.h"

class ACarrier;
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
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Trail;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Blast;
	UPROPERTY() TObjectPtr<UMaterialInterface> GlowMaterial;
	UPROPERTY() TObjectPtr<ACarrier> Carrier;

	int32 Id = -1;
	float BlastTime = 0;
};
