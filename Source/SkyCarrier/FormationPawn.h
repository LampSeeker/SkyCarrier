#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "FormationLab.h"
#include "FormationPawn.generated.h"

class UStaticMeshComponent;

UCLASS()
class AFormationPawn : public APawn
{
	GENERATED_BODY()
public:
	AFormationPawn();
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;
	void Restart();
	formation::Course Course{900000};
	unsigned Seed = 900000;
	int32 ModeIndex = 0;
	bool bStress = false, bFrozen = false;
	formation::Mode ObservationMode() const;
	FVector WorldPoint(const flight::Vec& Point) const;

private:
	double Accumulator = 0;
	void Refresh();
	UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Planes;
	UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Towers;
};
