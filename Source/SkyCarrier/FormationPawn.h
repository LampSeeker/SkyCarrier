#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "FormationChoice.h"
#include "SurveyTeam.h"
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
	formation::survey::Exercise Survey;
	formation::team::Mission Team;
	flight::MotionAudit Motion;
	bool bTeam = false;
	int32 ProtocolIndex = 0;
	bool bChoice = false;
	int32 Selector = 2;
	bool Finished() const { return bTeam ? Team.done(Course) : bChoice ? Survey.done(Course) : Course.done(); }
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
