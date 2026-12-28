#pragma once

#include "Captain.h"
#include "CoreMinimal.h"
#include "FlightModel.h"
#include "GameFramework/Pawn.h"
#include "Carrier.generated.h"

class ADrone;
class UNiagaraComponent;
class UNiagaraSystem;
class AStaticMeshActor;
class UCameraComponent;
class UInstancedStaticMeshComponent;
class USpringArmComponent;
class UStaticMeshComponent;

inline flight::Vec Metres(const FVector& V) { return { V.X / 100, V.Y / 100, V.Z / 100 }; }
inline FVector Centimetres(const flight::Vec& V) { return FVector(V.x, V.y, V.z) * 100; }

/** Shield and hull bookkeeping, free of any world so it can be tested alone. */
struct FCarrierDefense
{
	float Hull = 100;
	float Energy = 100;
	bool bShield = false;

	void ToggleShield();
	/** Returns true when the shield took the hit. */
	bool Hit(float Damage);
	void Tick(float DeltaSeconds);
};

UCLASS()
class ACarrier : public APawn
{
	GENERATED_BODY()

public:
	ACarrier();
	virtual void Tick(float DeltaSeconds) override;

	void LaunchDrones();
	void StartWave();
	/** With -InterceptLab: twelve missiles from three sides, 8 km out, instead of a wave. */
	void StartSalvo();
	void TakeHit(float Damage);
	/** Calls every wing home, or sends them out again. */
	void Recall(bool bHome);
	/** Orders the selected wing, or all of them. An interception goes for the enemy group nearest the middle of the view. */
	void OrderWings(flight::Mission Mission);

	/** Where drone Slot hangs under the wing, relative to the carrier. */
	static FTransform BaySlot(int32 Slot);

	/** The piece of the ship, 0 to 6 from the left tip to the right one, that Y (cm, ship axes) belongs to. */
	static int32 SectionAt(double Y);
	bool IsTorn(int32 Section) const { return bTorn[Section]; }

	FCarrierDefense Defense;
	FVector Velocity = FVector::ZeroVector;
	static constexpr int32 MaxStock = 80;
	int32 Stock = MaxStock;
	int32 Wave = 0;
	static constexpr int32 Wings = flight::Formation / 8;
	int32 Selected = -1; // wing the player's orders go to, -1 for all
	bool bRecall = false;
	bool bAutoLaunch = false;
	bool bAutoHelm = false;
	bool bInterceptLab = false;
	float Throttle = 0.4f;
	TUniquePtr<flight::FlightModel> Flight;
	TUniquePtr<flight::Battle> Battle; // both sides of it. The enemy's ship has none, it takes part in this one
	UPROPERTY() TObjectPtr<ACarrier> Rival; // the enemy's ship in a duel
	UPROPERTY() TObjectPtr<ACarrier> Foe;   // on the enemy's ship: the player's
	int32 Outcome = 0; // of a duel: 1 won, -1 lost

protected:
	virtual void BeginPlay() override;

private:
	void MeetRival();
	/** The enemy's captain at work. */
	void Sail(float DeltaSeconds);
	flight::Ship AsShip() const;
	void ReadInput(float DeltaSeconds);
	void Fly(float DeltaSeconds);
	void ReleaseOne();
	void Fight(float DeltaSeconds);
	void UpdateTerrain();
	TMap<FIntPoint, FVector2D> TerrainCells; // height in metres, sample expiry
	int32 TerrainCursor = 0;
	void ShowMissile(int32 Id);
	void ShowGun(const FVector& End);
	void ShowRounds();
	/** A piece goes with its engines, its drones and its share of the lift. */
	void BreakOff(int32 Section);
	/** Wrecked engines lose their rotors and burn, then the wing tips go, then a lost ship comes apart. */
	void ShowDamage(float DeltaSeconds);
	void UpdateChaseCam(class APlayerController* PC, float DeltaSeconds);

	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Hull;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UInstancedStaticMeshComponent> Docked;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Shield;
	UPROPERTY(VisibleAnywhere) TObjectPtr<USpringArmComponent> Boom;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UCameraComponent> Camera;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> GunBeam;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UInstancedStaticMeshComponent> Tracers[2]; // own, hostile
	UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Props;

	UPROPERTY() TObjectPtr<UNiagaraComponent> Fires[flight::FlightModel::Engines];
	UPROPERTY() TArray<TObjectPtr<UNiagaraComponent>> Stumps; // burning edges where a piece came off
	UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Sections;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> Plate;
	UPROPERTY() TObjectPtr<class AWreck> Core;
	bool bTorn[7] = {};
	UPROPERTY() TObjectPtr<UNiagaraSystem> BlastEffect;
	UPROPERTY() TObjectPtr<UNiagaraSystem> HitEffect;
	UPROPERTY() TObjectPtr<UNiagaraSystem> BurnEffect;

	UPROPERTY() TObjectPtr<AStaticMeshActor> Sea;
	UPROPERTY() TObjectPtr<UMaterialInterface> HostileMaterial;

	FVector2D Steer = FVector2D::ZeroVector; // turn, climb
	float PropAngle[16] = {};
	float Flash = 0;
	bool bViewSet = false;
	flight::Captain Captain;
	int32 Pending = 0;
	int32 Released = 0;
	float ReleaseTimer = 0;
	UPROPERTY() TMap<int32, TObjectPtr<ADrone>> Drones; // by their number in the battle
	UPROPERTY() TObjectPtr<class ACameraActor> ChaseCam;
	int32 ChaseDroneId = -1;
	float GunTime = 0;
	float LostTime = 0, NextBlast = 0; // seconds since the ship was lost, until the next explosion on it
};
