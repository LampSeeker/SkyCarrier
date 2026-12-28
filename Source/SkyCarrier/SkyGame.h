#pragma once

#include "CoreMinimal.h"
#include "Team.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "SkyGame.generated.h"

class UFont;

UCLASS()
class ASkyGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	ASkyGameMode();
	virtual void StartPlay() override;

private:
	UPROPERTY() TObjectPtr<class UMaterialInterface> CityMaterial;
};

UCLASS()
class ASkyHUD : public AHUD
{
	GENERATED_BODY()

public:
	ASkyHUD();
	virtual void DrawHUD() override;

private:
	void Label(const FString& Text, float X, float Y, int32 Size, const FLinearColor& Color, bool bCentered = false);
	/** The radar scope, bow up: every track with its heading and the way it came, own drones and missiles on their way. */
	void Scope(const class ACarrier* Ship, float X, float Y, float Radius);
	void Bar(float X, float Y, float Width, float Fraction, const FLinearColor& Color);
	/** Left side: what the tactics network is thinking, as it thinks it, and what the fight is worth so far. */
	void Mind(const class ACarrier* Ship, int32 Friends, int32 Foes);
	/** Bottom right: what is left on board, and the ship from above with every bay of both wings. */
	void Stores(const class ACarrier* Ship, int32 Friends);
	/** Speed and height either side of the middle, and a box around everything that flies. */
	void Sights(const class ACarrier* Ship);
	/** Figures, all the same width. `Y` is the top. */
	void Readout(const FString& Text, float X, float Y, int32 Size, const FLinearColor& Color, bool bRight = false);
	void Stroke(const FVector2D& From, const FVector2D& To, const FLinearColor& Color, float Thickness); // DrawLine has no transparency
	/** The last half minute of a value as a filled curve, newest at the right edge. */
	void Trace(const TArray<float>& Values, float X, float Y, float Width, float Height, float Low, float High, const FLinearColor& Color);

	static constexpr int32 Samples = 121;
	static constexpr float SamplePeriod = 0.25f; // s
	struct FOpinion { double When; flight::Team::Thought Thought; };
	TMap<int32, FOpinion> Opinions; // the latest of every drone in a fight
	TArray<float> Odds[flight::Moves], Score;
	TArray<FString> Changes; // of mind, newest first
	double NextSample = 0;
	TMap<int32, TArray<FVector>> Paths; // where each track has been, once a second
	double NextPoint = 0;

	UPROPERTY() TObjectPtr<UFont> Font;
	UPROPERTY() TObjectPtr<UFont> Mono;
	float HelpUntil = 20; // world seconds
	bool bDebugPanel = false; // F5 toggles full internal debug telemetry
};
