#pragma once

#include "CoreMinimal.h"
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
	/** The radar scope, bow up. */
	void Scope(const class ACarrier* Ship, float X, float Y, float Radius);
	void Bar(const FString& Text, float Y, float Fraction, const FLinearColor& Color);

	UPROPERTY() TObjectPtr<UFont> Font;
};
