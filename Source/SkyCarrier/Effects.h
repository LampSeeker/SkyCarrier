#pragma once

#include "CoreMinimal.h"
#include "NiagaraComponent.h"
#include "NiagaraFunctionLibrary.h"
#include "NiagaraSystem.h"

/** The systems that Content/Python/build_effects.py makes in /Game/Effects. */
namespace Effects
{
/** A one-shot out of the pool. `Drift` in cm/s is the motion it inherits and loses to the air. */
inline void Burst(const UObject* Context, UNiagaraSystem* System, const FVector& At, float Scale, const FVector& Drift)
{
	// Activated by hand, so that the first tick already sees the parameters. Null when there are too many of them already.
	if (UNiagaraComponent* Made = UNiagaraFunctionLibrary::SpawnSystemAtLocation(Context, System, At, FRotator::ZeroRotator, FVector(1), true, false, ENCPoolMethod::AutoRelease))
	{
		Made->SetVariableFloat("User.Scale", Scale);
		Made->SetVariableVec3("User.Drift", Drift);
		Made->Activate();
	}
}

/** `Life` in seconds, `Width` in cm where it starts. It triples by the end. */
inline void ShapeTrail(UNiagaraComponent* Trail, float Width, float Life, const FLinearColor& Color)
{
	Trail->SetVariableFloat("User.Width", Width);
	Trail->SetVariableFloat("User.Life", Life);
	Trail->SetVariableLinearColor("User.Color", Color);
}
}
