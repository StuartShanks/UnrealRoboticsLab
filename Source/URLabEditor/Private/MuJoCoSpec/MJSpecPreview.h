#pragma once
#include "CoreMinimal.h"
class UWorld;

/** Editor-only producer of the same neutral scene used during Play. */
namespace MJSpecPreview
{
	void Start();
	void Stop();
	void SetPlaySessionActive(bool bActive);
	bool Rebuild(UWorld& World, FString& OutError);
	void Clear(UWorld& World);
}
