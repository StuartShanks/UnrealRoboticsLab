#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "MjAuthoringEditorLibrary.generated.h"

class USceneComponent;

/** Editor authoring operations shared by scripting and interactive tools. */
UCLASS()
class URLABEDITOR_API UMjAuthoringEditorLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()
public:
	/** Set a Blueprint component template's parent-relative transform (Unreal cm).
	 * Updates existing instances inheriting each old transform property, preserves
	 * instance overrides, and records a single undo transaction. Editor only.
	 * Does not compile/save the Blueprint or step a simulation.
	 */
	UFUNCTION(BlueprintCallable, Category="MuJoCo|Editor Authoring")
	static bool SetBlueprintComponentRelativeTransform(USceneComponent* Component,
		const FTransform& Transform, FString& OutError);
};
