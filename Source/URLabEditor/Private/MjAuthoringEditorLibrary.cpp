#include "MjAuthoringEditorLibrary.h"
#include "Components/SceneComponent.h"
#include "Engine/Blueprint.h"
#include "Editor.h"
#include "Kismet2/BlueprintEditorUtils.h"
#include "Kismet2/ComponentEditorUtils.h"
#include "ScopedTransaction.h"

bool UMjAuthoringEditorLibrary::SetBlueprintComponentRelativeTransform(
	USceneComponent* Component, const FTransform& Transform, FString& OutError)
{
	OutError.Reset();
	UClass* OwnerClass = Component ? Component->GetTypedOuter<UClass>() : nullptr;
	UBlueprint* Blueprint = OwnerClass ? UBlueprint::GetBlueprintFromClass(OwnerClass) : nullptr;
	if (!GEditor || GEditor->PlayWorld || !Component || !Component->IsTemplate() || !Blueprint)
	{
		OutError = TEXT("Requires a Blueprint component template in an idle editor.");
		return false;
	}
	if (!Transform.IsValid())
	{
		OutError = TEXT("Transform must be finite with a normalized rotation.");
		return false;
	}
	const FVector OldLocation = Component->GetRelativeLocation();
	const FRotator OldRotation = Component->GetRelativeRotation();
	const FVector OldScale = Component->GetRelativeScale3D();
	const FScopedTransaction Transaction(NSLOCTEXT("URLab", "EditComponentTransform", "Edit Blueprint Component Transform"));
	Blueprint->Modify();
	Component->SetFlags(RF_Transactional);
	Component->Modify();
	Component->SetRelativeTransform(Transform);
	// Like the native Details panel, avoid delta-transform roundoff in the stored default.
	Component->SetRelativeLocation_Direct(Transform.GetTranslation());
	// Reuse the Details panel's instance propagation, including override and undo handling.
	auto Propagate = [Component](FName Name, const auto& OldValue, const auto& NewValue)
	{
		TSet<USceneComponent*> UpdatedInstances;
		FComponentEditorUtils::PropagateDefaultValueChange(Component,
			FindFProperty<FProperty>(USceneComponent::StaticClass(), Name), OldValue, NewValue, UpdatedInstances);
	};
	Propagate(USceneComponent::GetRelativeLocationPropertyName(), OldLocation, Component->GetRelativeLocation());
	Propagate(USceneComponent::GetRelativeRotationPropertyName(), OldRotation, Component->GetRelativeRotation());
	Propagate(USceneComponent::GetRelativeScale3DPropertyName(), OldScale, Component->GetRelativeScale3D());
	Component->PostEditChange();
	FBlueprintEditorUtils::MarkBlueprintAsModified(Blueprint);
	return true;
}
