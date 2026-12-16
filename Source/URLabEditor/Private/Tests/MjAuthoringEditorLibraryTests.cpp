#include "Misc/AutomationTest.h"
#include "MjAuthoringEditorLibrary.h"
#include "Components/SceneComponent.h"
#include "Engine/Blueprint.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "Engine/SimpleConstructionScript.h"
#include "Engine/SCS_Node.h"
#include "Engine/World.h"
#include "Editor.h"
#include "Kismet2/KismetEditorUtilities.h"
#include "Misc/ScopeExit.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMjTemplateTransformTest, "MuJoCoUE.Authoring.TemplateTransformPropagation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FMjTemplateTransformTest::RunTest(const FString&)
{
	UBlueprint* BP = FKismetEditorUtilities::CreateBlueprint(AActor::StaticClass(), GetTransientPackage(),
		MakeUniqueObjectName(GetTransientPackage(), UBlueprint::StaticClass(), TEXT("TransformPropagation")),
		BPTYPE_Normal, UBlueprint::StaticClass(), UBlueprintGeneratedClass::StaticClass());
	USCS_Node* Node = BP->SimpleConstructionScript->CreateNode(USceneComponent::StaticClass(), TEXT("Body"));
	BP->SimpleConstructionScript->AddNode(Node);
	FKismetEditorUtilities::CompileBlueprint(BP);
	UWorld* World = UWorld::CreateWorld(EWorldType::EditorPreview, false);
	ON_SCOPE_EXIT { World->DestroyWorld(false); };
	AActor* Inherited = World->SpawnActor<AActor>(BP->GeneratedClass);
	AActor* Overridden = World->SpawnActor<AActor>(BP->GeneratedClass);
	if (!TestNotNull(TEXT("inherited actor"), Inherited) || !TestNotNull(TEXT("overridden actor"), Overridden)) return false;
	Overridden->GetRootComponent()->SetRelativeLocation(FVector(77, 0, 0));
	FString Error;
	const FTransform NewTransform(FRotator(0, 25, 0), FVector(30, 0, 0), FVector(2));
	TestTrue(TEXT("edit accepted"), UMjAuthoringEditorLibrary::SetBlueprintComponentRelativeTransform(
		Cast<USceneComponent>(Node->ComponentTemplate), NewTransform, Error));
	TestTrue(TEXT("inherited transform propagated"), Inherited->GetRootComponent()->GetRelativeTransform().Equals(NewTransform));
	TestEqual(TEXT("location override preserved"), Overridden->GetRootComponent()->GetRelativeLocation(), FVector(77, 0, 0));
	TestTrue(TEXT("unoverridden rotation propagated"), Overridden->GetRootComponent()->GetRelativeRotation().Equals(FRotator(0, 25, 0)));
	TestEqual(TEXT("unoverridden scale propagated"), Overridden->GetRootComponent()->GetRelativeScale3D(), FVector(2));
	TestTrue(TEXT("undo accepted"), GEditor->UndoTransaction(true));
	TestEqual(TEXT("undo restores inherited location"), Inherited->GetRootComponent()->GetRelativeLocation(), FVector::ZeroVector);
	TestEqual(TEXT("undo preserves override"), Overridden->GetRootComponent()->GetRelativeLocation(), FVector(77, 0, 0));
	TestTrue(TEXT("redo accepted"), GEditor->RedoTransaction());
	TestTrue(TEXT("redo restores inherited transform"), Inherited->GetRootComponent()->GetRelativeTransform().Equals(NewTransform));
	TestEqual(TEXT("redo preserves override"), Overridden->GetRootComponent()->GetRelativeLocation(), FVector(77, 0, 0));
	const FVector PreciseLocation(0.39563000000000004, -10.022, 24.778);
	TestTrue(TEXT("fractional transform accepted"), UMjAuthoringEditorLibrary::SetBlueprintComponentRelativeTransform(
		Cast<USceneComponent>(Node->ComponentTemplate), FTransform(PreciseLocation), Error));
	TestEqual(TEXT("stored location has no delta roundoff"), Cast<USceneComponent>(Node->ComponentTemplate)->GetRelativeLocation(), PreciseLocation);
	TestEqual(TEXT("inherited fractional location matches exactly"), Inherited->GetRootComponent()->GetRelativeLocation(), PreciseLocation);
	TestFalse(TEXT("instance rejected"), UMjAuthoringEditorLibrary::SetBlueprintComponentRelativeTransform(Inherited->GetRootComponent(), FTransform::Identity, Error));
	TestFalse(TEXT("null rejected"), UMjAuthoringEditorLibrary::SetBlueprintComponentRelativeTransform(nullptr, FTransform::Identity, Error));
	return true;
}
