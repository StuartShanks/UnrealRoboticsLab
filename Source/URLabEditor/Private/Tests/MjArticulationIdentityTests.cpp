#include "Misc/AutomationTest.h"
#include "Misc/ScopeExit.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCoSpec/MJSpecPreview.h"
#include "MuJoCoSpec/MJXmlImporterExporter.h"
#include "Render/URLabRenderScene.h"
#include "Engine/Blueprint.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Tests/AutomationEditorCommon.h"
#include "EngineUtils.h"
#include "Editor.h"
#include "Subsystems/EditorActorSubsystem.h"
#include "Kismet2/KismetEditorUtilities.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMjArticulationIdentityTest, "MuJoCoUE.Articulation.InstanceIdentity",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FMjArticulationIdentityTest::RunTest(const FString&)
{
    UWorld* World = FAutomationEditorCommonUtils::CreateNewMap();
    ON_SCOPE_EXIT
    {
        MJSpecPreview::Clear(*World);
        FAutomationEditorCommonUtils::CreateNewMap();
    };
    UBlueprint* BP = FKismetEditorUtilities::CreateBlueprint(AMjArticulation::StaticClass(), CreatePackage(TEXT("/Game/URLabIdentityTest")),
        MakeUniqueObjectName(GetTransientPackage(), UBlueprint::StaticClass(), TEXT("IdentityTest")),
        BPTYPE_Normal, UBlueprint::StaticClass(), UBlueprintGeneratedClass::StaticClass());
    FString Error;
    const FString Xml = TEXT("<mujoco><asset><mesh name='tetra' vertex='0 0 0 .1 0 0 0 .1 0 0 0 .1' face='0 2 1 0 1 3 0 3 2 1 2 3'/></asset><worldbody><body name='body'><geom name='mesh' type='mesh' mesh='tetra'/></body></worldbody></mujoco>");
    if (!TestTrue(TEXT("import shared mesh fixture"), FMJXmlImporterExporter::ImportXMLToBlueprintSCS(Xml, BP, nullptr, Error))) return false;
    FKismetEditorUtilities::CompileBlueprint(BP);
    auto* First = World->SpawnActor<AMjArticulation>(BP->GeneratedClass);
    auto* Second = World->SpawnActor<AMjArticulation>(BP->GeneratedClass);
    TestTrue(TEXT("placed instances have distinct nonempty IDs"), !First->ActorId.IsEmpty() && !Second->ActorId.IsEmpty() && First->ActorId != Second->ActorId);
    First->ActorId = TEXT("custom_robot");
    auto* Copy = Cast<AMjArticulation>(GEditor->GetEditorSubsystem<UEditorActorSubsystem>()->DuplicateActor(First, World, FVector(100,0,0)));
    if (!TestNotNull(TEXT("actual editor duplicate"), Copy)) return false;
    TestTrue(TEXT("duplicate receives its own ID"), !Copy->ActorId.IsEmpty() && Copy->ActorId != First->ActorId);
    TestEqual(TEXT("source custom ID preserved"), First->ActorId, FString(TEXT("custom_robot")));
    const FString CopyId = Copy->ActorId;
    Copy->RerunConstructionScripts();
    TestEqual(TEXT("construction retains assigned ID"), Copy->ActorId, CopyId);
    // Simulate an older saved level: bypass lifecycle hooks with conflicting/empty values.
    Second->ActorId = First->ActorId;
    Copy->ActorId.Empty();
    if (!TestTrue(TEXT("legacy duplicate mesh names compile and render"), MJSpecPreview::Rebuild(*World, Error)))
    { AddError(Error); return false; }
    TSet<FString> Ids{First->ActorId, Second->ActorId, Copy->ActorId};
    TestEqual(TEXT("legacy level repaired"), Ids.Num(), 3);
    TestFalse(TEXT("no empty instance namespace"), Ids.Contains(FString()));
    AURLabRenderScene* View = nullptr;
    for (TActorIterator<AURLabRenderScene> It(World); It; ++It) View = *It;
    if (!TestNotNull(TEXT("unified preview"), View)) return false;
    TestEqual(TEXT("all three mesh instances built"), View->NumBuiltGeoms(), 3);
    for (int Index = 0; Index < 3; ++Index)
        TestTrue(TEXT("each robot mesh visible"), View->IsGeomVisible(Index));
    const FString StableId = First->ActorId;
    if (!TestTrue(TEXT("second compilation succeeds"), MJSpecPreview::Rebuild(*World, Error))) return false;
    TestEqual(TEXT("compilation retains instance ID"), First->ActorId, StableId);
    auto* Defaults = BP->GeneratedClass->GetDefaultObject<AMjArticulation>();
    Defaults->EnsureUniqueActorId();
    TestTrue(TEXT("Blueprint defaults have no generated instance ID"), Defaults->ActorId.IsEmpty());
    return true;
}
