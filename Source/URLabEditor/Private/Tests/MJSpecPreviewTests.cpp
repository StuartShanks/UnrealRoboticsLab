#include "Misc/AutomationTest.h"
#include "MuJoCoSpec/MJSpecPreview.h"
#include "MuJoCoSpec/MJXmlImporterExporter.h"
#include "MuJoCoSpec/MJSceneComponents.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "Render/URLabRenderScene.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Editor.h"
#include "Kismet2/KismetEditorUtilities.h"
#include "Engine/Blueprint.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "Misc/ScopeExit.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMJSpecEditorPreviewTest, "MuJoCoUE.EditorPreview.Lifecycle",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FMJSpecEditorPreviewTest::RunTest(const FString&)
{
	for (EWorldType::Type Type : {EWorldType::Editor, EWorldType::EditorPreview})
	{
		UWorld* World = UWorld::CreateWorld(Type, false);
		if (!TestNotNull(TEXT("preview world"), World)) return false;
		GEngine->CreateNewWorldContext(Type).SetCurrentWorld(World);
		ON_SCOPE_EXIT
		{
			MJSpecPreview::Clear(*World);
			World->DestroyWorld(false);
			GEngine->DestroyWorldContext(World);
		};
		UBlueprint* Blueprint = FKismetEditorUtilities::CreateBlueprint(AMjArticulation::StaticClass(), GetTransientPackage(),
			MakeUniqueObjectName(GetTransientPackage(), UBlueprint::StaticClass(), TEXT("PreviewTest")),
			BPTYPE_Normal, UBlueprint::StaticClass(), UBlueprintGeneratedClass::StaticClass());
		FString Error;
		const FString Xml = TEXT("<mujoco><asset><mesh name='tetra' vertex='0 0 0 .1 0 0 0 .1 0 0 0 .1' face='0 2 1 0 1 3 0 3 2 1 2 3'/></asset><worldbody><light/><body name='body'><joint type='hinge'/><geom name='box' type='box' size='.1 .1 .1' mass='1'/><geom name='mesh' type='mesh' mesh='tetra' pos='.3 0 0' mass='1'/></body></worldbody></mujoco>");
		if (!TestTrue(TEXT("author fixture"), FMJXmlImporterExporter::ImportXMLToBlueprintSCS(Xml, Blueprint, nullptr, Error))) return false;
		FKismetEditorUtilities::CompileBlueprint(Blueprint);
		AMjArticulation* Actor = World->SpawnActor<AMjArticulation>(Blueprint->GeneratedClass);
		auto FindView = [&]() -> AURLabRenderScene*
		{
			for (TActorIterator<AURLabRenderScene> It(World); It; ++It) return *It;
			return nullptr;
		};
		auto CheckBuild = [&]() -> AURLabRenderScene*
		{
			if (!MJSpecPreview::Rebuild(*World, Error)) { AddError(Error); return nullptr; }
			AURLabRenderScene* View = FindView();
			if (TestNotNull(TEXT("neutral scene created before Play"), View))
			{
				TestEqual(TEXT("primitive and mesh geometry"), View->NumBuiltGeoms(), 2);
				TestTrue(TEXT("geom visible"), View->IsGeomVisible(0));
				TestTrue(TEXT("mesh visible"), View->IsGeomVisible(1));
				TestEqual(TEXT("editor lighting preserved"), View->GetScene().Lights.Num(), 0);
				TestTrue(TEXT("preview not saved or duplicated"), View->HasAllFlags(RF_Transient | RF_DuplicateTransient));
				TestTrue(TEXT("preview editor-only"), View->IsEditorOnly());
			}
			return View;
		};
		AURLabRenderScene* View = CheckBuild();
		if (!View || !View->GetGeomComponent(0)) return false;
		const FVector Before = View->GetGeomComponent(0)->GetComponentLocation();
		Actor->SetActorLocation(FVector(25, 0, 0));
		View = CheckBuild();
		if (!View) return false;
		TestTrue(TEXT("placement reflected in preview"), View->GetGeomComponent(0)->GetComponentLocation().Equals(Before + FVector(25,0,0), .01));
		TArray<UMJGeomComponent*> Geoms;
		Actor->GetComponents(Geoms);
		Geoms[0]->Spec.Size = {20, 10, 10};
		Geoms[0]->Spec.bOverride_Size = true;
		View = CheckBuild();
		if (!View) return false;
		TestTrue(TEXT("size edit reflected in neutral scene"), FMath::IsNearlyEqual(View->GetScene().Geoms[0].SizeCm.X, 20.0));
		int32 Count = 0;
		for (TActorIterator<AURLabRenderScene> It(World); It; ++It) ++Count;
		TestEqual(TEXT("rebuild replaces rather than duplicates"), Count, 1);
		for (int32 Cycle = 0; Cycle < 2; ++Cycle)
		{
			MJSpecPreview::SetPlaySessionActive(true);
			TestNull(TEXT("preview released before PIE duplication"), FindView());
			MJSpecPreview::SetPlaySessionActive(false);
			if (!CheckBuild()) return false;
		}
		Geoms[0]->Spec.Size = {-1, 10, 10};
		TestFalse(TEXT("invalid edit rejected"), MJSpecPreview::Rebuild(*World, Error));
		TestNull(TEXT("invalid edit removes stale preview"), FindView());
	}
	return true;
}
