#include "Misc/AutomationTest.h"
#include "MuJoCo/Convert/MjQuickConvertComponent.h"
#include "MuJoCoSpec/MJSpecPreview.h"
#include "MuJoCo/Render/MjRenderSceneAdapter.h"
#include "Render/URLabRenderScene.h"
#include "Engine/StaticMeshActor.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Misc/ScopeExit.h"
#include "mujoco/mujoco.h"

IMPLEMENT_COMPLEX_AUTOMATION_TEST(FMjQuickConvertVisualTest, "MuJoCoUE.QuickConvert.VisualAndCollision",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

void FMjQuickConvertVisualTest::GetTests(TArray<FString>& Names, TArray<FString>& Commands) const
{
	for (const TCHAR* Shape : {TEXT("Cube"), TEXT("Sphere"), TEXT("Cylinder"), TEXT("Cone")})
	{
		Names.Add(Shape);
		Commands.Add(Shape);
	}
}

bool FMjQuickConvertVisualTest::RunTest(const FString& Shape)
{
	UWorld* World = UWorld::CreateWorld(EWorldType::Editor, false);
	GEngine->CreateNewWorldContext(EWorldType::Editor).SetCurrentWorld(World);
	ON_SCOPE_EXIT
	{
		MJSpecPreview::Clear(*World);
		World->DestroyWorld(false);
		GEngine->DestroyWorldContext(World);
	};
	AStaticMeshActor* Actor = World->SpawnActor<AStaticMeshActor>();
	UStaticMeshComponent* Source = Actor->GetStaticMeshComponent();
	const FString MeshPath = FString::Printf(TEXT("/Engine/BasicShapes/%s.%s"), *Shape, *Shape);
	UStaticMesh* MeshAsset = LoadObject<UStaticMesh>(nullptr, *MeshPath);
	if (!TestNotNull(TEXT("source primitive asset"), MeshAsset)) return false;
	Source->SetStaticMesh(MeshAsset);
	Actor->SetActorTransform(FTransform(FRotator(0,30,0), FVector(25,40,100), FVector(2,3,.2)));
	UMjQuickConvertComponent* Quick = NewObject<UMjQuickConvertComponent>(Actor);
	Actor->AddInstanceComponent(Quick);
	Quick->RegisterComponent();
	FString Error;
	mjSpec* Spec = mj_makeSpec();
	ON_SCOPE_EXIT { mj_deleteSpec(Spec); };
	if (!TestTrue(TEXT("convert full visual and collision"), UMjQuickConvertComponent::AuthorConvertedBody(
		*Actor, Spec, TEXT("test_"), Quick->GetConvertSettings(), Error))) { AddError(Error); return false; }
	mjModel* Model = mj_compile(Spec, nullptr);
	if (!TestNotNull(TEXT("compiled model"), Model)) { AddError(UTF8_TO_TCHAR(mjs_getError(Spec))); return false; }
	ON_SCOPE_EXIT { mj_deleteModel(Model); };
	const int Visual = mj_name2id(Model, mjOBJ_GEOM, "test_Geom_0_visual");
	const int Collision = mj_name2id(Model, mjOBJ_GEOM, "test_Geom_0_collision_0");
	if (!TestTrue(TEXT("both representations present"), Visual >= 0 && Collision >= 0)) return false;
	TestEqual(TEXT("visible group"), Model->geom_group[Visual], 2);
	TestEqual(TEXT("hidden collision group"), Model->geom_group[Collision], 3);
	TestEqual(TEXT("visual cannot initiate contact"), Model->geom_contype[Visual], 0);
	TestEqual(TEXT("visual cannot receive contact"), Model->geom_conaffinity[Visual], 0);
	TestEqual(TEXT("same moving body"), Model->geom_bodyid[Visual], Model->geom_bodyid[Collision]);
	const int Mesh = Model->geom_dataid[Visual];
	// Native MuJoCo faces are CCW relative to their outward normals. A visible
	// component/bounds check alone misses a mesh whose exterior is backface-culled.
	for (int Face = 0; Face < Model->mesh_facenum[Mesh]; ++Face)
	{
		const int Offset = 3 * (Model->mesh_faceadr[Mesh] + Face);
		auto Position = [&](int Corner)
		{
			const float* P = Model->mesh_vert + 3 * (Model->mesh_vertadr[Mesh] + Model->mesh_face[Offset+Corner]);
			return FVector(P[0], P[1], P[2]);
		};
		const float* N = Model->mesh_normal + 3 * (Model->mesh_normaladr[Mesh] + Model->mesh_facenormal[Offset]);
		TestTrue(TEXT("native face winding agrees with outward normal"), FVector::DotProduct(
			FVector::CrossProduct(Position(1)-Position(0), Position(2)-Position(0)), FVector(N[0], N[1], N[2])) > 0);
	}
	TestTrue(TEXT("visual UVs retained"), Model->mesh_texcoordnum[Mesh] > 0);
	TestTrue(TEXT("visual normals retained"), Model->mesh_normalnum[Mesh] > 0);
	// Removing only the visual must leave the mass and principal inertia unchanged.
	mjs_delete(Spec, mjs_findElement(Spec, mjOBJ_GEOM, "test_Geom_0_visual"));
	mjModel* CollisionOnly = mj_compile(Spec, nullptr);
	if (!TestNotNull(TEXT("collision-only baseline"), CollisionOnly)) return false;
	ON_SCOPE_EXIT { mj_deleteModel(CollisionOnly); };
	const int Body = Model->geom_bodyid[Visual];
	TestEqual(TEXT("no added visual mass"), Model->body_mass[Body], CollisionOnly->body_mass[Body]);
	for (int Axis = 0; Axis < 3; ++Axis)
		TestEqual(TEXT("no added visual inertia"), Model->body_inertia[3*Body+Axis], CollisionOnly->body_inertia[3*Body+Axis]);
	// Exercise the same model adapter and renderer used by the runtime handoff.
	mjData* Data = mj_makeData(Model);
	ON_SCOPE_EXIT { mj_deleteData(Data); };
	mj_forward(Model, Data);
	FMjRenderSceneAdapter Adapter;
	FRenderScene Scene;
	FRenderSceneResources Resources;
	FRenderFrame Frame;
	if (!TestTrue(TEXT("extract converted model"), Adapter.Extract(Model, Data, TEXT("quick-test"),
		7, -1, false, nullptr, Scene, Resources, Error))) { AddError(Error); return false; }
	const FRenderMeshResource& VisualResource = Resources.Meshes[Scene.Geoms[Visual].MeshResourceIndex];
	for (int Triangle = 0; Triangle < VisualResource.Triangles.Num(); Triangle += 3)
	{
		const int A = VisualResource.Triangles[Triangle];
		const int B = VisualResource.Triangles[Triangle+1];
		const int C = VisualResource.Triangles[Triangle+2];
		TestTrue(TEXT("rendered exterior has Unreal clockwise winding"), FVector::DotProduct(
			FVector::CrossProduct(VisualResource.Positions[B]-VisualResource.Positions[A],
				VisualResource.Positions[C]-VisualResource.Positions[A]), VisualResource.Normals[A]) < 0);
	}
	if (!TestTrue(TEXT("extract body poses"), Adapter.FrameFromData(Data, 0, Frame, Error))) return false;
	AURLabRenderScene* View = World->SpawnActor<AURLabRenderScene>();
	if (!TestTrue(TEXT("install unified render scene"), View->InstallScene(
		FRenderSceneInstallPayload(MoveTemp(Scene), MoveTemp(Resources), MoveTemp(Frame)),
		FRenderSceneInstallOptions(), Error))) { AddError(Error); return false; }
	Quick->SetSourceMeshesHiddenInGame(true);
	TestTrue(TEXT("original hidden as at BeginPlay"), Source->bHiddenInGame);
	int Visible = 0;
	for (int Index = 0; Index < View->GetScene().Geoms.Num(); ++Index)
	{
		if (View->GetScene().Geoms[Index].Group == 2)
		{
			TestTrue(TEXT("replacement remains visible"), View->IsGeomVisible(Index));
			UPrimitiveComponent* Rendered = View->GetGeomComponent(Index);
			if (TestNotNull(TEXT("replacement mesh component"), Rendered))
			{
				TestTrue(TEXT("placement retained"), Rendered->Bounds.Origin.Equals(Source->Bounds.Origin, .1));
				TestTrue(TEXT("nonuniform scale and rotation retained"), Rendered->Bounds.BoxExtent.Equals(Source->Bounds.BoxExtent, .1));
			}
			++Visible;
		}
		else TestFalse(TEXT("collision hull remains hidden"), View->IsGeomVisible(Index));
	}
	TestEqual(TEXT("one visible replacement"), Visible, 1);
	View->Destroy();
	Quick->SetSourceMeshesHiddenInGame(false);
	if (!TestTrue(TEXT("preview compiles converted scene"), MJSpecPreview::Rebuild(*World, Error)))
	{ AddError(Error); return false; }
	TestTrue(TEXT("editable source stays visible"), Source->IsVisible() && !Source->bHiddenInGame);
	for (TActorIterator<AURLabRenderScene> It(World); It; ++It)
		TestEqual(TEXT("preview does not double draw source"), It->NumBuiltGeoms(), 0);
	return true;
}
