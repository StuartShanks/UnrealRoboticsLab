#include "MJSpecPreview.h"
#include "Editor.h"
#include "TickableEditorObject.h"
#include "EngineUtils.h"
#include "Components/SceneComponent.h"
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Authoring/MjAuthoringCompiler.h"
#include "MuJoCo/Convert/MjQuickConvertComponent.h"
#include "MuJoCo/Render/MjRenderSceneAdapter.h"
#include "MuJoCoSpec/MJModelComponent.h"
#include "Render/RenderWorldSubsystem.h"
#include "Render/URLabRenderScene.h"
#include "UObject/UObjectIterator.h"
#include "UObject/UObjectGlobals.h"
#include "URLabEditorLogging.h"

namespace
{
struct FPreview
{
	FURLabRenderProducerRegistration Registration;
	uint32 Fingerprint = 0;
	uint64 Revision = 0;
};
TMap<TWeakObjectPtr<UWorld>, FPreview> Previews;
bool bBuilding = false;
bool bPlaying = false;
uint64 EditRevision = 1;

bool IsPreviewWorld(const UWorld* World)
{
	return World && (World->WorldType == EWorldType::Editor || World->WorldType == EWorldType::EditorPreview);
}

void ClearAll()
{
	TArray<TWeakObjectPtr<UWorld>> Worlds;
	Previews.GetKeys(Worlds);
	for (auto World : Worlds) if (World.IsValid()) MJSpecPreview::Clear(*World.Get());
	Previews.Empty();
}

// Property events cover spec fields; the fingerprint also covers viewport drags,
// component reconstruction, actor placement/deletion and Blueprint preview actors.
class FPreviewTicker final : public FTickableEditorObject
{
public:
	double NextUpdate = 0;
	virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(FMJSpecPreview, STATGROUP_Tickables); }
	virtual bool IsTickable() const override { return !IsRunningCommandlet() && !bBuilding && !bPlaying; }
	virtual void Tick(float) override
	{
		if (GIsSavingPackage || IsGarbageCollecting() || FPlatformTime::Seconds() < NextUpdate) return;
		NextUpdate = FPlatformTime::Seconds() + 0.25;
		TMap<UWorld*, TSet<AActor*>> Worlds;
		for (TObjectIterator<UMJModelComponent> It; It; ++It)
		{
			AActor* Owner = It->GetOwner();
			if (!It->IsTemplate() && It->IsRegistered() && Owner && !Owner->IsActorBeingDestroyed()
				&& IsPreviewWorld(Owner->GetWorld())) Worlds.FindOrAdd(Owner->GetWorld()).Add(Owner);
		}
		for (TObjectIterator<UMjQuickConvertComponent> It; It; ++It)
		{
			AActor* Owner = It->GetOwner();
			if (!It->IsTemplate() && It->IsRegistered() && Owner && !Owner->IsActorBeingDestroyed()
				&& IsPreviewWorld(Owner->GetWorld())) Worlds.FindOrAdd(Owner->GetWorld()).Add(Owner);
		}
		TArray<TWeakObjectPtr<UWorld>> Removed;
		for (const auto& Pair : Previews) if (!Worlds.Contains(Pair.Key.Get())) Removed.Add(Pair.Key);
		for (auto World : Removed)
		{
			if (World.IsValid()) MJSpecPreview::Clear(*World.Get());
			else Previews.Remove(World);
		}
		for (const auto& Pair : Worlds)
		{
			uint32 Fingerprint = 0;
			for (AActor* Actor : Pair.Value)
			{
				Fingerprint = HashCombine(Fingerprint, GetTypeHash(Actor));
				for (UActorComponent* Component : Actor->GetComponents())
				{
					Fingerprint = HashCombine(Fingerprint, GetTypeHash(Component));
					if (USceneComponent* Scene = Cast<USceneComponent>(Component))
					{
						Fingerprint = HashCombine(Fingerprint, GetTypeHash(Scene->GetComponentLocation()));
						Fingerprint = HashCombine(Fingerprint, GetTypeHash(Scene->GetComponentQuat()));
						Fingerprint = HashCombine(Fingerprint, GetTypeHash(Scene->GetComponentScale()));
					}
				}
			}
			FPreview& Entry = Previews.FindOrAdd(Pair.Key);
			if (Entry.Fingerprint == Fingerprint && Entry.Revision == EditRevision) continue;
			FString Error;
			if (!MJSpecPreview::Rebuild(*Pair.Key, Error))
				UE_LOG(LogURLabEditor, Warning, TEXT("mjSpec editor preview: %s"), *Error);
			FPreview& Updated = Previews.FindOrAdd(Pair.Key);
			Updated.Fingerprint = Fingerprint;
			Updated.Revision = EditRevision;
		}
	}
};
TUniquePtr<FPreviewTicker> Ticker;
FDelegateHandle PropertyHandle, TransactionHandle, CleanupHandle, PrePIEHandle, EndPIEHandle;
}

void MJSpecPreview::Clear(UWorld& World)
{
	FPreview Entry;
	if (!Previews.RemoveAndCopyValue(&World, Entry)) return;
	if (UURLabRenderWorldSubsystem* Coordinator = World.GetSubsystem<UURLabRenderWorldSubsystem>())
	{
		FString Error;
		if (Coordinator->IsRegistrationCurrent(Entry.Registration))
			Coordinator->ReleaseProducer(Entry.Registration, Error);
	}
}

bool MJSpecPreview::Rebuild(UWorld& World, FString& OutError)
{
	if (!IsPreviewWorld(&World) || bPlaying || bBuilding)
	{
		OutError = TEXT("preview requires an idle editor world");
		return false;
	}
	TGuardValue<bool> Guard(bBuilding, true);
	UURLabRenderWorldSubsystem* Coordinator = World.GetSubsystem<UURLabRenderWorldSubsystem>();
	if (!Coordinator) { OutError = TEXT("render coordinator unavailable"); return false; }
	FPreview& Entry = Previews.FindOrAdd(&World);
	if (!Coordinator->IsRegistrationCurrent(Entry.Registration)
		&& !Coordinator->RegisterProducer(Entry.Registration, OutError)) return false;

	AAMjManager* Manager = nullptr;
	for (TActorIterator<AAMjManager> It(&World); It; ++It) { Manager = *It; break; }
	const bool bTemporaryManager = Manager == nullptr;
	if (bTemporaryManager)
	{
		FActorSpawnParameters Params;
		Params.ObjectFlags = RF_Transient | RF_DuplicateTransient;
		Manager = World.SpawnActor<AAMjManager>(AAMjManager::StaticClass(), FTransform::Identity, Params);
	}
	if (!Manager) { OutError = TEXT("cannot create preview authoring context"); return false; }
	FMjAuthoredSimulationPackage Package = FMjAuthoringCompiler::Compile(*Manager);
	if (bTemporaryManager) Manager->Destroy();
	if (!Package.IsValid())
	{
		OutError = Package.Error;
		// Do not leave stale geometry pretending to represent an invalid edit.
		Clear(World);
		return false;
	}
	FMjRenderSceneAdapter Adapter;
	FRenderScene Scene;
	FRenderSceneResources Resources;
	FRenderFrame Frame;
	const FString Revision = FGuid::NewGuid().ToString();
	const bool bExtracted = Package.Candidate.VisitPrepared([&](const mjModel* Model, const mjData* Data)
	{
		return Adapter.Extract(Model, Data, Revision, Package.Presentation.SceneOptions.VisibleGroupMask,
			-1, false, nullptr, Scene, Resources, OutError)
			&& Adapter.FrameFromData(Data, 0, Frame, OutError);
	});
	if (!bExtracted) { Clear(World); return false; }
	// QuickConvert's source meshes already provide the editable visual in this
	// world. Only Play hides them; avoid a second coincident surface in preview.
	TSet<FString> SourceBodies;
	for (TActorIterator<AActor> It(&World); It; ++It)
	{
		TArray<UMjQuickConvertComponent*> Components;
		It->GetComponents(Components);
		for (UMjQuickConvertComponent* Quick : Components)
			SourceBodies.Add(Quick->GetScenePrefix() + TEXT("body"));
	}
	for (int32 Index = 0; Index < Scene.Geoms.Num(); ++Index)
	{
		const FRenderGeomDesc& Geom = Scene.Geoms[Index];
		if (Geom.Group == 2 && Scene.Bodies.IsValidIndex(Geom.BodyIndex)
			&& SourceBodies.Contains(Scene.Bodies[Geom.BodyIndex].Name))
			Resources.Geoms[Index].Rgba.A = 0;
	}
	// Use the level/Blueprint viewport lighting, not a second copy of model lights.
	Scene.Lights.Reset();
	Frame.LightSceneTransforms.Reset();
	Scene.Environment = FRenderEnvironmentDesc();
	FRenderSceneInstallOptions Options = Package.Presentation.SceneOptions;
	Options.bPersistentEditorActors = false;
	FURLabRenderSceneCandidate Candidate;
	if (!Coordinator->StageScene(Entry.Registration, Coordinator->ResolveActiveSceneRevision(Entry.Registration),
		FRenderSceneInstallPayload(MoveTemp(Scene), MoveTemp(Resources), MoveTemp(Frame)), Options, Candidate, OutError))
	{
		Clear(World);
		return false;
	}
	const FURLabRenderWorldCommitResult Result = Coordinator->CommitCandidate(Entry.Registration, Candidate);
	if (!Result.bCommitted) { OutError = Result.Error; Clear(World); return false; }
	// All render actors belong to the neutral scene; never serialize/duplicate these
	// derived views as authored content. PreBeginPIE also releases the entire tree.
	AURLabRenderScene* View = Coordinator->ResolveActiveScene(Entry.Registration);
	for (TActorIterator<AActor> It(&World); It; ++It)
	{
		for (AActor* Owner = *It; Owner; Owner = Owner->GetOwner())
		{
			if (Owner == View)
			{
				It->SetFlags(RF_Transient | RF_DuplicateTransient);
				It->bIsEditorOnlyActor = true;
				break;
			}
		}
	}
	if (GEditor) GEditor->RedrawAllViewports();
	return true;
}

void MJSpecPreview::SetPlaySessionActive(bool bActive)
{
	bPlaying = bActive;
	if (bActive) ClearAll();
	else ++EditRevision;
}

void MJSpecPreview::Start()
{
	if (Ticker) return;
	PropertyHandle = FCoreUObjectDelegates::OnObjectPropertyChanged.AddLambda([](UObject*, FPropertyChangedEvent&)
	{ if (!bBuilding) ++EditRevision; });
	TransactionHandle = FCoreUObjectDelegates::OnObjectTransacted.AddLambda([](UObject*, const FTransactionObjectEvent&)
	{ if (!bBuilding) ++EditRevision; });
	CleanupHandle = FWorldDelegates::OnWorldCleanup.AddLambda([](UWorld* World, bool, bool)
	{ if (World) MJSpecPreview::Clear(*World); });
	PrePIEHandle = FEditorDelegates::PreBeginPIE.AddLambda([](bool) { MJSpecPreview::SetPlaySessionActive(true); });
	EndPIEHandle = FEditorDelegates::EndPIE.AddLambda([](bool) { MJSpecPreview::SetPlaySessionActive(false); });
	Ticker = MakeUnique<FPreviewTicker>();
}

void MJSpecPreview::Stop()
{
	Ticker.Reset();
	FCoreUObjectDelegates::OnObjectPropertyChanged.Remove(PropertyHandle);
	FCoreUObjectDelegates::OnObjectTransacted.Remove(TransactionHandle);
	FWorldDelegates::OnWorldCleanup.Remove(CleanupHandle);
	FEditorDelegates::PreBeginPIE.Remove(PrePIEHandle);
	FEditorDelegates::EndPIE.Remove(EndPIEHandle);
	ClearAll();
}
