#include "MuJoCo/Runtime/MjRuntimeControlComponent.h"
#include "MuJoCo/Runtime/MjSimulationRuntime.h"
#include "MuJoCo/Runtime/MjSimulationWorldSubsystem.h"
#include "Engine/World.h"
#include "Misc/Guid.h"

TSharedPtr<FMjSimulationRuntime, ESPMode::ThreadSafe> UMjRuntimeControlComponent::ResolveRuntime() const
{
 UWorld* World = GetWorld();
 if (!World || !World->IsGameWorld()) return nullptr;
 const auto* Service = World->GetSubsystem<UMjSimulationWorldSubsystem>();
 return Service ? Service->GetRuntime() : nullptr;
}
bool UMjRuntimeControlComponent::ValidateControl(FString& OutError) const
{
 OutError.Reset();
 if (!ControlledRuntime || ControlledRuntime != ResolveRuntime())
 { OutError = TEXT("No active runtime control session; acquire after the manager installs the scene."); return false; }
 return ControlledRuntime->AuthorizeControl(Handle, OutError) == EMjSimulationControlError::None;
}
bool UMjRuntimeControlComponent::AcquireControl(FString& OutError)
{
 if (ValidateControl(OutError)) return true;
 ReleaseControl();
 auto Runtime = ResolveRuntime();
 if (!Runtime || !Runtime->HasModel())
 { OutError = TEXT("No installed world simulation. Retry after manager BeginPlay."); return false; }
 Session = FMjSimulationControlSessionLifetime::CreateLocal(
  FGuid::NewGuid().ToString(EGuidFormats::Digits), Runtime->GetControlClock(), OutError);
 if (!Session) return false;
 FMjSimulationControlClaimRequest Request;
 Request.Session = Session; Request.SourceKind = EMjSimulationControlSourceKind::Local;
 Request.ExpectedModelGeneration = Runtime->GetModelGeneration();
 const auto Result = Runtime->ClaimControl(Request);
 if (!Result.IsOk()) { Session->Deactivate(); Session.Reset(); OutError = Result.Message; return false; }
 ControlledRuntime = Runtime; Handle = Result.Handle; OutError.Reset(); return true;
}
void UMjRuntimeControlComponent::ReleaseControl()
{
 if (ControlledRuntime)
 {
  // Restore this component's writes only while its exact claim remains valid.
  if (!OriginalControls.IsEmpty()) ControlledRuntime->SetNamedActuatorControls(Handle, OriginalControls);
  ControlledRuntime->ReleaseControl(Handle);
 }
 if (Session) Session->Deactivate();
 Session.Reset(); ControlledRuntime.Reset(); Handle = {}; OriginalControls.Reset();
}
bool UMjRuntimeControlComponent::SetRunning(bool bRunning, FString& OutError)
{
 if (!ValidateControl(OutError)) return false;
 const auto Result = ControlledRuntime->AuthorizedSetClockMode(Handle,
  bRunning ? EMjSimulationClockMode::FreeRun : EMjSimulationClockMode::Stepped);
 OutError = Result.Message; return Result.IsOk();
}
bool UMjRuntimeControlComponent::ResetSimulation(FString& OutError)
{
 if (!ValidateControl(OutError)) return false;
 const auto Result = ControlledRuntime->AuthorizedReset(Handle);
 OutError = Result.Message; return Result.IsOk();
}
bool UMjRuntimeControlComponent::SetActuatorValue(const FString& ActuatorName, double Value, FString& OutError)
{
 if (!ValidateControl(OutError)) return false;
 FMjModelDescriptor Descriptor; FMjModelObservation Before;
 if (!ControlledRuntime->GetDescriptor(Descriptor) || !ControlledRuntime->GetObservation(Before))
 { OutError = TEXT("Control observation unavailable."); return false; }
 const auto* Actuator = Descriptor.Actuators.FindByPredicate([&](const FMjActuatorDescriptor& A) { return A.Name == ActuatorName; });
 if (!Actuator || Actuator->ControlWidth != 1 || !Before.Ctrl.IsValidIndex(Actuator->ControlAddress))
 { OutError = TEXT("Expected an exact compiled scalar actuator name."); return false; }
 TMap<FString, TArray<double>> Values; Values.Add(ActuatorName, {Value});
 const auto Result = ControlledRuntime->SetNamedActuatorControls(Handle, Values);
 if (Result.IsOk() && !OriginalControls.Contains(ActuatorName)) OriginalControls.Add(ActuatorName, {Before.Ctrl[Actuator->ControlAddress]});
 OutError = Result.Message; return Result.IsOk();
}
bool UMjRuntimeControlComponent::ReadBodyPosition(const FString& BodyName, FVector& PositionMetres, FString& OutError)
{
 PositionMetres = FVector::ZeroVector; OutError.Reset();
 auto Runtime = ResolveRuntime();
 FMjModelDescriptor Descriptor; FMjSimulationCartesianSnapshot Snapshot;
 if (!Runtime || !Runtime->GetDescriptor(Descriptor) ||
  Runtime->CaptureCartesianSnapshot(Snapshot) != EMjSimulationSnapshotError::None ||
  !Descriptor.Identity.Matches(Snapshot.Identity.Model))
 { OutError = TEXT("No consistent installed model snapshot."); return false; }
 for (const auto& Body : Descriptor.Bodies)
 {
  if (Body.Name != BodyName) continue;
  const int32 Offset = Body.Id * 3;
  if (Offset < 0 || !Snapshot.BodyPositions.IsValidIndex(Offset + 2)) break;
  PositionMetres = FVector(Snapshot.BodyPositions[Offset], Snapshot.BodyPositions[Offset+1], Snapshot.BodyPositions[Offset+2]);
  return true;
 }
 OutError = FString::Printf(TEXT("Unknown compiled body: %s"), *BodyName); return false;
}
TArray<FString> UMjRuntimeControlComponent::GetBodyNames() const
{
 TArray<FString> Names; FMjModelDescriptor D; auto Runtime = ResolveRuntime();
 if (Runtime && Runtime->GetDescriptor(D)) for (const auto& Body : D.Bodies) Names.Add(Body.Name);
 return Names;
}
TArray<FString> UMjRuntimeControlComponent::GetActuatorNames() const
{
 TArray<FString> Names; FMjModelDescriptor D; auto Runtime = ResolveRuntime();
 if (Runtime && Runtime->GetDescriptor(D)) for (const auto& Actuator : D.Actuators) Names.Add(Actuator.Name);
 return Names;
}
void UMjRuntimeControlComponent::EndPlay(const EEndPlayReason::Type Reason)
{ ReleaseControl(); Super::EndPlay(Reason); }
void UMjRuntimeControlComponent::OnComponentDestroyed(bool bDestroyingHierarchy)
{ ReleaseControl(); Super::OnComponentDestroyed(bDestroyingHierarchy); }
