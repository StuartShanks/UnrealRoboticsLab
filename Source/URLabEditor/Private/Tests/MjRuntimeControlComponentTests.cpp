#include "Misc/AutomationTest.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Bridge/BridgeSubsystem.h"
#include "MuJoCo/Runtime/MjRuntimeControlComponent.h"
#include "MuJoCo/Runtime/MjSimulationWorldSubsystem.h"
#include "MuJoCo/Runtime/MjSimulationRuntime.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMjBlueprintRuntimeControlTest,
 "URLab.Runtime.BlueprintControl.SessionAndActuator", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FMjBlueprintRuntimeControlTest::RunTest(const FString&)
{
 UURLabBridgeSubsystem::SetUnboundForTest(true);
 UWorld* World = UWorld::CreateWorld(EWorldType::Game, false);
 GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
 auto* Service = World->GetSubsystem<UMjSimulationWorldSubsystem>();
 FString Error;
 Service->ActivateRuntime(Error);
 auto Runtime = Service->GetRuntime();
 AActor* Actor = World->SpawnActor<AActor>();
 auto* Control = NewObject<UMjRuntimeControlComponent>(Actor);
 Actor->AddInstanceComponent(Control); Control->RegisterComponent();
 TestFalse(TEXT("no model refused"), Control->AcquireControl(Error));
 const char* Xml = "<mujoco><option gravity='0 0 0'/><worldbody><body name='torso' pos='0 0 1'><freejoint/><geom size='.1' mass='1'/><site name='push_site'/></body></worldbody><actuator><motor name='push' site='push_site' gear='1 0 0 0 0 0' ctrllimited='true' ctrlrange='-100 100'/></actuator></mujoco>";
 TArray<uint8> Bytes; Bytes.Append(reinterpret_cast<const uint8*>(Xml), FCStringAnsi::Strlen(Xml));
 FMjOwnedModelCandidate Candidate;
 const bool Prepared = FMjOwnedModelCandidate::FromBytes(EMjModelSourceKind::XmlWithAssets, Bytes, {}, Candidate, Error);
 TestTrue(TEXT("fixture compiled"), Prepared);
 if (Prepared)
 {
  Runtime->Install(MoveTemp(Candidate));
  TestTrue(TEXT("claim installed runtime"), Control->AcquireControl(Error));
  TestTrue(TEXT("same component claim idempotent"), Control->AcquireControl(Error));
  auto* Other = NewObject<UMjRuntimeControlComponent>(Actor); Actor->AddInstanceComponent(Other); Other->RegisterComponent();
  TestFalse(TEXT("competing claim refused"), Other->AcquireControl(Error));
  TestFalse(TEXT("unknown actuator refused"), Control->SetActuatorValue(TEXT("missing"), 1, Error));
  TestFalse(TEXT("nonfinite refused"), Control->SetActuatorValue(TEXT("push"), std::numeric_limits<double>::quiet_NaN(), Error));
  TestFalse(TEXT("out of range refused"), Control->SetActuatorValue(TEXT("push"), 101, Error));
  TestTrue(TEXT("set force actuator"), Control->SetActuatorValue(TEXT("push"), 10, Error));
  TestTrue(TEXT("enable runtime clock"), Control->SetRunning(true, Error));
  Runtime->AdvanceFreeRun(.05);
  FVector Position;
  TestTrue(TEXT("body snapshot readable"), Control->ReadBodyPosition(TEXT("torso"), Position, Error));
  TestTrue(TEXT("actuator moved body in metres"), Position.X > 0);
  TestFalse(TEXT("unknown body refused"), Control->ReadBodyPosition(TEXT("missing"), Position, Error));
  TestTrue(TEXT("pause runtime"), Control->SetRunning(false, Error));
  Control->ReleaseControl();
  FMjModelObservation Observation; Runtime->GetObservation(Observation);
  TestEqual(TEXT("release restores original actuator value"), Observation.Ctrl[0], 0.0);
  TestTrue(TEXT("another controller can acquire"), Other->AcquireControl(Error));
  TestFalse(TEXT("released controller cannot write"), Control->SetActuatorValue(TEXT("push"), 10, Error));
  TestTrue(TEXT("reset uses runtime"), Other->ResetSimulation(Error));
  TestTrue(TEXT("reset pose readable"), Other->ReadBodyPosition(TEXT("torso"), Position, Error));
  TestTrue(TEXT("reset restores body"), Position.Equals(FVector(0,0,1), 1.e-6));
  Other->DestroyComponent(); TestFalse(TEXT("destroy releases claim"), Runtime->GetControlStatus().bClaimed);
 }
 Service->ShutdownService(); World->DestroyWorld(false); GEngine->DestroyWorldContext(World);
 UURLabBridgeSubsystem::SetUnboundForTest(false);
 return !HasAnyErrors();
}
#endif
