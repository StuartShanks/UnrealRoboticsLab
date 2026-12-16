#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "MuJoCo/Runtime/MjSimulationControl.h"
#include "MjRuntimeControlComponent.generated.h"

class FMjSimulationRuntime;

/** Blueprint access to the world-owned runtime. Never creates or steps a second model. */
UCLASS(ClassGroup=(MuJoCo), meta=(BlueprintSpawnableComponent))
class URLAB_API UMjRuntimeControlComponent : public UActorComponent
{
 GENERATED_BODY()
public:
 UFUNCTION(BlueprintCallable, Category="MuJoCo|Runtime")
 bool AcquireControl(FString& OutError);
 UFUNCTION(BlueprintCallable, Category="MuJoCo|Runtime")
 void ReleaseControl();
 UFUNCTION(BlueprintCallable, Category="MuJoCo|Runtime")
 bool SetRunning(bool bRunning, FString& OutError);
 UFUNCTION(BlueprintCallable, Category="MuJoCo|Runtime")
 bool ResetSimulation(FString& OutError);
 /** Exact compiled actuator name; preserves controls for all other actuators. */
 UFUNCTION(BlueprintCallable, Category="MuJoCo|Runtime")
 bool SetActuatorValue(const FString& ActuatorName, double Value, FString& OutError);
 /** Exact compiled body name. Canonical MuJoCo world coordinates: RHS, metres, Z up. */
 UFUNCTION(BlueprintCallable, Category="MuJoCo|Runtime")
 bool ReadBodyPosition(const FString& BodyName, FVector& PositionMetres, FString& OutError);
 UFUNCTION(BlueprintPure, Category="MuJoCo|Runtime")
 TArray<FString> GetBodyNames() const;
 UFUNCTION(BlueprintPure, Category="MuJoCo|Runtime")
 TArray<FString> GetActuatorNames() const;
protected:
 virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
 virtual void OnComponentDestroyed(bool bDestroyingHierarchy) override;
private:
 TSharedPtr<FMjSimulationRuntime, ESPMode::ThreadSafe> ResolveRuntime() const;
 TSharedPtr<FMjSimulationRuntime, ESPMode::ThreadSafe> ControlledRuntime;
 TSharedPtr<FMjSimulationControlSessionLifetime, ESPMode::ThreadSafe> Session;
 FMjSimulationControlHandle Handle;
 TMap<FString, TArray<double>> OriginalControls;
 bool ValidateControl(FString& OutError) const;
};
