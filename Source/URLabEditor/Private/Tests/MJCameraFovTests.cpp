#include "Misc/AutomationTest.h"
#include "MuJoCoSpec/Generated/MJSpecMarshal.h"
#include "mujoco/mujoco.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FMJCameraFovUnitsTest, "MuJoCoUE.Authoring.CameraFovUnits",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FMJCameraFovUnitsTest::RunTest(const FString&)
{
	for (bool bDegrees : {false, true})
	{
		mjSpec* Spec = mj_makeSpec();
		Spec->compiler.degree = bDegrees;
		mjsCamera* Camera = mjs_addCamera(mjs_findBody(Spec, "world"), nullptr);
		FMJCameraSpec Authored;
		Authored.bOverride_Fovy = true;
		Authored.Fovy = 42.0;
		FMJSpecMarshal::ToMJSpec(Authored, Camera, bDegrees);
		mjModel* Model = mj_compile(Spec, nullptr);
		if (TestNotNull(TEXT("compile camera"), Model))
		{
			TestEqual(TEXT("camera FOV is degrees irrespective of compiler angle units"), Model->cam_fovy[0], 42.0);
			mj_deleteModel(Model);
		}
		// Import must preserve native degrees, independently of the export path.
		Camera->fovy = 42.0;
		FMJCameraSpec Imported;
		FMJSpecMarshal::FromMJSpec(Camera, Imported, nullptr, bDegrees);
		TestEqual(TEXT("import FOV stays degrees"), Imported.Fovy, 42.0);
		mj_deleteSpec(Spec);
	}
	return true;
}
