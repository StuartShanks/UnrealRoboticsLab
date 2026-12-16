# Editing Blueprint component transforms from scripts

Use `UMjAuthoringEditorLibrary::SetBlueprintComponentRelativeTransform` to edit a
Blueprint component template and update existing editor instances. It is provided
by the URLabEditor module; no engine patch or custom MCP server is required.

In Unreal Python (also callable through Epic's MCP Python execution tool):

```python
component = unreal.load_object(None, component_template_path)
transform = component.get_relative_transform()
transform.translation = unreal.Vector(30, 0, 20)
error = unreal.MjAuthoringEditorLibrary.set_blueprint_component_relative_transform(
    component, transform
)
if error != "":
    raise RuntimeError(error or "Component transform edit failed")
```

Discover the reflected Python signature in your engine version before calling it;
Unreal exposes the error output using its normal Blueprint/Python return convention.
Resolve the actual template from the Blueprint component hierarchy rather than
passing a placed actor's component. Transforms are relative to the immediate parent,
use Unreal axes, and express translation in centimetres.

The operation uses Unreal's existing `FComponentEditorUtils` propagation helper.
Location, rotation and scale propagate independently when an instance still matches
that property's previous default. Deliberate per-instance overrides are preserved.
Matching follows Unreal's exact comparison; even small pre-existing numerical
differences count as overrides. Reset such overrides explicitly when appropriate.
The operation records an undo transaction and marks the Blueprint modified. Compile
and save separately when needed. It rejects live instances and Play sessions.

Generic property writes and `ActorToolset.SetComponentTransform` did not propagate
Blueprint transform edits to existing instances in the UE 5.9 audit. Use this
operation for these edits, not a renderer refresh. It does not implement MuJoCo
schema conversion or handle arbitrary spec-property editing.
