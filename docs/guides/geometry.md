# Geometry & Collision

Define collision and visual shapes with `UMJGeomComponent`, convert static meshes or landscapes into MuJoCo bodies, and render deformables and translucent surfaces.

## Collision & visual shapes (`UMJGeomComponent`)

Add `UMJGeomComponent` under a `UMJBodyComponent` (or `UMJFrameComponent`) and configure `Spec` (`FMJGeomSpec`):

- **Analytic primitives:** `Box`, `Sphere`, `Capsule`, `Cylinder`, `Ellipsoid`, and `Plane` provide fast, exact collision.
- **From-To endpoints:** Enable **From-To Endpoints** (`bUseFromTo`) in the Details panel (`FMJGeomDetails`) to author capsules, cylinders, or boxes from `From` and `To` endpoints instead of pose + size.
- **Meshes (`EMJGeom::Mesh`):** Reference a mesh asset via `MeshRef` (`FMJElementRef`) and `UMJAssetLibrary`. MuJoCo computes convex hulls for mesh collision; for concave meshes, decompose into convex pieces before authoring.
- **Material & appearance:** Assign `MaterialRef` (`FMJElementRef`) or `Spec.Rgba`. By convention, group `2` is used for visual-only meshes (`contype=0`, `conaffinity=0`) and group `3` for collision-only meshes.

Inertial properties (`mass`, `pos`, `quat`, `diaginertia`, `fullinertia`) live directly on `UMJBodyComponent::Spec` (`FMJBodySpec`), or are inferred by MuJoCo from geom density and volume.

## Editor mesh previews

The editor builds a transient preview of compilable mjSpec authoring components in
both the level and Blueprint viewports, without starting simulation. It uses the
same authoring compiler, MuJoCo render adapter, and neutral renderer as Play.
A temporary authoring context is used when the preview world has no MuJoCo Manager;
keep a Manager in the level for runtime simulation.

Component property edits, transforms, reconstruction and undo/redo trigger a preview
refresh. Preview geometry is derived output: edit the original mjSpec components in
the Components tree and Details panel. The preview uses the viewport's lighting,
shows the default render groups 0–2, and does not simulate gravity or contact.

Preview actors are transient and editor-only. They are released before Play and
rebuilt after Stop; they are not saved into the Blueprint or level. If compilation
fails, the old preview is removed and the Output Log reports `mjSpec editor preview`
with the failure. Imported file-backed meshes require a populated Asset Library.
The XML importer creates a companion `<Blueprint>_Assets` Data Asset containing
those source buffers. It is included in the import results and saved alongside
the Blueprint by automated imports. Blueprint duplicates share this resource
asset while retaining independent component transforms and physics properties.

## Multiple instances of a robot

Placed or duplicated `AMjArticulation` actors automatically receive a unique
**MuJoCo > Identity > Actor Id** when their ID is empty or conflicts with another
articulation in the same world. The existing scene compiler uses this ID as the
namespace for imported bodies, joints, meshes and other named elements. Multiple
instances can therefore share the same Blueprint and asset library.

Unique custom IDs are preserved across construction and compilation. Blueprint
defaults and Blueprint preview actors do not receive generated instance IDs.
The scene compiler also repairs empty/conflicting IDs in older levels; save the
level to persist those assignments. This changes native names from `body` to
`<ActorId>/body` for previously unnamespaced instances. Scripts using native names
should obtain the actor's compiled prefix rather than assume an unprefixed name.

## Quick Convert & Heightfields

- **`UMjQuickConvertComponent`** (`Source/URLab/Public/MuJoCo/Convert/MjQuickConvertComponent.h`) turns an Unreal Static Mesh Actor into a MuJoCo physics body (with `ComplexMeshRequired` and `CoACDThreshold` options for CoACD convex decomposition).
- **`AMjHeightfieldActor`** (`Source/URLab/Public/MuJoCo/Convert/AMjHeightfieldActor.h`) samples Unreal Landscape/terrain geometry into a MuJoCo heightfield (`ElevationTraceChannel`, `TraceWhitelist`).

QuickConvert creates a massless, non-colliding visual geom in group 2 from the
source mesh's editable LOD0, alongside collision hulls in group 3. The unified
renderer shows the visual geom during Play, when the original Unreal components
are hidden. In the editor the original components remain the visible, editable
surfaces, without duplicate renderer previews. UV channel 0 and corner normals
are retained; Unreal material graphs are not translated to MuJoCo materials.
Visual conversion requires editor MeshDescription data; this does not implement
runtime conversion of cooked static meshes in a packaged application.
The regression suite covers the built-in Cube, Sphere, Cylinder and Cone with
rotated, nonuniform scales. Conversion still requires valid volumetric collision
geometry; use a flattened Cube rather than a zero-thickness Plane for ground.

## Contact filtering

Control which geoms collide using standard MuJoCo `mjSpec` fields:

- **Bitmasks:** `Contype` and `Conaffinity` on `FMJGeomSpec` (two geoms collide when `(contype1 & conaffinity2) || (contype2 & conaffinity1)`).
- **Explicit pairs & exclusions:** `<pair>` and `<exclude>` elements in MJCF are preserved through `mjSpec` compilation (`UMJModelComponent`).

## Deformable bodies (`<flexcomp>`)

MuJoCo 4 uses `<flexcomp>` (and `<replicate>`) for deformable ropes, cloth, and volumetric solids (`<composite>` and `<flexvert>` were removed in MuJoCo 4).

- **Native compilation:** `<flexcomp>` elements in imported MJCF are compiled directly by MuJoCo 4's `mjSpec`.
- **Multi-material flex rendering:** URLab supports per-element `flex_matid` (`MjRenderSceneAdapter` / `MjRenderResourceShim`), allowing individual flex elements to resolve distinct materials.
- **Anti-aliasing note:** CPU-deformed flex meshes do not emit motion vectors, so Temporal Anti-Aliasing can smear fast deformations. Set **Project Settings > Rendering > Anti-Aliasing Method** to **FXAA** (`r.AntiAliasingMethod=1`) for flex-heavy scenes.

## Translucent surfaces & depth capture

Geoms and meshes with alpha `< 1.0` render in RGB using `/UnrealRoboticsLab/Materials/M_MuJoCo_Master_Translucent`. Because translucent Unreal materials do not normally write to the scene depth buffer, `URenderCameraComponent::SetNeutralDepthComponents` pairs translucent meshes with hidden opaque depth stand-in components during depth capture so depth frames remain accurate.

## Next steps

- [Articulations](articulations.md) for building `MuJoCoSpec` component trees and editor visualizers.
- [Sensors & Cameras](sensors_cameras.md) for camera capture modes and physical lighting.
