"""Run twice in separate UnrealEditor-Cmd -run=pythonscript processes.

Set URLAB_IMPORT_ASSET_TEST_STAGE=import for the first run and =reload for
its second run. Uses /Game/URLabImportAssetTest in a disposable test project.
The import stage removes its source directory before compiling; the reload
stage verifies package persistence without access to those source files. Both
stages compile an edited, saved duplicate sharing the standalone library.
"""
import os
from pathlib import Path
import tempfile
import unreal

DESTINATION = os.environ.get('URLAB_IMPORT_ASSET_TEST_DESTINATION', '/Game/URLabImportAssetTest')
ASSET = DESTINATION + '/Mesh'
stage = os.environ['URLAB_IMPORT_ASSET_TEST_STAGE']
assert stage in ('import', 'reload')
if stage == 'import':
    assert not unreal.EditorAssetLibrary.does_asset_exist(ASSET), 'Use a clean test destination'
    with tempfile.TemporaryDirectory(prefix='urlab-import-') as directory:
        root = Path(directory)
        (root / 'assets').mkdir()
        (root / 'assets/tetra.obj').write_text(
            'v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n'
            'f 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n')
        (root / 'model.xml').write_text(
            '<mujoco><compiler meshdir="assets"/><asset>'
            '<mesh name="tetra" file="tetra.obj"/></asset><worldbody>'
            '<body name="body"><freejoint/><geom type="mesh" mesh="tetra" mass="1"/>'
            '</body></worldbody></mujoco>')
        task = unreal.AssetImportTask()
        task.filename = str(root / 'model.xml')
        task.destination_path = DESTINATION
        task.destination_name = 'Mesh'
        task.automated = True
        task.save = True
        task.factory = unreal.MujocoImportFactory()
        unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
        assert task.imported_object_paths, 'Import failed'

COPY = DESTINATION + '/MeshCopy'
if stage == 'import':
    duplicate = unreal.EditorAssetLibrary.duplicate_asset(ASSET, COPY)
    assert duplicate is not None, 'Blueprint duplication failed'
    subobjects = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    functions = unreal.SubobjectDataBlueprintFunctionLibrary
    for handle in subobjects.k2_gather_subobject_data_for_blueprint(duplicate):
        component = functions.get_object_for_blueprint(functions.get_data(handle), duplicate)
        if isinstance(component, unreal.MJBodyComponent) and component.get_editor_property('element_name') == 'body':
            component.set_editor_property('relative_location', unreal.Vector(30, 0, 0))
            break
    else:
        raise AssertionError('Duplicate has no editable body component')
    unreal.BlueprintEditorLibrary.compile_blueprint(duplicate)
    assert unreal.EditorAssetLibrary.save_loaded_asset(duplicate), 'Edited duplicate cannot save'


actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
libraries = []
for path in (ASSET, COPY):
    actor = actors.spawn_actor_from_class(
        unreal.EditorAssetLibrary.load_blueprint_class(path), unreal.Vector())
    try:
        model = actor.get_component_by_class(unreal.MJModelComponent)
        library = model.get_editor_property('asset_library')
        assert library is not None, 'Missing persistent asset library'
        assert ':' not in library.get_path_name(), 'Library is still a private Blueprint subobject'
        assert 'assets/tetra.obj' in library.get_editor_property('raw_buffers')
        libraries.append(library.get_path_name())
        assert model.compile_model() is not None, 'Compile failed without source files'
        body = next(c for c in actor.get_components_by_class(unreal.MJBodyComponent)
                    if c.get_editor_property('element_name') == 'body')
        expected = 30 if path == COPY else 0
        assert abs(body.get_editor_property('relative_location').x - expected) < 0.001, 'Body edit did not persist'
    finally:
        actors.destroy_actor(actor)
assert libraries[0] == libraries[1], 'Duplicate should share the standalone resource asset'
unreal.log('MJCF_IMPORT_ASSETS_PASS ' + stage)
