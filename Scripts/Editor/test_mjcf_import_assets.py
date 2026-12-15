"""Run twice in separate UnrealEditor-Cmd -run=pythonscript processes.

Set URLAB_IMPORT_ASSET_TEST_STAGE=import for the first run and =reload for
its second run. Uses /Game/URLabImportAssetTest in a disposable test project.
The import stage removes its source directory before compiling; the reload
stage verifies package persistence without access to those source files.
"""
import os
from pathlib import Path
import tempfile
import unreal

DESTINATION = '/Game/URLabImportAssetTest'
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
            '<body><freejoint/><geom type="mesh" mesh="tetra" mass="1"/>'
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

actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
actor = actors.spawn_actor_from_class(
    unreal.EditorAssetLibrary.load_blueprint_class(ASSET), unreal.Vector())
try:
    model = actor.get_component_by_class(unreal.MJModelComponent)
    library = model.get_editor_property('asset_library')
    assert library is not None, 'Missing persistent asset library'
    assert 'assets/tetra.obj' in library.get_editor_property('raw_buffers')
    assert model.compile_model() is not None, 'Compile failed without source files'
    unreal.log('MJCF_IMPORT_ASSETS_PASS ' + stage)
finally:
    actors.destroy_actor(actor)
