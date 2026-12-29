"""UE 5.6 editor commandlet. Derive an instrumented 2025 map without editing the original."""
import unreal as u

level = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.EditorActorSubsystem)
source = '/Game/NUEDC/Field_2025'
target = source + '_Grid'
if u.EditorAssetLibrary.does_asset_exist(target):
    raise RuntimeError('Grid level already exists. Refusing to overwrite it.')
assert level.load_level(source)
removed = [a for a in editor.get_all_level_actors() if a.get_actor_label().startswith('static_quadcopter_')]
assert removed and editor.destroy_actors(removed)
mesh = u.load_asset('/Engine/BasicShapes/Cube')
ink = u.load_asset('/Game/NUEDC/Materials/M_526272')
assert mesh and ink

# Retain the original printed 0.5 mm dashes underneath. The raised display
# overlay uses wider strokes for the 640x480 camera. Top/right are already black.
def dash(x,y,sx,sy):
    actor = editor.spawn_actor_from_class(u.StaticMeshActor,u.Vector(x,-y,0.13))
    actor.set_folder_path('survey_grid')
    c = actor.static_mesh_component
    c.set_static_mesh(mesh)
    c.set_material(0,ink)
    c.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
    c.set_cast_shadow(False)
    actor.set_actor_scale3d(u.Vector(sx/100,sy/100,0.001))

for col in range(9):
    for row in range(7):
        x,y = 25+50*col,25+50*row
        for j in range(5):
            offset = 5+10*j
            dash(x,y+offset,1.2,7)
            dash(x+offset,y,7,1.2)
editor.set_selected_level_actors([])
world = u.get_editor_subsystem(u.UnrealEditorSubsystem).get_editor_world()
assert u.EditorLoadingAndSavingUtils.save_map(world,target)
u.log('QUAD_GRID_SAVED')
