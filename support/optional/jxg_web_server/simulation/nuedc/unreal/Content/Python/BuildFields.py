"""Unreal Editor only. Build static assets and maps without entering play mode."""
import json
import os
from pathlib import Path
from math import degrees
import unreal as u

src = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir()))/"SourceData"
root = "/Game/NUEDC"
library = u.EditorAssetLibrary
editor = u.get_editor_subsystem(u.EditorActorSubsystem)
level = u.get_editor_subsystem(u.LevelEditorSubsystem)
tools = u.AssetToolsHelpers.get_asset_tools()
mat = u.MaterialEditingLibrary
materials = {}
shapes = {shape: u.load_asset("/Engine/BasicShapes/"+shape) for shape in ["Cube","Cylinder","Plane"]}


def texture(key):
    path = root+"/Prints/"+key
    if not library.does_asset_exist(path):
        task = u.AssetImportTask()
        for name,value in dict(filename=str(src/(key+".png")),destination_path=root+"/Prints",
                               automated=True, save=True, replace_existing=False).items():
            task.set_editor_property(name,value)
        tools.import_asset_tasks([task])
    value = library.load_asset(path)
    if not value:
        raise RuntimeError("Missing texture: "+path)
    return value


def surface(record, centre):
    name = record["image"] or record["color"] or "barrier"
    if name in materials:
        return materials[name]
    asset = root+"/Materials"
    ident = "M_"+name
    if library.does_asset_exist(asset+"/"+ident):
        materials[name]=library.load_asset(asset+"/"+ident)
        return materials[name]
    m = tools.create_asset(ident, asset, u.Material, u.MaterialFactoryNew())

    def expr(cls,x,y,**props):
        node = mat.create_material_expression(m,cls,x,y)
        for k,v in props.items():
            node.set_editor_property(k,v)
        return node

    def link(a,b,pin):
        if not mat.connect_material_expressions(a,"",b,pin):
            raise RuntimeError("Cannot connect material input "+pin)

    if name.startswith("net_"):
        # BasicShapes/Plane spans one UV tile. Reuse the alpha channel and
        # the double-sided mesh in both observer and flight worlds.
        m.set_editor_property("two_sided", True)
        m.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
        color = expr(u.MaterialExpressionTextureSample,-310,0,texture=texture(name))
        if not mat.connect_material_property(color,"A",u.MaterialProperty.MP_OPACITY):
            raise RuntimeError("Cannot connect net transparency")
    elif record["image"]:
        # Use physical world axes to keep the four QR faces upright across engine UV conventions.
        w,h = [100*n for n in record["size"]]
        x,y,z = centre
        vertical = bool(record["rpy"][0])
        if vertical:
            k = (1 if record["rpy"][2]<0 else -1)/w
            scale,shift = (0,k,-1/h),(0,.5-y*k,.5+z/h)
        else:
            scale,shift = (1/w,1/h,0),(.5-x/w,.5-y/h,0)
        point = expr(u.MaterialExpressionWorldPosition,-1300,0)
        mul = expr(u.MaterialExpressionMultiply,-1020,0)
        link(point,mul,"A")
        link(expr(u.MaterialExpressionConstant3Vector,-1300,220,constant=u.LinearColor(*scale,1)),mul,"B")
        add = expr(u.MaterialExpressionAdd,-790,0)
        link(mul,add,"A")
        link(expr(u.MaterialExpressionConstant3Vector,-1020,220,constant=u.LinearColor(*shift,1)),add,"B")
        mask = expr(u.MaterialExpressionComponentMask,-570,0,r=not vertical,g=True,b=vertical,a=False)
        link(add,mask,"")
        color = expr(u.MaterialExpressionTextureSample,-310,0,texture=texture(name))
        link(mask,color,"UVs")
        m.set_editor_property("two_sided",True)
    else:
        rgb = [(v/255)**2.2 for v in bytes.fromhex(record["color"] or "333333")]
        color = expr(u.MaterialExpressionConstant3Vector,-310,0,constant=u.LinearColor(*rgb,1))
    if not mat.connect_material_property(color,"",u.MaterialProperty.MP_BASE_COLOR):
        raise RuntimeError("Cannot set material base color")
    mat.recompile_material(m)
    library.save_loaded_asset(m,False)
    materials[name]=m
    return m


def place(model,i,item):
    pos = [(a+b)*factor for a,b,factor in zip(model["origin"],item["pos"],(100,-100,100))]
    r,p,y = map(degrees,item["rpy"])
    shape = item["shape"]
    size = item["size"]
    if shape == "plane":
        # Planes are two-sided. A roll about UE X moves the XY plane into XZ.
        mesh,scale = "Plane",(*size,1)
    elif shape == "box":
        mesh,scale = "Cube",size
    else:
        mesh,scale = "Cylinder",(2*size[0],2*size[0],size[1])
    a = editor.spawn_actor_from_class(u.StaticMeshActor,u.Vector(*pos),u.Rotator(roll=r,pitch=-p,yaw=-y))
    a.set_actor_label(f"{model['name']}_{i:03d}")
    a.set_folder_path(model["name"])
    c=a.static_mesh_component
    c.set_mobility(u.ComponentMobility.MOVABLE)
    c.set_static_mesh(shapes[mesh])
    a.set_actor_scale3d(u.Vector(*scale))
    c.set_material(0,surface(item,pos))
    if not item["collision"]:
        c.set_collision_profile_name("NoCollision")
        c.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
    if not item["color"] or model["name"]=="hall_roof":
        c.set_visibility(False)
        c.set_hidden_in_game(True)
        c.set_cast_shadow(False)
    if shape=="plane" or model["name"].startswith("hall_"):
        c.set_cast_shadow(False)
    c.set_mobility(u.ComponentMobility.STATIC)


def upgrade(key, data):
    # Preserve authored level settings, lights, PlayerStart and flight/grid actors.
    path = root+"/Field_"+key
    if not level.load_level(path):
        raise RuntimeError("Missing existing map "+path)
    existing = {a.get_actor_label(): a for a in editor.get_all_level_actors()}
    for model in data["models"]:
        name = model["name"]
        if name not in ("guard_frame","cart_A","rack_AB","rack_CD") and not name.startswith("hall_"):
            continue
        for i,item in enumerate(model["parts"]):
            label = f"{name}_{i:03d}"
            if label not in existing:
                place(model,i,item)
            elif name=="guard_frame" and not item["color"]:
                # Extend the four original collision sheets up to the top seam.
                actor = existing[label]
                actor.set_actor_location(u.Vector(*[v*f for v,f in zip(item["pos"],(100,-100,100))]),False,True)
                actor.set_actor_scale3d(u.Vector(*item["size"]))
    editor.set_selected_level_actors([])
    if not level.save_current_level():
        raise RuntimeError("Cannot save "+path)
    u.log("UPGRADED_FIELD_"+key)


for key, data in json.loads((src/"fields.json").read_text(encoding="utf8")).items():
    if os.environ.get("QUAD_UPGRADE_FIELDS")=="1":
        upgrade(key,data)
        if key=="2025" and library.does_asset_exist(root+"/Field_2025_Grid"):
            upgrade("2025_Grid",data)
        continue
    path=root+"/Field_"+key
    if library.does_asset_exist(path):
        raise RuntimeError("Refusing to overwrite "+path)
    if not level.new_level(path):
        raise RuntimeError("Cannot create "+path)
    u.log("BUILDING_FIELD_"+key)
    for model in data["models"]:
        for i,item in enumerate(model["parts"]):
            place(model,i,item)
    for yaw,strength in ((25,2.7),(-155,1.1)):
        lamp = editor.spawn_actor_from_class(u.DirectionalLight,u.Vector(200,-220,440),
                                             u.Rotator(pitch=-63,yaw=yaw))
        lamp.light_component.set_mobility(u.ComponentMobility.MOVABLE)
        lamp.light_component.set_intensity(strength)
        lamp.light_component.set_cast_shadows(strength>2)
    cam = editor.spawn_actor_from_class(u.CameraActor,u.Vector(-60,260,560),
                                        u.Rotator(pitch=-44,yaw=-57))
    cam.set_actor_label("Overview")
    editor.set_selected_level_actors([])
    if not level.save_current_level():
        raise RuntimeError("Cannot save "+path)
    u.log("SAVED_FIELD_"+key)
