"""Regenerate the repository's warehouse.world without touching PX4's copy."""
from math import atan2, hypot, sqrt, pi
from pathlib import Path
from xml.etree import ElementTree as ET

HALF_X, HALF_Y, EAVES = 16, 12, 10
ROWS = (-8.1, -2.7, 2.7, 8.1)
SHEET = (.39,.46,.50)
STEEL = (.095,.155,.19)
DARK = (.045,.061,.072)
YELLOW = (.92,.48,.035)
WHITE = (.82,.85,.81)
world = ET.Element("world", name="default")


def fmt(nums):
    return ' '.join(f'{x:.9g}' for x in nums)


def add(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent,tag,**attrs)
    if text is not None:
        node.text = str(text)
    return node


def model(name, pos=(0,0,0)):
    body = add(world,"model",name=name)
    add(body,"static","true")
    add(body,"pose",fmt((*pos,0,0,0)))
    return add(body,"link",name="frame")


def solid(link, name, pos, size, color, *, rotation=(0,0,0), collide=True,
          shadows=True, emission=None, glass=False):
    # Two dimensions describe a vertical cylinder (radius, length).
    for kind in (("visual","collision") if collide else ("visual",)):
        obj = add(link,kind,name=name+"_"+kind)
        add(obj,"pose",fmt((*pos,*rotation)))
        geo = add(obj,"geometry")
        if len(size) == 3:
            add(add(geo,"box"),"size",fmt(size))
        else:
            tube = add(geo,"cylinder")
            add(tube,"radius",size[0])
            add(tube,"length",size[1])
        if kind == "visual":
            if glass:
                add(obj,"transparency",.86)
            if not shadows:
                add(obj,"cast_shadows","false")
            mat = add(obj,"material")
            for tag in ("ambient","diffuse"):
                add(mat,tag,fmt((*color,1)))
            if emission:
                add(mat,"emissive",fmt((*emission,1)))


def racks():
    # Widths in metres measured after Gazebo's COLLADA transform, before scaling.
    for row,y in enumerate(ROWS,1):
        link = model(f"rack_{row:02d}",(0,y,0))
        for bay,x in enumerate((-7.5,-2.5,2.5,7.5)):
            for kind,suffix,width,offset in [
                    ("visual","",5.112558365,.000454426),
                    ("collision","_collision",5.106366873,.000195384)]:
                obj = add(link,kind,name=f"bay_{bay}_{kind}")
                add(obj,"pose",fmt((x+offset*5/width,0,0,0,0,0)))
                mesh = add(add(obj,"geometry"),"mesh")
                add(mesh,"uri",f"model://shelves_high2/meshes/shelves_high2{suffix}.dae")
                add(mesh,"scale",fmt((5/width,1.2,1.2)))
            # Leave some bays empty. Loads and their collision boxes move with each row.
            for slot in range(4):
                for level,z in enumerate((.0,1.59,3.29,4.86)):
                    seed = row*31 + bay*13 + slot*7 + level*17
                    if seed % 9 >= (6 if not level else 4):
                        continue
                    h = (.72,.94,1.08)[seed%3]
                    xx = x + (-1.8,-.64,.64,1.8)[slot]
                    col = ((.60,.38,.19),(.45,.25,.11),(.72,.54,.34),(.36,.42,.43))[seed%4]
                    solid(link,f"load_{bay}_{slot}_{level}",(xx,0,z+h/2),(1.03,1.06,h),col)


def shell():
    slab = model("warehouse_floor")
    solid(slab,"yard",(0,0,-.31),(600,600,.10),(.16,.18,.18))
    solid(slab,"concrete",(0,0,-.13),(40,30,.26),(.30,.32,.32))
    for i,y in enumerate(ROWS):
        for side in (-1,1):
            solid(slab,f"lane_{i}_{side}",(0,y+side*.97,.003),(21,.075,.006),
                  YELLOW,collide=False,shadows=False)
    for side in (-1,1):
        wall = model("side_north" if side>0 else "side_south",(0,side*HALF_Y,0))
        solid(wall,"lower",(0,0,2.8),(32,.18,5.6),SHEET)
        solid(wall,"upper",(0,0,9.3),(32,.18,1.4),SHEET)
        solid(wall,"base",(0,0,.56),(32,.25,1.12),STEEL)
        for i,x in enumerate((-15,-10,-5,0,5,10,15)):
            solid(wall,f"pier_{i}",(x,0,7.1),(1,.18,3),SHEET)
            solid(wall,f"column_{i}",(x,-side*.18,5),(.19,.27,10),STEEL)
        for x in (-15.75,15.75):
            solid(wall,f"corner_{x}",(x,0,7.1),(.5,.18,3),SHEET)
        for i in range(6):
            x = i*5-12.5
            # True openings. The glass collides but does not block sunlight.
            solid(wall,f"window_{i}",(x,0,7.1),(4,.035,3),(.55,.76,.90),
                  glass=True,shadows=False,emission=(.25,.36,.48))
            for j in (-1,0,1):
                solid(wall,f"bar_{i}_{j}",(x+j,0,7.1),(.058,.15,3),DARK,collide=False)
        for i,z in enumerate((5.6,7.1,8.6)):
            solid(wall,f"sill_{i}",(0,0,z),(32,.27,.085),DARK,collide=False)
        for i in range(64):
            x = i*.5-15.75
            solid(wall,f"rib_{i}",(x,0,2.8),(.047,.23,5.6),(.24,.31,.35),collide=False)
    back = model("rear_wall",(-HALF_X,0,0))
    solid(back,"sheet",(0,0,5),(.18,24,10),SHEET)
    for i in range(49):
        solid(back,f"rib_{i}",(0,i*.5-12,5),(.23,.05,10),STEEL,collide=False)
    front = model("loading_bay",(HALF_X,0,0))
    for side in (-1,1):
        solid(front,f"wall_{side}",(0,side*7.5,5),(.18,9,10),SHEET)
        solid(front,f"track_{side}",(0,side*3.05,3.05),(.43,.2,6.1),DARK)
        solid(front,f"guard_{side}",(-.8,side*3.35,.63),(.14,1.26),YELLOW)
        for i,z in enumerate((.42,.84)):
            solid(front,f"band_{side}_{i}",(-.8,side*3.35,z),(.145,.16),DARK,collide=False)
    for i in range(49):
        y = i*.5-12
        bottom = 6 if abs(y)<=3 else 0
        solid(front,f"rib_{i}",(0,y,(10+bottom)/2),(.235,.04,10-bottom),
              (.23,.29,.31),collide=False)
    solid(front,"lintel",(0,0,8),(.18,6,4),SHEET)
    shutter = model("roller_shutter",(HALF_X,0,0))
    solid(shutter,"curtain",(0,0,3),(.095,6,6),(.20,.285,.34))
    for i in range(30):
        solid(shutter,f"slat_{i}",(0,0,.1+i*.2),(.135,5.95,.032),STEEL,collide=False)
    solid(shutter,"bottom",(0,0,.095),(.16,6,.19),YELLOW)
    solid(shutter,"drum",(-.14,0,6.25),(.36,6.52),DARK,rotation=(pi/2,0,0))


def crown(y):
    return EAVES - 16 + sqrt(20**2-y**2)


def roof():
    link = model("barrel_roof")
    # 24 m chord and 4 m rise give a 20 m radius. Overlap adjoining sheets.
    for i in range(24):
        y = i-HALF_Y
        a,b = crown(y),crown(y+1)
        roll = (atan2(b-a,1),0,0)
        span = hypot(1,b-a)+.075
        solid(link,f"sheet_{i}",(0,y+.5,(a+b)/2),(32.45,span,.16),
              (.24,.30,.34) if i%2 else (.28,.34,.38),rotation=roll)
        for j,x in enumerate((-15,-10,-5,0,5,10,15)):
            solid(link,f"arch_{j}_{i}",(x,y+.5,(a+b)/2-.19),(.19,span,.24),
                  STEEL,rotation=roll)
    # Cap the two arched gables with a polygon in each end wall's YZ plane.
    for side in (-1,1):
        for kind in ("visual","collision"):
            face = add(link,kind,name=f"gable_{side}_{kind}")
            add(face,"pose",fmt((side*HALF_X-.09,0,EAVES,0,pi/2,0)))
            outline = add(add(face,"geometry"),"polyline")
            add(outline,"height",.18)
            for y in range(-12,13):
                add(outline,"point",fmt((EAVES-crown(y),y)))
            if kind == "visual":
                mat = add(face,"material")
                for tag in ("ambient","diffuse"):
                    add(mat,tag,fmt((*SHEET,1)))


def lighting():
    scene = add(world,"scene")
    add(scene,"ambient",".13 .15 .18 1")
    add(scene,"background",".68 .79 .93 1")
    add(scene,"shadows","true")
    sun = add(world,"light",name="sun",type="directional")
    add(sun,"pose","0 0 18 0 0 0")
    add(sun,"cast_shadows","true")
    add(sun,"direction",".36 -.84 -.40")
    add(sun,"diffuse","1 .94 .81 1")
    add(sun,"specular",".25 .25 .24 1")
    link = model("pendants")
    points = [(x,y) for x in (-8,8) for y in (-5.4,0,5.4)] + [(0,0)]
    for i,(x,y) in enumerate(points):
        drop = crown(y)-9.5
        solid(link,f"rod_{i}",(x,y,9.5+drop/2),(.031,drop),DARK)
        solid(link,f"housing_{i}",(x,y,9.39),(.21,.34),STEEL)
        solid(link,f"shade_{i}",(x,y,9.16),(.45,.18),DARK)
        solid(link,f"bulb_{i}",(x,y,9.052),(.401,.045),WHITE,
              emission=(1,.84,.54),collide=False,shadows=False)
        lamp = add(world,"light",name=f"pendant_{i}",type="spot")
        add(lamp,"pose",fmt((x,y,9,0,0,0)))
        add(lamp,"cast_shadows","false")
        add(lamp,"diffuse","1 .82 .58 1")
        add(lamp,"specular",".25 .23 .20 1")
        add(lamp,"direction","0 0 -1")
        spot = add(lamp,"spot")
        add(spot,"inner_angle",.39)
        add(spot,"outer_angle",.86)
        add(spot,"falloff",1)
        att = add(lamp,"attenuation")
        for tag,value in (("range",18),("constant",.65),("linear",.018),("quadratic",.009)):
            add(att,tag,value)


def write_world():
    world.clear()
    world.set("name","default")
    shell()
    roof()
    racks()
    lighting()
    camera = add(model("warehouse_overview"),"sensor",name="aisle",type="camera")
    add(camera,"pose","-14 0 4.5 0 -.055 0")
    add(camera,"always_on","false")
    add(camera,"update_rate",12)
    optics = add(camera,"camera")
    add(optics,"horizontal_fov",1.6)
    image = add(optics,"image")
    add(image,"width",960)
    add(image,"height",540)
    add(image,"format","R8G8B8")
    clip = add(optics,"clip")
    add(clip,"near",.06)
    add(clip,"far",120)
    path = Path(__file__).with_name("worlds")/"warehouse.world"
    with path.open("w",encoding="utf8") as out:
        out.write('<?xml version="1.0"?>\n<!-- Generated by simulation/warehouse.py -->\n')
        out.write('<sdf version="1.6">\n  <world name="default">\n')
        for item in world:
            for child in item.iter("link"):
                child.text = "\n        "
                for elem in child:
                    elem.tail = "\n        "
            out.write("    "+ET.tostring(item,encoding="unicode")+"\n")
        out.write("  </world>\n</sdf>\n")


if __name__ == "__main__":
    write_world()
