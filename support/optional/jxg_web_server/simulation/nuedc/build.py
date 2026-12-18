"""One metre-scale scene description for Gazebo Classic and Unreal Editor."""
from math import pi, cos, sin
from pathlib import Path
import json
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
SIM = ROOT.parent
MATS = SIM / "models/nuedc/materials"
INK, WHITE, STEEL = "171d24", "f6f7f5", "526272"
GOLD, RED = "ffa520", "ed2035"
scenes = {}


def body(name, x=0, y=0, z=0):
    global parts
    parts = []
    scene["models"].append(dict(name=name, origin=[x,y,z], parts=parts))


def part(shape, pos, size, color, angles=(0,0,0), collision=False, image=None):
    parts.append(dict(shape=shape, pos=pos, size=size, color=color, rpy=angles,
                      collision=collision, image=image))


def box(pos, size, color, yaw=0, solid=False):
    part("box",pos,size,color,(0,0,yaw),solid)


def cyl(x,y,z,r,h,color,solid=False,roll=0):
    part("cylinder",(x,y,z),(r,h),color,(roll,0,0),solid)


def print_surface(x,y,z,w,h,name,face=0):
    # Local U goes right and V goes down when reading from the outside.
    orientation = (pi/2,0,face*pi/2) if face else (0,0,0)
    part("plane",(x,y,z),(w,h),WHITE,orientation,image=name)


def arena(year,w,h,x,y,texture=None):
    global scene
    scene = scenes[str(year)] = dict(year=year, size=[w,h], start=[x,y,0], models=[])
    body("floor",w/2,h/2,0)
    box((0,0,-.032),(w,h,.06),"e3e7e8" if texture else "f7f7f7",solid=True)
    if texture:
        print_surface(0,0,0,w,h,texture)
    body("guard_frame")
    # Invisible side and overhead collision sheets leave top inspection unobstructed.
    for a in (-.04,w+.04):
        for b in (-.04,h+.04):
            cyl(a,b,1.3,.016,2.6,STEEL,True)
            cyl(a,b,2.6,.023,.035,GOLD)
        box((a,h/2,2.6),(.018,h+.08,.018),STEEL)
        box((a,h/2,1.3),(.01,h+.08,2.6),None,solid=True)
    for b in (-.04,h+.04):
        box((w/2,b,2.6),(w+.08,.018,.018),STEEL)
        box((w/2,b,1.3),(w+.08,.01,2.6),None,solid=True)
    box((w/2,h/2,2.61),(w+.08,h+.08,.01),None,solid=True)
    body("static_quadcopter",x,y,0)
    # The origin is the contact plane. Forward is the marked +Y edge.
    for side in (-1,1):
        box((side*.042,0,.008),(.012,.128,.016),INK,solid=True)
        box((side*.042,0,.032),(.009,.083,.036),STEEL)
        box((0,0,.059),(.342,.021,.012),INK,side*pi/4,True)
    box((0,0,.07),(.109,.144,.034),STEEL,solid=True)
    box((0,0,.094),(.082,.117,.029),GOLD)
    box((0,0,.112),(.024,.12,.009),INK)
    box((0,.076,.06),(.054,.015,.03),INK)
    cyl(0,.086,.06,.012,.012,"216d98",roll=pi/2)
    for a in (-1,1):
        for b in (-1,1):
            u,v=a*.111,b*.111
            cyl(u,v,.07,.021,.031,STEEL,True)
            cyl(u,v,.092,.011,.018,GOLD)
            for n in range(3):
                t=n*2*pi/3+a*b*.28
                box((u+.044*cos(t),v+.044*sin(t),.091),(.085,.014,.004),INK,t)
            for n in range(16):
                t=n*pi/8
                box((u+.099*cos(t),v+.099*sin(t),.086),(.040,.006,.034),
                    RED if b>0 else STEEL,t+pi/2)


def storage():
    arena(2024,5,4,.75,.75)
    body("takeoff_and_landing")
    box((.75,.75,-.0005),(.5,.5,.003),"060606")
    cyl(4.25,3.25,-.0005,.25,.003,"060606")
    for x,pair in ((1.5,"AB"),(3.5,"CD")):
        body("rack_"+pair,x,2)
        for y in (-1,1):
            cyl(0,y,.95,.018,1.9,"ff0000",True)
            for t in (-pi/4,pi/4):
                box((0,y,.011),(.31,.026,.022),STEEL,t,True)
        for z in (.6,1.8):
            cyl(0,0,z,.016,2,WHITE,True,pi/2)
        box((0,0,1.2),(.012,2,1.2),WHITE,solid=True)
        for sign,face in zip((-1,1),pair):
            print_surface(sign*.008,0,1.2,2,1.2,"rack_"+face,sign)


def race():
    arena(2026,4,5,1.125,1.125,"circuit")
    # Front edge, not the centre, coincides with the A start bar.
    body("cart_A",1.5,1.7)
    box((0,0,.105),(.415,.545,.10),INK,solid=True)
    for side in (-1,1):
        for sign in (-1,1):
            box((side*.18,sign*.21,.177),(.026,.026,.08),STEEL)
            part("cylinder",(side*.235,sign*.184,.074),(.074,.053),INK,(0,pi/2,0),True)
            part("cylinder",(side*.264,sign*.184,.074),(.042,.009),GOLD,(0,pi/2,0))
    box((0,.276,.116),(.36,.018,.032),GOLD)
    box((0,0,.215),(.6,.6,.026),STEEL,solid=True)
    print_surface(0,0,.229,.6,.6,"platform")


def vec(values):
    return " ".join(f"{v:.8g}" for v in values)


def node(p,tag,value):
    ET.SubElement(p,tag).text=str(value)


def gazebo(data):
    year = data["year"]
    root = ET.Element("sdf",version="1.6")
    world = ET.SubElement(root,"world",name=f"nuedc_{year}")
    scene_node = ET.SubElement(world,"scene")
    node(scene_node,"ambient","0.71 0.71 0.71 1")
    node(scene_node,"background","0.25 0.30 0.35 1")
    node(scene_node,"grid","false")
    light=ET.SubElement(world,"light",name="hall",type="directional")
    node(light,"direction","0.42 0.28 -1")
    node(light,"cast_shadows","true")
    node(light,"diffuse","0.42 0.42 0.42 1")
    node(light,"specular","0.08 0.08 0.08 1")
    cam=ET.SubElement(ET.SubElement(world,"gui"),"camera",name="overview")
    w,h=data["size"]
    node(cam,"pose",vec([w/2-3.25,h/2-4.9,6.15,0,.78,.985]))
    for model in data["models"]:
        m=ET.SubElement(world,"model",name=model["name"])
        node(m,"static","true")
        node(m,"pose",vec(model["origin"]+[0,0,0]))
        link=ET.SubElement(m,"link",name="frame")
        for i,p in enumerate(model["parts"]):
            for tag,show in (("visual",p["color"]),("collision",p["collision"])):
                if not show:
                    continue
                item=ET.SubElement(link,tag,name=f"{tag}_{i}")
                node(item,"pose",vec(p["pos"]+p["rpy"]))
                geo=ET.SubElement(ET.SubElement(item,"geometry"),p["shape"])
                if p["shape"]=="cylinder":
                    node(geo,"radius",p["size"][0])
                    node(geo,"length",p["size"][1])
                else:
                    if p["shape"]=="plane":
                        node(geo,"normal","0 0 1")
                    node(geo,"size",vec(p["size"]))
                if tag=="collision":
                    continue
                mat=ET.SubElement(item,"material")
                if p["image"]:
                    script=ET.SubElement(mat,"script")
                    for sub in ("scripts","textures"):
                        node(script,"uri","model://nuedc/materials/"+sub)
                    node(script,"name","NUEDC/"+p["image"])
                    node(item,"cast_shadows","false")
                else:
                    rgb=[(v/255)**2.2 for v in bytes.fromhex(p["color"])]
                    for channel in ("diffuse","ambient"):
                        node(mat,channel,vec(rgb+[1]))
    # Keep generated shapes compact and the hand-written source above reviewable.
    out=ET.tostring(root,encoding="unicode").replace("<model ","\n<model ").replace("<visual ","\n<visual ")
    (SIM/"worlds"/f"nuedc_{year}.world").write_text(out+"\n")


if __name__ == "__main__":
    storage()
    arena(2025,5,4,4.5,.5,"habitat")
    race()
    (ROOT/"fields.json").write_text(json.dumps(scenes,separators=(",",":"))+"\n")
    for data in scenes.values():
        gazebo(data)
    with (MATS/"scripts/nuedc.material").open("w") as f:
        for path in sorted((MATS/"textures").glob("*.png")):
            f.write("material NUEDC/"+path.stem+"""
{
  technique
  {
    pass
    {
      lighting off
      texture_unit
      {
        texture """+path.name+"""
        filtering anisotropic
        max_anisotropy 8
      }
    }
  }
}
""")
