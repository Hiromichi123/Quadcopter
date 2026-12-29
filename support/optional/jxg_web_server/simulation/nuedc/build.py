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
    # Physical barrier and visible fabric are independent. Keep the top open
    # to the operator's cutaway view without ever disabling its collision.
    for a in (-.04,w+.04):
        for b in (-.04,h+.04):
            cyl(a,b,1.3,.016,2.6,STEEL,True)
            cyl(a,b,2.6,.023,.035,GOLD)
        box((a,h/2,2.6),(.018,h+.08,.018),STEEL)
        box((a,h/2,1.305),(.01,h+.08,2.61),None,solid=True)
    for b in (-.04,h+.04):
        box((w/2,b,2.6),(w+.08,.018,.018),STEEL)
        box((w/2,b,1.305),(w+.08,.01,2.61),None,solid=True)
    box((w/2,h/2,2.61),(w+.08,h+.08,.01),None,solid=True)
    for a in (-.04,w+.04):
        part("plane",(a,h/2,1.305),(h+.08,2.61),WHITE,(pi/2,0,pi/2),
             image="net_long" if h>w else "net_short")
        for b in (-.04,h+.04):
            for z in (.16,1.32,2.43):
                cyl(a,b,z,.022,.11,GOLD)
            cyl(a,b,.025,.052,.05,STEEL)
    for b in (-.04,h+.04):
        part("plane",(w/2,b,1.305),(w+.08,2.61),WHITE,(pi/2,0,0),
             image="net_long" if w>h else "net_short")
    part("plane",(w/2,h/2,2.61),(max(w,h)+.08,min(w,h)+.08),WHITE,
         (0,0,pi/2 if h>w else 0),image="net_top")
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

    # Centre-mounted downward pointer, clear of both landing skids.
    cyl(0,0,.036,.008,.034,INK)
    cyl(0,0,.020,.0085,.006,RED)
    cyl(0,0,.016,.005,.002,"ff0000")


def competition_hall():
    first = len(scene["models"])
    # Axis-aligned structural parts are shared with the MID-360 ray caster.
    # The safety net still collides with the aircraft but transmits lidar beams.
    body("hall_shell")
    box((2.5,2,-.105),(10.2,9.2,.16),"9daab3",solid=True)
    for y in (-2.5,6.5):
        box((2.5,y,2.25),(10.2,.12,4.5),"e4e8e9",solid=True)
        box((2.5,y+(0.07 if y<0 else -0.07),.49),(10,.025,.98),"477184")
    for x in (-2.5,7.5):
        box((x,2,2.25),(.12,9,4.5),"d3dce0",solid=True)
        box((x+(.07 if x<0 else -.07),2,.49),(.025,9,.98),"477184")
    # Use a cutaway ceiling in the overview so the full route stays visible.
    body("hall_roof")
    box((2.5,2,4.56),(10,9,.12),"cfd9de",solid=True)
    body("hall_structure")
    for x,y in ((-1.1,-1.0),(-1.25,3.8),(1.3,5.3),(5.7,5.45),(6.45,1.4),(3.7,-1.72)):
        box((x,y,2.25),(.32,.32,4.5),"637887",solid=True)
        box((x,y,.14),(.45,.45,.28),"394857",solid=True)
        for z in (.74,1.02):
            box((x,y,z),(.33,.33,.09),"efb448")
    for x in (-1.1,1.3,3.7,5.7):
        box((x,2,4.33),(.24,8.96,.34),"718290",solid=True)
        for y in (-.95,4.95):
            box((x,y,4.13),(.16,1.45,.065),"fff6dc",solid=True)
    body("hall_furniture")
    for x,y,w,d,h in ((-.96,1.6,.72,2.25,.85),(6.25,3.53,.85,1.9,1.04),
                      (2.65,5.48,1.54,.62,1.87),(1.55,-1.48,1.72,.68,.72)):
        box((x,y,h/2),(w,d,h),"435666",solid=True)
        box((x,y,h+.045),(w+.08,d+.08,.09),"c8955c",solid=True)
        for i in (.31,.63,.86):
            box((x,y,h*i),(w+.008,d+.008,.025),"849baa")
    for x,y,z,w,d,h in ((-.94,1,.94,.45,.64,.5),(6.12,3.9,1.13,.44,.48,.47),
                        (1.04,-1.46,.81,.46,.35,.32),(4.45,5.32,0,.84,.6,1.1)):
        box((x,y,z+h/2),(w,d,h),"c58244",solid=True)
        box((x,y,z+h*.77),(w+.005,d+.005,.039),"ffdd8d")
    body("hall_signs")
    for x in (-.75,1.25,3.25,5.25):
        box((x,6.418,2.73),(1.78,.04,1.7),"406178",solid=True)
        box((x,6.39,2.73),(1.65,.018,1.56),"86b4c7")
        box((x,6.37,2.73),(.05,.018,1.62),"e1ecf0")
    for x in (-.16,5.16):
        box((x,2,-.021),(.04,4.36,.006),"efb448")
    for y in (-.16,4.16):
        box((2.5,y,-.021),(5.36,.04,.006),"efb448")

    # In 2026 the mat's long axis runs north. Transpose the surrounding hall
    # only, keeping the surveyed track, H, start and deck in their own frame.
    if scene["size"] == [4,5]:
        for model in scene["models"][first:]:
            for obj in model["parts"]:
                for key in ("pos","size"):
                    x,y,z = obj[key]
                    obj[key] = (y,x,z)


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
        # Rails and the two distinct face tabs sit outside the 2 x 1.2 m QR print.
        for z in (.575,1.824):
            box((0,0,z),(.036,2.04,.032),"395269")
        for y in (-1,1):
            for z in (.60,1.80):
                cyl(0,y,z,.031,.064,"efb448")
        for side,face in zip((-1,1),pair):
            box((side*.011,0,1.866),(.02,.232,.068),"184d65")
            print_surface(side*.022,0,1.866,.23,.066,"face_"+face,side)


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
    # Keep the printed landing area free. Trim travels with the cart's single link.
    for side in (-1,1):
        box((side*.3005,0,.215),(.002,.6,.022),"e6ab43")
        box((side*.124,.287,.12),(.072,.007,.024),"ebfafe")
        box((side*.145,-.275,.118),(.072,.009,.026),"c92928")
        box((0,side*.3005,.215),(.6,.002,.022),"277b88")
        for sign in (-1,1):
            part("cylinder",(side*.271,sign*.184,.074),(.018,.01),STEEL,(0,pi/2,0))
            box((side*.18,sign*.21,.18),(.046,.046,.018),GOLD)


def vec(values):
    return " ".join(f"{v:.8g}" for v in values)


def node(p,tag,value):
    ET.SubElement(p,tag).text=str(value)


def grid_2025():
    # Same visual-only strokes as AirSim Field_2025_Grid, in Gazebo metres.
    # The top and right boundaries are already black on the printed surface.
    for col in range(9):
        for row in range(7):
            x, y = .25 + .5*col, .25 + .5*row
            for dash in range(5):
                offset = .05 + .10*dash
                yield x, y+offset, .012, .07
                yield x+offset, y, .07, .012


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
                if model["name"].startswith("hall_"):
                    node(item,"cast_shadows","false")
                    if model["name"]=="hall_roof":
                        node(item,"transparency",.97)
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
        if year == 2025 and model["name"] == "floor":
            for n, (x,y,dx,dy) in enumerate(grid_2025()):
                stroke = ET.SubElement(link,"visual",name=f"survey_dash_{n}")
                node(stroke,"pose",vec([x-w/2,y-h/2,.0013,0,0,0]))
                node(stroke,"cast_shadows","false")
                shape = ET.SubElement(ET.SubElement(stroke,"geometry"),"box")
                node(shape,"size",vec([dx,dy,.001]))
                mat = ET.SubElement(stroke,"material")
                for channel in ("diffuse","ambient"):
                    node(mat,channel,vec([(v/255)**2.2 for v in bytes.fromhex(STEEL)]+[1]))
    # Keep generated shapes compact and the hand-written source above reviewable.
    out=ET.tostring(root,encoding="unicode").replace("<model ","\n<model ").replace("<visual ","\n<visual ")
    (SIM/"worlds"/f"nuedc_{year}.world").write_text(out+"\n")


if __name__ == "__main__":
    import nets
    nets.generate(MATS/"textures")
    storage()
    competition_hall()
    arena(2025,5,4,4.5,.5,"habitat")
    competition_hall()
    race()
    competition_hall()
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
      lighting off"""+("""
      scene_blend alpha_blend
      depth_write off
      cull_hardware none
      cull_software none""" if path.stem.startswith("net_") else "")+"""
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
