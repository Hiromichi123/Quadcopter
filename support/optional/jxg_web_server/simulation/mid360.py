"""Iris MID-360 with its internal BMI088. All positions refer to base_link (FLU)."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

MASS = 0.265
DEFAULT = dict(enabled=True, xyz_mm=[0, 0, 63], rpy_deg=[0, 0, 0])
# The two sensing origins are fixed in the case frame, irrespective of the mount.
IMU = (0.011, 0.02329, 0)
LIDAR = (0, 0, 0.04412)
AGX_PLUGIN = Path("/artifacts/edge-h25/mid360.so")


def validate(config):
    if (not isinstance(config, dict) or set(config) != set(DEFAULT)
            or not isinstance(config["enabled"], bool)):
        raise ValueError("MID-360 须提供安装开关、三轴位置和三轴角度")
    for key, limit in (("xyz_mm", 300), ("rpy_deg", 180)):
        values = config[key]
        if (not isinstance(values, list) or len(values) != 3 or
                not all(type(v) in (int, float) and -limit <= v <= limit for v in values)):
            raise ValueError("安装位置须在 ±300 mm 内，角度须在 ±180° 内")
    return config


def rotation(rpy):
    # R_base_case = Rz(yaw) Ry(pitch) Rx(roll), the same convention as SDF.
    cr, cp, cy = map(math.cos, rpy)
    sr, sp, sy = map(math.sin, rpy)
    return ((cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr),
            (sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr),
            (-sp, cp*sr, cp*cr))


def vector(values):
    return " ".join(map(str, values))


def merge_inertia(link, center, rot):
    # Bundled Iris has a centred, axis-aligned inertial frame. Rotate the box
    # tensor and apply the parallel-axis theorem to both masses at the new CoM.
    inertia = link.find("inertial")
    old = float(inertia.findtext("mass"))
    total = old + MASS
    inertia.find("mass").text = str(total)
    inertia.find("pose").text = vector(x * MASS / total for x in center) + " 0 0 0"
    side = MASS * (0.065**2 + 0.060**2) / 12
    axial = MASS * 2 * 0.065**2 / 12
    distance2 = sum(x*x for x in center)
    for i in range(3):
        for j in range(i, 3):
            entry = inertia.find("inertia/i" + "xyz"[i] + "xyz"[j])
            own = (side if i == j else 0) + (axial - side) * rot[i][2] * rot[j][2]
            arm = old * MASS / total * ((distance2 if i == j else 0) - center[i]*center[j])
            entry.text = str(float(entry.text) + own + arm)


def mount(world, aircraft, link, endpoint, config=DEFAULT, plugin=AGX_PLUGIN):
    validate(config)
    if not config["enabled"]:
        if endpoint:
            raise ValueError("未安装 MID-360，无法使用其传感器通道")
        return
    base = [v / 1000 for v in config["xyz_mm"]]
    rpy = list(map(math.radians, config["rpy_deg"]))
    rot = rotation(rpy)

    def transform(local):
        return [x + sum(a*b for a, b in zip(row, local)) for x, row in zip(base, rot)]

    def pose(z):
        return vector(transform((0, 0, z)) + rpy)

    merge_inertia(link, transform((0, 0, .030)), rot)
    for name, z, shape, color in (
        ("mount", -.004, "box .079 .079 .008", ".16 .19 .22"),
        ("base", .009, "box .065 .065 .018", ".18 .21 .25"),
        ("skirt", .022, "cylinder .0325 .008", ".47 .50 .53"),
        ("window", LIDAR[2] - .003, "cylinder .031 .030", ".018 .035 .05"),
        ("ring", .0565, "cylinder .032 .002", ".14 .73 .65"),
        ("lid", .059, "cylinder .031 .002", ".26 .29 .32"),
    ):
        kind, *dims = shape.split()
        item = ET.SubElement(link, "visual", name="mid360_" + name)
        ET.SubElement(item, "pose").text = pose(z)
        geo = ET.SubElement(ET.SubElement(item, "geometry"), kind)
        if kind == "box":
            ET.SubElement(geo, "size").text = " ".join(dims)
        else:
            ET.SubElement(geo, "radius").text = dims[0]
            ET.SubElement(geo, "length").text = dims[1]
        mat = ET.SubElement(item, "material")
        for channel in ("ambient", "diffuse"):
            ET.SubElement(mat, channel).text = color + " 1"
    link.append(
        ET.fromstring(f"""<collision name="mid360_case"><pose>{pose(.030)}</pose>
        <geometry><box><size>.065 .065 .06</size></box></geometry></collision>""")
    )
    if not endpoint:
        return
    if not plugin.is_file() or not Path(endpoint).is_socket():
        raise ValueError("缺少 MID-360 插件或传感器接收端，请检查构建与启动日志")
    sensor = ET.SubElement(aircraft, "plugin", name="mid360_sim", filename=str(plugin))
    ET.SubElement(sensor, "endpoint").text = endpoint
    # Keep height for the original, fixed-mount AGX plugin.
    ET.SubElement(sensor, "height").text = str(transform(LIDAR)[2])
    ET.SubElement(sensor, "lidar_offset").text = vector(transform(LIDAR))
    ET.SubElement(sensor, "imu_offset").text = vector(transform(IMU))
    ET.SubElement(sensor, "mount_rpy").text = vector(rpy)
    boxes, deck = [], []
    for model in world.findall("model"):
        name = model.get("name", "")
        if name not in ("floor", "cart_A", "rack_AB", "rack_CD") and not name.startswith("hall_"):
            continue  # The five net sheets stop the airframe, but transmit lidar.
        moving = name == "cart_A"
        origin = [float(s) for s in model.findtext("pose").split()]
        for obj in model.findall("link/collision"):
            size = obj.findtext("geometry/box/size")
            pos = [float(s) for s in obj.findtext("pose").split()]
            if not size or any(pos[3:]) or any(origin[3:]):
                if moving or name.startswith("rack_"):
                    continue  # Exclude round wheels, posts and angled rack feet.
                raise ValueError("MID-360 hall expects axis aligned boxes")
            dims = [float(s) for s in size.split()]
            (deck if moving else boxes).extend(
                (0 if moving else origin[i]) + pos[i] + sign * dims[i] / 2
                for sign in (-1, 1)
                for i in range(3)
            )
    if len(boxes) < 36:
        raise ValueError("The lidar test needs the full hall geometry")
    ET.SubElement(sensor, "boxes").text = vector(boxes)
    if deck:
        ET.SubElement(sensor, "deck_boxes").text = vector(deck)


def external_vision(etc):
    # Only for the disposable PX4 1.13 SITL instance. Configure before EKF2 starts.
    params = etc / "init.d-posix/px4-rc.params"
    with params.open("a") as f:
        f.write("""
param set EKF2_AID_MASK 24
param set EKF2_HGT_MODE 3
param set EKF2_EV_DELAY 0
param set EKF2_EVP_NOISE 0.04
param set EKF2_EVA_NOISE 0.05
""")
