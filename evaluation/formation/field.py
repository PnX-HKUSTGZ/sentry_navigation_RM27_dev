from pathlib import Path
import hashlib
import os, json, shutil, math
import room
from room import slalom_map, V, ROOT
import yaml
from room import SLALOM_BOXES

d = Path(os.environ["RM27_SIM_PREFIX"]) / "rm_27_stimulation/share/rm_27_stimulation"
s = (d / "world/RMUC2027_world/RMUC2027_world.world").read_text().split("<gui")[0]
s += '<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>'


def box(n, x, y, z, w, l, h):
    geom = f"<geometry><box><size>{w} {l} {h}</size></box></geometry>"
    sensor = (
        f'<sensor name="touch" type="contact"><always_on>true</always_on><topic>/{n}/touch</topic><contact><collision>solid</collision></contact></sensor>'
        if n.startswith("post")
        else ""
    )
    return f'<model name="{n}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="body"><collision name="solid">{geom}</collision><visual name="v">{geom}</visual>{sensor}</link></model>'


s += box("floor", 0, 0, -0.1, 18, 16, 0.2)
for i, x in enumerate([-5.15, 5.45]):
    s += box(f"x{i}", x, 0, 1.1, 0.1, 9, 2.2)
for i, y in enumerate([-3.65, 3.85]):
    s += box(f"y{i}", 0, y, 1.1, 12, 0.1, 2.2)
for i, (a, b, c, e, h) in enumerate(SLALOM_BOXES[1:]):
    s += box(
        f"pier{i}" if i < 3 else f"post{i-2}",
        (a + c) / 2,
        (b + e) / 2,
        h / 2,
        c - a,
        e - b,
        h,
    )
Path("race.sdf").write_text(
    s.replace("<real_time_factor>1.0", "<real_time_factor>0.47").replace(
        "1000</real_time_update_rate", "470</real_time_update_rate"
    )
    + "</world></sdf>"
)
Path("world.yaml").write_text(
    yaml.safe_dump({"worlds": {"RMUC2027": {"path": str(Path("race.sdf").resolve())}}})
)
tilt = float(os.environ["TILT"])
original = tilt == -30

heading = int(os.environ.get("HEADING", 0 if original else 180))
if heading % 90:
    raise ValueError("起步方向必须沿场地轴线")
yaw = math.radians(heading % 360)
spawn_x = -1.0 if os.environ.get("BRAKE_AXIS") == "Y" else -3.0
Path("spawn.yaml").write_text(
    "spawn_poses:\n  RMUC2027: {x: "
    + str(spawn_x)
    + ", y: -2.0, z: 0.08, roll: 0, pitch: 0, yaw: "
    + str(yaw)
    + "}\n"
)
src = (
    Path(__file__)
    .resolve()
    .parents[2]
    .joinpath("launch/rmuc2027.launch.py")
    .read_text()
    .replace(
        '"sim_world": "RMUC2027",',
        f'"sim_world": "RMUC2027", "worlds_config":"{Path.cwd()}/world.yaml", "spawn_poses_config":"{Path.cwd()}/spawn.yaml",',
    )
)
# Place both logical sensors at the field offset. Give the optical origin its calibrated translation separately from the IMU.
model = d / "urdf/simulation_waking_robot.xacro"
src = src.replace(
    'include("spawn_robot.launch.py",',
    f'include("spawn_robot.launch.py", robot_description_file="{Path.cwd()}/race.xacro",',
)
Path("race.launch.py").write_text(src)
config = Path("cfg")
config.mkdir(exist_ok=True)
for key in ("vehicle.yaml", "frontend.yaml", "mid360_user_config.json"):
    shutil.copy(ROOT / "src/sentry_real/config" / key, config)
if original:
    # Upstream xacro uses a coincident IMU / laser and the opposite side of yaw.
    shutil.copy(model, "race.xacro")
    v = yaml.safe_load((config / "vehicle.yaml").read_text())
    v["imu_xyz"][1] = 0.126
    (config / "vehicle.yaml").write_text(yaml.safe_dump(v))
    frontend = config / "frontend.yaml"
    params = yaml.safe_load(frontend.read_text())
    params["point_lio"]["ros__parameters"]["mapping"]["extrinsic_T"] = [0.0, 0.0, 0.0]
    frontend.write_text(yaml.safe_dump(params))
    cfg = config / "mid360_user_config.json"
    driver = json.loads(cfg.read_text())
    driver["lidar_configs"][0]["extrinsic_parameter"].update(roll=tilt, pitch=0, yaw=0)
    cfg.write_text(json.dumps(driver))
else:
    driver_mount = V.calibration["driver_mount"]
    rpy = " ".join(str(math.radians(driver_mount[k])) for k in ("roll", "pitch", "yaw"))
    assert "-0.523598775598 0 0" in model.read_text()
    mount = " ".join(map(str, V.imu_xyz))
    robot = model.read_text().replace("0.0 0.126 0.130", mount).replace("-0.523598775598 0 0", rpy)
    lens = " ".join(str(x + y) for x, y in zip(V.imu_xyz, V.calibration["lidar_to_imu_T"]))
    head, tail = robot.split("<xacro:mid360 ")
    assert 'xyz="$(arg xyz)"' in tail
    Path("race.xacro").write_text(
        head + "<xacro:mid360 " + tail.replace('xyz="$(arg xyz)"', f'xyz="{lens}"')
    )
room.V = type(V).load(config / "vehicle.yaml")
# Keep old maps intact when reusing a run name after a calibration change.
geometry = json.dumps(room.V.geometry(), sort_keys=True).encode()
site = Path(f"field-{tilt}-{hashlib.sha256(geometry).hexdigest()[:16]}")
if not (site / "manifest.json").exists():
    slalom_map(site.resolve())
Path("site.txt").write_text(site.name)
