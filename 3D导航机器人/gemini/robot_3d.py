# -*- coding: utf-8 -*-
"""
智能仓储 AMR 物料搬运机器人 - Python 3D 仿真端（Proteus UNO 真闭环）
场景：工业自动化智能车间（30m × 30m）
功能：
  1. 启停由 Proteus D4 按钮控制（UNO 发 STOP/INIT 时待命，按下 D4 启动运行）
  2. 独立小车停靠/出发点：默认位于独立待命区，支持「设小车起点」按钮在地图自由选点
  3. 多装货点 / 多卸货点调度：支持自定义增删站点与货物数量/最大容纳量，3D 货箱实时堆叠与车载搬运
  4. 随机移动动态障碍物（车间移动推车/人员）：实时被红外射线扫描并触发 UNO 避障
  5. 全视角自由平移（WASD / 方向键 / Shift+左键）与三视角一键切换

协议（与 JoystickNav.ino 匹配）：
  收 UNO : "M,<heading>,<speed>,<mode>,<pri>"   pri = IR / JOY
  发 UNO : "O,<front_cm>,<left_cm>,<right_cm>"  车头表面到障碍净距(cm，-1=无障碍)
  发 UNO : "T,<goal_heading>,<dist_cm>"         当前目标站点方位与距离(cm)
  发 UNO : "R,<heading>"                        重置 UNO 航向与避障状态
"""
import math
import random
import time
import threading
import serial
import vpython as vp

# ================= 可调参数 =================
PORT = "COM2"             # Proteus COMPIM 用 COM1，Python 用 COM2
BAUD = 9600
ARENA_HALF = 15.0         # 场地半宽（30m x 30m，1 单位 = 1 米 = 100 cm）
ROBOT_RADIUS = 0.52       # AMR 机器人等效半径（米）
IR_RANGE_M = 3.8          # 红外最大探测距离（适度加大至 3.8m）
IR_ANGLE_DEG = 34.0       # 左右斜前红外探测夹角（度）
MAX_SPEED = 3.4           # speed=100 对应的最大速度（m/s）
ARRIVE_DIST_M = 1.15      # 判定到达装货/卸货点的距离阈值（米）
DWELL_TIME_S = 0.65       # 装货 / 卸货动作停顿时间（秒）
NUM_DYNAMIC_OBS = 3       # 随机移动障碍物数量
MAX_VISUAL_BOXES = 6      # 每个站点最多可视化堆叠的货箱数
ROBOT_START_POS = vp.vector(0.0, 0.0, -11.5)  # 独立小车初始停靠位（不与装货点重合）
# ===========================================


# ---------- 1. 画布与灯光 ----------
scene = vp.canvas(
    title="<b>智能仓储 AMR 物料搬运机器人仿真系统（30m × 30m）</b>（Proteus UNO 真闭环）",
    width=1140,
    height=680,
    center=vp.vector(0, 0, 0),
    forward=vp.vector(0.65, -0.82, -0.72),
    up=vp.vector(0, 1, 0),
    range=21.5,
    background=vp.vector(0.08, 0.10, 0.14),
    autoscale=False,
)
scene.userzoom = True
scene.userspin = True
scene.userpan = True
scene.lights = []
vp.distant_light(direction=vp.vector(0.5, 1.0, 0.6), color=vp.vector(0.88, 0.90, 0.96))
vp.distant_light(direction=vp.vector(-0.6, 0.7, -0.5), color=vp.vector(0.42, 0.48, 0.58))


# ---------- 2. 3D 车间场地与围墙 ----------
def build_arena():
    vp.box(
        pos=vp.vector(0, -0.15, 0),
        size=vp.vector(ARENA_HALF * 2 + 0.8, 0.3, ARENA_HALF * 2 + 0.8),
        color=vp.vector(0.15, 0.18, 0.23),
    )
    grid_color = vp.vector(0.24, 0.29, 0.37)
    for g in range(-int(ARENA_HALF), int(ARENA_HALF) + 1, 3):
        r = 0.032 if g == 0 else 0.018
        c = vp.vector(0.34, 0.46, 0.60) if g == 0 else grid_color
        vp.curve(
            pos=[vp.vector(g, 0.01, -ARENA_HALF), vp.vector(g, 0.01, ARENA_HALF)],
            radius=r, color=c
        )
        vp.curve(
            pos=[vp.vector(-ARENA_HALF, 0.01, g), vp.vector(ARENA_HALF, 0.01, g)],
            radius=r, color=c
        )

    wall_h = 0.95
    wall_t = 0.30
    wall_color = vp.vector(0.22, 0.26, 0.33)
    trim_color = vp.vector(0.15, 0.65, 0.85)
    wall_specs = [
        (vp.vector(0, wall_h / 2, -ARENA_HALF - wall_t / 2), vp.vector(ARENA_HALF * 2 + wall_t * 2, wall_h, wall_t)),
        (vp.vector(0, wall_h / 2,  ARENA_HALF + wall_t / 2), vp.vector(ARENA_HALF * 2 + wall_t * 2, wall_h, wall_t)),
        (vp.vector(-ARENA_HALF - wall_t / 2, wall_h / 2, 0), vp.vector(wall_t, wall_h, ARENA_HALF * 2)),
        (vp.vector( ARENA_HALF + wall_t / 2, wall_h / 2, 0), vp.vector(wall_t, wall_h, ARENA_HALF * 2)),
    ]
    for wpos, wsize in wall_specs:
        vp.box(pos=wpos, size=wsize, color=wall_color)
        vp.box(
            pos=vp.vector(wpos.x, wall_h + 0.03, wpos.z),
            size=vp.vector(wsize.x, 0.07, wsize.z),
            color=trim_color,
            emissive=True,
        )


build_arena()

# 独立小车停靠/出发点标识（与装货点分开，可通过「设小车起点」随时移动）
spawn_pad = vp.cylinder(
    pos=vp.vector(ROBOT_START_POS.x, 0.008, ROBOT_START_POS.z),
    axis=vp.vector(0, 0.04, 0),
    radius=0.95,
    color=vp.vector(0.15, 0.78, 0.92),
    opacity=0.60,
    emissive=True,
)
spawn_label = vp.label(
    pos=vp.vector(ROBOT_START_POS.x, 1.35, ROBOT_START_POS.z),
    text="小车待命区",
    height=10,
    box=True,
    line=False,
    opacity=0.65,
    color=vp.vector(0.75, 0.96, 1.0),
    background=vp.vector(0.10, 0.14, 0.19),
)


# ---------- 3. 静态货架/立柱障碍物 ----------
obstacles = []


def add_box_obstacle(x, z, sx, sy, sz, color):
    vp.box(pos=vp.vector(x, 0.06, z), size=vp.vector(sx + 0.16, 0.12, sz + 0.16),
           color=vp.vector(0.12, 0.14, 0.18))
    vp.box(pos=vp.vector(x, sy / 2 + 0.12, z), size=vp.vector(sx, sy, sz), color=color)
    vp.box(pos=vp.vector(x, sy + 0.16, z), size=vp.vector(sx * 0.92, 0.08, sz * 0.92),
           color=vp.vector(0.95, 0.78, 0.20))
    obstacles.append({
        "type": "box",
        "min_x": x - sx / 2.0, "max_x": x + sx / 2.0,
        "min_z": z - sz / 2.0, "max_z": z + sz / 2.0,
    })


def add_cyl_obstacle(x, z, radius, height, color):
    vp.cylinder(pos=vp.vector(x, 0.0, z), axis=vp.vector(0, 0.10, 0),
                radius=radius + 0.09, color=vp.vector(0.12, 0.14, 0.18))
    vp.cylinder(pos=vp.vector(x, 0.10, z), axis=vp.vector(0, height, 0),
                radius=radius, color=color)
    vp.ring(pos=vp.vector(x, height + 0.10, z), axis=vp.vector(0, 1, 0),
            radius=radius * 0.85, thickness=0.06, color=vp.vector(0.95, 0.78, 0.20))
    obstacles.append({
        "type": "cyl",
        "x": x, "z": z, "r": radius,
    })


add_box_obstacle(-4.8, -5.2, 2.2, 1.7, 1.8, vp.vector(0.75, 0.28, 0.28))
add_box_obstacle( 0.2, -0.5, 2.0, 2.0, 2.4, vp.vector(0.84, 0.45, 0.20))
add_box_obstacle(-5.2,  4.2, 2.0, 1.6, 1.8, vp.vector(0.75, 0.28, 0.28))
add_box_obstacle( 4.6,  3.8, 1.8, 1.8, 2.0, vp.vector(0.84, 0.45, 0.20))
add_cyl_obstacle( 4.2, -6.5, 0.95, 1.8, vp.vector(0.82, 0.66, 0.22))
add_cyl_obstacle(-0.8,  7.5, 0.95, 1.8, vp.vector(0.82, 0.66, 0.22))


# ---------- 4. 随机移动动态障碍物 ----------
dynamic_obs = []
dynamic_enabled = True


def is_static_blocked(x, z, pad=0.9):
    if abs(x) > ARENA_HALF - 1.5 or abs(z) > ARENA_HALF - 1.5:
        return True
    for ob in obstacles:
        if ob["type"] == "box":
            if (ob["min_x"] - pad <= x <= ob["max_x"] + pad and
                ob["min_z"] - pad <= z <= ob["max_z"] + pad):
                return True
        else:
            if math.hypot(x - ob["x"], z - ob["z"]) < ob["r"] + pad:
                return True
    return False


def create_dynamic_obstacles():
    spawn_candidates = [(-2.5, 1.8), (3.5, -2.5), (-8.0, -1.5), (7.5, -2.0), (0.0, 4.5)]
    for i in range(NUM_DYNAMIC_OBS):
        sx, sz = spawn_candidates[i % len(spawn_candidates)]
        rad = 0.62
        ang = random.uniform(0, 2 * math.pi)
        spd = random.uniform(1.0, 1.55)
        body = vp.cylinder(
            pos=vp.vector(sx, 0.08, sz),
            axis=vp.vector(0, 1.05, 0),
            radius=rad,
            color=vp.vector(0.85, 0.25, 0.78),
        )
        beacon = vp.sphere(
            pos=vp.vector(sx, 1.25, sz),
            radius=0.22,
            color=vp.vector(1.0, 0.85, 0.20),
            emissive=True,
        )
        ring = vp.ring(
            pos=vp.vector(sx, 0.14, sz),
            axis=vp.vector(0, 1, 0),
            radius=rad + 0.08,
            thickness=0.05,
            color=vp.vector(1.0, 0.35, 0.85),
            emissive=True,
        )
        dynamic_obs.append({
            "x": sx, "z": sz, "r": rad,
            "vx": math.cos(ang) * spd, "vz": math.sin(ang) * spd,
            "speed": spd,
            "next_turn": time.monotonic() + random.uniform(2.0, 4.5),
            "body": body, "beacon": beacon, "ring": ring,
        })


create_dynamic_obstacles()


def update_dynamic_obstacles(dt, now, robot_pos):
    for dob in dynamic_obs:
        visible = dynamic_enabled
        dob["body"].visible = visible
        dob["beacon"].visible = visible
        dob["ring"].visible = visible
        if not visible:
            continue

        if now >= dob["next_turn"]:
            dob["next_turn"] = now + random.uniform(2.0, 4.5)
            cur_ang = math.atan2(dob["vz"], dob["vx"]) + random.uniform(-1.1, 1.1)
            dob["vx"] = math.cos(cur_ang) * dob["speed"]
            dob["vz"] = math.sin(cur_ang) * dob["speed"]

        nx = dob["x"] + dob["vx"] * dt
        nz = dob["z"] + dob["vz"] * dt

        blocked = is_static_blocked(nx, nz, pad=dob["r"] + 0.25)
        if not blocked:
            for st in load_stations + unload_stations:
                if math.hypot(nx - st["x"], nz - st["z"]) < 2.2:
                    blocked = True
                    break
        if not blocked and math.hypot(nx - robot_pos.x, nz - robot_pos.z) < (dob["r"] + ROBOT_RADIUS + 0.35):
            blocked = True

        if blocked:
            new_ang = math.atan2(-dob["vz"], -dob["vx"]) + random.uniform(-0.85, 0.85)
            dob["vx"] = math.cos(new_ang) * dob["speed"]
            dob["vz"] = math.sin(new_ang) * dob["speed"]
        else:
            dob["x"] = nx
            dob["z"] = nz

        dob["body"].pos = vp.vector(dob["x"], 0.08, dob["z"])
        dob["beacon"].pos = vp.vector(dob["x"], 1.25, dob["z"])
        dob["ring"].pos = vp.vector(dob["x"], 0.14, dob["z"])


# ---------- 5. 多装货点 / 多卸货点 + 3D 货物箱子系统 ----------
load_stations = []
unload_stations = []

CRATE_OFFSETS = [
    (-0.34, 0.24, -0.34), ( 0.34, 0.24, -0.34),
    (-0.34, 0.24,  0.34), ( 0.34, 0.24,  0.34),
    (-0.34, 0.72,  0.00), ( 0.34, 0.72,  0.00),
]

active_ring = vp.ring(
    pos=vp.vector(0, -10, 0),
    axis=vp.vector(0, 1, 0),
    radius=1.25,
    thickness=0.08,
    color=vp.vector(1.0, 0.90, 0.20),
    emissive=True,
    visible=False,
)


def refresh_station_visual(st):
    shown = min(st["count"], MAX_VISUAL_BOXES)
    for i, b in enumerate(st["crates"]):
        b.visible = (i < shown)
    if st["kind"] == "load":
        st["label"].text = f"{st['name']}\n余货: {st['count']}/{st['capacity']}"
    else:
        st["label"].text = f"{st['name']}\n已卸: {st['count']}/{st['capacity']}"


def add_station(kind, x, z, capacity):
    idx = (len(load_stations) + 1) if kind == "load" else (len(unload_stations) + 1)
    name = f"装货点 L{idx}" if kind == "load" else f"卸货点 U{idx}"
    pad_color = vp.vector(0.16, 0.52, 0.92) if kind == "load" else vp.vector(0.16, 0.82, 0.45)
    crate_color = vp.vector(0.86, 0.64, 0.32) if kind == "load" else vp.vector(0.76, 0.54, 0.26)

    pad = vp.cylinder(
        pos=vp.vector(x, 0.01, z),
        axis=vp.vector(0, 0.06, 0),
        radius=1.12,
        color=pad_color,
        emissive=True,
        opacity=0.72,
    )
    crates = []
    for ox, oy, oz in CRATE_OFFSETS:
        crates.append(vp.box(
            pos=vp.vector(x + ox, oy, z + oz),
            size=vp.vector(0.46, 0.42, 0.46),
            color=crate_color,
            visible=False,
        ))
    lbl = vp.label(
        pos=vp.vector(x, 1.55, z),
        text="",
        height=11,
        box=True,
        line=False,
        opacity=0.70,
        color=vp.color.white,
        background=vp.vector(0.10, 0.13, 0.18),
    )

    st = {
        "kind": kind,
        "name": name,
        "x": x, "z": z,
        "capacity": capacity,
        "init_count": capacity if kind == "load" else 0,
        "count": capacity if kind == "load" else 0,
        "pad": pad,
        "crates": crates,
        "label": lbl,
    }
    refresh_station_visual(st)
    if kind == "load":
        load_stations.append(st)
    else:
        unload_stations.append(st)
    return st


def clear_all_stations():
    for st in load_stations + unload_stations:
        st["pad"].visible = False
        st["label"].visible = False
        for b in st["crates"]:
            b.visible = False
    load_stations.clear()
    unload_stations.clear()


def setup_default_stations():
    clear_all_stations()
    add_station("load",   -11.0, -10.5, 3)
    add_station("load",   -10.5,   9.0, 2)
    add_station("unload",   9.5,   9.0, 3)
    add_station("unload",   9.5,  -9.5, 3)


setup_default_stations()


# ---------- 6. AMR 机器人实物模型 + 车载货物箱 + 红外射线 ----------
def make_robot_model():
    chassis = vp.box(pos=vp.vector(0, 0.28, 0), size=vp.vector(0.98, 0.28, 0.72),
                     color=vp.vector(0.18, 0.48, 0.88))
    top_deck = vp.box(pos=vp.vector(-0.06, 0.45, 0), size=vp.vector(0.70, 0.10, 0.56),
                      color=vp.vector(0.25, 0.62, 0.96))
    track_l = vp.box(pos=vp.vector(0, 0.18, -0.42), size=vp.vector(1.10, 0.26, 0.18),
                     color=vp.vector(0.14, 0.16, 0.20))
    track_r = vp.box(pos=vp.vector(0, 0.18,  0.42), size=vp.vector(1.10, 0.26, 0.18),
                     color=vp.vector(0.14, 0.16, 0.20))
    turret = vp.cylinder(pos=vp.vector(0.32, 0.50, 0), axis=vp.vector(0, 0.15, 0),
                         radius=0.14, color=vp.vector(0.10, 0.85, 0.95))
    headlight = vp.box(pos=vp.vector(0.51, 0.30, 0), size=vp.vector(0.06, 0.10, 0.38),
                       color=vp.vector(1.0, 0.96, 0.72), emissive=True)
    return vp.compound([chassis, top_deck, track_l, track_r, turret, headlight])


robot = make_robot_model()
robot_cargo = vp.box(
    pos=vp.vector(0, 0.76, 0),
    size=vp.vector(0.52, 0.46, 0.52),
    color=vp.vector(0.92, 0.68, 0.28),
    visible=False,
)

trail_marker = vp.sphere(
    pos=vp.vector(ROBOT_START_POS.x, 0.12, ROBOT_START_POS.z),
    radius=0.05,
    color=vp.vector(0.20, 0.85, 1.0),
    make_trail=True,
    trail_type="curve",
    trail_radius=0.055,
    retain=600,
    trail_color=vp.vector(0.20, 0.85, 1.0),
)

ir_rays = [
    vp.cylinder(pos=vp.vector(0, 0.58, 0), axis=vp.vector(1, 0, 0), radius=0.028,
                color=vp.vector(0.2, 0.95, 0.45), opacity=0.55)
    for _ in range(3)
]
ir_dots = [
    vp.sphere(pos=vp.vector(0, -5, 0), radius=0.12, color=vp.vector(1.0, 0.22, 0.22),
              emissive=True, visible=False)
    for _ in range(3)
]


# ---------- 7. 机器人与搬运调度状态 ----------
pos = vp.vector(ROBOT_START_POS.x, 0.0, ROBOT_START_POS.z)
heading = 180.0
speed = 0.0
uno_mode = "WAIT"
uno_pri = "IR"
rx_count = 0
tx_count = 0
last_rx_time = 0.0
last_ir = (-1.0, -1.0, -1.0)
ser = None

sim_running = False
carrying = False
task_state = "TO_LOAD"
dwell_until = 0.0
active_target = None
total_delivered = 0

pick_mode = None            # None | "set_robot_start" | "add_load" | "add_unload"
selected_cap = 3
status_tip = "待命：小车位于独立待命区，可点「设小车起点」或增设装/卸货点，按 Proteus D4 启动。"


def select_next_target():
    global active_target, task_state
    if carrying:
        cands = [st for st in unload_stations if st["count"] < st["capacity"]]
        if not cands:
            active_target = None
            task_state = "ALL_DONE"
            return None
        active_target = min(cands, key=lambda s: math.hypot(s["x"] - pos.x, s["z"] - pos.z))
        task_state = "TO_UNLOAD"
        return active_target
    else:
        has_unload_space = any(st["count"] < st["capacity"] for st in unload_stations)
        cands = [st for st in load_stations if st["count"] > 0]
        if not cands or not has_unload_space:
            active_target = None
            task_state = "ALL_DONE"
            return None
        active_target = min(cands, key=lambda s: math.hypot(s["x"] - pos.x, s["z"] - pos.z))
        task_state = "TO_LOAD"
        return active_target


tgt0 = select_next_target()
if tgt0:
    heading = math.degrees(math.atan2(tgt0["z"] - pos.z, tgt0["x"] - pos.x)) % 360.0


# ---------- 8. 视角系统（全视角支持 WASD / 方向键平移 + 缩放 + 旋转） ----------
camera_mode = "iso"
chase_offset = vp.vector(0, 0, 0)


def set_camera_iso(_=None):
    global camera_mode, chase_offset
    camera_mode = "iso"
    chase_offset = vp.vector(0, 0, 0)
    scene.up = vp.vector(0, 1, 0)
    scene.center = vp.vector(0, 0, 0)
    scene.forward = vp.vector(0.65, -0.82, -0.72)
    scene.range = 21.5


def set_camera_chase(_=None):
    global camera_mode, chase_offset
    camera_mode = "chase"
    chase_offset = vp.vector(0, 0, 0)
    scene.up = vp.vector(0, 1, 0)
    scene.range = 8.0


def set_camera_top(_=None):
    global camera_mode, chase_offset
    camera_mode = "top"
    chase_offset = vp.vector(0, 0, 0)
    scene.center = vp.vector(0, 0, 0)
    scene.up = vp.vector(0, 0, -1)
    scene.forward = vp.vector(0, -1, 0)
    scene.range = 18.0


def pan_camera(dx_screen, dy_screen):
    global chase_offset
    step = max(0.8, scene.range * 0.08)
    rvec = vp.cross(scene.forward, scene.up)
    rvec.y = 0
    rvec = rvec.norm() if vp.mag(rvec) > 1e-4 else vp.vector(1, 0, 0)

    uvec = vp.vector(scene.up.x, 0, scene.up.z)
    if vp.mag(uvec) < 1e-3:
        uvec = vp.vector(scene.forward.x, 0, scene.forward.z)
    uvec = uvec.norm() if vp.mag(uvec) > 1e-4 else vp.vector(0, 0, -1)

    delta = (rvec * dx_screen + uvec * dy_screen) * step
    if camera_mode == "chase":
        chase_offset += delta
    else:
        new_c = scene.center + delta
        new_c.x = max(-ARENA_HALF, min(ARENA_HALF, new_c.x))
        new_c.z = max(-ARENA_HALF, min(ARENA_HALF, new_c.z))
        scene.center = new_c


def on_keydown(evt):
    k = evt.key.lower()
    if k in ("w", "up"):
        pan_camera(0, 1)
    elif k in ("s", "down"):
        pan_camera(0, -1)
    elif k in ("a", "left"):
        pan_camera(-1, 0)
    elif k in ("d", "right"):
        pan_camera(1, 0)
    elif k in ("+", "="):
        scene.range = max(4.0, scene.range * 0.88)
    elif k in ("-", "_"):
        scene.range = min(40.0, scene.range * 1.12)
    elif k == "c":
        if camera_mode == "top":
            set_camera_top()
        elif camera_mode == "chase":
            set_camera_chase()
        else:
            set_camera_iso()


scene.bind("keydown", on_keydown)


# ---------- 9. 按钮交互（小车起点选点 + 多装/卸货点配置 + 动态障碍开关） ----------
def sync_uno_reset(new_heading):
    if ser and ser.is_open:
        try:
            ser.write(f"R,{new_heading:.1f}\n".encode())
        except Exception:
            pass


def on_cap_select(m):
    global selected_cap, status_tip
    selected_cap = int(m.selected)
    status_tip = f"新站点货量/容纳量已设为 {selected_cap} 箱，点击「+装货点」或「+卸货点」在地图放置。"


def begin_set_robot_start(_=None):
    global pick_mode, status_tip
    pick_mode = "set_robot_start"
    status_tip = "【设小车起点】请在地图空地上左键点击设定小车初始停靠/出发位置。"


def begin_add_load(_=None):
    global pick_mode, status_tip
    pick_mode = "add_load"
    status_tip = f"【添加装货点】请在地图空地上左键点击放置（初始货量 {selected_cap} 箱）。"


def begin_add_unload(_=None):
    global pick_mode, status_tip
    pick_mode = "add_unload"
    status_tip = f"【添加卸货点】请在地图空地上左键点击放置（最大容纳量 {selected_cap} 箱）。"


def btn_clear_stations(_=None):
    global active_target, carrying, task_state, status_tip
    clear_all_stations()
    active_target = None
    carrying = False
    robot_cargo.visible = False
    task_state = "ALL_DONE"
    status_tip = "已清空所有站点，请点击「+装货点」和「+卸货点」重新在地图上布置。"


def btn_restore_default(_=None):
    global status_tip
    setup_default_stations()
    reset_mission()
    status_tip = "已恢复默认 2 个装货点 + 2 个卸货点并重置任务。"


def toggle_dynamic_obs(btn):
    global dynamic_enabled, status_tip
    dynamic_enabled = not dynamic_enabled
    btn.text = "动态障碍: 开" if dynamic_enabled else "动态障碍: 关"
    status_tip = "随机移动障碍物已开启。" if dynamic_enabled else "随机移动障碍物已关闭。"


def reset_mission(_=None):
    global pos, heading, speed, carrying, total_delivered, dwell_until, status_tip
    for st in load_stations:
        st["count"] = st["init_count"]
        refresh_station_visual(st)
    for st in unload_stations:
        st["count"] = 0
        refresh_station_visual(st)

    carrying = False
    robot_cargo.visible = False
    total_delivered = 0
    dwell_until = 0.0

    # 重置到独立小车起点（不再放到装货点上）
    pos = vp.vector(ROBOT_START_POS.x, 0.0, ROBOT_START_POS.z)

    tgt = select_next_target()
    if tgt:
        heading = math.degrees(math.atan2(tgt["z"] - pos.z, tgt["x"] - pos.x)) % 360.0
    else:
        heading = 45.0
    speed = 0.0
    trail_marker.pos = vp.vector(pos.x, 0.12, pos.z)
    trail_marker.clear_trail()
    sync_uno_reset(heading)
    status_tip = f"任务已重置：小车回到待命区 ({ROBOT_START_POS.x:.1f}, {ROBOT_START_POS.z:.1f})，按 Proteus D4 启动。"


def on_canvas_click(evt):
    global pick_mode, ROBOT_START_POS, pos, heading, status_tip
    if pick_mode is None:
        return
    p = scene.mouse.project(normal=vp.vector(0, 1, 0), point=vp.vector(0, 0, 0))
    if p is None:
        return
    x, z = p.x, p.z
    if is_static_blocked(x, z, pad=1.15):
        status_tip = f"点位 ({x:.1f}, {z:.1f}) 离障碍或围墙太近，请点击空旷地面。"
        return

    if pick_mode == "set_robot_start":
        for st in load_stations + unload_stations:
            if math.hypot(x - st["x"], z - st["z"]) < 2.2:
                status_tip = f"点位 ({x:.1f}, {z:.1f}) 与装/卸货点过近，请选独立空地。"
                return
        ROBOT_START_POS = vp.vector(x, 0.0, z)
        spawn_pad.pos = vp.vector(x, 0.008, z)
        spawn_label.pos = vp.vector(x, 1.35, z)
        pos = vp.vector(x, 0.0, z)
        trail_marker.pos = vp.vector(pos.x, 0.12, pos.z)
        trail_marker.clear_trail()
        tgt = select_next_target()
        if tgt:
            heading = math.degrees(math.atan2(tgt["z"] - z, tgt["x"] - x)) % 360.0
        sync_uno_reset(heading)
        status_tip = f"小车初始起点已设为 ({x:.1f}, {z:.1f})，按 Proteus D4 启动。"
    else:
        for st in load_stations + unload_stations:
            if math.hypot(x - st["x"], z - st["z"]) < 2.6:
                status_tip = f"点位 ({x:.1f}, {z:.1f}) 与已有站点重叠，请换一处空地。"
                return
        if math.hypot(x - ROBOT_START_POS.x, z - ROBOT_START_POS.z) < 2.2:
            status_tip = f"点位 ({x:.1f}, {z:.1f}) 与小车待命区重叠，请换一处空地。"
            return

        if pick_mode == "add_load":
            st = add_station("load", x, z, selected_cap)
            select_next_target()
            status_tip = f"已新增 {st['name']} ({x:.1f}, {z:.1f})，货量 {selected_cap} 箱。"
        elif pick_mode == "add_unload":
            st = add_station("unload", x, z, selected_cap)
            select_next_target()
            status_tip = f"已新增 {st['name']} ({x:.1f}, {z:.1f})，最大容纳 {selected_cap} 箱。"

    pick_mode = None


scene.bind("click", on_canvas_click)


# 顶部控制栏 & HUD
scene.append_to_caption("\n<b>站点与出发点：</b> ")
vp.button(text="设小车起点", bind=begin_set_robot_start)
scene.append_to_caption("   |   货量/容量 ")
vp.menu(choices=["1", "2", "3", "4", "5", "6"], index=2, bind=on_cap_select)
scene.append_to_caption("  ")
vp.button(text="+ 装货点", bind=begin_add_load)
scene.append_to_caption("  ")
vp.button(text="+ 卸货点", bind=begin_add_unload)
scene.append_to_caption("  ")
vp.button(text="清空站点", bind=btn_clear_stations)
scene.append_to_caption("  ")
vp.button(text="默认站点", bind=btn_restore_default)
scene.append_to_caption("  ")
vp.button(text="重置任务", bind=reset_mission)
scene.append_to_caption("\n<b>视角与环境：</b> ")
vp.button(text="斜俯视全局", bind=set_camera_iso)
scene.append_to_caption("  ")
vp.button(text="第三人称跟随", bind=set_camera_chase)
scene.append_to_caption("  ")
vp.button(text="正顶俯视", bind=set_camera_top)
scene.append_to_caption("    ")
vp.button(text="动态障碍: 开", bind=toggle_dynamic_obs)
scene.append_to_caption("\n")
vp.wtext(text="<small>启停：按 <b>Proteus 的 D4 按钮</b> · 视角：<b>WASD / 方向键</b> 平移 · <b>右键拖动</b> 旋转 · <b>滚轮 / +-</b> 缩放 · <b>C</b> 回中</small>\n\n")
hud = vp.wtext(text="正在初始化串口...")

set_camera_iso()


# ---------- 10. 串口收发 ----------
def open_serial():
    global ser
    try:
        ser = serial.Serial(
            PORT,
            BAUD,
            timeout=0.05,
            write_timeout=0.2,
            rtscts=False,
            dsrdtr=False,
            xonxoff=False,
        )
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        print(f"[INFO] 串口 {PORT} 已打开 ({BAUD} 8N1)")
    except serial.SerialException as e:
        print(f"[ERROR] 无法打开 {PORT}: {e}")
        print("请确认：1) 虚拟串口对 COM1<->COM2 已建立；2) Proteus COMPIM 使用 COM1 且仿真已启动。")
        raise SystemExit(1)


def serial_rx_loop():
    global heading, speed, uno_mode, uno_pri, rx_count, last_rx_time, sim_running
    buf = b""
    while True:
        try:
            chunk = ser.read(128)
        except Exception as e:
            print(f"[ERR] 串口读取异常: {e}")
            break
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            s = line.decode(errors="ignore").strip()
            if not s:
                continue
            if rx_count < 10:
                print("[RX]", s)
            if s.startswith("M,"):
                parts = s[2:].split(",")
                if len(parts) >= 2:
                    try:
                        rx_h = float(parts[0])
                        rx_s = float(parts[1])
                        rx_mode = parts[2] if len(parts) >= 3 else ""
                        if rx_mode in ("STOP", "INIT"):
                            sim_running = False
                        else:
                            sim_running = True
                            heading = rx_h
                            speed = rx_s
                        if len(parts) >= 3:
                            uno_mode = rx_mode
                        if len(parts) >= 4:
                            uno_pri = parts[3]
                        rx_count += 1
                        last_rx_time = time.monotonic()
                    except ValueError:
                        pass


# ---------- 11. 红外射线检测（围墙 + 静态货架 + 动态移动障碍） ----------
def ray_hit_distance(ox, oz, dx, dz, max_dist):
    nearest = max_dist + 1.0

    if abs(dx) > 1e-6:
        for wx in (-ARENA_HALF, ARENA_HALF):
            t = (wx - ox) / dx
            if 0.0 < t < nearest:
                z_hit = oz + dz * t
                if -ARENA_HALF <= z_hit <= ARENA_HALF:
                    nearest = t
    if abs(dz) > 1e-6:
        for wz in (-ARENA_HALF, ARENA_HALF):
            t = (wz - oz) / dz
            if 0.0 < t < nearest:
                x_hit = ox + dx * t
                if -ARENA_HALF <= x_hit <= ARENA_HALF:
                    nearest = t

    for ob in obstacles:
        if ob["type"] == "box":
            tmin = 0.0
            tmax = nearest
            hit = True
            for o, d, bmin, bmax in (
                (ox, dx, ob["min_x"], ob["max_x"]),
                (oz, dz, ob["min_z"], ob["max_z"]),
            ):
                if abs(d) < 1e-6:
                    if o < bmin or o > bmax:
                        hit = False
                        break
                else:
                    t1 = (bmin - o) / d
                    t2 = (bmax - o) / d
                    if t1 > t2:
                        t1, t2 = t2, t1
                    tmin = max(tmin, t1)
                    tmax = min(tmax, t2)
                    if tmin > tmax:
                        hit = False
                        break
            if hit and 0.0 < tmin < nearest:
                nearest = tmin
        else:
            fx = ox - ob["x"]
            fz = oz - ob["z"]
            b = 2.0 * (fx * dx + fz * dz)
            c = fx * fx + fz * fz - ob["r"] * ob["r"]
            disc = b * b - 4.0 * c
            if disc >= 0.0:
                t = (-b - math.sqrt(disc)) * 0.5
                if 0.0 < t < nearest:
                    nearest = t

    if dynamic_enabled:
        for dob in dynamic_obs:
            fx = ox - dob["x"]
            fz = oz - dob["z"]
            b = 2.0 * (fx * dx + fz * dz)
            c = fx * fx + fz * fz - dob["r"] * dob["r"]
            disc = b * b - 4.0 * c
            if disc >= 0.0:
                t = (-b - math.sqrt(disc)) * 0.5
                if 0.0 < t < nearest:
                    nearest = t

    return nearest if nearest <= max_dist else -1.0


def resolve_collisions(p):
    margin = ROBOT_RADIUS + 0.08
    p.x = max(-ARENA_HALF + margin, min(ARENA_HALF - margin, p.x))
    p.z = max(-ARENA_HALF + margin, min(ARENA_HALF - margin, p.z))

    for ob in obstacles:
        if ob["type"] == "box":
            cx = max(ob["min_x"], min(p.x, ob["max_x"]))
            cz = max(ob["min_z"], min(p.z, ob["max_z"]))
            dx = p.x - cx
            dz = p.z - cz
            dist = math.hypot(dx, dz)
            if dist < ROBOT_RADIUS:
                if dist > 1e-6:
                    push = ROBOT_RADIUS - dist
                    p.x += (dx / dist) * push
                    p.z += (dz / dist) * push
                else:
                    p.x -= ROBOT_RADIUS
        else:
            dx = p.x - ob["x"]
            dz = p.z - ob["z"]
            min_d = ob["r"] + ROBOT_RADIUS
            dist = math.hypot(dx, dz)
            if dist < min_d and dist > 1e-6:
                push = min_d - dist
                p.x += (dx / dist) * push
                p.z += (dz / dist) * push

    if dynamic_enabled:
        for dob in dynamic_obs:
            dx = p.x - dob["x"]
            dz = p.z - dob["z"]
            min_d = dob["r"] + ROBOT_RADIUS
            dist = math.hypot(dx, dz)
            if dist < min_d and dist > 1e-6:
                push = min_d - dist
                p.x += (dx / dist) * push
                p.z += (dz / dist) * push
    return p


def scan_and_report():
    global tx_count, last_ir
    angles = (heading, heading - IR_ANGLE_DEG, heading + IR_ANGLE_DEG)
    dists_cm = []
    origin = vp.vector(pos.x, 0.58, pos.z)

    for i, ang in enumerate(angles):
        rad = math.radians(ang)
        dx, dz = math.cos(rad), math.sin(rad)
        d_m = ray_hit_distance(pos.x, pos.z, dx, dz, IR_RANGE_M)
        if d_m >= 0.0:
            clearance_cm = max(0.0, d_m - ROBOT_RADIUS) * 100.0
            dists_cm.append(clearance_cm)
            ir_rays[i].pos = origin
            ir_rays[i].axis = vp.vector(dx * d_m, 0, dz * d_m)
            ir_rays[i].color = vp.vector(1.0, 0.22, 0.22)
            ir_rays[i].opacity = 0.85
            ir_dots[i].pos = origin + vp.vector(dx * d_m, 0, dz * d_m)
            ir_dots[i].visible = True
        else:
            dists_cm.append(-1.0)
            ir_rays[i].pos = origin
            ir_rays[i].axis = vp.vector(dx * IR_RANGE_M, 0, dz * IR_RANGE_M)
            ir_rays[i].color = vp.vector(0.20, 0.92, 0.45)
            ir_rays[i].opacity = 0.28
            ir_dots[i].visible = False

    last_ir = tuple(dists_cm)

    if active_target is None or task_state in ("ALL_DONE", "LOADING", "UNLOADING"):
        g_deg = heading
        g_dist_cm = 0.0
    else:
        dx = active_target["x"] - pos.x
        dz = active_target["z"] - pos.z
        g_deg = math.degrees(math.atan2(dz, dx)) % 360.0
        g_dist_cm = math.hypot(dx, dz) * 100.0

    try:
        ser.write(f"O,{dists_cm[0]:.0f},{dists_cm[1]:.0f},{dists_cm[2]:.0f}\n".encode())
        ser.write(f"T,{g_deg:.1f},{g_dist_cm:.0f}\n".encode())
        tx_count += 1
    except Exception as e:
        print(f"[ERR] 串口发送异常: {e}")


# ---------- 12. 搬运任务状态机更新 ----------
def update_mission(now):
    global task_state, carrying, dwell_until, total_delivered, status_tip

    if task_state == "LOADING":
        if now >= dwell_until:
            if active_target and active_target["count"] > 0:
                active_target["count"] -= 1
                refresh_station_visual(active_target)
                carrying = True
                robot_cargo.visible = True
            tgt = select_next_target()
            if tgt:
                status_tip = f"装货完成！正运往 {tgt['name']}（已送达 {total_delivered} 箱）。"
            else:
                status_tip = "全部卸货点已满，任务结束！"
        return

    if task_state == "UNLOADING":
        if now >= dwell_until:
            if active_target and active_target["count"] < active_target["capacity"]:
                active_target["count"] += 1
                refresh_station_visual(active_target)
                carrying = False
                robot_cargo.visible = False
                total_delivered += 1
            tgt = select_next_target()
            if tgt:
                status_tip = f"卸货完成（累计 {total_delivered} 箱）！正前往 {tgt['name']} 取下一箱。"
            else:
                status_tip = f"全部搬运任务完成！累计送达 {total_delivered} 箱货物。"
        return

    if active_target is None:
        select_next_target()
        return

    dist = math.hypot(active_target["x"] - pos.x, active_target["z"] - pos.z)
    if dist <= ARRIVE_DIST_M:
        if task_state == "TO_LOAD" and active_target["count"] > 0:
            task_state = "LOADING"
            dwell_until = now + DWELL_TIME_S
            status_tip = f"到达 {active_target['name']}，正在装货..."
        elif task_state == "TO_UNLOAD" and active_target["count"] < active_target["capacity"]:
            task_state = "UNLOADING"
            dwell_until = now + DWELL_TIME_S
            status_tip = f"到达 {active_target['name']}，正在卸货..."
        else:
            select_next_target()


# ---------- 13. 主循环 ----------
open_serial()
threading.Thread(target=serial_rx_loop, daemon=True).start()
sync_uno_reset(heading)

last_frame = time.monotonic()
last_scan = 0.0
last_hud = 0.0

while True:
    vp.rate(40)
    now = time.monotonic()
    dt = min(now - last_frame, 0.1)
    last_frame = now

    rad = math.radians(heading)
    dir_vec = vp.vector(math.cos(rad), 0.0, math.sin(rad))

    if sim_running:
        update_dynamic_obstacles(dt, now, pos)
        update_mission(now)
        if task_state not in ("LOADING", "UNLOADING"):
            pos += dir_vec * ((speed / 100.0) * MAX_SPEED) * dt
            pos = resolve_collisions(pos)

    robot.pos = vp.vector(pos.x, 0.36, pos.z)
    robot.axis = dir_vec
    robot_cargo.pos = vp.vector(pos.x - dir_vec.x * 0.10, 0.76, pos.z - dir_vec.z * 0.10)
    robot_cargo.axis = dir_vec
    trail_marker.pos = vp.vector(pos.x, 0.12, pos.z)

    if active_target is not None:
        pulse = 0.5 + 0.5 * math.sin(now * 4.0)
        active_ring.visible = True
        active_ring.pos = vp.vector(active_target["x"], 0.14, active_target["z"])
        active_ring.radius = 1.15 + 0.25 * pulse
        active_ring.color = (
            vp.vector(0.25, 0.75, 1.0) if active_target["kind"] == "load"
            else vp.vector(0.25, 1.0, 0.55)
        )
    else:
        active_ring.visible = False

    if camera_mode == "chase":
        target_center = vp.vector(pos.x, 0.5, pos.z) + dir_vec * 1.5 + chase_offset
        target_forward = vp.vector(dir_vec.x, -0.58, dir_vec.z).norm()
        scene.center = scene.center + (target_center - scene.center) * 0.14
        cur_fwd = scene.forward.norm()
        scene.forward = (cur_fwd + (target_forward - cur_fwd) * 0.10).norm()

    if now - last_scan >= 0.12:
        last_scan = now
        scan_and_report()

    if now - last_hud >= 0.2:
        last_hud = now
        link_ok = (rx_count > 0 and (now - last_rx_time) < 1.5)
        link_str = f"已连接 ({PORT})" if link_ok else f"等待 UNO 数据 ({PORT})"
        f_cm, l_cm, r_cm = last_ir
        fmt = lambda v: "无障碍" if v < 0 else f"{v:.0f}cm"
        pri_str = "红外优先" if uno_pri == "IR" else ("摇杆优先" if uno_pri == "JOY" else "未知")
        run_str = "运行中（Proteus D4 已启动）" if sim_running else "待命（请按 Proteus D4 启动）"
        cargo_str = "载货中（1 箱）" if carrying else "空载"
        tgt_str = active_target["name"] if active_target else "无（任务完成）"
        rem_cargo = sum(s["count"] for s in load_stations)
        rem_space = sum(s["capacity"] - s["count"] for s in unload_stations)
        hud.text = (
            f"<b>提示：</b>{status_tip}<br>"
            f"<b>仿真状态：</b>{run_str} &nbsp;|&nbsp; <b>串口：</b>{link_str} &nbsp;|&nbsp; "
            f"<b>RX：</b>{rx_count} &nbsp;|&nbsp; <b>TX：</b>{tx_count}<br>"
            f"<b>搬运任务：</b>目标 {tgt_str} &nbsp;|&nbsp; <b>状态：</b>{cargo_str} &nbsp;|&nbsp; "
            f"<b>已送达：</b>{total_delivered} 箱 &nbsp;|&nbsp; <b>待搬余货：</b>{rem_cargo} 箱 &nbsp;|&nbsp; <b>剩余空位：</b>{rem_space} 箱<br>"
            f"<b>UNO 模式：</b>{uno_mode} &nbsp;|&nbsp; <b>优先级：</b>{pri_str} &nbsp;|&nbsp; "
            f"<b>航向：</b>{heading:.1f}° &nbsp;|&nbsp; <b>速度：</b>{speed:.0f}% &nbsp;|&nbsp; "
            f"<b>红外净距（前 / 左 / 右）：</b>{fmt(f_cm)} / {fmt(l_cm)} / {fmt(r_cm)}"
        )