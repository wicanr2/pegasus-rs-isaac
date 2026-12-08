"""Isaac 6.2 加移植後的 Pegasus：載入場景與 Iris，接飛控飛行，必要時錄影與剖析。

在 Isaac Sim 6.2 容器內以 /isaac-sim/python.sh 執行（指令見根目錄 README「執行」），輸出到 --out：
  fly.json          場景、飛控、模擬秒數、牆鐘秒數、即時率、每幀耗時統計、剖析結果
  frames.csv        每個渲染幀：模擬時間、牆鐘耗時、Iris 真值位置（ENU）
  video/NNNNNN.jpg  --video 時的追蹤相機影格（30 fps）；--chase-readback 時同一台相機每幀取像、不存檔

飛控：
  px4    PX4 SITL，Pegasus 以 tcpin 在 localhost:4560 等 PX4 連入
  serial 經序列埠接飛控板（--connection /dev/ttyACM0 --baud 921600）
  tcp    其他經 tcpin 4560 連入的飛控，例如自寫的 Rust 飛控主機版（不在本 repo）
  fixed  不接飛控，四個旋翼固定角速度（剖析 P4）
實作（--impl）：
  py     移植後的 Pegasus Python：感測器、推力與阻力、PX4MavlinkBackend
  rs     pegasus-rs 第 1 級：上述三者改由 Rust 模組 pegasus_rs.Core 計算，Isaac 讀寫留在 Python
  kit    pegasus-rs 第 2 級：C++ 薄殼（rust/pegasus-kit）訂閱物理步，讀狀態、Rust 計算、施力都不經過 Python，見 kit_impl.py
結束條件：模擬時間到 --duration，或 --out 目錄出現 --done-file（任務腳本寫入）。
"""
import argparse
import json
import math
import os
import pathlib
import statistics
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--scene", choices=["empty", "town01", "town01-carla"], default="empty",
                help="town01：自轉的方塊版；town01-carla：CARLA 資產版（自帶太陽與天光，轉檔工具不在本 repo）")
ap.add_argument("--town01-usd", default="")
ap.add_argument("--spawn", type=float, nargs=3, default=[0.0, 0.0, 0.07], help="ENU 位置 m")
ap.add_argument("--body-color", type=float, nargs=3, default=[0.92, 0.92, 0.92], metavar=("R", "G", "B"),
                help="機身顏色（覆蓋 Iris 原本的深色材質，在 Town01 上才看得清楚）；任一值為負時保留原材質")
ap.add_argument("--fc", choices=["px4", "serial", "tcp", "fixed"], default="px4")
ap.add_argument("--impl", choices=["py", "rs", "kit"], default="py")
ap.add_argument("--connection", default="/dev/ttyACM0")
ap.add_argument("--baud", type=int, default=921600)
ap.add_argument("--no-lockstep", action="store_true")
ap.add_argument("--fixed-omega", type=float, default=600.0, help="fixed 飛控的旋翼角速度 rad/s")
ap.add_argument("--duration", type=float, default=180.0, help="最長模擬秒數")
ap.add_argument("--done-file", default="mission_done")
ap.add_argument("--video", action="store_true")
ap.add_argument("--chase-readback", action="store_true",
                help="追蹤相機每個渲染幀取像到 Python、不存檔；對照 CARLA 用戶端每幀收影像（carla/fly_carla.py）")
ap.add_argument("--chase-mode", choices=["behind", "topdown"], default="behind",
                help="behind：機身後上方 (−4.5, −4.5, +3) m 看向機身；topdown：機身正上方 --chase-height 往下拍，畫面上方為北")
ap.add_argument("--chase-height", type=float, default=35.0, help="topdown 相機在機身上方的高度 m")
ap.add_argument("--overview", action="store_true",
                help="錄影開頭先把相機放在 --overview-center 上方 --overview-height、水平視野 90° 往下拍，存 overview.jpg 與 overview.json")
ap.add_argument("--overview-center", type=float, nargs=2, default=[197.5, -164.5], metavar=("E", "N"),
                help="預設是 Town01 道路範圍（Town01.xodr：e −2 到 397、n −331 到 2）的中心")
ap.add_argument("--overview-height", type=float, default=320.0)
ap.add_argument("--inset-map", action="store_true", help="每張影格右下角疊全鎮小地圖與飛過的軌跡（需要 --overview）")
ap.add_argument("--onboard-cam", type=int, nargs=2, default=None, metavar=("W", "H"),
                help="機上相機解析度：掛在機身 body 下，朝前、向下傾 --onboard-pitch 度；--video 時貼在每張影格右上角")
ap.add_argument("--onboard-pitch", type=float, default=30.0)
ap.add_argument("--no-render", action="store_true")
ap.add_argument("--res", type=int, nargs=2, default=[1280, 720], metavar=("W", "H"), help="Kit 視埠的渲染解析度")
ap.add_argument("--profile", action="store_true")
ap.add_argument("--warmup", type=float, default=5.0, help="剖析前略過的模擬秒數")
ap.add_argument("--done-on-landed", action="store_true", help="飛高過 1 m 後回到地面、旋翼參考歸零 2 s 就結束（飛控自帶航線時用）")
ap.add_argument("--rtt", action="store_true", help="記錄每則 HIL_SENSOR 到對應致動命令的往返延遲（飛控回傳的 time_usec 要等於感測的 time_usec）")
a, _ = ap.parse_known_args()
out = pathlib.Path(a.out)

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": a.res[0], "height": a.res[1],
                     "limit_cpu_threads": int(os.environ.get("ISAAC_THREADS", "6"))})

import carb.settings  # noqa: E402
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api.world import World  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "pegasus" / "pegasus.simulator"))
from pegasus.simulator.logic.backends.backend import Backend  # noqa: E402
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.params import ROBOTS  # noqa: E402

if a.profile:
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    import prof  # noqa: E402

    if a.impl == "py":
        prof.install()

if a.impl == "rs":
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "rust" / "pegasus-rs" / "py"))
    import pegasus_rs  # noqa: E402
    from isaacsim.core.experimental.prims import Articulation  # noqa: E402

    class RsMultirotor(Multirotor):
        """感測器、推力與阻力、MAVLink 由 pegasus_rs.Core 計算；Python 只讀機身狀態、施力、設旋翼動畫。
        Vehicle.__init__ 以 self._physics_step 註冊物理回呼，子類別覆寫後註冊的就是這裡的版本。"""

        def __init__(self, *args, core_config=None, fixed_omega=None, **kw):
            self._core_config = core_config
            self._fixed_omega = fixed_omega
            self._core = None
            super().__init__(*args, **kw)

        def start(self):
            if self._core is None:
                self._core = pegasus_rs.Core(self._core_config)
                if self._fixed_omega is not None:
                    self._core.set_rotor_reference([self._fixed_omega] * 4)

        def stop(self):
            super().stop()
            if self._core is not None:
                self._core.close()
                self._core = None

        def rotor_reference(self):
            return self._core.status()["rotor_reference"] if self._core is not None else [0.0] * 4

        def _physics_step(self, dt):
            if self._core is None:
                return
            t0 = time.perf_counter()
            body = self.rigid_prim("/body")
            positions, orientations = body.get_world_poses()
            lin, ang = body.get_velocities()
            pos, quat = positions.numpy()[0], orientations.numpy()[0]
            v, w = lin.numpy()[0], ang.numpy()[0]
            self._state.position = pos
            t1 = time.perf_counter()
            f, t, anim = self._core.step(dt, pos, quat, v, w)
            t2 = time.perf_counter()
            prims = self._get_batch_prims()
            if prims is not None:
                prims.apply_forces_and_torques_at_pos(f, t, local_frame=True)
                if self._articulation is None:
                    self._articulation = Articulation(self._stage_prefix)
                    idx = self._articulation.get_dof_indices(["joint" + str(i) for i in range(4)])
                    self._joint_indices = [int(i) for i in idx.numpy()]
                self._articulation.set_dof_velocities(anim.reshape(1, 4), dof_indices=self._joint_indices)
            if a.profile:
                t3 = time.perf_counter()
                prof.add("read_state", t1 - t0)
                prof.add("rs_step", t2 - t1)
                prof.add("apply", t3 - t2)

if a.impl == "kit":
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    import kit_impl  # noqa: E402

RTT = {"sent": {}, "rtt_ms": [], "step_delay": [], "unmatched": 0}
if a.rtt:
    # 包裝 backend：送 HIL_SENSOR 時記下牆鐘，收到同 time_usec 的致動命令時算往返延遲與相差的物理步數。
    # 收訊只在每個物理步開頭輪詢一次，所以量到的是「Pegasus 看到回應」的時間，含輪詢間隔。
    _orig_send = PX4MavlinkBackend.send_sensor_msgs
    _orig_ctrl = PX4MavlinkBackend.handle_control

    def _send(self, time_usec):
        RTT["sent"][int(time_usec)] = time.perf_counter()
        if len(RTT["sent"]) > 5000:
            for k in sorted(RTT["sent"])[:2500]:
                del RTT["sent"][k]
        return _orig_send(self, time_usec)

    def _ctrl(self, time_usec, controls, mode, flags):
        t = RTT["sent"].pop(int(time_usec), None)
        if t is None:
            RTT["unmatched"] += 1
        else:
            RTT["rtt_ms"].append((time.perf_counter() - t) * 1000.0)
            RTT["step_delay"].append(round((self._current_utime - int(time_usec)) / (self._time_step * 1e6)))
        return _orig_ctrl(self, time_usec, controls, mode, flags)

    PX4MavlinkBackend.send_sensor_msgs = _send
    PX4MavlinkBackend.handle_control = _ctrl


class FixedThrustBackend(Backend):
    """四個旋翼固定角速度，不收送 MAVLink。"""

    def __init__(self, omega):
        super().__init__(None)
        self._omega = [omega] * 4

    def input_reference(self):
        return self._omega

    def update_sensor(self, sensor_type, data):
        pass

    def update_graphical_sensor(self, sensor_type, data):
        pass

    def update_state(self, state):
        pass

    def update(self, dt):
        pass

    def start(self):
        pass

    def stop(self):
        pass

    def reset(self):
        pass


def material(stage, path, rgb):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def box(stage, path, center, size, mat, collide):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.GetSizeAttr().Set(1.0)
    x = UsdGeom.Xformable(cube)
    x.AddTranslateOp().Set(Gf.Vec3d(*center))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def build_scene(stage):
    if a.scene != "town01-carla":
        dome = UsdLux.DomeLight.Define(stage, "/World/Light/dome")
        dome.CreateIntensityAttr(250.0)
        sun = UsdLux.DistantLight.Define(stage, "/World/Light/sun")
        sun.CreateIntensityAttr(1200.0)
        sun.CreateAngleAttr(0.5)
        UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-50.0, 20.0, 0.0))
    if a.scene == "empty":
        # 空地：100 m 見方的地面，每 5 m 一條深色格線，航線四角外側 1 m 放標記柱（不參與碰撞）
        g = material(stage, "/World/Looks/ground", (0.55, 0.57, 0.55))
        d = material(stage, "/World/Looks/grid", (0.30, 0.32, 0.30))
        m = material(stage, "/World/Looks/marker", (0.85, 0.35, 0.10))
        box(stage, "/World/ground", (0, 0, -0.05), (100, 100, 0.1), g, True)
        for k in range(-10, 11):
            box(stage, f"/World/grid/x{k + 10}", (k * 5.0, 0, 0.002), (0.05, 100, 0.004), d, False)
            box(stage, f"/World/grid/y{k + 10}", (0, k * 5.0, 0.002), (100, 0.05, 0.004), d, False)
        for i, (e, n) in enumerate([(-1, -1), (-1, 6), (6, 6), (6, -1)]):
            box(stage, f"/World/markers/m{i}", (e + a.spawn[0], n + a.spawn[1], 0.25), (0.15, 0.15, 0.5), m, False)
    else:
        if not a.town01_usd or not pathlib.Path(a.town01_usd).is_file():
            raise SystemExit(f"找不到 Town01 USD：{a.town01_usd}")
        prim = stage.DefinePrim("/World/Town01", "Xform")
        prim.GetReferences().AddReference(a.town01_usd)


def paint_body(stage, root, rgb):
    """把載具底下所有幾何綁到單色材質。Iris 的網格可能是 instanceable，先解除才能改綁定。"""
    mat = material(stage, "/World/Looks/body", rgb)
    n = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.IsInstance():
            prim.SetInstanceable(False)
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.IsA(UsdGeom.Gprim) or prim.GetTypeName() == "GeomSubset":
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
            n += 1
    return n


def look_at_wxyz(pos, target):
    """USD 相機朝 −Z、上方 +Y：回傳讓相機從 pos 看向 target 的世界四元數 (w, x, y, z)。"""
    f = np.asarray(target, float) - np.asarray(pos, float)
    f /= np.linalg.norm(f)
    r = np.cross(f, [0.0, 0.0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    q = Rotation.from_matrix(np.column_stack([r, u, -f])).as_quat()
    return [q[3], q[0], q[1], q[2]]


def main():
    timeline = omni.timeline.get_timeline_interface()
    pg = PegasusInterface()
    pg._world = World(**pg._world_settings)
    world = pg.world
    stage = omni.usd.get_context().get_stage()
    build_scene(stage)

    cfg = MultirotorConfig()
    if a.impl == "rs":
        cfg.sensors, cfg.backends = [], []
        if a.fc == "fixed":
            core_cfg = {"connection": None}
        elif a.fc == "serial":
            core_cfg = {"connection": a.connection, "baud": a.baud, "lockstep": not a.no_lockstep}
        else:
            core_cfg = {"connection": "tcpin:localhost:4560", "lockstep": not a.no_lockstep}
        core_cfg["profile"] = bool(a.profile)
        vehicle = RsMultirotor("/World/quadrotor", ROBOTS["Iris"], 0, list(a.spawn),
                               Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=cfg,
                               core_config=core_cfg, fixed_omega=a.fixed_omega if a.fc == "fixed" else None)
    elif a.impl == "kit":
        # 設定同 rs；Python 物理回呼由 KitMultirotor 移除，timeline 播放後 start() 呼叫一次 attach
        cfg.sensors, cfg.backends = [], []
        if a.fc == "fixed":
            core_cfg = {"connection": None}
        elif a.fc == "serial":
            core_cfg = {"connection": a.connection, "baud": a.baud, "lockstep": not a.no_lockstep}
        else:
            core_cfg = {"connection": "tcpin:localhost:4560", "lockstep": not a.no_lockstep}
        core_cfg["profile"] = bool(a.profile)
        vehicle = kit_impl.KitMultirotor("/World/quadrotor", ROBOTS["Iris"], 0, list(a.spawn),
                                         Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=cfg,
                                         core_config=core_cfg, fixed_omega=a.fixed_omega if a.fc == "fixed" else None)
    elif a.fc == "fixed":
        cfg.backends = [FixedThrustBackend(a.fixed_omega)]
    else:
        c = {"vehicle_id": 0, "px4_autolaunch": False, "enable_lockstep": not a.no_lockstep}
        if a.fc == "serial":
            c.update({"connection_string": a.connection, "connection_baud": a.baud})
        else:
            c.update({"connection_type": "tcpin", "connection_ip": "localhost", "connection_baseport": 4560})
        cfg.backends = [PX4MavlinkBackend(PX4MavlinkBackendConfig(c))]
    if a.impl == "py":
        vehicle = Multirotor("/World/quadrotor", ROBOTS["Iris"], 0, list(a.spawn),
                             Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(), config=cfg)
    rotor_ref = vehicle.rotor_reference if a.impl in ("rs", "kit") else (lambda: vehicle._backends[0].input_reference())
    if min(a.body_color) >= 0:
        print("BODY_PAINTED", paint_body(stage, "/World/quadrotor", a.body_color), flush=True)

    cam_path, annot, cam_xform = None, None, None
    onboard = None
    if a.video or a.chase_readback:
        import omni.replicator.core as rep
        from isaacsim.core.experimental.prims import XformPrim
        from PIL import Image

        cam_path = "/World/chase_cam"
        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.CreateFocalLengthAttr(16.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 2000.0))
        rp = rep.create.render_product(cam_path, (1280, 720))
        annot = rep.AnnotatorRegistry.get_annotator("rgb")
        annot.attach([rp])
        if a.onboard_cam:
            # 找 Iris 的剛體 body；機上相機作為它的子 prim，跟著機身移動與轉動
            bodies = [pr for pr in Usd.PrimRange(stage.GetPrimAtPath("/World/quadrotor")) if pr.GetName() == "body"]
            body = next((pr for pr in bodies if pr.HasAPI(UsdPhysics.RigidBodyAPI)), bodies[0] if bodies else None)
            if body is None:
                raise SystemExit("找不到 /World/quadrotor 下的 body 剛體")
            ob_path = str(body.GetPath()) + "/onboard_cam"
            ob = UsdGeom.Camera.Define(stage, ob_path)
            ob.CreateFocalLengthAttr(12.0)
            ob.CreateHorizontalApertureAttr(20.955)
            ob.CreateVerticalApertureAttr(20.955 * a.onboard_cam[1] / a.onboard_cam[0])
            ob.CreateClippingRangeAttr(Gf.Vec2f(0.05, 2000.0))
            # USD 相機朝 −Z、上方 +Y。機身 FLU：相機的右 = −Y、上 = +Z、後 = −X，再繞機身 +Y 轉 pitch 讓鏡頭往下
            base = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
            qx, qy, qz, qw = (Rotation.from_euler("y", a.onboard_pitch, degrees=True) * Rotation.from_matrix(base)).as_quat()
            xf = UsdGeom.Xformable(ob)
            xf.AddTranslateOp().Set(Gf.Vec3d(0.15, 0.0, -0.03))
            xf.AddOrientOp().Set(Gf.Quatf(float(qw), float(qx), float(qy), float(qz)))
            ob_rp = rep.create.render_product(ob_path, tuple(a.onboard_cam))
            ob_annot = rep.AnnotatorRegistry.get_annotator("rgb")
            ob_annot.attach([ob_rp])
            onboard = {"path": ob_path, "res": list(a.onboard_cam), "pitch_down_deg": a.onboard_pitch, "focal_mm": 12.0,
                       "mount_flu_m": [0.15, 0.0, -0.03], "annot": ob_annot, "frames": 0}
            print("ONBOARD_CAM", ob_path, a.onboard_cam, flush=True)
        cam_xform = XformPrim(cam_path, reset_xform_op_properties=True)
        (out / "video").mkdir(parents=True, exist_ok=True)

    # 全鎮俯視圖：相機姿態為單位四元數時朝 −Z（向下）、影像上方 +Y（北）、右方 +X（東）。
    # 孔徑比照 1280 × 720 設定，水平視野 90° 時每像素 2·H / 1280 公尺。
    OV_FRAMES = 120 if (a.video and a.overview) else 0
    ov = None
    if OV_FRAMES:
        ov = {"center_enu": list(a.overview_center), "height_m": a.overview_height, "hfov_deg": 90.0, "res": [1280, 720],
              "m_per_px": 2.0 * a.overview_height / 1280.0, "frames_before_grab": OV_FRAMES}
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(20.955 * 720.0 / 1280.0)
    inset = {"base": None, "track": []}

    def inset_px(e, n):
        """ENU → 小地圖像素。"""
        m = ov["m_per_px"]
        x = 640.0 + (e - ov["center_enu"][0]) / m - inset["crop"][0]
        y = 360.0 - (n - ov["center_enu"][1]) / m - inset["crop"][1]
        return x * inset["scale"], y * inset["scale"]

    def compose(img, e, n):
        from PIL import ImageDraw
        base = inset["base"].copy()
        d = ImageDraw.Draw(base)
        inset["track"].append(inset_px(e, n))
        if len(inset["track"]) > 1:
            d.line(inset["track"], fill=(255, 140, 0), width=3)
        x, y = inset["track"][-1]
        d.ellipse((x - 6, y - 6, x + 6, y + 6), fill=(230, 30, 30), outline=(255, 255, 255), width=2)
        w, h = base.size
        img.paste((255, 255, 255), (1280 - w - 18, 720 - h - 18, 1280 - 14, 720 - 14))
        img.paste(base, (1280 - w - 16, 720 - h - 16))
        return img

    world.reset()
    timeline.play()
    world.step(render=False)
    # Pegasus 靠 timeline 事件呼叫 sim_start_stop 啟動 backend；Isaac 6.2 下這個事件沒送到（2026-12-07 實測），
    # 這裡在 timeline 已播放後補呼叫一次，sim_start_stop 自己會檢查 is_playing 與是否已啟動
    if not vehicle._sim_running:
        vehicle.sim_start_stop(None)
    print("SIM_STARTED", vehicle._sim_running, flush=True)

    dt_render = world.get_rendering_dt() if not a.no_render else world.get_physics_dt()
    frames, sim_t, n_saved, n_read = [], 0.0, 0, 0
    prof_started = False
    flew, landed_frames = False, 0
    done_path = out / a.done_file
    t_start = time.perf_counter()
    step = 0
    while app.is_running():
        t0 = time.perf_counter()
        world.step(render=not a.no_render)
        t1 = time.perf_counter()
        sim_t = world.current_time
        p = vehicle.state.position
        frames.append((sim_t, (t1 - t0) * 1000.0, float(p[0]), float(p[1]), float(p[2])))
        if a.profile and not prof_started and sim_t >= a.warmup:
            prof.reset()
            if a.impl == "rs":
                vehicle._core.reset_stats()
            elif a.impl == "kit":
                vehicle.reset_stats()
            prof_started = True
            prof_t0, prof_wall0, prof_frame0 = sim_t, time.perf_counter(), len(frames)
        if (a.video or a.chase_readback) and step < OV_FRAMES:
            c = ov["center_enu"]
            if step == 0:
                cam.GetFocalLengthAttr().Set(20.955 / 2.0)  # tan(45°) = 1，水平視野 90°
            cam_xform.set_world_poses(positions=[[c[0], c[1], a.overview_height]], orientations=[[1.0, 0.0, 0.0, 0.0]])
            if step == OV_FRAMES - 1:
                rgba = annot.get_data()
                ov_img = Image.fromarray(np.asarray(rgba)[:, :, :3])
                ov_img.save(out / "overview.jpg", quality=92)
                # 小地圖：裁到道路範圍外加 15 m，縮成高 300 像素
                m = ov["m_per_px"]
                x0 = max(0, int(640 + (-15.0 - c[0]) / m)); x1 = min(1280, int(640 + (412.0 - c[0]) / m))
                y0 = max(0, int(360 - (17.0 - c[1]) / m)); y1 = min(720, int(360 - (-346.0 - c[1]) / m))
                inset["crop"] = (x0, y0)
                inset["scale"] = 300.0 / (y1 - y0)
                inset["base"] = ov_img.crop((x0, y0, x1, y1)).resize((round((x1 - x0) * inset["scale"]), 300))
                ov["inset_crop_px"] = [x0, y0, x1, y1]
                (out / "overview.json").write_text(json.dumps(ov, indent=2) + "\n")
                cam.GetFocalLengthAttr().Set(16.0)
                print("OVERVIEW_SAVED", json.dumps(ov), flush=True)
        elif a.video or a.chase_readback:
            target = np.array([p[0], p[1], p[2]])
            if a.chase_mode == "topdown":
                pos, q_cam = target + np.array([0.0, 0.0, a.chase_height]), [1.0, 0.0, 0.0, 0.0]
            else:
                pos = target + np.array([-4.5, -4.5, 3.0])
                q_cam = look_at_wxyz(pos, target)
            cam_xform.set_world_poses(positions=[pos.tolist()], orientations=[q_cam])
            if a.chase_readback:
                rgba = annot.get_data()
                if rgba is not None and getattr(rgba, "size", 0) > 0:
                    n_read += 1
            elif step % 2 == 0:
                rgba = annot.get_data()
                if rgba is not None and getattr(rgba, "size", 0) > 0:
                    img = Image.fromarray(np.asarray(rgba)[:, :, :3])
                    if onboard is not None:
                        ob_rgba = onboard["annot"].get_data()
                        if ob_rgba is not None and getattr(ob_rgba, "size", 0) > 0:
                            ob_img = Image.fromarray(np.asarray(ob_rgba)[:, :, :3])
                            w_, h_ = ob_img.size
                            img.paste((255, 255, 255), (1280 - w_ - 18, 14, 1280 - 14, h_ + 18))
                            img.paste(ob_img, (1280 - w_ - 16, 16))
                            onboard["frames"] += 1
                    if a.inset_map and inset["base"] is not None:
                        img = compose(img, float(p[0]), float(p[1]))
                    img.save(out / "video" / f"{n_saved:06d}.jpg", quality=88)
                    n_saved += 1
        step += 1
        if step % 600 == 0:
            if a.impl == "rs":
                st = vehicle._core.status() if vehicle._core is not None else {}
                link = {k: st.get(k) for k in ("received_first_heartbeat", "received_first_actuator", "connected", "actuator_messages", "lockstep_timeouts")}
            elif a.impl == "kit":
                st = vehicle.status()
                link = {k: st.get(k) for k in ("received_first_heartbeat", "received_first_actuator", "connected", "actuator_messages",
                                               "lockstep_timeouts", "kit_callbacks", "kit_steps", "kit_last_rc")}
            else:
                b = vehicle._backends[0]
                link = {"hb": getattr(b, "_received_first_hearbeat", None), "act": getattr(b, "_received_first_actuator", None),
                        "conn": getattr(b, "_connection", None) is not None, "running": getattr(b, "_is_running", None)}
            print("STATUS", json.dumps({"sim_t": round(sim_t, 2), "enu": [round(float(x), 2) for x in p], **link,
                                        "calls": dict(prof.CNT) if a.profile else None,
                                        "rotor_ref": [round(float(x), 1) for x in rotor_ref()]}), flush=True)
        if step % 60 == 0 and done_path.exists():
            break
        if a.done_on_landed:
            ref = rotor_ref()
            flew = flew or p[2] > 1.0
            landed_frames = landed_frames + 1 if flew and p[2] < 0.15 and not any(ref) else 0
            if landed_frames > 120:
                break
        if sim_t >= a.duration:
            break
    wall = time.perf_counter() - t_start

    with open(out / "frames.csv", "w") as f:
        f.write("sim_t,frame_ms,e,n,u\n")
        for r in frames:
            f.write(f"{r[0]:.4f},{r[1]:.3f},{r[2]:.4f},{r[3]:.4f},{r[4]:.4f}\n")
    ms = [r[1] for r in frames[len(frames) // 10:]] or [0.0]
    res = {
        "scene": a.scene, "fc": a.fc, "impl": a.impl, "lockstep": not a.no_lockstep, "render": not a.no_render,
        "video": a.video, "chase_mode": a.chase_mode, "onboard_cam": ({k: v for k, v in onboard.items() if k != "annot"} if onboard else None), "overview": ov, "chase_readback": a.chase_readback, "chase_frames_read": n_read, "res": list(a.res),
        "renderer_resolution": [carb.settings.get_settings().get("/app/renderer/resolution/width"),
                                carb.settings.get_settings().get("/app/renderer/resolution/height")],
        "physics_dt": world.get_physics_dt(), "rendering_dt": world.get_rendering_dt(),
        "sim_seconds": round(sim_t, 3), "wall_seconds": round(wall, 3),
        "realtime_factor": round(sim_t / wall, 4) if wall > 0 else None,
        "frames": len(frames), "frame_ms_mean": round(statistics.mean(ms), 3),
        "frame_ms_p95": round(sorted(ms)[int(0.95 * (len(ms) - 1))], 3), "video_frames": n_saved,
        "done_file_seen": done_path.exists(), "final_position_enu": [round(float(x), 3) for x in vehicle.state.position],
    }
    if a.rtt and RTT["rtt_ms"]:
        r = sorted(RTT["rtt_ms"])
        q = lambda f: round(r[min(len(r) - 1, int(f * (len(r) - 1)))], 3)
        sd = {}
        for x in RTT["step_delay"]:
            sd[str(x)] = sd.get(str(x), 0) + 1
        res["rtt"] = {"matched": len(r), "unmatched": RTT["unmatched"], "ms_mean": round(statistics.mean(r), 3),
                      "ms_p50": q(0.5), "ms_p95": q(0.95), "ms_p99": q(0.99), "ms_max": round(r[-1], 3),
                      "step_delay_histogram": dict(sorted(sd.items(), key=lambda kv: int(kv[0])))}
    if a.impl == "rs" and vehicle._core is not None:
        st = vehicle._core.status()
        res["rs_status"] = {k: st.get(k) for k in ("steps", "actuator_messages", "heartbeats_sent", "lockstep_timeouts", "connected",
                                                   "rx_messages", "tx_messages", "crc_errors", "io_errors", "tx_dropped")}
        res["pegasus_rs_so"] = str(pathlib.Path(pegasus_rs.__file__).name)
    if a.impl == "kit":
        st = vehicle.status()
        res["rs_status"] = {k: st.get(k) for k in ("steps", "actuator_messages", "heartbeats_sent", "lockstep_timeouts", "connected",
                                                   "rx_messages", "tx_messages", "crc_errors", "io_errors", "tx_dropped")}
        res["kit_status"] = {k: st.get(k) for k in ("kit_callbacks", "kit_steps", "kit_sim_time", "kit_last_rc")}
        res["kit_info"] = vehicle.kit_info
        res["pegasus_kit_so"] = kit_impl.so_identity()
    kit_stats = None
    if a.profile and prof_started:
        rs_stats = vehicle._core.stats() if a.impl == "rs" else None
        if a.impl == "kit":
            # C++ 端累計的讀狀態、Rust step、施力寫成 rs 的格式；等待 PX4 取 Rust 核心的 mavlink_wait
            kit_stats = vehicle.stats()
            kit_impl.feed_profile(prof, kit_stats)
            rs_stats = kit_stats["core"]
        snap = prof.snapshot(rs_wait=rs_stats["mavlink_wait"]["ns"] / 1e9 if rs_stats and "mavlink_wait" in rs_stats else (0.0 if rs_stats else None))
        span_sim = sim_t - prof_t0
        frame_wall = sum(r[1] for r in frames[prof_frame0:]) / 1000.0
        res["profile"] = {
            "sim_seconds": round(span_sim, 3), "frame_wall_seconds": round(frame_wall, 4),
            "per_sim_second_ms": {k: round(v * 1000.0 / span_sim, 3) for k, v in snap["seconds"].items()},
            "frame_wall_per_sim_second_ms": round(frame_wall * 1000.0 / span_sim, 3),
            "calls": snap["calls"],
        }
        if rs_stats:
            res["profile"]["rs_core_per_sim_second_ms"] = {k: round(v.get("ns", 0) / 1e6 / span_sim, 3) for k, v in rs_stats.items()}
        if kit_stats:
            # kit 模式下 read_state、rs_step、apply 都在 C++ 回呼內量，不含 Python；callback 是整個回呼
            res["profile"]["kit_per_sim_second_ms"] = {k: round(kit_stats[k]["ns"] / 1e6 / span_sim, 3)
                                                       for k in ("read_state", "rs_step", "apply", "callback")}
            res["profile"]["kit_counters"] = {k: kit_stats[k] for k in ("skipped_invalid", "read_failures", "apply_failures", "step_errors")}
            res["profile"]["kit_callback_calls"] = kit_stats["callback"]["calls"]
        py = snap["seconds"]["python_compute"]
        res["profile"]["python_compute_share_of_frame_wall"] = round(py / frame_wall, 4) if frame_wall > 0 else None
        res["profile"]["wait_share_of_frame_wall"] = round(snap["seconds"].get("mavlink_wait", 0.0) / frame_wall, 4) if frame_wall > 0 else None
    (out / "fly.json").write_text(json.dumps(res, ensure_ascii=False, indent=2) + "\n")
    print("RESULT", json.dumps(res, ensure_ascii=False))
    if a.impl == "kit":
        vehicle.detach()  # 先取消物理步訂閱並釋放 tensor view，再停 timeline
    timeline.stop()
    app.close()


if __name__ == "__main__":
    main()
