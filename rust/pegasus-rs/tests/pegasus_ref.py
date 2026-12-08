"""在 Isaac 外執行 Pegasus 原版 Python 程式碼，當作 pegasus_rs 的對照組。

做法：以假模組頂替 carb、pxr、omni.usd、isaacsim.* 與 PegasusInterface，不改 Pegasus 原始檔；
Pegasus 的上層套件以只設 __path__ 的空模組頂替，避免執行會匯入 Isaac UI 的 __init__.py。
載具以 object.__new__(Multirotor) 建立（略過要連 Isaac stage 的建構子），再直接呼叫原版的
vehicle._physics_step(dt)，所以 update_state、update、update_sensors、update_sim_state 都是原版程式碼。
Isaac 的讀寫由假的 RigidPrim、Articulation 提供：讀取回傳測試給的陣列，施力與 joint 速度記錄下來比對。

用法：
    import pegasus_ref
    pegasus_ref.load("/pegasus")              # Pegasus 原始碼根目錄（含 pegasus/ 套件）
    v = pegasus_ref.RefVehicle(noise=False, backend=pegasus_ref.scripted_backend())
    rec = v.step(dt, pos, quat_wxyz, lin_vel, ang_vel)   # rec.forces (5,3)、rec.torques (5,3)、rec.rotor_anim (4,)
"""
import os
import sys
import types

import numpy as np

# pymavlink 以 MAVLink 2 編碼（PX4 送 v2，原版 pymavlink 收到第一個 v2 位元組後也會切到 v2）
os.environ.setdefault("MAVLINK20", "1")

ORIGIN = (38.736832, -9.137977, 90.0)


class _Tensor:
    """假的 tensor：只提供 .numpy()。"""

    def __init__(self, a):
        self._a = a

    def numpy(self):
        return self._a


class IsaacIO:
    """假的 Isaac 讀寫：輸入由 set_inputs 給，輸出記在屬性上。"""

    def __init__(self):
        self.pos = np.zeros((1, 3))
        self.quat = np.array([[1.0, 0.0, 0.0, 0.0]])
        self.lin_vel = np.zeros((1, 3))
        self.ang_vel = np.zeros((1, 3))
        self.forces = None
        self.torques = None
        self.rotor_anim = None

    def set_inputs(self, pos, quat_wxyz, lin_vel, ang_vel):
        self.pos = np.asarray(pos).reshape(1, 3)
        self.quat = np.asarray(quat_wxyz).reshape(1, 4)
        self.lin_vel = np.asarray(lin_vel).reshape(1, 3)
        self.ang_vel = np.asarray(ang_vel).reshape(1, 3)
        self.forces = None
        self.torques = None
        self.rotor_anim = None


IO = IsaacIO()


class FakeRigidPrim:
    def __init__(self, paths, **kw):
        self.paths = paths

    def is_physics_tensor_entity_valid(self):
        return True

    def get_world_poses(self):
        return _Tensor(IO.pos), _Tensor(IO.quat)

    def get_velocities(self):
        return _Tensor(IO.lin_vel), _Tensor(IO.ang_vel)

    def apply_forces_and_torques_at_pos(self, forces=None, torques=None, positions=None, local_frame=False):
        assert local_frame
        IO.forces = np.array(forces, dtype=np.float64, copy=True)
        IO.torques = np.array(torques, dtype=np.float64, copy=True)


class FakeArticulation:
    def __init__(self, path, **kw):
        self.path = path

    def get_dof_indices(self, names):
        return _Tensor(np.arange(len(names)))

    def set_dof_velocities(self, vel, dof_indices=None):
        IO.rotor_anim = np.array(vel, dtype=np.float64, copy=True).reshape(-1)


def _mod(name, **attrs):
    m = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


def _pkg(name, path=None):
    m = _mod(name)
    m.__path__ = [path] if path else []
    return m


class _FakePegasusInterface:
    px4_path = "/nonexistent/PX4-Autopilot"
    latitude, longitude, altitude = ORIGIN

    def __init__(self, *a, **k):
        pass


class _FakeVehicleManager:
    @classmethod
    def get_vehicle_manager(cls):
        return cls()

    def add_vehicle(self, *a):
        pass

    def remove_vehicle(self, *a):
        pass


_loaded = None


def load(root):
    """以假模組頂替 Isaac 相依後匯入 Pegasus 原版模組，回傳命名空間。"""
    global _loaded
    if _loaded is not None:
        return _loaded
    noop = lambda *a, **k: None  # noqa: E731
    _mod("carb", log_info=noop, log_warn=noop, log_error=noop)
    _mod("pxr", Usd=types.SimpleNamespace(Prim=object), Gf=types.SimpleNamespace(Matrix4d=object, Rotation=object))
    _pkg("omni")
    _mod("omni.usd", get_world_transform_matrix=noop, get_stage_next_free_path=lambda stage, p, b: p)
    for p in ["isaacsim", "isaacsim.core", "isaacsim.core.utils", "isaacsim.core.api", "isaacsim.core.api.robots",
              "isaacsim.core.experimental"]:
        _pkg(p)
    _mod("isaacsim.core.utils.prims", define_prim=noop, get_prim_at_path=noop)
    _mod("isaacsim.core.api.robots.robot", Robot=type("Robot", (), {}))
    _mod("isaacsim.core.experimental.prims", RigidPrim=FakeRigidPrim, Articulation=FakeArticulation)

    logic = os.path.join(root, "pegasus", "simulator", "logic")
    assert os.path.isfile(os.path.join(logic, "vehicles", "multirotor.py")), logic
    _pkg("pegasus", os.path.join(root, "pegasus"))
    _pkg("pegasus.simulator", os.path.join(root, "pegasus", "simulator"))
    _pkg("pegasus.simulator.logic", logic)
    _pkg("pegasus.simulator.logic.backends", os.path.join(logic, "backends"))
    _pkg("pegasus.simulator.logic.vehicles", os.path.join(logic, "vehicles"))
    _pkg("pegasus.simulator.logic.interface", os.path.join(logic, "interface"))
    _mod("pegasus.simulator.logic.interface.pegasus_interface", PegasusInterface=_FakePegasusInterface)
    _mod("pegasus.simulator.logic.vehicle_manager", VehicleManager=_FakeVehicleManager)

    from pegasus.simulator.logic.vehicles.multirotor import Multirotor
    from pegasus.simulator.logic.state import State
    from pegasus.simulator.logic.sensors import Barometer, IMU, Magnetometer, GPS
    from pegasus.simulator.logic.thrusters import QuadraticThrustCurve
    from pegasus.simulator.logic.dynamics import LinearDrag
    from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig

    _loaded = types.SimpleNamespace(
        Multirotor=Multirotor, State=State, Barometer=Barometer, IMU=IMU, Magnetometer=Magnetometer, GPS=GPS,
        QuadraticThrustCurve=QuadraticThrustCurve, LinearDrag=LinearDrag,
        PX4MavlinkBackend=PX4MavlinkBackend, PX4MavlinkBackendConfig=PX4MavlinkBackendConfig,
    )
    return _loaded


# 雜訊全關時的感測器設定（雜訊密度與隨機遊走設 0；氣壓計的 1 Pa 雜訊沒有設定項，另外處理）
ZERO_NOISE = {
    "imu": {"gyroscope": {"noise_density": 0.0, "random_walk": 0.0},
            "accelerometer": {"noise_density": 0.0, "random_walk": 0.0}},
    "magnetometer": {"noise_density": 0.0, "random_walk": 0.0},
    "gps": {"gps_xy_random_walk": 0.0, "gps_z_random_walk": 0.0, "gps_xy_noise_density": 0.0,
            "gps_z_noise_density": 0.0, "gps_vxy_noise_density": 0.0, "gps_vz_noise_density": 0.0},
}


def scripted_backend():
    """不連線的原版 PX4MavlinkBackend：update() 不收送，input_reference 由測試指定。
    update_sensor、update_state 仍是原版程式碼，所以 SensorMsg 與模擬真值可以比對。"""
    ns = _loaded

    class ScriptedBackend(ns.PX4MavlinkBackend):
        def update(self, dt):
            pass

        def set_reference(self, ref):
            self._rotor_data._input_reference = [float(x) for x in ref]

    return ScriptedBackend(ns.PX4MavlinkBackendConfig({"px4_autolaunch": False}))


def mavlink_backend(port, lockstep=True):
    """連線的原版 PX4MavlinkBackend（tcpin），不自動啟動 PX4。"""
    ns = _loaded
    cfg = ns.PX4MavlinkBackendConfig({
        "px4_autolaunch": False, "connection_type": "tcpin", "connection_ip": "127.0.0.1",
        "connection_baseport": port, "enable_lockstep": lockstep,
    })
    return ns.PX4MavlinkBackend(cfg)


class RefVehicle:
    """原版 Multirotor 的 Isaac 外實例。"""

    def __init__(self, backend, noise=True, rates=None):
        """rates：各感測器更新率覆寫，例如 {"imu": 100.0, "gps": 10.0}；鍵為 imu、gps、barometer、magnetometer。"""
        ns = _loaded
        self.noise = noise
        rates = rates or {}

        def cfg(name):
            c = {k: dict(v) if isinstance(v, dict) else v for k, v in (ZERO_NOISE.get(name, {}) if not noise else {}).items()}
            if name in rates:
                c["update_rate"] = rates[name]
            return c

        v = object.__new__(ns.Multirotor)
        v._stage_prefix = "/World/quadrotor"
        v._vehicle_name = "quadrotor"
        v._rigid_prims = {}
        v._state = ns.State()
        self.baro = ns.Barometer(cfg("barometer"))
        self.imu = ns.IMU(cfg("imu"))
        self.mag = ns.Magnetometer(cfg("magnetometer"))
        self.gps = ns.GPS(cfg("gps"))
        v._sensors = [self.baro, self.imu, self.mag, self.gps]  # MultirotorConfig 預設次序
        for s in v._sensors:
            s.initialize(v, *ORIGIN)
        v._graphical_sensors = []
        v._graphs = []
        v._backends = [backend]
        v._thrusters = ns.QuadraticThrustCurve()
        v._drag = ns.LinearDrag([0.50, 0.30, 0.0])
        v._batch_prims = None
        v._articulation = None
        v._joint_indices = None
        self.v = v
        self.backend = backend

    def _baro_zero_noise(self):
        # 原版氣壓計固定有 1 Pa 的 Box–Muller 雜訊；雜訊關閉時讓它走「用上次的第二個值」分支並把該值設 0
        if not self.noise:
            self.baro._baro_rnd_use_last = True
            self.baro._baro_rnd_y2 = 0.0

    def step(self, dt, pos, quat_wxyz, lin_vel, ang_vel):
        IO.set_inputs(pos, quat_wxyz, lin_vel, ang_vel)
        self._baro_zero_noise()
        self.v._physics_step(dt)
        return IO

    def phases(self, dt, pos, quat_wxyz, lin_vel, ang_vel, clock):
        """與 step 相同，但分段計時（照 _physics_step 的四個呼叫），回傳各段 ns。"""
        IO.set_inputs(pos, quat_wxyz, lin_vel, ang_vel)
        self._baro_zero_noise()
        v = self.v
        t0 = clock()
        v.update_state(dt)
        t1 = clock()
        v.update(dt)
        t2 = clock()
        v.update_sensors(dt)
        t3 = clock()
        v.update_sim_state(dt)
        t4 = clock()
        return t1 - t0, t2 - t1, t3 - t2, t4 - t3

    def snapshot(self):
        """與 pegasus_rs.Core.debug_state() 同結構的原版狀態。"""
        v, b = self.v, self.backend
        st = v._state
        sd = b._sensor_data
        return {
            "state": {k: list(map(float, getattr(st, k))) for k in
                      ["position", "attitude", "linear_velocity", "linear_body_velocity", "angular_velocity",
                       "linear_acceleration"]},
            "imu": {"orientation": list(map(float, self.imu.state["orientation"])),
                    "angular_velocity": list(map(float, self.imu.state["angular_velocity"])),
                    "linear_acceleration": list(map(float, self.imu.state["linear_acceleration"])),
                    "gyroscope_bias": list(map(float, self.imu._gyroscope_bias)),
                    "accelerometer_bias": list(map(float, self.imu._accelerometer_bias))},
            "gps": {k: float(self.gps.state[k]) for k in
                    ["latitude", "longitude", "altitude", "eph", "epv", "speed", "velocity_north", "velocity_east",
                     "velocity_down", "fix_type", "cog", "sattelites_visible", "latitude_gt", "longitude_gt",
                     "altitude_gt"]},
            "barometer": {k: float(self.baro.state[k]) for k in ["absolute_pressure", "pressure_altitude", "temperature"]},
            "magnetometer": {"magnetic_field": list(map(float, self.mag.state["magnetic_field"]))},
            "sensor_msg": {k: getattr(sd, k) for k in
                           ["xacc", "yacc", "zacc", "xgyro", "ygyro", "zgyro", "abs_pressure", "pressure_alt",
                            "temperature", "xmag", "ymag", "zmag", "fix_type", "latitude_deg", "longitude_deg",
                            "altitude", "eph", "epv", "velocity", "velocity_north", "velocity_east", "velocity_down",
                            "cog", "satellites_visible"]},
            "sim_state": {"sim_attitude": list(map(float, sd.sim_attitude)),
                          "sim_acceleration": list(sd.sim_acceleration),
                          "sim_angular_vel": list(map(float, sd.sim_angular_vel)),
                          "sim_lat": sd.sim_lat, "sim_lon": sd.sim_lon, "sim_alt": sd.sim_alt,
                          "sim_ind_airspeed": sd.sim_ind_airspeed, "sim_true_airspeed": sd.sim_true_airspeed,
                          "sim_velocity_inertial": list(sd.sim_velocity_inertial)},
            "thrust": {"input_reference": list(map(float, v._thrusters._input_reference)),
                       "velocity": list(map(float, v._thrusters._velocity)),
                       "force": list(map(float, v._thrusters._force)),
                       "rolling_moment": float(v._thrusters._rolling_moment)},
        }


def trajectory(n, seed, dtype=np.float64):
    """產生 n 步的隨機狀態序列（含大姿態、加減速、速度變號、停在原點等情況）與旋翼參考、致動命令。

    回傳 dict：pos (n,3)、quat_wxyz (n,4)、lin_vel (n,3)、ang_vel (n,3)、rotor_ref (n,4)、controls (n,16)、mode (n,)。
    """
    rng = np.random.default_rng(seed)
    pos = np.zeros((n, 3))
    vel = np.zeros((n, 3))
    q = np.zeros((n, 4))
    w = np.zeros((n, 3))
    p = np.array([0.0, 0.0, 0.07])
    v = np.zeros(3)
    att = np.array([1.0, 0.0, 0.0, 0.0])
    dt = 1.0 / 250.0
    for k in range(n):
        seg = (k // 250) % 4
        if seg == 0:
            a = rng.normal(0.0, 3.0, 3)            # 平滑加減速
        elif seg == 1:
            a = rng.normal(0.0, 30.0, 3)           # 劇烈加減速
        elif seg == 2:
            a = -v / 0.2 + rng.normal(0, 1.0, 3)   # 減速，速度變號
        else:
            a = np.zeros(3)
        if k % 997 == 13:
            v = rng.normal(0, 20.0, 3)             # 速度跳變（碰撞類）
        v = v + a * dt
        p = p + v * dt
        if k % 1499 == 7:
            p = np.zeros(3)                        # 恰在原點（reprojection 的 c == 0 分支）
            v = np.zeros(3)
        omega = rng.normal(0.0, 2.0 if seg != 1 else 8.0, 3)
        dq = np.concatenate([[1.0], 0.5 * omega * dt])
        att = np.array([
            att[0] * dq[0] - att[1] * dq[1] - att[2] * dq[2] - att[3] * dq[3],
            att[0] * dq[1] + att[1] * dq[0] + att[2] * dq[3] - att[3] * dq[2],
            att[0] * dq[2] - att[1] * dq[3] + att[2] * dq[0] + att[3] * dq[1],
            att[0] * dq[3] + att[1] * dq[2] - att[2] * dq[1] + att[3] * dq[0],
        ])
        att /= np.linalg.norm(att)
        if k % 500 == 250:
            att = rng.normal(size=4)               # 任意姿態（含倒飛）
            att /= np.linalg.norm(att)
        pos[k], vel[k], q[k], w[k] = p, v, att, omega
    # 世界座標的大範圍位置：在第二半段整體平移數公里，測經緯度投影
    pos[n // 2:, :2] += rng.uniform(-5000, 5000, 2)
    rotor_ref = rng.uniform(-50.0, 1250.0, (n, 4))   # 含負值與超過 1100 的截斷
    rotor_ref[rng.random(n) < 0.05] = 0.0
    rotor_ref[rng.random(n) < 0.03] = 5.0             # 推力 < 0.1 N（旋翼動畫慢轉）
    controls = np.zeros((n, 16), dtype=np.float32)
    controls[:, :4] = rng.uniform(-0.2, 1.2, (n, 4)).astype(np.float32)
    controls[:, 4:] = rng.uniform(-1, 1, (n, 12)).astype(np.float32)
    mode = np.full(n, 129, dtype=np.uint8)
    mode[rng.random(n) < 0.05] = 1                    # 未解鎖：旋翼參考歸零
    mode[rng.random(n) < 0.05] = 128 | 64 | 1         # 帶其他旗標但已解鎖
    return {
        "pos": pos.astype(dtype), "quat_wxyz": q.astype(dtype), "lin_vel": vel.astype(dtype),
        "ang_vel": w.astype(dtype), "rotor_ref": rotor_ref, "controls": controls, "mode": mode,
    }
