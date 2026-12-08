"""libpegasus_kit.so 的 ctypes 綁定：結構與函式原型對應 include/pegasus_core.h 與 include/pegasus_kit.h。

只用標準庫，Isaac 內（drone/sitl/kit_impl.py）與對拍測試（tests/compare_capi.py）共用。
結構欄位順序要與標頭一致；改標頭時同步改這裡並把 PEGASUS_KIT_ABI_VERSION 加一。
"""
import ctypes as C
import pathlib

ABI_VERSION = 1
NUM_ROTORS = 4
NUM_BODIES = 5
NUM_PHASES = 7
CORE_PHASES = ("state", "dynamics", "mavlink_wait", "mavlink_send", "sensors", "sim_state", "step")
# pegasus_core_debug_sensor 的欄位順序（見 rust/pegasus-rs/src/capi.rs）
DEBUG_SENSOR_FIELDS = (
    [("sensor_msg", k) for k in ("xacc", "yacc", "zacc", "xgyro", "ygyro", "zgyro", "abs_pressure", "pressure_alt",
                                 "temperature", "xmag", "ymag", "zmag", "fix_type", "latitude_deg", "longitude_deg",
                                 "altitude", "eph", "epv", "velocity", "velocity_north", "velocity_east", "velocity_down",
                                 "cog", "satellites_visible")]
    + [("sim_state", "sim_attitude", i) for i in range(4)]
    + [("sim_state", "sim_acceleration", i) for i in range(3)]
    + [("sim_state", "sim_angular_vel", i) for i in range(3)]
    + [("sim_state", k) for k in ("sim_lat", "sim_lon", "sim_alt", "sim_ind_airspeed", "sim_true_airspeed")]
    + [("sim_state", "sim_velocity_inertial", i) for i in range(3)]
)

PEGASUS_OK = 0
PEGASUS_ERR_ZERO_QUATERNION = 1
PEGASUS_ERR_ABORTED = 2

DEFAULT_SO = pathlib.Path(__file__).resolve().parents[1] / "out" / "libpegasus_kit.so"


class CoreConfig(C.Structure):
    _fields_ = [
        ("latitude", C.c_double), ("longitude", C.c_double), ("altitude", C.c_double),
        ("noise", C.c_bool), ("has_seed", C.c_bool), ("seed", C.c_uint32),
        ("profile", C.c_bool), ("lockstep", C.c_bool),
        ("connection", C.c_char_p), ("baud", C.c_uint32), ("lockstep_timeout_s", C.c_double),
    ]


class StepOut(C.Structure):
    _fields_ = [
        ("forces", (C.c_double * 3) * NUM_BODIES),
        ("torques", (C.c_double * 3) * NUM_BODIES),
        ("rotor_anim", C.c_double * NUM_ROTORS),
    ]


class CoreStatus(C.Structure):
    _fields_ = [
        ("received_first_heartbeat", C.c_bool), ("received_first_actuator", C.c_bool), ("received_actuator", C.c_bool),
        ("lockstep", C.c_bool), ("noise", C.c_bool), ("has_link", C.c_bool), ("connected", C.c_bool),
        ("last_mode", C.c_int32), ("port", C.c_int32), ("seq", C.c_int32),
        ("rotor_reference", C.c_double * NUM_ROTORS), ("rotor_velocity", C.c_double * NUM_ROTORS),
        ("current_utime", C.c_int64), ("steps", C.c_uint64), ("actuator_messages", C.c_uint64),
        ("heartbeats_sent", C.c_uint64), ("lockstep_timeouts", C.c_uint64),
        ("rx_bytes", C.c_uint64), ("rx_messages", C.c_uint64), ("tx_messages", C.c_uint64), ("tx_bytes", C.c_uint64),
        ("tx_dropped", C.c_uint64), ("accepts", C.c_uint64), ("disconnects", C.c_uint64), ("io_errors", C.c_uint64),
        ("crc_errors", C.c_uint64), ("unknown_messages", C.c_uint64),
    ]

    def to_dict(self):
        d = {}
        for name, _ in self._fields_:
            v = getattr(self, name)
            d[name] = list(v) if isinstance(v, C.Array) else v
        return d


class PhaseStat(C.Structure):
    _fields_ = [("ns", C.c_uint64), ("calls", C.c_uint64)]


class KitConfig(C.Structure):
    _fields_ = [
        ("stage_id", C.c_int64),
        ("backend", C.c_char_p),
        ("body_paths", C.c_char_p * NUM_BODIES),
        ("articulation_path", C.c_char_p),
        ("joint_names", C.c_char_p * NUM_ROTORS),
        ("pre_step", C.c_int32), ("order", C.c_int32),
        ("use_fixed_reference", C.c_int32),
        ("fixed_reference", C.c_double * NUM_ROTORS),
        ("core", CoreConfig),
    ]


class KitFrame(C.Structure):
    _fields_ = [
        ("pos", C.c_double * 3), ("quat_wxyz", C.c_double * 4), ("lin_vel", C.c_double * 3), ("ang_vel", C.c_double * 3),
        ("rotor_reference", C.c_double * NUM_ROTORS),
        ("sim_time", C.c_double), ("callbacks", C.c_uint64), ("steps", C.c_uint64),
        ("last_rc", C.c_int32), ("valid", C.c_int32),
    ]


class KitStats(C.Structure):
    _fields_ = [
        ("read_state", PhaseStat), ("rs_step", PhaseStat), ("apply", PhaseStat), ("callback", PhaseStat),
        ("skipped_invalid", C.c_uint64), ("read_failures", C.c_uint64), ("apply_failures", C.c_uint64),
        ("step_errors", C.c_uint64),
        ("core", PhaseStat * NUM_PHASES),
    ]

    def to_dict(self):
        d = {k: {"ns": getattr(self, k).ns, "calls": getattr(self, k).calls} for k in ("read_state", "rs_step", "apply", "callback")}
        for k in ("skipped_invalid", "read_failures", "apply_failures", "step_errors"):
            d[k] = getattr(self, k)
        d["core"] = {n: {"ns": self.core[i].ns, "calls": self.core[i].calls} for i, n in enumerate(CORE_PHASES)}
        return d


_P = C.c_void_p
_D3 = C.POINTER(C.c_double)


def load(path=None):
    """載入 libpegasus_kit.so、設定函式原型並檢查 ABI 版本。回傳 ctypes.CDLL。"""
    lib = C.CDLL(str(path or DEFAULT_SO))
    sig = {
        "pegasus_kit_abi_version": (C.c_uint32, []),
        "pegasus_kit_attach": (_P, [C.POINTER(KitConfig), C.c_char_p, C.c_size_t]),
        "pegasus_kit_detach": (None, [_P]),
        "pegasus_kit_frame": (None, [_P, C.POINTER(KitFrame)]),
        "pegasus_kit_stats": (None, [_P, C.POINTER(KitStats)]),
        "pegasus_kit_reset_stats": (None, [_P]),
        "pegasus_kit_core_status": (None, [_P, C.POINTER(CoreStatus)]),
        "pegasus_kit_info": (C.c_char_p, [_P]),
        "pegasus_core_default_config": (None, [C.POINTER(CoreConfig)]),
        "pegasus_core_new": (_P, [C.POINTER(CoreConfig), C.c_char_p, C.c_size_t]),
        "pegasus_core_free": (None, [_P]),
        "pegasus_core_step": (C.c_int, [_P, C.c_double, _D3, _D3, _D3, _D3, C.POINTER(StepOut)]),
        "pegasus_core_set_rotor_reference": (None, [_P, _D3]),
        "pegasus_core_status": (None, [_P, C.POINTER(CoreStatus)]),
        "pegasus_core_stats": (C.c_size_t, [_P, C.POINTER(PhaseStat), C.POINTER(C.c_char_p)]),
        "pegasus_core_reset_stats": (None, [_P]),
        "pegasus_core_close": (None, [_P]),
        "pegasus_core_request_abort": (None, [_P]),
        "pegasus_core_debug_sensor": (C.c_size_t, [_P, _D3, C.c_size_t]),
    }
    for name, (res, args) in sig.items():
        f = getattr(lib, name)
        f.restype, f.argtypes = res, args
    v = lib.pegasus_kit_abi_version()
    if v != ABI_VERSION:
        raise RuntimeError(f"libpegasus_kit.so 的 ABI 版本 {v}，綁定是 {ABI_VERSION}")
    return lib


def core_config(lib, connection=None, baud=115200, lockstep=True, lockstep_timeout=None, noise=True, seed=None,
                profile=True):
    """以 Rust 預設值為底建 CoreConfig；connection 為 None 表示不連線。回傳 (cfg, 要保留的位元組物件)。"""
    c = CoreConfig()
    lib.pegasus_core_default_config(C.byref(c))
    conn = connection.encode() if connection is not None else None
    c.connection = conn
    c.baud = baud
    c.lockstep = bool(lockstep)
    c.lockstep_timeout_s = float(lockstep_timeout) if lockstep_timeout else 0.0
    c.noise = bool(noise)
    c.has_seed = seed is not None
    c.seed = int(seed or 0)
    c.profile = bool(profile)
    return c, conn


def darr(xs):
    return (C.c_double * len(xs))(*[float(x) for x in xs])
