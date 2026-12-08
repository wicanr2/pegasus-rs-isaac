"""fly.py --impl kit：pegasus-rs 第 2 級（rust/pegasus-kit）在 Isaac 6.2 內的接法。

Python 只做一次性的工作：照常以 Pegasus 的 Multirotor 生成 Iris（USD 參照與初始位姿），移除它註冊的 Python 物理回呼，
timeline 播放後以 ctypes 載入 libpegasus_kit.so 並呼叫一次 pegasus_kit_attach。之後每個物理步由 C++ 薄殼訂閱，
讀機身狀態、經 C ABI 呼叫 Rust 核心（感測器、推力與阻力、MAVLink、lockstep）、施力、設旋翼動畫，不經過 Python。
每個渲染幀 Python 只呼叫 pegasus_kit_frame 取位置與旋翼參考（frames.csv、狀態列、--done-on-landed 用）。

剖析（--profile）：C++ 端累計讀狀態、Rust step、施力的時間，結束時以 prof.add 寫成與 --impl rs 相同的
read_state、rs_step、apply，等待 PX4 的時間取 Rust 核心的 mavlink_wait 段，交給 prof.snapshot(rs_wait=...)。
"""
import ctypes as C
import pathlib
import sys

from pegasus.simulator.logic.vehicles.multirotor import Multirotor

REPO = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "rust" / "pegasus-kit" / "py"))
import pegasus_kit_ctypes as K  # noqa: E402


class KitMultirotor(Multirotor):
    """Iris 的生成沿用 Pegasus；物理步改由 libpegasus_kit.so 處理。

    core_config 的鍵：connection（None 表示不連線）、baud、lockstep、profile，其餘用 Rust 預設值（與 --impl rs 相同）。
    """

    def __init__(self, *args, core_config=None, fixed_omega=None, so_path=None, **kw):
        self._kit_core_config = dict(core_config or {})
        self._fixed_omega = fixed_omega
        self._kit = None
        self._lib = K.load(so_path)
        self._frame = K.KitFrame()
        self.kit_info = ""
        super().__init__(*args, **kw)
        # Vehicle.__init__ 以 add_physics_callback 註冊了 Python 的 _physics_step；第 2 級不需要，移除
        self._world.remove_physics_callback(self._stage_prefix + "/physics_step")

    # ------------------------------------------------------------ 生命週期（Vehicle.sim_start_stop 呼叫）

    def start(self):
        if self._kit is None:
            self.attach()

    def stop(self):
        super().stop()
        self.detach()

    def attach(self):
        """在 world.reset()、timeline.play() 之後呼叫一次：建 tensor view、Rust 核心並訂閱物理步。"""
        import isaacsim.core.experimental.utils.stage as stage_utils
        from isaacsim.core.experimental.prims import Articulation

        stage_id = stage_utils.get_stage_id(stage_utils.get_current_stage(backend="usd"))
        art_path = Articulation.fetch_articulation_root_api_prim_paths(self._stage_prefix)[0]
        if art_path is None:
            raise RuntimeError(f"{self._stage_prefix} 底下找不到 ArticulationRootAPI")
        n = self._thrusters._num_rotors
        if n != K.NUM_ROTORS:
            raise RuntimeError(f"只支援 {K.NUM_ROTORS} 個旋翼，設定是 {n}")
        cc = self._kit_core_config
        core, conn = K.core_config(self._lib, connection=cc.get("connection"), baud=cc.get("baud", 115200),
                                   lockstep=cc.get("lockstep", True), profile=cc.get("profile", True))
        paths = [self._stage_prefix + p for p in ["/body"] + ["/rotor" + str(i) for i in range(n)]]
        cfg = K.KitConfig()
        cfg.stage_id = int(stage_id)
        cfg.backend = b"physx"
        for i, p in enumerate(paths):
            cfg.body_paths[i] = p.encode()
        cfg.articulation_path = art_path.encode()
        for i in range(n):
            cfg.joint_names[i] = ("joint" + str(i)).encode()
        cfg.pre_step, cfg.order = 1, 0  # 同 SimulationContext.add_physics_callback
        if self._fixed_omega is not None:
            cfg.use_fixed_reference = 1
            for i in range(n):
                cfg.fixed_reference[i] = float(self._fixed_omega)
        cfg.core = core
        err = C.create_string_buffer(2048)
        h = self._lib.pegasus_kit_attach(C.byref(cfg), err, len(err))
        del conn  # 連線字串要活到 attach 返回；之後 Rust 已解析成自己的字串
        if not h:
            raise RuntimeError("pegasus_kit_attach 失敗：" + err.value.decode(errors="replace"))
        self._kit = h
        self.kit_info = self._lib.pegasus_kit_info(h).decode(errors="replace")
        print("KIT_ATTACHED", self.kit_info, flush=True)

    def detach(self):
        if self._kit is not None:
            self._lib.pegasus_kit_detach(self._kit)
            self._kit = None

    # ------------------------------------------------------------ 每幀的便宜查詢

    def frame(self):
        if self._kit is not None:
            self._lib.pegasus_kit_frame(self._kit, C.byref(self._frame))
        return self._frame

    @property
    def state(self):
        """位置取自 C++ 端最近一步讀到的機身位置；其他欄位不更新（第 2 級不在 Python 維護 State）。"""
        f = self.frame()
        if f.valid:
            self._state.position = [f.pos[0], f.pos[1], f.pos[2]]
        return self._state

    def rotor_reference(self):
        return list(self.frame().rotor_reference) if self._kit is not None else [0.0] * K.NUM_ROTORS

    # ------------------------------------------------------------ 狀態與剖析

    def status(self):
        if self._kit is None:
            return {}
        st = K.CoreStatus()
        self._lib.pegasus_kit_core_status(self._kit, C.byref(st))
        d = st.to_dict()
        f = self.frame()
        d.update({"kit_callbacks": f.callbacks, "kit_steps": f.steps, "kit_sim_time": f.sim_time, "kit_last_rc": f.last_rc})
        return d

    def stats(self):
        if self._kit is None:
            return None
        s = K.KitStats()
        self._lib.pegasus_kit_stats(self._kit, C.byref(s))
        return s.to_dict()

    def reset_stats(self):
        if self._kit is not None:
            self._lib.pegasus_kit_reset_stats(self._kit)


def feed_profile(prof, stats):
    """把 C++ 端的累計時間寫進 prof（格式同 --impl rs），回傳 rs_wait 秒數（Rust 核心的 mavlink_wait 段）。"""
    for key in ("read_state", "rs_step", "apply"):
        prof.ACC[key] = stats[key]["ns"] / 1e9
        prof.CNT[key] = stats[key]["calls"]
    return stats["core"]["mavlink_wait"]["ns"] / 1e9


def so_identity(path=None):
    """記進 fly.json：載入的 .so 檔名與 sha256。"""
    import hashlib

    p = pathlib.Path(path or K.DEFAULT_SO)
    return {"name": p.name, "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}
