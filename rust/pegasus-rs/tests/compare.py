"""驗收 1：pegasus_rs.Core 與 Pegasus 原版 Python 逐步對拍。

兩邊餵同一組隨機狀態序列與旋翼參考（不連線模式，旋翼參考由測試指定），每步比對：
力、力矩、旋翼動畫、State、IMU、GPS、氣壓計、磁力計、SensorMsg（送進 MAVLink 的值）、模擬真值、推力曲線內部值。

誤差定義：每個向量（或純量）取 max|rust − python| / max|python|，python 全為 0 時以絕對差判斷。
整數欄位（GPS 的 1e7 度、mm、cm/s 等）要完全相等，另計不相等的次數。

用法（容器內）：python3 -I tests/compare.py --pegasus /pegasus [--steps 10000] [--out results/compare.json]
"""
import argparse
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pegasus_ref  # noqa: E402

DT = 1.0 / 250.0


def rel_err(a, b):
    a = np.asarray(a, dtype=np.float64).ravel()
    b = np.asarray(b, dtype=np.float64).ravel()
    d = np.max(np.abs(a - b)) if a.size else 0.0
    if d == 0.0:
        return 0.0
    s = np.max(np.abs(b))
    return float(d / s) if s > 0 else float("inf")


class Tracker:
    def __init__(self):
        self.err = {}      # 欄位 -> (最大相對誤差, 步數)
        self.int_bad = {}  # 欄位 -> 不相等次數
        self.int_n = {}
        self.examples = {}

    def f(self, name, a, b, k):
        e = rel_err(a, b)
        if name not in self.err or e > self.err[name][0]:
            self.err[name] = (e, k)

    def i(self, name, a, b, k):
        self.int_n[name] = self.int_n.get(name, 0) + 1
        if list(np.ravel(a)) != list(np.ravel(b)):
            self.int_bad[name] = self.int_bad.get(name, 0) + 1
            self.examples.setdefault(name, (k, list(map(int, np.ravel(a))), list(map(int, np.ravel(b)))))
        else:
            self.int_bad.setdefault(name, 0)

    def worst(self):
        return max((v[0] for v in self.err.values()), default=0.0)


INT_FIELDS = {"fix_type", "latitude_deg", "longitude_deg", "altitude", "eph", "epv", "velocity", "velocity_north",
              "velocity_east", "velocity_down", "cog", "satellites_visible", "sim_acceleration", "sim_lat", "sim_lon",
              "sim_alt", "sim_ind_airspeed", "sim_true_airspeed", "sim_velocity_inertial"}


def compare_snap(tr, rs, py, k):
    for group in ["state", "imu", "gps", "barometer", "magnetometer", "sensor_msg", "sim_state", "thrust"]:
        for key, pv in py[group].items():
            rv = rs[group][key]
            name = f"{group}.{key}"
            if group in ("sensor_msg", "sim_state") and key in INT_FIELDS:
                tr.i(name, rv, pv, k)
            else:
                tr.f(name, rv, pv, k)


def run(case, traj, pegasus_rs, noise, seed, rates=None, steps=None):
    n = len(traj["pos"]) if steps is None else steps
    rates = rates or {}
    backend = pegasus_ref.scripted_backend()
    ref = pegasus_ref.RefVehicle(backend, noise=noise, rates=rates)
    cfg = {"connection": None, "noise": noise, "seed": seed}
    for name, r in rates.items():
        cfg[name] = {"update_rate": r}
    core = pegasus_rs.Core(cfg)
    if noise:
        np.random.seed(seed)
    tr = Tracker()
    t0 = time.time()
    for k in range(n):
        ref_r = traj["rotor_ref"][k]
        backend.set_reference(ref_r)
        core.set_rotor_reference([float(x) for x in ref_r])
        args = (traj["pos"][k], traj["quat_wxyz"][k], traj["lin_vel"][k], traj["ang_vel"][k])
        io = ref.step(DT, *args)
        f, t, a = core.step(DT, *args)
        for r in range(5):
            tr.f(f"forces[{r}]", f[r], io.forces[r], k)
            tr.f(f"torques[{r}]", t[r], io.torques[r], k)
        tr.f("rotor_anim", a, io.rotor_anim, k)
        compare_snap(tr, core.debug_state(), ref.snapshot(), k)
    worst = tr.worst()
    worst_field = max(tr.err.items(), key=lambda kv: kv[1][0])[0] if tr.err else None
    res = {
        "case": case, "steps": n, "noise": noise, "seed": seed, "rates": rates,
        "input_dtype": str(traj["pos"].dtype), "max_rel_err": worst, "worst_field": worst_field,
        "field_max_rel_err": {k: {"err": v[0], "step": v[1]} for k, v in sorted(tr.err.items())},
        "int_mismatch": {k: {"bad": tr.int_bad[k], "of": tr.int_n[k]} for k in sorted(tr.int_n)},
        "int_examples": {k: {"step": v[0], "rust": v[1], "python": v[2]} for k, v in tr.examples.items()},
        "seconds": round(time.time() - t0, 1),
    }
    bad_int = sum(v["bad"] for v in res["int_mismatch"].values())
    print(f"[{case}] {n} 步，最大相對誤差 {worst:.3e}（{worst_field}），整數欄位不相等 {bad_int} 次，{res['seconds']} s")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pegasus", required=True)
    ap.add_argument("--steps", type=int, default=10000)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    pegasus_ref.load(a.pegasus)
    import pegasus_rs

    n = a.steps
    t64 = pegasus_ref.trajectory(n, seed=2026, dtype=np.float64)
    t32 = pegasus_ref.trajectory(n, seed=2026, dtype=np.float32)
    results = [
        run("noise_off_f64", t64, pegasus_rs, noise=False, seed=0),
        run("noise_on_seed42_f64", t64, pegasus_rs, noise=True, seed=42),
        run("noise_on_rates_f64", t64, pegasus_rs, noise=True, seed=7,
            rates={"imu": 100.0, "gps": 10.0, "barometer": 50.0, "magnetometer": 75.0}),
        # Isaac tensor API 回傳 float32：原版在 NumPy 2 下部分運算以 float32 進行，這一組只記錄差異，不列入 1e-9 驗收
        run("noise_off_f32_informative", t32, pegasus_rs, noise=False, seed=0),
    ]
    gate = [r for r in results if not r["case"].endswith("informative")]
    ok = all(r["max_rel_err"] < 1e-9 for r in gate)
    int_ok = all(v["bad"] == 0 for r in gate for v in r["int_mismatch"].values())
    print("驗收（f64 輸入三組）：最大相對誤差 < 1e-9：", "通過" if ok else "未通過",
          "；整數欄位全相等：", "通過" if int_ok else "未通過")
    if a.out:
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        with open(a.out, "w") as fh:
            json.dump({"pass": ok and int_ok, "results": results}, fh, ensure_ascii=False, indent=1)
    return 0 if ok and int_ok else 1


if __name__ == "__main__":
    sys.exit(main())
