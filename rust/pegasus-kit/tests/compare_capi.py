"""驗收 b：同樣輸入下，C ABI（libpegasus_kit.so 內的 pegasus_core_*）與 PyO3（pegasus_rs.Core）的 step 輸出逐位元相同。

兩邊各建一個不連線的核心（connection None），每步餵相同的位姿與速度：
- PyO3 收 float32 numpy 陣列，同第 1 級在 Isaac 內的接法（tensor API 的 .numpy() 是 float32）。
- C ABI 收同一組 float32 轉 float64 的值，同 C++ 薄殼的轉換（tensor 的 float 轉 double）。
dt 是 float32 的 1/250 轉 float64，同物理回呼收到的值。旋翼參考每 50 步隨機換一次（含負值與超過 1,100）。

比對：forces、torques、rotor_anim 以 64 位元樣式比較；另比 SensorMsg 與模擬真值 42 個欄位（PyO3 debug_state 對
pegasus_core_debug_sensor），以及 status 的旋翼參考、旋翼速度、步數。另量兩邊 Rust 核心內部的 step 段耗時。
"""
import argparse
import ctypes as C
import json
import pathlib
import platform
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "py"))
import pegasus_kit_ctypes as K  # noqa: E402
import pegasus_rs  # noqa: E402

CASES = [
    {"name": "noise_off", "noise": False, "seed": 0, "rng": 1},
    {"name": "noise_on_seed42", "noise": True, "seed": 42, "rng": 2},
    {"name": "noise_on_seed7_origin_taipei", "noise": True, "seed": 7, "rng": 3,
     "origin": {"latitude": 25.0330, "longitude": 121.5654, "altitude": 10.0}},
]


def bits(a):
    return np.ascontiguousarray(np.asarray(a, dtype=np.float64)).view(np.uint64)


def py_debug_vector(d):
    out = []
    for f in K.DEBUG_SENSOR_FIELDS:
        v = d[f[0]][f[1]]
        out.append(float(v[f[2]]) if len(f) == 3 else float(v))
    return np.array(out, dtype=np.float64)


def run_case(lib, case, steps):
    origin = case.get("origin", {})
    py_cfg = {"connection": None, "noise": case["noise"], "seed": case["seed"], "profile": True, **origin}
    py = pegasus_rs.Core(py_cfg)
    cfg, _keep = K.core_config(lib, connection=None, noise=case["noise"], seed=case["seed"], profile=True)
    for k, v in origin.items():
        setattr(cfg, k, v)
    err = C.create_string_buffer(256)
    h = lib.pegasus_core_new(C.byref(cfg), err, len(err))
    assert h, err.value.decode()
    rng = np.random.default_rng(case["rng"])
    dt = float(np.float32(1.0 / 250.0))
    out = K.StepOut()
    dbg = (C.c_double * len(K.DEBUG_SENSOR_FIELDS))()
    bad = {"forces": 0, "torques": 0, "rotor_anim": 0, "sensor": 0, "status": 0}
    first_bad = None
    max_abs = 0.0
    try:
        for k in range(steps):
            if k % 50 == 0:
                ref = rng.uniform(-200.0, 1300.0, 4)
                py.set_rotor_reference([float(x) for x in ref])
                lib.pegasus_core_set_rotor_reference(h, K.darr(ref))
            pos = rng.normal(0.0, 50.0, 3).astype(np.float32)
            quat = rng.normal(0.0, 1.0, 4).astype(np.float32)
            lin = rng.normal(0.0, 5.0, 3).astype(np.float32)
            ang = rng.normal(0.0, 2.0, 3).astype(np.float32)
            f, t, a = py.step(dt, pos, quat, lin, ang)
            rc = lib.pegasus_core_step(h, dt, K.darr(pos.astype(np.float64)), K.darr(quat.astype(np.float64)),
                                       K.darr(lin.astype(np.float64)), K.darr(ang.astype(np.float64)), C.byref(out))
            assert rc == K.PEGASUS_OK, rc
            cf = np.array([list(r) for r in out.forces])
            ct = np.array([list(r) for r in out.torques])
            ca = np.array(list(out.rotor_anim))
            for key, x, y in (("forces", f, cf), ("torques", t, ct), ("rotor_anim", a, ca)):
                if not np.array_equal(bits(x), bits(y)):
                    bad[key] += 1
                    max_abs = max(max_abs, float(np.max(np.abs(np.asarray(x) - y))))
                    first_bad = first_bad or (k, key)
            n = lib.pegasus_core_debug_sensor(h, dbg, len(dbg))
            assert n == len(K.DEBUG_SENSOR_FIELDS), n
            pv = py_debug_vector(py.debug_state())
            cv = np.array(list(dbg))
            if not np.array_equal(bits(pv), bits(cv)):
                bad["sensor"] += 1
                first_bad = first_bad or (k, "sensor", [K.DEBUG_SENSOR_FIELDS[i] for i in np.nonzero(bits(pv) != bits(cv))[0][:5]])
            if k % 97 == 0 or k == steps - 1:
                st = K.CoreStatus()
                lib.pegasus_core_status(h, C.byref(st))
                ps = py.status()
                if (list(st.rotor_reference) != ps["rotor_reference"] or list(st.rotor_velocity) != ps["rotor_velocity"]
                        or st.steps != ps["steps"]):
                    bad["status"] += 1
        # 零範數四元數：兩邊都拒絕
        z = np.zeros(4, np.float32)
        try:
            py.step(dt, z[:3], z, z[:3], z[:3])
            py_zero = "no error"
        except ValueError as e:
            py_zero = str(e)
        rc_zero = lib.pegasus_core_step(h, dt, K.darr([0] * 3), K.darr([0] * 4), K.darr([0] * 3), K.darr([0] * 3), C.byref(out))
        ph = (K.PhaseStat * K.NUM_PHASES)()
        lib.pegasus_core_stats(h, ph, None)
        c_step_us = ph[6].ns / max(ph[6].calls, 1) / 1000.0
        py_step_us = py.stats()["step"]["ns"] / max(py.stats()["step"]["calls"], 1) / 1000.0
    finally:
        lib.pegasus_core_free(h)
    return {
        "name": case["name"], "noise": case["noise"], "seed": case["seed"], "origin": origin or "預設",
        "steps": steps, "mismatched_steps": bad, "first_mismatch": first_bad, "max_abs_diff_outputs": max_abs,
        "zero_quaternion": {"pyo3": py_zero, "capi_rc": rc_zero},
        "rust_step_phase_us_mean": {"capi": round(c_step_us, 3), "pyo3_incl_conversion": round(py_step_us, 3)},
        "pass": all(v == 0 for v in bad.values()) and rc_zero == K.PEGASUS_ERR_ZERO_QUATERNION and "zero norm" in py_zero,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--so", default=str(K.DEFAULT_SO))
    ap.add_argument("--steps", type=int, default=10000)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    lib = K.load(a.so)
    t0 = time.time()
    res = [run_case(lib, c, a.steps) for c in CASES]
    report = {
        "test": "C ABI 與 PyO3 的 step 輸出逐位元對照",
        "date": time.strftime("%Y-%m-%d %H:%M:%S"),
        "python": platform.python_version(), "numpy": np.__version__,
        "pegasus_rs_so": pathlib.Path(pegasus_rs.__file__).name,
        "kit_so": pathlib.Path(a.so).name,
        "cases": res, "pass": all(r["pass"] for r in res), "seconds": round(time.time() - t0, 1),
    }
    txt = json.dumps(report, ensure_ascii=False, indent=2)
    print(txt)
    if a.out:
        pathlib.Path(a.out).write_text(txt + "\n")
    sys.exit(0 if report["pass"] else 1)


if __name__ == "__main__":
    main()
