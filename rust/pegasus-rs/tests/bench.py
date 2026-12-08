"""驗收 3：每步耗時，pegasus_rs.Core.step 對 Pegasus 原版 Python（不含 Isaac 讀寫）。

兩種情境，各跑 --steps 步（預設 10,000），每種情境 Python、Rust 交替各跑 --rounds 輪：
- offline：不連線。Python 用原版 _physics_step 搭不收送的原版 backend（update_sensor、update_state 照跑），
  Rust 用 connection=None。量的是狀態換算、推力阻力、四個感測器、模擬真值。
- mavlink：tcpin 連到另一個行程的假 PX4（先送 HEARTBEAT，之後每 4 ms 送一則 HIL_ACTUATOR_CONTROLS，收到的資料全丟），
  不 lockstep。每步多了收訊與送出 HIL_SENSOR、HIL_GPS（每秒一則 HEARTBEAT）。
輸入是 float32 numpy 陣列（Isaac tensor API 的型別），每步取一列。

Python 的每步時間含假 Isaac 物件的呼叫（get_world_poses、get_velocities、apply_forces_and_torques_at_pos、
set_dof_velocities 等），另外單獨量這些假呼叫的耗時列在 fake_isaac_us，可自行扣除。
Rust 的每步時間含 PyO3 參數轉換與三個輸出陣列的建立。

用法（容器內）：python3 tests/bench.py --pegasus /pegasus [--steps 10000] [--rounds 3] [--out results/bench.json]
"""
import argparse
import gc
import json
import multiprocessing as mp
import os
import platform
import select
import socket
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pegasus_ref  # noqa: E402

DT = 1.0 / 250.0


def summarize(ns):
    us = np.asarray(ns, dtype=np.float64) / 1e3
    return {"mean_us": float(us.mean()), "p50_us": float(np.percentile(us, 50)), "p95_us": float(np.percentile(us, 95)),
            "p99_us": float(np.percentile(us, 99)), "max_us": float(us.max()), "n": int(us.size)}


def sink(port, hb, act, stop_evt):
    """假 PX4：連線、送 HEARTBEAT，之後每 4 ms 送一則致動命令，收到的資料全部丟棄。"""
    s = socket.create_connection(("127.0.0.1", port))
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.sendall(hb)
    nxt = time.monotonic() + 0.004
    while not stop_evt.is_set():
        r, _, _ = select.select([s], [], [], max(0.0, nxt - time.monotonic()))
        if r:
            if not s.recv(65536):
                break
        if time.monotonic() >= nxt:
            s.sendall(act)
            nxt += 0.004
    s.close()


def frames():
    from pymavlink import mavutil
    mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    hb = bytes(mav.heartbeat_encode(2, 12, 0, 0, 3).pack(mav))
    act = bytes(mav.hil_actuator_controls_encode(0, [0.5] * 4 + [0.0] * 12, 129, 0).pack(mav))
    return hb, act


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def run_steps(step, traj, n):
    pos, q, v, w = traj["pos"], traj["quat_wxyz"], traj["lin_vel"], traj["ang_vel"]
    out = np.empty(n, dtype=np.int64)
    clock = time.perf_counter_ns
    for k in range(n):
        i = k % len(pos)
        t0 = clock()
        step(DT, pos[i], q[i], v[i], w[i])
        out[k] = clock() - t0
    return out


def python_offline(traj, n, seed):
    backend = pegasus_ref.scripted_backend()
    backend.set_reference([600.0, 610.0, 620.0, 630.0])
    ref = pegasus_ref.RefVehicle(backend, noise=True)
    np.random.seed(seed)
    return run_steps(ref.step, traj, n), None


def rust_offline(traj, n, seed, pegasus_rs):
    core = pegasus_rs.Core({"connection": None, "noise": True, "seed": seed})
    core.set_rotor_reference([600.0, 610.0, 620.0, 630.0])
    t = run_steps(core.step, traj, n)
    return t, core.stats()


def with_sink(port, fn):
    hb, act = frames()
    ctx = mp.get_context("fork")
    stop = ctx.Event()
    p = ctx.Process(target=sink, args=(port, hb, act, stop), daemon=True)
    p.start()
    try:
        return fn()
    finally:
        stop.set()
        p.join(3)
        if p.is_alive():
            p.terminate()


def wait_hb(step, received, traj, timeout=5.0):
    t_end = time.time() + timeout
    while not received() and time.time() < t_end:
        step(DT, traj["pos"][0], traj["quat_wxyz"][0], traj["lin_vel"][0], traj["ang_vel"][0])
        time.sleep(0.001)
    assert received(), "假 PX4 的 HEARTBEAT 沒有收到"


def python_mavlink(traj, n, seed):
    port = free_port()
    backend = pegasus_ref.mavlink_backend(port, lockstep=False)
    ref = pegasus_ref.RefVehicle(backend, noise=True)
    backend.start()

    def go():
        wait_hb(ref.step, lambda: backend._received_first_hearbeat, traj)
        np.random.seed(seed)
        t = run_steps(ref.step, traj, n)
        return t, {"heartbeats": None, "rotor_reference": list(map(float, backend._rotor_data.input_reference))}

    try:
        return with_sink(port, go)
    finally:
        backend.stop()


def rust_mavlink(traj, n, seed, pegasus_rs):
    core = pegasus_rs.Core({"connection": "tcpin:127.0.0.1:0", "lockstep": False, "noise": True, "seed": seed})
    port = core.status()["port"]

    def go():
        wait_hb(core.step, lambda: core.status()["received_first_heartbeat"], traj)
        core.reset_stats()
        t = run_steps(core.step, traj, n)
        st = core.status()
        return t, {"stats": core.stats(), "tx_messages": st["tx_messages"], "actuator_messages": st["actuator_messages"],
                   "rotor_reference": st["rotor_reference"]}

    try:
        return with_sink(port, go)
    finally:
        core.close()


def python_phases(traj, n, seed):
    """原版四段各自的耗時（offline）。"""
    backend = pegasus_ref.scripted_backend()
    backend.set_reference([600.0, 610.0, 620.0, 630.0])
    ref = pegasus_ref.RefVehicle(backend, noise=True)
    np.random.seed(seed)
    acc = np.zeros(4)
    clock = time.perf_counter_ns
    for k in range(n):
        i = k % len(traj["pos"])
        acc += ref.phases(DT, traj["pos"][i], traj["quat_wxyz"][i], traj["lin_vel"][i], traj["ang_vel"][i], clock)
    names = ["update_state", "update", "update_sensors", "update_sim_state"]
    return {k: float(v / n / 1e3) for k, v in zip(names, acc)}


def fake_isaac_cost(traj, n):
    """假 Isaac 物件呼叫的耗時：與 vehicle.update_state、multirotor.update 中的 Isaac 呼叫相同。"""
    backend = pegasus_ref.scripted_backend()
    ref = pegasus_ref.RefVehicle(backend, noise=False)
    v = ref.v
    forces = np.zeros((5, 3))
    torques = np.zeros((5, 3))
    vel = np.zeros((1, 4))
    v._articulation = pegasus_ref.FakeArticulation("x")
    v._joint_indices = [0, 1, 2, 3]
    clock = time.perf_counter_ns
    t = np.empty(n, dtype=np.int64)
    for k in range(n):
        i = k % len(traj["pos"])
        t0 = clock()
        pegasus_ref.IO.set_inputs(traj["pos"][i], traj["quat_wxyz"][i], traj["lin_vel"][i], traj["ang_vel"][i])
        body = v.rigid_prim("/body")
        positions, orientations = body.get_world_poses()
        lv, av = body.get_velocities()
        positions.numpy()[0], orientations.numpy()[0], av.numpy()[0], lv.numpy()[0]
        prims = v._get_batch_prims()
        prims.apply_forces_and_torques_at_pos(forces, torques, local_frame=True)
        v._articulation.set_dof_velocities(vel, dof_indices=v._joint_indices)
        t[k] = clock() - t0
    return summarize(t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pegasus", required=True)
    ap.add_argument("--steps", type=int, default=10000)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    pegasus_ref.load(a.pegasus)
    import pegasus_rs
    import scipy
    import pymavlink

    traj = pegasus_ref.trajectory(a.steps, seed=11, dtype=np.float32)
    n = a.steps
    # 暖身（載入 numpy C-API、scipy 快取等）
    python_offline(traj, 200, 1)
    rust_offline(traj, 200, 1, pegasus_rs)

    res = {"env": {"python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
                   "pymavlink": getattr(pymavlink, "__version__", "2.4.50"), "pegasus_rs": pegasus_rs.__version__,
                   "cpu": platform.processor() or platform.machine(), "affinity": sorted(os.sched_getaffinity(0)),
                   "gc_enabled": gc.isenabled()},
           "steps": n, "rounds": a.rounds, "cases": {}}
    for case in ["offline", "mavlink"]:
        rounds = []
        for r in range(a.rounds):
            if case == "offline":
                tp, _ = python_offline(traj, n, 100 + r)
                tr, extra = rust_offline(traj, n, 100 + r, pegasus_rs)
            else:
                tp, _ = python_mavlink(traj, n, 100 + r)
                tr, extra = rust_mavlink(traj, n, 100 + r, pegasus_rs)
            sp, sr = summarize(tp), summarize(tr)
            rounds.append({"python": sp, "rust": sr, "rust_extra": extra})
            print(f"[{case} 第 {r + 1} 輪] Python 平均 {sp['mean_us']:.2f} µs、p95 {sp['p95_us']:.2f} µs；"
                  f"Rust 平均 {sr['mean_us']:.2f} µs、p95 {sr['p95_us']:.2f} µs；平均比 {sp['mean_us'] / sr['mean_us']:.1f} 倍")
        med = lambda side, key: float(np.median([x[side][key] for x in rounds]))  # noqa: E731
        res["cases"][case] = {
            "rounds": rounds,
            "median_of_rounds": {side: {k: med(side, k) for k in ["mean_us", "p50_us", "p95_us", "p99_us", "max_us"]}
                                 for side in ["python", "rust"]},
        }
        m = res["cases"][case]["median_of_rounds"]
        print(f"[{case} 各輪中位數] Python 平均 {m['python']['mean_us']:.2f} µs、p95 {m['python']['p95_us']:.2f} µs；"
              f"Rust 平均 {m['rust']['mean_us']:.2f} µs、p95 {m['rust']['p95_us']:.2f} µs")
    res["python_phases_offline_us"] = python_phases(traj, n, 5)
    res["fake_isaac_us"] = fake_isaac_cost(traj, n)
    # Rust 各段（offline 最後一輪與 mavlink 最後一輪）換成每次呼叫的 µs
    for case in ["offline", "mavlink"]:
        extra = res["cases"][case]["rounds"][-1]["rust_extra"]
        st = extra["stats"] if case == "mavlink" else extra
        res[f"rust_phases_{case}_us"] = {k: (v["ns"] / v["calls"] / 1e3 if v["calls"] else 0.0) for k, v in st.items()}
    print("Python 各段（offline，µs/步）：", {k: round(v, 2) for k, v in res["python_phases_offline_us"].items()})
    print("Rust 各段（offline，µs/次）：", {k: round(v, 3) for k, v in res["rust_phases_offline_us"].items()})
    print("Rust 各段（mavlink，µs/次）：", {k: round(v, 3) for k, v in res["rust_phases_mavlink_us"].items()})
    print("假 Isaac 呼叫（µs/步）：", {k: round(v, 2) for k, v in res["fake_isaac_us"].items() if k != "n"})
    if a.out:
        with open(a.out, "w") as fh:
            json.dump(res, fh, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
