"""驗收 2：MAVLink 收送與 lockstep。

A. 位元組對照：原版 PX4MavlinkBackend（tcpin，經 RefVehicle 跑原版 _physics_step）與 pegasus_rs.Core 各接一個
   假的 PX4（pymavlink tcp 用戶端）。兩邊餵同一組狀態與同一組致動命令，雜訊開啟且同一種子，lockstep。
   每步收下兩邊送出的框，以 pymavlink 解碼後逐欄比較，並比較原始位元組；也比較每步的力與旋翼參考。
B. lockstep 與 GIL：假 PX4 在另一個 Python 執行緒，收到 HIL_SENSOR 後延遲 2 ms 才回 HIL_ACTUATOR_CONTROLS。
   Core 等待時若沒有釋放 GIL，假 PX4 無法執行，會卡到 lockstep_timeout。檢查每步都等到一則命令、採用的旋翼參考
   等於 controls×1000+100、下一步的推力等於 k·ω²。
C. 不 lockstep：每步之前送 3 則命令，Core 與原版都要把佇列讀空、採用最後一則。
D. 第一個 HEARTBEAT 之前：不送任何資料；HEARTBEAT 之前到的致動命令丟棄。
E. 序列埠：以 pty 代替 ST-LINK 虛擬序列埠，921600 baud，收送一輪。
F. lockstep_timeout 逾時，以及無限等待中收到 SIGINT 時 step 丟 KeyboardInterrupt（等待時有定期檢查訊號）。

用法（容器內）：python3 tests/mavlink_test.py --pegasus /pegasus [--out results/mavlink.json]
"""
import argparse
import json
import os
import socket
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pegasus_ref  # noqa: E402  （匯入時設定 MAVLINK20=1）

DT = 1.0 / 250.0
K_ROTOR = 8.54858e-6


def rel_err(a, b):
    a = np.asarray(a, dtype=np.float64).ravel()
    b = np.asarray(b, dtype=np.float64).ravel()
    d = float(np.max(np.abs(a - b)))
    if d == 0.0:
        return 0.0
    s = float(np.max(np.abs(b)))
    return d / s if s > 0 else float("inf")


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def connect_fake(port):
    from pymavlink import mavutil
    return mavutil.mavlink_connection(f"tcp:127.0.0.1:{port}", source_system=1, source_component=1)


def send_hb(fake):
    from pymavlink import mavutil
    m = mavutil.mavlink
    fake.mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_PX4, 0, 0, m.MAV_STATE_STANDBY)


def send_act(fake, controls, mode, t_us=0):
    fake.mav.hil_actuator_controls_send(int(t_us), [float(x) for x in controls], int(mode), 0)


def collect(fake, until_type=None, timeout=1.0):
    """收下目前到達的框；指定 until_type 時阻塞到收到該型別（最多 timeout 秒）。"""
    out = []
    deadline = time.time() + timeout
    while True:
        m = fake.recv_match(blocking=False)
        if m is not None:
            if m.get_type() != "BAD_DATA":
                out.append(m)
            if until_type is not None and m.get_type() == until_type:
                return out
            continue
        if until_type is None or time.time() > deadline:
            return out
        fake.select(0.01)


def expected_ref(controls, mode):
    if int(mode) & 128:
        return [(float(np.float32(c)) + 0.0) * 1000.0 + 100.0 for c in controls[:4]]
    return [0.0] * 4


def frame_info(m):
    buf = bytes(m.get_msgbuf())
    return {"type": m.get_type(), "seq": m.get_seq(), "sys": m.get_srcSystem(), "comp": m.get_srcComponent(),
            "len": buf[1], "payload": buf[10:10 + buf[1]], "raw": buf, "fields": m.to_dict()}


# ---------------------------------------------------------------- A

def part_a(pegasus_rs, n, seed):
    traj = pegasus_ref.trajectory(n, seed=77)
    port_py = free_port()
    backend = pegasus_ref.mavlink_backend(port_py, lockstep=True)
    ref = pegasus_ref.RefVehicle(backend, noise=True)
    backend.start()
    core = pegasus_rs.Core({"connection": "tcpin:127.0.0.1:0", "lockstep": True, "noise": True, "seed": seed,
                            "lockstep_timeout": 5.0})
    port_rs = core.status()["port"]
    fa, fb = connect_fake(port_py), connect_fake(port_rs)
    # HEARTBEAT 之前先送一則致動命令：原版 wait_heartbeat 會丟掉它
    for f in (fa, fb):
        send_act(f, [0.9] * 16, 129)
        send_hb(f)
    np.random.seed(seed)
    frames_py, frames_rs = [], []
    force_err = 0.0
    ref_mismatch = 0
    steps_with_frames = 0
    for k in range(n):
        exp_py = backend._received_first_hearbeat
        exp_rs = core.status()["received_first_heartbeat"]
        args = (traj["pos"][k], traj["quat_wxyz"][k], traj["lin_vel"][k], traj["ang_vel"][k])
        io = ref.step(DT, *args)
        f, t, a = core.step(DT, *args)
        # 阻力經旋轉矩陣換算，scipy（BLAS）與 Rust 的累加次序不同，差在最後一個位元，所以用相對誤差
        for r in range(5):
            force_err = max(force_err, rel_err(f[r], io.forces[r]), rel_err(t[r], io.torques[r]))
        force_err = max(force_err, rel_err(a, io.rotor_anim))
        if list(map(float, backend._rotor_data.input_reference)) != core.status()["rotor_reference"]:
            ref_mismatch += 1
        ga = collect(fa, "HIL_GPS" if exp_py else None)
        gb = collect(fb, "HIL_GPS" if exp_rs else None)
        frames_py += [(k, frame_info(m)) for m in ga]
        frames_rs += [(k, frame_info(m)) for m in gb]
        if any(m.get_type() == "HIL_SENSOR" for m in ga):
            steps_with_frames += 1
            send_act(fa, traj["controls"][k], traj["mode"][k], k)
        if any(m.get_type() == "HIL_SENSOR" for m in gb):
            send_act(fb, traj["controls"][k], traj["mode"][k], k)

    def split(fr):
        hb = [(k, x) for k, x in fr if x["type"] == "HEARTBEAT"]
        other = [(k, x) for k, x in fr if x["type"] != "HEARTBEAT"]
        return hb, other

    hb_py, ot_py = split(frames_py)
    hb_rs, ot_rs = split(frames_rs)
    same_len = len(ot_py) == len(ot_rs)
    type_step_mismatch = payload_mismatch = field_mismatch = raw_equal = 0
    first_diff = None
    for (kp, xp), (kr, xr) in zip(ot_py, ot_rs):
        if (kp, xp["type"]) != (kr, xr["type"]):
            type_step_mismatch += 1
        if xp["payload"] != xr["payload"] or (xp["sys"], xp["comp"]) != (xr["sys"], xr["comp"]):
            payload_mismatch += 1
            first_diff = first_diff or {"step": kp, "type": xp["type"], "python": xp["fields"], "rust": xr["fields"]}
        if {k: v for k, v in xp["fields"].items()} != {k: v for k, v in xr["fields"].items()}:
            field_mismatch += 1
        raw_equal += xp["raw"] == xr["raw"]
    hb_fields_equal = all(xp["fields"] == xr["fields"] and xp["payload"] == xr["payload"]
                          for (_, xp), (_, xr) in zip(hb_py, hb_rs))
    seq_ok = all(fr[i + 1][1]["seq"] == (fr[i][1]["seq"] + 1) % 256 for fr in (frames_py, frames_rs)
                 for i in range(len(fr) - 1))
    first_seq = (frames_py[0][1]["seq"] if frames_py else None, frames_rs[0][1]["seq"] if frames_rs else None)
    st = core.status()
    res = {
        "steps": n, "frames_python": len(frames_py), "frames_rust": len(frames_rs),
        "heartbeats_python": len(hb_py), "heartbeats_rust": len(hb_rs), "heartbeat_fields_equal": hb_fields_equal,
        "non_heartbeat_count_equal": same_len, "type_or_step_mismatch": type_step_mismatch,
        "payload_mismatch": payload_mismatch, "decoded_field_mismatch": field_mismatch,
        "raw_bytes_equal": raw_equal, "raw_compared": min(len(ot_py), len(ot_rs)),
        "seq_contiguous": seq_ok, "first_seq": first_seq,
        "src": (frames_rs[0][1]["sys"], frames_rs[0][1]["comp"]) if frames_rs else None,
        "max_rel_err_forces_torques_anim": force_err, "rotor_reference_mismatch_steps": ref_mismatch,
        "steps_with_sensor_frames": steps_with_frames, "rust_actuator_messages": st["actuator_messages"],
        "rust_lockstep_timeouts": st["lockstep_timeouts"], "first_payload_diff": first_diff,
    }
    res["pass"] = (same_len and type_step_mismatch == 0 and payload_mismatch == 0 and field_mismatch == 0
                   and hb_fields_equal and seq_ok and force_err < 1e-9 and ref_mismatch == 0
                   and st["lockstep_timeouts"] == 0 and len(ot_rs) > 0)
    core.close()
    backend.stop()
    return res


# ---------------------------------------------------------------- B

def part_b(pegasus_rs, n, delay):
    core = pegasus_rs.Core({"connection": "tcpin:127.0.0.1:0", "lockstep": True, "noise": False,
                            "lockstep_timeout": 5.0})
    port = core.status()["port"]
    rng = np.random.default_rng(5)
    sent = []          # (第幾則 HIL_SENSOR, controls, mode)
    stop = threading.Event()
    ready = threading.Event()
    ticks = [0]

    def fake():
        f = connect_fake(port)
        send_hb(f)
        ready.set()
        i = 0
        while not stop.is_set():
            m = f.recv_match(type="HIL_SENSOR", blocking=True, timeout=0.5)
            if m is None:
                continue
            time.sleep(delay)
            c = rng.uniform(-0.1, 1.1, 16).astype(np.float32)
            mode = 129 if i % 17 else 1
            send_act(f, c, mode, m.time_usec)
            sent.append((i, c, mode))
            i += 1

    def ticker():
        while not stop.is_set():
            ticks[0] += 1
            time.sleep(0.0005)

    th = threading.Thread(target=fake, daemon=True)
    tk = threading.Thread(target=ticker, daemon=True)
    th.start()
    tk.start()
    ready.wait(5)
    pos, q, v, w = [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    # 暖身：收到第一則致動命令之前不會阻塞，每步之間讓出時間給假 PX4
    t_end = time.time() + 5.0
    f_prev, _, _ = core.step(DT, pos, q, v, w)
    while not core.status()["received_first_actuator"] and time.time() < t_end:
        time.sleep(0.003)
        f_prev, _, _ = core.step(DT, pos, q, v, w)
    warm = core.status()
    refs, forces, acts, dts = [], [], [], []
    core.reset_stats()
    ticks0 = (ticks[0], time.perf_counter())
    for k in range(n):
        t0 = time.perf_counter()
        f, _, _ = core.step(DT, pos, q, v, w)
        dts.append(time.perf_counter() - t0)
        st = core.status()
        refs.append(st["rotor_reference"])
        acts.append(st["actuator_messages"])
        forces.append(f[1:, 2].copy())
    ticks1 = (ticks[0], time.perf_counter())
    stop.set()
    th.join(2)
    tk.join(2)
    st = core.status()
    s = core.stats()
    # lockstep 下每步恰好採用一則命令
    prev = [warm["actuator_messages"]] + acts[:-1]
    one_per_step = all(a - p == 1 for a, p in zip(acts, prev))
    # 採用的是依序收到的最後一則：第 A 則（1 起算）命令換算後要等於旋翼參考
    ref_ok = ref_bad = 0
    for r, a in zip(refs, acts):
        exp = expected_ref(sent[a - 1][1], sent[a - 1][2])
        if r == exp:
            ref_ok += 1
        else:
            ref_bad += 1
    # 推力用的是上一步採用的參考
    thrust_bad = 0
    prev_refs = [warm["rotor_reference"]] + refs[:-1]
    for fk, rk in zip(forces, prev_refs):
        om = np.clip(np.array(rk), 0.0, 1100.0)
        if not np.array_equal(fk, K_ROTOR * (om * om)):
            thrust_bad += 1
    wait_ms = s["mavlink_wait"]["ns"] / 1e6
    steady = np.array(dts) * 1e3
    res = {
        "steps": n, "reply_delay_ms": delay * 1e3, "lockstep_timeouts": st["lockstep_timeouts"],
        "actuator_messages": st["actuator_messages"], "one_actuator_per_step": one_per_step,
        "reference_checked": ref_ok + ref_bad, "reference_mismatch": ref_bad, "thrust_mismatch": thrust_bad,
        "step_ms_mean": float(steady.mean()), "step_ms_min": float(steady.min()),
        "mavlink_wait_ms_total": wait_ms, "mavlink_wait_calls": s["mavlink_wait"]["calls"],
        "ticker_rate_hz_during_steps": (ticks1[0] - ticks0[0]) / (ticks1[1] - ticks0[1]),
        "crc_errors": st["crc_errors"],
    }
    res["pass"] = bool(st["lockstep_timeouts"] == 0 and one_per_step and ref_bad == 0 and ref_ok == n
                   and thrust_bad == 0 and steady.min() >= delay * 1e3 * 0.9)
    core.close()
    return res


# ---------------------------------------------------------------- C

def part_c(pegasus_rs, n):
    port_py = free_port()
    backend = pegasus_ref.mavlink_backend(port_py, lockstep=False)
    ref = pegasus_ref.RefVehicle(backend, noise=False)
    backend.start()
    core = pegasus_rs.Core({"connection": "tcpin:127.0.0.1:0", "lockstep": False, "noise": False})
    fa, fb = connect_fake(port_py), connect_fake(core.status()["port"])
    for f in (fa, fb):
        send_hb(f)
    rng = np.random.default_rng(9)
    pos, q, v, w = [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    bad_rs = bad_py = 0
    acts_prev = 0
    drained_bad = 0
    for k in range(n):
        last = None
        if k >= 2:
            for _ in range(3):
                c = rng.uniform(0, 1, 16).astype(np.float32)
                for f in (fa, fb):
                    send_act(f, c, 129)
                last = c
        ref.step(DT, pos, q, v, w)
        core.step(DT, pos, q, v, w)
        collect(fa)
        collect(fb)
        st = core.status()
        if last is not None:
            exp = expected_ref(last, 129)
            bad_rs += st["rotor_reference"] != exp
            bad_py += list(map(float, backend._rotor_data.input_reference)) != exp
            drained_bad += (st["actuator_messages"] - acts_prev) != 3
        acts_prev = st["actuator_messages"]
    res = {"steps": n, "rust_reference_mismatch": bad_rs, "python_reference_mismatch": bad_py,
           "steps_not_draining_3": drained_bad}
    res["pass"] = bad_rs == 0 and bad_py == 0 and drained_bad == 0
    core.close()
    backend.stop()
    return res


# ---------------------------------------------------------------- D

def part_d(pegasus_rs):
    port_py = free_port()
    backend = pegasus_ref.mavlink_backend(port_py, lockstep=True)
    ref = pegasus_ref.RefVehicle(backend, noise=False)
    backend.start()
    core = pegasus_rs.Core({"connection": "tcpin:127.0.0.1:0", "lockstep": True, "noise": False})
    fa, fb = connect_fake(port_py), connect_fake(core.status()["port"])
    pos, q, v, w = [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    for _ in range(20):
        ref.step(DT, pos, q, v, w)
        core.step(DT, pos, q, v, w)
    time.sleep(0.05)
    before = (len(collect(fa)), len(collect(fb)))
    for f in (fa, fb):
        send_act(f, [0.5] * 16, 129)   # HEARTBEAT 之前的命令要被丟掉
        send_hb(f)
    time.sleep(0.01)
    ref.step(DT, pos, q, v, w)
    core.step(DT, pos, q, v, w)
    st = core.status()
    after_hb_step = (len(collect(fa)), len(collect(fb)))
    ref.step(DT, pos, q, v, w)
    core.step(DT, pos, q, v, w)
    time.sleep(0.01)
    next_step = ([m.get_type() for m in collect(fa)], [m.get_type() for m in collect(fb)])
    res = {
        "frames_before_heartbeat": before, "heartbeat_received": (backend._received_first_hearbeat,
                                                                  st["received_first_heartbeat"]),
        "reference_after_heartbeat": (list(map(float, backend._rotor_data.input_reference)), st["rotor_reference"]),
        "frames_in_heartbeat_step": after_hb_step, "frames_next_step": next_step,
    }
    res["pass"] = (before == (0, 0) and res["heartbeat_received"] == (True, True)
                   and res["reference_after_heartbeat"] == ([0.0] * 4, [0.0] * 4)
                   and after_hb_step == (0, 0) and next_step[0] == next_step[1]
                   and next_step[1] == ["HEARTBEAT", "HIL_SENSOR", "HIL_GPS"])
    core.close()
    backend.stop()
    return res


# ---------------------------------------------------------------- E

def part_e(pegasus_rs):
    from pymavlink import mavutil
    master, slave = os.openpty()
    path = os.ttyname(slave)
    core = pegasus_rs.Core({"connection": path, "baud": 921600, "lockstep": True, "noise": False,
                            "lockstep_timeout": 2.0})
    mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    os.write(master, mav.heartbeat_encode(2, 12, 0, 0, 3).pack(mav))
    pos, q, v, w = [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    got = []
    sent = None
    for k in range(6):
        core.step(DT, pos, q, v, w)
        time.sleep(0.01)
        try:
            os.set_blocking(master, False)
            data = os.read(master, 65536)
        except BlockingIOError:
            data = b""
        msgs = mav.parse_buffer(data) or []
        got += [m.get_type() for m in msgs]
        if any(m.get_type() == "HIL_SENSOR" for m in msgs):
            sent = [0.6, 0.7, 0.8, 0.9] + [0.0] * 12
            os.write(master, mav.hil_actuator_controls_encode(0, sent, 129, 0).pack(mav))
    st = core.status()
    exp = expected_ref(np.array(sent, dtype=np.float32), 129) if sent else None
    res = {"device": "pty", "received_types": sorted(set(got)), "hil_sensor_count": got.count("HIL_SENSOR"),
           "rotor_reference": st["rotor_reference"], "expected": exp, "lockstep_timeouts": st["lockstep_timeouts"]}
    res["pass"] = ("HIL_SENSOR" in got and "HIL_GPS" in got and "HEARTBEAT" in got and st["rotor_reference"] == exp
                   and st["lockstep_timeouts"] == 0)
    core.close()
    os.close(master)
    os.close(slave)
    return res


# ---------------------------------------------------------------- F

def part_f(pegasus_rs):
    """lockstep 逾時（lockstep_timeout）與等待中按 Ctrl-C（SIGINT）。"""
    import signal
    pos, q, v, w = [0.0, 0.0, 1.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]

    def armed_core(timeout):
        cfg = {"connection": "tcpin:127.0.0.1:0", "lockstep": True, "noise": False}
        if timeout is not None:
            cfg["lockstep_timeout"] = timeout
        core = pegasus_rs.Core(cfg)
        f = connect_fake(core.status()["port"])
        send_hb(f)
        time.sleep(0.01)
        core.step(DT, pos, q, v, w)            # 收到 HEARTBEAT
        core.step(DT, pos, q, v, w)            # 送出第一組感測資料
        collect(f, "HIL_GPS")
        send_act(f, [0.5] * 16, 129)
        time.sleep(0.01)
        core.step(DT, pos, q, v, w)            # 非阻塞讀到第一則命令，之後每步都要等
        assert core.status()["received_first_actuator"]
        return core, f

    core, f = armed_core(0.2)
    t0 = time.perf_counter()
    core.step(DT, pos, q, v, w)                # 假 PX4 不回，等 0.2 s 後逾時
    t_timeout = time.perf_counter() - t0
    timeouts = core.status()["lockstep_timeouts"]
    core.close()

    core, f = armed_core(None)                 # 與原版相同，無限等待
    timer = threading.Timer(0.3, lambda: os.kill(os.getpid(), signal.SIGINT))
    timer.start()
    t0 = time.perf_counter()
    try:
        core.step(DT, pos, q, v, w)
        interrupted = False
    except KeyboardInterrupt:
        interrupted = True
    t_int = time.perf_counter() - t0
    core.close()
    res = {"timeout_s": t_timeout, "lockstep_timeouts": timeouts, "keyboard_interrupt": interrupted,
           "interrupt_after_s": t_int}
    res["pass"] = bool(0.18 < t_timeout < 0.4 and timeouts == 1 and interrupted and 0.28 < t_int < 0.5)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pegasus", required=True)
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    pegasus_ref.load(a.pegasus)
    import pegasus_rs

    out = {}
    for name, fn in [("A_bytes_vs_python", lambda: part_a(pegasus_rs, a.steps, 1234)),
                     ("B_lockstep_gil", lambda: part_b(pegasus_rs, 500, 0.002)),
                     ("C_no_lockstep_drain", lambda: part_c(pegasus_rs, 200)),
                     ("D_first_heartbeat", lambda: part_d(pegasus_rs)),
                     ("E_serial_pty", lambda: part_e(pegasus_rs)),
                     ("F_timeout_interrupt", lambda: part_f(pegasus_rs))]:
        t0 = time.time()
        r = fn()
        r["seconds"] = round(time.time() - t0, 2)
        out[name] = r
        print(name, "通過" if r["pass"] else "未通過",
              json.dumps({k: v for k, v in r.items() if k not in ("first_payload_diff",)}, ensure_ascii=False,
                         default=str))
        if not r["pass"] and r.get("first_payload_diff"):
            print("  第一個不同的框：", r["first_payload_diff"])
    ok = all(r["pass"] for r in out.values())
    print("驗收 2：", "通過" if ok else "未通過")
    if a.out:
        with open(a.out, "w") as fh:
            json.dump({"pass": ok, "parts": out}, fh, ensure_ascii=False, indent=1, default=str)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
