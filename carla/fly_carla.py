"""CARLA 1.0 Town01_Opt 上飛 Iris：pegasus-rs 算力並積分剛體，PX4 SITL lockstep，CARLA 同步模式只渲染。

在 CARLA 用戶端容器內執行（指令見根目錄 README「CARLA 上飛一次」），pegasus_rs 的 .so 由 --pegasus-rs 指定的目錄載入。輸出到 --out：
  fly.json     設定、伺服器版本、地面高度、每幀拆解、pegasus-rs 狀態與耗時、result
  frames.csv   每個渲染幀：模擬時間、牆鐘耗時與各段、Iris 真值位置（ENU）
  video.mp4    --video 時的追蹤相機影片（每 2 個渲染幀取 1 張，30 fps）

每幀（1/60 s 模擬時間）的次序：
  1. advance：pegasus-rs 跑到這一幀的物理步（250 Hz，約 4 步），每步經 PX4 lockstep 收送，並在 Rust 內積分剛體
  2. 以一次 apply_batch 送出替身道具與追蹤相機的新位姿
  3. world.tick()
  4. 有相機時等這一幀的影像到用戶端
座標：ENU (e, n, u) = CARLA (x, −y, z)。CARLA 沒有無人機資產，機身以 --prop 指定的道具代替，外觀與 Iris 不同。
"""
import argparse
import json
import math
import pathlib
import queue
import statistics
import subprocess
import sys
import time

import carla

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", type=int, default=2000)
ap.add_argument("--tm-port", type=int, default=8123)
ap.add_argument("--map", default="Town01_Opt")
ap.add_argument("--weather", default="ClearNoon")
ap.add_argument("--spawn", type=float, nargs=2, default=[168.0, -62.0], help="起飛點 ENU (e, n)，m")
ap.add_argument("--rest-height", type=float, default=0.0618,
                help="機身原點靜止時離地高度 m（Isaac 空地收據 sitl-empty 開頭的 u 值）")
ap.add_argument("--mass", type=float, default=1.62)
ap.add_argument("--physics-dt", type=float, default=0.004)
ap.add_argument("--render-dt", type=float, default=1.0 / 60.0)
ap.add_argument("--camera", choices=["chase", "none"], default="chase")
ap.add_argument("--no-rendering", action="store_true", help="CARLA no_rendering_mode，不渲染（對應 Isaac P3）")
ap.add_argument("--res", type=int, nargs=2, default=[1280, 720])
ap.add_argument("--fov", type=float, default=66.4,
                help="水平視野（度）。Isaac 追蹤相機焦距 16 mm、水平孔徑 20.955 mm，2·atan(20.955/32) = 66.4°")
ap.add_argument("--chase-offset", type=float, nargs=3, default=[-4.5, -4.5, 3.0], help="追蹤相機相對 Iris 的 ENU 位移 m（同 fly.py）")
ap.add_argument("--prop", default="static.prop.plasticbag")
ap.add_argument("--gallery", default="", help="逗號分隔的道具藍圖：在起飛點北方 3 m、離地 2 m 排成一列拍一張 gallery.png 後結束")
ap.add_argument("--video", action="store_true")
ap.add_argument("--connection", default="tcpin:localhost:4560")
ap.add_argument("--duration", type=float, default=150.0, help="模擬秒數上限")
ap.add_argument("--warmup", type=float, default=5.0, help="每幀統計從這個模擬秒開始（同 fly.py）")
ap.add_argument("--done-file", default="mission_done")
ap.add_argument("--pegasus-rs", default="/pegrs")
ap.add_argument("--connect-timeout", type=float, default=600)
ap.add_argument("--list-props", action="store_true", help="只列出 static.prop 藍圖與外框尺寸後結束")
ap.add_argument("--out", required=True)
a = ap.parse_args()
out = pathlib.Path(a.out)
out.mkdir(parents=True, exist_ok=True)


def connect():
    deadline = time.monotonic() + a.connect_timeout
    last = None
    while time.monotonic() < deadline:
        try:
            c = carla.Client(a.host, a.port)
            c.set_timeout(20.0)
            c.get_server_version()
            return c
        except RuntimeError as e:
            last = e
            time.sleep(5)
    raise SystemExit(f"連不上 CARLA 伺服器 {a.host}:{a.port}：{last}")


def pct(v, p):
    s = sorted(v)
    return s[min(len(s) - 1, int(round(p / 100 * (len(s) - 1))))]


def stats(v):
    return {"n": len(v), "mean": round(statistics.mean(v), 3), "p50": round(pct(v, 50), 3),
            "p95": round(pct(v, 95), 3), "max": round(max(v), 3)} if v else None


def quat_matrix(w, x, y, z):
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def enu_to_carla_rotation(q_wxyz):
    """FLU→ENU 姿態換成 CARLA 的 Rotation。R_c = S R S，S = diag(1, −1, 1)；欄是機身前、右、上在 CARLA 世界的方向。
    UE 的 FRotationMatrix：前 = (cp·cy, cp·sy, sp)，右的 z 分量 = −sr·cp，上的 z 分量 = cr·cp。"""
    r = quat_matrix(*q_wxyz)
    s = (1.0, -1.0, 1.0)
    rc = [[s[i] * r[i][j] * s[j] for j in range(3)] for i in range(3)]
    fx, fy, fz = rc[0][0], rc[1][0], rc[2][0]
    yaw = math.degrees(math.atan2(fy, fx))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, fz))))
    roll = math.degrees(math.atan2(-rc[2][1], rc[2][2]))
    return carla.Rotation(pitch=pitch, yaw=yaw, roll=roll), rc


def look_at(pos_c, target_c):
    dx, dy, dz = (target_c[i] - pos_c[i] for i in range(3))
    return carla.Rotation(pitch=math.degrees(math.atan2(dz, math.hypot(dx, dy))), yaw=math.degrees(math.atan2(dy, dx)), roll=0.0)


def list_props(world):
    rows = []
    for bp in world.get_blueprint_library().filter("static.prop.*"):
        try:
            act = world.spawn_actor(bp, carla.Transform(carla.Location(168.0, 62.0, 30.0)))
        except RuntimeError as e:
            rows.append({"id": bp.id, "error": str(e)})
            continue
        world.tick()
        bb = act.bounding_box
        rows.append({"id": bp.id, "extent": [round(bb.extent.x, 3), round(bb.extent.y, 3), round(bb.extent.z, 3)],
                     "center": [round(bb.location.x, 3), round(bb.location.y, 3), round(bb.location.z, 3)]})
        act.destroy()
    return rows


def main():
    receipt = {"id": "carla-fly", "args": vars(a), "result": "FAIL"}
    client = connect()
    receipt["server_version"] = client.get_server_version()
    client.set_timeout(600.0)
    t0 = time.monotonic()
    world = client.load_world(a.map)
    client.set_timeout(60.0)
    receipt["load_world_s"] = round(time.monotonic() - t0, 1)
    receipt["map"] = world.get_map().name
    original = world.get_settings()
    actors = []
    core = None
    video = None
    try:
        s = world.get_settings()
        s.synchronous_mode = True
        s.fixed_delta_seconds = a.render_dt
        s.no_rendering_mode = a.no_rendering
        world.apply_settings(s)
        world.set_weather(getattr(carla.WeatherParameters, a.weather))
        world.tick()

        if a.list_props:
            receipt["props"] = list_props(world)
            receipt["result"] = "PASS"
            return 0

        # 地面：起飛點正上方往下投影
        e0, n0 = a.spawn
        gp = world.ground_projection(carla.Location(e0, -n0, 20.0), 40.0)
        if gp is None:
            raise SystemExit("起飛點下方找不到地面")
        ground = gp.location.z
        receipt["ground"] = {"carla_z": round(ground, 4), "label": str(gp.label)}
        rest_z = ground + a.rest_height

        if a.gallery:
            ids = a.gallery.split(",")
            bl = world.get_blueprint_library()
            row = []
            for i, pid in enumerate(ids):
                x = e0 - 0.75 * (len(ids) - 1) + 1.5 * i
                act = world.spawn_actor(bl.find(pid), carla.Transform(carla.Location(x, -n0 - 3.0, ground + 2.0)))
                actors.append(act)
                row.append({"id": pid, "carla_x": round(x, 2)})
            cbp = bl.find("sensor.camera.rgb")
            cbp.set_attribute("image_size_x", str(a.res[0]))
            cbp.set_attribute("image_size_y", str(a.res[1]))
            cbp.set_attribute("fov", str(a.fov))
            cp = (e0, -n0 + 6.0, ground + 4.0)
            cam = world.spawn_actor(cbp, carla.Transform(carla.Location(*cp), look_at(cp, (e0, -n0 - 3.0, ground + 2.0))))
            actors.append(cam)
            q = queue.Queue()
            cam.listen(q.put)
            for _ in range(30):
                fid = world.tick()
            while True:
                img = q.get(timeout=60.0)
                if img.frame >= fid:
                    break
            img.save_to_disk(str(out / "gallery.png"))
            receipt["gallery"] = {"left_to_right": row, "camera_carla": cp}
            receipt["result"] = "PASS"
            return 0

        bl = world.get_blueprint_library()
        prop = world.spawn_actor(bl.find(a.prop), carla.Transform(carla.Location(e0, -n0, rest_z + 5.0)))
        actors.append(prop)
        world.tick()
        bb = prop.bounding_box
        prop_center = (bb.location.x, bb.location.y, bb.location.z)
        receipt["prop"] = {"id": a.prop, "extent": [round(bb.extent.x, 3), round(bb.extent.y, 3), round(bb.extent.z, 3)],
                           "center": [round(v, 3) for v in prop_center]}

        cam, frames = None, None
        if a.camera == "chase":
            cbp = bl.find("sensor.camera.rgb")
            cbp.set_attribute("image_size_x", str(a.res[0]))
            cbp.set_attribute("image_size_y", str(a.res[1]))
            cbp.set_attribute("fov", str(a.fov))
            cam = world.spawn_actor(cbp, carla.Transform(carla.Location(e0 - 4.5, -n0 + 4.5, rest_z + 3.0)))
            actors.append(cam)
            frames = queue.Queue()
            cam.listen(frames.put)
            world.tick()
            while not frames.empty():
                frames.get()

        if a.video:
            if cam is None:
                raise SystemExit("--video 需要 --camera chase")
            video = subprocess.Popen(
                ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgra", "-s", f"{a.res[0]}x{a.res[1]}",
                 "-r", "30", "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p",
                 str(out / "video.mp4")], stdin=subprocess.PIPE)

        sys.path.insert(0, a.pegasus_rs)
        import pegasus_rs
        receipt["pegasus_rs_so"] = pathlib.Path(pegasus_rs.__file__).name
        core = pegasus_rs.Core({"connection": a.connection, "lockstep": True, "profile": True})
        core.attach_body(e0, n0, 0.0, {"mass": a.mass, "ground_z": rest_z})
        receipt["body"] = core.body_state()["config"]
        print("CORE_READY", json.dumps(receipt["body"]), flush=True)

        done_path = out / a.done_file
        rows = []
        n_phys, frame = 0, 0
        prof_started = False
        flew = False
        t_start = time.perf_counter()
        while True:
            frame += 1
            target = frame * a.render_dt
            n = 0
            while (n_phys + n + 1) * a.physics_dt <= target + 1e-9:
                n += 1
            t1 = time.perf_counter()
            pos, q = core.advance(n, a.physics_dt)
            t2 = time.perf_counter()
            n_phys += n
            sim_t = n_phys * a.physics_dt
            rot, rc = enu_to_carla_rotation(q)
            pc = (pos[0], -pos[1], pos[2])
            # 道具外框中心放在機身原點
            off = [sum(rc[i][j] * prop_center[j] for j in range(3)) for i in range(3)]
            cmds = [carla.command.ApplyTransform(prop.id, carla.Transform(
                carla.Location(pc[0] - off[0], pc[1] - off[1], pc[2] - off[2]), rot))]
            if cam is not None:
                o = a.chase_offset
                cp = (pc[0] + o[0], pc[1] - o[1], pc[2] + o[2])
                cmds.append(carla.command.ApplyTransform(cam.id, carla.Transform(carla.Location(*cp), look_at(cp, pc))))
            client.apply_batch(cmds)
            t3 = time.perf_counter()
            fid = world.tick()
            t4 = time.perf_counter()
            img = None
            if frames is not None:
                while True:
                    img = frames.get(timeout=60.0)
                    if img.frame >= fid:
                        break
            t5 = time.perf_counter()
            if video is not None and frame % 2 == 0:
                video.stdin.write(bytes(img.raw_data))
            rows.append((sim_t, (t5 - t1) * 1000, (t2 - t1) * 1000, (t3 - t2) * 1000, (t4 - t3) * 1000, (t5 - t4) * 1000,
                         pos[0], pos[1], pos[2], n))
            if not prof_started and sim_t >= a.warmup:
                core.reset_stats()
                prof_started = True
                prof_i0, prof_t0 = len(rows), sim_t
            flew = flew or pos[2] > rest_z + 1.0
            if frame % 600 == 0:
                st = core.status()
                print("STATUS", json.dumps({"sim_t": round(sim_t, 2), "enu": [round(v, 2) for v in pos],
                                            **{k: st.get(k) for k in ("received_first_heartbeat", "received_first_actuator",
                                                                       "connected", "actuator_messages", "lockstep_timeouts")},
                                            "rotor_ref": [round(v, 1) for v in st["rotor_reference"]],
                                            "frame_ms": round(statistics.mean(r[1] for r in rows[-600:]), 2)}), flush=True)
            if frame % 60 == 0 and done_path.exists():
                break
            if sim_t >= a.duration:
                break
        wall = time.perf_counter() - t_start

        with open(out / "frames.csv", "w") as f:
            f.write("sim_t,frame_ms,advance_ms,batch_ms,tick_ms,image_ms,e,n,u,phys_steps\n")
            for r in rows:
                f.write(f"{r[0]:.4f},{r[1]:.3f},{r[2]:.3f},{r[3]:.3f},{r[4]:.3f},{r[5]:.3f},{r[6]:.4f},{r[7]:.4f},{r[8]:.4f},{r[9]}\n")
        meas = rows[prof_i0:] if prof_started else rows
        span = (meas[-1][0] - prof_t0) if prof_started and meas else 0.0
        st = core.status()
        rs = core.stats()
        receipt.update({
            "frames": len(rows), "sim_seconds": round(sim_t, 3), "wall_seconds": round(wall, 3),
            "realtime_factor": round(sim_t / wall, 4) if wall > 0 else None,
            "measured": {"from_sim_t": a.warmup, "frames": len(meas),
                         "frame_ms": stats([r[1] for r in meas]), "advance_ms": stats([r[2] for r in meas]),
                         "batch_ms": stats([r[3] for r in meas]), "tick_ms": stats([r[4] for r in meas]),
                         "image_ms": stats([r[5] for r in meas]),
                         "realtime_factor": round(span / (sum(r[1] for r in meas[1:]) / 1000), 4) if span > 0 else None,
                         "rs_per_frame_ms": {k: round(v["ns"] / 1e6 / max(1, len(meas)), 4) for k, v in rs.items()},
                         "rs_calls": {k: v["calls"] for k, v in rs.items()}},
            "rs_status": {k: st.get(k) for k in ("steps", "actuator_messages", "heartbeats_sent", "lockstep_timeouts",
                                                  "connected", "rx_messages", "tx_messages", "crc_errors", "io_errors", "tx_dropped")},
            "final_body": core.body_state(),
            "flew": flew, "done_file_seen": done_path.exists(),
        })
        ok = (str(receipt["server_version"]).startswith("1.0") and receipt["map"].endswith(a.map) and flew
              and done_path.exists() and st.get("lockstep_timeouts") == 0)
        receipt["result"] = "PASS" if ok else "FAIL"
    finally:
        if video is not None:
            video.stdin.close()
            receipt["video_rc"] = video.wait(timeout=600)
        if core is not None:
            core.close()
        for act in actors:
            if isinstance(act, carla.Sensor):
                act.stop()
            act.destroy()
        world.apply_settings(original)
        (out / "fly.json").write_text(json.dumps(receipt, ensure_ascii=False, indent=2, default=str) + "\n")
        print(json.dumps({k: receipt.get(k) for k in ("map", "ground", "prop", "realtime_factor", "measured", "result")},
                         ensure_ascii=False, default=str)[:3000], flush=True)
    return 0 if receipt["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
