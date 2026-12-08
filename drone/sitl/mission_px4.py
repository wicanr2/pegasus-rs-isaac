"""對 PX4 SITL 上傳並執行航線：起飛到 --alt、懸停 --hover 秒、飛邊長 --side 的正方形（北、東、南、西）、降落。
給 --route 時改飛航線檔的航點（相對起飛點的 [北, 東]，m），--speed 指定巡航地速。

經 PX4 的 offboard MAVLink 埠（預設 udpin:0.0.0.0:14540）操作。輸出到 --out：
  mission.json   各階段時間、到達的航點、是否降落並 disarm、result
  traj.csv       LOCAL_POSITION_NED（PX4 估測）
  mission_done   結束標記，fly.py 看到後結束模擬
"""
import argparse
import csv
import json
import math
import pathlib
import time

from pymavlink import mavutil

ap = argparse.ArgumentParser()
ap.add_argument("--url", default="udpin:0.0.0.0:14540")
ap.add_argument("--out", required=True)
ap.add_argument("--alt", type=float, default=2.0)
ap.add_argument("--side", type=float, default=5.0)
ap.add_argument("--hover", type=float, default=10.0)
ap.add_argument("--accept", type=float, default=0.5)
ap.add_argument("--timeout", type=float, default=1200.0)
ap.add_argument("--route", help="航線 JSON，鍵 waypoints_north_east；取代預設的正方形")
ap.add_argument("--speed", type=float, default=0.0, help="巡航地速 m/s（MAV_CMD_DO_CHANGE_SPEED）；0 用 PX4 預設")
a = ap.parse_args()
out = pathlib.Path(a.out)
out.mkdir(parents=True, exist_ok=True)
log = {"result": "FAIL", "events": []}
t_begin = time.monotonic()


def ev(name, **kw):
    e = {"t": round(time.monotonic() - t_begin, 2), "event": name, **kw}
    log["events"].append(e)
    print("EVENT", json.dumps(e, ensure_ascii=False), flush=True)


m = mavutil.mavlink_connection(a.url, source_system=255, source_component=190)
last_hb = 0.0
traj_f = open(out / "traj.csv", "w", newline="")
traj = csv.writer(traj_f)
traj.writerow(["wall_s", "boot_ms", "x_n", "y_e", "z_d", "vx", "vy", "vz"])
state = {"armed": False, "reached": [], "landed_state": None, "seen_armed": False}


def pump(timeout=0.2):
    """收一則訊息並更新狀態；每秒送一次 GCS HEARTBEAT。"""
    global last_hb
    now = time.monotonic()
    if now - last_hb > 1.0:
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        last_hb = now
    msg = m.recv_match(blocking=True, timeout=timeout)
    if msg is None:
        return None
    t = msg.get_type()
    if t == "HEARTBEAT" and msg.get_srcSystem() == m.target_system and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        if armed != state["armed"]:
            ev("armed" if armed else "disarmed")
        state["armed"] = armed
        state["seen_armed"] |= armed
    elif t == "MISSION_ITEM_REACHED":
        if msg.seq not in state["reached"]:
            state["reached"].append(msg.seq)
            ev("reached", seq=msg.seq)
    elif t == "EXTENDED_SYS_STATE":
        if msg.landed_state != state["landed_state"]:
            state["landed_state"] = msg.landed_state
            ev("landed_state", value=msg.landed_state)
    elif t == "LOCAL_POSITION_NED":
        traj.writerow([round(time.monotonic() - t_begin, 3), msg.time_boot_ms, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz])
    elif t == "STATUSTEXT":
        if msg.text != state.get("last_text"):
            state["last_text"] = msg.text
            ev("statustext", text=msg.text, severity=msg.severity)
    elif t == "SYS_STATUS":
        bad = msg.onboard_control_sensors_enabled & ~msg.onboard_control_sensors_health
        if bad != state.get("bad_sensors"):
            state["bad_sensors"] = bad
            ev("sensors_unhealthy", mask=hex(bad))
    return msg


def wait_for(pred, timeout, what):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        msg = pump()
        if msg is not None and pred(msg):
            return msg
    raise TimeoutError(what)


def command(cmd, *params, retries=30, interval=2.0):
    """送 COMMAND_LONG，被拒時等滿 interval 再重送（拒絕的 ACK 幾乎立即回來，不等會在一瞬間用完重試次數）。"""
    p = list(params) + [0.0] * (7 - len(params))
    for k in range(retries):
        m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *p)
        end = time.monotonic() + interval
        while time.monotonic() < end:
            msg = pump()
            if msg is not None and msg.get_type() == "COMMAND_ACK" and msg.command == cmd:
                if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    return True
                if k % 5 == 0:
                    ev("command_denied", command=cmd, result=msg.result, attempt=k)
    return False


def offset(lat, lon, dn, de):
    r = 6378137.0
    return lat + math.degrees(dn / r), lon + math.degrees(de / (r * math.cos(math.radians(lat))))


try:
    wait_for(lambda x: x.get_type() == "HEARTBEAT" and x.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4, 900, "PX4 HEARTBEAT")
    m.target_system, m.target_component = 1, 1
    ev("px4_heartbeat")
    home = None
    end = time.monotonic() + 600
    while home is None and time.monotonic() < end:
        m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 242, 0, 0, 0, 0, 0, 0)
        stop = time.monotonic() + 2.0
        while time.monotonic() < stop:
            msg = pump()
            if msg is not None and msg.get_type() == "HOME_POSITION":
                home = (msg.latitude / 1e7, msg.longitude / 1e7)
                break
    if home is None:
        raise TimeoutError("HOME_POSITION")
    ev("home", lat=home[0], lon=home[1])
    m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, 32, 50000, 0, 0, 0, 0, 0)

    rel = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    s = a.side
    corners = [(s, 0.0), (s, s), (0.0, s), (0.0, 0.0)]
    if a.route:
        corners = [tuple(map(float, w)) for w in json.loads(pathlib.Path(a.route).read_text())["waypoints_north_east"]]
        log["route"] = a.route
    # (指令, param1, param2, param3, (lat, lon), alt)；DO 指令不是導航項目，PX4 不回 MISSION_ITEM_REACHED
    items = [(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, 0.0, home, a.alt),
             (mavutil.mavlink.MAV_CMD_NAV_LOITER_TIME, a.hover, 0.0, 0.0, home, a.alt)]
    if a.speed > 0:
        # param1 速度類型 1 = 地速，param3 油門 −1 = 不變
        items.append((mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 1.0, a.speed, -1.0, home, a.alt))
    for dn, de in corners:
        items.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1.0, a.accept, 0.0, offset(home[0], home[1], dn, de), a.alt))
    items.append((mavutil.mavlink.MAV_CMD_NAV_LAND, 0.0, 0.0, 0.0, home, 0.0))
    nav = [i for i, it in enumerate(items) if it[0] != mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED]
    m.mav.mission_count_send(1, 1, len(items), 0)
    while True:
        msg = wait_for(lambda x: x.get_type() in ("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"), 30, "mission upload")
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"mission rejected {msg.type}")
            break
        cmd, p1, p2, p3, (lat, lon), alt = items[msg.seq]
        if cmd == mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED:
            # PX4 只收 MAV_FRAME_MISSION 的 DO 指令，x、y、z 填 0（全域框架會回 MAV_MISSION_INVALID_PARAM5_X）
            m.mav.mission_item_int_send(1, 1, msg.seq, mavutil.mavlink.MAV_FRAME_MISSION, cmd, 0, 1, p1, p2, p3, 0.0, 0, 0, 0.0, 0)
            continue
        m.mav.mission_item_int_send(1, 1, msg.seq, rel, cmd, 0, 1, p1, p2, p3, float("nan"),
                                    int(lat * 1e7), int(lon * 1e7), alt, 0)
    ev("mission_uploaded", items=len(items))
    # AUTO.MISSION：base mode 自訂、main mode 4、sub mode 4
    if not command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, 4, 4):
        raise RuntimeError("set mode MISSION 未被接受")
    ev("mode_mission")
    if not command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, retries=60):
        raise RuntimeError("arm 未被接受")
    ev("arm_accepted")
    end = t_begin + a.timeout
    while time.monotonic() < end:
        pump()
        if state["seen_armed"] and not state["armed"]:
            break
    log["reached"] = state["reached"]
    log["items"] = len(items)
    log["nav_items"] = nav

    def reached(i):
        # PX4 v1.18.0 在導航項目之後緊接 DO 項目時，可能以 DO 項目的序號回報到達
        # （2026-12-08 巡航：LOITER_TIME 是 1、DO_CHANGE_SPEED 是 2，只收到 2）
        j = i
        while True:
            if j in state["reached"]:
                return True
            j += 1
            if j >= len(items) or items[j][0] != mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED:
                return False

    ok = state["seen_armed"] and not state["armed"] and all(reached(i) for i in nav[:-1])
    log["result"] = "PASS" if ok else "FAIL"
except Exception as e:  # 失敗也要寫收據與結束標記，讓模擬收尾
    log["error"] = f"{type(e).__name__}: {e}"
finally:
    log["wall_seconds"] = round(time.monotonic() - t_begin, 1)
    traj_f.close()
    (out / "mission.json").write_text(json.dumps(log, ensure_ascii=False, indent=2) + "\n")
    (out / "mission_done").write_text("done\n")
    print("MISSION", log["result"], log.get("error", ""), flush=True)
