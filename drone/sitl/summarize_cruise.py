"""俯視巡航收據彙整成 docs/results/sitl-town01-carla-cruise.json。

用法（repo 掛在 /w）：python3 -I drone/sitl/summarize_cruise.py --receipt <收據名>
影片先另行壓縮到 docs/videos/sitl-town01-carla-cruise.mp4（本檔只記雜湊與大小）。

任務結果以 mission_px4.py 目前的規則從事件紀錄重算：導航項目後緊接 DO 項目時，
PX4 v1.18.0 可能以 DO 項目的序號回報到達，兩者任一出現就算到達。收據原本的 result 一併記下。
"""
import argparse
import csv
import hashlib
import json
import math
import pathlib
import statistics

ap = argparse.ArgumentParser()
ap.add_argument("--repo", default="/w")
ap.add_argument("--receipt", required=True)
ap.add_argument("--route", default="drone/sitl/routes/town01-cruise.json")
ap.add_argument("--video", default="docs/videos/sitl-town01-carla-cruise.mp4")
ap.add_argument("--out", default="docs/results/sitl-town01-carla-cruise.json")
a = ap.parse_args()
R = pathlib.Path(a.repo)
rec = R / "receipts" / a.receipt


def load(name):
    return json.loads((rec / name).read_text())


mission = load("mission.json")
fly = load("fly.json")
route = json.loads((R / a.route).read_text())

# 任務重算
reached = set(mission["reached"])
nav = mission["nav_items"]
n_items = mission["items"]
nav_set = set(nav)


def ok_reached(i):
    j = i
    while True:
        if j in reached:
            return True
        j += 1
        if j >= n_items or j in nav_set:
            return False


events = mission["events"]
texts = [e.get("text", "").strip() for e in events if e.get("event") == "statustext"]
missing = [i for i in nav[:-1] if not ok_reached(i)]
armed = any(e["event"] == "armed" for e in events)
disarmed = any(e["event"] == "disarmed" for e in events)
finished = any(t.startswith("Mission finished, landed") for t in texts)
mission_ok = armed and disarmed and not missing

# 真值
rows = []
with open(rec / "frames.csv") as f:
    for r in csv.DictReader(f):
        rows.append({k: float(v) for k, v in r.items()})
u0 = rows[0]["u"]
hdist = sum(math.hypot(q["e"] - p["e"], q["n"] - p["n"]) for p, q in zip(rows, rows[1:]))
air = [r for r in rows if r["u"] - u0 > 0.5]
# 巡航段：離起飛點高度 35 m 以上，取每 0.5 s 的水平速度
hi = [r for r in rows if r["u"] - u0 > 35.0]
speeds = []
k = 0
while k + 30 < len(hi):
    p, q = hi[k], hi[k + 30]
    dt = q["sim_t"] - p["sim_t"]
    if 0.45 < dt < 0.55:
        speeds.append(math.hypot(q["e"] - p["e"], q["n"] - p["n"]) / dt)
    k += 30
home = rows[0]
final = rows[-1]
ext = {"e_min": min(r["e"] for r in rows), "e_max": max(r["e"] for r in rows),
       "n_min": min(r["n"] for r in rows), "n_max": max(r["n"] for r in rows)}

vid = R / a.video
vb = vid.read_bytes() if vid.is_file() else b""
gpu = []
with open(rec / "gpu.csv") as f:
    for line in f:
        parts = [x.strip() for x in line.split(",")]
        if len(parts) >= 4:
            gpu.append((float(parts[1]), float(parts[2]), float(parts[3])))
truth = {
    "start_enu": [round(home["e"], 3), round(home["n"], 3), round(home["u"], 4)],
    "airborne_sim_seconds": round(air[-1]["sim_t"] - air[0]["sim_t"], 2) if air else 0.0,
    "max_alt_above_start_m": round(max(r["u"] for r in rows) - u0, 2),
    "horizontal_distance_m": round(hdist, 1),
    "cruise_ground_speed_mps": {"n": len(speeds), "p50": round(statistics.median(speeds), 2),
                                "p90": round(sorted(speeds)[int(0.9 * (len(speeds) - 1))], 2)} if speeds else None,
    "extent_enu_m": {k: round(v, 1) for k, v in ext.items()},
    "final_offset_from_start_m": round(math.hypot(final["e"] - home["e"], final["n"] - home["n"]), 3),
}
checks = {
    "mission_reevaluated_pass": mission_ok,
    "px4_mission_finished_landed": finished,
    "lockstep_timeouts_zero": fly["rs_status"]["lockstep_timeouts"] == 0,
    "onboard_frames": (fly.get("onboard_cam") or {}).get("frames", 0) == fly.get("video_frames"),
    "overview_saved": (rec / "overview.jpg").is_file(),
    "video_nonempty": len(vb) > 0,
}
out = {
    "item": "sitl-town01-carla-cruise",
    "conditions": ("CARLA 資產版 Town01，Isaac 6.2，pegasus-rs 第 1 級，PX4 v1.18.0 SITL lockstep。"
                   f"航線 {a.route}（{len(route['waypoints_north_east'])} 個航點），高度 40 m，DO_CHANGE_SPEED 地速 10 m/s，懸停 3 s。"
                   "俯視相機在機身上方 35 m、影像上方朝北；機上相機 480 × 270、朝前下傾 30°；右下角小地圖取自 320 m 高的全鎮俯視。"
                   "錄影取像與合成會拖慢每幀，即時率不作效能比較。"),
    "receipt": a.receipt,
    "mission": {"original_result": mission["result"], "reevaluated_result": "PASS" if mission_ok else "FAIL",
                "rule": "導航項目 i 到達，或 i 之後緊接的 DO 項目序號出現在 MISSION_ITEM_REACHED",
                "items": n_items, "nav_items": nav, "reached": sorted(reached), "missing": missing,
                "wall_seconds": mission.get("wall_seconds")},
    "fly": {k: fly.get(k) for k in ("sim_seconds", "wall_seconds", "realtime_factor", "frames", "frame_ms_mean", "frame_ms_p95",
                                     "video_frames", "chase_mode", "onboard_cam", "overview", "final_position_enu")},
    "rs_status": fly["rs_status"],
    "truth": truth,
    "gpu": {"vram_peak_mib": max(g[0] for g in gpu), "util_mean_pct": round(statistics.mean(g[1] for g in gpu), 1),
            "samples": len(gpu)} if gpu else None,
    "host": {"uptime_at_start": (rec / "uptime.txt").read_text().strip(),
             "other_containers": (rec / "other_containers.txt").read_text().split()},
    "video": {"file": a.video, "bytes": len(vb), "sha256": hashlib.sha256(vb).hexdigest() if vb else None,
              "source_frames": fly.get("video_frames"), "fps": 30, "every_nth_render_frame": 2,
              "encode": "receipt video.mp4（libx264 crf 23）再以 libx264 preset slow crf 30 壓縮"},
    "checks": checks,
}
out["result"] = "PASS" if all(checks.values()) else "FAIL"
p = R / a.out
p.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n")
print(json.dumps({"result": out["result"], "checks": checks, "truth": truth, "mission": {k: out["mission"][k] for k in ("original_result", "reevaluated_result", "missing")}},
                 ensure_ascii=False))
