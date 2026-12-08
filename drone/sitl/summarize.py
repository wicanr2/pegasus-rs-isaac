"""把一次飛行的收據目錄整理成 docs/results/<id>.json。

用法（本機容器）：python3 -I drone/sitl/summarize.py <收據目錄> <輸出 json> [--expect-alt 2 --expect-side 5]
讀 fly.json、frames.csv（Isaac 真值，ENU）、mission.json、gpu.csv、images.txt、px4_commit.txt、video.mp4。
PASS 條件：任務腳本判定 PASS（每個航點到達、降落後 disarm），真值最高高度與方形邊長在預期值的 ±25% 內，有影片。
"""
import argparse
import csv
import hashlib
import json
import pathlib
import statistics

ap = argparse.ArgumentParser()
ap.add_argument("receipt")
ap.add_argument("out")
ap.add_argument("--expect-alt", type=float, default=2.0)
ap.add_argument("--expect-side", type=float, default=5.0)
ap.add_argument("--item", default="drone-sitl")
ap.add_argument("--fc-builtin", action="store_true", help="航線由飛控內建（Rust 飛控），沒有任務腳本的 mission.json")
a = ap.parse_args()
r = pathlib.Path(a.receipt)


def load(name, default=None):
    p = r / name
    return json.loads(p.read_text()) if p.is_file() else default


fly = load("fly.json", {})
mission = load("mission.json", {})
res = {"item": a.item, "receipt": r.name, "result": "FAIL", "checks": {}}

rows = []
if (r / "frames.csv").is_file():
    with open(r / "frames.csv") as f:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]
# 航線以起飛點為原點（Town01 的起飛點不在世界原點），水平座標改成相對第一幀
home = (rows[0]["e"], rows[0]["n"]) if rows else (0.0, 0.0)
for x in rows:
    x["e"] -= home[0]
    x["n"] -= home[1]
air = [x for x in rows if x["u"] > 0.3]
truth = {}
if air:
    truth = {
        "home_enu": [round(home[0], 3), round(home[1], 3)],
        "airborne_sim_seconds": round(air[-1]["sim_t"] - air[0]["sim_t"], 2),
        "max_alt_m": round(max(x["u"] for x in air), 3),
        "east_span_m": round(max(x["e"] for x in air) - min(x["e"] for x in air), 3),
        "north_span_m": round(max(x["n"] for x in air) - min(x["n"] for x in air), 3),
    }
    hover = [x["u"] for x in air if abs(x["e"]) < 0.3 and abs(x["n"]) < 0.3 and x["u"] > 0.8 * a.expect_alt]
    truth["near_home_at_alt_sim_seconds"] = round(len(hover) * (rows[1]["sim_t"] - rows[0]["sim_t"]), 2) if len(rows) > 1 else 0
    # 航線誤差：各角點（ENU，高度 expect_alt）的最小 3D 距離，懸停段（原點 0.3 m 內、高於 1.5 m）高度範圍
    s_, h_ = a.expect_side, a.expect_alt
    corners = {"north": (0.0, s_), "north_east": (s_, s_), "east": (s_, 0.0)}
    truth["corner_min_dist_m"] = {k: round(min(((x["e"] - ce) ** 2 + (x["n"] - cn) ** 2 + (x["u"] - h_) ** 2) ** 0.5 for x in air), 3)
                                  for k, (ce, cn) in corners.items()}
    hv = [x["u"] for x in air if abs(x["e"]) < 0.3 and abs(x["n"]) < 0.3 and x["u"] > 1.5]
    if hv:
        truth["hover_alt_range_m"] = [round(min(hv), 3), round(max(hv), 3)]
res["truth_enu"] = truth
if rows:
    res["final_alt_m"] = round(rows[-1]["u"], 3)

gpu = []
if (r / "gpu.csv").is_file():
    for line in (r / "gpu.csv").read_text().splitlines():
        parts = [x.strip() for x in line.split(",")]
        try:
            gpu.append((float(parts[1]), float(parts[2]), float(parts[3])))
        except (IndexError, ValueError):
            pass
if gpu:
    res["gpu"] = {"vram_peak_mib": max(g[0] for g in gpu), "util_mean_pct": round(statistics.mean(g[1] for g in gpu), 1),
                  "power_mean_w": round(statistics.mean(g[2] for g in gpu), 1), "samples": len(gpu)}

for k in ("scene", "fc", "lockstep", "render", "video", "physics_dt", "rendering_dt", "sim_seconds", "wall_seconds",
          "realtime_factor", "frames", "frame_ms_mean", "frame_ms_p95", "video_frames", "profile", "rtt"):
    if k in fly:
        res.setdefault("isaac", {})[k] = fly[k]
res["mission"] = {k: mission.get(k) for k in ("result", "error", "reached", "items", "wall_seconds")}
ev = {e["event"]: e["t"] for e in reversed(mission.get("events", []))}
res["mission"]["first_event_wall_s"] = {k: ev[k] for k in ("px4_heartbeat", "arm_accepted", "armed", "disarmed") if k in ev}

vid = r / "video.mp4"
if vid.is_file():
    res["video"] = {"file": "video.mp4", "bytes": vid.stat().st_size,
                    "sha256": hashlib.sha256(vid.read_bytes()).hexdigest(), "fps": 30}
if (r / "images.txt").is_file():
    res["images"] = dict(line.split(" ", 1) for line in (r / "images.txt").read_text().splitlines() if " " in line)
if (r / "px4_commit.txt").is_file():
    res["px4_commit"] = (r / "px4_commit.txt").read_text().strip()
others = (r / "other_containers.txt").read_text().strip() if (r / "other_containers.txt").is_file() else ""
res["other_containers"] = others.splitlines()

c = res["checks"]
if a.fc_builtin:
    c["corners_within_0_5m"] = bool(truth) and all(v <= 0.5 for v in truth["corner_min_dist_m"].values())
    c["hover_10s"] = truth.get("near_home_at_alt_sim_seconds", 0) >= 10.0
    if (r / "hostfc.sha256").is_file():
        res["hostfc_sha256"] = (r / "hostfc.sha256").read_text().split()[0]
    if (r / "gpu_before.txt").is_file():
        res["gpu_before"] = (r / "gpu_before.txt").read_text().strip()
else:
    c["mission_pass"] = mission.get("result") == "PASS"
c["alt_ok"] = bool(truth) and abs(truth["max_alt_m"] - a.expect_alt) <= 0.25 * a.expect_alt
c["square_ok"] = bool(truth) and all(abs(truth[k] - a.expect_side) <= 0.25 * a.expect_side for k in ("east_span_m", "north_span_m"))
c["landed"] = bool(rows) and rows[-1]["u"] < 0.3
c["video"] = "video" in res
res["result"] = "PASS" if all(c.values()) else "FAIL"
pathlib.Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=2) + "\n")
print(json.dumps({"result": res["result"], "checks": c, "truth": truth}, ensure_ascii=False))
