"""彙整 CARLA UE 加 pegasus-rs 的飛行收據，寫 docs/results/carla-ue-pegasus-rs.json，並複製影片。

用法（本機容器）：
  python3 -I carla/summarize_fly.py --root receipts --cam <收據> --norender <收據> --video <收據> \
      --isaac-cam <impl>=<收據> [...] --isaac-video sitl-town01-carla-video-20261208-131420
--cam：追蹤相機每幀收影像；--norender：沒有相機、no_rendering_mode；--video：錄影（每 2 幀取 1 張）。
--isaac-cam：Isaac 在 CARLA 資產版 Town01、同一台追蹤相機每幀取像（fly.py --chase-readback）的收據。
Isaac 的 P2、P3 取自 docs/results/sitl-town01-carla.json。
航線真值以起飛時的高度為基準：離起飛高度 0.2 m 以上算在空中，角點高度取起飛高度加 2 m。
"""
import argparse
import csv
import hashlib
import json
import pathlib
import shutil
import statistics

ap = argparse.ArgumentParser()
ap.add_argument("--root", default="receipts")
ap.add_argument("--cam", required=True)
ap.add_argument("--norender", required=True)
ap.add_argument("--video", required=True)
ap.add_argument("--isaac-cam", action="append", default=[], metavar="IMPL=收據")
ap.add_argument("--isaac-video", default="sitl-town01-carla-video-20261208-131420")
ap.add_argument("--isaac-results", default="docs/results/sitl-town01-carla.json")
ap.add_argument("--results", default="docs/results")
ap.add_argument("--videos", default="docs/videos")
a = ap.parse_args()
R = pathlib.Path(a.root)


def load(p):
    return json.loads(pathlib.Path(p).read_text())


def frames(rec):
    with open(R / rec / "frames.csv") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def truth(rec, alt=2.0, side=5.0):
    rows = frames(rec)
    e0, n0, u0 = rows[0]["e"], rows[0]["n"], rows[0]["u"]
    air = [r for r in rows if r["u"] - u0 > 0.2]
    if not air:
        return {"start_enu": [e0, n0, u0], "airborne": False}
    h = u0 + alt
    corners = {"north": (0.0, side), "north_east": (side, side), "east": (side, 0.0)}
    return {
        "start_enu": [round(e0, 3), round(n0, 3), round(u0, 4)],
        "airborne_sim_seconds": round(air[-1]["sim_t"] - air[0]["sim_t"], 2),
        "max_alt_above_start_m": round(max(r["u"] for r in air) - u0, 3),
        "east_span_m": round(max(r["e"] for r in air) - min(r["e"] for r in air), 3),
        "north_span_m": round(max(r["n"] for r in air) - min(r["n"] for r in air), 3),
        "corner_min_dist_m": {k: round(min(((r["e"] - e0 - ce) ** 2 + (r["n"] - n0 - cn) ** 2 + (r["u"] - h) ** 2) ** 0.5
                                           for r in air), 3) for k, (ce, cn) in corners.items()},
        "final_alt_above_start_m": round(rows[-1]["u"] - u0, 3),
    }


def gpu(rec):
    g = []
    p = R / rec / "gpu.csv"
    if p.is_file():
        for line in p.read_text().splitlines():
            x = [s.strip() for s in line.split(",")]
            try:
                g.append((float(x[1]), float(x[2]), float(x[3])))
            except (IndexError, ValueError):
                pass
    if not g:
        return None
    return {"vram_peak_mib": max(v[0] for v in g), "util_mean_pct": round(statistics.mean(v[1] for v in g), 1),
            "power_mean_w": round(statistics.mean(v[2] for v in g), 1), "samples": len(g)}


def host(rec):
    d = R / rec
    up = (d / "uptime.txt").read_text().strip() if (d / "uptime.txt").is_file() else None
    before = (d / "gpu_apps_before.txt").read_text().strip() if (d / "gpu_apps_before.txt").is_file() else None
    return {"uptime_at_start": up, "gpu_apps_before": before}


def carla_run(rec):
    f = load(R / rec / "fly.json")
    m = f["measured"]
    mission = load(R / rec / "mission.json") if (R / rec / "mission.json").is_file() else {}
    return {
        "receipt": rec, "args": {k: f["args"][k] for k in ("camera", "no_rendering", "res", "fov", "prop", "video", "mass", "rest_height")},
        "server_version": f["server_version"], "map": f["map"], "ground_carla_z": f.get("ground", {}).get("carla_z"),
        "prop": f.get("prop"), "body": f.get("body"),
        "realtime_factor_whole_run": f["realtime_factor"], "measured": m, "rs_status": f["rs_status"],
        "mission_result": mission.get("result"), "fly_result": f["result"],
        "truth": truth(rec), "gpu": gpu(rec), "host": host(rec), "pegasus_rs_so_sha256": (R / rec / "pegasus_rs.sha256").read_text().split()[0],
    }


def isaac_run(rec):
    f = load(R / rec / "fly.json")
    mission = load(R / rec / "mission.json") if (R / rec / "mission.json").is_file() else {}
    p = f.get("profile") or {}
    return {
        "receipt": rec, "impl": f["impl"], "chase_readback": f.get("chase_readback"), "chase_frames_read": f.get("chase_frames_read"),
        "frames": f["frames"], "frame_ms_mean_after_10pct": f["frame_ms_mean"], "frame_ms_p95": f["frame_ms_p95"],
        "realtime_factor_whole_run": f["realtime_factor"],
        "profile_frame_wall_per_sim_second_ms": p.get("frame_wall_per_sim_second_ms"),
        "mission_result": mission.get("result"), "truth": truth(rec), "gpu": gpu(rec),
        "uptime_at_start": (R / rec / "uptime.txt").read_text().strip() if (R / rec / "uptime.txt").is_file() else None,
    }


cam, norender, video = carla_run(a.cam), carla_run(a.norender), carla_run(a.video)
isaac = load(a.isaac_results)
icam = {}
for kv in a.isaac_cam:
    impl, rec = kv.split("=", 1)
    icam[impl] = isaac_run(rec)

src = R / a.video / "video.mp4"
dst = pathlib.Path(a.videos) / "carla-ue-pegasus-rs.mp4"
shutil.copyfile(src, dst)
vid = {"receipt": a.video, "file": str(dst), "bytes": dst.stat().st_size,
       "sha256": hashlib.sha256(dst.read_bytes()).hexdigest(), "fps": 30, "every_nth_render_frame": 2}

res = {
    "item": "carla-ue-pegasus-rs",
    "conditions": ("CARLA 1.0 Town01_Opt，Epic，ClearNoon，同步模式 60 Hz；pegasus-rs 第 1 級核心加 Rust 剛體積分，物理 250 Hz，"
                   "PX4 v1.18.0 SITL lockstep，Iris 參數，航線同 Isaac。機身以 CARLA 道具代替。"),
    "carla": {"chase_camera_each_frame": cam, "no_rendering": norender, "video": video},
    "isaac_same_scene": {
        "source": a.isaac_results,
        "P2_viewport_no_readback": isaac["impl_compare"]["P2"],
        "P3_no_render": isaac["impl_compare"]["P3"],
        "chase_camera_each_frame": icam,
        "video_receipt": a.isaac_video, "video_truth": truth(a.isaac_video),
    },
    "video": vid,
}
checks = {
    "missions_pass": all(r["mission_result"] == "PASS" for r in (cam, norender, video)),
    "lockstep_timeouts_zero": all(r["rs_status"]["lockstep_timeouts"] == 0 for r in (cam, norender, video)),
    "flew": all(r["truth"].get("max_alt_above_start_m", 0) > 1.5 for r in (cam, norender, video)),
    "video_nonempty": vid["bytes"] > 100_000,
    "isaac_chase_runs": bool(icam) and all(r["mission_result"] == "PASS" for r in icam.values()),
}
res["checks"] = checks
res["result"] = "PASS" if all(checks.values()) else "FAIL"
out = pathlib.Path(a.results) / "carla-ue-pegasus-rs.json"
out.write_text(json.dumps(res, ensure_ascii=False, indent=2) + "\n")
print(json.dumps({"checks": checks, "result": res["result"],
                  "cam_frame_ms": cam["measured"]["frame_ms"], "norender_frame_ms": norender["measured"]["frame_ms"]}, ensure_ascii=False))
