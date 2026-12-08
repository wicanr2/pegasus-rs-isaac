"""把剖析收據（每次 fly.py --profile 的輸出目錄）彙整成 docs/results/profile-pegasus.json：P1 到 P4 的每幀拆解，py、rs、kit 三種實作對照，另有 P2 的渲染解析度掃描。

用法（本機容器）：
  python3 -I drone/sitl/summarize_profile.py --root receipts --out docs/results/profile-pegasus.json \
      --list py:<清單檔> [--list rs:<清單檔> --list kit:<清單檔> ...] [--env <快照檔> ...]
清單檔每行「條件 收據名」（舊格式只有收據名，依序視為 P1、P2、P3、P4、P2spy）。同一實作、同一條件可有多次執行。
P1 到 P4 只取 1280 × 720 的收據；其他解析度（fly.py --res）的 P2 收據彙整到 render_sweep。

每幀（1/60 s 模擬時間：一次渲染加 4 個物理步）的拆解，單位 ms，都由「每模擬秒」的量除以 60：
  frame        渲染幀的牆鐘
  python       物理回呼裡的計算：py 是 Pegasus Python；rs 是 Isaac 讀寫的 Python 部分加 Rust 核心
  wait_px4     lockstep 等 PX4 回致動命令
  render_added 同實作 P2（渲染）與 P3（不渲染）每幀的差：開渲染後主執行緒多花的時間，不是渲染本身的耗時
  physics_kit  只算 P3：frame 扣掉 python、wait_px4，即 PhysX 與 Kit 更新迴圈
渲染管線與物理、Python 重疊執行（解析度掃描：三種實作在 1920 × 1080 以上每幀相同）。
kit 的 CPU 路徑最短，它的 P2 每幀近似渲染管線本身的耗時，記為 render_pipeline_ms。
"""
import argparse
import json
import pathlib
import statistics
from collections import Counter, defaultdict

ap = argparse.ArgumentParser()
ap.add_argument("--root", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--list", action="append", required=True, help="實作:清單檔")
ap.add_argument("--env", action="append", default=[])
a = ap.parse_args()
root = pathlib.Path(a.root)

runs = defaultdict(list)  # (impl, cond) -> [收據名]，1280 × 720
sweep = defaultdict(list)  # (impl, cond, 解析度) -> [收據名]
for spec in a.list:
    impl, path = spec.split(":", 1)
    lines = [x.split() for x in pathlib.Path(path).read_text().splitlines() if x.strip()]
    legacy = ["P1", "P2", "P3", "P4", "P2spy"]
    for i, parts in enumerate(lines):
        cond, name = (parts[0], parts[1]) if len(parts) == 2 else (legacy[i], parts[0])
        if (root / name / "fly.json").is_file():
            rr = json.loads((root / name / "fly.json").read_text()).get("res", [1280, 720])
            if rr == [1280, 720]:
                runs[(impl, cond)].append(name)
            else:
                sweep[(impl, cond, f"{rr[0]}x{rr[1]}")].append(name)


def gpu_stats(d):
    rows = []
    f = d / "gpu.csv"
    if f.is_file():
        for line in f.read_text().splitlines():
            p = [x.strip() for x in line.split(",")]
            try:
                rows.append((float(p[1]), float(p[2]), float(p[3])))
            except (IndexError, ValueError):
                pass
    busy = [r for r in rows if r[0] > 300]  # Isaac 啟動後（VRAM 超過 300 MiB）的取樣
    if not busy:
        return None
    return {"vram_peak_mib": max(r[0] for r in rows), "util_mean_pct": round(statistics.mean(r[1] for r in busy), 1),
            "power_mean_w": round(statistics.mean(r[2] for r in busy), 1), "samples": len(busy)}


def frame60(d, warmup=5.0):
    """以 frames.csv 依模擬時間每 1/60 s 分組加總牆鐘：渲染時一組一幀，不渲染時一組 4 個物理步。"""
    f = d / "frames.csv"
    if not f.is_file():
        return None
    groups = defaultdict(float)
    for line in f.read_text().splitlines()[1:]:
        t, ms = line.split(",")[:2]
        t = float(t)
        if t >= warmup:
            groups[int(t * 60 + 1e-6)] += float(ms)
    v = sorted(groups.values())
    if len(v) < 10:
        return None
    return {"mean": round(statistics.mean(v), 3), "p95": round(v[int(0.95 * (len(v) - 1))], 3), "n": len(v)}


def one_run(name):
    d = root / name
    fly = json.loads((d / "fly.json").read_text())
    mission = json.loads((d / "mission.json").read_text()) if (d / "mission.json").is_file() else None
    r = {"receipt": name, "impl": fly.get("impl", "py"), "res": fly.get("res", [1280, 720]), "scene": fly["scene"], "fc": fly["fc"], "render": fly["render"],
         "realtime_factor": fly["realtime_factor"], "sim_seconds": fly["sim_seconds"], "wall_seconds": fly["wall_seconds"],
         "frame_ms_mean": fly["frame_ms_mean"], "frame_ms_p95": fly["frame_ms_p95"],
         "mission": mission.get("result") if mission else None, "gpu": gpu_stats(d), "frame60_ms": frame60(d),
         "load_average_at_start": (d / "uptime.txt").read_text().split("load average:")[-1].strip() if (d / "uptime.txt").is_file() else None,
         "other_containers_at_start": [x.split()[0] for x in (d / "other_containers.txt").read_text().splitlines() if x.strip()]
         if (d / "other_containers.txt").is_file() else None}
    for k in ("rs_status",):
        if k in fly:
            r[k] = fly[k]
    pr = fly.get("profile")
    if pr:
        ps = pr["per_sim_second_ms"]
        parts = ("read_state", "rs_compute", "apply") if r["impl"] in ("rs", "kit") else \
                ("read_state", "sensors", "backend_state", "dynamics", "mavlink_send", "backend_other")
        r["per_sim_second_ms"] = ps
        r["per_frame_ms"] = {"frame": pr["frame_wall_per_sim_second_ms"] / 60, "python": ps.get("python_compute", 0.0) / 60,
                             "wait_px4": ps.get("mavlink_wait", 0.0) / 60}
        r["python_parts_per_frame_ms"] = {k: round(ps.get(k, 0.0) / 60, 3) for k in parts}
        if "kit_per_sim_second_ms" in pr:
            r["kit_per_frame_ms"] = {k: round(v / 60, 4) for k, v in pr["kit_per_sim_second_ms"].items()}
        if "rs_core_per_sim_second_ms" in pr:
            r["rs_core_per_frame_ms"] = {k: round(v / 60, 4) for k, v in pr["rs_core_per_sim_second_ms"].items()}
        r["python_share_of_frame"] = pr.get("python_compute_share_of_frame_wall")
    return r


def mean_of(rs, key):
    v = [x["per_frame_ms"][key] for x in rs if "per_frame_ms" in x]
    return statistics.mean(v) if v else None


res = {"item": "profile-pegasus", "impls": {}}
for (impl, cond), names in sorted(runs.items()):
    res["impls"].setdefault(impl, {})[cond] = {"runs": [one_run(n) for n in names]}

for impl, conds in res["impls"].items():
    agg = {}
    for cond, c in conds.items():
        rs = c["runs"]
        c["realtime_factor_mean"] = round(statistics.mean(x["realtime_factor"] for x in rs), 4)
        f6 = [x["frame60_ms"] for x in rs if x.get("frame60_ms")]
        if f6:
            c["frame60_ms_mean"] = {"mean": round(statistics.mean(x["mean"] for x in f6), 3), "p95": round(statistics.mean(x["p95"] for x in f6), 3)}
        g = [x["gpu"] for x in rs if x.get("gpu")]
        if g:
            c["gpu_mean"] = {"vram_peak_mib": max(x["vram_peak_mib"] for x in g), "util_mean_pct": round(statistics.mean(x["util_mean_pct"] for x in g), 1),
                             "power_mean_w": round(statistics.mean(x["power_mean_w"] for x in g), 1)}
        if any("per_frame_ms" in x for x in rs):
            agg[cond] = {k: mean_of(rs, k) for k in ("frame", "python", "wait_px4")}
    added = agg["P2"]["frame"] - agg["P3"]["frame"] if "P2" in agg and "P3" in agg else None
    for cond, m in agg.items():
        if cond == "P2":
            m["render_added"] = added
        if cond == "P3":
            m["physics_kit"] = m["frame"] - m["python"] - m["wait_px4"]
        conds[cond]["per_frame_ms_mean"] = {k: (round(v, 3) if v is not None else None) for k, v in m.items()}
    if "P2" in agg:
        p = agg["P2"]["python"] / agg["P2"]["frame"]
        conds["P2"]["python_share"] = round(p, 4)
        conds["P2"]["speedup_bound_if_python_removed"] = round(1 / (1 - p), 3)

I = res["impls"]
order = [i for i in ("py", "rs", "kit") if i in I]
cmp_ = {}
for cond in ("P1", "P2", "P3", "P4"):
    have = [i for i in order if cond in I[i] and "per_frame_ms_mean" in I[i][cond]]
    if len(have) >= 2 and have[0] == "py":
        cmp_[cond] = {"impls": have,
                      "realtime_factor": [I[i][cond]["realtime_factor_mean"] for i in have],
                      "realtime_speedup_vs_py": [round(I[i][cond]["realtime_factor_mean"] / I["py"][cond]["realtime_factor_mean"], 3) for i in have],
                      "frame_ms": [I[i][cond]["per_frame_ms_mean"]["frame"] for i in have],
                      "frame_p95_ms": [I[i][cond].get("frame60_ms_mean", {}).get("p95") for i in have],
                      "callback_compute_ms": [I[i][cond]["per_frame_ms_mean"]["python"] for i in have]}
res["impl_compare"] = cmp_

# 解析度掃描：每個實作、每個解析度的 P2；1280 × 720 取主表的平均
rs_ = {}
for (impl, cond, rr), names in sorted(sweep.items()):
    rows = [one_run(n) for n in names]
    rs_.setdefault(impl, {})[rr] = {"runs": [r["receipt"] for r in rows],
                                    "realtime_factor": round(statistics.mean(r["realtime_factor"] for r in rows), 4),
                                    "frame60_ms": rows[0]["frame60_ms"], "callback_compute_ms": round(rows[0]["per_frame_ms"]["python"], 3),
                                    "gpu": rows[0]["gpu"], "mission": rows[0]["mission"]}
for impl in rs_:
    if "P2" in I.get(impl, {}):
        c = I[impl]["P2"]
        rs_[impl]["1280x720"] = {"runs": [r["receipt"] for r in c["runs"]], "realtime_factor": c["realtime_factor_mean"],
                                 "frame60_ms": c.get("frame60_ms_mean"), "callback_compute_ms": c["per_frame_ms_mean"]["python"],
                                 "gpu": c.get("gpu_mean"), "mission": c["runs"][0]["mission"]}
    rs_[impl] = dict(sorted(rs_[impl].items(), key=lambda kv: int(kv[0].split("x")[0])))
res["render_sweep_P2"] = rs_
if "kit" in rs_:
    res["render_pipeline_ms"] = {rr: v["frame60_ms"]["mean"] for rr, v in rs_["kit"].items() if v.get("frame60_ms")}


def pyspy(name):
    """py-spy raw：每行「行程;…;框 計數」，框是「函式 (檔案:行)」。只看主迴圈 main (fly.py) 底下的取樣；
    py-spy 預設不取閒置執行緒，阻塞等待（lockstep 收訊、等 GPU）不在取樣裡。"""
    f = root / name / "pyspy.txt"
    if not f.is_file():
        return None
    total = loop = cb = 0
    incl, leaf = Counter(), Counter()
    strip = lambda fr: fr.split(":")[0] + ")" if "(" in fr else fr
    for line in f.read_text(errors="replace").splitlines():
        stack, _, n = line.rpartition(" ")
        if not n.isdigit():
            continue
        n = int(n)
        total += n
        frames = stack.split(";")
        if not any(fr.startswith("main (fly.py") for fr in frames):
            continue
        loop += n
        # 框名帶類別前綴：Vehicle._physics_step、RsMultirotor._physics_step
        i = next((k for k, fr in enumerate(frames) if fr.split(" (")[0].endswith("_physics_step")), None)
        if i is None:
            continue
        cb += n
        for fn in {strip(fr) for fr in frames[i:]}:
            incl[fn] += n
        leaf[strip(frames[-1])] += n
    return {"receipt": name, "samples_total": total, "samples_main_loop": loop, "samples_physics_callback": cb,
            "physics_callback_share_of_main_loop": round(cb / loop, 4) if loop else None,
            "inclusive_share_of_callback": [{"frame": k, "share": round(v / cb, 4)} for k, v in incl.most_common(25)],
            "self_share_of_callback": [{"frame": k, "share": round(v / cb, 4)} for k, v in leaf.most_common(15)]}


res["pyspy_P2"] = {impl: pyspy(conds["P2spy"]["runs"][0]["receipt"]) for impl, conds in I.items() if "P2spy" in conds}

snaps = []
for e in a.env:
    snaps += [x for x in pathlib.Path(e).read_text().splitlines() if x.strip()]
res["other_gpu_processes_at_start"] = [x for x in snaps if "," in x]
res["other_containers_seen"] = sorted({x for x in snaps if not x[0].isdigit() and "," not in x})

need = all(c in I.get(impl, {}) and "per_frame_ms_mean" in I[impl][c] for impl in ("py", "rs") for c in ("P1", "P2", "P3", "P4"))
flown = all(r["mission"] == "PASS" for impl in I for c in ("P1", "P2", "P3") for r in I[impl].get(c, {}).get("runs", []))
res["result"] = "PASS" if need and flown and not res["other_gpu_processes_at_start"] and res["pyspy_P2"].get("py") else "FAIL"
pathlib.Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=2) + "\n")
print(json.dumps({"result": res["result"], "impl_compare": res.get("impl_compare"), "render_pipeline_ms": res.get("render_pipeline_ms"),
                  "per_frame": {impl: {c: v.get("per_frame_ms_mean") for c, v in conds.items()} for impl, conds in I.items()}},
                 ensure_ascii=False, indent=1))
