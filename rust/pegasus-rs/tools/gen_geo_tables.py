"""由 Pegasus 的 geo_mag_utils.py 產生 src/geo_tables.rs（地磁偏角、傾角、強度表）。

用法（容器內，工作目錄 rust/pegasus-rs，Pegasus 原始碼唯讀掛在 /pegasus）：
    python3 -I tools/gen_geo_tables.py /pegasus/pegasus/simulator/logic/sensors/geo_mag_utils.py src/geo_tables.rs
只解析檔案內的表格常值，不匯入模組，不需要 numpy。
"""
import ast
import hashlib
import sys

src_path, out_path = sys.argv[1], sys.argv[2]
raw = open(src_path, "rb").read()
tree = ast.parse(raw.decode("utf-8"))
tables = {}
for node in tree.body:
    if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
        name = node.targets[0].id
        if name in ("DECLINATION_TABLE", "INCLINATION_TABLE", "STRENGTH_TABLE"):
            tables[name] = ast.literal_eval(node.value)
assert set(tables) == {"DECLINATION_TABLE", "INCLINATION_TABLE", "STRENGTH_TABLE"}
lines = [
    "// 由 tools/gen_geo_tables.py 從 Pegasus geo_mag_utils.py 產生，不要手改。",
    f"// 來源 sha256：{hashlib.sha256(raw).hexdigest()}",
    "// WMM2018 取樣表，10 度一格，緯度 -60 到 60，經度 -180 到 180。",
    "",
]
for name, t in tables.items():
    rows, cols = len(t), len(t[0])
    assert all(len(r) == cols for r in t)
    lines.append(f"pub const {name}: [[f64; {cols}]; {rows}] = [")
    for r in t:
        lines.append("    [" + ", ".join(f"{float(v):.1f}" for v in r) + "],")
    lines.append("];")
    lines.append("")
open(out_path, "w").write("\n".join(lines))
print("寫出", out_path, {k: (len(v), len(v[0])) for k, v in tables.items()})
