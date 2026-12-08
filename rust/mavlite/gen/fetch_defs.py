"""從 mavlink/mavlink 官方 repo 下載固定 commit 的訊息定義檔，存到 mavlite/defs/。

執行（需網路）：tools/py.sh --net python3 -I mavlite/gen/fetch_defs.py
common.xml 以 <include> 引入 standard.xml，standard.xml 再引入 minimal.xml（HEARTBEAT 在 minimal.xml），
三個檔取自同一個 commit。下載後把 commit 與各檔 sha256 寫進 defs/SOURCE.txt。
"""
import hashlib
import pathlib
import urllib.request

COMMIT = "3c74ee39f7312995fab26d5ecbf9152c200788dc"  # mavlink/mavlink master，2026-12-07
FILES = ["common.xml", "standard.xml", "minimal.xml"]
BASE = f"https://raw.githubusercontent.com/mavlink/mavlink/{COMMIT}/message_definitions/v1.0/"

out = pathlib.Path(__file__).resolve().parent.parent / "defs"
out.mkdir(exist_ok=True)
lines = [f"來源：https://github.com/mavlink/mavlink commit {COMMIT}", ""]
for name in FILES:
    req = urllib.request.Request(BASE + name, headers={"User-Agent": "generic-client"})
    data = urllib.request.urlopen(req, timeout=60).read()
    (out / name).write_bytes(data)
    lines.append(f"{hashlib.sha256(data).hexdigest()}  {name}")
(out / "SOURCE.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
print("\n".join(lines))
