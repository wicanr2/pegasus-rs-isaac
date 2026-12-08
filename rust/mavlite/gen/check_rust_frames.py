"""反向核對：pymavlink 2.4.50 解 mavlite 編出的 v2 框，逐欄比對位元型樣。

先跑 `cargo test -p mavlite`（會寫 target/mavlite/rust_frames.txt），再執行：
  tools/py.sh python3 -I mavlite/gen/check_rust_frames.py
另外也解 quadsim 閉迴路測試錄下的飛控輸出（target/sim/fc_frames.bin，存在時）。
"""
import pathlib
import struct
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT / ".pydeps"))

from pymavlink.dialects.v20 import common as m2  # noqa: E402

SIZE = {"char": 1, "uint8_t": 1, "int8_t": 1, "uint16_t": 2, "int16_t": 2,
        "uint32_t": 4, "int32_t": 4, "float": 4, "uint64_t": 8, "int64_t": 8, "double": 8}


def bits_of(msg, name):
    cls = type(msg)
    i = cls.fieldnames.index(name)
    t = cls.fieldtypes[i]
    if t == "char":
        raw = getattr(msg, "_" + name + "_raw", None)
        if raw is None:
            raw = getattr(msg, name).encode("latin-1")
        n = cls.array_lengths[cls.ordered_fieldnames.index(name)]
        return list(raw.ljust(n, b"\x00"))
    v = getattr(msg, name)
    seq = v if isinstance(v, (list, tuple)) else [v]
    out = []
    for x in seq:
        if t == "float":
            out.append(struct.unpack("<I", struct.pack("<f", x))[0])
        elif t == "double":
            out.append(struct.unpack("<Q", struct.pack("<d", x))[0])
        else:
            out.append(x & 0xFFFFFFFFFFFFFFFF)
    return out


def main():
    path = ROOT / "target" / "mavlite" / "rust_frames.txt"
    mav = m2.MAVLink(None)
    n = 0
    for line in path.read_text().splitlines():
        mid, hexs, fields = line.split(" ")
        msg = mav.decode(bytearray(bytes.fromhex(hexs)))
        assert msg.get_msgId() == int(mid), (mid, msg)
        for kv in fields.split(";"):
            k, vals = kv.split("=")
            want = [int(x, 16) for x in vals.split(",")]
            got = bits_of(msg, k)
            assert got == want, (mid, k, got, want)
        n += 1
    print(f"pymavlink 解出 mavlite 編的 {n} 個 v2 框，欄位全部相符")

    rec = ROOT / "target" / "sim" / "fc_frames.bin"
    if rec.exists():
        data = rec.read_bytes()
        counts = {}
        mav = m2.MAVLink(None)
        mav.robust_parsing = False
        msgs = mav.parse_buffer(bytearray(data)) or []
        for m in msgs:
            counts[m.get_type()] = counts.get(m.get_type(), 0) + 1
        bad = [m for m in msgs if m.get_type() == "BAD_DATA"]
        assert not bad, bad[:3]
        print(f"pymavlink 解出飛控在閉迴路中送出的 {len(msgs)} 則訊息（{len(data)} 位元組）：{counts}")


if __name__ == "__main__":
    main()
