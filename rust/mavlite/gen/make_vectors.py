"""以 pymavlink 2.4.50 產生 mavlite 的互通測試向量，並核對 gen/layout.json 與 pymavlink 的配置一致。

執行（不需網路）：tools/py.sh python3 -I mavlite/gen/make_vectors.py
pymavlink 事先以 `tools/py.sh --net pip install --target /w/.pydeps pymavlink==2.4.50` 安裝。

輸出 tests/data/pymavlink_vectors.txt，每行一則：
  crc <id> <名稱> <crc_extra> <線上欄位以逗號連接>     pymavlink 端的 CRC_EXTRA 與欄位順序
  frame <v1|v2> <signed> <id> <seq> <sys> <comp> <框十六進位> <欄位=位元型樣,...;...>
欄位值以位元型樣（十六進位）表示：浮點取 IEEE 754 位元，整數取 64 位元二補數，char 取位元組值。
v1 框不含擴充欄位，預期值的擴充欄位為 0。
"""
import json
import pathlib
import random
import struct
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / ".pydeps"))

import pymavlink  # noqa: E402
from pymavlink.dialects.v10 import common as m1  # noqa: E402
from pymavlink.dialects.v20 import common as m2  # noqa: E402

from importlib.metadata import version  # noqa: E402

PYMAV_VERSION = version("pymavlink")
assert PYMAV_VERSION == "2.4.50", PYMAV_VERSION

SIZE = {"char": 1, "uint8_t": 1, "int8_t": 1, "uint16_t": 2, "int16_t": 2,
        "uint32_t": 4, "int32_t": 4, "float": 4, "uint64_t": 8, "int64_t": 8, "double": 8}
INT_RANGE = {"uint8_t": (0, 255), "int8_t": (-128, 127), "uint16_t": (0, 65535),
             "int16_t": (-32768, 32767), "uint32_t": (0, 2**32 - 1), "int32_t": (-2**31, 2**31 - 1),
             "uint64_t": (0, 2**64 - 1), "int64_t": (-2**63, 2**63 - 1)}

layout = json.loads((HERE / "layout.json").read_text(encoding="utf-8"))


def cls_of(mod, name):
    return getattr(mod, "MAVLink_" + name.lower() + "_message")


def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def bits(ftype, v):
    if ftype == "float":
        return struct.unpack("<I", struct.pack("<f", v))[0]
    if ftype == "double":
        return struct.unpack("<Q", struct.pack("<d", v))[0]
    return v & 0xFFFFFFFFFFFFFFFF


def rand_value(rng, f, mode):
    """mode：rand 隨機、zero 全零、max 極值。"""
    t, n = f["type"], f["array"]
    if t == "char":
        if mode == "zero":
            return b"\x00" * n
        k = n if mode == "max" else rng.randint(1, n - 5)
        return bytes(rng.randint(0x20, 0x7E) for _ in range(k)).ljust(n, b"\x00")

    def one():
        if mode == "zero":
            return 0.0 if t in ("float", "double") else 0
        if t in ("float", "double"):
            if mode == "max":
                return f32(rng.choice([3.4e38, -3.4e38, 1e-38, -0.0]))
            return f32(rng.uniform(-1e4, 1e4)) if t == "float" else rng.uniform(-1e9, 1e9)
        lo, hi = INT_RANGE[t]
        if mode == "max":
            return rng.choice([lo, hi])
        return rng.randint(lo, hi)
    return [one() for _ in range(n)] if n else one()


def make_values(rng, m, mode, tail_zero=False):
    vals = {f["name"]: rand_value(rng, f, mode) for f in m["wire"]}
    if tail_zero:
        # 線上順序最後兩個欄位設為 0，驗證 v2 尾端零位元組截斷與補回
        for f in m["wire"][-2:]:
            vals[f["name"]] = rand_value(rng, f, "zero")
    return vals


def field_str(m, vals, include_ext=True):
    parts = []
    for f in m["wire"]:
        v = vals[f["name"]]
        if f["ext"] and not include_ext:
            v = b"\x00" * f["array"] if f["type"] == "char" else ([0] * f["array"] if f["array"] else 0)
        if f["type"] == "char":
            seq = list(v)
        elif f["array"]:
            seq = [bits(f["type"], x) for x in v]
        else:
            seq = [bits(f["type"], v)]
        parts.append(f["name"] + "=" + ",".join(format(x, "x") for x in seq))
    return ";".join(parts)


def build(mod, m, vals, ext=True):
    cls = cls_of(mod, m["name"])
    args = {}
    for fname in cls.fieldnames:
        v = vals[fname]
        args[fname] = v
    return cls(**args)


def check_layout():
    out = []
    for m in layout:
        cls = cls_of(m2, m["name"])
        ours = [f["name"] for f in m["wire"]]
        assert cls.crc_extra == m["crc_extra"], (m["name"], cls.crc_extra, m["crc_extra"])
        assert list(cls.ordered_fieldnames) == ours, (m["name"], cls.ordered_fieldnames, ours)
        assert cls.id == m["id"]
        assert cls.unpacker.size == m["max_len"], (m["name"], cls.unpacker.size, m["max_len"])
        out.append(f"crc {m['id']} {m['name']} {cls.crc_extra} {','.join(cls.ordered_fieldnames)}")
    return out


def main():
    rng = random.Random(20261207)
    lines = [f"# 由 gen/make_vectors.py 以 pymavlink {PYMAV_VERSION} 產生，不要手改。"]
    lines += check_layout()
    n = 0
    for m in layout:
        cases = [("rand", False), ("rand", False), ("rand", True), ("zero", False), ("max", False)]
        for i, (mode, tail) in enumerate(cases):
            vals = make_values(rng, m, mode, tail)
            seq, sysid, comp = rng.randint(0, 255), rng.randint(1, 255), rng.randint(0, 255)
            # v2
            mav = m2.MAVLink(None, srcSystem=sysid, srcComponent=comp)
            mav.seq = seq
            msg = build(m2, m, vals)
            frame = msg.pack(mav)
            back = mav.decode(bytearray(frame))
            assert back.get_msgId() == m["id"]
            lines.append(f"frame v2 0 {m['id']} {seq} {sysid} {comp} {frame.hex()} {field_str(m, vals)}")
            n += 1
            # v1：只有基本欄位
            mav1 = m1.MAVLink(None, srcSystem=sysid, srcComponent=comp)
            mav1.seq = seq
            msg1 = build(m1, m, vals)
            frame1 = msg1.pack(mav1)
            assert frame1[0] == 0xFE
            mav1.decode(bytearray(frame1))
            lines.append(f"frame v1 0 {m['id']} {seq} {sysid} {comp} {frame1.hex()} {field_str(m, vals, include_ext=False)}")
            n += 1
            if m["name"] == "HIL_SENSOR" and i == 0:
                # 簽章框：incompat_flags 的 bit0 設起，尾端多 13 位元組簽章，mavlite 只略過不驗證
                mavs = m2.MAVLink(None, srcSystem=sysid, srcComponent=comp)
                mavs.seq = seq
                mavs.signing.secret_key = bytes(range(32))
                mavs.signing.link_id = 3
                mavs.signing.timestamp = 1234567890
                mavs.signing.sign_outgoing = True
                framesig = build(m2, m, vals).pack(mavs)
                assert framesig[2] & 1
                lines.append(f"frame v2 1 {m['id']} {seq} {sysid} {comp} {framesig.hex()} {field_str(m, vals)}")
                n += 1
    out = HERE.parent / "tests" / "data" / "pymavlink_vectors.txt"
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"layout.json 與 pymavlink {PYMAV_VERSION} 的 CRC_EXTRA、欄位順序、長度一致；寫出 {n} 個框到 {out.name}")


if __name__ == "__main__":
    main()
