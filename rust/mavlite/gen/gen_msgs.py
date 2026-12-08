"""依官方訊息定義產生 mavlite 的訊息結構（src/generated.rs）與線上配置表（gen/layout.json）。

執行（不需網路）：tools/py.sh python3 -I mavlite/gen/gen_msgs.py
只用標準函式庫。規則依 MAVLink 規格（https://mavlink.io/en/guide/serialization.html）：
- 線上順序：基本欄位依元素型別大小由大到小穩定排序，擴充欄位（<extensions/> 之後）照 XML 順序接在後面。
- CRC_EXTRA：對「訊息名 + 空白」與每個基本欄位（線上順序）的「型別 + 空白」「欄位名 + 空白」、
  陣列再加一個長度位元組做 X.25 CRC，取 (crc & 0xFF) ^ (crc >> 8)。擴充欄位不計入。
"""
import json
import pathlib
import xml.etree.ElementTree as ET

HERE = pathlib.Path(__file__).resolve().parent
DEFS = HERE.parent / "defs"
WANT = [0, 30, 32, 76, 93, 107, 113, 253]
SIZE = {"char": 1, "uint8_t": 1, "int8_t": 1, "uint16_t": 2, "int16_t": 2,
        "uint32_t": 4, "int32_t": 4, "float": 4, "uint64_t": 8, "int64_t": 8, "double": 8}
RUST = {"char": "u8", "uint8_t": "u8", "int8_t": "i8", "uint16_t": "u16", "int16_t": "i16",
        "uint32_t": "u32", "int32_t": "i32", "float": "f32", "uint64_t": "u64", "int64_t": "i64",
        "double": "f64"}


def x25(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def parse_type(t: str):
    """回傳 (元素型別, 陣列長度或 0)。uint8_t_mavlink_version 視為 uint8_t。"""
    if t == "uint8_t_mavlink_version":
        t = "uint8_t"
    if "[" in t:
        base, n = t[:-1].split("[")
        return base, int(n)
    return t, 0


def load_messages():
    found = {}
    for xml in ["minimal.xml", "standard.xml", "common.xml"]:
        root = ET.parse(DEFS / xml).getroot()
        for m in root.iter("message"):
            mid = int(m.get("id"))
            if mid not in WANT:
                continue
            fields, ext = [], False
            for ch in m:
                if ch.tag == "extensions":
                    ext = True
                elif ch.tag == "field":
                    base, n = parse_type(ch.get("type"))
                    fields.append({"name": ch.get("name"), "type": base, "array": n, "ext": ext})
            found[mid] = {"id": mid, "name": m.get("name"), "file": xml, "fields": fields}
    missing = [i for i in WANT if i not in found]
    assert not missing, f"定義檔中找不到訊息 {missing}"
    return [found[i] for i in WANT]


def layout(msg):
    base = [f for f in msg["fields"] if not f["ext"]]
    ext = [f for f in msg["fields"] if f["ext"]]
    # Python 的 sorted 是穩定排序，reverse=True 仍保留相同大小欄位的原順序
    wire = sorted(base, key=lambda f: SIZE[f["type"]], reverse=True) + ext
    off = 0
    for f in wire:
        f["offset"] = off
        f["size"] = SIZE[f["type"]] * max(1, f["array"])
        off += f["size"]
    crc = x25((msg["name"] + " ").encode())
    for f in wire[:len(base)]:
        crc = x25((f["type"] + " ").encode(), crc)
        crc = x25((f["name"] + " ").encode(), crc)
        if f["array"]:
            crc = x25(bytes([f["array"]]), crc)
    msg["wire"] = wire
    msg["crc_extra"] = (crc & 0xFF) ^ (crc >> 8)
    msg["min_len"] = sum(f["size"] for f in wire[:len(base)])
    msg["max_len"] = off
    return msg


def camel(name):
    return "".join(p.capitalize() for p in name.lower().split("_"))


def rust_field(name):
    return "type_" if name == "type" else name


def emit(msgs):
    o = []
    w = o.append
    src = (DEFS / "SOURCE.txt").read_text(encoding="utf-8").splitlines()[0]
    w("// 由 gen/gen_msgs.py 依 defs/ 的官方訊息定義產生，不要手改。")
    w(f"// {src}")
    w("#![allow(clippy::all)]")
    w("")
    w("use crate::MavMessage;")
    w("")
    for m in msgs:
        cn = camel(m["name"])
        w(f"/// {m['name']}（id {m['id']}，定義於 {m['file']}）。欄位依線上順序排列。")
        w("#[derive(Clone, Copy, Debug, PartialEq)]")
        w(f"pub struct {cn} {{")
        for f in m["wire"]:
            t = RUST[f["type"]]
            ty = f"[{t}; {f['array']}]" if f["array"] else t
            tag = "（擴充）" if f["ext"] else ""
            w(f"    /// 位移 {f['offset']}，{f['type']}{'[' + str(f['array']) + ']' if f['array'] else ''}{tag}")
            w(f"    pub {rust_field(f['name'])}: {ty},")
        w("}")
        w("")
        w(f"impl Default for {cn} {{")
        w("    fn default() -> Self {")
        w("        Self {")
        for f in m["wire"]:
            z = "0.0" if f["type"] in ("float", "double") else "0"
            v = f"[{z}; {f['array']}]" if f["array"] else z
            w(f"            {rust_field(f['name'])}: {v},")
        w("        }")
        w("    }")
        w("}")
        w("")
        w(f"impl MavMessage for {cn} {{")
        w(f"    const ID: u32 = {m['id']};")
        w(f"    const NAME: &'static str = \"{m['name']}\";")
        w(f"    const CRC_EXTRA: u8 = {m['crc_extra']};")
        w(f"    const MIN_LEN: usize = {m['min_len']};")
        w(f"    const MAX_LEN: usize = {m['max_len']};")
        w("")
        w("    fn serialize(&self, buf: &mut [u8]) -> usize {")
        for f in m["wire"]:
            rn = rust_field(f["name"])
            es = SIZE[f["type"]]
            if f["array"]:
                w(f"        for (i, v) in self.{rn}.iter().enumerate() {{")
                w(f"            let o = {f['offset']} + i * {es};")
                w(f"            buf[o..o + {es}].copy_from_slice(&v.to_le_bytes());")
                w("        }")
            else:
                w(f"        buf[{f['offset']}..{f['offset'] + es}].copy_from_slice(&self.{rn}.to_le_bytes());")
        w(f"        {m['max_len']}")
        w("    }")
        w("")
        w("    fn deserialize(payload: &[u8]) -> Self {")
        w(f"        let mut b = [0u8; {m['max_len']}];")
        w(f"        let n = if payload.len() < {m['max_len']} {{ payload.len() }} else {{ {m['max_len']} }};")
        w("        b[..n].copy_from_slice(&payload[..n]);")
        w("        let mut m = Self::default();")
        for f in m["wire"]:
            rn = rust_field(f["name"])
            es = SIZE[f["type"]]
            t = RUST[f["type"]]
            if f["array"]:
                w(f"        for i in 0..{f['array']} {{")
                w(f"            let o = {f['offset']} + i * {es};")
                w(f"            m.{rn}[i] = {t}::from_le_bytes(b[o..o + {es}].try_into().unwrap());")
                w("        }")
            else:
                w(f"        m.{rn} = {t}::from_le_bytes(b[{f['offset']}..{f['offset'] + es}].try_into().unwrap());")
        w("        m")
        w("    }")
        w("")
        # 以欄位名走訪：測試用來和 pymavlink 向量逐欄比對。值以位元型樣回傳（浮點取 to_bits，整數取 as i64 as u64）。
        w("    fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {")
        for f in m["wire"]:
            rn = rust_field(f["name"])
            conv = "v.to_bits() as u64" if f["type"] in ("float", "double") else "*v as i64 as u64"
            if f["array"]:
                w(f"        for (i, v) in self.{rn}.iter().enumerate() {{ f(\"{f['name']}\", i, {conv}); }}")
            else:
                w(f"        {{ let v = &self.{rn}; f(\"{f['name']}\", 0, {conv}); }}")
        w("    }")
        w("")
        w("    fn set(&mut self, name: &str, idx: usize, bits: u64) -> bool {")
        w("        match name {")
        for f in m["wire"]:
            rn = rust_field(f["name"])
            t = RUST[f["type"]]
            if f["type"] == "float":
                val = "f32::from_bits(bits as u32)"
            elif f["type"] == "double":
                val = "f64::from_bits(bits)"
            else:
                val = f"bits as {t}"
            if f["array"]:
                w(f"            \"{f['name']}\" if idx < {f['array']} => {{ self.{rn}[idx] = {val}; true }}")
            else:
                w(f"            \"{f['name']}\" if idx == 0 => {{ self.{rn} = {val}; true }}")
        w("            _ => false,")
        w("        }")
        w("    }")
        w("}")
        w("")
    # 訊息列舉
    w("/// 本 crate 支援的訊息。")
    w("#[derive(Clone, Copy, Debug, PartialEq)]")
    w("pub enum Message {")
    for m in msgs:
        w(f"    {camel(m['name'])}({camel(m['name'])}),")
    w("}")
    w("")
    w("impl Message {")
    w("    /// 依訊息 id 解碼酬載；不認得的 id 回傳 None。")
    w("    pub fn decode(msgid: u32, payload: &[u8]) -> Option<Self> {")
    w("        Some(match msgid {")
    for m in msgs:
        cn = camel(m["name"])
        w(f"            {m['id']} => Message::{cn}({cn}::deserialize(payload)),")
    w("            _ => return None,")
    w("        })")
    w("    }")
    w("")
    w("    pub fn id(&self) -> u32 {")
    w("        match self {")
    for m in msgs:
        w(f"            Message::{camel(m['name'])}(_) => {m['id']},")
    w("        }")
    w("    }")
    w("")
    w("    /// 以欄位名走訪，見 MavMessage::visit。")
    w("    pub fn visit(&self, f: &mut dyn FnMut(&str, usize, u64)) {")
    w("        match self {")
    for m in msgs:
        w(f"            Message::{camel(m['name'])}(x) => x.visit(f),")
    w("        }")
    w("    }")
    w("}")
    w("")
    w("/// 訊息 id 對應的 (CRC_EXTRA, 基本長度, 完整長度)；不認得的 id 回傳 None。")
    w("pub fn msg_info(msgid: u32) -> Option<(u8, usize, usize)> {")
    w("    match msgid {")
    for m in msgs:
        w(f"        {m['id']} => Some(({m['crc_extra']}, {m['min_len']}, {m['max_len']})),")
    w("        _ => None,")
    w("    }")
    w("}")
    w("")
    w("/// 所有支援訊息的 (id, 名稱, CRC_EXTRA)。")
    w("pub const ALL: &[(u32, &str, u8)] = &[")
    for m in msgs:
        w(f"    ({m['id']}, \"{m['name']}\", {m['crc_extra']}),")
    w("];")
    return "\n".join(o) + "\n"


def main():
    msgs = [layout(m) for m in load_messages()]
    (HERE.parent / "src" / "generated.rs").write_text(emit(msgs), encoding="utf-8")
    table = [{"id": m["id"], "name": m["name"], "crc_extra": m["crc_extra"],
              "min_len": m["min_len"], "max_len": m["max_len"],
              "wire": [{k: f[k] for k in ("name", "type", "array", "ext", "offset")} for f in m["wire"]]}
             for m in msgs]
    (HERE / "layout.json").write_text(json.dumps(table, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    for m in msgs:
        print(f"{m['id']:4d} {m['name']:24s} crc_extra={m['crc_extra']:3d} len={m['min_len']}..{m['max_len']}")


if __name__ == "__main__":
    main()
