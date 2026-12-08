//! 與 pymavlink 2.4.50 互通：測試向量由 gen/make_vectors.py 產生（tests/data/pymavlink_vectors.txt）。
//!
//! - pymavlink 編的框（v1、v2、v2 簽章）由 mavlite 逐位元組解出，逐欄比對位元型樣。
//! - 以相同欄位值與標頭由 mavlite 編 v2，必須與 pymavlink 的框逐位元組相同（含尾端零截斷）。
//! - 另把 mavlite 編出的框寫到 target/mavlite/rust_frames.txt，由 gen/check_rust_frames.py 交給 pymavlink 解碼。

use mavlite::*;
use std::collections::HashMap;
use std::fmt::Write as _;

struct Vector {
    version: u8,
    signed: bool,
    id: u32,
    seq: u8,
    sys: u8,
    comp: u8,
    frame: Vec<u8>,
    fields: Vec<(String, Vec<u64>)>,
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

fn load() -> (HashMap<u32, (String, u8, Vec<String>)>, Vec<Vector>) {
    let text = include_str!("data/pymavlink_vectors.txt");
    let mut crc = HashMap::new();
    let mut v = Vec::new();
    for line in text.lines() {
        let t: Vec<&str> = line.split(' ').collect();
        match t[0] {
            "crc" => {
                crc.insert(
                    t[1].parse().unwrap(),
                    (t[2].to_string(), t[3].parse().unwrap(), t[4].split(',').map(String::from).collect()),
                );
            }
            "frame" => {
                let fields = t[8]
                    .split(';')
                    .map(|kv| {
                        let (k, vals) = kv.split_once('=').unwrap();
                        (k.to_string(), vals.split(',').map(|x| u64::from_str_radix(x, 16).unwrap()).collect())
                    })
                    .collect();
                v.push(Vector {
                    version: if t[1] == "v2" { 2 } else { 1 },
                    signed: t[2] == "1",
                    id: t[3].parse().unwrap(),
                    seq: t[4].parse().unwrap(),
                    sys: t[5].parse().unwrap(),
                    comp: t[6].parse().unwrap(),
                    frame: hex(t[7]),
                    fields,
                });
            }
            _ => {}
        }
    }
    (crc, v)
}

fn collect(msg: &Message) -> Vec<(String, Vec<u64>)> {
    let mut out: Vec<(String, Vec<u64>)> = Vec::new();
    msg.visit(&mut |name, idx, bits| {
        if idx == 0 {
            out.push((name.to_string(), Vec::new()));
        }
        out.last_mut().unwrap().1.push(bits);
    });
    out
}

/// 依向量欄位值組出訊息，再以 mavlite 編 v2。
fn encode_from_fields(id: u32, fields: &[(String, Vec<u64>)], seq: u8, sys: u8, comp: u8) -> Vec<u8> {
    fn build<M: MavMessage + Default>(fields: &[(String, Vec<u64>)], seq: u8, sys: u8, comp: u8) -> Vec<u8> {
        let mut m = M::default();
        for (name, vals) in fields {
            for (i, &b) in vals.iter().enumerate() {
                assert!(m.set(name, i, b), "{} 沒有欄位 {name}[{i}]", M::NAME);
            }
        }
        let mut buf = [0u8; MAX_FRAME];
        let n = encode_v2(&m, seq, sys, comp, &mut buf);
        buf[..n].to_vec()
    }
    match id {
        0 => build::<Heartbeat>(fields, seq, sys, comp),
        30 => build::<Attitude>(fields, seq, sys, comp),
        32 => build::<LocalPositionNed>(fields, seq, sys, comp),
        76 => build::<CommandLong>(fields, seq, sys, comp),
        93 => build::<HilActuatorControls>(fields, seq, sys, comp),
        107 => build::<HilSensor>(fields, seq, sys, comp),
        113 => build::<HilGps>(fields, seq, sys, comp),
        253 => build::<Statustext>(fields, seq, sys, comp),
        _ => unreachable!(),
    }
}

#[test]
fn crc_extra_and_order_match_pymavlink() {
    let (crc, _) = load();
    assert_eq!(crc.len(), ALL.len());
    for &(id, name, extra) in ALL {
        let (pname, pextra, order) = &crc[&id];
        assert_eq!(pname, name);
        assert_eq!(*pextra, extra, "{name} 的 CRC_EXTRA 與 pymavlink 不同");
        // 線上順序：用預設值走訪，欄位名順序要與 pymavlink 的 ordered_fieldnames 相同
        let msg = Message::decode(id, &[]).unwrap();
        let ours: Vec<String> = collect(&msg).into_iter().map(|(n, _)| n).collect();
        assert_eq!(&ours, order, "{name} 欄位順序與 pymavlink 不同");
    }
}

#[test]
fn decode_pymavlink_frames() {
    let (_, vs) = load();
    let mut n_v1 = 0;
    let mut n_signed = 0;
    for v in &vs {
        let mut p = Parser::new();
        let frames: Vec<Frame> = v.frame.iter().filter_map(|&b| p.push(b)).collect();
        assert_eq!(frames.len(), 1, "msg {} v{} 沒解出剛好一個框：{:?}", v.id, v.version, p.stats);
        let f = &frames[0];
        assert_eq!((f.version, f.msgid, f.seq, f.sysid, f.compid), (v.version, v.id, v.seq, v.sys, v.comp));
        assert_eq!(f.signed, v.signed);
        let msg = f.message().unwrap();
        assert_eq!(collect(&msg), v.fields, "msg {} v{} 欄位不符", v.id, v.version);
        n_v1 += (v.version == 1) as u32;
        n_signed += v.signed as u32;
    }
    assert!(n_v1 >= 8 && n_signed >= 1);
}

#[test]
fn decode_concatenated_stream() {
    // 所有向量首尾相接成一條位元組流，要依序全部解出
    let (_, vs) = load();
    let stream: Vec<u8> = vs.iter().flat_map(|v| v.frame.iter().copied()).collect();
    let mut p = Parser::new();
    let ids: Vec<u32> = stream.iter().filter_map(|&b| p.push(b)).map(|f| f.msgid).collect();
    let want: Vec<u32> = vs.iter().map(|v| v.id).collect();
    assert_eq!(ids, want);
    assert_eq!(p.stats.crc_errors + p.stats.unknown + p.stats.rejected, 0);
}

#[test]
fn encode_matches_pymavlink_bytes() {
    let (_, vs) = load();
    let mut dump = String::new();
    let mut n = 0;
    for v in vs.iter().filter(|v| v.version == 2 && !v.signed) {
        let ours = encode_from_fields(v.id, &v.fields, v.seq, v.sys, v.comp);
        assert_eq!(ours, v.frame, "msg {} 編碼與 pymavlink 不同", v.id);
        // 給 pymavlink 反向解碼用：框十六進位與預期欄位
        let fields: Vec<String> = v
            .fields
            .iter()
            .map(|(k, vals)| format!("{k}={}", vals.iter().map(|x| format!("{x:x}")).collect::<Vec<_>>().join(",")))
            .collect();
        let hexs: String = ours.iter().map(|b| format!("{b:02x}")).collect();
        writeln!(dump, "{} {} {}", v.id, hexs, fields.join(";")).unwrap();
        n += 1;
    }
    assert!(n >= 40);
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../target/mavlite");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("rust_frames.txt"), dump).unwrap();
}
