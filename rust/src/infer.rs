//! Recognises parts from reference, value, footprint and pin names.
use crate::board::Footprint;
use crate::part::{Kind, Net, Part};
use std::collections::{BTreeSet, HashMap};

fn has(s: &str, l: &[&str]) -> bool { l.iter().any(|x| s.contains(x)) }

/// "4k7", "10uF 35V", "0R1"
pub fn parse_value(s: &str) -> Option<f64> {
    let b = s.trim_start().as_bytes(); if b.is_empty() || !(b[0].is_ascii_digit() || b[0] == b'.') { return None; }
    let (mut n, mut mul, mut dot, mut suffix, mut i) = (String::new(), 1.0, false, false, 0); let digit = |i: usize| b.get(i).is_some_and(|c| c.is_ascii_digit());
    while i < b.len() {
        let c = b[i];
        if c.is_ascii_digit() { n.push(c as char); }
        else if c == b'.' || (c == b',' && digit(i + 1)) { if dot { break; } n.push('.'); dot = true; }
        else if !suffix {
            suffix = true; while i < b.len() && b[i] == b' ' { i += 1; }
            mul = match b.get(i) { Some(b'p') => 1e-12, Some(b'n') => 1e-9, Some(b'u') => 1e-6, Some(0xC2 | 0xCE) => { i += 1; 1e-6 } Some(b'm') => 1e-3, Some(b'k' | b'K') => 1e3, Some(b'M') => 1e6, Some(b'G') => 1e9, Some(b'R' | b'r') => 1.0, _ => break };
            if !dot && digit(i + 1) { n.push('.'); dot = true; } else { break; }
        } else { break; }
        i += 1;
    }
    n.parse::<f64>().ok().map(|x| x * mul)
}
/// "35V" in "10uF 35V"
fn rated_volts(s: &str) -> f64 {
    let b = s.as_bytes();
    for i in 1..b.len() { if matches!(b[i], b'V' | b'v') && b[i - 1].is_ascii_digit() && b.get(i + 1).is_none_or(|c| !c.is_ascii_alphanumeric()) { let mut j = i; while j > 0 && (b[j - 1].is_ascii_digit() || b[j - 1] == b'.') { j -= 1; } return s[j..i].parse().unwrap_or(0.0); } }
    0.0
}
fn reg_volts(n: &str) -> f64 {
    for k in ["78L", "78M", "78"] { if let Some(p) = n.find(k) { if let Some(x) = n.get(p + k.len()..p + k.len() + 2).and_then(|x| x.parse::<f64>().ok()) { if (3.0..=24.0).contains(&x) { return x; } if x == 33.0 { return 3.3; } } } }
    for (v, l) in [(3.3, &["3.3", "3V3", "3P3", "-33", "P332", "7333"][..]), (5.0, &["5.0", "5V0", "-50", "-5", "P502", "7350"]), (1.8, &["1.8", "1V8", "-18"]), (2.5, &["2.5", "2V5", "-25"]), (2.8, &["2.8", "2V8", "-28"]), (1.2, &["1.2", "1V2"]), (3.0, &["3.0", "3V0", "-30"]), (12.0, &["12V", "12.0", "-12"])] { if has(n, l) { return v; } }
    0.0
}
fn gpio_of(func: &str, avr: bool) -> Option<i32> {
    let f = func.to_uppercase(); let b = f.as_bytes(); let num = |p: usize| -> Option<i32> { let e = b[p.min(b.len())..].iter().take_while(|c| c.is_ascii_digit()).count(); f.get(p..p + e).and_then(|x| x.parse().ok()) }; let free = |p: usize| p == 0 || !b[p - 1].is_ascii_alphanumeric();
    for k in ["GPIO", "IO", "GP"] { for (p, _) in f.match_indices(k) { if free(p) { let mut q = p + k.len(); if b.get(q) == Some(&b'_') { q += 1; } if let Some(n) = num(q) { return Some(n); } } } }
    for i in 0..b.len().saturating_sub(2) { if b[i] == b'P' && (b'A'..=b'H').contains(&b[i + 1]) && b[i + 2].is_ascii_digit() && free(i) { let (port, n) = ((b[i + 1] - b'A') as i32, num(i + 2)?); return Some(if !avr { port * 16 + n } else { match port { 3 => n, 1 => 8 + n, 2 => 14 + n, _ => 100 + n } }); } }
    if f.len() <= 3 && f.len() > 1 { if b[0] == b'D' { return num(1); } if b[0] == b'A' { return num(1).map(|n| n + 14); } }
    None
}
type Module = (&'static str, &'static [(&'static str, i32)], [&'static str; 3]);
static MODULES: &[Module] = &[
    ("ESP32-C3-WROOM-02", &[("3", 4), ("4", 5), ("5", 6), ("6", 7), ("7", 8), ("8", 9), ("10", 10), ("11", 20), ("12", 21), ("13", 18), ("14", 19), ("15", 3), ("16", 2), ("17", 1), ("18", 0)], ["1", "9", "2"]),
    ("ESP32-S3-WROOM-1", &[("4", 4), ("5", 5), ("6", 6), ("7", 7), ("8", 15), ("9", 16), ("10", 17), ("11", 18), ("12", 8), ("13", 19), ("14", 20), ("15", 3), ("16", 46), ("17", 9), ("18", 10), ("19", 11), ("20", 12), ("21", 13), ("22", 14), ("23", 21), ("24", 47), ("25", 48), ("26", 45), ("27", 0), ("28", 35), ("29", 36), ("30", 37), ("31", 38), ("32", 39), ("33", 40), ("34", 41), ("35", 42), ("36", 44), ("37", 43), ("38", 2), ("39", 1)], ["2", "1", "3"]),
    ("WROOM-32", &[("4", 36), ("5", 39), ("6", 34), ("7", 35), ("8", 32), ("9", 33), ("10", 25), ("11", 26), ("12", 27), ("13", 14), ("14", 12), ("16", 13), ("23", 15), ("24", 2), ("25", 0), ("26", 4), ("27", 16), ("28", 17), ("29", 5), ("30", 18), ("31", 19), ("33", 21), ("34", 3), ("35", 1), ("36", 22), ("37", 23)], ["2", "1", "3"]),
    ("ATMEGA328", &[("30", 0), ("31", 1), ("32", 2), ("1", 3), ("2", 4), ("9", 5), ("10", 6), ("11", 7), ("12", 8), ("13", 9), ("14", 10), ("15", 11), ("16", 12), ("17", 13), ("23", 14), ("24", 15), ("25", 16), ("26", 17), ("27", 18), ("28", 19)], ["4", "3", "29"]),
];

pub fn guess(name: &str, f: &Footprint) -> Part {
    let (rf, val, lib) = (name.to_uppercase(), f.value.to_uppercase(), f.lib.to_uppercase());
    let nm = format!("{val} {}", lib.split_once(':').map_or(lib.as_str(), |x| x.1)); let nm = nm.as_str();
    let pre: String = rf.chars().take_while(|c| c.is_ascii_alphabetic()).collect(); let pre = pre.as_str(); let is = |l: &[&str]| l.contains(&pre);
    let (mut order, mut by_num, mut by_fn, mut used): (Vec<&str>, HashMap<&str, Net>, HashMap<String, Net>, BTreeSet<usize>) = Default::default();
    for q in f.pads.iter().filter(|q| !q.num.is_empty()) {
        let e = by_num.entry(&q.num).or_insert_with(|| { order.push(&q.num); q.net }); if e.is_none() { *e = q.net; }
        used.extend(q.net); if !q.func.is_empty() { let e = by_fn.entry(q.func.to_uppercase()).or_insert(q.net); if e.is_none() { *e = q.net; } }
    }
    let n = |k: &str| by_num.get(k).copied().flatten(); let fnn = |l: &[&str]| l.iter().find_map(|k| by_fn.get(*k)).copied().flatten(); let has_f = |l: &[&str]| l.iter().any(|k| by_fn.contains_key(*k));
    let mk = |k: Kind, t: Vec<Net>, note: &str| { let mut p = Part::new(name, k); p.value = f.value.clone(); p.lib = f.lib.clone(); p.note = note.into(); for (i, x) in t.into_iter().enumerate() { if i < p.t.len() { p.t[i] = x; } } p };
    let with = |mut p: Part, l: &[(&str, f64)]| { for (k, v) in l { p.set(k, *v); } p };
    let cnt = order.len(); let x = parse_value(&f.value); let (mut a, mut c) = (order.first().and_then(|k| n(k)), order.get(1).and_then(|k| n(k))); if cnt == 2 && n("1").is_some() { a = n("1"); c = n("2"); }
    let size = |d: f64| [("0201", 0.05), ("0402", 0.063), ("0603", 0.1), ("0805", 0.125), ("1206", 0.25), ("1210", 0.5), ("2010", 0.75), ("2512", 1.0)].iter().find(|k| lib.contains(k.0)).map_or(d, |k| k.1);
    if is(&["H", "MH", "TP", "FID", "LOGO", "Y", "X"]) || used.is_empty() || has(&lib, &["MOUNTINGHOLE", "TESTPOINT", "FIDUCIAL"]) { return mk(Kind::Ignored, vec![], if used.is_empty() { "not connected" } else if is(&["X", "Y"]) { "crystal, not needed for the simulation" } else { "mechanical" }); }
    if has(&val, &["DNP", "DNF", "DNI"]) || val == "NC" { return mk(Kind::Ignored, vec![], "marked as not fitted"); }
    // ---- modules and sensors
    let md = |k: Kind, l: &[&[&str]], pins: &[&str], note: &str| mk(k, l.iter().enumerate().map(|(i, l)| fnn(l).or_else(|| pins.get(i).and_then(|p| n(p)))).collect(), note);
    if has(nm, &["SSD1306", "SH1106", "OLED"]) { return md(Kind::Oled, &[&["VCC", "VDD", "VIN"], &["GND", "VSS"], &["SDA"], &["SCL", "SCK"]], &["2", "1", "4", "3"], "OLED display, check the pin order"); }
    if has(nm, &["LCD1602", "LCD2004", "LCD-1602", "LCM1602"]) && cnt <= 6 { let p = md(Kind::Lcd, &[&["VCC", "VDD"], &["GND", "VSS"], &["SDA"], &["SCL"]], &["2", "1", "3", "4"], "character display with I2C adapter"); return if nm.contains("2004") { with(p, &[("cols", 20.0), ("rows", 4.0)]) } else { p }; }
    if has(nm, &["DHT11", "DHT22", "AM2302"]) { return md(Kind::Dht, &[&["VCC", "VDD"], &["DATA", "IO", "SDA"], &["GND"]], &["1", "2", "4"], "temperature and humidity sensor"); }
    if nm.contains("DS18B20") { return md(Kind::Ds18b20, &[&["VDD", "VCC"], &["DQ"], &["GND"]], &["3", "2", "1"], "temperature sensor"); }
    if has(nm, &["BME280", "BMP280"]) && has_f(&["SDA", "SDI"]) { return md(Kind::Bme280, &[&["VDD", "VCC", "VIN"], &["GND"], &["SDA", "SDI"], &["SCL", "SCK"]], &[], "climate sensor"); }
    if has(nm, &["HC-SR04", "HCSR04"]) { return md(Kind::Sonar, &[&["VCC"], &["TRIG"], &["ECHO"], &["GND"]], &["1", "2", "3", "4"], "ultrasonic distance sensor"); }
    if has(nm, &["HC-SR501", "AM312"]) { return md(Kind::Pir, &[&["VCC", "+"], &["OUT"], &["GND", "-"]], &["1", "2", "3"], "motion sensor"); }
    if has(nm, &["WS2812", "SK6812", "NEOPIXEL", "WS2813"]) { return md(Kind::NeoPixel, &[&["VDD", "VCC"], &["DIN", "DI"], &["GND", "VSS"], &["DOUT", "DO"]], &["1", "4", "3", "2"], "addressable colour LED"); }
    if cnt == 3 && (is(&["RV", "POT", "VR"]) || lib.contains("POTENTIOMETER")) { return with(mk(Kind::Pot, vec![n("1"), n("2"), n("3")], "potentiometer"), &[("r", x.unwrap_or(1e4))]); }
    if cnt == 2 && (is(&["TH", "NTC", "RT"]) || has(nm, &["THERMISTOR", "NTC"])) { return with(mk(Kind::Ntc, vec![a, c], "thermistor"), &[("r25", x.unwrap_or(1e4))]); }
    if cnt == 2 && (pre == "LDR" || has(nm, &["LDR", "GL55", "PHOTORES"])) { return mk(Kind::Ldr, vec![a, c], "light dependent resistor"); }
    if cnt == 2 && (is(&["BZ", "LS", "SPK"]) || nm.contains("BUZZER")) { return mk(Kind::Buzzer, vec![a, c], "buzzer"); }
    // ---- chips by name
    if has(nm, &["BTN89", "BTN79", "BTS79", "IFX007"]) { return mk(Kind::HalfBridge, vec![n("7"), n("8").or(n("4")), n("1"), n("2"), n("3"), n("6")], "half bridge with current sense"); }
    if is(&["U", "IC", "VR", "MOD", "A", "PS", "REG", "M"]) || has(nm, &["ESP32", "ESP-12", "ESP8266"]) {
        let esp = has(nm, &["ESP32", "ESP-12", "ESP8266", "ESP-WROOM", "WEMOS", "NODEMCU", "LOLIN", "XIAO"]); let avr = has(nm, &["ATMEGA", "ATTINY", "ARDUINO", "PRO_MINI"]); let arm = has(nm, &["STM32", "RP2040", "RP2350", "PICO", "SAMD", "NRF5", "CH32", "GD32", "TEENSY"]);
        if esp || avr || arm {
            let mut p = mk(Kind::Mcu, vec![], "microcontroller");
            for q in &f.pads { let Some(net) = q.net else { continue }; if let Some(g) = gpio_of(&q.func, avr) { p.gpio.insert(g, net); } let z = q.func.to_uppercase(); if p.t[0].is_none() && (has(&z, &["3V3", "VDD", "VCC", "3.3V"]) || z == "VBAT") { p.t[0] = Some(net); } if p.t[1].is_none() && (has(&z, &["GND", "VSS"]) || z == "EP") { p.t[1] = Some(net); } if p.t[2].is_none() && (z == "EN" || has(&z, &["CHIP_PU", "RESET", "NRST", "RUN", "RST"])) { p.t[2] = Some(net); } }
            if p.gpio.is_empty() { if let Some(m) = MODULES.iter().find(|m| nm.contains(m.0)) { p.gpio = m.1.iter().filter_map(|(k, g)| Some((*g, n(k)?))).collect(); p.t = m.2.iter().map(|k| n(k)).collect(); } }
            if p.gpio.is_empty() { p.note = "microcontroller, but the board file has no pin names: assign pins by hand".into(); }
            return with(p, &[("adc", if nm.contains("C3") { 2.5 } else if esp { 3.1 } else { 0.0 }), ("bits", if avr { 10.0 } else { 12.0 }), ("ma", if esp { 30.0 } else { 12.0 }), ("vmin", if avr { 2.7 } else if esp { 2.8 } else { 1.9 })]);
        }
        if nm.contains("AP6320") { return with(mk(Kind::Buck, vec![n("3"), n("5"), n("1"), n("4"), n("2")], "switching regulator, averaged model"), &[("vref", if nm.contains("AP63203") { 3.3 } else if nm.contains("AP63205") { 5.0 } else { 0.8 })]); }
        let (vin, vout) = (fnn(&["VIN", "VI", "IN", "PVIN", "VCC", "V_IN", "VDD", "+VIN", "INPUT"]), fnn(&["VOUT", "VO", "OUT", "+VOUT", "OUTPUT"])); let (gn, en) = (fnn(&["GND", "AGND", "VSS", "GND/ADJ", "ADJ/GND", "ADJ", "PGND", "GND1"]), fnn(&["EN", "~{SHDN}", "ON/OFF", "CE", "ENABLE", "ON/~{OFF}", "SHDN", "~{ON}/OFF"])); let rv = reg_volts(&val);
        if has_f(&["SW", "LX", "PH", "VSW"]) && has_f(&["FB", "VFB", "VSENSE", "FEEDBACK"]) { let vr = if rv > 0.0 { rv } else if has(nm, &["LM2596", "LM2576", "TPS5430", "TPS5450"]) { 1.23 } else if has(nm, &["TPS562", "TPS563"]) { 0.768 } else { 0.8 }; return with(mk(Kind::Buck, vec![vin, fnn(&["SW", "LX", "PH", "VSW"]), fnn(&["FB", "VFB", "VSENSE", "FEEDBACK"]), gn, en], if rv > 0.0 { "switching regulator, averaged step-down model" } else { "switching regulator, averaged step-down model, check the feedback voltage" }), &[("vref", vr)]); }
        let r1117 = has(nm, &["1117", "1085", "1084"]); let r78 = has(nm, &["7805", "7812", "7809", "7808", "7833", "L78", "LM78"]); let r5 = has(nm, &["AP2112", "MIC5219", "MIC5205", "LP5907", "LP2985", "ME6211", "RT9013", "SPX3819", "TLV70", "TLV75", "AP2127", "RT9193", "TPS73", "MCP1802"]); let r3 = has(nm, &["HT73", "HT75", "XC6206", "MCP1700", "MCP1702", "AP2120", "XC6201", "HT71"]);
        if (vin.is_some() && vout.is_some() && gn.is_some() && cnt <= 8) || r1117 || r78 || r5 || r3 {
            let mut t = vec![vin, vout, gn, en]; if vin.is_none() || vout.is_none() { if r1117 { t = vec![n("3"), n("2"), n("1"), None]; } else if r78 { t = vec![n("1"), n("3"), n("2"), None]; } else if r5 { t = vec![n("1"), n("5"), n("2"), n("3")]; } else if r3 { t = vec![n("3"), n("2"), n("1"), None]; } }
            return with(mk(Kind::Ldo, t, if rv > 0.0 { "linear regulator" } else { "linear regulator, output voltage not in the name: check it" }), &[("vout", if rv > 0.0 { rv } else { 3.3 }), ("drop", if r1117 { 1.1 } else if r78 { 2.0 } else { 0.25 }), ("ilim", if r78 { 1.5 } else if r1117 { 1.0 } else { 0.6 }), ("rth", if r78 { 50.0 } else { 90.0 })]);
        }
        let ps = |l: &[&str]| l.iter().map(|k| n(k)).collect::<Vec<_>>();
        if cnt == 8 && has(nm, &["LM358", "LM2904", "TL072", "TL082", "MCP6002", "MCP602", "NE5532", "LM393", "TLV2372", "OPA2"]) { return mk(Kind::OpAmp, ps(&["3", "2", "1", "8", "4", "5", "6", "7"]), "dual op amp"); }
        if cnt == 14 && has(nm, &["LM324", "TL074", "TL084", "MCP6004", "LM339"]) { return mk(Kind::OpAmp, ps(&["3", "2", "1", "4", "11", "5", "6", "7", "10", "9", "8", "12", "13", "14"]), "quad op amp"); }
        if has(nm, &["USBLC6", "PRTR5", "TPD4", "ESD"]) { return mk(Kind::Ignored, vec![], "ESD protection, idle in normal use"); }
        return mk(Kind::Unknown, vec![], "unknown chip: pick a model, or leave it out");
    }
    if is(&["R", "RS", "RSENSE"]) { if cnt == 2 { return with(mk(Kind::Resistor, vec![a, c], if x.is_some() { "resistor" } else { "resistor without a readable value: check it" }), &[("r", x.unwrap_or(1e3).max(1e-3)), ("pmax", size(0.25))]); } if cnt == 3 { return mk(Kind::Unknown, vec![], "three-pin resistor or potentiometer: pick a model"); } }
    if is(&["C", "CP", "EC"]) && cnt == 2 { let unit = val.contains('F') || has(&f.value, &["p", "n", "u", "µ", "μ", "m"]); return with(mk(Kind::Capacitor, vec![a, c], if x.is_some() { "capacitor" } else { "capacitor without a readable value: check it" }), &[("c", x.map_or(1e-7, |x| if unit { x } else { x * 1e-6 })), ("vmax", rated_volts(&f.value))]); }
    if is(&["L", "FB"]) && cnt == 2 { if pre == "FB" || has(&val, &["MHZ", "FERRITE"]) || (x.is_some() && !f.value.contains('H') && f.value.contains('R')) { return with(mk(Kind::Link, vec![a, c], "ferrite bead, small resistance at DC"), &[("r", 0.1)]); } return with(mk(Kind::Inductor, vec![a, c], if x.is_some() { "inductor" } else { "inductor without a readable value: check it" }), &[("l", x.unwrap_or(1e-5))]); }
    if is(&["F", "PTC"]) && cnt == 2 { return with(mk(Kind::Fuse, vec![a, c], "fuse"), &[("amp", x.filter(|x| *x > 0.0 && *x < 100.0).unwrap_or(1.0))]); }
    if is(&["JP", "SJ", "W", "NT"]) && cnt == 2 { return with(mk(Kind::Switch, vec![a, c], "jumper"), &[("spring", 0.0), ("on", if has(nm, &["OPEN", "PINHEADER"]) { 0.0 } else { 1.0 })]); }
    if is(&["SW", "S", "BTN", "PB", "KEY"]) && used.len() == 2 { let u: Vec<usize> = used.iter().copied().collect(); let a = a.unwrap_or(u[0]); return with(mk(Kind::Switch, vec![Some(a), Some(if u[0] == a { u[1] } else { u[0] })], "button or switch"), &[("spring", if has(nm, &["DIP", "SLIDE", "TOGGLE", "SPDT", "ROCKER", "DPDT"]) { 0.0 } else { 1.0 })]); }
    if is(&["D", "LED", "ZD", "TVS", "CR", "DZ"]) && cnt == 2 {
        let pick = |k: &str, d: Net| if by_fn.contains_key(k) { fnn(&[k]) } else if by_num.contains_key(k) { n(k) } else { d }; let t = vec![pick("A", c), pick("K", a)];
        if pre == "LED" || nm.contains("LED") || has(&val, &["RED", "GREEN", "BLUE", "WHITE", "YELLOW", "GRUEN", "ROT"]) { return with(mk(Kind::Led, t, "LED"), &[("vf", if has(nm, &["BLUE", "WHITE", "BLAU", "WEISS"]) { 3.0 } else { 2.0 })]); }
        let b = val.as_bytes(); let mut z = 0.0; for i in 1..b.len().saturating_sub(1) { if b[i] == b'V' && b[i - 1].is_ascii_digit() && b[i + 1].is_ascii_digit() { let mut j = i; while j > 0 && b[j - 1].is_ascii_digit() { j -= 1; } z = format!("{}.{}", &val[j..i], b[i + 1] as char).parse().unwrap_or(0.0); } }
        let tvs = has(nm, &["SMBJ", "SMAJ", "SMCJ", "P6KE", "1.5KE", "TVS"]); let rated = rated_volts(&val);
        if tvs || is(&["ZD", "DZ"]) || has(nm, &["ZENER", "BZT", "BZX", "BZV", "MMSZ", "1N47", "1N52"]) || z > 0.0 || (x.is_some() && rated > 0.0) {
            if z == 0.0 { z = rated; } if z == 0.0 && tvs { let s = &val[val.find('J').unwrap_or(0)..]; let d: String = s.chars().skip_while(|c| !c.is_ascii_digit()).take_while(|c| c.is_ascii_digit() || *c == '.').collect(); z = d.parse().unwrap_or(0.0); }
            return with(mk(Kind::Zener, t, if z == 0.0 { "Zener diode, breakdown voltage not in the value: check it" } else if tvs { "TVS diode" } else { "Zener diode" }), &[("vz", if z > 0.0 { if tvs { z * 1.17 } else { z } } else { 5.1 })]);
        }
        let sch = has(nm, &["SCHOTTKY", "B58", "SS1", "SS2", "SS3", "SS5", "BAT", "1N58", "MBR", "SK3", "B140", "B340", "PMEG", "RB", "STPS"]); return with(mk(Kind::Diode, t, if sch { "Schottky diode" } else { "diode" }), &[("vf", if sch { 0.4 } else { 0.75 })]);
    }
    if is(&["Q", "T", "TR", "M"]) {
        let pch = has(nm, &["AO3401", "AO4407", "AO4409", "SI2301", "SI2305", "DMG2305", "DMP", "AOD4185", "AOD403", "AOD409", "IRF4905", "IRF9", "IRLML64", "IRLML52", "IRLML2244", "BSS84", "FDN340", "FDN306", "NTR4101", "PMOS", "TP0610", "FQP27P"]);
        let pnp = has(nm, &["3906", "2907", "BC557", "BC556", "BC558", "BC856", "BC857", "BC858", "BC807", "8550", "BC327", "PNP", "TIP42", "BD140", "MMBTA92", "2N5401"]); let npn = has(nm, &["3904", "2222", "BC547", "BC546", "BC548", "BC549", "BC846", "BC847", "BC848", "BC817", "8050", "BC337", "NPN", "TIP12", "TIP31", "BD139", "S9013", "S9014", "2SC", "MMBTA42", "BCX", "BC107", "BC237", "BC307"]);
        let pw = has(&lib, &["TO-252", "TO-263", "TO-220", "TO-251", "TO-247", "SOT-223", "DPAK", "D2PAK"]); let ps = |l: [&str; 3]| l.iter().map(|k| n(k)).collect::<Vec<_>>();
        if npn || pnp || has_f(&["B", "C", "E"]) { let t = if has_f(&["B"]) { vec![fnn(&["B"]), fnn(&["C"]), fnn(&["E"])] } else if pw { ps(["1", "2", "3"]) } else if lib.contains("TO-92") { ps(if nm.contains("BC") { ["2", "1", "3"] } else { ["2", "3", "1"] }) } else { ps(["1", "3", "2"]) }; return mk(if pnp { Kind::Pnp } else { Kind::Npn }, t, if pnp { "PNP transistor" } else if npn { "NPN transistor" } else { "transistor, taken as NPN: check it" }); }
        if cnt >= 3 {
            let t = if has_f(&["G"]) && has_f(&["D"]) && has_f(&["S"]) { vec![fnn(&["G"]), fnn(&["D"]), fnn(&["S"])] } else if cnt >= 8 { ps(["4", "5", "1"]) } else if pw { ps(["1", "2", "3"]) } else { ps(["1", "3", "2"]) };
            let known = pch || has(nm, &["BSS138", "2N7002", "AO34", "AO44", "IRLZ", "IRF", "AOD4", "SI23", "BSC", "IRLML", "NMOS", "BSS123", "FDN", "DMN", "IRL", "STP", "AON"]); let mut p = mk(if pch { Kind::Pmos } else { Kind::Nmos }, t, if pch { "P-channel MOSFET" } else if known { "N-channel MOSFET" } else { "transistor, taken as N-channel MOSFET: check it" });
            if has(nm, &["BSS138", "2N7002", "BSS84", "BSS123"]) { p = with(p, &[("ron", if nm.contains("BSS84") { 6.0 } else { 1.5 }), ("vth", if nm.contains("BSS138") { 1.2 } else { 1.8 })]); } else if nm.contains("AOD4185") { p = with(p, &[("ron", 0.015), ("vth", 2.0)]); } else if has(nm, &["AO3401", "SI2301", "AO3400", "SI2302"]) { p = with(p, &[("ron", 0.05), ("vth", 0.9)]); } if pw { p.set("rth", 50.0); } return p;
        }
    }
    if pre == "BT" && cnt == 2 { return with(mk(Kind::Battery, vec![a, c], "battery holder"), &[("v", x.filter(|x| *x > 0.5 && *x < 60.0).unwrap_or(3.0))]); }
    if pre != "K" && (is(&["J", "P", "CN", "CON", "USB", "JST", "BT"]) || has(&lib, &["CONNECTOR", "PINHEADER", "PINSOCKET", "TERMINALBLOCK"])) { return mk(Kind::Connector, vec![], "connector: attach supplies and loads under Bench"); }
    mk(Kind::Unknown, vec![], if is(&["K", "RL"]) { "relay: no model yet" } else { "not recognised: pick a model, or leave it out" })
}
