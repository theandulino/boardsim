//! Circuit model and time-domain solver.
use crate::board::{load_kicad, p2, Board};
use crate::infer::guess;
use crate::ino::read_sketch;
use crate::mcu::{Dev, Mcu, Mode, PINS};
use crate::part::{eng, Kind, Net, Part};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;

/// Sparse LU with a fixed fill pattern (minimum degree order, no pivoting: all models put conductance on the diagonal)
#[derive(Default)]
struct Lu { n: usize, perm: Vec<usize>, inv: Vec<usize>, pos: Vec<u32>, val: Vec<f64>, up: Vec<Vec<usize>> }
const NONE: usize = usize::MAX;
impl Lu {
    fn build(&mut self, n: usize, gnd: Net, cliques: &[Vec<Net>]) {
        let mut a = vec![BTreeSet::new(); n]; for c in cliques { let v: Vec<usize> = c.iter().flatten().copied().filter(|x| Some(*x) != gnd).collect(); for i in &v { for j in &v { if i != j { a[*i].insert(*j); } } } }
        self.perm.clear(); self.inv = vec![NONE; n]; self.up.clear(); let mut done: Vec<bool> = (0..n).map(|i| Some(i) == gnd).collect();
        while let Some(k) = (0..n).filter(|i| !done[*i]).min_by_key(|i| a[*i].len()) { done[k] = true; self.inv[k] = self.perm.len(); self.perm.push(k); let nb: Vec<usize> = a[k].iter().copied().collect(); for i in &nb { a[*i].remove(&k); for j in &nb { if i != j { a[*i].insert(*j); } } } self.up.push(nb); }
        self.n = self.perm.len(); let inv = &self.inv; for u in &mut self.up { for i in u.iter_mut() { *i = inv[*i]; } u.sort(); }
        let m = self.n; self.pos = vec![u32::MAX; m * m]; let mut c = 0; for i in 0..m { self.pos[i * m + i] = c; c += 1; } for k in 0..m { for j in &self.up[k] { self.pos[k * m + j] = c; self.pos[j * m + k] = c + 1; c += 2; } } self.val = vec![0.0; c as usize];
    }
    #[inline] fn add(&mut self, r: Net, c: Net, g: f64) { let (Some(r), Some(c)) = (r, c) else { return }; let (r, c) = (self.inv[r], self.inv[c]); if r == NONE || c == NONE { return; } let p = self.pos[r * self.n + c]; if p != u32::MAX { self.val[p as usize] += g; } }
    fn solve(&mut self, rhs: &mut [f64]) -> bool {
        let n = self.n; for k in 0..n { let d = self.val[self.pos[k * n + k] as usize]; if d.abs() <= 1e-18 || !d.is_finite() { return false; } let u = &self.up[k]; for &i in u { let l = self.val[self.pos[i * n + k] as usize]; if l == 0.0 { continue; } let f = l / d; for &j in u { let v = self.val[self.pos[k * n + j] as usize]; self.val[self.pos[i * n + j] as usize] -= f * v; } rhs[i] -= f * rhs[k]; } }
        for k in (0..n).rev() { let mut s = rhs[k]; for &j in &self.up[k] { s -= self.val[self.pos[k * n + j] as usize] * rhs[j]; } rhs[k] = s / self.val[self.pos[k * n + k] as usize]; } true
    }
}
const VT: f64 = 0.02585;
#[derive(Clone, Copy)]
struct Jn { is: f64, nvt: f64 }
fn fit(vf: f64, at: f64, n: f64) -> Jn { let nvt = n * VT; Jn { is: at / ((vf / nvt).exp() - 1.0), nvt } }

struct Stamp<'a> { lu: &'a mut Lu, b: &'a mut [f64], v: &'a [f64], moving: bool }
impl Stamp<'_> {
    #[inline] fn u(&self, n: Net) -> f64 { n.map_or(0.0, |n| self.v[n]) }
    #[inline] fn g(&mut self, a: Net, c: Net, g: f64) { self.lu.add(a, a, g); self.lu.add(c, c, g); self.lu.add(a, c, -g); self.lu.add(c, a, -g); }
    /// i flows from a through the part to c
    #[inline] fn i(&mut self, a: Net, c: Net, i: f64) { if let Some(a) = a { self.b[a] -= i; } if let Some(c) = c { self.b[c] += i; } }
    fn vc(&mut self, a: Net, c: Net, p: Net, q: Net, g: f64) { self.lu.add(a, p, g); self.lu.add(a, q, -g); self.lu.add(c, p, -g); self.lu.add(c, q, g); }
    fn j(&mut self, a: Net, c: Net, d: Jn, last: &mut f64) {
        if a.is_none() || c.is_none() { return; } let mut x = self.u(a) - self.u(c); let vc = d.nvt * (d.nvt / (1.414 * d.is)).ln();
        if x > vc && (x - *last).abs() > 2.0 * d.nvt { let y = if *last > 0.0 { let q = (x - *last) / d.nvt; if q > -1.0 { *last + d.nvt * q.ln_1p() } else { vc } } else { d.nvt * (x / d.nvt).max(1.0).ln() }; if (y - x).abs() > 1e-4 { self.moving = true; } x = y; }
        *last = x; let lim = d.nvt * (200.0 / d.is).ln(); let (g, i) = if x > lim { (200.0 / d.nvt, 200.0 + 200.0 / d.nvt * (x - lim)) } else if x < -5.0 * d.nvt { (0.0, -d.is) } else { let e = d.is * (x / d.nvt).exp(); (e / d.nvt, e - d.is) }; let g = g + 1e-12; self.g(a, c, g); self.i(a, c, i - g * x);
    }
}
pub type PluginPart = Box<dyn FnMut(&str, &[f64], &mut [f64; 8], &[f64], f64)>;
pub struct Sim {
    pub board: Board, pub parts: Vec<Part>, pub v: Vec<f64>, pub inject: Vec<f64>, pub time: f64, pub dt: f64, pub gnd: Net, pub steps: u64, pub hard: u64, pub events: Vec<String>, pub mcus: Vec<Mcu>, pub code: BTreeMap<String, String>, pub plugin_part: Option<PluginPart>,
    lu: Lu, b: Vec<f64>, x: Vec<f64>, rhs: Vec<f64>, drv: Vec<Option<(usize, i32)>>, servo: Vec<Option<(usize, i32)>>, rng: u64,
}
impl Default for Sim { fn default() -> Self { Self::new() } }
fn split(l: &str) -> Vec<String> { let (mut o, mut w, mut q, mut any) = (vec![], String::new(), false, false); for c in l.chars() { if c == '"' { q = !q; any = true; } else if c.is_whitespace() && !q { if any { o.push(std::mem::take(&mut w)); any = false; } } else { w.push(c); any = true; } } if any { o.push(w); } o }
pub fn words(l: &str) -> Vec<String> { split(l) }
fn quote(s: &str) -> String { if s.is_empty() || s.contains([' ', '\t']) { format!("\"{s}\"") } else { s.into() } }
fn resist(p: &Part) -> f64 { if p.kind == Kind::Ldr { (p.g("r10") * (p.g("lux") / 10.0).powf(-0.7)).max(50.0) } else { (p.g("r25") * (p.g("beta") * (1.0 / (p.g("temp") + 273.15) - 1.0 / 298.15)).exp()).max(0.1) } }

impl Sim {
    pub fn new() -> Sim { Sim { board: Board::default(), parts: vec![], v: vec![], inject: vec![], time: 0.0, dt: 40e-6, gnd: None, steps: 0, hard: 0, events: vec![], mcus: vec![], code: BTreeMap::new(), plugin_part: None, lu: Lu::default(), b: vec![], x: vec![], rhs: vec![], drv: vec![], servo: vec![], rng: 88172645463325252 } }
    pub fn load(&mut self, path: &str) -> Result<(), String> { let b = load_kicad(path)?; self.parts.clear(); self.mcus.clear(); self.code.clear(); self.events.clear(); let mut seen: HashMap<String, u32> = HashMap::new(); for (i, f) in b.parts.iter().enumerate() { let base = if f.name.is_empty() { "?" } else { &f.name }; let k = seen.entry(base.into()).or_insert(0); *k += 1; let name = if *k > 1 { format!("{base}#{k}") } else { base.into() }; let mut p = guess(&name, f); p.fp = Some(i); self.parts.push(p); } self.board = b; self.rebuild(); self.reset(); Ok(()) }
    pub fn blank(&mut self, name: &str) { self.board = Board { name: name.into(), nets: vec!["GND".into()], layers: vec!["F.Cu".into(), "B.Cu".into()], hi: p2(60.0, 40.0), ..Default::default() }; self.parts.clear(); self.mcus.clear(); self.code.clear(); self.rebuild(); self.reset(); }
    pub fn find(&self, n: &str) -> Option<usize> { self.parts.iter().position(|p| p.name == n) }
    pub fn part(&mut self, n: &str) -> Option<&mut Part> { self.parts.iter_mut().find(|p| p.name == n) }
    pub fn volts(&self, n: Net) -> f64 { n.and_then(|n| self.v.get(n)).copied().unwrap_or(0.0) }
    pub fn net_volts(&self, n: &str) -> f64 { self.volts(self.board.net(n)) }
    pub fn mcu(&mut self, n: &str) -> Option<&mut Mcu> { self.mcus.iter_mut().find(|m| n.is_empty() || m.name == n) }
    pub fn add_bench(&mut self, k: Kind, name: &str, nets: &[Net]) -> usize { let mut n = name.to_string(); let mut i = 2; while self.find(&n).is_some() { n = format!("{name}{i}"); i += 1; } let mut p = Part::new(&n, k); p.note = "bench part".into(); for (d, s) in p.t.iter_mut().zip(nets) { *d = *s; } self.parts.push(p); self.rebuild(); self.parts.len() - 1 }
    pub fn remove_bench(&mut self, n: &str) -> bool { let l = self.parts.len(); self.parts.retain(|p| p.fp.is_some() || p.name != n); self.rebuild(); self.parts.len() < l }
    pub fn upload(&mut self, n: &str, src: &str) -> Result<(), String> { let m = self.mcu(n).ok_or(format!("No microcontroller called '{n}' on this board."))?; m.compile(src)?; let name = m.name.clone(); self.code.insert(name, src.into()); Ok(()) }

    /// Call after any change of parts, kinds or nets.
    pub fn rebuild(&mut self) {
        let n = self.board.nets.len(); for p in &mut self.parts { for t in &mut p.t { if t.is_some_and(|t| t >= n) { *t = None; } } } let mut cnt = vec![0; n]; for p in self.board.parts.iter().flat_map(|f| &f.pads) { if let Some(k) = p.net { cnt[k] += 1; } } for t in self.parts.iter().flat_map(|p| p.t.iter().flatten()) { cnt[*t] += 1; }
        let is_gnd = |s: &str| { let u = s.to_uppercase(); let u = u.rsplit('/').next().unwrap_or(""); u.starts_with("GND") || matches!(u, "VSS" | "0V" | "GROUND" | "0" | "MASSE") }; let best = |f: &dyn Fn(usize) -> bool| (0..n).rev().filter(|i| f(*i)).max_by_key(|i| cnt[*i]);
        self.gnd = best(&|i| is_gnd(&self.board.nets[i])).or_else(|| self.parts.iter().find(|p| p.kind == Kind::Battery).and_then(|p| p.t[1])).or_else(|| best(&|_| true)); self.v.resize(n, 0.0); self.inject = vec![0.0; n]; self.b = vec![0.0; n];
        let parts = &self.parts; self.mcus.retain(|m| parts.iter().any(|p| p.name == m.name && p.kind == Kind::Mcu));
        for i in 0..self.parts.len() { if self.parts[i].kind != Kind::Mcu { continue; } let name = self.parts[i].name.clone(); if !self.mcus.iter().any(|m| m.name == name) { let mut m = Mcu::new(&name); m.hw.borrow_mut().bits = self.parts[i].g("bits") as u32; if let Some(c) = self.code.get(&name) { let _ = m.compile(c); } self.mcus.push(m); } if let Some(m) = self.mcus.iter_mut().find(|m| m.name == name) { m.part = i; } }
        let mut cl: Vec<Vec<Net>> = vec![]; for p in &self.parts { cl.push(p.t.clone()); if p.kind == Kind::Mcu { for g in p.gpio.values() { cl.push(vec![Some(*g), p.t[0], p.t[1]]); } } if let (true, Some(f)) = (p.shorted, p.fp) { cl.push(self.board.parts[f].pads.iter().map(|d| d.net).collect()); } } self.lu.build(n, self.gnd, &cl); self.rhs = vec![0.0; self.lu.n];
        // which microcontroller pin drives a half bridge or a servo
        let reach = |net: Net, max: f64| -> Vec<usize> { let Some(net) = net else { return vec![] }; let mut v = vec![net]; for r in self.parts.iter().filter(|r| r.kind == Kind::Resistor && !r.removed && r.g("r") < max) { for (a, b) in [(0, 1), (1, 0)] { if r.t[a] == Some(net) && r.t[b] != self.gnd { v.extend(r.t[b]); } } } v };
        let find = |v: Vec<usize>| self.mcus.iter().enumerate().find_map(|(k, m)| self.parts[m.part].gpio.iter().find(|g| v.contains(g.1)).map(|g| (k, *g.0)));
        self.drv = self.parts.iter().map(|p| if p.kind == Kind::HalfBridge { find(reach(p.t[3], 50e3)) } else { None }).collect(); self.servo = self.parts.iter().map(|p| if p.kind == Kind::Servo { find(p.t[1].into_iter().collect()) } else { None }).collect();
        for m in &self.mcus { let me = &self.parts[m.part]; let pins = |v: Vec<usize>| -> Vec<i32> { me.gpio.iter().filter(|g| v.contains(g.1)).map(|g| *g.0).collect() }; let direct = |net: usize| self.parts.iter().any(|s| !s.removed && ((s.kind == Kind::Remote && s.t[1] == Some(net)) || (s.kind == Kind::Signal && s.t[0] == Some(net)) || (s.kind == Kind::Sonar && s.t[2] == Some(net))));
            let devs = self.parts.iter().enumerate().filter(|(_, p)| !p.removed).filter_map(|(i, p)| { let (a, c) = match p.kind { Kind::Oled | Kind::Lcd | Kind::Bme280 => (pins(p.t[2].into_iter().collect()), pins(p.t[3].into_iter().collect())), Kind::Dht | Kind::Ds18b20 | Kind::NeoPixel => (pins(reach(p.t[1], 2000.0)), vec![]), _ => return None }; let next = (p.kind == Kind::NeoPixel).then(|| p.t[3].and_then(|n| self.parts.iter().position(|z| z.kind == Kind::NeoPixel && z.t[1] == Some(n)))).flatten(); Some(Dev { kind: p.kind, part: i, volts: 0.0, a, c, p: p.p.clone(), next }) }).collect();
            let mut h = m.hw.borrow_mut(); h.devs = devs; h.name = me.value.clone() + &me.lib; h.volts.fill(f64::NAN); for q in &mut h.pins { q.direct = false; } for (g, net) in &me.gpio { if let Some(q) = h.pins.get_mut(*g as usize) { q.direct = direct(*net); } } }
    }
    /// Power-on reset: all capacitors empty.
    pub fn reset(&mut self) { self.v.fill(0.0); self.time = 0.0; self.steps = 0; self.hard = 0; self.events.clear(); for p in &mut self.parts { p.clear_state(); } for m in &mut self.mcus { m.reset(true); } }

    fn rand(&mut self) -> f64 { let mut x = self.rng; x ^= x << 13; x ^= x >> 7; x ^= x << 17; self.rng = x; (x >> 12) as f64 / (1u64 << 52) as f64 }
    fn edge(&mut self, net: usize, at: f64, lv: bool) { for m in &mut self.mcus { let pins: Vec<i32> = self.parts[m.part].gpio.iter().filter(|g| *g.1 == net && (*g.0 as usize) < PINS).map(|g| *g.0).collect(); for g in pins { m.edge(g, at, lv); } } }
    /// Sources with exact edge times: edges go straight to interrupt pins.
    fn stimulus(&mut self) {
        let end = self.time + self.dt;
        for i in 0..self.parts.len() {
            let p = &self.parts[i]; if p.removed { continue; }
            match p.kind {
                Kind::Sonar => { let Some(net) = p.t[2] else { continue }; let trig = self.volts(p.t[1]) - self.volts(p.t[3]) > 1.5; let on = self.volts(p.t[0]) - self.volts(p.t[3]) > 3.0; let t = self.time; let p = &mut self.parts[i]; if p.s[1] > 0.5 && !trig && p.s[0] <= 0.0 && on { p.s[0] = t + 450e-6; p.s[2] = p.s[0] + p.g("cm") * 58.3e-6; } p.s[1] = trig as u8 as f64; if p.s[0] > 0.0 && !p.latched && p.s[0] < end { p.latched = true; let at = p.s[0]; self.edge(net, at, true); } let p = &mut self.parts[i]; if p.latched && p.s[2] < end { p.latched = false; p.s[0] = 0.0; let at = p.s[2]; self.edge(net, at, false); } }
                Kind::Signal => { let Some(net) = p.t[0] else { continue }; let per = 1.0 / p.g("freq").max(0.01); let w = (if p.g("pulse") > 0.0 { p.g("pulse") * 1e-6 } else { p.g("duty") * per }).min(per * 0.999); if !p.on("on") { let p = &mut self.parts[i]; p.latched = false; p.s[0] = 0.0; continue; } let t = self.time; let q = &mut self.parts[i]; q.s[0] = q.s[0].max(t); for _ in 0..1000 { let q = &mut self.parts[i]; if q.s[0] >= end { break; } let at = q.s[0]; q.latched = !q.latched; let l = q.latched; q.s[0] += if l { w } else { per - w }; self.edge(net, at, l); } }
                Kind::Remote => {
                    let Some(net) = p.t[1] else { continue }; if self.volts(p.t[0]) - self.volts(p.t[2]) <= 1.8 { let p = &mut self.parts[i]; p.latched = false; p.s[0] = end; p.s[1] = 0.0; continue; } let t = self.time; let q = &mut self.parts[i]; q.s[0] = q.s[0].max(t);
                    for _ in 0..1000 { let r = self.rand(); let q = &mut self.parts[i]; if q.s[0] >= end { break; } let (key, k, at, was) = ((q.g("key") + 0.5) as i32, q.s[1] as u32, q.s[0], q.latched);
                        if key == 0 && k == 0 { if !q.on("noise") { q.s[0] = end; if was { q.latched = false; self.edge(net, at, false); } break; } q.latched = !was; q.s[0] += (60.0 + r * 1500.0) * 1e-6; self.edge(net, at, !was); continue; }
                        // frame: 24 bits (high/low 3:1 or 1:3) and a 1:31 pause
                        let code = q.g(if key == 2 { "codeb" } else { "codea" }) as u32; let (bit, hi) = (k / 2, k % 2 == 0); let one = bit < 24 && code >> (23 - bit) & 1 == 1; let len = if bit == 24 { if hi { 1.0 } else { 31.0 } } else if hi == one { 3.0 } else { 1.0 }; q.s[0] += len * q.g("te") * 1e-6 * (1.0 + 0.04 * (r - 0.5)); q.s[1] = ((k + 1) % 50) as f64; q.latched = hi; if hi && was { self.edge(net, at, false); } self.edge(net, at, hi); }
                }
                _ => {}
            }
        }
    }
    pub fn step(&mut self) {
        let (dt, time) = (self.dt, self.time); let v = |n: Net, vv: &[f64]| n.map_or(0.0, |n| vv[n]);
        for m in &mut self.mcus { let p = &self.parts[m.part]; let g = v(p.t[1], &self.v); let vd = v(p.t[0], &self.v) - g; let on = !p.removed && !p.shorted && vd > p.g("vmin") && (p.t[2].is_none() || v(p.t[2], &self.v) - g > 0.6 * vd); { let mut h = m.hw.borrow_mut(); let h = &mut *h; h.vdd = vd; h.dt = dt; h.adc = p.g("adc"); h.bits = p.g("bits") as u32; for (k, n) in &p.gpio { if let Some(x) = h.volts.get_mut(*k as usize) { *x = self.v[*n] - g; } } for d in &mut h.devs { let q = &self.parts[d.part]; let lo = if matches!(d.kind, Kind::Oled | Kind::Lcd | Kind::Bme280) { q.t[1] } else { q.t[2] }; d.volts = v(q.t[0], &self.v) - v(lo, &self.v); d.p.copy_from_slice(&q.p); } } m.power(on, time); }
        self.stimulus(); for m in &mut self.mcus { m.run(time, time + dt); let s = std::mem::take(&mut m.hw.borrow_mut().shown); for (i, px) in s { if let Some(p) = self.parts.get_mut(i) { p.px = px; } } }
        // slow controllers of regulators and bridges, based on the last solution
        for (ix, p) in self.parts.iter_mut().enumerate() {
            if p.removed { continue; } let vv = &self.v;
            match p.kind {
                Kind::Ldo if p.t[0].is_some() && p.t[1].is_some() => { let g = v(p.t[2], vv); let (vi, vo) = (v(p.t[0], vv) - g, v(p.t[1], vv) - g); let en = (p.t[3].is_none() || v(p.t[3], vv) - g > 1.0) && vi > 1.5 && p.temp < 165.0; p.s[2] = if en { (p.s[2] + dt / 1e-3).min(1.0) } else { 0.0 }; p.s[0] = if en { (p.g("vout") * p.s[2]).min(vi - p.g("drop")).min(vo + p.g("ilim") / 20.0).max(0.0) } else { 0.0 }; p.v = vo; p.s[1] = if en { p.i.max(0.0) + 1e-4 } else { 0.0 }; }
                Kind::Buck if p.t[0].is_some() && p.t[1].is_some() => { let g = v(p.t[3], vv); let (vi, vo) = (v(p.t[0], vv) - g, v(p.t[1], vv) - g); let vf = if p.t[2].is_none() { p.g("vref") } else { v(p.t[2], vv) - g }; let en = (p.t[4].is_none() || v(p.t[4], vv) - g > 1.1) && vi > p.g("vmin") && p.temp < 165.0; p.s[2] = if en { (p.s[2] + dt / 4e-3).min(1.0) } else { 0.0 }; let rf = p.g("vref") * p.s[2]; if en { let k = (p.s[0] / vf.max(0.1)).clamp(1.0, 20.0); p.s[0] = (p.s[0] + (rf - vf) * k * dt / 4e-4).max(0.0).min(vi * 0.98).min(vo + p.g("ilim") / 20.0); } else { p.s[0] = 0.0; } p.s[1] = if en { (p.i * vo).max(0.0) / (p.g("eff") * vi.max(1.0)) + 1e-4 } else { 0.0 }; }
                Kind::HalfBridge if p.t[0].is_some() => { let g = v(p.t[2], vv); let (vs, inh, was) = (v(p.t[0], vv) - g, v(p.t[4], vv) - g, p.s[1] > 0.5); let en = inh > if was { 1.3 } else { 1.6 } && vs > p.g("uv") + if was { 0.0 } else { 0.3 } && p.temp < 175.0; if inh < 1.0 { p.latched = false; } if p.i.abs() > p.g("ilim") * 1.3 { p.latched = true; } p.s[1] = (en && !p.latched) as u8 as f64; let mut d = (v(p.t[3], vv) - g > 1.45) as u8 as f64; if let Some((m, g)) = self.drv[ix] { let m = &self.mcus[m]; let q = &m.hw.borrow().pins[g as usize]; if m.running && q.pwm && q.mode == Mode::Out { d = q.duty; } } p.s[0] = d; p.s[2] = if p.latched { 5e-3 } else if p.s[1] > 0.5 { d * (p.g("ios") + p.i.max(0.0) / p.g("ratio")) } else { 0.0 }; }
                _ => {}
            }
        }
        self.x.clone_from(&self.v); let mut x = std::mem::take(&mut self.x); let mut rhs = std::mem::take(&mut self.rhs); let mut conv = false;
        for it in 0..60 {
            self.lu.val.fill(0.0); self.b.fill(0.0); let moving = self.stamp(&x); for (r, k) in rhs.iter_mut().zip(&self.lu.perm) { *r = self.b[*k]; } if !self.lu.solve(&mut rhs) { break; } let mut err = 0.0f64;
            for (r, k) in rhs.iter().zip(&self.lu.perm) { if !r.is_finite() { err = 1e9; continue; } let mut d = r - x[*k]; if it > 25 { d *= 0.5; } err = err.max(d.abs() / (1e-4 + 1e-4 * r.abs())); x[*k] += d; } if let Some(g) = self.gnd { x[g] = 0.0; } if err < 1.0 && !moving && it > 0 { conv = true; break; }
        }
        if !conv { self.hard += 1; } self.v.clone_from(&x); self.x = x; self.rhs = rhs; self.finish(); self.time += dt; self.steps += 1; self.inject.fill(0.0);
    }
    pub fn run(&mut self, s: f64) { let e = self.time + s; while self.time < e - 1e-12 { self.step(); } }

    fn stamp(&mut self, x: &[f64]) -> bool {
        let (h, time, gnd) = (self.dt, self.time, self.gnd); let mut s = Stamp { lu: &mut self.lu, b: &mut self.b, v: x, moving: false }; let old = |n: Net| n.map_or(0.0, |n| self.v[n]);
        for n in 0..self.inject.len() { s.lu.add(Some(n), Some(n), 1e-9); s.b[n] += self.inject[n]; }
        for (ix, p) in self.parts.iter_mut().enumerate() {
            if let (true, Some(f)) = (p.shorted, p.fp) { let mut it = self.board.parts[f].pads.iter().filter(|d| d.net.is_some()); if let Some(a) = it.next() { for d in it { if d.net != a.net { s.g(a.net, d.net, 1e3); } } } continue; }
            if p.removed || p.t.len() < 2 { continue; } let (t0, t1) = (p.t[0], p.t[1]); let t2 = p.t.get(2).copied().flatten(); let both = t0.is_some() && t1.is_some(); let low = t2.or(gnd);
            match p.kind {
                Kind::Resistor | Kind::Link if both => s.g(t0, t1, 1.0 / p.g("r").max(1e-4)), Kind::Fuse if both && !p.blown => s.g(t0, t1, 1.0 / p.g("r").max(1e-4)), Kind::Switch if both && p.on("on") => s.g(t0, t1, 100.0),
                Kind::Capacitor if both => { let g = p.g("c") / h; s.g(t0, t1, g); s.i(t0, t1, -g * p.s[0]); } Kind::Inductor if both => { let k = p.g("l") / h; let g = 1.0 / (p.g("r") + k); s.g(t0, t1, g); s.i(t0, t1, g * k * p.s[0]); }
                Kind::Diode => s.j(t0, t1, fit(p.g("vf"), 1.0, 1.3), &mut p.j[0]), Kind::Led => s.j(t0, t1, fit(p.g("vf"), 0.01, 2.0), &mut p.j[0]),
                Kind::Zener => { s.j(t0, t1, fit(p.g("vf"), 1.0, 1.3), &mut p.j[0]); if both { let vz = p.g("vz"); let mut q = s.u(t1) - s.u(t0) - vz; let d = fit(0.5, 0.005, 2.0); if q > 0.5 && (q - p.j[1]).abs() > 0.1 { let y = if p.j[1] > 0.0 { p.j[1] + 0.05 * ((q - p.j[1]) / 0.05).max(0.0).ln_1p() } else { 0.5 }; if (q - y).abs() > 1e-4 { s.moving = true; } q = y; } p.j[1] = q; let xs = q + 0.5; let lim = d.nvt * (100.0 / d.is).ln(); let (g, i) = if xs > lim { (100.0 / d.nvt, 100.0 + 100.0 / d.nvt * (xs - lim)) } else if xs < -0.5 { (0.0, 0.0) } else { let i = d.is * (xs / d.nvt).exp(); (i / d.nvt, i) }; s.g(t1, t0, g + 1e-12); s.i(t1, t0, i - g * (q + vz)); } }
                Kind::Nmos | Kind::Pmos if both && t2.is_some() => { let sg = if p.kind == Kind::Nmos { 1.0 } else { -1.0 }; let (mut d, mut sr) = (t1, t2); if sg * (s.u(d) - s.u(sr)) < 0.0 { std::mem::swap(&mut d, &mut sr); } let (mut vgs, vds, vth) = (sg * (s.u(t0) - s.u(sr)), sg * (s.u(d) - s.u(sr)), p.g("vth")); let k = 1.0 / (p.g("ron") * (10.0 - vth).max(1.0)); if (vgs - p.j[2]).abs() > 1.0 { vgs = p.j[2] + (vgs - p.j[2]).signum(); s.moving = true; } p.j[2] = vgs; let vo = vgs - vth; let (id, gm, gd) = if vo <= 0.0 { (0.0, 0.0, 0.0) } else if vds < vo { (k * (vo * vds - vds * vds / 2.0), k * vds, k * (vo - vds)) } else { (k / 2.0 * vo * vo, k * vo, 0.0) }; let gd = gd + 1e-9; s.g(d, sr, gd); s.vc(d, sr, t0, sr, gm); s.i(d, sr, sg * (id - gm * vgs - gd * vds)); let (a, c) = if sg > 0.0 { (t2, t1) } else { (t1, t2) }; s.j(a, c, fit(0.8, 1.0, 1.2), &mut p.j[0]); }
                Kind::Npn | Kind::Pnp if both && t2.is_some() => { let sg = if p.kind == Kind::Npn { 1.0 } else { -1.0 }; let d = fit(0.65, 0.001, 1.0); let mut mv = false; let mut lim = |x: f64, last: &mut f64| { let mut x = x; if x > 0.6 && (x - *last).abs() > 2.0 * VT { let y = if *last > 0.0 { *last + VT * ((x - *last) / VT).max(-0.9).ln_1p() } else { 0.6 }; if (y - x).abs() > 1e-4 { mv = true; } x = y; } *last = x; x.min(1.0) }; let (be, bc) = (lim(sg * (s.u(t0) - s.u(t2)), &mut p.j[0]), lim(sg * (s.u(t0) - s.u(t1)), &mut p.j[1])); s.moving |= mv; let (bf, br) = (p.g("hfe"), 4.0); let e = |x: f64| if x < -1.0 { 0.0 } else { d.is * (x / VT).exp() }; let (ef, er) = (e(be), e(bc)); let (gf, gr) = (ef / VT + 1e-12, er / VT + 1e-12); s.g(t0, t2, gf / bf); s.i(t0, t2, sg * ((ef - d.is) / bf - gf / bf * be)); s.g(t0, t1, gr / br); s.i(t0, t1, sg * ((er - d.is) / br - gr / br * bc)); s.vc(t1, t2, t0, t2, gf); s.vc(t1, t2, t0, t1, -gr); s.i(t1, t2, sg * (ef - er - gf * be + gr * bc)); }
                Kind::Battery if both && p.on("on") => { let g = 1.0 / p.g("r").max(1e-3); s.g(t0, t1, g); s.i(t0, t1, -g * p.g("v")); } Kind::Load if both => { let i = p.g("amp"); if s.u(t0) - s.u(t1) > 0.5 { s.i(t0, t1, i); } else { s.g(t0, t1, i / 0.5 + 1e-9); } }
                Kind::Motor if both => { let k = p.g("l") / h; let g = 1.0 / (p.g("r") + k); s.g(t0, t1, g); s.i(t0, t1, g * (k * p.s[1] - p.g("ke") * p.s[0])); }
                Kind::Ldo if both => { if p.s[0] > 0.0 && p.v <= p.s[0] + 1e-6 { s.g(t1, t2, 20.0); s.i(t1, t2, -20.0 * p.s[0]); } s.i(t0, t2, p.s[1]); } Kind::Buck if both => { let g = p.t[3]; if p.s[0] > 0.0 { s.g(t1, g, 20.0); s.i(t1, g, -20.0 * p.s[0]); } s.i(t0, g, p.s[1]); }
                Kind::HalfBridge if both && t2.is_some() => { if p.s[1] > 0.5 { let (d, g) = (p.s[0], 1.0 / p.g("ron").max(1e-4)); for (from, w) in [(t0, d), (t2, 1.0 - d)] { for (c, k) in [(t0, d), (t2, 1.0 - d), (t1, -1.0)] { s.lu.add(from, c, w * g * k); s.lu.add(t1, c, -w * g * k); } } } else { s.j(t1, t0, fit(0.8, 1.0, 1.2), &mut p.j[0]); s.j(t2, t1, fit(0.8, 1.0, 1.2), &mut p.j[1]); } if p.t[5].is_some() && p.s[2] > 0.0 { if s.u(t0) - s.u(p.t[5]) > 0.5 { s.i(t0, p.t[5], p.s[2]); } else { s.g(t0, p.t[5], 1e-3); } } }
                Kind::OpAmp => for k in 0..4 { let o = if k > 0 { 5 + (k - 1) * 3 } else { 0 }; let (pp, m, out) = (p.t[o], p.t[o + 1], p.t[o + 2]); if out.is_none() || p.t[3].is_none() { continue; } let (hi, lo) = (s.u(p.t[3]) - p.g("swing"), s.u(p.t[4]) + p.g("swing")); if hi < lo + 0.5 { continue; } let kk = std::f64::consts::TAU * p.g("gbw") * h; let o0 = p.j[k].clamp(lo, hi); let want = o0 + kk * (s.u(pp) - s.u(m)); let go = 0.02; s.lu.add(out, out, go); let b = &mut s.b[out.unwrap()]; if want > hi { *b += go * hi; } else if want < lo { *b += go * lo; } else { *b += go * o0; s.lu.add(out, pp, -go * kk); s.lu.add(out, m, go * kk); } },
                Kind::Mcu => { let Some(m) = self.mcus.iter().find(|m| m.part == ix) else { continue }; if t0.is_none() { continue; } let vd = old(t0) - old(t1); if vd > 0.5 { s.i(t0, t1, p.g("ma") * 1e-3 * (vd / 2.5).min(1.0)); } if !m.running { continue; } let hw = m.hw.borrow(); let g0 = t1.or(gnd); for (g, n) in &p.gpio { let Some(q) = hw.pins.get(*g as usize) else { continue }; let n = Some(*n); match q.mode { Mode::Out => s.g(n, if hw.level(*g, time + h) { t0 } else { g0 }, 0.03), Mode::Up => s.g(n, t0, 1.0 / 45e3), Mode::Down => s.g(n, g0, 1.0 / 45e3), Mode::In => {} } } }
                Kind::Signal if both => { s.g(t0, t1, 0.01); if p.latched { s.i(t0, t1, -0.01 * p.g("amp")); } } Kind::Remote if both => { if old(t0) - old(t2) > 1.8 { s.i(t0, t2, 3.5e-3); } s.g(t1, if p.latched { t0 } else { low }, 1e-3); }
                Kind::Oled | Kind::Lcd | Kind::Bme280 if t0.is_some() && old(t0) - old(t1) > 2.0 => { s.i(t0, t1, match p.kind { Kind::Bme280 => 1e-4, Kind::Lcd => 22e-3, _ => 12e-3 }); for k in [t2, p.t[3]] { if k.is_some() { s.g(t0, k, 1e-4); } } } Kind::Dht | Kind::Ds18b20 if t0.is_some() => { if old(t0) - old(t2) > 2.0 { s.i(t0, t2, 1e-3); } if t1.is_some() { s.g(t0, t1, 1e-4); } }
                Kind::Sonar if t0.is_some() => { let g = p.t[3]; let on = old(t0) - old(g) > 3.0; if on { s.i(t0, g, 8e-3); } if t1.is_some() { s.g(t1, g, 1e-5); } if t2.is_some() { s.g(t2, if on && p.latched { t0 } else { g }, 5e-3); } } Kind::Pot => { let (r, q) = (p.g("r"), p.g("pos")); s.g(t0, t1, 1.0 / (r * (1.0 - q)).max(1.0)); s.g(t1, t2, 1.0 / (r * q).max(1.0)); } Kind::Ldr | Kind::Ntc => s.g(t0, t1, 1.0 / resist(p)),
                Kind::Pir | Kind::Analog if both => { let vc = old(t0) - old(t2); let o = if p.kind == Kind::Pir { if p.on("on") && vc > 2.5 { vc.min(3.3) } else { 0.0 } } else { vc * p.g("value") }; s.g(t1, t2, 5e-3); s.i(t1, t2, -5e-3 * o); } Kind::Servo if t0.is_some() => { if old(t0) - old(t2) > 3.0 { s.i(t0, t2, if p.s[1] > 0.5 { p.g("ma") * 1e-3 } else { 6e-3 }); } if t1.is_some() { s.g(t1, t2, 1e-5); } } Kind::Buzzer => s.g(t0, t1, 1.0 / p.g("r").max(1.0)),
                Kind::NeoPixel if t0.is_some() && old(t0) - old(t2) > 2.5 => { s.i(t0, t2, 1e-3 * p.g("count") + p.px.iter().map(|c| *c as f64 / 255.0 * 0.018).sum::<f64>()); if t1.is_some() { s.g(t1, t2, 1e-6); } }
                Kind::Plugin => { let Some(f) = &mut self.plugin_part else { continue }; let n = p.t.len().min(8); let mut u = [0.0; 8]; for k in 0..n { u[k] = s.u(p.t[k]); } let mut i0 = [0.0; 8]; f(&p.name, &u[..n], &mut i0, &p.p, h); p.i = i0[0]; for k in 0..n { if let (Some(t), true) = (p.t[k], i0[k].is_finite()) { s.b[t] -= i0[k]; } } for j in 0..n { if p.t[j].is_none() { continue; } let keep = u[j]; u[j] += 1e-3; let mut i1 = [0.0; 8]; f(&p.name, &u[..n], &mut i1, &p.p, h); u[j] = keep; for k in 0..n { let g = (i1[k] - i0[k]) * 1e3; if let (Some(t), true) = (p.t[k], g.is_finite()) { s.lu.add(p.t[k], p.t[j], g); s.b[t] += g * keep; } } } }
                _ => {}
            }
        }
        s.moving
    }
    fn finish(&mut self) {
        let dt = self.dt; let vv = &self.v; let v = |n: Net| n.map_or(0.0, |n| vv[n]);
        for (ix, p) in self.parts.iter_mut().enumerate() {
            let mut w = 0.0; if p.removed || p.t.len() < 2 { if p.kind != Kind::Ldo { p.v = 0.0; } p.i = 0.0; p.watts = 0.0; p.temp += (25.0 - p.temp) * dt / 5.0; if p.kind == Kind::Capacitor { p.s[0] = 0.0; } continue; } let (t0, t1, t2) = (p.t[0], p.t[1], p.t.get(2).copied().flatten()); let x = v(t0) - v(t1); let both = t0.is_some() && t1.is_some(); let ex = |x: f64, d: Jn| d.is * ((x / d.nvt).min(60.0).exp() - 1.0);
            match p.kind {
                Kind::Resistor | Kind::Link => { p.v = x; p.i = x / p.g("r").max(1e-4); w = x * p.i; } Kind::Fuse => { p.v = x; p.i = if p.blown { 0.0 } else { x / p.g("r").max(1e-4) }; let a = p.g("amp"); p.heat = (p.heat + (p.i * p.i - 1.8 * a * a) * dt).max(0.0); if !p.blown && p.heat > 0.35 * a * a { p.blown = true; self.events.push(format!("{}: fuse blown at {}", p.name, eng(p.i, "A"))); } w = x * p.i; } Kind::Switch => { p.v = x; p.i = if p.on("on") { x * 100.0 } else { 0.0 }; }
                Kind::Capacitor => { p.i = (x - p.s[0]) * p.g("c") / dt; p.s[0] = x; p.v = x; } Kind::Inductor => { let k = p.g("l") / dt; p.i = (x + k * p.s[0]) / (p.g("r") + k); p.s[0] = p.i; p.v = x; w = p.i * p.i * p.g("r"); } Kind::Diode | Kind::Led => { let d = if p.kind == Kind::Led { fit(p.g("vf"), 0.01, 2.0) } else { fit(p.g("vf"), 1.0, 1.3) }; p.v = x; p.i = if both { ex(x, d) } else { 0.0 }; w = x * p.i; }
                Kind::Zener => { let z = fit(0.5, 0.005, 2.0); p.v = x; p.i = if both { ex(x, fit(p.g("vf"), 1.0, 1.3)) - z.is * ((-x - p.g("vz") + 0.5) / z.nvt).min(60.0).exp() } else { 0.0 }; w = x * p.i; }
                Kind::Nmos | Kind::Pmos if both && t2.is_some() => { let s = if p.kind == Kind::Nmos { 1.0 } else { -1.0 }; let (mut d, mut sr, mut sgn) = (v(t1), v(t2), 1.0); if s * (d - sr) < 0.0 { std::mem::swap(&mut d, &mut sr); sgn = -1.0; } let (vo, vds) = (s * (v(t0) - sr) - p.g("vth"), s * (d - sr)); let k = 1.0 / (p.g("ron") * (10.0 - p.g("vth")).max(1.0)); let mut id = if vo <= 0.0 { 0.0 } else if vds < vo { k * (vo * vds - vds * vds / 2.0) } else { k / 2.0 * vo * vo }; if sgn < 0.0 { id += ex(vds, fit(0.8, 1.0, 1.2)); } p.v = v(t1) - v(t2); p.i = s * sgn * id; w = (p.v * id).abs(); }
                Kind::Npn | Kind::Pnp if both && t2.is_some() => { let s = if p.kind == Kind::Npn { 1.0 } else { -1.0 }; let d = fit(0.65, 0.001, 1.0); let e = |x: f64| d.is * (x / VT).min(40.0).exp(); let be = s * (v(t0) - v(t2)); let (ef, er) = (e(be), e(s * (v(t0) - v(t1)))); p.v = v(t1) - v(t2); p.i = s * (ef - er - er / 4.0); w = (p.v * p.i).abs() + (be * ef / p.g("hfe")).abs(); }
                Kind::Battery => { p.v = x; p.i = if p.on("on") { (p.g("v") - x) / p.g("r").max(1e-3) } else { 0.0 }; } Kind::Load => { p.v = x; p.i = if x > 0.5 { p.g("amp") } else { x * p.g("amp") / 0.5 }; }
                Kind::Motor => { let k = p.g("l") / dt; p.i = (x + k * p.s[1] - p.g("ke") * p.s[0]) / (p.g("r") + k); p.s[1] = p.i; p.v = x; let (tq, ld) = (p.g("ke") * p.i, p.g("load")); let om = p.s[0]; p.s[0] = if p.on("jam") || (om.abs() < 0.5 && tq.abs() <= ld) { 0.0 } else { let sg = if om.abs() < 0.5 { tq.signum() } else { om.signum() }; let n = om + (tq - ld * sg) * dt / p.g("jr").max(1e-9); if om * n < 0.0 { 0.0 } else { n } }; p.s[2] += p.s[0] * dt; w = p.i * p.i * p.g("r"); }
                Kind::Ldo => { let (vo, vi) = (v(t1) - v(t2), v(t0) - v(t2)); p.i = if p.s[0] > 0.0 && p.v <= p.s[0] + 1e-6 { (20.0 * (p.s[0] - vo)).max(0.0) } else { 0.0 }; p.v = vo; w = ((vi - vo) * p.i).max(0.0); } Kind::Buck => { let vo = v(t1) - v(p.t[3]); p.i = if p.s[0] > 0.0 { 20.0 * (p.s[0] - vo) } else { 0.0 }; p.v = vo; w = (p.i * vo * (1.0 / p.g("eff") - 1.0)).max(0.0); }
                Kind::HalfBridge => { let g = v(t2); let (vs, vo) = (v(t0) - g, v(t1) - g); p.v = vo; if p.s[1] > 0.5 { let r = p.g("ron").max(1e-4); p.i = (p.s[0] * vs - vo) / r; w = p.i * p.i * r; if p.s[0] > 0.001 && p.s[0] < 0.999 { w += p.i.abs() * vs * 0.012; } } else { p.i = 0.0; } } Kind::Mcu => { p.v = x; p.i = if x > 0.5 { p.g("ma") * 1e-3 * (x / 2.5).min(1.0) } else { 0.0 }; w = p.v * p.i; }
                Kind::Servo => { p.v = v(t0) - v(t2); let us = self.servo[ix].map_or(0.0, |(m, g)| { let m = &self.mcus[m]; let q = &m.hw.borrow().pins[g as usize]; if m.running && q.pwm && q.freq > 30.0 && q.freq < 400.0 { q.duty / q.freq * 1e6 } else { 0.0 } }); p.s[1] = 0.0; if us > 300.0 && p.v > 3.0 { let d = ((us - 544.0) / 1856.0 * 180.0).clamp(0.0, 180.0) - p.s[0]; if d.abs() > 0.5 { p.s[1] = 1.0; } p.s[0] += d.clamp(-400.0 * dt, 400.0 * dt); } p.i = if p.v > 3.0 { if p.s[1] > 0.5 { p.g("ma") * 1e-3 } else { 6e-3 } } else { 0.0 }; }
                Kind::Pot => { p.v = v(t1) - v(t2); p.i = (v(t0) - v(t2)) / p.g("r"); } Kind::Ldr | Kind::Ntc => { p.v = x; p.i = x / resist(p); } Kind::Buzzer => { p.v = x; p.i = x / p.g("r").max(1.0); p.s[0] += (x * x - p.s[0]) * (dt / 0.02).min(1.0); } Kind::Oled | Kind::Lcd | Kind::Bme280 => { p.v = x; if x < 2.0 { p.px.clear(); } } Kind::NeoPixel => { p.v = v(t0) - v(t2); if p.v < 2.5 { p.px.clear(); } }
                Kind::Sonar | Kind::Dht | Kind::Ds18b20 | Kind::Pir | Kind::Analog => p.v = v(t0) - v(p.t.last().copied().flatten()), Kind::OpAmp => { for k in 0..4 { let o = if k > 0 { 7 + (k - 1) * 3 } else { 2 }; if p.t[o].is_some() { p.j[k] = v(p.t[o]); } } p.v = v(t2); } Kind::Plugin | Kind::Signal | Kind::Remote => p.v = x, _ => {}
            }
            p.watts = w; let rth = if p.has("rth") { p.g("rth") } else { match p.kind { Kind::Mcu => 40.0, Kind::Fuse => 60.0, _ => 100.0 } }; p.temp += (25.0 + w * rth - p.temp) * dt / 5.0;
        }
    }
    pub fn warnings(&self) -> Vec<String> {
        let mut o = vec![];
        for p in self.parts.iter().filter(|p| !p.removed) { let n = &p.name; if p.blown { o.push(format!("{n}: fuse is blown")); } if p.temp > 125.0 { o.push(format!("{n}: {:.0} C, too hot", p.temp)); }
            match p.kind { Kind::Resistor if p.g("pmax") > 0.0 && p.watts.abs() > p.g("pmax") => o.push(format!("{n}: {}, rated for {}", eng(p.watts, "W"), eng(p.g("pmax"), "W"))), Kind::Capacitor if p.g("vmax") > 0.0 && p.v.abs() > p.g("vmax") => o.push(format!("{n}: {} on a {} capacitor", eng(p.v, "V"), eng(p.g("vmax"), "V"))), Kind::Capacitor if p.v < -1.0 && p.lib.contains("CP_") => o.push(format!("{n}: electrolytic capacitor is reversed")), Kind::Led if p.i > p.g("imax") => o.push(format!("{n}: {}, LED allows {}", eng(p.i, "A"), eng(p.g("imax"), "A"))), Kind::HalfBridge if p.latched => o.push(format!("{n}: overcurrent shutdown")), Kind::Battery if p.on("on") && p.i.abs() > 30.0 => o.push(format!("{n}: {} from the supply, looks like a short circuit", eng(p.i, "A"))),
                Kind::Mcu => { if p.v > if p.g("adc") > 0.0 { 3.7 } else { 5.6 } { o.push(format!("{n}: supply {} is too high", eng(p.v, "V"))); } for (g, net) in &p.gpio { let v = self.volts(Some(*net)) - self.volts(p.t[1]); if v > p.v + 0.5 && v > 1.0 { o.push(format!("{n}: pin {g} sees {}, above its supply", eng(v, "V"))); } } } _ => {} } }
        o
    }
    // ---- setup files: one command per line, quotes around names with spaces
    pub fn save_text(&self) -> String {
        let mut o = String::from("# BoardSim setup\n"); let mut fresh = Sim::new(); let same = !self.board.path.is_empty() && fresh.load(&self.board.path).is_ok(); if self.board.path.is_empty() { o += "blank\n"; } else { o += &format!("board {}\n", quote(&Path::new(&self.board.path).file_name().unwrap_or_default().to_string_lossy())); } let net = |t: &Net| t.map_or("-".into(), |t| quote(&self.board.nets[t]));
        for p in &self.parts { let d = if same { fresh.find(&p.name).map(|i| &fresh.parts[i]) } else { None }; let nets: String = p.t.iter().map(|t| format!(" {}", net(t))).collect(); let n = quote(&p.name); match d { None => o += &format!("add {} {n}{nets}\n", p.kind.info().name), Some(d) if d.kind != p.kind || d.t != p.t => o += &format!("kind {n} {}{nets}\n", p.kind.info().name), _ => {} }
            for (i, q) in p.kind.info().params.iter().enumerate() { let def = d.filter(|d| d.has(q.key)).map_or(q.def, |d| d.g(q.key)); if def != p.p[i] { o += &format!("set {n} {} {}\n", q.key, p.p[i]); } } for (g, k) in &p.gpio { if d.is_none_or(|d| d.gpio.get(g) != Some(k)) { o += &format!("gpio {n} {g} {}\n", quote(&self.board.nets[*k])); } } if p.removed { o += &format!("remove {n}\n"); } if p.shorted { o += &format!("short {n}\n"); } }
        o
    }
    pub fn save(&self, path: &str) -> Result<(), String> { let mut t = self.save_text(); for (m, c) in &self.code { let f = format!("{path}.{m}.ino"); std::fs::write(&f, c).map_err(|e| format!("Cannot write {f}: {e}"))?; t += &format!("code {} {}\n", quote(m), quote(&Path::new(&f).file_name().unwrap_or_default().to_string_lossy())); } std::fs::write(path, t).map_err(|e| format!("Cannot write {path}: {e}")) }
    /// Loads a .boardsim file. Ok(text) lists problems that did not stop the loading.
    pub fn load_setup(&mut self, path: &str) -> Result<String, String> {
        let s = std::fs::read_to_string(path).map_err(|e| format!("Cannot open {path}: {e}"))?; let dir = Path::new(path).parent().unwrap_or(Path::new("")); let full = |f: &str| dir.join(f).to_string_lossy().into_owned(); let (mut rest, mut codes) = (String::new(), vec![]);
        for l in s.lines() { let w = split(l); match (w.first().map(|s| s.as_str()), w.len()) { (Some("board"), 2) => self.load(&full(&w[1]))?, (Some("blank"), 1) => self.blank("bench"), (Some("code"), 3) => codes.push((w[1].clone(), w[2].clone())), _ => { rest += l; rest.push('\n'); } } }
        let mut e = self.load_text(&rest); for (m, c) in codes { match read_sketch(&full(&c)) { Err(x) => e += &format!("Cannot open {c}: {x}\n"), Ok(src) => { self.code.insert(m.clone(), src.clone()); if let Err(x) = self.upload(&m, &src) { e += &format!("{m}: {x}\n"); } } } } self.reset(); Ok(e)
    }
    pub fn load_text(&mut self, s: &str) -> String {
        let mut err = String::new();
        for (no, l) in s.lines().enumerate() {
            let w = split(l); if w.is_empty() || w[0].starts_with('#') { continue; } let mut bad = |m: String| err += &format!("Line {}: {m}\n", no + 1); let arg = |i: usize| w.get(i).map_or("", |s| s.as_str());
            if w[0] == "add" && w.len() >= 3 { let Some(k) = Kind::by_name(&w[1]) else { bad(format!("unknown part type {}", w[1])); continue }; if self.find(&w[2]).is_some() { bad(format!("{} exists already", w[2])); continue; } let t: Vec<Net> = w[3..].iter().map(|n| if n == "-" { None } else { Some(self.board.add_net(n)) }).collect(); self.add_bench(k, &w[2], &t); continue; }
            let Some(i) = self.find(arg(1)) else { bad(format!("no part {}", arg(1))); continue };
            match (w[0].as_str(), w.len()) { ("kind", 3..) => { let Some(k) = Kind::by_name(&w[2]) else { bad(format!("unknown part type {}", w[2])); continue }; let t: Vec<Net> = w[3..].iter().map(|n| if n == "-" { None } else { Some(self.board.add_net(n)) }).collect(); let p = &mut self.parts[i]; p.change_kind(k); p.note = "set by hand".into(); for (d, s) in p.t.iter_mut().zip(t) { *d = s; } } ("set", 4) => match w[3].parse() { Ok(x) => if !self.parts[i].set(&w[2], x) { bad(format!("{} has no parameter {}", w[1], w[2])); }, Err(_) => bad(format!("'{}' is not a number", w[3])) }, ("gpio", 4) => match w[2].parse() { Ok(g) => { let n = self.board.add_net(&w[3]); self.parts[i].gpio.insert(g, n); } Err(_) => bad(format!("'{}' is not a pin number", w[2])) }, ("remove", _) => self.parts[i].removed = true, ("short", _) => self.parts[i].shorted = true, ("restore", _) => { self.parts[i].removed = false; self.parts[i].shorted = false; } _ => bad(format!("unknown command {}", w[0])) }
        }
        self.rebuild(); err
    }
}
