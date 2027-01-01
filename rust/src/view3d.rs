//! 3D view of the board, its parts and the bench. Draws with OpenGL inside an egui area.
use boardsim::board::{p2, Board, Footprint, P2};
use boardsim::part::{eng, Kind, Net, Part};
use boardsim::sim::Sim;
use eframe::egui::{self, pos2, Align2, Color32, FontId, Pos2, Sense, Ui};
use eframe::glow::{self, HasContext};
use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

type V3 = [f64; 3];
fn add(a: V3, b: V3) -> V3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn mul(a: V3, s: f64) -> V3 { [a[0] * s, a[1] * s, a[2] * s] }
fn dot(a: V3, b: V3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: V3, b: V3) -> V3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn norm(a: V3) -> V3 { let l = dot(a, a).sqrt(); if l > 0.0 { mul(a, 1.0 / l) } else { a } }
const fn rgb(r: u8, g: u8, b: u8) -> Color32 { Color32::from_rgb(r, g, b) }
const FOV: f64 = 38.0; const TH: f64 = 1.6;
const BLK: Color32 = rgb(38, 40, 44); const MET: Color32 = rgb(190, 196, 202); const WHT: Color32 = rgb(232, 230, 222); const HOLE: Color32 = rgb(14, 20, 22);
const ON: Color32 = rgb(40, 190, 170); const ON2: Color32 = rgb(70, 230, 205);

/// pickable box in board coordinates
struct Shape { part: usize, c: P2, half: P2, ang: f64, z0: f64, z1: f64 }
struct Gl { prog: glow::Program, vao: glow::VertexArray, vbo: glow::Buffer, mvp: Option<glow::UniformLocation> }
#[derive(Default)]
struct Cache { key: String, loops: Vec<Vec<P2>>, tri: Vec<P2> }
pub struct View3d { yaw: f64, pitch: f64, dist: f64, target: V3, centre: bool, shapes: Vec<Shape>, cache: Cache, gl: Arc<Mutex<Option<Gl>>> }
pub struct Look<'a> { pub sim: &'a Sim, pub sel: Option<usize>, pub sel_net: Net, pub volts: bool, pub labels: bool, pub holding: bool, pub color: &'a dyn Fn(Net) -> Color32 }

/// Collects coloured triangles. o = centre of the board, which becomes the origin.
struct Geo { v: Vec<[f32; 6]>, o: P2 }
impl Geo {
    /// board coordinates (y down) to world (y up, z towards the front side)
    fn w(&self, x: f64, y: f64, z: f64) -> V3 { [x - self.o.x, self.o.y - y, z] }
    fn p(&mut self, a: V3, c: Color32, k: f64) { let k = k as f32 / 255.0; self.v.push([a[0] as f32, a[1] as f32, a[2] as f32, c.r() as f32 * k, c.g() as f32 * k, c.b() as f32 * k]); }
    fn flat(&mut self, q: [V3; 4], c: Color32) { for i in [0, 1, 2, 0, 2, 3] { self.p(q[i], c, 1.0); } }
    fn quad(&mut self, q: [V3; 4], c: Color32) { let n = norm(cross(sub(q[1], q[0]), sub(q[2], q[0]))); let l = if n[2] < -0.5 { 0.55 + 0.4 * dot(n, norm([-0.3, 0.3, -0.9])).max(0.0) } else { 0.55 + 0.45 * dot(n, norm([-0.35, 0.5, 0.8])).max(0.0) }; for i in [0, 1, 2, 0, 2, 3] { self.p(q[i], c, l); } }
    /// box standing on a board side, z0 and z1 are heights above that side
    #[allow(clippy::too_many_arguments)]
    fn cube(&mut self, c: P2, h: P2, ang: f64, z0: f64, z1: f64, back: bool, cl: Color32, taper: f64) {
        let (si, co) = (ang * PI / 180.0).sin_cos(); let (s, o) = if back { (-1.0, -TH) } else { (1.0, 0.0) }; let g = |x: f64, y: f64, z: f64, t: f64| { let (x, y) = (x * (h.x - t), y * (h.y - t)); self.w(c.x + x * co + y * si, c.y - x * si + y * co, o + s * z) };
        let p = [g(-1., -1., z0, 0.), g(1., -1., z0, 0.), g(1., 1., z0, 0.), g(-1., 1., z0, 0.), g(-1., -1., z1, taper), g(1., -1., z1, taper), g(1., 1., z1, taper), g(-1., 1., z1, taper)];
        for f in [[7, 6, 5, 4], [0, 4, 5, 1], [1, 5, 6, 2], [2, 6, 7, 3], [3, 7, 4, 0]] { let mut q = f.map(|i: usize| p[i]); if back { q.reverse(); } self.quad(q, cl); }
    }
    fn cyl(&mut self, c: P2, r: f64, z0: f64, z1: f64, back: bool, side: Color32, top: Color32) {
        let (s, o) = if back { (-1.0, -TH) } else { (1.0, 0.0) }; let m = self.w(c.x, c.y, o + s * z1); let n = 24;
        for i in 0..n { let (a, e) = (2.0 * PI * i as f64 / n as f64, 2.0 * PI * (i + 1) as f64 / n as f64); let g = |t: f64, z: f64| self.w(c.x + r * t.cos(), c.y - r * t.sin(), o + s * z); let (a0, a1, e0, e1) = (g(a, z0), g(a, z1), g(e, z0), g(e, z1)); if back { self.quad([a1, e1, e0, a0], side); self.quad([m, e1, a1, m], top); } else { self.quad([a0, e0, e1, a1], side); self.quad([m, a1, e1, m], top); } }
    }
    fn disc(&mut self, c: P2, r: f64, z: f64, k: Color32) { let n = 14; let m = self.w(c.x, c.y, z); for i in 0..n { let g = |i: i32| { let a = 2.0 * PI * i as f64 / n as f64; self.w(c.x + r * a.cos(), c.y + r * a.sin(), z) }; let (a, b) = (g(i), g(i + 1)); self.p(m, k, 1.0); self.p(a, k, 1.0); self.p(b, k, 1.0); } }
}
fn has(s: &str, l: &[&str]) -> bool { l.iter().any(|x| s.contains(x)) }
fn mix(a: Color32, r: f64, g: f64, b: f64) -> Color32 { rgb((a.r() as f64 + r).clamp(0.0, 255.0) as u8, (a.g() as f64 + g).clamp(0.0, 255.0) as u8, (a.b() as f64 + b).clamp(0.0, 255.0) as u8) }
fn glow_px(p: &Part, k: usize, base: f64) -> Option<Color32> { p.px.get(k * 3..k * 3 + 3).map(|c| { let f = |x: u8| (base + x as f64 * (255.0 - base) / 255.0) as u8; rgb(f(c[0]), f(c[1]), f(c[2])) }) }

impl Cache {
    fn update(&mut self, b: &Board) {
        let key = format!("{}|{}|{}", b.path, b.name, b.outline.len()); if key == self.key { return; } self.key = key; self.loops.clear(); let near = |p: P2, q: P2| p.dist(q) < 0.05; let mut used = vec![false; b.outline.len()];
        for i in 0..used.len() { if used[i] { continue; } used[i] = true; let mut l = vec![b.outline[i].0, b.outline[i].1]; loop { let end = l[l.len() - 1]; let Some((j, p)) = (0..used.len()).filter(|j| !used[*j]).find_map(|j| { let (a, c) = b.outline[j]; if near(end, a) { Some((j, c)) } else if near(end, c) { Some((j, a)) } else { None } }) else { break }; used[j] = true; l.push(p); } if l.len() > 3 && l[0].dist(l[l.len() - 1]) < 0.2 { l.pop(); self.loops.push(l); } }
        let area = |l: &[P2]| (0..l.len()).map(|i| { let (p, q) = (l[i], l[(i + 1) % l.len()]); p.x * q.y - q.x * p.y }).sum::<f64>().abs(); self.loops.sort_by(|a, c| area(c).total_cmp(&area(a))); if self.loops.is_empty() { self.loops.push(vec![b.lo, p2(b.hi.x, b.lo.y), b.hi, p2(b.lo.x, b.hi.y)]); }
        let all: Vec<P2> = self.loops.iter().flatten().copied().collect(); let flat: Vec<f64> = all.iter().flat_map(|p| [p.x, p.y]).collect(); let mut holes = vec![]; let mut n = self.loops[0].len(); for l in &self.loops[1..] { holes.push(n); n += l.len(); } self.tri = earcutr::earcut(&flat, &holes, 2).unwrap_or_default().into_iter().map(|i| all[i]).collect();
    }
}
fn draw_part(g: &mut Geo, shapes: &mut Vec<Shape>, ix: usize, f: &Footprint, p: &Part, sel: bool) {
    let c = p2((f.lo.x + f.hi.x) / 2.0, (f.lo.y + f.hi.y) / 2.0); let (hx, hy) = ((f.hi.x - f.lo.x) / 2.0, (f.hi.y - f.lo.y) / 2.0); let (bk, l) = (f.back, &*f.lib); let tht = f.pads.iter().any(|q| q.drill > 0.0); if p.removed || (p.kind == Kind::Ignored && has(l, &["MountingHole", "TestPoint", "Fiducial"])) { return; }
    let (fs, fc) = (f.angle * PI / 180.0).sin_cos(); let mut pick = |c: P2, half: P2, ang: f64, z1: f64| shapes.push(Shape { part: ix, c, half, ang, z0: 0.0, z1 });
    let tint = |k: Color32| { let mut k = k; if p.temp > 60.0 { let t = ((p.temp - 60.0) / 90.0).min(1.0); k = mix(k, (255.0 - k.r() as f64) * t, -0.6 * t * k.g() as f64, -0.8 * t * k.b() as f64); } if sel { k = mix(k, 60.0, 90.0, 85.0); } k };
    if has(l, &["ESP32-C3-WROOM", "ESP32-S3-WROOM", "ESP32-WROOM", "ESP-12", "ESP32-C6", "ESP32-MINI"]) { let up = p2(-fs, -fc); let c3 = l.contains("C3-WROOM"); let len = if c3 { 10.0 } else { 12.75 }; let sh = if c3 { 2.95 } else { 3.1 }; let m = p2(f.pos.x + up.x * sh, f.pos.y + up.y * sh); g.cube(m, p2(9.0, len), f.angle, 0.0, 0.8, bk, tint(rgb(24, 30, 36)), 0.0); g.cube(p2(m.x - up.x * (len - 8.2), m.y - up.y * (len - 8.2)), p2(7.9, 7.4), f.angle, 0.8, 3.2, bk, tint(MET), 0.25); pick(m, p2(9.0, len), f.angle, 3.2); return; }
    if p.kind == Kind::Switch && !has(l, &["Jumper", "PinHeader"]) { let on = p.on("on"); let (bx, by) = ((hx * 0.8).max(1.5), (hy * 0.9).max(1.2)); let h = if tht { 4.0 } else { 1.6 }; g.cube(c, p2(bx, by), 0.0, 0.0, h, bk, tint(rgb(52, 56, 62)), 0.0); if p.on("spring") { g.cyl(c, bx.min(by) * 0.62, h, h + if on { 0.25 } else { 0.9 }, bk, if on { ON } else { rgb(214, 220, 224) }, if on { ON2 } else { rgb(236, 240, 242) }); } else { g.cube(p2(c.x + if on { 0.35 } else { -0.35 } * bx, c.y), p2(bx * 0.3, by * 0.6), 0.0, h, h + 1.4, bk, if on { ON2 } else { WHT }, 0.0); } pick(c, p2(bx.max(2.0), by.max(1.6)), 0.0, h + 1.0); return; }
    if matches!(p.kind, Kind::Led | Kind::NeoPixel) { let h = if tht { 6.0 } else { 0.7 }; let k = (p.i.max(0.0) / 0.012).sqrt().min(1.0); let m = |a: [f64; 3], b: [f64; 3]| rgb((a[0] + b[0] * k) as u8, (a[1] + b[1] * k) as u8, (a[2] + b[2] * k) as u8); let v = p.value.to_lowercase(); let on = if p.kind == Kind::NeoPixel { glow_px(p, 0, 60.0).unwrap_or(rgb(225, 225, 220)) } else if has(&v, &["red", "rot"]) { m([90., 30., 30.], [165., 50., 30.]) } else if has(&v, &["blue", "blau"]) { m([30., 50., 90.], [40., 90., 165.]) } else { m([40., 70., 50.], [60., 185., 70.]) }; if tht { g.cyl(c, 2.2, 0.0, h, bk, on, on); } else { g.cube(c, p2(hx * 0.7, hy * 0.9), 0.0, 0.0, h, bk, on, 0.0); } pick(c, p2(hx, hy), 0.0, h); return; }
    if has(l, &["CP_Elec", "CP_Radial"]) { let (mut r, mut h) = (hx.min(hy) * 1.15, 10.0); if let Some(t) = l.split("Elec_").nth(1) { let mut n = t.split(['x', '_', 'm']).filter_map(|x| x.parse::<f64>().ok()); if let Some(d) = n.next() { r = d / 2.0; } if let Some(x) = n.next() { h = x; } } if !(r > 0.0 && r < 30.0) { r = 3.0; } g.cube(c, p2(r, r), f.angle, 0.0, 1.0, bk, tint(BLK), 0.0); g.cyl(c, r * 0.95, 1.0, h, bk, tint(rgb(176, 182, 190)), tint(rgb(208, 213, 218))); pick(c, p2(r, r), 0.0, h); return; }
    if matches!(p.kind, Kind::Connector | Kind::Ignored) {
        if l.contains("SolderWire") { for q in &f.pads { g.cyl(q.pos, 0.9, 0.0, 3.0, bk, rgb(184, 115, 51), rgb(214, 145, 81)); } pick(c, p2(hx, hy), 0.0, 3.0); return; }
        if has(l, &["PinHeader", "PinSocket"]) { let so = l.contains("PinSocket"); g.cube(c, p2(hx + 0.35, hy + 0.35), 0.0, 0.0, if so { 8.5 } else { 2.5 }, bk, tint(BLK), 0.0); if !so { for q in &f.pads { g.cube(q.pos, p2(0.32, 0.32), 0.0, 2.5, 8.5, bk, rgb(222, 186, 84), 0.0); } } pick(c, p2(hx, hy), 0.0, 8.5); return; }
        let (cc, a, an, h, k) = if has(l, &["XT30", "XT60", "AMASS"]) { (c, p2(hx + 0.5, hy + 0.8), 0.0, 10.0, rgb(238, 196, 40)) } else if l.contains("USB_") { (f.pos, p2(4.4, 3.6), f.angle, 3.2, MET) } else if l.contains("JST") { (c, p2(hx + 1.0, hy + 1.3), 0.0, 7.0, WHT) } else if has(l, &["TerminalBlock", "Phoenix"]) { (c, p2(hx, hy), 0.0, 10.0, rgb(52, 140, 76)) } else { (c, p2(hx, hy), 0.0, 8.5, BLK) }; g.cube(cc, a, an, 0.0, h, bk, tint(k), 0.15); pick(cc, a, an, h); return;
    }
    if has(l, &["TO-263", "TO-252"]) { let big = l.contains("263"); let (h, ox, w, d) = if big { (4.4, -1.2, 4.5, 5.0) } else { (2.3, -0.6, 3.1, 3.3) }; let m = p2(f.pos.x + ox * fc, f.pos.y - ox * fs); for q in f.pads.iter().filter(|q| q.size.x < 5.0 && q.size.y < 1.5) { g.cube(q.pos, p2(q.size.x / 2.0, q.size.y * 0.35), q.angle, 0.0, 0.6, bk, MET, 0.0); } g.cube(m, p2(w, d), f.angle, 0.0, h, bk, tint(BLK), 0.2); g.cube(p2(m.x + (w + 0.9) * fc, m.y - (w + 0.9) * fs), p2(1.0, d * 0.95), f.angle, 0.0, 1.3, bk, MET, 0.0); pick(m, p2(w, d), f.angle, h); return; }
    let (mut k, mut sx, mut sy) = (BLK, 0.8, 0.92); let np = f.pads.len(); let h = match p.kind { Kind::Capacitor => { k = rgb(188, 152, 106); (hx.min(hy) * 1.3).clamp(0.5, 2.5) } Kind::Resistor | Kind::Link => 0.5, Kind::Inductor => { k = rgb(92, 96, 104); 3.0 } Kind::Fuse => { k = WHT; 2.0 } Kind::Diode | Kind::Zener => if hx * hy > 5.0 { 2.3 } else { 1.1 }, Kind::Unknown | Kind::Mcu if tht => 3.8, _ if tht => 3.0, _ => 1.1 };
    if np == 2 && !tht { for q in &f.pads { g.cube(q.pos, p2(q.size.x * 0.4, q.size.y * 0.46), q.angle, 0.0, h * 0.98, bk, MET, 0.0); } (sx, sy) = if hx > hy { (0.55, 0.85) } else { (0.85, 0.55) }; }
    else if np > 2 && !tht { for q in f.pads.iter().filter(|q| q.size.x * q.size.y < 6.0) { g.cube(q.pos, p2(q.size.x * 0.45, q.size.y * 0.35), q.angle, 0.0, 0.35, bk, MET, 0.0); } let m = f.pads.iter().fold(p2(0.0, 0.0), |m, q| p2(m.x.max((q.pos.x - c.x).abs()), m.y.max((q.pos.y - c.y).abs()))); sx = if m.x > hx * 0.55 && m.x > 0.0 { ((m.x - 0.45) / hx).max(0.45) } else { 0.95 }; sy = if m.y > hy * 0.8 && np > 8 && m.x > hx * 0.8 { 0.9 } else { 0.98 }; }
    else if tht && np == 2 { (sx, sy) = if hx > hy { (0.6, 1.0) } else { (1.0, 0.6) }; } if p.blown { k = rgb(90, 30, 24); } g.cube(c, p2((hx * sx).max(0.25), (hy * sy).max(0.25)), 0.0, if tht { 0.3 } else { 0.02 }, h, bk, tint(k), 0.04); pick(c, p2(hx, hy), 0.0, h);
}

impl Default for View3d { fn default() -> Self { View3d { yaw: -28.0, pitch: 52.0, dist: 100.0, target: [0.0; 3], centre: true, shapes: vec![], cache: Cache::default(), gl: Arc::default() } } }
impl View3d {
    pub fn reset(&mut self, b: &Board) { let (w, h) = (b.hi.x - b.lo.x, b.hi.y - b.lo.y); self.dist = w.max(h * 1.3) * 1.75 + 15.0; self.yaw = -28.0; self.pitch = 52.0; self.target = [0.0; 3]; self.cache.key.clear(); self.centre = true; }
    fn build(&mut self, q: &Look) -> Vec<[f32; 6]> {
        let (s, b) = (q.sim, &q.sim.board); let mut g = Geo { v: vec![], o: p2((b.lo.x + b.hi.x) / 2.0, (b.lo.y + b.hi.y) / 2.0) }; self.shapes.clear(); let geo = s.parts.iter().any(|p| p.fp.is_some());
        if geo {
            self.cache.update(b); let mask = if q.volts { rgb(24, 42, 46) } else { rgb(18, 84, 52) }; for z in [0.0, -TH] { for p in &self.cache.tri { let w = g.w(p.x, p.y, z); g.p(w, mask, 1.0); } } for l in &self.cache.loops { for i in 0..l.len() { let (p, r) = (l[i], l[(i + 1) % l.len()]); g.quad([g.w(p.x, p.y, 0.0), g.w(p.x, p.y, -TH), g.w(r.x, r.y, -TH), g.w(r.x, r.y, 0.0)], rgb(170, 160, 104)); } }
            let cu = |n: Net| if q.volts { (q.color)(n) } else if n.is_some() && n == q.sel_net { rgb(120, 230, 170) } else { rgb(38, 122, 76) };
            for (back, layer, sg, z0) in [(false, 0, 1.0, 0.0), (true, b.layers.len().max(1) - 1, -1.0, -TH)] {
                for f in b.fills.iter().filter(|f| f.layer == layer) { let c = cu(f.net); for i in &f.tri { let p = f.pts[*i as usize]; let w = g.w(p.x, p.y, z0 + sg * 0.02); g.p(w, c, if q.volts { 0.72 } else { 0.86 }); } }
                for t in b.tracks.iter().filter(|t| t.layer == layer) { let len = t.a.dist(t.b); if len < 1e-6 { continue; } let (dx, dy, z) = ((t.b.x - t.a.x) * t.w / 2.0 / len, (t.b.y - t.a.y) * t.w / 2.0 / len, z0 + sg * 0.035); g.flat([g.w(t.a.x - dy, t.a.y + dx, z), g.w(t.b.x - dy, t.b.y + dx, z), g.w(t.b.x + dy, t.b.y - dx, z), g.w(t.a.x + dy, t.a.y - dx, z)], cu(t.net)); }
                for v in &b.vias { g.disc(v.p, v.d / 2.0, z0 + sg * 0.045, cu(v.net)); g.disc(v.p, v.drill / 2.0, z0 + sg * 0.06, HOLE); }
                for p in b.parts.iter().flat_map(|f| &f.pads).filter(|p| if back { p.back } else { p.front }) { let k = if q.volts { (q.color)(p.net) } else if p.drill > 0.0 { rgb(214, 170, 72) } else { rgb(188, 192, 196) }; let z = z0 + sg * 0.05; if p.round && p.size.x == p.size.y { g.disc(p.pos, p.size.x / 2.0, z, k); } else { let (sn, c) = (p.angle * PI / 180.0).sin_cos(); let (w, h) = (p.size.x / 2.0, p.size.y / 2.0); g.flat([(-w, -h), (w, -h), (w, h), (-w, h)].map(|(x, y)| g.w(p.pos.x + x * c + y * sn, p.pos.y - x * sn + y * c, z)), k); } if p.drill > 0.0 { g.disc(p.pos, p.drill / 2.0, z0 + sg * 0.07, HOLE); } }
            }
            for (i, p) in s.parts.iter().enumerate() { if let Some(f) = p.fp { draw_part(&mut g, &mut self.shapes, i, &b.parts[f], p, q.sel == Some(i)); } }
        }
        // bench parts stand left of the board on the table
        let (mut lo, mut hi) = (p2(1e9, 1e9), p2(-1e9, -1e9)); let (mut fx, mut y, mut deep) = (if geo { b.lo.x - 16.0 } else { 0.0 }, if geo { b.lo.y - 8.0 } else { 0.0 }, 0.0f64); let limit = if geo { ((b.hi.y - b.lo.y) * 1.25).max(70.0) } else { 150.0 }; let zb = -TH - 2.0;
        for (i, p) in s.parts.iter().enumerate().filter(|(_, p)| p.fp.is_none()) {
            let (hx, hy, h, mut k): (f64, f64, f64, Color32) = match p.kind { Kind::Battery => (13., 8., 11., rgb(38, 92, 168)), Kind::Oled => (13.5, 13.5, 2., rgb(22, 48, 92)), Kind::Lcd => (24., 13., 6., rgb(28, 96, 58)), Kind::Motor => (12., 8., 10., rgb(150, 156, 164)), Kind::Sonar => (20., 9., 2., rgb(30, 84, 160)), Kind::Dht => (7., 9., 5., rgb(226, 230, 232)), Kind::Bme280 => (7., 9., 5., rgb(96, 50, 130)), Kind::Servo => (11., 6., 12., rgb(34, 82, 170)), Kind::NeoPixel => (5. + (p.g("count") * 2.5).min(40.), 4., 1., rgb(28, 30, 34)), _ => (8., 5., 6., rgb(62, 74, 84)) }; if q.sel == Some(i) { k = mix(k, 60.0, 70.0, 70.0); }
            let c = if geo { if y + 2.0 * hy > b.lo.y - 8.0 + limit && deep > 0.0 { y = b.lo.y - 8.0; fx -= deep + 6.0; deep = 0.0; } let c = p2(fx - hx, y + hy); y += hy * 2.0 + 7.0; deep = deep.max(hx * 2.0); c } else { if fx + 2.0 * hx > limit && deep > 0.0 { fx = 0.0; y += deep + 9.0; deep = 0.0; } let c = p2(fx + hx, y + hy); fx += hx * 2.0 + 8.0; deep = deep.max(hy * 2.0); c };
            lo = p2(lo.x.min(c.x - hx), lo.y.min(c.y - hy)); hi = p2(hi.x.max(c.x + hx), hi.y.max(c.y + hy)); let at = |x: f64, y: f64| p2(c.x + x, c.y + y); let top = zb + h; g.cube(c, p2(hx, hy), 0.0, zb, top, false, k, 0.2); let button = |g: &mut Geo, x: f64, r: f64, on: bool, up: f64| g.cyl(at(x, 0.0), r, top, top + if on { 0.4 } else { up }, false, if on { ON } else { rgb(206, 212, 216) }, if on { ON2 } else { rgb(236, 240, 242) });
            match p.kind {
                Kind::Battery => { g.cube(at(hx - 1.5, -3.0), p2(1.5, 1.5), 0.0, top, top + 1.0, false, rgb(220, 60, 46), 0.2); g.cube(at(hx - 1.5, 3.0), p2(1.5, 1.5), 0.0, top, top + 1.0, false, rgb(24, 26, 30), 0.2); } Kind::Switch => button(&mut g, 0.0, 3.0, p.on("on"), 2.0), Kind::Remote => for (x, n) in [(-3.5, 1.0), (3.5, 2.0)] { button(&mut g, x, 2.4, (p.g("key") - n).abs() < 0.5, 1.4); }, Kind::Sonar => for x in [-11.0, 11.0] { g.cyl(at(x, 0.0), 7.0, top, top + 11.0, false, MET, rgb(120, 126, 132)); },
                Kind::Motor => { let a = p.s[2] % (2.0 * PI); g.cyl(c, 4.0, top, top + 2.0, false, rgb(110, 116, 124), rgb(140, 146, 154)); g.cube(at(2.5 * a.cos(), -2.5 * a.sin()), p2(2.5, 0.6), a * 180.0 / PI, top + 2.0, top + 2.6, false, rgb(240, 190, 60), 0.0); } Kind::Servo => { let a = p.s[0] * PI / 180.0; g.cube(at(4.0 * a.cos(), -4.0 * a.sin()), p2(5.0, 1.0), p.s[0], top, top + 1.5, false, rgb(236, 240, 242), 0.0); } Kind::NeoPixel => for n in 0..(p.g("count") as usize).min(16) { g.cube(at(4.0 - hx + n as f64 * 5.0, 0.0), p2(2.0, 2.0), 0.0, top, top + 1.0, false, glow_px(p, n, 50.0).unwrap_or(rgb(200, 200, 196)), 0.2); }, Kind::Lcd => g.cube(c, p2(21.0, 8.0), 0.0, top, top + 0.6, false, if p.px.last().is_some_and(|x| *x > 0) { rgb(40, 92, 210) } else { rgb(34, 52, 70) }, 0.2),
                Kind::Oled => { g.cube(at(0.0, 1.0), p2(12.5, 7.5), 0.0, top, top + 0.8, false, rgb(6, 8, 12), 0.2); let n = (p.g("h") as usize).min(64); if p.px.len() == 8192 { for y in 0..n { let mut x = 0; while x < 128 { if p.px[y * 128 + x] == 0 { x += 1; continue; } let mut e = x; while e < 128 && p.px[y * 128 + e] != 0 { e += 1; } let f = |x: f64, y: f64| g.w(c.x - 11.5 + x * 23.0 / 128.0, c.y - 5.0 + y * 12.0 / 64.0, top + 0.9); let (x0, x1, y0, y1) = (x as f64, e as f64 - 0.12, y as f64, y as f64 + 0.88); g.flat([f(x0, y0), f(x1, y0), f(x1, y1), f(x0, y1)], rgb(140, 222, 255)); x = e; } } } }
                _ => {}
            }
            self.shapes.push(Shape { part: i, c, half: p2(hx, hy), ang: 0.0, z0: zb, z1: top + 1.0 });
        }
        if self.centre && lo.x < hi.x { self.centre = false; let (l, r, t, d) = if geo { (lo.x.max(b.lo.x - 45.0), b.hi.x, b.lo.y, b.hi.y) } else { (lo.x, hi.x, lo.y, hi.y) }; self.target = g.w((l + r) / 2.0, (t + d) / 2.0, 0.0); self.dist = if geo { self.dist * 1.35 } else { (r - l).max((d - t) * 1.4) * 1.5 + 20.0 }; } g.v
    }
    /// Draws the view. Returns the part under the mouse, the key of a remote there, and the response of the area.
    pub fn show(&mut self, ui: &mut Ui, q: &Look) -> (Option<usize>, f64, egui::Response) {
        let (vp, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag()); let d = ui.painter().with_clip_rect(vp); d.rect_filled(vp, 0.0, rgb(14, 19, 24)); let hh = (vp.height() as f64 / 2.0).max(1.0); let tan = (FOV * PI / 360.0).tan(); let mouse = resp.hover_pos(); let verts = self.build(q); let axes = |s: &View3d| { let ((ys, yc), (ps, pc)) = ((s.yaw * PI / 180.0).sin_cos(), (s.pitch * PI / 180.0).sin_cos()); let off = [-ys * pc, -yc * pc, ps]; let fwd = mul(off, -1.0); let r = norm(cross(fwd, [0.0, 0.0, 1.0])); (off, fwd, r, cross(r, fwd)) };
        let (_, _, r, u) = axes(self); if resp.dragged() && !q.holding { let m = resp.drag_delta(); if resp.dragged_by(egui::PointerButton::Primary) && !ui.input(|i| i.modifiers.shift) { self.yaw += m.x as f64 * 0.35; self.pitch = (self.pitch + m.y as f64 * 0.35).clamp(-89.0, 89.0); } else { let k = self.dist * tan / hh; self.target = add(add(self.target, mul(r, -m.x as f64 * k)), mul(u, m.y as f64 * k)); } } if mouse.is_some() { let w = ui.input(|i| i.smooth_scroll_delta.y); self.dist = (self.dist * 0.9974f64.powf(w as f64)).clamp(8.0, 3000.0); }
        let (off, fwd, r, u) = axes(self); let eye = add(self.target, mul(off, self.dist));
        let (n, f) = ((self.dist * 0.05).max(0.5), self.dist * 6.0 + 500.0); let (px, py) = (1.0 / (tan * vp.aspect_ratio() as f64), 1.0 / tan); let (za, zc) = (-(f + n) / (f - n), -2.0 * f * n / (f - n)); let row = |a: V3, k: f64| [a[0] * k, a[1] * k, a[2] * k, -dot(a, eye) * k]; let zr = row(mul(fwd, -1.0), 1.0); let rows = [row(r, px), row(u, py), [zr[0] * za, zr[1] * za, zr[2] * za, zr[3] * za + zc], row(fwd, 1.0)]; let mut m = [0f32; 16]; for (i, w) in rows.iter().enumerate() { for (j, x) in w.iter().enumerate() { m[j * 4 + i] = *x as f32; } }
        let slot = self.gl.clone(); d.add(egui::PaintCallback { rect: vp, callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |_, p| draw(p.gl(), &slot, &verts, &m))) });
        let project = |p: V3| { let v = sub(p, eye); let z = dot(v, fwd); (z > 0.1).then(|| { let k = hh / tan / z; pos2(vp.center().x + (dot(v, r) * k) as f32, vp.center().y - (dot(v, u) * k) as f32) }) };
        let b = &q.sim.board; let g = Geo { v: vec![], o: p2((b.lo.x + b.hi.x) / 2.0, (b.lo.y + b.hi.y) / 2.0) }; let is_back = |p: &Part| p.fp.is_some_and(|f| b.parts[f].back); let mut hit = None; let mut key = 1.0;
        if let Some(mp) = mouse {
            let ray = norm(add(fwd, add(mul(r, (mp.x - vp.center().x) as f64 / hh * tan), mul(u, (vp.center().y - mp.y) as f64 / hh * tan)))); let mut best = 1e18;
            for s in &self.shapes { let (z0, z1) = if is_back(&q.sim.parts[s.part]) { (-TH - s.z1, -TH - s.z0) } else { (s.z0, s.z1) }; let o = sub(eye, g.w(s.c.x, s.c.y, 0.0)); let (sn, cs) = (s.ang * PI / 180.0).sin_cos(); let (mut t0, mut t1) = (0.0f64, 1e18f64); for (p, v, lo, hi) in [(o[0] * cs + o[1] * sn, ray[0] * cs + ray[1] * sn, -s.half.x, s.half.x), (-o[0] * sn + o[1] * cs, -ray[0] * sn + ray[1] * cs, -s.half.y, s.half.y), (eye[2], ray[2], z0, z1)] { if v.abs() < 1e-12 { if p < lo || p > hi { t1 = -1.0; } continue; } let (a, c) = ((lo - p) / v, (hi - p) / v); t0 = t0.max(a.min(c)); t1 = t1.min(a.max(c)); } if t0 <= t1 && t0 < best { best = t0; hit = Some(s.part); } }
            if let Some(s) = hit.and_then(|h| self.shapes.iter().find(|s| s.part == h)) { let f = |x: f64| project(g.w(s.c.x + x, s.c.y, s.z1)).map_or(1e9, |p: Pos2| p.distance(mp)); if f(3.5) < f(-3.5) { key = 2.0; } }
        }
        if q.labels { for s in &self.shapes {
            let p = &q.sim.parts[s.part]; let bk = is_back(p); let hot = Some(s.part) == hit || Some(s.part) == q.sel; if p.fp.is_some() && (bk != (self.pitch < 0.0) || (!hot && s.half.x * s.half.y < 9.0)) { continue; } let Some(at) = project(g.w(s.c.x, s.c.y, if bk { -TH - s.z1 } else { s.z1 })) else { continue }; let mut t = p.name.clone(); if p.fp.is_none() { t += &match p.kind { Kind::Motor => format!("  {:.0} rpm", (p.s[0] * 9.549).abs()), Kind::Battery if p.on("on") => format!("  {}  {}", eng(p.v, "V"), eng(p.i, "A")), Kind::Battery => "  off".into(), _ => String::new() }; }
            if p.kind == Kind::Lcd && p.px.len() > 2 { for l in p.px[..p.px.len() - 1].chunks((p.g("cols") as usize).max(1)) { t += "\n"; t += &String::from_utf8_lossy(l); } } let gl = d.layout_no_wrap(t, FontId::proportional(14.0), if hot { rgb(255, 220, 120) } else { rgb(225, 232, 236) }); let box_ = Align2::CENTER_BOTTOM.anchor_size(at - egui::vec2(0.0, 4.0), gl.size()); d.rect_filled(box_.expand2(egui::vec2(4.0, 1.0)), 4.0, Color32::from_black_alpha(185)); d.galley(box_.min, gl, WHT);
        } }
        (hit, key, resp)
    }
}
fn draw(gl: &glow::Context, slot: &Mutex<Option<Gl>>, v: &[[f32; 6]], m: &[f32; 16]) {
    let Ok(mut s) = slot.lock() else { return };
    // SAFETY: plain OpenGL calls on the current context of egui; all objects are created here and used only here
    unsafe {
        if s.is_none() {
            let sv = eframe::egui_glow::ShaderVersion::get(gl); let new = sv.is_new_shader_interface(); let head = sv.version_declaration(); let (vs, fs) = if new { ("in vec3 p; in vec3 c; out vec3 k; uniform mat4 m; void main(){ k=c; gl_Position=m*vec4(p,1.0); }", "precision mediump float; in vec3 k; out vec4 o; void main(){ o=vec4(k,1.0); }") } else { ("attribute vec3 p; attribute vec3 c; varying vec3 k; uniform mat4 m; void main(){ k=c; gl_Position=m*vec4(p,1.0); }", "varying vec3 k; void main(){ gl_FragColor=vec4(k,1.0); }") };
            let Ok(prog) = gl.create_program() else { return }; gl.bind_attrib_location(prog, 0, "p"); gl.bind_attrib_location(prog, 1, "c"); let mut made = vec![]; for (kind, src) in [(glow::VERTEX_SHADER, vs), (glow::FRAGMENT_SHADER, fs)] { let Ok(h) = gl.create_shader(kind) else { return }; gl.shader_source(h, &format!("{head}\n{src}")); gl.compile_shader(h); if !gl.get_shader_compile_status(h) { eprintln!("3D view: {}", gl.get_shader_info_log(h)); return; } gl.attach_shader(prog, h); made.push(h); }
            gl.link_program(prog); if !gl.get_program_link_status(prog) { eprintln!("3D view: {}", gl.get_program_info_log(prog)); return; } for h in made { gl.delete_shader(h); } let (Ok(vao), Ok(vbo)) = (gl.create_vertex_array(), gl.create_buffer()) else { return }; *s = Some(Gl { prog, vao, vbo, mvp: gl.get_uniform_location(prog, "m") });
        }
        let Some(g) = &*s else { return }; let bytes = std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v));
        gl.use_program(Some(g.prog)); gl.uniform_matrix_4_f32_slice(g.mvp.as_ref(), false, m); gl.bind_vertex_array(Some(g.vao)); gl.bind_buffer(glow::ARRAY_BUFFER, Some(g.vbo)); gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes, glow::STREAM_DRAW); for (i, o) in [(0, 0), (1, 12)] { gl.enable_vertex_attrib_array(i); gl.vertex_attrib_pointer_f32(i, 3, glow::FLOAT, false, 24, o); }
        gl.disable(glow::BLEND); gl.disable(glow::CULL_FACE); gl.enable(glow::DEPTH_TEST); gl.depth_func(glow::LEQUAL); gl.depth_mask(true); gl.clear_depth_f32(1.0); gl.clear(glow::DEPTH_BUFFER_BIT); gl.draw_arrays(glow::TRIANGLES, 0, v.len() as i32); gl.disable(glow::DEPTH_TEST); gl.enable(glow::BLEND); gl.bind_vertex_array(None); gl.bind_buffer(glow::ARRAY_BUFFER, None);
    }
}
