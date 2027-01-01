//! Board geometry and netlist, loaded from a KiCad .kicad_pcb file (KiCad 5 to 10).
use std::collections::HashMap;
use std::path::Path;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct P2 { pub x: f64, pub y: f64 }
pub fn p2(x: f64, y: f64) -> P2 { P2 { x, y } }
impl P2 { pub fn dist(self, o: P2) -> f64 { (self.x - o.x).hypot(self.y - o.y) } }

#[derive(Clone, Default)]
pub struct Pad { pub num: String, pub func: String, pub pos: P2, pub size: P2, pub angle: f64, pub net: Option<usize>, pub front: bool, pub back: bool, pub round: bool, pub drill: f64 }
#[derive(Clone, Default)]
pub struct Footprint { pub name: String, pub value: String, pub lib: String, pub pos: P2, pub angle: f64, pub back: bool, pub pads: Vec<Pad>, pub lo: P2, pub hi: P2 }
#[derive(Clone)]
pub struct Track { pub a: P2, pub b: P2, pub w: f64, pub layer: usize, pub net: Option<usize> }
#[derive(Clone)]
pub struct Via { pub p: P2, pub d: f64, pub drill: f64, pub net: Option<usize> }
#[derive(Clone)]
pub struct Fill { pub layer: usize, pub net: Option<usize>, pub pts: Vec<P2>, pub tri: Vec<u32> }

#[derive(Clone, Default)]
pub struct Board {
    pub path: String, pub name: String, pub nets: Vec<String>, pub layers: Vec<String>,
    pub parts: Vec<Footprint>, pub tracks: Vec<Track>, pub vias: Vec<Via>, pub fills: Vec<Fill>, pub outline: Vec<(P2, P2)>,
    pub lo: P2, pub hi: P2,
}
impl Board {
    pub fn net(&self, n: &str) -> Option<usize> { self.nets.iter().position(|x| x == n).or_else(|| self.nets.iter().position(|x| x.strip_prefix('/') == Some(n))) }
    pub fn add_net(&mut self, n: &str) -> usize { self.net(n).unwrap_or_else(|| { self.nets.push(n.to_string()); self.nets.len() - 1 }) }
}

// ---- s-expressions
#[derive(Default)]
struct Node { text: String, kids: Vec<Node>, list: bool }
impl Node {
    fn head(&self) -> &str { if self.list { self.kids.first().map_or("", |k| &k.text) } else { "" } }
    fn get(&self, n: &str) -> Option<&Node> { self.kids.iter().find(|k| k.list && k.head() == n) }
    fn at(&self, i: usize) -> &str { self.kids.get(i).map_or("", |k| &k.text) }
    fn num(&self, i: usize, d: f64) -> f64 { self.at(i).parse().unwrap_or(d) }
    fn xy(&self) -> P2 { p2(self.num(1, 0.0), self.num(2, 0.0)) }
}
fn parse(s: &[u8], i: &mut usize, depth: usize) -> Option<Node> {
    while *i < s.len() && s[*i] <= b' ' { *i += 1; }
    if *i >= s.len() || depth > 200 { return None; }
    let mut n = Node::default();
    match s[*i] {
        b'(' => {
            n.list = true; *i += 1;
            loop {
                while *i < s.len() && s[*i] <= b' ' { *i += 1; }
                if *i >= s.len() { return None; }
                if s[*i] == b')' { *i += 1; return Some(n); }
                n.kids.push(parse(s, i, depth + 1)?);
            }
        }
        b')' => None,
        b'"' => {
            *i += 1; let mut b = vec![];
            while *i < s.len() && s[*i] != b'"' { if s[*i] == b'\\' && *i + 1 < s.len() { *i += 1; b.push(if s[*i] == b'n' { b'\n' } else { s[*i] }); } else { b.push(s[*i]); } *i += 1; }
            *i += 1; n.text = String::from_utf8_lossy(&b).into_owned(); Some(n)
        }
        _ => { let a = *i; while *i < s.len() && s[*i] > b' ' && s[*i] != b'(' && s[*i] != b')' { *i += 1; } n.text = String::from_utf8_lossy(&s[a..*i]).into_owned(); Some(n) }
    }
}
fn rot(v: P2, deg: f64) -> P2 { let (s, c) = deg.to_radians().sin_cos(); p2(v.x * c + v.y * s, -v.x * s + v.y * c) } // y points down
fn on_layer(l: Option<&Node>, side: &str) -> bool { l.is_some_and(|l| l.kids.iter().skip(1).any(|k| k.text == side || k.text == "*.Cu" || k.text == "F&B.Cu")) }
fn arc3(a: P2, m: P2, b: P2) -> Vec<P2> {
    use std::f64::consts::TAU;
    let d = 2.0 * (a.x * (m.y - b.y) + m.x * (b.y - a.y) + b.x * (a.y - m.y));
    if d.abs() < 1e-9 { return vec![a, b]; }
    let (aa, mm, bb) = (a.x * a.x + a.y * a.y, m.x * m.x + m.y * m.y, b.x * b.x + b.y * b.y);
    let c = p2((aa * (m.y - b.y) + mm * (b.y - a.y) + bb * (a.y - m.y)) / d, (aa * (b.x - m.x) + mm * (a.x - b.x) + bb * (m.x - a.x)) / d);
    let ang = |p: P2| (p.y - c.y).atan2(p.x - c.x);
    let (r, t0) = (a.dist(c), ang(a));
    let mut sweep = (ang(b) - t0).rem_euclid(TAU);
    if (ang(m) - t0).rem_euclid(TAU) > sweep { sweep -= TAU; }
    let n = ((sweep.abs() / 0.2) as usize).max(4);
    (0..=n).map(|i| { let t = t0 + sweep * i as f64 / n as f64; p2(c.x + r * t.cos(), c.y + r * t.sin()) }).collect()
}
pub fn triangulate(pts: &[P2]) -> Vec<u32> { let v: Vec<f64> = pts.iter().flat_map(|p| [p.x, p.y]).collect(); earcutr::earcut(&v, &[], 2).unwrap_or_default().into_iter().map(|i| i as u32).collect() }

pub fn load_kicad(path: &str) -> Result<Board, String> {
    let s = std::fs::read(path).map_err(|e| format!("Cannot open {path}: {e}"))?;
    let root = parse(&s, &mut 0, 0).filter(|r| r.head() == "kicad_pcb").ok_or("This is not a KiCad board file (.kicad_pcb), or it is damaged.")?;
    let mut b = Board { path: path.into(), name: Path::new(path).file_stem().map_or(String::new(), |s| s.to_string_lossy().into_owned()), lo: p2(1e9, 1e9), hi: p2(-1e9, -1e9), ..Default::default() };
    if let Some(l) = root.get("layers") { b.layers = l.kids.iter().filter(|k| k.list && k.at(1).ends_with(".Cu")).map(|k| k.at(1).to_string()).collect(); }
    b.layers.sort_by_key(|s| match s.as_str() { "F.Cu" => 0, "B.Cu" => 999, s => s.strip_prefix("In").and_then(|x| x.trim_end_matches(".Cu").parse().ok()).unwrap_or(500) });
    if b.layers.is_empty() { b.layers = vec!["F.Cu".into(), "B.Cu".into()]; }
    let layers = b.layers.clone();
    let layer_of = |n: Option<&Node>| n.and_then(|n| layers.iter().position(|l| l == n.at(1)));
    // KiCad 5 to 9 number the nets, KiCad 10 uses names only
    let mut by_num: HashMap<String, Option<usize>> = HashMap::new();
    for c in root.kids.iter().filter(|c| c.head() == "net" && c.kids.len() > 2) {
        if c.at(2).is_empty() { by_num.insert(c.at(1).into(), None); } else { b.nets.push(c.at(2).into()); by_num.insert(c.at(1).into(), Some(b.nets.len() - 1)); }
    }
    fn net_of(b: &mut Board, by: &HashMap<String, Option<usize>>, n: Option<&Node>) -> Option<usize> {
        let n = n?;
        if n.kids.len() > 2 && n.at(2).is_empty() { return None; }
        if let Some(r) = by.get(n.at(1)) { return *r; }
        let name = if n.kids.len() > 2 { n.at(2) } else { n.at(1) };
        if name.is_empty() || name == "0" { None } else { Some(b.add_net(name)) }
    }
    let mut any = false;
    fn edge(b: &mut Board, any: &mut bool, g: &Node, o: P2, ang: f64) {
        if g.get("layer").is_none_or(|l| l.at(1) != "Edge.Cuts") { return; }
        let xy = |n: &str| g.get(n).map_or(P2::default(), |n| n.xy());
        let (s, e) = (xy("start"), xy("end"));
        let pts = || g.get("pts").map_or(vec![], |p| p.kids.iter().filter(|k| k.head() == "xy").map(|k| k.xy()).collect::<Vec<_>>());
        let q: Vec<P2> = match &g.head()[3..] {
            "line" => vec![s, e],
            "rect" => vec![s, p2(e.x, s.y), e, p2(s.x, e.y), s],
            "circle" => { let c = xy("center"); let r = e.dist(c); (0..=48).map(|i| { let t = i as f64 * std::f64::consts::PI / 24.0; p2(c.x + r * t.cos(), c.y + r * t.sin()) }).collect() }
            "arc" if g.get("mid").is_some() => arc3(s, xy("mid"), e),
            "arc" => { let a = g.get("angle").map_or(0.0, |a| a.num(1, 0.0)).to_radians(); (0..=16).map(|i| { let (sn, cs) = (a * i as f64 / 16.0).sin_cos(); let d = p2(e.x - s.x, e.y - s.y); p2(s.x + d.x * cs - d.y * sn, s.y + d.x * sn + d.y * cs) }).collect() }
            "poly" => { let mut v = pts(); if let Some(f) = v.first().copied() { v.push(f); } v }
            "curve" | "bezier" => pts(),
            _ => return,
        };
        let q: Vec<P2> = q.into_iter().map(|v| { let v = rot(v, ang); p2(v.x + o.x, v.y + o.y) }).collect();
        for v in &q { *any = true; b.lo = p2(b.lo.x.min(v.x), b.lo.y.min(v.y)); b.hi = p2(b.hi.x.max(v.x), b.hi.y.max(v.y)); }
        for w in q.windows(2) { b.outline.push((w[0], w[1])); }
    }
    for c in &root.kids {
        match c.head() {
            "footprint" | "module" => {
                let mut f = Footprint { lib: c.at(1).into(), back: c.get("layer").is_some_and(|l| l.at(1) == "B.Cu"), lo: p2(1e9, 1e9), hi: p2(-1e9, -1e9), ..Default::default() };
                if let Some(a) = c.get("at") { f.pos = a.xy(); f.angle = a.num(3, 0.0); }
                for g in &c.kids {
                    match (g.head(), g.at(1)) {
                        ("fp_text", "reference") | ("property", "Reference") => f.name = g.at(2).into(),
                        ("fp_text", "value") | ("property", "Value") => f.value = g.at(2).into(),
                        ("pad", num) => {
                            let at = g.get("at"); let o = rot(at.map_or(P2::default(), |a| a.xy()), f.angle); let net = net_of(&mut b, &by_num, g.get("net"));
                            let drill = g.get("drill").map_or(0.0, |d| if d.at(1) == "oval" { d.num(2, 0.0).min(d.num(3, d.num(2, 0.0))) } else { d.num(1, 0.0) });
                            let p = Pad { num: num.into(), func: g.get("pinfunction").map_or(String::new(), |q| q.at(1).into()), pos: p2(f.pos.x + o.x, f.pos.y + o.y), size: g.get("size").map_or(P2::default(), |s| s.xy()), angle: at.map_or(0.0, |a| a.num(3, 0.0)), net, front: on_layer(g.get("layers"), "F.Cu"), back: on_layer(g.get("layers"), "B.Cu"), round: matches!(g.at(3), "circle" | "oval"), drill };
                            let (s, k) = p.angle.to_radians().sin_cos(); let r = p.size.x.max(p.size.y) / 2.0;
                            let ex = ((p.size.x / 2.0 * k).abs() + (p.size.y / 2.0 * s).abs()).min(r); let ey = ((p.size.x / 2.0 * s).abs() + (p.size.y / 2.0 * k).abs()).min(r);
                            f.lo = p2(f.lo.x.min(p.pos.x - ex), f.lo.y.min(p.pos.y - ey)); f.hi = p2(f.hi.x.max(p.pos.x + ex), f.hi.y.max(p.pos.y + ey)); f.pads.push(p);
                        }
                        (h, _) if h.starts_with("fp_") => edge(&mut b, &mut any, g, f.pos, f.angle),
                        _ => {}
                    }
                }
                if !f.pads.is_empty() { b.parts.push(f); }
            }
            "segment" | "arc" => {
                let Some(layer) = layer_of(c.get("layer")) else { continue }; let net = net_of(&mut b, &by_num, c.get("net")); let w = c.get("width").map_or(0.2, |w| w.num(1, 0.2));
                let g = |n: &str| c.get(n).map_or(P2::default(), |n| n.xy()); let q = if c.get("mid").is_some() { arc3(g("start"), g("mid"), g("end")) } else { vec![g("start"), g("end")] };
                for s in q.windows(2) { b.tracks.push(Track { a: s[0], b: s[1], w, layer, net }); }
            }
            "via" => { let net = net_of(&mut b, &by_num, c.get("net")); let n = |k: &str, d| c.get(k).map_or(d, |n| n.num(1, d)); b.vias.push(Via { p: c.get("at").map_or(P2::default(), |a| a.xy()), d: n("size", 0.6), drill: n("drill", 0.3), net }); }
            "zone" => {
                let net = net_of(&mut b, &by_num, c.get("net"));
                for z in c.kids.iter().filter(|z| z.head() == "filled_polygon") {
                    let (Some(layer), Some(p)) = (layer_of(z.get("layer").or(c.get("layer"))), z.get("pts")) else { continue };
                    let mut pts = vec![];
                    for v in &p.kids { match v.head() { "xy" => pts.push(v.xy()), "arc" => { let g = |n: &str| v.get(n).map_or(P2::default(), |n| n.xy()); pts.extend(arc3(g("start"), g("mid"), g("end"))); } _ => {} } }
                    let tri = triangulate(&pts); b.fills.push(Fill { layer, net, pts, tri });
                }
            }
            h if h.starts_with("gr_") => edge(&mut b, &mut any, c, P2::default(), 0.0),
            _ => {}
        }
    }
    if b.parts.is_empty() { return Err("The board has no parts with pads.".into()); }
    if !any { for f in &b.parts { b.lo = p2(b.lo.x.min(f.lo.x), b.lo.y.min(f.lo.y)); b.hi = p2(b.hi.x.max(f.hi.x), b.hi.y.max(f.hi.y)); } }
    Ok(b)
}
