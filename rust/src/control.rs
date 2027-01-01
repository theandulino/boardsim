//! Everything that hooks into the simulator: text commands, TCP port and plugins.
use crate::ino::read_sketch;
use crate::part::{Kind, Net, Part};
use crate::sim::{words, Sim};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::ffi::{c_char, c_double, c_int, c_void, CStr, CString};
use std::io::{Read, Write};
use std::net::{Ipv4Addr, TcpListener, TcpStream};
use std::path::Path;
use std::rc::Rc;
use std::sync::atomic::{AtomicPtr, Ordering::Relaxed};

/// Same layout as BsApi in boardsim_plugin.h, so plugins work with the C++ and the Rust program.
#[repr(C)]
struct BsApi { version: c_int, time: extern "C" fn() -> c_double, net: extern "C" fn(*const c_char) -> c_int, volts: extern "C" fn(c_int) -> c_double, inject: extern "C" fn(c_int, c_double), measure: extern "C" fn(*const c_char, c_char) -> c_double, get: extern "C" fn(*const c_char, *const c_char) -> c_double, set: extern "C" fn(*const c_char, *const c_char, c_double) -> c_int, command: extern "C" fn(*const c_char) -> *const c_char, log: extern "C" fn(*const c_char) }
type StepFn = unsafe extern "C" fn(f64, f64);
type SerialFn = unsafe extern "C" fn(*const c_char, *const c_char);
type PartFn = unsafe extern "C" fn(*const c_char, c_int, *const f64, *mut f64, *const f64, f64);
type ExitFn = unsafe extern "C" fn();

// The plugin interface is plain C without an object pointer. ME is only set while a plugin function runs.
static ME: AtomicPtr<Control> = AtomicPtr::new(std::ptr::null_mut());
thread_local! { static ANSWER: RefCell<CString> = RefCell::default(); static OWNER: RefCell<bool> = const { RefCell::new(false) }; }
// SAFETY: ME is set by `enter` from a live &mut Control on this thread and that borrow is not used until the plugin returns.
// Calls from another thread, or from outside a plugin function, get nothing.
fn me<'a>() -> Option<&'a mut Control> { if !OWNER.with(|o| *o.borrow()) { return None; } unsafe { ME.load(Relaxed).as_mut() } }
// SAFETY: plugins pass zero terminated text as the header demands.
fn cs(p: *const c_char) -> String { if p.is_null() { String::new() } else { unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned() } }
fn cstr(s: &str) -> CString { CString::new(s.replace('\0', "")).unwrap_or_default() }
fn enter(c: *mut Control, f: impl FnOnce()) { let old = ME.swap(c, Relaxed); let was = OWNER.with(|o| o.replace(true)); f(); OWNER.with(|o| o.replace(was)); ME.store(old, Relaxed); }

extern "C" fn a_time() -> c_double { me().map_or(0.0, |c| c.sim.time) }
extern "C" fn a_net(n: *const c_char) -> c_int { me().and_then(|c| c.sim.board.net(&cs(n))).map_or(-1, |n| n as c_int) }
extern "C" fn a_volts(n: c_int) -> c_double { me().map_or(0.0, |c| c.sim.volts(usize::try_from(n).ok())) }
extern "C" fn a_inject(n: c_int, a: c_double) { if let Some(x) = me().and_then(|c| c.sim.inject.get_mut(usize::try_from(n).ok()?)) { if a.is_finite() { *x += a; } } }
extern "C" fn a_measure(r: *const c_char, w: c_char) -> c_double { me().and_then(|c| c.sim.part(&cs(r)).map(|p| match w as u8 { b'v' => p.v, b'i' => p.i, b'w' => p.watts, b't' => p.temp, _ => 0.0 })).unwrap_or(0.0) }
extern "C" fn a_get(r: *const c_char, k: *const c_char) -> c_double { me().and_then(|c| c.sim.part(&cs(r)).map(|p| p.g(&cs(k)))).unwrap_or(0.0) }
extern "C" fn a_set(r: *const c_char, k: *const c_char, v: c_double) -> c_int { me().and_then(|c| c.sim.part(&cs(r)).map(|p| p.set(&cs(k), v))).unwrap_or(false) as c_int }
extern "C" fn a_command(l: *const c_char) -> *const c_char { let a = me().map_or_else(|| bad("not available here"), |c| c.exec(&cs(l))); ANSWER.with(|s| { *s.borrow_mut() = cstr(&a); s.borrow().as_ptr() }) }
extern "C" fn a_log(t: *const c_char) { if let Some(c) = me() { c.say(&cs(t)); } }
static API: BsApi = BsApi { version: 1, time: a_time, net: a_net, volts: a_volts, inject: a_inject, measure: a_measure, get: a_get, set: a_set, command: a_command, log: a_log };

struct Plug { name: String, step: Option<StepFn>, serial: Option<SerialFn>, exit: Option<ExitFn>, _lib: libloading::Library }
struct Client { s: TcpStream, inp: Vec<u8>, out: Vec<u8>, events: bool, watch: Vec<(usize, f64)>, gone: bool }
pub struct Control { pub sim: Sim, pub running: bool, pub speed: f64, pub log: VecDeque<String>, /** counts loaded boards, so the window notices them */ pub loads: u32, clients: Vec<Client>, srv: Option<TcpListener>, port: u16, plugs: Vec<Plug>, parts: Rc<RefCell<Vec<PartFn>>>, in_step: bool }

pub fn json(s: &str) -> String { let mut o = String::from("\""); for c in s.chars() { match c { '"' => o += "\\\"", '\\' => o += "\\\\", '\n' => o += "\\n", '\r' => o += "\\r", '\t' => o += "\\t", c if (c as u32) < 32 => o += &format!("\\u{:04x}", c as u32), c => o.push(c) } } o + "\"" }
fn num(v: f64) -> String { if !v.is_finite() { return "null".into(); } let r: f64 = format!("{v:.5e}").parse().unwrap_or(v); if r != 0.0 && !(1e-7..1e15).contains(&r.abs()) { format!("{r:e}") } else { r.to_string() } }
fn good(more: &str) -> String { if more.is_empty() { "{\"ok\":true}".into() } else { format!("{{\"ok\":true,{more}}}") } }
fn bad(m: &str) -> String { format!("{{\"ok\":false,\"error\":{}}}", json(m)) }
fn result(e: String) -> String { if e.is_empty() { good("") } else { bad(e.trim_end()) } }
fn list(v: impl Iterator<Item = String>) -> String { v.collect::<Vec<_>>().join(",") }
/// the line after n words, spaces kept
fn rest(line: &str, n: usize) -> &str { let b = line.as_bytes(); let mut i = 0; let space = |i: &mut usize| while *i < b.len() && b[*i].is_ascii_whitespace() { *i += 1; }; for _ in 0..n { space(&mut i); let mut q = false; while i < b.len() && (q || !b[i].is_ascii_whitespace()) { q ^= b[i] == b'"'; i += 1; } } space(&mut i); &line[i..] }
fn file_arg(line: &str, w: &[String], n: usize) -> String { let r = rest(line, n); if r.starts_with('"') { w.get(n).cloned().unwrap_or_default() } else { r.trim_end().into() } }

const HELP: &str = "load FILE | save FILE | run SECONDS | pause | resume | speed X | reset | state | nets | net NAME | parts | part REF | set REF KEY VALUE | press REF | release REF | add KIND NAME NET NET ... | delete NAME | kind REF KIND NET ... | gpio REF NUMBER NET | remove REF | short REF | restore REF | upload REF FILE | send REF TEXT | serial REF | var REF NAME | warnings | trace SECONDS SAMPLES NET ... | watch NET | events on/off | plugin FILE | listen PORT | quit";

impl Default for Control { fn default() -> Self { Self::new() } }
impl Control {
    pub fn new() -> Control {
        let parts: Rc<RefCell<Vec<PartFn>>> = Rc::default(); let list = parts.clone(); let mut sim = Sim::new(); sim.blank("empty");
        // SAFETY: the arrays have at least n entries; ME is cleared because the solver is borrowed here
        sim.plugin_part = Some(Box::new(move |name, v, i, k, dt| { let n = cstr(name); let mut p = [0.0; 3]; for (d, s) in p.iter_mut().zip(k) { *d = *s; } for f in list.borrow().iter() { enter(std::ptr::null_mut(), || unsafe { f(n.as_ptr(), v.len() as c_int, v.as_ptr(), i.as_mut_ptr(), p.as_ptr(), dt) }); } }));
        Control { sim, running: true, speed: 1.0, log: VecDeque::new(), loads: 0, clients: vec![], srv: None, port: 0, plugs: vec![], parts, in_step: false }
    }
    pub fn say(&mut self, s: &str) { self.log.push_back(s.into()); if self.log.len() > 500 { self.log.pop_front(); } self.event(&format!("{{\"event\":\"log\",\"text\":{}}}", json(s))); }
    fn event(&mut self, j: &str) { for c in self.clients.iter_mut().filter(|c| c.events) { c.out.extend_from_slice(j.as_bytes()); c.out.push(b'\n'); } }
    /// One simulation step with all hooks.
    pub fn step(&mut self) {
        self.sim.step(); self.in_step = true; let (t, dt) = (self.sim.time, self.sim.dt);
        // SAFETY (all plugin calls): function pointers stay valid while their library is loaded, and no borrow of self is held during the call
        for i in 0..self.plugs.len() { if let Some(f) = self.plugs[i].step { enter(self, || unsafe { f(t, dt) }); } }
        for e in std::mem::take(&mut self.sim.events) { self.say(&e); }
        for i in 0..self.sim.mcus.len() { let m = &self.sim.mcus[i]; if m.hw.borrow().fresh.is_empty() { continue; } let s = std::mem::take(&mut m.hw.borrow_mut().fresh); let n = m.name.clone(); let (cn, ct) = (cstr(&n), cstr(&s)); for k in 0..self.plugs.len() { if let Some(f) = self.plugs[k].serial { enter(self, || unsafe { f(cn.as_ptr(), ct.as_ptr()) }); } } self.event(&format!("{{\"event\":\"serial\",\"mcu\":{},\"text\":{}}}", json(&n), json(&s))); }
        for c in &mut self.clients { for (n, last) in &mut c.watch { let v = self.sim.volts(Some(*n)); if (v - *last).abs() > 0.05 + 0.02 * last.abs() { *last = v; c.out.extend_from_slice(format!("{{\"event\":\"net\",\"name\":{},\"time\":{},\"volts\":{}}}\n", json(self.sim.board.nets.get(*n).map_or("", |s| s)), num(t), num(v)).as_bytes()); } } }
        self.in_step = false;
    }
    fn until(&mut self, t: f64) { while self.sim.time < t - 1e-12 { self.step(); } }
    /// Opens a board or a setup. Err = nothing loaded, Ok(text) = loaded, text lists problems.
    pub fn load(&mut self, f: &str) -> Result<String, String> { let r = if f.to_lowercase().ends_with(".kicad_pcb") { self.sim.load(f).map(|_| String::new()) } else { self.sim.load_setup(f) }; self.loads += 1; r }

    pub fn exec(&mut self, line: &str) -> String {
        let w = words(line); let Some(c) = w.first().map(|s| s.as_str()) else { return bad("empty command") }; let a = |i: usize| w.get(i).map_or("", |s| s.as_str()); let f = |i: usize| a(i).parse::<f64>().unwrap_or(f64::NAN);
        let pj = |p: &Part| { let mut o = format!("\"ref\":{},\"kind\":{},\"value\":{},\"volts\":{},\"amps\":{},\"watts\":{},\"temp\":{}", json(&p.name), json(p.kind.info().name), json(&p.value), num(p.v), num(p.i), num(p.watts), num(p.temp)); if p.kind == Kind::Motor { o += &format!(",\"rpm\":{}", num(p.s[0] * 9.5493)); } if p.removed { o += ",\"removed\":true"; } if p.blown { o += ",\"blown\":true"; } o };
        if self.in_step && matches!(c, "load" | "run" | "trace" | "add" | "delete" | "kind" | "gpio" | "plugin" | "upload" | "reset" | "remove" | "short" | "restore") { return bad(&format!("'{c}' cannot be used from inside a simulation step")); }
        match c {
            "help" => good(&format!("\"commands\":{}", json(HELP))), "load" => match self.load(&file_arg(line, &w, 1)) { Err(e) => bad(&e), Ok(e) => good(&format!("\"parts\":{},\"nets\":{}{}", self.sim.parts.len(), self.sim.board.nets.len(), if e.is_empty() { String::new() } else { format!(",\"problems\":{}", json(&e)) })) },
            "save" => result(self.sim.save(&file_arg(line, &w, 1)).err().unwrap_or_default()), "run" => { let s = f(1); if !(s > 0.0 && s <= 3600.0) { return bad("run needs seconds between 0 and 3600"); } self.until(self.sim.time + s); good(&format!("\"time\":{}", num(self.sim.time))) }
            "pause" => { self.running = false; good("") } "resume" => { self.running = true; good("") } "speed" => { if f(1).is_nan() || f(1) <= 0.0 { return bad("speed must be above 0"); } self.speed = f(1).min(10.0); good("") } "reset" => { self.sim.reset(); good("") }
            "state" => good(&format!("\"time\":{},\"running\":{},\"board\":{},\"warnings\":{},\"mcus\":[{}]", num(self.sim.time), self.running, json(&self.sim.board.name), self.sim.warnings().len(), list(self.sim.mcus.iter().map(|m| json(&m.name))))),
            "nets" => good(&format!("\"nets\":{{{}}}", list(self.sim.board.nets.iter().enumerate().map(|(i, n)| format!("{}:{}", json(n), num(self.sim.volts(Some(i)))))))), "net" => match self.sim.board.net(a(1)) { None => bad(&format!("no net {}", a(1))), n => good(&format!("\"volts\":{}", num(self.sim.volts(n)))) },
            "parts" => good(&format!("\"parts\":[{}]", list(self.sim.parts.iter().map(|p| format!("{{{}}}", pj(p)))))), "warnings" => good(&format!("\"warnings\":[{}]", list(self.sim.warnings().iter().map(|s| json(s))))),
            "trace" => { let (s, n) = (f(1), a(2).parse::<usize>().unwrap_or(0)); if !(s > 0.0 && s <= 3600.0) || !(1..=100_000).contains(&n) || w.len() < 4 { return bad("trace SECONDS SAMPLES NET ..."); } let mut q: Vec<(usize, Vec<String>)> = vec![]; for x in &w[3..] { let Some(k) = self.sim.board.net(x) else { return bad(&format!("no net {x}")) }; q.push((k, vec![])); } let (t0, mut t) = (self.sim.time, vec![]); for i in 1..=n { self.until(t0 + s * i as f64 / n as f64); t.push(num(self.sim.time)); for (k, v) in &mut q { v.push(num(self.sim.volts(Some(*k)))); } } good(&format!("\"time\":[{}]{}", t.join(","), q.iter().zip(&w[3..]).map(|(v, n)| format!(",{}:[{}]", json(n), v.1.join(","))).collect::<String>())) }
            "plugin" => result(self.load_plugin(&file_arg(line, &w, 1)).err().unwrap_or_default()), "listen" => result(self.listen(a(1).parse().unwrap_or(0)).err().unwrap_or_default()), "add" | "kind" | "gpio" | "remove" | "short" | "restore" => { let e = self.sim.load_text(line); result(e.strip_prefix("Line 1: ").unwrap_or(&e).into()) } "delete" => if self.sim.remove_bench(a(1)) { good("") } else { bad(&format!("no bench part {}", a(1))) },
            "part" | "set" | "press" | "release" | "upload" | "send" | "serial" | "var" => {
                let Some(i) = self.sim.find(a(1)) else { return bad(&format!("no part {}", a(1))) }; let name = a(1);
                match c {
                    "part" => { let p = &self.sim.parts[i]; let nets = &self.sim.board.nets; let k = p.kind.info(); let pins = p.t.iter().zip(k.terms).filter_map(|(n, t)| n.map(|n| (t.to_string(), n))).chain(p.gpio.iter().map(|(g, n)| (format!("GPIO{g}"), *n))); good(&format!("{},\"params\":{{{}}},\"pins\":{{{}}}", pj(p), list(k.params.iter().zip(&p.p).map(|(d, v)| format!("{}:{}", json(d.key), num(*v)))), list(pins.map(|(t, n)| format!("{}:{}", json(&t), json(&nets[n])))))) }
                    "set" => { if w.len() < 4 || !self.sim.parts[i].has(a(2)) { return bad(&format!("{name} has no parameter '{}'", a(2))); } if !f(3).is_finite() { return bad(&format!("'{}' is not a number", a(3))); } self.sim.parts[i].set(a(2), f(3)); if a(2) == "r" && !self.in_step { self.sim.rebuild(); } good("") }
                    "press" | "release" => { let p = &mut self.sim.parts[i]; if p.kind != Kind::Switch { return bad(&format!("{name} is not a switch")); } p.set("on", (c == "press") as u8 as f64); good("") }
                    _ => {
                        if self.sim.mcu(name).is_none() || name.is_empty() { return bad(&format!("{name} is not a microcontroller")); }
                        match c { "upload" => { let f = file_arg(line, &w, 2); match read_sketch(&f) { Err(_) => bad(&format!("cannot open {f}")), Ok(s) => result(self.sim.upload(name, &s).err().unwrap_or_default()) } } "send" => { self.sim.mcu(name).unwrap().hw.borrow_mut().input += &format!("{}\n", rest(line, 2)); good("") } "serial" => good(&format!("\"text\":{}", json(&self.sim.mcu(name).unwrap().hw.borrow().serial))), _ => self.sim.mcu(name).unwrap().global(a(2)).map_or_else(|| bad(&format!("no global variable {}", a(2))), |v| good(&format!("\"value\":{}", json(&v)))) }
                    }
                }
            }
            _ => bad(&format!("unknown command '{c}', try help")),
        }
    }

    // ---- TCP, bound to 127.0.0.1 only
    pub fn port(&self) -> u16 { self.port }
    pub fn connected(&self) -> usize { self.clients.len() }
    pub fn listen(&mut self, port: u16) -> Result<(), String> { self.close_port(); if port == 0 { return Err("port must be between 1 and 65535".into()); } let s = TcpListener::bind((Ipv4Addr::LOCALHOST, port)).map_err(|_| format!("port {port} is in use"))?; s.set_nonblocking(true).map_err(|e| e.to_string())?; self.srv = Some(s); self.port = port; self.say(&format!("control port open on 127.0.0.1:{port}")); Ok(()) }
    pub fn close_port(&mut self) { self.clients.clear(); self.srv = None; self.port = 0; }
    /// Serves the connections. Call often.
    pub fn poll(&mut self) {
        let Some(srv) = &self.srv else { return }; while let Ok((s, _)) = srv.accept() { if s.set_nonblocking(true).is_ok() { let _ = s.set_nodelay(true); self.clients.push(Client { s, inp: vec![], out: vec![], events: false, watch: vec![], gone: false }); } }
        let mut all = std::mem::take(&mut self.clients);
        for i in 0..all.len() {
            let c = &mut all[i]; let mut gone = false; let mut b = [0; 4096]; loop { match c.s.read(&mut b) { Ok(0) => { gone = true; break; } Ok(n) => c.inp.extend_from_slice(&b[..n]), Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break, Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {} Err(_) => { gone = true; break; } } if c.inp.len() > 1 << 20 { gone = true; break; } }
            while let Some(e) = all[i].inp.iter().position(|x| *x == b'\n') {
                let l: Vec<u8> = all[i].inp.drain(..=e).collect(); let l = String::from_utf8_lossy(&l).trim_end().to_string(); if l.is_empty() { continue; }
                if ["GET ", "POST ", "OPTIONS ", "PUT ", "HEAD "].iter().any(|h| l.starts_with(h)) { gone = true; break; } // refuse web pages that try to talk to the port
                let w = words(&l); let a = match w.first().map_or("", |s| s) { "events" => { all[i].events = w.get(1).is_none_or(|x| x != "off"); good("") } "watch" => match w.get(1).and_then(|n| self.sim.board.net(n)) { None => bad("no such net"), Some(n) => { all[i].watch.push((n, self.sim.volts(Some(n)))); good("") } }, "listen" => bad("already connected"), "quit" => { gone = true; break; } _ => { self.clients = all; let a = self.exec(&l); all = std::mem::take(&mut self.clients); a } };
                all[i].out.extend_from_slice(a.as_bytes()); all[i].out.push(b'\n');
            }
            let c = &mut all[i]; while !c.out.is_empty() { match c.s.write(&c.out) { Ok(n) if n > 0 => { c.out.drain(..n); } Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break, _ => { gone = true; break; } } } if c.out.len() > 8 << 20 { c.out.clear(); } c.gone = gone;
        }
        all.retain(|c| !c.gone); self.clients = all;
    }
    // ---- plugins
    pub fn load_plugin(&mut self, path: &str) -> Result<(), String> {
        let p = std::path::absolute(path).map_err(|e| e.to_string())?; let name = p.file_name().unwrap_or_default().to_string_lossy().into_owned();
        // SAFETY: loading native code is what the user asked for; the types match boardsim_plugin.h
        let (lib, init, step, serial, part, exit) = unsafe { let l = libloading::Library::new(&p).map_err(|e| format!("cannot load {path}: {e}"))?; let i = l.get::<unsafe extern "C" fn(*const c_void)>(b"bs_init\0").ok().map(|f| *f); let s = l.get::<StepFn>(b"bs_step\0").ok().map(|f| *f); let t = l.get::<SerialFn>(b"bs_serial\0").ok().map(|f| *f); let q = l.get::<PartFn>(b"bs_part\0").ok().map(|f| *f); let e = l.get::<ExitFn>(b"bs_exit\0").ok().map(|f| *f); (l, i, s, t, q, e) };
        if init.is_none() && step.is_none() && serial.is_none() && part.is_none() { return Err(format!("{name} exports none of the bs_ functions")); } if let Some(f) = init { enter(self, || unsafe { f(&API as *const BsApi as *const c_void) }); } if let Some(f) = part { self.parts.borrow_mut().push(f); } self.plugs.push(Plug { name: name.clone(), step, serial, exit, _lib: lib }); self.say(&format!("plugin {name} loaded")); Ok(())
    }
    pub fn load_plugin_folder(&mut self, d: &Path) { let Ok(r) = std::fs::read_dir(d) else { return }; for f in r.flatten().map(|f| f.path()) { if f.extension().is_some_and(|e| e == "dll" || e == "so") { if let Err(e) = self.load_plugin(&f.to_string_lossy()) { self.say(&e); } } } }
    pub fn unload_plugins(&mut self) { self.parts.borrow_mut().clear(); for g in std::mem::take(&mut self.plugs) { if let Some(f) = g.exit { enter(self, || unsafe { f() }); } } }
    pub fn plugin_names(&self) -> Vec<String> { self.plugs.iter().map(|g| g.name.clone()).collect() }
    pub fn net_name(&self, n: Net) -> &str { n.and_then(|n| self.sim.board.nets.get(n)).map_or("not connected", |s| s) }
}
impl Drop for Control { fn drop(&mut self) { self.unload_plugins(); } }
