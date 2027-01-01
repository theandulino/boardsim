//! Arduino C++ front end: preprocessor, parser and syntax tree.
use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub enum T { Void, Bool, I8, U8, I16, U16, I32, U32, I64, U64, F32, F64, Str, Ptr, Arr, St, Obj, Fun }
impl T { pub fn is_f(self) -> bool { matches!(self, T::F32 | T::F64) } pub fn is_i(self) -> bool { self >= T::Bool && self <= T::U64 } }
#[derive(Clone, Debug)]
pub struct Ty { pub k: T, pub rf: bool, pub el: Option<Rc<Ty>>, pub n: usize, pub sd: usize, pub cls: Rc<str> }
pub fn ty(k: T) -> Ty { Ty { k, rf: false, el: None, n: 0, sd: 0, cls: "".into() } }

pub type Slot = Rc<RefCell<V>>;
#[derive(Clone)]
pub enum Ptr { Null, Arr(Rc<Vec<Slot>>, i64), One(Slot) }
#[derive(Clone)]
pub enum V { Void, I(i64, T), F(f64, T), S(Rc<String>), P(Ptr), A(Rc<Vec<Slot>>), St(usize, Rc<Vec<Slot>>), O(Rc<Obj>), Fun(usize) }
/// state of a library object: cursor, text size, pixels ...
#[derive(Default)]
pub struct Gfx { pub cx: i64, pub cy: i64, pub sz: i64, pub col: i64, pub w: i64, pub h: i64, pub bright: i64, pub inv: bool, pub buf: Vec<u8>, pub temp: f64, pub key: String }
pub struct Obj { pub cls: Rc<str>, pub args: Vec<V>, pub st: RefCell<Gfx> }
pub fn slot(v: V) -> Slot { Rc::new(RefCell::new(v)) }
pub fn int(x: i64) -> V { V::I(x, T::I32) }
pub fn boolean(b: bool) -> V { V::I(b as i64, T::Bool) }
pub fn text(s: impl Into<String>) -> V { V::S(Rc::new(s.into())) }
pub fn wrap(x: i64, k: T) -> i64 { match k { T::Bool => (x != 0) as i64, T::I8 => x as i8 as i64, T::U8 => x as u8 as i64, T::I16 => x as i16 as i64, T::U16 => x as u16 as i64, T::I32 => x as i32 as i64, T::U32 => x as u32 as i64, _ => x } }

pub struct Er { pub line: u32, pub msg: String, pub restart: bool }
pub fn er<X>(line: u32, msg: impl Into<String>) -> Result<X, Er> { Err(Er { line, msg: msg.into(), restart: false }) }
type R<X> = Result<X, Er>;

// ---- syntax tree
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Target { None, Func(usize), Member(usize), Builtin(&'static str) }
pub struct Name { pub name: String, pub to: Cell<Target>, pub line: u32, sd: Option<usize>, args: Option<usize> }
pub struct E { pub line: u32, pub k: Ex }
pub type B = Box<E>;
pub enum Ex { Const(V), Local(usize, Ty), Global(usize, Ty), Un(char, B), Pre(char, B), Post(char, B), Bin(char, B, B), And(B, B), Or(B, B), Cond(B, B, B), Assign(B, B), OpAssign(char, B, B), Index(B, B), Field(B, String), Deref(B), Addr(B), Call(Rc<Name>, Vec<E>), CallVal(B, Vec<E>), Method(B, String, Vec<E>), Cast(Ty, Vec<E>), Init(Vec<E>), Lambda(usize), FnName(Rc<Name>), SizeT(Ty), SizeE(B), Comma(B, B) }
pub enum S { Expr(E), Decl { slot: usize, ty: Ty, init: Option<E>, line: u32 }, Static(usize), Group(Vec<S>), Block(Vec<S>), If(E, Box<S>, Option<Box<S>>), While(E, Box<S>), Do(Box<S>, E), For(Box<S>, Option<E>, Option<E>, Box<S>), Each { slot: usize, ty: Ty, list: E, body: Box<S> }, Switch(E, Vec<S>), Case(Option<i64>), Break, Continue, Return(Option<E>), Empty }
pub struct Param { pub name: String, pub ty: Ty, pub def: Option<E> }
pub struct Func { pub name: String, pub ret: Ty, pub par: Vec<Param>, pub body: Option<S>, pub slots: usize, pub owner: Option<usize> }
pub struct Field { pub name: String, pub ty: Ty, pub init: Option<E> }
#[derive(Default)]
pub struct Struct { pub name: String, pub fields: Vec<Field>, pub fns: HashMap<String, usize> }
pub struct Global { pub name: String, pub ty: Ty, pub init: Option<E>, pub local_static: bool }
#[derive(Default)]
pub struct Program { pub fns: Vec<Func>, pub ids: HashMap<String, usize>, pub sds: Vec<Struct>, pub globals: Vec<Global>, pub gid: HashMap<String, usize> }

// ---- tokens
#[derive(Clone, Copy, PartialEq, Debug)]
enum TT { Id, Num, Lit, Chr, Op, End }
#[derive(Clone)]
struct Tok { t: TT, s: Rc<str>, line: u32, v: V }
const OPS: [&str; 24] = ["<<=", ">>=", "...", "->", "++", "--", "<<", ">>", "<=", ">=", "==", "!=", "&&", "||", "+=", "-=", "*=", "/=", "%=", "&=", "|=", "^=", "::", "##"];
fn lex(s: &str, line: u32, comment: &mut bool) -> R<Vec<Tok>> {
    let b = s.as_bytes(); let (mut o, mut i): (Vec<Tok>, usize) = (vec![], 0); let n = b.len(); let id = |c: u8| c.is_ascii_alphanumeric() || c == b'_';
    while i < n {
        if *comment { match s[i..].find("*/") { None => return Ok(o), Some(e) => { i += e + 2; *comment = false; continue; } } }
        let c = b[i]; if c.is_ascii_whitespace() { i += 1; continue; } let next = b.get(i + 1).copied().unwrap_or(0);
        if c == b'/' && next == b'/' { break; } if c == b'/' && next == b'*' { *comment = true; i += 2; continue; }
        let mut push = |t, s: &str, v| o.push(Tok { t, s: s.into(), line, v });
        if c.is_ascii_alphabetic() || c == b'_' { let a = i; while i < n && id(b[i]) { i += 1; } push(TT::Id, &s[a..i], V::Void); continue; }
        if c.is_ascii_digit() || (c == b'.' && next.is_ascii_digit()) {
            let a = i; let (radix, skip) = match next { b'x' | b'X' if c == b'0' => (16, 2), b'b' | b'B' if c == b'0' => (2, 2), _ => (10, 0) }; i += skip; let mut fl = false;
            while i < n && (b[i] == b'\'' || if radix == 10 { b[i].is_ascii_digit() || matches!(b[i], b'.' | b'e' | b'E') || (matches!(b[i], b'+' | b'-') && matches!(b[i - 1], b'e' | b'E')) } else { b[i].is_ascii_hexdigit() }) { if radix == 10 && matches!(b[i], b'.' | b'e' | b'E') { fl = true; } i += 1; }
            let w = s[a + skip..i].replace('\'', ""); let (mut u, mut f) = (false, false); while i < n && matches!(b[i], b'u' | b'U' | b'l' | b'L' | b'f' | b'F') { match b[i] | 32 { b'u' => u = true, b'f' => f = true, _ => {} } i += 1; }
            let v = if fl || f { let x: f64 = w.parse().unwrap_or(0.0); if f { V::F(x as f32 as f64, T::F32) } else { V::F(x, T::F64) } } else { let r = if radix == 10 && w.len() > 1 && w.starts_with('0') { 8 } else { radix }; let x = u64::from_str_radix(&w, r).unwrap_or(0); V::I(x as i64, if x > 0xffff_ffff { T::I64 } else if u || x > 0x7fff_ffff { T::U32 } else { T::I32 }) };
            push(TT::Num, &s[a..i], v); continue;
        }
        if c == b'"' || c == b'\'' {
            let mut w: Vec<u8> = vec![]; i += 1;
            while i < n && b[i] != c { if b[i] == b'\\' && i + 1 < n { i += 1; match b[i] { b'n' => w.push(b'\n'), b'r' => w.push(b'\r'), b't' => w.push(b'\t'), b'0' => w.push(0), b'x' => { let mut x = 0u32; while i + 1 < n && b[i + 1].is_ascii_hexdigit() { i += 1; x = x * 16 + (b[i] as char).to_digit(16).unwrap_or(0); } w.push(x as u8); } e => w.push(e) } } else { w.push(b[i]); } i += 1; }
            if i >= n { return er(line, "missing closing quote"); } i += 1;
            if c == b'"' { push(TT::Lit, &String::from_utf8_lossy(&w), V::Void); } else { push(TT::Chr, "", V::I(w.first().map_or(0, |c| *c as i8 as i64), T::I8)); } continue;
        }
        if let Some(p) = OPS.iter().find(|p| b[i..].starts_with(p.as_bytes())) { push(TT::Op, p, V::Void); i += p.len(); continue; }
        let l = s[i..].chars().next().map_or(1, |c| c.len_utf8()); push(TT::Op, &s[i..i + l], V::Void); i += l;
    }
    Ok(o)
}
#[derive(Clone, Default)]
struct Macro { par: Option<Vec<Rc<str>>>, body: Vec<Tok> }
type Macros = HashMap<String, Macro>;
fn expand(inp: &[Tok], out: &mut Vec<Tok>, m: &Macros, hide: &HashSet<Rc<str>>, line: u32) {
    let mut i = 0;
    while i < inp.len() {
        let mut t = inp[i].clone(); if line > 0 { t.line = line; } i += 1;
        let Some(mc) = (t.t == TT::Id && !hide.contains(&t.s)).then(|| m.get(&*t.s)).flatten() else { out.push(t); continue };
        let mut h = hide.clone(); h.insert(t.s.clone());
        let Some(par) = &mc.par else { expand(&mc.body, out, m, &h, t.line); continue };
        if inp.get(i).is_none_or(|n| n.t != TT::Op || &*n.s != "(") { out.push(t); continue; }
        let (mut args, mut d) = (vec![vec![]], 1); i += 1;
        while i < inp.len() { let q = &inp[i]; i += 1; if q.t == TT::Op { match &*q.s { "(" => d += 1, ")" => { d -= 1; if d == 0 { break; } } "," if d == 1 => { args.push(vec![]); continue; } _ => {} } } args.last_mut().unwrap().push(q.clone()); }
        let mut b = vec![]; for q in &mc.body { match par.iter().position(|p| q.t == TT::Id && *p == q.s).and_then(|k| args.get(k)) { Some(a) => expand(a, &mut b, m, hide, t.line), None => b.push(q.clone()) } }
        expand(&b, out, m, &h, t.line);
    }
}
fn pp_expr(t: &[Tok], i: &mut usize, lvl: u8) -> i64 {
    let op = |i: usize, s: &str| t.get(i).is_some_and(|t| t.t == TT::Op && &*t.s == s);
    let mut a = if op(*i, "!") { *i += 1; (pp_expr(t, i, 9) == 0) as i64 } else if op(*i, "-") { *i += 1; -pp_expr(t, i, 9) } else if op(*i, "(") { *i += 1; let v = pp_expr(t, i, 0); *i += 1; v } else if *i < t.len() { let v = match t[*i].v { V::I(x, _) => x, _ => (&*t[*i].s == "true") as i64 }; *i += 1; if op(*i, "(") { let mut d = 0; loop { if op(*i, "(") { d += 1; } if op(*i, ")") { d -= 1; } *i += 1; if d == 0 || *i >= t.len() { break; } } } v } else { 0 };
    while *i < t.len() {
        let o = t[*i].s.clone(); let p = match &*o { "||" => 1, "&&" => 2, "==" | "!=" => 4, "<" | ">" | "<=" | ">=" => 5, "+" | "-" => 6, "*" | "/" => 7, _ => break }; if p <= lvl { break; } *i += 1; let b = pp_expr(t, i, p);
        a = match &*o { "||" => (a != 0 || b != 0) as i64, "&&" => (a != 0 && b != 0) as i64, "==" => (a == b) as i64, "!=" => (a != b) as i64, "<" => (a < b) as i64, ">" => (a > b) as i64, "<=" => (a <= b) as i64, ">=" => (a >= b) as i64, "+" => a.wrapping_add(b), "-" => a.wrapping_sub(b), "*" => a.wrapping_mul(b), _ => a.checked_div(b).unwrap_or(0) };
    }
    a
}
fn preprocess(src: &str, mut m: Macros) -> R<Vec<Tok>> {
    let (mut out, mut pend, mut st, mut com) = (vec![], vec![], Vec::<u8>::new(), false); let none = HashSet::new(); let lines: Vec<&str> = src.split('\n').collect(); let mut k = 0;
    while k < lines.len() {
        let l0 = k as u32 + 1; let mut l = lines[k].trim_end_matches('\r').to_string(); k += 1; let active = st.iter().all(|s| *s == 1);
        if com || !l.trim_start().starts_with('#') { if active { pend.extend(lex(&l, l0, &mut com)?); } continue; }
        while l.ends_with('\\') && k < lines.len() { l.pop(); l.push(' '); l += lines[k].trim_end_matches('\r'); k += 1; }
        expand(&pend, &mut out, &m, &none, 0); pend.clear();
        let d = l.trim_start()[1..].trim_start(); let z = d.find(|c: char| !c.is_ascii_alphabetic()).unwrap_or(d.len()); let (d, rest) = d.split_at(z);
        match d { "include" | "warning" | "pragma" | "line" => continue, "error" => { if active { return er(l0, format!("#error{rest}")); } continue; } _ => {} }
        let t = lex(rest, l0, &mut com)?;
        let truth = |t: &[Tok]| { let (mut u, mut w, mut i) = (vec![], vec![], 0); while i < t.len() { if &*t[i].s == "defined" { let par = t.get(i + 1).is_some_and(|x| &*x.s == "("); i += if par { 2 } else { 1 }; let on = t.get(i).is_some_and(|x| m.contains_key(&*x.s)); u.push(Tok { t: TT::Num, s: "".into(), line: l0, v: boolean(on) }); if par { i += 1; } } else { u.push(t[i].clone()); } i += 1; } expand(&u, &mut w, &m, &none, l0); pp_expr(&w, &mut 0, 0) != 0 };
        match d {
            "define" => if active && !t.is_empty() { let np = rest.find(&*t[0].s).unwrap_or(0) + t[0].s.len(); let mut mc = Macro::default(); let mut i = 1; if rest.as_bytes().get(np) == Some(&b'(') { let e = t.iter().position(|x| &*x.s == ")").unwrap_or(t.len() - 1); mc.par = Some(t[2.min(e)..e].iter().filter(|x| x.t == TT::Id).map(|x| x.s.clone()).collect()); i = e + 1; } mc.body = t[i.min(t.len())..].to_vec(); m.insert(t[0].s.to_string(), mc); },
            "undef" => if active && !t.is_empty() { m.remove(&*t[0].s); },
            "ifdef" | "ifndef" => { let on = t.first().is_some_and(|x| m.contains_key(&*x.s)); st.push(if active { (on == (d == "ifdef")) as u8 } else { 2 }); }
            "if" => { let v = if active { truth(&t) as u8 } else { 2 }; st.push(v); }
            "elif" => { let Some(x) = st.pop() else { return er(l0, "#elif without #if") }; let up = st.iter().all(|s| *s == 1); st.push(match x { 0 if up => truth(&t) as u8, 0 => 0, _ => 2 }); }
            "else" => { let Some(x) = st.last_mut() else { return er(l0, "#else without #if") }; *x = if *x == 0 { 1 } else { 2 }; }
            "endif" => if st.pop().is_none() { return er(l0, "#endif without #if"); },
            _ => {}
        }
    }
    expand(&pend, &mut out, &m, &none, 0); let line = lines.len() as u32; if !st.is_empty() { return er(line, "missing #endif"); }
    let mut j: Vec<Tok> = vec![]; for t in out { match j.last_mut() { Some(p) if t.t == TT::Lit && p.t == TT::Lit => p.s = format!("{}{}", p.s, t.s).into(), _ => j.push(t) } }
    j.push(Tok { t: TT::End, s: "end of file".into(), line, v: V::Void }); Ok(j)
}

// ---- parser
pub const LIBS: [&str; 13] = ["Preferences", "Servo", "HardwareSerial", "Adafruit_SSD1306", "Adafruit_SH1106G", "LiquidCrystal_I2C", "DHT", "OneWire", "DallasTemperature", "Adafruit_BME280", "Adafruit_BMP280", "Adafruit_NeoPixel", "TwoWire"];
const QUAL: [&str; 20] = ["const", "static", "volatile", "constexpr", "inline", "extern", "register", "IRAM_ATTR", "ICACHE_RAM_ATTR", "DRAM_ATTR", "RTC_DATA_ATTR", "PROGMEM", "unsigned", "signed", "struct", "enum", "mutable", "explicit", "const", "const"];
fn prim(s: &str) -> Option<T> { Some(match s { "void" => T::Void, "bool" | "boolean" => T::Bool, "char" | "int8_t" => T::I8, "byte" | "uint8_t" => T::U8, "short" | "int16_t" => T::I16, "uint16_t" | "word" => T::U16, "int" | "int32_t" | "long" | "gpio_num_t" | "esp_err_t" => T::I32, "uint32_t" | "size_t" | "uint" => T::U32, "int64_t" | "time_t" => T::I64, "uint64_t" => T::U64, "float" => T::F32, "double" => T::F64, "String" => T::Str, "auto" => T::Obj, _ => return None }) }
#[derive(Clone)]
enum Place { Local(usize), Static(usize) }
struct P { tk: Vec<Tok>, p: usize, out: Program, types: HashMap<String, Ty>, consts: HashMap<String, V>, late: Vec<Rc<Name>>, scope: Vec<HashMap<String, (Place, Ty)>>, slots: usize, max: usize, cur_sd: Option<usize> }

pub fn const_eval(e: &E) -> Option<V> {
    Some(match &e.k { Ex::Const(v) => v.clone(), Ex::Un('-', a) => match const_eval(a)? { V::I(x, k) => V::I(-x, if k < T::I32 { T::I32 } else { k }), V::F(x, k) => V::F(-x, k), _ => return None }, Ex::Cast(t, a) if a.len() == 1 && t.k.is_i() => match const_eval(&a[0])? { V::I(x, _) => V::I(wrap(x, t.k), t.k), V::F(x, _) => V::I(wrap(x as i64, t.k), t.k), _ => return None },
        Ex::Bin(op, a, b) => { let (V::I(x, _), V::I(y, _)) = (const_eval(a)?, const_eval(b)?) else { return None }; int(match op { '+' => x + y, '-' => x - y, '*' => x * y, '/' => x.checked_div(y)?, '%' => x.checked_rem(y)?, '&' => x & y, '|' => x | y, '^' => x ^ y, 'l' => x << (y & 63), 'r' => x >> (y & 63), _ => return None }) } _ => return None })
}
impl P {
    fn cur(&self) -> &Tok { &self.tk[self.p] }
    fn peek(&self, n: usize) -> &str { &self.tk[(self.p + n).min(self.tk.len() - 1)].s }
    fn line(&self) -> u32 { self.cur().line }
    fn is(&self, s: &str) -> bool { let t = self.cur(); matches!(t.t, TT::Op | TT::Id) && &*t.s == s }
    fn eat(&mut self, s: &str) -> bool { let b = self.is(s); if b { self.p += 1; } b }
    fn fail<X>(&self, m: impl Into<String>) -> R<X> { er(self.line(), m) }
    fn need(&mut self, s: &str) -> R<()> { if self.eat(s) { return Ok(()); } let mut l = self.line(); if self.p > 0 && self.tk[self.p - 1].line < l && (s == ";" || s == ")") { l = self.tk[self.p - 1].line; } er(l, format!("expected '{s}' before '{}'", self.cur().s)) }
    fn ident(&mut self, what: &str) -> R<String> { if self.cur().t != TT::Id { return self.fail(format!("expected {what}")); } self.p += 1; Ok(self.tk[self.p - 1].s.to_string()) }
    fn is_type(&self, i: usize) -> bool { let t = &self.tk[i.min(self.tk.len() - 1)]; t.t == TT::Id && (QUAL.contains(&&*t.s) || prim(&t.s).is_some() || self.types.contains_key(&*t.s) || LIBS.contains(&&*t.s)) }
    fn base(&mut self) -> R<(Ty, bool)> {
        let (mut t, mut any, mut uns, mut lng, mut st) = (ty(T::I32), false, false, 0, false);
        while self.cur().t == TT::Id {
            let s = self.cur().s.clone();
            match &*s { "unsigned" => { uns = true; any = true; } "signed" => any = true, "static" => st = true, "long" => { lng += 1; any = true; } q if QUAL.contains(&q) => {}
                x => if let Some(k) = prim(x) { if any && t.k != T::I32 && k != T::I32 { break; } if k != T::I32 || matches!(x, "int" | "int32_t") { t.k = k; } any = true; } else if any { break; } else if let Some(u) = self.types.get(x) { t = u.clone(); any = true; } else if LIBS.contains(&x) { t.k = T::Obj; t.cls = s.clone(); any = true; } else { break } }
            self.p += 1;
        }
        if !any { return self.fail(format!("unknown type '{}'", self.cur().s)); }
        if lng >= 2 && t.k == T::I32 { t.k = T::I64; } if uns { t.k = match t.k { T::I8 => T::U8, T::I16 => T::U16, T::I32 => T::U32, T::I64 => T::U64, k => k }; }
        Ok((t, st))
    }
    fn ptrs(&mut self, mut t: Ty) -> Ty { loop { if self.eat("*") { t = if t.k == T::I8 && !t.rf { ty(T::Str) } else { Ty { el: Some(Rc::new(t)), ..ty(T::Ptr) } }; } else if self.eat("&") || self.eat("&&") { t.rf = true; } else if !(self.eat("const") || self.eat("volatile")) { return t; } } }
    fn full(&mut self) -> R<Ty> { let (t, _) = self.base()?; Ok(self.ptrs(t)) }
    fn dims(&mut self, mut t: Ty) -> R<Ty> { let mut d = vec![]; while self.eat("[") { if self.is("]") { d.push(0); } else { let e = self.cond()?; let Some(V::I(n, _)) = const_eval(&e) else { return er(e.line, "a constant value is needed here") }; if !(0..=1_000_000).contains(&n) { return er(e.line, "this array size is not possible"); } d.push(n as usize); } self.need("]")?; } for n in d.into_iter().rev() { t = Ty { el: Some(Rc::new(t)), n, ..ty(T::Arr) }; } Ok(t) }
    fn new_slot(&mut self, n: &str, t: &Ty) -> usize { let s = self.slots; self.scope.last_mut().unwrap().insert(n.into(), (Place::Local(s), t.clone())); self.slots += 1; self.max = self.max.max(self.slots); s }

    fn expr(&mut self) -> R<E> { let mut a = self.assign()?; while self.is(",") { let line = self.line(); self.p += 1; let b = self.assign()?; a = E { line, k: Ex::Comma(a.into(), b.into()) }; } Ok(a) }
    fn val(&mut self) -> R<E> { if self.is("{") { self.init_list() } else { self.assign() } }
    fn assign(&mut self) -> R<E> {
        let a = self.cond()?; let line = a.line; if self.cur().t != TT::Op { return Ok(a); } if self.eat("=") { let b = self.val()?; return Ok(E { line, k: Ex::Assign(a.into(), b.into()) }); }
        let op = match &*self.cur().s { "+=" => '+', "-=" => '-', "*=" => '*', "/=" => '/', "%=" => '%', "&=" => '&', "|=" => '|', "^=" => '^', "<<=" => 'l', ">>=" => 'r', _ => return Ok(a) }; self.p += 1; let b = self.assign()?; Ok(E { line, k: Ex::OpAssign(op, a.into(), b.into()) })
    }
    fn cond(&mut self) -> R<E> { let a = self.bin(0)?; if !self.eat("?") { return Ok(a); } let line = a.line; let b = self.assign()?; self.need(":")?; let c = self.assign()?; Ok(E { line, k: Ex::Cond(a.into(), b.into(), c.into()) }) }
    fn bin(&mut self, lvl: u8) -> R<E> {
        let mut a = self.unary()?;
        loop {
            if self.cur().t != TT::Op { return Ok(a); } let (q, op) = match &*self.cur().s { "||" => (1, 'O'), "&&" => (2, 'A'), "|" => (3, '|'), "^" => (4, '^'), "&" => (5, '&'), "==" => (6, 'e'), "!=" => (6, 'n'), "<" => (7, '<'), ">" => (7, '>'), "<=" => (7, 'L'), ">=" => (7, 'G'), "<<" => (8, 'l'), ">>" => (8, 'r'), "+" => (9, '+'), "-" => (9, '-'), "*" => (10, '*'), "/" => (10, '/'), "%" => (10, '%'), _ => return Ok(a) };
            if q <= lvl { return Ok(a); } let line = self.line(); self.p += 1; let b = self.bin(q)?; let (x, y) = (Box::new(a), Box::new(b)); a = E { line, k: match op { 'O' => Ex::Or(x, y), 'A' => Ex::And(x, y), _ => Ex::Bin(op, x, y) } };
        }
    }
    fn unary(&mut self) -> R<E> {
        let line = self.line(); let mk = |k| Ok(E { line, k });
        if self.cur().t == TT::Op { let s = self.cur().s.clone(); match &*s {
            "!" | "-" | "~" | "+" => { self.p += 1; let e = self.unary()?; return mk(Ex::Un(s.chars().next().unwrap(), e.into())); } "++" | "--" => { self.p += 1; let e = self.unary()?; return mk(Ex::Pre(s.chars().next().unwrap(), e.into())); }
            "*" => { self.p += 1; let e = self.unary()?; return mk(Ex::Deref(e.into())); } "&" => { self.p += 1; let e = self.unary()?; return mk(Ex::Addr(e.into())); }
            "(" if self.is_type(self.p + 1) => { let q = self.p; self.p += 1; let t = self.full()?; if self.eat(")") { let e = self.unary()?; return mk(Ex::Cast(t, vec![e])); } self.p = q; } _ => {} } }
        if self.eat("sizeof") { self.need("(")?; let k = if self.is_type(self.p) { Ex::SizeT(self.full()?) } else { Ex::SizeE(self.expr()?.into()) }; self.need(")")?; return mk(k); }
        if self.is("static_cast") || self.is("reinterpret_cast") || self.is("const_cast") { self.p += 1; self.need("<")?; let t = self.full()?; self.need(">")?; self.need("(")?; let e = self.expr()?; self.need(")")?; return mk(Ex::Cast(t, vec![e])); }
        let e = self.primary()?; self.post(e)
    }
    fn args(&mut self) -> R<Vec<E>> { let mut a = vec![]; self.need("(")?; if self.eat(")") { return Ok(a); } loop { a.push(self.val()?); if !self.eat(",") { break; } } self.need(")")?; Ok(a) }
    fn post(&mut self, mut a: E) -> R<E> {
        loop { let line = self.line();
            let k = if self.eat("[") { let i = self.expr()?; self.need("]")?; Ex::Index(a.into(), i.into()) } else if self.is(".") || self.is("->") { self.p += 1; let f = self.ident("a name after '.'")?; if self.is("(") { let v = self.args()?; Ex::Method(a.into(), f, v) } else { Ex::Field(a.into(), f) } } else if self.is("++") || self.is("--") { self.p += 1; Ex::Post(if &*self.tk[self.p - 1].s == "++" { '+' } else { '-' }, a.into()) } else { return Ok(a); };
            a = E { line, k }; }
    }
    fn init_list(&mut self) -> R<E> { let line = self.line(); let mut v = vec![]; self.need("{")?; while !self.is("}") { if self.is(".") && self.tk[self.p + 1].t == TT::Id { self.p += 2; self.need("=")?; } v.push(self.val()?); if !self.eat(",") { break; } } self.need("}")?; Ok(E { line, k: Ex::Init(v) }) }
    fn primary(&mut self) -> R<E> {
        let t = self.cur().clone(); let line = t.line; let mk = |k| Ok(E { line, k });
        match t.t { TT::Num | TT::Chr => { self.p += 1; return mk(Ex::Const(t.v)); } TT::Lit => { self.p += 1; return mk(Ex::Const(text(&*t.s))); } _ => {} }
        if self.eat("(") { let e = self.expr()?; self.need(")")?; return Ok(e); }
        if self.eat("[") { while !self.eat("]") { if self.cur().t == TT::End { return self.fail("unfinished lambda"); } self.p += 1; } let par = if self.is("(") { self.params()? } else { vec![] }; while self.cur().t == TT::Id { self.p += 1; } let mut ret = ty(T::Obj); if self.eat("->") { ret = self.full()?; } self.out.fns.push(Func { name: "lambda".into(), ret, par, body: None, slots: 0, owner: None }); let id = self.out.fns.len() - 1; self.body(id)?; return mk(Ex::Lambda(id)); }
        if self.is("{") { return self.init_list(); } if t.t != TT::Id { return self.fail(format!("unexpected '{}'", t.s)); } let s = &*t.s;
        match s { "true" | "false" => { self.p += 1; return mk(Ex::Const(boolean(s == "true"))); } "nullptr" | "NULL" => { self.p += 1; return mk(Ex::Const(V::P(Ptr::Null))); } "F" if self.peek(1) == "(" => { self.p += 1; self.need("(")?; let e = self.expr()?; self.need(")")?; return Ok(e); } "this" => { self.p += 1; return mk(Ex::Addr(Box::new(E { line, k: Ex::Local(0, ty(T::St)) }))); } _ => {} }
        if let Some((pl, tt)) = self.scope.iter().rev().find_map(|m| m.get(s)).cloned() { self.p += 1; let n = E { line, k: match pl { Place::Local(i) => Ex::Local(i, tt), Place::Static(i) => Ex::Global(i, tt) } }; if self.is("(") { let a = self.args()?; return mk(Ex::CallVal(n.into(), a)); } return Ok(n); }
        if let Some(sd) = self.cur_sd { if self.out.sds[sd].fields.iter().any(|f| f.name == s) { self.p += 1; return mk(Ex::Field(Box::new(E { line, k: Ex::Local(0, ty(T::St)) }), s.into())); } }
        if self.peek(1) == "::" { self.p += 2; return self.primary(); }
        if self.is_type(self.p) { let (tt, _) = self.base()?; let a = if self.is("{") { vec![self.init_list()?] } else { self.args()? }; return mk(Ex::Cast(tt, a)); }
        self.p += 1;
        if self.is("(") { let a = self.args()?; let n = Rc::new(Name { name: s.into(), to: Cell::new(Target::None), line, sd: self.cur_sd, args: Some(a.len()) }); self.late.push(n.clone()); return mk(Ex::Call(n, a)); }
        if let Some(g) = self.out.gid.get(s) { return mk(Ex::Global(*g, self.out.globals[*g].ty.clone())); } if let Some(c) = self.consts.get(s) { return mk(Ex::Const(c.clone())); }
        let n = Rc::new(Name { name: s.into(), to: Cell::new(Target::None), line, sd: None, args: None }); self.late.push(n.clone()); mk(Ex::FnName(n))
    }
    fn guess(&self, e: &E) -> Ty { match &e.k { Ex::Const(v) => match v { V::I(_, k) | V::F(_, k) => ty(*k), V::S(_) => ty(T::Str), _ => ty(T::I32) }, Ex::Local(_, t) | Ex::Global(_, t) | Ex::Cast(t, _) => Ty { rf: false, ..t.clone() }, Ex::Lambda(_) | Ex::FnName(_) => ty(T::Fun), Ex::Bin(_, a, b) => { let (x, y) = (self.guess(a), self.guess(b)); if x.k.is_f() || !y.k.is_f() { x } else { y } } Ex::Index(a, _) => self.guess(a).el.map_or(ty(T::I32), |t| (*t).clone()), Ex::Call(n, _) => self.out.ids.get(&n.name).map_or(ty(if matches!(&*n.name, "millis" | "micros") { T::U32 } else if matches!(&*n.name, "sqrt" | "pow" | "sin" | "cos") { T::F64 } else { T::I32 }), |f| self.out.fns[*f].ret.clone()), _ => ty(T::I32) } }
    fn decl(&mut self, global: bool) -> R<S> {
        let (b, st) = self.base()?; let mut g = vec![]; if self.eat(";") { return Ok(S::Group(g)); }
        loop {
            let t = self.ptrs(b.clone()); let line = self.line(); let nm = self.ident("a variable name")?; let mut t = self.dims(t)?;
            let init = if self.eat("=") { Some(self.val()?) } else if self.is("{") { Some(self.init_list()?) } else if self.is("(") { let mut a = self.args()?; Some(if matches!(t.k, T::St | T::Obj) || a.len() != 1 { E { line, k: Ex::Cast(t.clone(), a) } } else { a.remove(0) }) } else { None };
            if t.k == T::Arr && t.n == 0 { t.n = match init.as_ref().map(|e| &e.k) { Some(Ex::Init(v)) => v.len(), Some(Ex::Const(V::S(s))) => s.len() + 1, _ => 0 }; }
            if t.k == T::Obj && t.cls.is_empty() { if let Some(e) = &init { t = Ty { rf: t.rf, ..self.guess(e) }; } }
            if global || st { let id = self.out.globals.len(); if global { if self.out.gid.contains_key(&nm) { return er(line, format!("'{nm}' is defined twice")); } self.out.gid.insert(nm.clone(), id); } else { self.scope.last_mut().unwrap().insert(nm.clone(), (Place::Static(id), t.clone())); g.push(S::Static(id)); } self.out.globals.push(Global { name: nm, ty: t, init, local_static: !global }); } else { let slot = self.new_slot(&nm, &t); g.push(S::Decl { slot, ty: t, init, line }); }
            if !self.eat(",") { break; }
        }
        self.need(";")?; Ok(S::Group(g))
    }
    fn stmt(&mut self) -> R<S> {
        if self.is("{") { return Ok(S::Block(self.block()?)); } if self.eat(";") { return Ok(S::Empty); }
        if self.eat("if") { self.eat("constexpr"); self.need("(")?; let c = self.expr()?; self.need(")")?; let a = self.stmt()?; let b = if self.eat("else") { Some(Box::new(self.stmt()?)) } else { None }; return Ok(S::If(c, a.into(), b)); }
        if self.eat("while") { self.need("(")?; let c = self.expr()?; self.need(")")?; let b = self.stmt()?; return Ok(S::While(c, b.into())); }
        if self.eat("do") { let b = self.stmt()?; self.need("while")?; self.need("(")?; let c = self.expr()?; self.need(")")?; self.need(";")?; return Ok(S::Do(b.into(), c)); }
        if self.eat("for") {
            self.need("(")?; self.scope.push(HashMap::new()); let sv = self.slots; let a;
            if self.is_type(self.p) { let q = self.p; let mut t = self.full()?; if self.cur().t == TT::Id && self.peek(1) == ":" { let nm = self.ident("")?; self.p += 1; let list = self.expr()?; self.need(")")?; if t.k == T::Obj { let rf = t.rf; t = self.guess(&list).el.map_or(ty(T::I32), |t| (*t).clone()); t.rf = rf; } let slot = self.new_slot(&nm, &t); let body = self.stmt()?.into(); self.scope.pop(); self.slots = sv; return Ok(S::Each { slot, ty: t, list, body }); } self.p = q; a = self.decl(false)?; } else if self.eat(";") { a = S::Empty; } else { a = S::Expr(self.expr()?); self.need(";")?; }
            let c = if self.is(";") { None } else { Some(self.expr()?) }; self.need(";")?; let d = if self.is(")") { None } else { Some(self.expr()?) }; self.need(")")?; let b = self.stmt()?; self.scope.pop(); self.slots = sv; return Ok(S::For(a.into(), c, d, b.into()));
        }
        if self.eat("switch") { self.need("(")?; let c = self.expr()?; self.need(")")?; return Ok(S::Switch(c, self.block()?)); }
        if self.eat("case") { let e = self.cond()?; self.need(":")?; let Some(V::I(x, _)) = const_eval(&e) else { return er(e.line, "a constant value is needed here") }; return Ok(S::Case(Some(x))); } if self.is("default") && self.peek(1) == ":" { self.p += 2; return Ok(S::Case(None)); }
        if self.eat("break") { self.need(";")?; return Ok(S::Break); } if self.eat("continue") { self.need(";")?; return Ok(S::Continue); } if self.eat("return") { let e = if self.is(";") { None } else { Some(self.val_expr()?) }; self.need(";")?; return Ok(S::Return(e)); }
        if self.is("goto") || self.is("try") || self.is("asm") { return self.fail(format!("'{}' is not supported in the simulator", self.cur().s)); }
        if self.is_type(self.p) && self.peek(1) != "(" && self.peek(1) != "::" { return self.decl(false); } let e = self.expr()?; self.need(";")?; Ok(S::Expr(e))
    }
    fn val_expr(&mut self) -> R<E> { if self.is("{") { self.init_list() } else { self.expr() } }
    fn block(&mut self) -> R<Vec<S>> { self.need("{")?; self.scope.push(HashMap::new()); let sv = self.slots; let mut v = vec![]; while !self.eat("}") { if self.cur().t == TT::End { return self.fail("missing '}' at the end of the file"); } v.push(self.stmt()?); } self.scope.pop(); self.slots = sv; Ok(v) }
    fn params(&mut self) -> R<Vec<Param>> {
        let mut v = vec![]; self.need("(")?; if self.is("void") && self.peek(1) == ")" { self.p += 1; }
        while !self.is(")") { let mut t = self.full()?; let mut name = String::new(); if self.eat("(") { self.need("*")?; name = self.ident("a name")?; self.need(")")?; let mut d = 0; loop { if self.is("(") { d += 1; } if self.is(")") { d -= 1; } if self.cur().t == TT::End { return self.fail("missing ')'"); } self.p += 1; if d == 0 { break; } } t = ty(T::Fun); } else { if self.cur().t == TT::Id { name = self.ident("")?; } if self.is("[") { let a = self.dims(t)?; t = Ty { el: a.el, ..ty(T::Ptr) }; } } let def = if self.eat("=") { Some(self.assign()?) } else { None }; v.push(Param { name, ty: t, def }); if !self.eat(",") { break; } }
        self.need(")")?; Ok(v)
    }
    fn body(&mut self, id: usize) -> R<()> {
        let keep = (std::mem::take(&mut self.scope), self.slots, self.max); self.scope = vec![HashMap::new()]; self.slots = self.out.fns[id].owner.is_some() as usize; self.max = self.slots;
        let par: Vec<(String, Ty)> = self.out.fns[id].par.iter().map(|q| (q.name.clone(), q.ty.clone())).collect(); for (n, t) in par { self.new_slot(&n, &t); } let b = self.block()?; let f = &mut self.out.fns[id]; f.body = Some(S::Block(b)); f.slots = self.max; (self.scope, self.slots, self.max) = keep; Ok(())
    }
    fn skip_body(&mut self) -> R<()> { let mut q = 0; loop { if self.is("{") { q += 1; } if self.is("}") { q -= 1; } if self.cur().t == TT::End { return self.fail("missing '}'"); } self.p += 1; if q == 0 { return Ok(()); } } }
    fn struct_def(&mut self, typedef: bool) -> R<()> {
        self.p += 1; let nm = if self.cur().t == TT::Id { self.ident("")? } else { String::new() }; while !self.eat("{") { self.p += 1; } let id = self.out.sds.len(); self.out.sds.push(Struct { name: nm.clone(), ..Default::default() }); let st = Ty { sd: id, ..ty(T::St) }; if !nm.is_empty() { self.types.insert(nm.clone(), st.clone()); } let mut bodies = vec![];
        'm: while !self.eat("}") {
            if self.cur().t == TT::End { return self.fail("missing '}'"); } if (self.is("public") || self.is("private") || self.is("protected")) && self.peek(1) == ":" { self.p += 2; continue; } if !nm.is_empty() && self.is(&nm) && self.peek(1) == "(" { return self.fail("constructors are not supported in the simulator"); }
            let (b, _) = self.base()?; if self.eat(";") { continue; }
            loop { let t = self.ptrs(b.clone()); let fname = self.ident("a name")?; if self.is("(") { let par = self.params()?; self.eat("const"); let fi = self.out.fns.len(); self.out.fns.push(Func { name: format!("{nm}.{fname}"), ret: t, par, body: None, slots: 0, owner: Some(id) }); self.out.sds[id].fns.insert(fname, fi); if self.is("{") { bodies.push((fi, self.p)); self.skip_body()?; } else { self.need(";")?; } continue 'm; } let t = self.dims(t)?; let init = if self.eat("=") { Some(self.val()?) } else if self.is("{") { Some(self.init_list()?) } else { None }; self.out.sds[id].fields.push(Field { name: fname, ty: t, init }); if !self.eat(",") { break; } }
            self.need(";")?;
        }
        let back = self.p; let cs = self.cur_sd.replace(id); for (fi, at) in bodies { self.p = at; self.body(fi)?; } self.p = back; self.cur_sd = cs;
        while !self.is(";") { let v = self.ident("a name")?; let t = self.dims(st.clone())?; if typedef { self.types.insert(v, t); } else { let init = if self.eat("=") || self.is("{") { Some(self.init_list()?) } else { None }; self.out.gid.insert(v.clone(), self.out.globals.len()); self.out.globals.push(Global { name: v, ty: t, init, local_static: false }); } if !self.eat(",") { break; } } self.need(";")
    }
    fn enum_def(&mut self, typedef: bool) -> R<()> {
        self.p += 1; let _ = self.eat("class") || self.eat("struct"); if self.cur().t == TT::Id { let n = self.ident("")?; self.types.insert(n, ty(T::I32)); } if self.eat(":") { self.base()?; }
        if self.eat("{") { let mut v = 0; while !self.is("}") { let n = self.ident("a name in enum")?; if self.eat("=") { let e = self.cond()?; let Some(V::I(x, _)) = const_eval(&e) else { return er(e.line, "a constant value is needed here") }; v = x; } self.consts.insert(n, int(v)); v += 1; if !self.eat(",") { break; } } self.need("}")?; }
        while !self.is(";") { let n = self.ident("a name")?; if typedef { self.types.insert(n, ty(T::I32)); } else { let init = if self.eat("=") { Some(self.assign()?) } else { None }; self.out.gid.insert(n.clone(), self.out.globals.len()); self.out.globals.push(Global { name: n, ty: ty(T::I32), init, local_static: false }); } if !self.eat(",") { break; } } self.need(";")
    }
    fn program(&mut self) -> R<()> {
        while self.cur().t != TT::End {
            if self.eat(";") { continue; } if self.is("using") || self.is("namespace") { while !self.is(";") && self.cur().t != TT::End { self.p += 1; } continue; } if self.is("template") { return self.fail("templates are not supported in the simulator"); } if self.is("extern") && self.tk[self.p + 1].t == TT::Lit { return self.fail("extern \"C\" blocks are not supported in the simulator"); }
            if self.is("typedef") { self.p += 1; if self.is("struct") && (self.peek(1) == "{" || self.peek(2) == "{") { self.struct_def(true)?; } else if self.is("enum") { self.enum_def(true)?; } else { let t = self.full()?; let n = self.ident("a name")?; self.types.insert(n, t); self.need(";")?; } continue; }
            if self.is("enum") { self.enum_def(false)?; continue; } if self.is("struct") || self.is("class") { if self.peek(1) == "{" || self.peek(2) == "{" || self.peek(2) == ":" { self.struct_def(false)?; continue; } if self.peek(2) == ";" { self.p += 3; continue; } }
            let q = self.p; let t = self.full()?; while self.cur().t == TT::Id && QUAL.contains(&&*self.cur().s) { self.p += 1; } if self.cur().t != TT::Id { return self.fail(format!("unexpected '{}'", self.cur().s)); } let line = self.line(); let nm = self.ident("")?;
            if !(self.is("(") && (self.peek(1) == ")" || self.is_type(self.p + 1))) { self.p = q; self.decl(true)?; continue; }
            let mut par = self.params()?; while self.cur().t == TT::Id && QUAL.contains(&&*self.cur().s) { self.p += 1; } let key = match self.out.ids.get(&nm) { Some(i) if self.out.fns[*i].par.len() != par.len() => format!("{nm}/{}", par.len()), _ => nm.clone() };
            let id = match self.out.ids.get(&key).copied() { Some(i) => { if self.out.fns[i].body.is_some() { if self.is("{") { return er(line, format!("function '{nm}' is defined twice")); } self.need(";")?; continue; } for (n, o) in par.iter_mut().zip(self.out.fns[i].par.iter_mut()) { if n.def.is_none() { n.def = o.def.take(); } } i } None => { self.out.fns.push(Func { name: nm.clone(), ret: t.clone(), par: vec![], body: None, slots: 0, owner: None }); self.out.fns.len() - 1 } };
            self.out.ids.insert(key, id); let f = &mut self.out.fns[id]; f.par = par; f.ret = t; if self.eat(";") { continue; } self.body(id)?;
        }
        for n in &self.late {
            let member = n.sd.and_then(|s| self.out.sds[s].fns.get(&n.name)).copied(); let Some(cnt) = n.args else { match self.out.ids.get(&n.name) { Some(f) => n.to.set(Target::Func(*f)), None => return er(n.line, format!("'{}' is not declared", n.name)) } continue };
            let f = if let Some(m) = member { n.to.set(Target::Member(m)); m } else if let Some(f) = self.out.ids.get(&format!("{}/{cnt}", n.name)).or(self.out.ids.get(&n.name)) { n.to.set(Target::Func(*f)); *f } else if let Some(b) = crate::mcu::builtin(&n.name) { n.to.set(Target::Builtin(b)); continue } else { return er(n.line, format!("'{}' is not known. Either it is misspelled or the simulator has no model for it", n.name)) };
            let f = &self.out.fns[f]; let (mx, mn) = (f.par.len(), f.par.iter().filter(|p| p.def.is_none()).count()); if cnt > mx || cnt < mn { return er(n.line, format!("'{}' takes {mx} values, but gets {cnt}", n.name)); } if f.body.is_none() { return er(n.line, format!("'{}' is declared, but has no body", n.name)); }
        }
        if !self.out.ids.contains_key("setup") || !self.out.ids.contains_key("loop") { return er(1, "a sketch needs setup() and loop()"); } Ok(())
    }
}
/// `avr`: pin names of an Arduino Uno instead of an ESP32
pub fn compile(src: &str, avr: bool) -> R<Program> {
    let mut m = Macros::new(); for (n, v) in [("ESP32", 1), ("ARDUINO", 10819), ("ARDUINO_ARCH_ESP32", 1), ("ESP_ARDUINO_VERSION_MAJOR", 3), ("BOARDSIM", 1)] { m.insert(n.into(), Macro { par: None, body: vec![Tok { t: TT::Num, s: "".into(), line: 0, v: int(v) }] }); }
    let tk = preprocess(src, m)?; let mut c: HashMap<String, V> = HashMap::new();
    for (n, v) in [("HIGH", 1), ("LOW", 0), ("INPUT", 1), ("OUTPUT", 3), ("INPUT_PULLUP", 5), ("INPUT_PULLDOWN", 9), ("RISING", 1), ("FALLING", 2), ("CHANGE", 3), ("DEC", 10), ("HEX", 16), ("OCT", 8), ("BIN", 2), ("ADC_0db", 0), ("ADC_2_5db", 1), ("ADC_6db", 2), ("ADC_11db", 3), ("ADC_ATTEN_DB_11", 3), ("SERIAL_8N1", 0x800001c), ("MSBFIRST", 1), ("LSBFIRST", 0), ("SSD1306_SWITCHCAPVCC", 2), ("SSD1306_WHITE", 1), ("SSD1306_BLACK", 0), ("SSD1306_INVERSE", 2), ("SH110X_WHITE", 1), ("SH110X_BLACK", 0), ("WHITE", 1), ("BLACK", 0), ("INVERSE", 2), ("DHT11", 11), ("DHT22", 22), ("DHT21", 21), ("AM2302", 22), ("NEO_GRB", 0x52), ("NEO_RGB", 6), ("NEO_KHZ800", 0), ("NEO_KHZ400", 256), ("DEVICE_DISCONNECTED_C", -127), ("LED_BUILTIN", if avr { 13 } else { 2 }), ("INT_MAX", i32::MAX as i64), ("INT32_MAX", i32::MAX as i64), ("INT16_MAX", 32767), ("UINT16_MAX", 65535), ("UINT8_MAX", 255)] { c.insert(n.into(), int(v)); }
    c.insert("UINT32_MAX".into(), V::I(u32::MAX as i64, T::U32)); for i in 0..16 { c.insert(format!("A{i}"), int(if avr { 14 + i } else { i })); c.insert(format!("D{i}"), int(i)); for q in 0..8u8 { c.insert(format!("P{}{i}", (b'A' + q) as char), int(q as i64 * 16 + i)); } } for i in 0..49 { c.insert(format!("GPIO_NUM_{i}"), int(i)); }
    use std::f64::consts::*; for (n, v) in [("PI", PI), ("TWO_PI", TAU), ("HALF_PI", FRAC_PI_2), ("DEG_TO_RAD", PI / 180.0), ("RAD_TO_DEG", 180.0 / PI)] { c.insert(n.into(), V::F(v, T::F64)); }
    let mut p = P { tk, p: 0, out: Program::default(), types: HashMap::new(), consts: c, late: vec![], scope: vec![], slots: 0, max: 0, cur_sd: None };
    for s in ["Serial", "Serial1", "Serial2", "Serial0", "ESP", "EEPROM", "Wire"] { p.out.gid.insert(s.into(), p.out.globals.len()); p.out.globals.push(Global { name: s.into(), ty: Ty { cls: s.into(), ..ty(T::Obj) }, init: None, local_static: false }); }
    p.program()?; Ok(p.out)
}

/// Reads a sketch: a single file, or a folder / .ino with all .ino, .cpp and .h files next to it.
pub fn read_sketch(path: &str) -> std::io::Result<String> {
    let p = std::path::Path::new(path); let dir = if p.is_dir() { p } else { let s = String::from_utf8_lossy(&std::fs::read(p)?).into_owned(); if (s.contains("loop") && s.contains("setup")) || p.extension().is_none_or(|e| e != "ino") { return Ok(s); } p.parent().unwrap_or(p) };
    let mut f: Vec<_> = std::fs::read_dir(dir)?.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| ["h", "hpp", "ino", "cpp"].iter().any(|x| e == *x))).collect(); f.sort_by_key(|p| (!p.extension().is_some_and(|e| e == "h" || e == "hpp"), p.clone()));
    let mut o = String::new(); for p in f { o += &format!("// ---- {}\n{}\n", p.file_name().unwrap_or_default().to_string_lossy(), String::from_utf8_lossy(&std::fs::read(&p)?)); } Ok(o)
}
