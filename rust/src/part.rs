//! Part types, their terminals and parameters.
use std::collections::BTreeMap;

pub struct ParamDef { pub key: &'static str, pub label: &'static str, pub unit: &'static str, pub def: f64, pub lo: f64, pub hi: f64 }
pub struct KindInfo { pub name: &'static str, pub terms: &'static [&'static str], pub params: &'static [ParamDef] }

#[derive(Clone, Copy, PartialEq, Eq, Debug, PartialOrd, Ord)]
pub enum Kind { Unknown, Ignored, Connector, Resistor, Link, Capacitor, Inductor, Diode, Zener, Led, Nmos, Pmos, Npn, Pnp, Fuse, Switch, Ldo, Buck, HalfBridge, OpAmp, Mcu, Battery, Motor, Load, Signal, Remote, Oled, Lcd, Dht, Ds18b20, Bme280, Sonar, Pot, Ldr, Ntc, Pir, Analog, Servo, Buzzer, NeoPixel, Plugin }
impl Kind {
    pub const ALL: [Kind; 41] = [Kind::Unknown, Kind::Ignored, Kind::Connector, Kind::Resistor, Kind::Link, Kind::Capacitor, Kind::Inductor, Kind::Diode, Kind::Zener, Kind::Led, Kind::Nmos, Kind::Pmos, Kind::Npn, Kind::Pnp, Kind::Fuse, Kind::Switch, Kind::Ldo, Kind::Buck, Kind::HalfBridge, Kind::OpAmp, Kind::Mcu, Kind::Battery, Kind::Motor, Kind::Load, Kind::Signal, Kind::Remote, Kind::Oled, Kind::Lcd, Kind::Dht, Kind::Ds18b20, Kind::Bme280, Kind::Sonar, Kind::Pot, Kind::Ldr, Kind::Ntc, Kind::Pir, Kind::Analog, Kind::Servo, Kind::Buzzer, Kind::NeoPixel, Kind::Plugin];
    pub fn info(self) -> &'static KindInfo { &INFO[self as usize] }
    pub fn by_name(n: &str) -> Option<Kind> { Kind::ALL.into_iter().find(|k| k.info().name.eq_ignore_ascii_case(n)) }
}
const fn p(key: &'static str, label: &'static str, unit: &'static str, def: f64, lo: f64, hi: f64) -> ParamDef { ParamDef { key, label, unit, def, lo, hi } }
static INFO: [KindInfo; 41] = [
    KindInfo { name: "Unknown", terms: &[], params: &[] },
    KindInfo { name: "Ignored", terms: &[], params: &[] },
    KindInfo { name: "Connector", terms: &[], params: &[] },
    KindInfo { name: "Resistor", terms: &["1", "2"], params: &[p("r", "Resistance", "Ohm", 1000.0, 0.0001, 1000000000.0), p("pmax", "Rated power", "W", 0.1, 0.0, 100.0), p("rth", "Heating", "K/W", 250.0, 1.0, 2000.0)] },
    KindInfo { name: "Link", terms: &["1", "2"], params: &[p("r", "Resistance", "Ohm", 0.01, 0.0001, 1000.0)] },
    KindInfo { name: "Capacitor", terms: &["+", "-"], params: &[p("c", "Capacitance", "F", 1e-07, 1e-13, 10.0), p("vmax", "Rated voltage (0 = unknown)", "V", 0.0, 0.0, 1000.0)] },
    KindInfo { name: "Inductor", terms: &["1", "2"], params: &[p("l", "Inductance", "H", 1e-05, 1e-09, 10.0), p("r", "Winding resistance", "Ohm", 0.03, 0.0001, 1000.0), p("rth", "Heating", "K/W", 80.0, 1.0, 2000.0)] },
    KindInfo { name: "Diode", terms: &["A", "K"], params: &[p("vf", "Forward voltage at 1 A", "V", 0.75, 0.1, 5.0), p("rth", "Heating", "K/W", 150.0, 1.0, 2000.0)] },
    KindInfo { name: "Zener", terms: &["A", "K"], params: &[p("vz", "Breakdown voltage", "V", 5.1, 1.0, 400.0), p("vf", "Forward voltage at 1 A", "V", 0.9, 0.1, 5.0), p("rth", "Heating", "K/W", 200.0, 1.0, 2000.0)] },
    KindInfo { name: "LED", terms: &["A", "K"], params: &[p("vf", "Forward voltage at 10 mA", "V", 2.0, 1.0, 5.0), p("imax", "Maximum current", "A", 0.03, 0.001, 20.0), p("rth", "Heating", "K/W", 300.0, 1.0, 2000.0)] },
    KindInfo { name: "NMOS", terms: &["G", "D", "S"], params: &[p("vth", "Threshold voltage", "V", 1.5, 0.2, 10.0), p("ron", "On resistance", "Ohm", 0.03, 0.0001, 100.0), p("rth", "Heating", "K/W", 150.0, 1.0, 2000.0)] },
    KindInfo { name: "PMOS", terms: &["G", "D", "S"], params: &[p("vth", "Threshold voltage (positive)", "V", 1.5, 0.2, 10.0), p("ron", "On resistance", "Ohm", 0.03, 0.0001, 100.0), p("rth", "Heating", "K/W", 150.0, 1.0, 2000.0)] },
    KindInfo { name: "NPN", terms: &["B", "C", "E"], params: &[p("hfe", "Current gain", "", 200.0, 1.0, 50000.0), p("rth", "Heating", "K/W", 300.0, 1.0, 2000.0)] },
    KindInfo { name: "PNP", terms: &["B", "C", "E"], params: &[p("hfe", "Current gain", "", 200.0, 1.0, 50000.0), p("rth", "Heating", "K/W", 300.0, 1.0, 2000.0)] },
    KindInfo { name: "Fuse", terms: &["1", "2"], params: &[p("amp", "Rated current", "A", 1.0, 0.01, 200.0), p("r", "Resistance", "Ohm", 0.008, 0.0001, 100.0)] },
    KindInfo { name: "Switch", terms: &["1", "2"], params: &[p("on", "Closed", "", 0.0, 0.0, 1.0), p("spring", "Springs back when released", "", 1.0, 0.0, 1.0)] },
    KindInfo { name: "LDO", terms: &["IN", "OUT", "GND", "EN"], params: &[p("vout", "Output voltage", "V", 3.3, 0.5, 60.0), p("drop", "Dropout", "V", 0.25, 0.0, 5.0), p("ilim", "Current limit", "A", 0.8, 0.01, 20.0), p("rth", "Heating", "K/W", 90.0, 1.0, 2000.0)] },
    KindInfo { name: "Buck", terms: &["IN", "SW", "FB", "GND", "EN"], params: &[p("vref", "Voltage at the feedback pin", "V", 0.8, 0.2, 60.0), p("ilim", "Current limit", "A", 2.0, 0.01, 50.0), p("vmin", "Minimum input", "V", 3.8, 0.0, 60.0), p("eff", "Efficiency", "", 0.88, 0.3, 1.0), p("rth", "Heating", "K/W", 90.0, 1.0, 2000.0)] },
    KindInfo { name: "HalfBridge", terms: &["VS", "OUT", "GND", "IN", "INH", "IS"], params: &[p("ron", "On resistance", "Ohm", 0.006, 0.0001, 10.0), p("ratio", "Current sense ratio", "", 19500.0, 100.0, 1000000.0), p("ios", "Sense offset", "A", 0.00017, 0.0, 0.01), p("uv", "Undervoltage off", "V", 4.5, 0.0, 60.0), p("ilim", "Current limit", "A", 55.0, 1.0, 500.0), p("rth", "Heating", "K/W", 30.0, 1.0, 2000.0)] },
    KindInfo { name: "OpAmp", terms: &["A+", "A-", "A out", "V+", "V-", "B+", "B-", "B out", "C+", "C-", "C out", "D+", "D-", "D out"], params: &[p("gbw", "Gain bandwidth", "Hz", 1000000.0, 1000.0, 1000000000.0), p("swing", "Distance to the rails", "V", 0.05, 0.0, 3.0)] },
    KindInfo { name: "MCU", terms: &["VDD", "GND", "EN"], params: &[p("ma", "Own consumption", "mA", 30.0, 0.0, 1000.0), p("vmin", "Minimum supply", "V", 2.8, 1.0, 5.0), p("adc", "ADC full scale (0 = supply)", "V", 2.5, 0.0, 6.0), p("bits", "ADC resolution", "bit", 12.0, 8.0, 16.0)] },
    KindInfo { name: "Battery", terms: &["+", "-"], params: &[p("v", "Voltage", "V", 12.0, -60.0, 400.0), p("r", "Internal resistance", "Ohm", 0.02, 0.001, 1000.0), p("on", "Connected", "", 1.0, 0.0, 1.0)] },
    KindInfo { name: "Motor", terms: &["A", "B"], params: &[p("r", "Winding resistance", "Ohm", 1.2, 0.001, 1000.0), p("l", "Inductance", "H", 0.0003, 1e-07, 1.0), p("ke", "Motor constant", "V s/rad", 0.0058, 1e-05, 10.0), p("jr", "Inertia", "kg m2", 2e-06, 1e-09, 1.0), p("load", "Load torque", "N m", 0.004, 0.0, 100.0), p("jam", "Jammed", "", 0.0, 0.0, 1.0), p("rth", "Heating", "K/W", 15.0, 0.1, 2000.0)] },
    KindInfo { name: "Load", terms: &["+", "-"], params: &[p("amp", "Current draw", "A", 0.1, 0.0, 500.0)] },
    KindInfo { name: "Signal", terms: &["OUT", "GND"], params: &[p("amp", "High level", "V", 3.3, -60.0, 60.0), p("freq", "Frequency", "Hz", 50.0, 0.01, 1000000.0), p("pulse", "Pulse width (0 = use duty)", "us", 1500.0, 0.0, 1000000.0), p("duty", "Duty", "", 0.5, 0.0, 1.0), p("on", "Running", "", 1.0, 0.0, 1.0)] },
    KindInfo { name: "Remote", terms: &["VCC", "DATA", "GND"], params: &[p("key", "Pressed key (0, 1, 2)", "", 0.0, 0.0, 2.0), p("codea", "Code of key 1", "", 5913624.0, 0.0, 16777215.0), p("codeb", "Code of key 2", "", 5913620.0, 0.0, 16777215.0), p("te", "Pulse length", "us", 320.0, 100.0, 1000.0), p("noise", "Receiver noise", "", 1.0, 0.0, 1.0)] },
    KindInfo { name: "OLED", terms: &["VCC", "GND", "SDA", "SCL"], params: &[p("h", "Height in pixels", "", 64.0, 16.0, 64.0)] },
    KindInfo { name: "LCD", terms: &["VCC", "GND", "SDA", "SCL"], params: &[p("cols", "Columns", "", 16.0, 8.0, 40.0), p("rows", "Rows", "", 2.0, 1.0, 4.0)] },
    KindInfo { name: "DHT", terms: &["VCC", "DATA", "GND"], params: &[p("temp", "Temperature", "C", 22.5, -40.0, 80.0), p("hum", "Humidity", "%", 45.0, 0.0, 100.0)] },
    KindInfo { name: "DS18B20", terms: &["VCC", "DATA", "GND"], params: &[p("temp", "Temperature", "C", 22.5, -55.0, 125.0)] },
    KindInfo { name: "BME280", terms: &["VCC", "GND", "SDA", "SCL"], params: &[p("temp", "Temperature", "C", 22.5, -40.0, 85.0), p("hum", "Humidity", "%", 45.0, 0.0, 100.0), p("press", "Pressure", "hPa", 1013.0, 300.0, 1100.0)] },
    KindInfo { name: "Sonar", terms: &["VCC", "TRIG", "ECHO", "GND"], params: &[p("cm", "Distance", "cm", 50.0, 2.0, 400.0)] },
    KindInfo { name: "Potentiometer", terms: &["1", "W", "2"], params: &[p("r", "Resistance", "Ohm", 10000.0, 10.0, 10000000.0), p("pos", "Position", "", 0.5, 0.0, 1.0)] },
    KindInfo { name: "LightSensor", terms: &["1", "2"], params: &[p("lux", "Light", "lux", 200.0, 0.1, 100000.0), p("r10", "Resistance at 10 lux", "Ohm", 10000.0, 100.0, 10000000.0)] },
    KindInfo { name: "NTC", terms: &["1", "2"], params: &[p("temp", "Temperature", "C", 25.0, -40.0, 200.0), p("r25", "Resistance at 25 C", "Ohm", 10000.0, 10.0, 10000000.0), p("beta", "Beta", "K", 3950.0, 1000.0, 6000.0)] },
    KindInfo { name: "Motion", terms: &["VCC", "OUT", "GND"], params: &[p("on", "Motion", "", 0.0, 0.0, 1.0)] },
    KindInfo { name: "AnalogSensor", terms: &["VCC", "OUT", "GND"], params: &[p("value", "Output, part of the supply", "", 0.5, 0.0, 1.0)] },
    KindInfo { name: "Servo", terms: &["VCC", "SIG", "GND"], params: &[p("ma", "Current while moving", "mA", 250.0, 0.0, 5000.0)] },
    KindInfo { name: "Buzzer", terms: &["+", "-"], params: &[p("r", "Resistance", "Ohm", 120.0, 4.0, 100000.0)] },
    KindInfo { name: "NeoPixel", terms: &["VCC", "DIN", "GND", "DOUT"], params: &[p("count", "LEDs in this part", "", 1.0, 1.0, 300.0)] },
    KindInfo { name: "Plugin", terms: &["1", "2", "3", "4", "5", "6", "7", "8"], params: &[p("a", "Parameter a", "", 0.0, -1000000000000.0, 1000000000000.0), p("b", "Parameter b", "", 0.0, -1000000000000.0, 1000000000000.0), p("c", "Parameter c", "", 0.0, -1000000000000.0, 1000000000000.0)] },
];

pub type Net = Option<usize>;
#[derive(Clone)]
pub struct Part {
    pub name: String, pub value: String, pub lib: String,
    /// why it was recognised this way
    pub note: String,
    /// index into Board::parts, None = bench part without copper
    pub fp: Option<usize>,
    pub kind: Kind, pub t: Vec<Net>,
    /// values in the order of KindInfo::params
    pub p: Vec<f64>,
    /// microcontroller: gpio number -> net
    pub gpio: BTreeMap<i32, usize>,
    pub removed: bool, pub shorted: bool,
    pub v: f64, pub i: f64, pub watts: f64, pub temp: f64, pub s: [f64; 3], pub heat: f64, pub j: [f64; 4], pub blown: bool, pub latched: bool,
    /// display content: OLED pixels, LCD characters, LED colours
    pub px: Vec<u8>,
}
impl Part {
    pub fn new(name: &str, kind: Kind) -> Part { let i = kind.info(); Part { name: name.into(), value: String::new(), lib: String::new(), note: String::new(), fp: None, kind, t: vec![None; i.terms.len()], p: i.params.iter().map(|d| d.def).collect(), gpio: BTreeMap::new(), removed: false, shorted: false, v: 0.0, i: 0.0, watts: 0.0, temp: 25.0, s: [0.0; 3], heat: 0.0, j: [0.0; 4], blown: false, latched: false, px: vec![] } }
    fn ix(&self, k: &str) -> Option<usize> { self.kind.info().params.iter().position(|d| d.key == k) }
    pub fn has(&self, k: &str) -> bool { self.ix(k).is_some() }
    pub fn g(&self, k: &str) -> f64 { self.ix(k).map_or(0.0, |i| self.p[i]) }
    pub fn on(&self, k: &str) -> bool { self.g(k) > 0.5 }
    pub fn set(&mut self, k: &str, v: f64) -> bool { self.ix(k).map(|i| self.p[i] = v).is_some() }
    pub fn toggle(&mut self, k: &str) { let v = !self.on(k); self.set(k, v as u8 as f64); }
    pub fn change_kind(&mut self, k: Kind) { let old: Vec<(&str, f64)> = self.kind.info().params.iter().map(|d| d.key).zip(self.p.iter().copied()).collect(); self.kind = k; self.t.resize(k.info().terms.len(), None); self.p = k.info().params.iter().map(|d| old.iter().find(|o| o.0 == d.key).map_or(d.def, |o| o.1)).collect(); }
    pub fn clear_state(&mut self) { self.v = 0.0; self.i = 0.0; self.watts = 0.0; self.temp = 25.0; self.s = [0.0; 3]; self.heat = 0.0; self.j = [0.0; 4]; self.blown = false; self.latched = false; self.px.clear(); }
}

/// Engineering notation: 0.0123, "A" -> "12.3 mA"
pub fn eng(v: f64, unit: &str) -> String {
    let a = v.abs(); let (p, m) = match a { a if a >= 1e6 => ("M", 1e-6), a if a >= 1e3 => ("k", 1e-3), a if !(1e-12..1.0).contains(&a) => ("", 1.0), a if a >= 1e-3 => ("m", 1e3), a if a >= 1e-6 => ("u", 1e6), a if a >= 1e-9 => ("n", 1e9), _ => ("p", 1e12) };
    let x = if a < 1e-12 { 0.0 } else { v * m }; let w = x.abs(); if w >= 100.0 { format!("{x:.0} {p}{unit}") } else if w >= 10.0 { format!("{x:.1} {p}{unit}") } else { format!("{x:.2} {p}{unit}") }
}
