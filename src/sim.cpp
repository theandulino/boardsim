#include "sim.h"
#include "ino.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
using std::string; using std::vector;

const KindInfo& info(Kind k) {
    static const vector<KindInfo> T = {
        {"Unknown", {}, {}}, {"Ignored", {}, {}}, {"Connector", {}, {}},
        {"Resistor", {"1", "2"}, {{"r", "Resistance", "Ohm", 1e3, 1e-4, 1e9}, {"pmax", "Rated power", "W", .1, 0, 100}, {"rth", "Heating", "K/W", 250, 1, 2000}}},
        {"Link", {"1", "2"}, {{"r", "Resistance", "Ohm", .01, 1e-4, 1e3}}},
        {"Capacitor", {"+", "-"}, {{"c", "Capacitance", "F", 1e-7, 1e-13, 10}, {"vmax", "Rated voltage (0 = unknown)", "V", 0, 0, 1000}}},
        {"Inductor", {"1", "2"}, {{"l", "Inductance", "H", 1e-5, 1e-9, 10}, {"r", "Winding resistance", "Ohm", .03, 1e-4, 1e3}, {"rth", "Heating", "K/W", 80, 1, 2000}}},
        {"Diode", {"A", "K"}, {{"vf", "Forward voltage at 1 A", "V", .75, .1, 5}, {"rth", "Heating", "K/W", 150, 1, 2000}}},
        {"Zener", {"A", "K"}, {{"vz", "Breakdown voltage", "V", 5.1, 1, 400}, {"vf", "Forward voltage at 1 A", "V", .9, .1, 5}, {"rth", "Heating", "K/W", 200, 1, 2000}}},
        {"LED", {"A", "K"}, {{"vf", "Forward voltage at 10 mA", "V", 2.0, 1, 5}, {"imax", "Maximum current", "A", .03, .001, 20}, {"rth", "Heating", "K/W", 300, 1, 2000}}},
        {"NMOS", {"G", "D", "S"}, {{"vth", "Threshold voltage", "V", 1.5, .2, 10}, {"ron", "On resistance", "Ohm", .03, 1e-4, 100}, {"rth", "Heating", "K/W", 150, 1, 2000}}},
        {"PMOS", {"G", "D", "S"}, {{"vth", "Threshold voltage (positive)", "V", 1.5, .2, 10}, {"ron", "On resistance", "Ohm", .03, 1e-4, 100}, {"rth", "Heating", "K/W", 150, 1, 2000}}},
        {"NPN", {"B", "C", "E"}, {{"hfe", "Current gain", "", 200, 1, 50000}, {"rth", "Heating", "K/W", 300, 1, 2000}}},
        {"PNP", {"B", "C", "E"}, {{"hfe", "Current gain", "", 200, 1, 50000}, {"rth", "Heating", "K/W", 300, 1, 2000}}},
        {"Fuse", {"1", "2"}, {{"amp", "Rated current", "A", 1, .01, 200}, {"r", "Resistance", "Ohm", .008, 1e-4, 100}}},
        {"Switch", {"1", "2"}, {{"on", "Closed", "", 0, 0, 1}, {"spring", "Springs back when released", "", 1, 0, 1}}},
        {"LDO", {"IN", "OUT", "GND", "EN"}, {{"vout", "Output voltage", "V", 3.3, .5, 60}, {"drop", "Dropout", "V", .25, 0, 5}, {"ilim", "Current limit", "A", .8, .01, 20}, {"rth", "Heating", "K/W", 90, 1, 2000}}},
        {"Buck", {"IN", "SW", "FB", "GND", "EN"}, {{"vref", "Voltage at the feedback pin", "V", .8, .2, 60}, {"ilim", "Current limit", "A", 2, .01, 50}, {"vmin", "Minimum input", "V", 3.8, 0, 60}, {"eff", "Efficiency", "", .88, .3, 1}, {"rth", "Heating", "K/W", 90, 1, 2000}}},
        {"HalfBridge", {"VS", "OUT", "GND", "IN", "INH", "IS"}, {{"ron", "On resistance", "Ohm", .006, 1e-4, 10}, {"ratio", "Current sense ratio", "", 19500, 100, 1e6}, {"ios", "Sense offset", "A", 170e-6, 0, .01}, {"uv", "Undervoltage off", "V", 4.5, 0, 60}, {"ilim", "Current limit", "A", 55, 1, 500}, {"rth", "Heating", "K/W", 30, 1, 2000}}},
        {"OpAmp", {"A+", "A-", "A out", "V+", "V-", "B+", "B-", "B out", "C+", "C-", "C out", "D+", "D-", "D out"}, {{"gbw", "Gain bandwidth", "Hz", 1e6, 1e3, 1e9}, {"swing", "Distance to the rails", "V", .05, 0, 3}}},
        {"MCU", {"VDD", "GND", "EN"}, {{"ma", "Own consumption", "mA", 30, 0, 1000}, {"vmin", "Minimum supply", "V", 2.8, 1, 5}, {"adc", "ADC full scale (0 = supply)", "V", 2.5, 0, 6}, {"bits", "ADC resolution", "bit", 12, 8, 16}}},
        {"Battery", {"+", "-"}, {{"v", "Voltage", "V", 12, -60, 400}, {"r", "Internal resistance", "Ohm", .02, 1e-3, 1000}, {"on", "Connected", "", 1, 0, 1}}},
        {"Motor", {"A", "B"}, {{"r", "Winding resistance", "Ohm", 1.2, .001, 1000}, {"l", "Inductance", "H", 3e-4, 1e-7, 1}, {"ke", "Motor constant", "V s/rad", .0058, 1e-5, 10}, {"jr", "Inertia", "kg m2", 2e-6, 1e-9, 1}, {"load", "Load torque", "N m", .004, 0, 100}, {"jam", "Jammed", "", 0, 0, 1}, {"rth", "Heating", "K/W", 15, .1, 2000}}},
        {"Load", {"+", "-"}, {{"amp", "Current draw", "A", .1, 0, 500}}},
        {"Signal", {"OUT", "GND"}, {{"amp", "High level", "V", 3.3, -60, 60}, {"freq", "Frequency", "Hz", 50, .01, 1e6}, {"pulse", "Pulse width (0 = use duty)", "us", 1500, 0, 1e6}, {"duty", "Duty", "", .5, 0, 1}, {"on", "Running", "", 1, 0, 1}}},
        {"Remote", {"VCC", "DATA", "GND"}, {{"key", "Pressed key (0, 1, 2)", "", 0, 0, 2}, {"codea", "Code of key 1", "", 0x5A3C18, 0, 16777215}, {"codeb", "Code of key 2", "", 0x5A3C14, 0, 16777215}, {"te", "Pulse length", "us", 320, 100, 1000}, {"noise", "Receiver noise", "", 1, 0, 1}}},
        {"OLED", {"VCC", "GND", "SDA", "SCL"}, {{"h", "Height in pixels", "", 64, 16, 64}}},
        {"LCD", {"VCC", "GND", "SDA", "SCL"}, {{"cols", "Columns", "", 16, 8, 40}, {"rows", "Rows", "", 2, 1, 4}}},
        {"DHT", {"VCC", "DATA", "GND"}, {{"temp", "Temperature", "C", 22.5, -40, 80}, {"hum", "Humidity", "%", 45, 0, 100}}},
        {"DS18B20", {"VCC", "DATA", "GND"}, {{"temp", "Temperature", "C", 22.5, -55, 125}}},
        {"BME280", {"VCC", "GND", "SDA", "SCL"}, {{"temp", "Temperature", "C", 22.5, -40, 85}, {"hum", "Humidity", "%", 45, 0, 100}, {"press", "Pressure", "hPa", 1013, 300, 1100}}},
        {"Sonar", {"VCC", "TRIG", "ECHO", "GND"}, {{"cm", "Distance", "cm", 50, 2, 400}}},
        {"Potentiometer", {"1", "W", "2"}, {{"r", "Resistance", "Ohm", 1e4, 10, 1e7}, {"pos", "Position", "", .5, 0, 1}}},
        {"LightSensor", {"1", "2"}, {{"lux", "Light", "lux", 200, .1, 1e5}, {"r10", "Resistance at 10 lux", "Ohm", 1e4, 100, 1e7}}},
        {"NTC", {"1", "2"}, {{"temp", "Temperature", "C", 25, -40, 200}, {"r25", "Resistance at 25 C", "Ohm", 1e4, 10, 1e7}, {"beta", "Beta", "K", 3950, 1000, 6000}}},
        {"Motion", {"VCC", "OUT", "GND"}, {{"on", "Motion", "", 0, 0, 1}}},
        {"AnalogSensor", {"VCC", "OUT", "GND"}, {{"value", "Output, part of the supply", "", .5, 0, 1}}},
        {"Servo", {"VCC", "SIG", "GND"}, {{"ma", "Current while moving", "mA", 250, 0, 5000}}},
        {"Buzzer", {"+", "-"}, {{"r", "Resistance", "Ohm", 120, 4, 1e5}}},
        {"NeoPixel", {"VCC", "DIN", "GND", "DOUT"}, {{"count", "LEDs in this part", "", 1, 1, 300}}},
        {"Plugin", {"1", "2", "3", "4", "5", "6", "7", "8"}, {{"a", "Parameter a", "", 0, -1e12, 1e12}, {"b", "Parameter b", "", 0, -1e12, 1e12}, {"c", "Parameter c", "", 0, -1e12, 1e12}}},
    };
    return T[(size_t)k < T.size() ? (size_t)k : 0];
}
Kind kindByName(const string& n) { for (int i = 0; i < (int)Kind::COUNT; i++) { string a = info((Kind)i).name; if (a.size() == n.size() && std::equal(a.begin(), a.end(), n.begin(), [](char x, char y) { return tolower(x) == tolower(y); })) return (Kind)i; } return Kind::COUNT; }
string eng(double v, const char* u) {
    char b[48]; double a = fabs(v); const char* p = ""; double m = 1;
    if (a >= 1e6) p = "M", m = 1e-6; else if (a >= 1e3) p = "k", m = 1e-3; else if (a >= 1 || a < 1e-12) {} else if (a >= 1e-3) p = "m", m = 1e3; else if (a >= 1e-6) p = "u", m = 1e6; else if (a >= 1e-9) p = "n", m = 1e9; else p = "p", m = 1e12;
    if (a < 1e-12) v = 0; double w = fabs(v * m); snprintf(b, sizeof b, w >= 100 ? "%.0f %s%s" : w >= 10 ? "%.1f %s%s" : "%.2f %s%s", v * m, p, u); return b;
}

// Sparse LU with a fixed fill pattern (minimum degree order, no pivoting: all models put conductance on the diagonal)
struct Sim::Lu {
    int n = 0; vector<int> perm, inv, pos; vector<double> val; vector<vector<int>> up; bool bad = false;
    void build(int N, int gnd, const vector<vector<int>>& cliques) {
        vector<std::set<int>> a(N);
        for (auto& c : cliques) for (int i : c) for (int j : c) if (i != j && i >= 0 && j >= 0 && i != gnd && j != gnd) a[i].insert(j);
        perm.clear(); inv.assign(N, -1); up.clear(); vector<char> done(N, 0); if (gnd >= 0) done[gnd] = 1;
        for (;;) { int best = -1; for (int i = 0; i < N; i++) if (!done[i] && (best < 0 || a[i].size() < a[best].size())) best = i; if (best < 0) break;
            done[best] = 1; inv[best] = (int)perm.size(); perm.push_back(best); vector<int> nb(a[best].begin(), a[best].end());
            for (int i : nb) { a[i].erase(best); for (int j : nb) if (i != j) a[i].insert(j); } up.push_back(nb); }
        n = (int)perm.size(); for (auto& u : up) { for (int& i : u) i = inv[i]; std::sort(u.begin(), u.end()); }
        pos.assign((size_t)n * n, -1); int c = 0; for (int i = 0; i < n; i++) pos[(size_t)i * n + i] = c++;
        for (int k = 0; k < n; k++) for (int j : up[k]) { pos[(size_t)k * n + j] = c++; pos[(size_t)j * n + k] = c++; }
        val.assign(c, 0);
    }
    void add(int r, int c, double g) { r = r < 0 ? -1 : inv[r]; c = c < 0 ? -1 : inv[c]; if (r >= 0 && c >= 0) { int p = pos[(size_t)r * n + c]; if (p >= 0) val[p] += g; else bad = true; } }
    bool solve(vector<double>& rhs) {       // rhs in elimination order, overwritten with the solution
        for (int k = 0; k < n; k++) {
            double d = val[pos[(size_t)k * n + k]]; if (!(fabs(d) > 1e-18) || !std::isfinite(d)) return false; d = 1 / d; auto& u = up[k];
            for (int i : u) { double& lik = val[pos[(size_t)i * n + k]]; if (lik == 0) continue; double f = lik * d; const int* pi = &pos[(size_t)i * n]; const int* pk = &pos[(size_t)k * n];
                for (int j : u) val[pi[j]] -= f * val[pk[j]]; rhs[i] -= f * rhs[k]; }
        }
        for (int k = n - 1; k >= 0; k--) { double s = rhs[k]; const int* pk = &pos[(size_t)k * n]; for (int j : up[k]) s -= val[pk[j]] * rhs[j]; rhs[k] = s / val[pos[(size_t)k * n + k]]; }
        return true;
    }
};

Sim::Sim() : lu(new Lu) {} Sim::~Sim() {}
static vector<int> termsFor(const Part& p) { return p.t; }

string Sim::load(const string& path) {
    Board nb; string e = loadKicad(path, nb); if (!e.empty()) return e;
    board = std::move(nb); parts.clear(); mcus.clear(); code.clear(); events.clear();
    std::map<string, int> seen;
    for (size_t i = 0; i < board.parts.size(); i++) { auto& f = board.parts[i]; Part p; p.ref = f.ref.empty() ? "?" : f.ref; int k = seen[p.ref]++; if (k) p.ref += "#" + std::to_string(k + 1); p.value = f.value; p.lib = f.lib; p.fp = (int)i; guess(p, f); parts.push_back(p); }
    rebuild(); reset(); return "";
}
void Sim::blank(const string& name) { board = Board(); board.name = name; board.layers = {"F.Cu", "B.Cu"}; board.nets = {"GND"}; board.lo = {0, 0}; board.hi = {60, 40}; parts.clear(); mcus.clear(); code.clear(); rebuild(); reset(); }
Part* Sim::find(const string& r) { for (auto& p : parts) if (p.ref == r) return &p; return nullptr; }
void Sim::setKind(Part& p, Kind k) { p.kind = k; p.t.resize(info(k).terms.size(), -1); auto old = p.p; p.p.clear(); for (auto& d : info(k).params) p.p[d.key] = old.count(d.key) ? old[d.key] : d.def; p.note = "set by hand"; rebuild(); }
Part& Sim::addBench(Kind k, const string& ref, const vector<int>& nets) { Part p; p.ref = ref; int i = 2; while (find(p.ref)) p.ref = ref + std::to_string(i++); p.kind = k; p.t = nets; p.t.resize(info(k).terms.size(), -1); for (auto& d : info(k).params) p.p[d.key] = d.def; p.note = "bench part"; parts.push_back(p); rebuild(); return parts.back(); }
void Sim::removeBench(const string& r) { parts.erase(std::remove_if(parts.begin(), parts.end(), [&](const Part& p) { return p.fp < 0 && p.ref == r; }), parts.end()); mcus.erase(r); rebuild(); }
Mcu* Sim::mcu(const string& r) { if (r.empty()) return mcus.empty() ? nullptr : mcus.begin()->second.get(); auto i = mcus.find(r); return i == mcus.end() ? nullptr : i->second.get(); }

void Sim::rebuild() {
    sync();
    // reference node: the net called ground with the most pins
    vector<int> cnt(board.nets.size(), 0); for (auto& f : board.parts) for (auto& p : f.pads) if (p.net >= 0) cnt[p.net]++;
    for (auto& p : parts) for (int n : p.t) if (n >= 0 && n < (int)cnt.size()) cnt[n]++;
    gnd = -1; int best = -1;
    for (size_t i = 0; i < board.nets.size(); i++) { string n = board.nets[i]; for (auto& c : n) c = (char)toupper((unsigned char)c); size_t s = n.rfind('/'); if (s != string::npos) n = n.substr(s + 1);
        if ((n.rfind("GND", 0) == 0 || n == "VSS" || n == "0V" || n == "GROUND" || n == "0" || n == "MASSE") && cnt[i] > best) best = cnt[i], gnd = (int)i; }
    if (gnd < 0) for (auto& p : parts) if (p.kind == Kind::Battery && p.t.size() > 1 && p.t[1] >= 0) { gnd = p.t[1]; break; }
    if (gnd < 0) for (size_t i = 0; i < cnt.size(); i++) if (cnt[i] > best) best = cnt[i], gnd = (int)i;
    int n = (int)board.nets.size(); v.resize(n, 0); inject.assign(n, 0);
    for (auto it = mcus.begin(); it != mcus.end();) { Part* p = find(it->first); if (!p || p->kind != Kind::Mcu) it = mcus.erase(it); else ++it; }
    for (auto& p : parts) { for (int& t : p.t) if (t >= n) t = -1; if (p.kind == Kind::Mcu && !mcus.count(p.ref)) { mcus[p.ref].reset(new Mcu(this, p.ref)); if (code.count(p.ref)) mcus[p.ref]->compile(code[p.ref]); } }
    vector<vector<int>> cl; for (auto& p : parts) { cl.push_back(termsFor(p)); if (p.kind == Kind::Mcu) for (auto& g : p.gpio) cl.push_back({g.second, p.t[0], p.t[1]}); if (p.shorted && p.fp >= 0) { vector<int> q; for (auto& d : board.parts[p.fp].pads) q.push_back(d.net); cl.push_back(q); } }
    lu->build(n, gnd, cl); b.assign(n, 0);
    drv.assign(parts.size(), {nullptr, -1});
    for (size_t i = 0; i < parts.size(); i++) if (parts[i].kind == Kind::HalfBridge) { int in = parts[i].t[3]; if (in < 0) continue; vector<int> nets{in}; for (auto& r : parts) if (r.kind == Kind::Resistor && !r.removed && r.g("r") < 50e3) { if (r.t[0] == in && r.t[1] != gnd) nets.push_back(r.t[1]); if (r.t[1] == in && r.t[0] != gnd) nets.push_back(r.t[0]); }
        for (auto& p : parts) if (p.kind == Kind::Mcu) for (auto& g : p.gpio) for (int q : nets) if (g.second == q) drv[i] = {mcus[p.ref].get(), g.first}; }
}
void Sim::reset() {
    sync();
    std::fill(v.begin(), v.end(), 0); time = 0; steps = hardSteps = 0; events.clear();
    for (auto& p : parts) { p.px.clear(); p.v = p.i = p.watts = p.s0 = p.s1 = p.s2 = p.heat = 0; p.temp = 25; p.blown = p.latched = false; std::fill(p.j, p.j + 14, 0.0); }
    for (auto& m : mcus) m.second->reset(true);
}

static const double VT = 0.02585;
namespace { struct Jn { double is, nvt; }; }
static Jn fit(double vf, double at, double n) {
    static thread_local struct { double v, a, n; Jn j; } c[16]; unsigned h = (unsigned)(vf * 977 + at * 131 + n * 53) & 15; if (c[h].v == vf && c[h].a == at && c[h].n == n) return c[h].j; double nvt = n * VT; Jn j{at / (exp(vf / nvt) - 1), nvt}; c[h].v = vf; c[h].a = at; c[h].n = n; c[h].j = j; return j; }

bool Sim::stamp(const double* V) {
    bool moving = false; Lu& L = *lu; const double h = dt;
    auto G = [&](int a, int c, double g) { L.add(a, a, g); L.add(c, c, g); L.add(a, c, -g); L.add(c, a, -g); };
    auto I = [&](int a, int c, double i) { if (a >= 0) b[a] -= i; if (c >= 0) b[c] += i; };       // i flows from a through the part to c
    auto VC = [&](int a, int c, int p, int q, double g) { L.add(a, p, g); L.add(a, q, -g); L.add(c, p, -g); L.add(c, q, g); };
    auto U = [&](int a) { return a < 0 ? 0 : V[a]; };
    auto J = [&](int a, int c, Jn d, double& last, double scale = 1) {           // pn junction a -> c
        if (a < 0 || c < 0) return; double x = U(a) - U(c), vc = d.nvt * log(d.nvt / (1.414 * d.is));
        if (x > vc && fabs(x - last) > 2 * d.nvt) { double y = last > 0 ? ((x - last) / d.nvt > -1 ? last + d.nvt * log1p((x - last) / d.nvt) : vc) : d.nvt * log(std::max(x / d.nvt, 1.0)); if (fabs(y - x) > 1e-4) moving = true; x = y; }
        last = x; double lim = d.nvt * log(200 / d.is), g, i;
        if (x > lim) { double e = 200; g = e / d.nvt; i = e + g * (x - lim); } else if (x < -5 * d.nvt) { g = 0; i = -d.is; } else { double e = d.is * exp(x / d.nvt); g = e / d.nvt; i = e - d.is; }
        g = g * scale + 1e-12; i *= scale; G(a, c, g); I(a, c, i - g * x);
    };
    for (size_t n = 0; n < board.nets.size(); n++) { L.add((int)n, (int)n, 1e-9); if (inject[n]) b[n] += inject[n]; }
    for (size_t ix = 0; ix < parts.size(); ix++) {
        Part& p = parts[ix]; auto& t = p.t;
        if (p.shorted && p.fp >= 0) { auto& q = board.parts[p.fp].pads; int a = -1; for (auto& d : q) if (d.net >= 0) { if (a < 0) a = d.net; else if (d.net != a) G(a, d.net, 1e3); } continue; }
        if (p.removed) continue;
        switch (p.kind) {
        case Kind::Resistor: case Kind::Link: if (t[0] >= 0 && t[1] >= 0) G(t[0], t[1], 1 / std::max(p.g("r"), 1e-4)); break;
        case Kind::Fuse: if (!p.blown && t[0] >= 0 && t[1] >= 0) G(t[0], t[1], 1 / std::max(p.g("r"), 1e-4)); break;
        case Kind::Switch: if (p.g("on") > .5 && t[0] >= 0 && t[1] >= 0) G(t[0], t[1], 100); break;
        case Kind::Capacitor: if (t[0] >= 0 && t[1] >= 0) { double g = p.g("c") / h; G(t[0], t[1], g); I(t[0], t[1], -g * p.s0); } break;
        case Kind::Inductor: if (t[0] >= 0 && t[1] >= 0) { double k = p.g("l") / h, g = 1 / (p.g("r") + k); G(t[0], t[1], g); I(t[0], t[1], g * k * p.s0); } break;
        case Kind::Diode: J(t[0], t[1], fit(p.g("vf"), 1, 1.3), p.j[0]); break;
        case Kind::Led: J(t[0], t[1], fit(p.g("vf"), .01, 2), p.j[0]); break;
        case Kind::Zener: { J(t[0], t[1], fit(p.g("vf"), 1, 1.3), p.j[0]);
            if (t[0] >= 0 && t[1] >= 0) { double x = U(t[1]) - U(t[0]) - p.g("vz"); Jn d = fit(.5, .005, 2); double vc = .5;   // breakdown, shifted junction
                if (x > vc && fabs(x - p.j[1]) > .1) { double y = p.j[1] > 0 ? p.j[1] + .05 * log1p(std::max(0.0, (x - p.j[1]) / .05)) : vc; if (fabs(x - y) > 1e-4) moving = true; x = y; } p.j[1] = x;
                double xs = x + .5, lim = d.nvt * log(100 / d.is), g, i; if (xs > lim) { g = 100 / d.nvt; i = 100 + g * (xs - lim); } else if (xs < -.5) { g = 0; i = 0; } else { i = d.is * exp(xs / d.nvt); g = i / d.nvt; }
                G(t[1], t[0], g + 1e-12); I(t[1], t[0], i - g * (x + p.g("vz"))); } break; }
        case Kind::Nmos: case Kind::Pmos: { if (t[0] < 0 || t[1] < 0 || t[2] < 0) break; double s = p.kind == Kind::Nmos ? 1 : -1; int D = t[1], S = t[2];
            if (s * (U(D) - U(S)) < 0) std::swap(D, S); double vgs = s * (U(t[0]) - U(S)), vds = s * (U(D) - U(S)), vth = p.g("vth"), k = 1 / (p.g("ron") * std::max(1.0, 10 - vth)), vo = vgs - vth, id = 0, gm = 0, gd = 0;
            if (fabs(vgs - p.j[2]) > 1) { vgs = p.j[2] + (vgs > p.j[2] ? 1 : -1); vo = vgs - vth; moving = true; } p.j[2] = vgs;
            if (vo > 0) { if (vds < vo) { id = k * (vo * vds - vds * vds / 2); gm = k * vds; gd = k * (vo - vds); } else { id = k / 2 * vo * vo; gm = k * vo; } }
            gd += 1e-9; G(D, S, gd); VC(D, S, t[0], S, gm); I(D, S, s * (id - gm * vgs - gd * vds));
            if (s > 0) J(t[2], t[1], fit(.8, 1, 1.2), p.j[0]); else J(t[1], t[2], fit(.8, 1, 1.2), p.j[0]); break; }
        case Kind::Npn: case Kind::Pnp: { if (t[0] < 0 || t[1] < 0 || t[2] < 0) break; double s = p.kind == Kind::Npn ? 1 : -1; Jn d = fit(.65, .001, 1); int B = t[0], C = t[1], E = t[2];
            auto lim = [&](double x, double& last) { double vc = .6; if (x > vc && fabs(x - last) > 2 * VT) { double y = last > 0 ? last + VT * log1p(std::max(-.9, (x - last) / VT)) : vc; if (fabs(y - x) > 1e-4) moving = true; x = y; } last = x; return std::min(x, 1.0); };
            double be = lim(s * (U(B) - U(E)), p.j[0]), bc = lim(s * (U(B) - U(C)), p.j[1]), bf = p.g("hfe"), br = 4;
            double ef = be < -1 ? 0 : d.is * exp(be / VT), er = bc < -1 ? 0 : d.is * exp(bc / VT), gf = ef / VT + 1e-12, gr = er / VT + 1e-12;
            G(B, E, gf / bf); I(B, E, s * ((ef - d.is) / bf - gf / bf * be)); G(B, C, gr / br); I(B, C, s * ((er - d.is) / br - gr / br * bc));
            VC(C, E, B, E, gf); VC(C, E, B, C, -gr); I(C, E, s * (ef - er - gf * be + gr * bc)); break; }
        case Kind::Battery: if (p.g("on") > .5 && t[0] >= 0 && t[1] >= 0) { double g = 1 / std::max(p.g("r"), 1e-3); G(t[0], t[1], g); I(t[0], t[1], -g * p.g("v")); } break;
        case Kind::Load: if (t[0] >= 0 && t[1] >= 0) { double x = U(t[0]) - U(t[1]), i = p.g("amp"); if (x > .5) I(t[0], t[1], i); else G(t[0], t[1], i / .5 + 1e-9); } break;
        case Kind::Motor: if (t[0] >= 0 && t[1] >= 0) { double k = p.g("l") / h, g = 1 / (p.g("r") + k); G(t[0], t[1], g); I(t[0], t[1], g * (k * p.s1 - p.g("ke") * p.s0)); } break;
        case Kind::Ldo: if (t[0] >= 0 && t[1] >= 0) { if (p.s0 > 0 && p.v <= p.s0 + 1e-6) { G(t[1], t[2], 20); I(t[1], t[2], -20 * p.s0); } I(t[0], t[2], p.s1); } break;
        case Kind::Buck: if (t[0] >= 0 && t[1] >= 0) { if (p.s0 > 0) { G(t[1], t[3], 20); I(t[1], t[3], -20 * p.s0); } I(t[0], t[3], p.s1); } break;
        case Kind::HalfBridge: { int S = t[0], O = t[1], N = t[2]; if (S < 0 || O < 0 || N < 0) break;
            if (p.s1 > .5) { double d = p.s0, g = 1 / std::max(p.g("ron"), 1e-4);   // averaged: Iout = g (d (VS-GND) + GND - OUT), split d : 1-d between the rails
                auto K = [&](int from, double w) { L.add(from, S, w * g * d); L.add(from, N, w * g * (1 - d)); L.add(from, O, -w * g); L.add(O, S, -w * g * d); L.add(O, N, -w * g * (1 - d)); L.add(O, O, w * g); };
                K(S, d); K(N, 1 - d);
            } else { J(O, S, fit(.8, 1, 1.2), p.j[0]); J(N, O, fit(.8, 1, 1.2), p.j[1]); }
            if (t[5] >= 0 && p.s2 > 0) { double head = U(S) - U(t[5]); if (head > .5) I(S, t[5], p.s2); else G(S, t[5], 1e-3); } break; }
        case Kind::OpAmp: for (int k = 0; k < 4; k++) { int o = k ? 5 + (k - 1) * 3 : 0; if ((int)t.size() <= o + 2) break; int P = t[o], M = t[o + 1], O = t[o + 2]; if (O < 0 || t[3] < 0) continue;
            double hi = U(t[3]) - p.g("swing"), lo = (t[4] >= 0 ? U(t[4]) : 0) + p.g("swing"), go = .02; if (hi < lo + .5) continue;
            double K = 6.2832 * p.g("gbw") * h, old = std::max(lo, std::min(hi, p.j[k])), want = old + K * (U(P) - U(M));          // integrator with rails
            L.add(O, O, go); if (want > hi) b[O] += go * hi; else if (want < lo) b[O] += go * lo; else { L.add(O, P, -go * K); L.add(O, M, go * K); b[O] += go * old; } } break;
        case Kind::Mcu: { Mcu* m = mcus.count(p.ref) ? mcus[p.ref].get() : nullptr; if (!m || t[0] < 0) break; double vd = volts(t[0]) - volts(t[1]);
            if (vd > .5) { double i = p.g("ma") * 1e-3 * std::min(1.0, vd / 2.5); I(t[0], t[1], i); } if (!m->running) break;
            for (auto& g : p.gpio) { if (g.second < 0) continue; auto& q = m->pin[g.first]; if (q.mode == Mcu::OUT) { double lv = m->level(g.first, time + h); double go = .03; if (lv > .5) G(g.second, t[0], go); else G(g.second, t[1] >= 0 ? t[1] : gnd, go); }
                else if (q.mode == Mcu::UP) G(g.second, t[0], 1 / 45e3); else if (q.mode == Mcu::DOWN) G(g.second, t[1] >= 0 ? t[1] : gnd, 1 / 45e3); } break; }
        case Kind::Signal: if (t[0] >= 0 && t[1] >= 0) { G(t[0], t[1], .01); I(t[0], t[1], -.01 * (p.latched ? p.g("amp") : 0)); } break;
        case Kind::Remote: if (t[1] >= 0 && t[0] >= 0) { double vc = volts(t[0]) - volts(t[2]); if (vc > 1.8) I(t[0], t[2], 3.5e-3); G(t[1], p.latched ? t[0] : t[2] >= 0 ? t[2] : gnd, 1e-3); } break;
        case Kind::Oled: case Kind::Lcd: case Kind::Bme280: { double vc = volts(t[0]) - volts(t[1]); if (t[0] >= 0 && vc > 2) { I(t[0], t[1], p.kind == Kind::Bme280 ? 1e-4 : p.kind == Kind::Lcd ? 22e-3 : 12e-3); for (int k = 2; k < 4; k++) if (t[k] >= 0) G(t[0], t[k], 1e-4); } break; }
        case Kind::Dht: case Kind::Ds18b20: if (t[0] >= 0) { if (volts(t[0]) - volts(t[2]) > 2) I(t[0], t[2], 1e-3); if (t[1] >= 0) G(t[0], t[1], 1e-4); } break;
        case Kind::Sonar: if (t[0] >= 0) { bool on = volts(t[0]) - volts(t[3]) > 3; if (on) I(t[0], t[3], 8e-3); if (t[1] >= 0) G(t[1], t[3], 1e-5); if (t[2] >= 0) G(t[2], on && p.latched ? t[0] : t[3], 5e-3); } break;
        case Kind::Pot: { double r = p.g("r"), q = p.g("pos"); G(t[0], t[1], 1 / std::max(1.0, r * (1 - q))); G(t[1], t[2], 1 / std::max(1.0, r * q)); break; }
        case Kind::Ldr: G(t[0], t[1], 1 / std::max(50.0, p.g("r10") * pow(p.g("lux") / 10, -.7))); break;
        case Kind::Ntc: G(t[0], t[1], 1 / std::max(.1, p.g("r25") * exp(p.g("beta") * (1 / (p.g("temp") + 273.15) - 1 / 298.15)))); break;
        case Kind::Pir: case Kind::Analog: if (t[0] >= 0 && t[1] >= 0) { double vc = volts(t[0]) - volts(t[2]), o = p.kind == Kind::Pir ? (p.g("on") > .5 && vc > 2.5 ? std::min(3.3, vc) : 0) : vc * p.g("value"); G(t[1], t[2], 5e-3); I(t[1], t[2], -5e-3 * o); } break;
        case Kind::Servo: if (t[0] >= 0) { if (volts(t[0]) - volts(t[2]) > 3) I(t[0], t[2], p.s1 > .5 ? p.g("ma") * 1e-3 : 6e-3); if (t[1] >= 0) G(t[1], t[2], 1e-5); } break;
        case Kind::Plugin: { if (!pluginPart) break; double u[8], i0[8] = {0}, i1[8]; int n = (int)std::min<size_t>(8, t.size()); for (int k = 0; k < n; k++) u[k] = U(t[k]); pluginPart(p, u, i0, dt); p.i = i0[0];
            for (int k = 0; k < n; k++) if (t[k] >= 0 && std::isfinite(i0[k])) b[t[k]] -= i0[k];       // linearised numerically, so stiff parts stay stable
            for (int j = 0; j < n; j++) { if (t[j] < 0) continue; double keep = u[j]; u[j] += 1e-3; std::fill(i1, i1 + 8, 0.0); pluginPart(p, u, i1, dt); u[j] = keep; for (int k = 0; k < n; k++) { double g = (i1[k] - i0[k]) * 1e3; if (t[k] >= 0 && std::isfinite(g)) { L.add(t[k], t[j], g); b[t[k]] += g * keep; } } } break; }
        case Kind::Buzzer: G(t[0], t[1], 1 / std::max(1.0, p.g("r"))); break;
        case Kind::NeoPixel: if (t[0] >= 0 && volts(t[0]) - volts(t[2]) > 2.5) { double s = 1e-3 * p.g("count"); for (unsigned char c : p.px) s += c / 255.0 * .018; I(t[0], t[2], s); if (t[1] >= 0) G(t[1], t[2], 1e-6); } break;
        default: break;
        }
    }
    return moving;
}

// Sources with exact edge times (remote control, pulse generator): edges go straight to interrupt pins
void Sim::stimulus() {
    double end = time + dt;
    for (auto& p : parts) {
        if (p.kind == Kind::Sonar && !p.removed && p.t[2] >= 0) {       // trigger falls, 450 us later the echo pulse starts
            auto edge = [&](double at, bool lv) { p.latched = lv; for (auto& q : parts) if (q.kind == Kind::Mcu && mcus.count(q.ref)) for (auto& g : q.gpio) if (g.second == p.t[2]) mcus[q.ref]->edge(g.first, at, lv); };
            bool trig = volts(p.t[1]) - volts(p.t[3]) > 1.5; if (p.s1 > .5 && !trig && p.s0 <= 0 && volts(p.t[0]) - volts(p.t[3]) > 3) { p.s0 = time + 450e-6; p.s2 = p.s0 + p.g("cm") * 58.3e-6; } p.s1 = trig;
            if (p.s0 > 0 && !p.latched && p.s0 < end) edge(p.s0, true); if (p.latched && p.s2 < end) { edge(p.s2, false); p.s0 = 0; } continue; }
        if (p.removed || (p.kind != Kind::Signal && p.kind != Kind::Remote)) continue;
        int net = p.kind == Kind::Signal ? p.t[0] : p.t[1]; if (net < 0) continue;
        auto edge = [&](double at, bool lv) { p.latched = lv; for (auto& q : parts) if (q.kind == Kind::Mcu && mcus.count(q.ref)) for (auto& g : q.gpio) if (g.second == net) mcus[q.ref]->edge(g.first, at, lv); };
        if (p.kind == Kind::Signal) { double T = 1 / std::max(p.g("freq"), .01), w = p.g("pulse") > 0 ? p.g("pulse") * 1e-6 : p.g("duty") * T; if (p.g("on") < .5) { p.latched = false; p.s0 = 0; continue; }
            if (p.s0 < time) p.s0 = time; int guard = 0; while (p.s0 < end && guard++ < 1000) { if (!p.latched) { edge(p.s0, true); p.s0 += std::min(w, T * .999); } else { edge(p.s0, false); p.s0 += T - std::min(w, T * .999); } }
        } else { bool on = volts(p.t[0]) - volts(p.t[2]) > 1.8; if (!on) { p.latched = false; p.s0 = end; p.s1 = 0; continue; } if (p.s0 < time) p.s0 = time; int guard = 0;
            while (p.s0 < end && guard++ < 1000) { int key = (int)(p.g("key") + .5); double te = p.g("te") * 1e-6; unsigned c = (unsigned)p.g(key == 2 ? "codeb" : "codea"); int k = (int)p.s1;
                if (key == 0 && k == 0) { if (p.g("noise") < .5) { if (p.latched) edge(p.s0, false); p.s0 = end; break; } edge(p.s0, !p.latched); p.s0 += (60 + rand() % 1500) * 1e-6; continue; }
                // frame: 24 bits (high/low 3:1 or 1:3) and a 1:31 pause
                int bit = k / 2; bool hi = k % 2 == 0, one = bit < 24 && (c >> (23 - bit) & 1); double len = bit == 24 ? (hi ? 1 : 31) : hi ? (one ? 3 : 1) : (one ? 1 : 3);
                if (hi && p.latched) edge(p.s0, false); edge(p.s0, hi); p.s0 += len * te * (1 + .04 * (rand() / (double)RAND_MAX - .5)); p.s1 = (k + 1) % 50; }
        }
    }
}

void Sim::step() {
    sync();
    for (auto& p : parts) if (p.kind == Kind::Mcu && mcus.count(p.ref)) { Mcu& m = *mcus[p.ref]; double vd = volts(p.t[0]) - volts(p.t[1]); bool on = !p.removed && !p.shorted && vd > p.g("vmin") && (p.t[2] < 0 || volts(p.t[2]) - volts(p.t[1]) > .6 * vd); m.vdd = vd; m.power(on, time); }
    stimulus();
    for (auto& m : mcus) m.second->run(time, time + dt);
    // slow controllers of the regulators and bridges, based on the last solution
    for (size_t ix = 0; ix < parts.size(); ix++) { Part& p = parts[ix]; auto& t = p.t; if (p.removed) continue;
        if (p.kind == Kind::Ldo && t[0] >= 0 && t[1] >= 0) { double vi = volts(t[0]) - volts(t[2]), vo = volts(t[1]) - volts(t[2]); bool en = t[3] < 0 || volts(t[3]) - volts(t[2]) > 1; en = en && vi > 1.5 && p.temp < 165; p.s2 = en ? std::min(1.0, p.s2 + dt / 1e-3) : 0;
            p.s0 = en ? std::min({p.g("vout") * p.s2, vi - p.g("drop"), vo + p.g("ilim") / 20}) : 0; if (p.s0 < 0) p.s0 = 0; p.v = vo; p.s1 = en ? std::max(0.0, p.i) + 1e-4 : 0; }
        if (p.kind == Kind::Buck && t[0] >= 0 && t[1] >= 0) { double vi = volts(t[0]) - volts(t[3]), vf = t[2] < 0 ? p.g("vref") : volts(t[2]) - volts(t[3]), vo = volts(t[1]) - volts(t[3]); bool en = (t[4] < 0 || volts(t[4]) - volts(t[3]) > 1.1) && vi > p.g("vmin") && p.temp < 165; p.s2 = en ? std::min(1.0, p.s2 + dt / 4e-3) : 0; double ref = p.g("vref") * p.s2;
            if (en) { double k = std::min(20.0, std::max(1.0, p.s0 / std::max(vf, .1))); p.s0 += (ref - vf) * k * dt / 4e-4; p.s0 = std::min({std::max(p.s0, 0.0), vi * .98, vo + p.g("ilim") / 20 }); } else p.s0 = 0; p.s1 = en ? std::max(0.0, p.i * vo) / (p.g("eff") * std::max(vi, 1.0)) + 1e-4 : 0; }
        if (p.kind == Kind::HalfBridge && t[0] >= 0) { double g0 = volts(t[2]), vs = volts(t[0]) - g0, inh = volts(t[4]) - g0; bool en = inh > (p.s1 > .5 ? 1.3 : 1.6) && vs > p.g("uv") + (p.s1 > .5 ? 0 : .3) && p.temp < 175; if (inh < 1) p.latched = false;
            if (fabs(p.i) > p.g("ilim") * 1.3) p.latched = true; p.s1 = en && !p.latched; double d = volts(t[3]) - g0 > 1.45 ? 1 : 0; auto& q = drv[ix]; if (q.first && q.first->running && q.first->pin[q.second].pwm && q.first->pin[q.second].mode == Mcu::OUT) d = q.first->pin[q.second].duty; p.s0 = d;
            p.s2 = p.latched ? 5e-3 : p.s1 > .5 ? d * (p.g("ios") + std::max(0.0, p.i) / p.g("ratio")) : 0; }
    }
    int n = (int)v.size(); x = v; bool conv = false;
    for (int it = 0; it < 60; it++) {
        std::fill(lu->val.begin(), lu->val.end(), 0); std::fill(b.begin(), b.end(), 0); bool mv = stamp(x.data()); vector<double>& r = lu->val.empty() ? b : b; (void)r;
        static thread_local vector<double> rhs; rhs.resize(lu->n); for (int i = 0; i < lu->n; i++) rhs[i] = b[lu->perm[i]];
        if (!lu->solve(rhs)) break; double err = 0;
        for (int i = 0; i < lu->n; i++) { int k = lu->perm[i]; double nv = rhs[i]; if (!std::isfinite(nv)) { err = 1e9; continue; } double d = nv - x[k]; if (it > 25) d *= .5; err = std::max(err, fabs(d) / (1e-4 + 1e-4 * fabs(nv))); x[k] += d; }
        if (gnd >= 0 && gnd < n) x[gnd] = 0; if (err < 1 && !mv && it > 0) { conv = true; break; }
    }
    if (!conv) hardSteps++; v = x; finish(); time += dt; steps++; std::fill(inject.begin(), inject.end(), 0); if (onStep) onStep();
}

void Sim::finish() {
    auto D = [&](const Part& p) { return volts(p.t[0]) - volts(p.t[1]); };
    for (auto& p : parts) { auto& t = p.t; double w = 0; if (p.removed || t.size() < 2) { if (p.kind != Kind::Ldo) p.v = 0; p.i = p.watts = 0; p.temp += (25 - p.temp) * dt / 5; if (p.kind == Kind::Capacitor && p.removed) p.s0 = 0; continue; }
        double x = D(p);
        switch (p.kind) {
        case Kind::Resistor: case Kind::Link: p.v = x; p.i = x / std::max(p.g("r"), 1e-4); w = x * p.i; break;
        case Kind::Fuse: p.v = x; p.i = p.blown ? 0 : x / std::max(p.g("r"), 1e-4); { double a = p.g("amp"); p.heat = std::max(0.0, p.heat + (p.i * p.i - 1.8 * a * a) * dt); if (!p.blown && p.heat > .35 * a * a) { p.blown = true; events.push_back(p.ref + ": fuse blown at " + eng(p.i, "A")); } } w = x * p.i; break;
        case Kind::Switch: p.v = x; p.i = p.g("on") > .5 ? x * 100 : 0; break;
        case Kind::Capacitor: p.i = (x - p.s0) * p.g("c") / dt; p.s0 = p.v = x; break;
        case Kind::Inductor: { double k = p.g("l") / dt; p.i = p.s0 = (x + k * p.s0) / (p.g("r") + k); p.v = x; w = p.i * p.i * p.g("r"); break; }
        case Kind::Diode: case Kind::Led: { Jn d = p.kind == Kind::Led ? fit(p.g("vf"), .01, 2) : fit(p.g("vf"), 1, 1.3); p.v = x; p.i = t[0] < 0 || t[1] < 0 ? 0 : d.is * (exp(std::min(x / d.nvt, 60.0)) - 1); w = x * p.i; break; }
        case Kind::Zener: { Jn d = fit(p.g("vf"), 1, 1.3), z = fit(.5, .005, 2); p.v = x; p.i = t[0] < 0 || t[1] < 0 ? 0 : d.is * (exp(std::min(x / d.nvt, 60.0)) - 1) - z.is * exp(std::min((-x - p.g("vz") + .5) / z.nvt, 60.0)); w = x * p.i; break; }
        case Kind::Nmos: case Kind::Pmos: { double s = p.kind == Kind::Nmos ? 1 : -1; if (t[0] < 0 || t[1] < 0 || t[2] < 0) break; double vg = volts(t[0]), d = volts(t[1]), sr = volts(t[2]); double sgn = 1; if (s * (d - sr) < 0) std::swap(d, sr), sgn = -1; double vo = s * (vg - sr) - p.g("vth"), vds = s * (d - sr), k = 1 / (p.g("ron") * std::max(1.0, 10 - p.g("vth"))), id = vo <= 0 ? 0 : vds < vo ? k * (vo * vds - vds * vds / 2) : k / 2 * vo * vo;
            if (sgn < 0) { Jn j = fit(.8, 1, 1.2); id += j.is * (exp(std::min(vds / j.nvt, 60.0)) - 1); } p.v = volts(t[1]) - volts(t[2]); p.i = s * sgn * id; w = fabs(p.v * id); break; }
        case Kind::Npn: case Kind::Pnp: { double s = p.kind == Kind::Npn ? 1 : -1; if (t[0] < 0 || t[1] < 0 || t[2] < 0) break; Jn d = fit(.65, .001, 1); double be = s * (volts(t[0]) - volts(t[2])), bc = s * (volts(t[0]) - volts(t[1])); double ef = d.is * exp(std::min(be / VT, 40.0)), er = d.is * exp(std::min(bc / VT, 40.0)); p.v = volts(t[1]) - volts(t[2]); p.i = s * (ef - er - er / 4); w = fabs(p.v * p.i) + fabs(be * ef / p.g("hfe")); break; }
        case Kind::Battery: p.v = x; p.i = p.g("on") > .5 ? (p.g("v") - x) / std::max(p.g("r"), 1e-3) : 0; w = 0; break;
        case Kind::Load: p.v = x; p.i = x > .5 ? p.g("amp") : x * p.g("amp") / .5; break;
        case Kind::Motor: { double k = p.g("l") / dt; p.i = p.s1 = (x + k * p.s1 - p.g("ke") * p.s0) / (p.g("r") + k); p.v = x; double tq = p.g("ke") * p.i, ld = p.g("load"); if (p.g("jam") > .5) p.s0 = 0; else if (fabs(p.s0) < .5 && fabs(tq) <= ld) p.s0 = 0; else { double sg = fabs(p.s0) < .5 ? (tq > 0 ? 1 : -1) : (p.s0 > 0 ? 1 : -1), nw = p.s0 + (tq - ld * sg) * dt / std::max(p.g("jr"), 1e-9); if (p.s0 * nw < 0) nw = 0; p.s0 = nw; } p.s2 += p.s0 * dt; w = p.i * p.i * p.g("r"); break; }
        case Kind::Ldo: { double vo = volts(t[1]) - volts(t[2]), vi = volts(t[0]) - volts(t[2]); p.i = p.s0 > 0 && p.v <= p.s0 + 1e-6 ? std::max(0.0, 20 * (p.s0 - vo)) : 0; p.v = vo; w = std::max(0.0, (vi - vo) * p.i); break; }
        case Kind::Buck: { double vo = volts(t[1]) - volts(t[3]); p.i = p.s0 > 0 ? 20 * (p.s0 - vo) : 0; p.v = vo; w = std::max(0.0, p.i * vo * (1 / p.g("eff") - 1)); break; }
        case Kind::HalfBridge: { double g0 = volts(t[2]), vs = volts(t[0]) - g0, vo = volts(t[1]) - g0; p.v = vo; if (p.s1 > .5) { p.i = (p.s0 * vs - vo) / std::max(p.g("ron"), 1e-4); w = p.i * p.i * p.g("ron"); if (p.s0 > .001 && p.s0 < .999) w += fabs(p.i) * vs * .012; } else p.i = 0; break; }
        case Kind::Mcu: p.v = volts(t[0]) - volts(t[1]); p.i = p.v > .5 ? p.g("ma") * 1e-3 * std::min(1.0, p.v / 2.5) : 0; w = p.v * p.i; break;
        case Kind::OpAmp: for (int k = 0; k < 4; k++) { int o = k ? 7 + (k - 1) * 3 : 2; if ((int)t.size() > o && t[o] >= 0) p.j[k] = volts(t[o]); } p.v = volts(t[2]); break;
        case Kind::Servo: { p.v = volts(t[0]) - volts(t[2]); double us = 0; for (auto& q : parts) if (q.kind == Kind::Mcu && mcus.count(q.ref) && mcus[q.ref]->running) for (auto& g : q.gpio) if (g.second == t[1] && t[1] >= 0) { auto& k = mcus[q.ref]->pin[g.first]; if (k.pwm && k.freq > 30 && k.freq < 400) us = k.duty / k.freq * 1e6; }
            p.s1 = 0; if (us > 300 && p.v > 3) { double want = std::max(0.0, std::min(180.0, (us - 544) / (2400 - 544) * 180)), d = want - p.s0, mx = 400 * dt; if (fabs(d) > .5) p.s1 = 1; p.s0 += std::max(-mx, std::min(mx, d)); } p.i = p.v > 3 ? (p.s1 > .5 ? p.g("ma") * 1e-3 : 6e-3) : 0; break; }
        case Kind::Pot: p.v = volts(t[1]) - volts(t[2]); p.i = (volts(t[0]) - volts(t[2])) / p.g("r"); break;
        case Kind::Ldr: case Kind::Ntc: { double r = p.kind == Kind::Ldr ? std::max(50.0, p.g("r10") * pow(p.g("lux") / 10, -.7)) : p.g("r25") * exp(p.g("beta") * (1 / (p.g("temp") + 273.15) - 1 / 298.15)); p.v = x; p.i = x / std::max(r, .1); break; }
        case Kind::Buzzer: p.v = x; p.i = x / std::max(1.0, p.g("r")); p.s0 += (x * x - p.s0) * std::min(1.0, dt / .02); break;
        case Kind::Oled: case Kind::Lcd: case Kind::Bme280: p.v = x; if (x < 2 && !p.px.empty() && p.kind != Kind::Bme280) p.px.clear(); break;
        case Kind::NeoPixel: p.v = volts(t[0]) - volts(t[2]); if (p.v < 2.5) p.px.clear(); break;
        case Kind::Sonar: case Kind::Dht: case Kind::Ds18b20: case Kind::Pir: case Kind::Analog: p.v = volts(t[0]) - volts(t.back()); break;
        case Kind::Plugin: case Kind::Signal: case Kind::Remote: p.v = x; break;
        default: break;
        }
        p.watts = w; double rth = p.g("rth") > 0 ? p.g("rth") : p.kind == Kind::Mcu ? 40 : p.kind == Kind::Fuse ? 60 : 100; p.temp += (25 + w * rth - p.temp) * dt / 5;
    }
}

vector<string> Sim::warnings() const {
    vector<string> o;
    for (auto& p : parts) { if (p.removed) continue;
        if (p.blown) o.push_back(p.ref + ": fuse is blown");
        if (p.temp > 125) o.push_back(p.ref + ": " + std::to_string((int)p.temp) + " C, too hot");
        if (p.kind == Kind::Resistor && p.g("pmax") > 0 && fabs(p.watts) > p.g("pmax")) o.push_back(p.ref + ": " + eng(p.watts, "W") + ", rated for " + eng(p.g("pmax"), "W"));
        if (p.kind == Kind::Capacitor && p.g("vmax") > 0 && fabs(p.v) > p.g("vmax")) o.push_back(p.ref + ": " + eng(p.v, "V") + " on a " + eng(p.g("vmax"), "V") + " capacitor");
        if (p.kind == Kind::Capacitor && p.v < -1 && p.lib.find("CP_") != string::npos) o.push_back(p.ref + ": electrolytic capacitor is reversed");
        if (p.kind == Kind::Led && p.i > p.g("imax")) o.push_back(p.ref + ": " + eng(p.i, "A") + ", LED allows " + eng(p.g("imax"), "A"));
        if (p.kind == Kind::HalfBridge && p.latched) o.push_back(p.ref + ": overcurrent shutdown");
        if (p.kind == Kind::Battery && p.g("on") > .5 && fabs(p.i) > 30) o.push_back(p.ref + ": " + eng(p.i, "A") + " from the supply, looks like a short circuit");
        if (p.kind == Kind::Mcu) { if (p.v > (p.g("adc") > 0 ? 3.7 : 5.6)) o.push_back(p.ref + ": supply " + eng(p.v, "V") + " is too high"); for (auto& g : p.gpio) if (volts(g.second) - volts(p.t[1]) > p.v + .5 && volts(g.second) > 1) o.push_back(p.ref + ": pin " + std::to_string(g.first) + " sees " + eng(volts(g.second), "V") + ", above its supply"); }
    }
    return o;
}
string Sim::uploadTo(const string& ref, const string& src) { Mcu* m = mcu(ref); if (!m) return "No microcontroller called '" + ref + "' on this board."; string e = m->compile(src); if (e.empty()) code[m->ref] = src; return e; }

// ---- setup files: one command per line, quotes around names with spaces
static string q(const string& s) { return s.find_first_of(" \t\"") == string::npos && !s.empty() ? s : "\"" + s + "\""; }
static vector<string> split(const string& l) { vector<string> o; size_t i = 0; while (i < l.size()) { while (i < l.size() && isspace((unsigned char)l[i])) i++; if (i >= l.size()) break; string w; bool in = false; while (i < l.size() && (in || !isspace((unsigned char)l[i]))) { if (l[i] == '"') in = !in; else w += l[i]; i++; } o.push_back(w); } return o; }
string Sim::saveText() const {
    std::ostringstream o; o << "# BoardSim setup\n"; Sim fresh; bool ref = !board.path.empty() && fresh.load(board.path).empty(); char nb[40];
    if (!board.path.empty()) o << "board " << q(std::filesystem::u8path(board.path).filename().u8string()) << "\n";
    for (auto& p : parts) { const Part* d = ref ? fresh.find(p.ref) : nullptr;
        if (!d) { o << "add " << info(p.kind).name << " " << q(p.ref); for (int t : p.t) o << " " << (t < 0 ? "-" : q(board.nets[t])); o << "\n"; }
        else if (d->kind != p.kind || d->t != p.t) { o << "kind " << q(p.ref) << " " << info(p.kind).name; for (int t : p.t) o << " " << (t < 0 ? "-" : q(board.nets[t])); o << "\n"; }
        for (auto& k : p.p) { double def = 0; bool have = false; if (d && d->p.count(k.first)) def = d->g(k.first.c_str()), have = true; else for (auto& x : info(p.kind).params) if (k.first == x.key) def = x.def, have = true; if (!have || def != k.second) { snprintf(nb, sizeof nb, "%.10g", k.second); o << "set " << q(p.ref) << " " << k.first << " " << nb << "\n"; } }
        for (auto& g : p.gpio) if (!d || !d->gpio.count(g.first) || d->gpio.at(g.first) != g.second) if (g.second >= 0) o << "gpio " << q(p.ref) << " " << g.first << " " << q(board.nets[g.second]) << "\n";
        if (p.removed) o << "remove " << q(p.ref) << "\n"; if (p.shorted) o << "short " << q(p.ref) << "\n"; }
    return o.str();
}
string Sim::save(const string& path) const { std::ofstream f(std::filesystem::u8path(path)); if (!f) return "Cannot write " + path; f << saveText(); for (auto& c : code) { string fn = path + "." + c.first + ".ino"; std::ofstream g(std::filesystem::u8path(fn)); g << c.second; f << "code " << q(c.first) << " " << q(std::filesystem::u8path(fn).filename().u8string()) << "\n"; } return ""; }
string Sim::loadSetup(const string& path) {
    bool ok; string s = readFile(path, ok); if (!ok) return "Cannot open " + path; auto dir = std::filesystem::u8path(path).parent_path(); std::istringstream in(s); string l, rest; vector<std::pair<string, string>> codes;
    while (std::getline(in, l)) { auto w = split(l); if (w.size() == 2 && w[0] == "board") { string e = load((dir / std::filesystem::u8path(w[1])).u8string()); if (!e.empty()) return e; } else if (w.size() == 1 && w[0] == "blank") blank("bench"); else if (w.size() == 3 && w[0] == "code") codes.push_back({w[1], w[2]}); else rest += l + "\n"; }
    string e = loadText(rest); for (auto& c : codes) { bool k; string src = readSketch((dir / std::filesystem::u8path(c.second)).u8string(), k); if (!k) { e += "Cannot open " + c.second + "\n"; continue; } code[c.first] = src; string u = uploadTo(c.first, src); if (!u.empty()) e += c.first + ": " + u + "\n"; } reset(); return e;
}
string Sim::loadText(const string& s) {
    std::istringstream in(s); string l, err; int no = 0;
    while (std::getline(in, l)) { no++; auto w = split(l); if (w.empty() || w[0][0] == '#') continue; auto bad = [&](const string& m) { err += "Line " + std::to_string(no) + ": " + m + "\n"; };
        auto nets = [&](size_t i) { vector<int> t; for (; i < w.size(); i++) t.push_back(w[i] == "-" ? -1 : board.addNet(w[i])); return t; };
        if (w[0] == "add" && w.size() >= 3) { Kind k = kindByName(w[1]); if (k == Kind::COUNT) { bad("unknown part type " + w[1]); continue; } if (find(w[2])) { bad(w[2] + " exists already"); continue; } auto t = nets(3); addBench(k, w[2], t); continue; }
        Part* p = w.size() > 1 ? find(w[1]) : nullptr; if (!p) { bad("no part " + (w.size() > 1 ? w[1] : string("name given"))); continue; }
        if (w[0] == "kind" && w.size() >= 3) { Kind k = kindByName(w[2]); if (k == Kind::COUNT) { bad("unknown part type " + w[2]); continue; } p->t = nets(3); setKind(*p, k); }
        else if (w[0] == "set" && w.size() == 4) { if (!p->p.count(w[2])) bad(p->ref + " has no parameter " + w[2]); else p->p[w[2]] = atof(w[3].c_str()); }
        else if (w[0] == "gpio" && w.size() == 4) p->gpio[atoi(w[2].c_str())] = board.addNet(w[3]);
        else if (w[0] == "remove") p->removed = true; else if (w[0] == "short") p->shorted = true; else if (w[0] == "restore") p->removed = p->shorted = false; else bad("unknown command " + w[0]); }
    rebuild(); return err;
}
