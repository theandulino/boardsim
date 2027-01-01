// Recognises parts from reference, value, footprint and pin names.
#include "sim.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>

using std::string; using std::vector;
static string up(string s) { for (auto& c : s) c = (char)toupper((unsigned char)c); return s; }
static bool has(const string& s, std::initializer_list<const char*> l) { for (auto x : l) if (s.find(x) != string::npos) return true; return false; }

double parseValue(const string& str, bool& ok) {
    ok = false; size_t i = 0; string s = str;
    while (i < s.size() && s[i] == ' ') i++;
    if (i >= s.size() || !(isdigit((unsigned char)s[i]) || s[i] == '.')) return 0;
    string n; double mul = 1; bool dot = false, suffix = false;
    for (; i < s.size(); i++) {
        unsigned char c = s[i];
        if (isdigit(c)) n += c;
        else if (c == '.' || (c == ',' && i + 1 < s.size() && isdigit((unsigned char)s[i + 1]))) { if (dot) break; n += '.'; dot = true; }
        else if (!suffix) {
            suffix = true; while (i < s.size() && s[i] == ' ') i++; c = i < s.size() ? s[i] : 0;
            switch (c) { case 'p': mul = 1e-12; break; case 'n': mul = 1e-9; break; case 'u': mul = 1e-6; break; case 0xC2: case 0xCE: i++; mul = 1e-6; break;
                case 'm': mul = 1e-3; break; case 'k': case 'K': mul = 1e3; break; case 'M': mul = 1e6; break; case 'G': mul = 1e9; break; case 'R': case 'r': mul = 1; break; default: goto end; }
            if (!dot && i + 1 < s.size() && isdigit((unsigned char)s[i + 1])) { n += '.'; dot = true; } else break;   // 4k7
        } else break;
    }
end: ok = !n.empty(); return atof(n.c_str()) * mul;
}
// "35V" in "10uF 35V"
static double ratedVolts(const string& s) {
    for (size_t i = 1; i < s.size(); i++) if ((s[i] == 'V' || s[i] == 'v') && isdigit((unsigned char)s[i - 1]) && (i + 1 == s.size() || !isalnum((unsigned char)s[i + 1]))) {
        size_t j = i; while (j > 0 && (isdigit((unsigned char)s[j - 1]) || s[j - 1] == '.')) j--; return atof(s.substr(j, i - j).c_str()); }
    return 0;
}
// Output voltage from a regulator name: AMS1117-3.3, AP2112K-3.3, L7805, HT7333, XC6206P332, MIC5219-3.3
static double regVolts(const string& n) {
    for (const char* k : {"78L", "78M", "7800", "78"}) { size_t p = n.find(k); if (p != string::npos && p + strlen(k) + 2 <= n.size() && isdigit((unsigned char)n[p + strlen(k)])) { double x = atof(n.substr(p + strlen(k), 2).c_str()); if (x >= 3 && x <= 24) return x == 33 ? 3.3 : x; } }
    if (has(n, {"3.3", "3V3", "3P3", "-33", "P332", "HT7333", "7333"})) return 3.3;
    if (has(n, {"5.0", "5V0", "-50", "-5", "P502", "HT7350", "7350"})) return 5;
    if (has(n, {"1.8", "1V8", "-18"})) return 1.8;
    if (has(n, {"2.5", "2V5", "-25"})) return 2.5;
    if (has(n, {"2.8", "2V8", "-28"})) return 2.8;
    if (has(n, {"1.2", "1V2", "-12"})) return n.find("1117") != string::npos && !has(n, {"1.2", "1V2"}) ? 12 : 1.2;
    if (has(n, {"3.0", "3V0", "-30"})) return 3.0;
    if (has(n, {"12V", "12.0"})) return 12;
    return 0;
}
static int gpioOf(const string& fnRaw, bool avr) {
    string f = up(fnRaw); if (f.empty()) return -1;
    auto num = [&](size_t p) { return p < f.size() && isdigit((unsigned char)f[p]) ? atoi(f.c_str() + p) : -1; };
    for (const char* k : {"GPIO", "IO", "GP"}) { size_t p = f.find(k); while (p != string::npos) { if (p == 0 || !isalnum((unsigned char)f[p - 1])) { size_t q = p + strlen(k); if (q < f.size() && f[q] == '_') q++; int n = num(q); if (n >= 0) return n; } p = f.find(k, p + 1); } }
    for (size_t i = 0; i + 2 < f.size() + 0u; i++) if (f[i] == 'P' && f[i + 1] >= 'A' && f[i + 1] <= 'H' && isdigit((unsigned char)f[i + 2]) && (i == 0 || !isalnum((unsigned char)f[i - 1]))) {
        int port = f[i + 1] - 'A', n = num(i + 2);
        if (!avr) return port * 16 + n;
        if (port == 3) return n; if (port == 1) return 8 + n; if (port == 2) return 14 + n; return 100 + port * 16 + n; }
    if ((f[0] == 'D' || f[0] == 'A') && f.size() <= 3 && num(1) >= 0) return f[0] == 'A' ? 14 + num(1) : num(1);
    return -1;
}

void Sim::guess(Part& P, const Footprint& f) {
    string ref = up(f.ref), val = up(f.value), lib = up(f.lib), nm = val + " " + lib.substr(lib.find(':') == string::npos ? 0 : lib.find(':') + 1);
    string pre; for (char c : ref) { if (!isalpha((unsigned char)c)) break; pre += c; }
    std::map<string, int> byNum; std::map<string, int> byFn; std::set<string> nums; std::set<int> usedNets; vector<string> order;
    for (auto& q : f.pads) { if (q.num.empty()) continue;
        if (!nums.count(q.num)) { nums.insert(q.num); order.push_back(q.num); byNum[q.num] = q.net; } else if (byNum[q.num] < 0) byNum[q.num] = q.net;
        if (q.net >= 0) usedNets.insert(q.net); string fn = up(q.fn); if (!fn.empty() && (!byFn.count(fn) || byFn[fn] < 0)) byFn[fn] = q.net; }
    auto N = [&](const char* n) { auto i = byNum.find(n); return i == byNum.end() ? -1 : i->second; };
    auto F = [&](std::initializer_list<const char*> l) { for (auto n : l) { auto i = byFn.find(n); if (i != byFn.end()) return i->second; } return -1; };
    auto hasF = [&](std::initializer_list<const char*> l) { for (auto n : l) if (byFn.count(n)) return true; return false; };
    auto set = [&](Kind k, vector<int> t, const string& note) { P.kind = k; P.t = t; P.p.clear(); for (auto& d : info(k).params) P.p[d.key] = d.def; P.note = note; };
    int n = (int)nums.size(); bool ok; double x = parseValue(f.value, ok);
    int a = n ? byNum[order[0]] : -1, c = n > 1 ? byNum[order[1]] : -1;
    if (n == 2 && N("1") != -1 ) { a = N("1"); c = N("2"); }
    auto size = [&](double d) { if (has(lib, {"0201"})) return .05; if (has(lib, {"0402"})) return .063; if (has(lib, {"0603"})) return .1; if (has(lib, {"0805"})) return .125; if (has(lib, {"1206"})) return .25; if (has(lib, {"1210"})) return .5; if (has(lib, {"2010"})) return .75; if (has(lib, {"2512"})) return 1.; return d; };
    bool dnp = has(val, {"DNP", "DNF", "DNI"}) || val == "NC";
    if (pre == "H" || pre == "MH" || pre == "TP" || pre == "FID" || pre == "LOGO" || pre == "Y" || pre == "X" || usedNets.size() < 1 || has(lib, {"MOUNTINGHOLE", "TESTPOINT", "FIDUCIAL"})) { set(Kind::Ignored, {}, usedNets.empty() ? "not connected" : pre == "Y" || pre == "X" ? "crystal, not needed for the simulation" : "mechanical"); return; }
    if (dnp) { set(Kind::Ignored, {}, "marked as not fitted"); return; }
    // ---- modules and sensors
    auto mod = [&](Kind k, std::initializer_list<std::initializer_list<const char*>> fn, std::initializer_list<const char*> pins, const char* note) { vector<int> t; size_t i = 0; vector<const char*> pn(pins); for (auto& l : fn) { int x = F(l); if (x < 0 && i < pn.size()) x = N(pn[i]); t.push_back(x); i++; } set(k, t, note); };
    if (has(nm, {"SSD1306", "SH1106", "OLED"})) { mod(Kind::Oled, {{"VCC", "VDD", "VIN"}, {"GND", "VSS"}, {"SDA"}, {"SCL", "SCK"}}, {"2", "1", "4", "3"}, "OLED display, check the pin order"); return; }
    if (has(nm, {"LCD1602", "LCD2004", "LCD-1602", "LCM1602"}) && n <= 6) { mod(Kind::Lcd, {{"VCC", "VDD"}, {"GND", "VSS"}, {"SDA"}, {"SCL"}}, {"2", "1", "3", "4"}, "character display with I2C adapter"); if (has(nm, {"2004"})) P.p["cols"] = 20, P.p["rows"] = 4; return; }
    if (has(nm, {"DHT11", "DHT22", "AM2302"})) { mod(Kind::Dht, {{"VCC", "VDD"}, {"DATA", "IO", "SDA"}, {"GND"}}, {"1", "2", "4"}, "temperature and humidity sensor"); return; }
    if (has(nm, {"DS18B20"})) { mod(Kind::Ds18b20, {{"VDD", "VCC"}, {"DQ"}, {"GND"}}, {"3", "2", "1"}, "temperature sensor"); return; }
    if (has(nm, {"BME280", "BMP280"}) && hasF({"SDA", "SDI"})) { mod(Kind::Bme280, {{"VDD", "VCC", "VIN"}, {"GND"}, {"SDA", "SDI"}, {"SCL", "SCK"}}, {}, "climate sensor"); return; }
    if (has(nm, {"HC-SR04", "HCSR04"})) { mod(Kind::Sonar, {{"VCC"}, {"TRIG"}, {"ECHO"}, {"GND"}}, {"1", "2", "3", "4"}, "ultrasonic distance sensor"); return; }
    if (has(nm, {"HC-SR501", "AM312"})) { mod(Kind::Pir, {{"VCC", "+"}, {"OUT"}, {"GND", "-"}}, {"1", "2", "3"}, "motion sensor"); return; }
    if (has(nm, {"WS2812", "SK6812", "NEOPIXEL", "WS2813"})) { mod(Kind::NeoPixel, {{"VDD", "VCC"}, {"DIN", "DI"}, {"GND", "VSS"}, {"DOUT", "DO"}}, {"1", "4", "3", "2"}, "addressable colour LED"); return; }
    if (((pre == "RV" || pre == "POT" || pre == "VR") && n == 3) || (n == 3 && has(lib, {"POTENTIOMETER"}))) { set(Kind::Pot, {N("1"), N("2"), N("3")}, "potentiometer"); if (ok) P.p["r"] = x; return; }
    if (n == 2 && (pre == "TH" || pre == "NTC" || pre == "RT" || has(nm, {"THERMISTOR", "NTC"}))) { set(Kind::Ntc, {a, c}, "thermistor"); if (ok) P.p["r25"] = x; return; }
    if (n == 2 && (pre == "LDR" || has(nm, {"LDR", "GL55", "PHOTORES"}))) { set(Kind::Ldr, {a, c}, "light dependent resistor"); return; }
    if (n == 2 && (pre == "BZ" || pre == "LS" || pre == "SPK" || has(nm, {"BUZZER"}))) { set(Kind::Buzzer, {a, c}, "buzzer"); return; }
    // ---- chips by name
    if (has(nm, {"BTN89", "BTN79", "BTS79", "IFX007"})) { set(Kind::HalfBridge, {N("7"), N("8") >= 0 ? N("8") : N("4"), N("1"), N("2"), N("3"), N("6")}, "half bridge with current sense"); return; }
    bool ic = pre == "U" || pre == "IC" || pre == "VR" || pre == "MOD" || pre == "A" || pre == "PS" || pre == "REG" || pre == "M";
    if (ic || has(nm, {"ESP32", "ESP-12", "ESP8266"})) {
        bool esp = has(nm, {"ESP32", "ESP-12", "ESP8266", "ESP-WROOM", "WEMOS", "NODEMCU", "LOLIN", "XIAO"}), avr = has(nm, {"ATMEGA", "ATTINY", "ARDUINO", "PRO_MINI"}), arm = has(nm, {"STM32", "RP2040", "RP2350", "PICO", "SAMD", "NRF5", "CH32", "GD32", "TEENSY"});
        if (esp || avr || arm) {
            set(Kind::Mcu, {-1, -1, -1}, "microcontroller"); P.mcuName = f.value;
            for (auto& q : f.pads) { int g = gpioOf(q.fn, avr); if (g >= 0 && q.net >= 0) P.gpio[g] = q.net;
                string z = up(q.fn); if (q.net < 0) continue;
                if (P.t[0] < 0 && (has(z, {"3V3", "VDD", "VCC", "3.3V", "IOVDD"}) || z == "VBAT")) P.t[0] = q.net;
                if (P.t[1] < 0 && (has(z, {"GND", "VSS"}) || z == "EP")) P.t[1] = q.net;
                if (P.t[2] < 0 && (z == "EN" || has(z, {"CHIP_PU", "RESET", "NRST", "RUN", "RST"}))) P.t[2] = q.net; }
            if (P.gpio.empty()) {      // no pin names stored in the board: known modules
                struct M { const char* key; vector<std::pair<const char*, int>> io; const char *v, *g, *en; };
                static const vector<M> tab = {
                    {"ESP32-C3-WROOM-02", {{"3", 4}, {"4", 5}, {"5", 6}, {"6", 7}, {"7", 8}, {"8", 9}, {"10", 10}, {"11", 20}, {"12", 21}, {"13", 18}, {"14", 19}, {"15", 3}, {"16", 2}, {"17", 1}, {"18", 0}}, "1", "9", "2"},
                    {"ESP32-S3-WROOM-1", {{"4", 4}, {"5", 5}, {"6", 6}, {"7", 7}, {"8", 15}, {"9", 16}, {"10", 17}, {"11", 18}, {"12", 8}, {"13", 19}, {"14", 20}, {"15", 3}, {"16", 46}, {"17", 9}, {"18", 10}, {"19", 11}, {"20", 12}, {"21", 13}, {"22", 14}, {"23", 21}, {"24", 47}, {"25", 48}, {"26", 45}, {"27", 0}, {"28", 35}, {"29", 36}, {"30", 37}, {"31", 38}, {"32", 39}, {"33", 40}, {"34", 41}, {"35", 42}, {"36", 44}, {"37", 43}, {"38", 2}, {"39", 1}}, "2", "1", "3"},
                    {"WROOM-32", {{"4", 36}, {"5", 39}, {"6", 34}, {"7", 35}, {"8", 32}, {"9", 33}, {"10", 25}, {"11", 26}, {"12", 27}, {"13", 14}, {"14", 12}, {"16", 13}, {"23", 15}, {"24", 2}, {"25", 0}, {"26", 4}, {"27", 16}, {"28", 17}, {"29", 5}, {"30", 18}, {"31", 19}, {"33", 21}, {"34", 3}, {"35", 1}, {"36", 22}, {"37", 23}}, "2", "1", "3"},
                    {"ATMEGA328", {{"30", 0}, {"31", 1}, {"32", 2}, {"1", 3}, {"2", 4}, {"9", 5}, {"10", 6}, {"11", 7}, {"12", 8}, {"13", 9}, {"14", 10}, {"15", 11}, {"16", 12}, {"17", 13}, {"23", 14}, {"24", 15}, {"25", 16}, {"26", 17}, {"27", 18}, {"28", 19}}, "4", "3", "29"}};
                for (auto& m : tab) if (has(nm, {m.key})) { for (auto& q : m.io) if (N(q.first) >= 0) P.gpio[q.second] = N(q.first); P.t = {N(m.v), N(m.g), N(m.en)}; break; }
            }
            P.p["adc"] = has(nm, {"C3"}) ? 2.5 : esp ? 3.1 : 0; P.p["bits"] = avr ? 10 : 12; P.p["ma"] = esp ? 30 : 12; P.p["vmin"] = avr ? 2.7 : esp ? 2.8 : 1.9;
            if (P.gpio.empty()) P.note = "microcontroller, but the board file has no pin names: assign pins by hand";
            return;
        }
        if (has(nm, {"AP6320"})) { bool fix = has(nm, {"AP63203", "AP63205"}); set(Kind::Buck, {N("3"), N("5"), N("1"), N("4"), N("2")}, "switching regulator, averaged model"); P.p["vref"] = has(nm, {"AP63203"}) ? 3.3 : has(nm, {"AP63205"}) ? 5 : .8; (void)fix; return; }
        bool sw = hasF({"SW", "LX", "PH", "VSW"}) && hasF({"FB", "VFB", "VSENSE", "FEEDBACK"});
        int vin = F({"VIN", "VI", "IN", "PVIN", "VCC", "V_IN", "VDD", "+VIN", "INPUT"}), vout = F({"VOUT", "VO", "OUT", "+VOUT", "OUTPUT"}), gn = F({"GND", "AGND", "VSS", "GND/ADJ", "ADJ/GND", "ADJ", "PGND", "GND1"}), en = F({"EN", "~{SHDN}", "ON/OFF", "CE", "ENABLE", "ON/~{OFF}", "SHDN", "~{ON}/OFF"});
        if (sw) { set(Kind::Buck, {vin, F({"SW", "LX", "PH", "VSW"}), F({"FB", "VFB", "VSENSE", "FEEDBACK"}), gn, en}, "switching regulator, averaged step-down model");
            double r = regVolts(val); P.p["vref"] = r ? r : has(nm, {"LM2596", "LM2576", "TPS5430", "TPS5450"}) ? 1.23 : has(nm, {"TPS562", "TPS563"}) ? .768 : has(nm, {"TPS6213", "MP2307", "MP1584", "MP2315"}) ? .8 : .8;
            if (!r) P.note += ", check the feedback voltage"; return; }
        double rv = regVolts(val);
        bool r1117 = has(nm, {"1117", "1085", "1084"}), r78 = has(nm, {"7805", "7812", "7809", "7808", "7833", "L78", "LM78"}), r5 = has(nm, {"AP2112", "MIC5219", "MIC5205", "LP5907", "LP2985", "ME6211", "RT9013", "SPX3819", "TLV70", "TLV75", "AP2127", "RT9193", "TPS73", "MCP1802", "NCP1117"}), r3 = has(nm, {"HT73", "HT75", "XC6206", "MCP1700", "MCP1702", "AP2120", "XC6201", "HT71"});
        if ((vin >= 0 && vout >= 0 && gn >= 0 && n <= 8) || r1117 || r78 || r5 || r3) {
            vector<int> t = {vin, vout, gn, en};
            if (vin < 0 || vout < 0) { if (r1117) t = {N("3"), N("2"), N("1"), -1}; else if (r78) t = {N("1"), N("3"), N("2"), -1}; else if (r5) t = {N("1"), N("5"), N("2"), N("3")}; else if (r3) t = {N("3"), N("2"), N("1"), -1}; }
            set(Kind::Ldo, t, rv ? "linear regulator" : "linear regulator, output voltage not in the name: check it"); P.p["vout"] = rv ? rv : 3.3; P.p["drop"] = r1117 ? 1.1 : r78 ? 2 : .25; P.p["ilim"] = r78 ? 1.5 : r1117 ? 1 : .6; P.p["rth"] = r78 ? 50 : 90; return; }
        if (has(nm, {"LM358", "LM2904", "TL072", "TL082", "MCP6002", "MCP602", "NE5532", "LM393", "TLV2372", "OPA2"}) && n == 8) { set(Kind::OpAmp, {N("3"), N("2"), N("1"), N("8"), N("4"), N("5"), N("6"), N("7")}, "dual op amp"); return; }
        if (has(nm, {"LM324", "TL074", "TL084", "MCP6004", "LM339"}) && n == 14) { set(Kind::OpAmp, {N("3"), N("2"), N("1"), N("4"), N("11"), N("5"), N("6"), N("7"), N("10"), N("9"), N("8"), N("12"), N("13"), N("14")}, "quad op amp"); return; }
        if (has(nm, {"USBLC6", "PRTR5", "TPD4", "ESD"})) { set(Kind::Ignored, {}, "ESD protection, idle in normal use"); return; }
        set(Kind::Unknown, {}, "unknown chip: pick a model, or leave it out"); return;
    }
    if (pre == "R" || pre == "RS" || pre == "RSENSE") { if (n == 2) { set(Kind::Resistor, {a, c}, "resistor"); if (ok) P.p["r"] = std::max(x, 1e-3); else P.note = "resistor without a readable value: check it"; P.p["pmax"] = size(.25); return; }
        if (n == 3) { set(Kind::Unknown, {}, "three-pin resistor or potentiometer: pick a model"); return; } }
    if ((pre == "C" || pre == "CP" || pre == "EC") && n == 2) { set(Kind::Capacitor, {a, c}, "capacitor"); if (ok) { bool unit = val.find('F') != string::npos || has(f.value, {"p", "n", "u", "\xC2\xB5", "\xCE\xBC", "m"}); P.p["c"] = unit ? x : x * 1e-6; } else P.note = "capacitor without a readable value: check it"; P.p["vmax"] = ratedVolts(f.value); return; }
    if ((pre == "L" || pre == "FB") && n == 2) { if (pre == "FB" || has(val, {"MHZ", "FERRITE"}) || (ok && f.value.find("H") == string::npos && has(f.value, {"R"}))) { set(Kind::Link, {a, c}, "ferrite bead, small resistance at DC"); P.p["r"] = .1; return; } set(Kind::Inductor, {a, c}, "inductor"); if (ok) P.p["l"] = x; else P.note = "inductor without a readable value: check it"; return; }
    if (pre == "F" || pre == "PTC") if (n == 2) { set(Kind::Fuse, {a, c}, "fuse"); bool o2; string v2 = f.value; double am = parseValue(v2, o2); if (o2 && am > 0 && am < 100) P.p["amp"] = am; return; }
    if (pre == "JP" || pre == "SJ" || pre == "W" || pre == "NT") if (n == 2) { bool open = has(nm, {"OPEN"}); set(Kind::Switch, {a, c}, "jumper"); P.p["spring"] = 0; P.p["on"] = open || has(nm, {"PINHEADER"}) ? 0 : 1; return; }
    if (pre == "SW" || pre == "S" || pre == "BTN" || pre == "PB" || pre == "KEY") { vector<int> u(usedNets.begin(), usedNets.end()); if (u.size() == 2) { set(Kind::Switch, {a >= 0 ? a : u[0], u[0] == (a >= 0 ? a : u[0]) ? u[1] : u[0]}, "button or switch"); P.p["spring"] = has(nm, {"DIP", "SLIDE", "TOGGLE", "SPDT", "ROCKER", "DPDT"}) ? 0 : 1; return; } }
    if (pre == "D" || pre == "LED" || pre == "ZD" || pre == "TVS" || pre == "CR" || pre == "DZ") if (n == 2) {
        int A = hasF({"A"}) ? F({"A"}) : byNum.count("A") ? N("A") : c, K = hasF({"K"}) ? F({"K"}) : byNum.count("K") ? N("K") : a;
        if (pre == "LED" || has(nm, {"LED"}) || has(val, {"RED", "GREEN", "BLUE", "WHITE", "YELLOW", "GRUEN", "ROT"})) { set(Kind::Led, {A, K}, "LED"); if (has(nm, {"BLUE", "WHITE", "BLAU", "WEISS"})) P.p["vf"] = 3; return; }
        double z = 0; for (size_t i = 1; i + 1 < val.size(); i++) if (val[i] == 'V' && isdigit((unsigned char)val[i - 1]) && isdigit((unsigned char)val[i + 1])) { size_t j = i; while (j && isdigit((unsigned char)val[j - 1])) j--; z = atof((val.substr(j, i - j) + "." + val.substr(i + 1, 1)).c_str()); }
        bool tvs = has(nm, {"SMBJ", "SMAJ", "SMCJ", "P6KE", "1.5KE", "TVS"});
        if (tvs || pre == "ZD" || pre == "DZ" || has(nm, {"ZENER", "BZT", "BZX", "BZV", "MMSZ", "1N47", "1N52"}) || z || (ok && val.find('V') != string::npos && ratedVolts(val) > 0)) {
            if (!z) z = ratedVolts(val); if (!z && tvs) { size_t p = val.find_first_of("0123456789", val.find('J') == string::npos ? 0 : val.find('J')); if (p != string::npos) z = atof(val.c_str() + p); }
            set(Kind::Zener, {A, K}, tvs ? "TVS diode" : "Zener diode"); P.p["vz"] = z ? (tvs ? z * 1.17 : z) : 5.1; if (!z) P.note += ", breakdown voltage not in the value: check it"; return; }
        bool sch = has(nm, {"SCHOTTKY", "B58", "SS1", "SS2", "SS3", "SS5", "BAT", "1N58", "MBR", "SK3", "B5819", "B140", "B340", "PMEG", "RB", "STPS"});
        set(Kind::Diode, {A, K}, sch ? "Schottky diode" : "diode"); P.p["vf"] = sch ? .4 : .75; return; }
    if (pre == "Q" || pre == "T" || pre == "TR" || pre == "M") {
        bool pch = has(nm, {"AO3401", "AO4407", "AO4409", "SI2301", "SI2305", "DMG2305", "DMP", "AOD4185", "AOD403", "AOD409", "IRF4905", "IRF9", "IRLML64", "IRLML52", "IRLML2244", "BSS84", "FDN340", "FDN306", "NTR4101", "PMOS", "TP0610", "FQP27P", "NDT"}), pnp = has(nm, {"3906", "2907", "BC557", "BC556", "BC558", "BC856", "BC857", "BC858", "BC807", "8550", "BC327", "PNP", "TIP42", "BD140", "MMBTA92", "2N5401"}), npn = has(nm, {"3904", "2222", "BC547", "BC546", "BC548", "BC549", "BC846", "BC847", "BC848", "BC817", "8050", "BC337", "NPN", "TIP12", "TIP31", "BD139", "S9013", "S9014", "2SC", "MMBTA42", "BCX", "BC107", "BC237", "BC307"});
        bool bjt = npn || pnp || hasF({"B", "C", "E"});
        int t1, t2, t3; bool pw = has(lib, {"TO-252", "TO-263", "TO-220", "TO-251", "TO-247", "SOT-223", "DPAK", "D2PAK"}), so8 = n >= 8;
        if (bjt) { if (hasF({"B"})) { t1 = F({"B"}); t2 = F({"C"}); t3 = F({"E"}); } else if (pw) { t1 = N("1"); t2 = N("2"); t3 = N("3"); } else if (has(lib, {"TO-92"})) { t1 = N("2"); if (has(nm, {"BC"})) { t2 = N("1"); t3 = N("3"); } else { t2 = N("3"); t3 = N("1"); } } else { t1 = N("1"); t2 = N("3"); t3 = N("2"); }
            set(pnp ? Kind::Pnp : Kind::Npn, {t1, t2, t3}, pnp ? "PNP transistor" : npn ? "NPN transistor" : "transistor, taken as NPN: check it"); return; }
        if (hasF({"G"}) && hasF({"D"}) && hasF({"S"})) { t1 = F({"G"}); t2 = F({"D"}); t3 = F({"S"}); } else if (so8) { t1 = N("4"); t2 = N("5"); t3 = N("1"); } else if (pw) { t1 = N("1"); t2 = N("2"); t3 = N("3"); } else { t1 = N("1"); t2 = N("3"); t3 = N("2"); }
        bool known = pch || has(nm, {"BSS138", "2N7002", "AO34", "AO44", "IRLZ", "IRF", "AOD4", "SI23", "BSC", "IRLML", "NMOS", "BSS123", "FDN", "DMN", "IRL", "STP", "AON"});
        if (n >= 3) { set(pch ? Kind::Pmos : Kind::Nmos, {t1, t2, t3}, pch ? "P-channel MOSFET" : known ? "N-channel MOSFET" : "transistor, taken as N-channel MOSFET: check it");
            if (has(nm, {"BSS138", "2N7002", "BSS84", "BSS123"})) { P.p["ron"] = has(nm, {"BSS84"}) ? 6 : 1.5; P.p["vth"] = has(nm, {"BSS138"}) ? 1.2 : 1.8; } else if (has(nm, {"AOD4185"})) { P.p["ron"] = .015; P.p["vth"] = 2; } else if (has(nm, {"AO3401", "SI2301", "AO3400", "SI2302"})) { P.p["ron"] = .05; P.p["vth"] = .9; }
            if (pw) P.p["rth"] = 50; return; } }
    if (pre == "J" || pre == "P" || pre == "CN" || pre == "CON" || pre == "USB" || pre == "K" || pre == "X" || pre == "JST" || pre == "BT" || has(lib, {"CONNECTOR", "PINHEADER", "PINSOCKET", "TERMINALBLOCK"})) {
        if (pre == "BT" && n == 2) { set(Kind::Battery, {a, c}, "battery holder"); P.p["v"] = ok && x > .5 && x < 60 ? x : 3; return; }
        if (pre != "K") { set(Kind::Connector, {}, "connector: attach supplies and loads under Bench"); return; } }
    if (pre == "K" || pre == "RL") { set(Kind::Unknown, {}, "relay: no model yet"); return; }
    set(Kind::Unknown, {}, "not recognised: pick a model, or leave it out");
}
