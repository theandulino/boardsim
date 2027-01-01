// Circuit model and time-domain solver.
#pragma once
#include "board.h"
#include <cstring>
#include <functional>
#include <memory>
#include <map>
#include <string>
#include <vector>

enum class Kind { Unknown, Ignored, Connector, Resistor, Link, Capacitor, Inductor, Diode, Zener, Led, Nmos, Pmos, Npn, Pnp,
    Fuse, Switch, Ldo, Buck, HalfBridge, OpAmp, Mcu, Battery, Motor, Load, Signal, Remote,
    Oled, Lcd, Dht, Ds18b20, Bme280, Sonar, Pot, Ldr, Ntc, Pir, Analog, Servo, Buzzer, NeoPixel, Plugin, COUNT };
struct ParamDef { const char *key, *label, *unit; double def, lo, hi; };
struct KindInfo { const char* name; std::vector<const char*> terms; std::vector<ParamDef> params; };
const KindInfo& info(Kind k);
Kind kindByName(const std::string& n);
double parseValue(const std::string& s, bool& ok);   // "4k7", "10uF 35V", "0R1"
std::string eng(double v, const char* unit);         // 0.0123,"A" -> "12.3 mA"

struct Mcu;

struct Part {
    std::string ref, value, lib, note;   // note: why it was recognised this way
    int fp = -1;                         // index into Board::parts, -1 = bench part without copper
    Kind kind = Kind::Unknown;
    std::vector<int> t;                  // net per terminal (see KindInfo::terms)
    std::map<std::string, double> p;
    std::map<int, int> gpio;             // Mcu: gpio number -> net
    std::string mcuName;
    std::vector<unsigned char> px;       // screen content: OLED pixels, LCD characters, LED colours
    bool removed = false, shorted = false;
    // results and state
    double v = 0, i = 0, watts = 0, temp = 25, s0 = 0, s1 = 0, s2 = 0, heat = 0;
    double j[14] = {0};                  // junction voltages of the last iteration
    bool blown = false, latched = false;
    double q[10] = {0};                  // copy of p in the order of KindInfo::params, refreshed every step
    void sync() { auto& d = info(kind).params; for (size_t k = 0; k < d.size() && k < 10; k++) { auto it = p.find(d[k].key); q[k] = it == p.end() ? d[k].def : it->second; } }
    double g(const char* k) const { auto& d = info(kind).params; for (size_t n = 0; n < d.size(); n++) if (d[n].key[0] == k[0] && !strcmp(d[n].key, k)) return q[n]; return 0; }
};
struct Edge { double t; bool level; };

class Sim {
public:
    Board board;
    std::vector<Part> parts;
    std::vector<double> v;               // node voltages by net
    std::vector<double> inject;          // extra current into each net (used by plugins)
    double time = 0, dt = 40e-6;
    int gnd = -1;
    long steps = 0, hardSteps = 0;       // hardSteps: Newton did not fully converge
    std::vector<std::string> events;
    std::function<void()> onStep;
    std::function<void(Part&, const double* volts, double* amps, double dt)> pluginPart;
    Sim(); ~Sim();

    std::string load(const std::string& path);   // board + automatic part recognition
    void blank(const std::string& name);
    void rebuild();                      // call after any change of parts, kinds or nets
    void sync() { for (auto& p : parts) p.sync(); }
    void reset();                        // power-on reset: all capacitors empty
    void step();
    Part* find(const std::string& ref);
    Part& addBench(Kind k, const std::string& ref, const std::vector<int>& nets);
    void removeBench(const std::string& ref);
    void setKind(Part& p, Kind k);       // sets defaults, keeps terminals where possible
    double volts(int net) const { return net < 0 || net >= (int)v.size() ? 0 : v[net]; }
    Mcu* mcu(const std::string& ref = "");
    std::string uploadTo(const std::string& ref, const std::string& code);   // error text or empty
    std::vector<std::string> warnings() const;
    std::string save(const std::string& path) const;
    std::string loadSetup(const std::string& path);
    std::string saveText() const; std::string loadText(const std::string& s);
    std::map<std::string, std::unique_ptr<Mcu>> mcus;
    std::map<std::string, std::string> code;     // sketch per MCU
private:
    struct Lu; std::unique_ptr<Lu> lu;
    std::vector<double> b, x;
    std::vector<std::pair<Mcu*, int>> drv;   // per part: microcontroller pin that drives a half bridge input
    void stimulus();
    bool stamp(const double* V);         // returns true while junctions still move
    void finish();
    void guess(Part& p, const Footprint& f);
};
