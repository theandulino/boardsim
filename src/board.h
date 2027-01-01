// Board geometry and netlist, loaded from a KiCad .kicad_pcb file (KiCad 5 to 10).
#pragma once
#include <string>
#include <vector>
#include <map>

struct Vec2 { double x = 0, y = 0; };
struct Pad {
    std::string num, fn;          // pad number and pin function ("GPIO4", "VIN", ...)
    Vec2 pos, size; double angle = 0;
    int net = -1;
    bool front = false, back = false, round = false; double drill = 0;
};
struct Footprint {
    std::string ref, value, lib;
    Vec2 pos; double angle = 0; bool back = false;
    std::vector<Pad> pads;
    Vec2 lo, hi;                  // bounding box in board coordinates
};
struct Track { Vec2 a, b; double w = 0.2; int layer = 0, net = -1; };
struct Via { Vec2 p; double d = 0.6, drill = 0.3; int net = -1; };
struct Fill { int layer = 0, net = -1; std::vector<Vec2> pts; std::vector<unsigned> tri; };
struct Line { Vec2 a, b; };

struct Board {
    std::string path, name, title;
    std::vector<std::string> nets;     // index = net id used everywhere
    std::vector<std::string> layers;   // copper layers, front first, back last
    std::vector<Footprint> parts;
    std::vector<Track> tracks; std::vector<Via> vias; std::vector<Fill> fills;
    std::vector<Line> outline;
    Vec2 lo, hi;
    int net(const std::string& name) const;     // -1 if missing
    int addNet(const std::string& name);
};
// Returns an error text, empty on success.
std::string loadKicad(const std::string& path, Board& out);
std::string readFile(const std::string& path, bool& ok);
