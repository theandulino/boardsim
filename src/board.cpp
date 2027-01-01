#include "board.h"
#include "../third/earcut.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <array>
#include <algorithm>

std::string readFile(const std::string& path, bool& ok) {
    std::ifstream f(std::filesystem::u8path(path), std::ios::binary);
    ok = (bool)f; std::stringstream s; if (ok) s << f.rdbuf(); return s.str();
}
int Board::net(const std::string& n) const {
    for (size_t i = 0; i < nets.size(); i++) if (nets[i] == n) return (int)i;
    for (size_t i = 0; i < nets.size(); i++) if (nets[i] == "/" + n) return (int)i;
    return -1;
}
int Board::addNet(const std::string& n) { int i = net(n); if (i >= 0) return i; nets.push_back(n); return (int)nets.size() - 1; }

namespace {
struct Node {                       // s-expression: atom (text) or list (kids)
    std::string t; std::vector<Node> k; bool list = false;
    const std::string& head() const { static std::string e; return list && !k.empty() ? k[0].t : e; }
    const Node* get(const char* n) const { for (auto& c : k) if (c.list && c.head() == n) return &c; return nullptr; }
    std::string at(size_t i) const { return i < k.size() ? k[i].t : std::string(); }
    double num(size_t i, double d = 0) const { return i < k.size() && !k[i].t.empty() ? atof(k[i].t.c_str()) : d; }
};
struct Parser {
    const char *p, *e; int depth = 0;
    void ws() { while (p < e && (unsigned char)*p <= ' ') p++; }
    bool read(Node& n) {
        ws(); if (p >= e) return false;
        if (*p == '(') {
            if (++depth > 200) return false;
            n.list = true; p++;
            for (;;) { ws(); if (p >= e) return false; if (*p == ')') { p++; depth--; return true; }
                n.k.emplace_back(); if (!read(n.k.back())) return false; }
        }
        if (*p == ')') return false;
        if (*p == '"') {
            p++; while (p < e && *p != '"') { if (*p == '\\' && p + 1 < e) { p++; n.t += *p == 'n' ? '\n' : *p; } else n.t += *p; p++; }
            p++; return true;
        }
        while (p < e && (unsigned char)*p > ' ' && *p != '(' && *p != ')') n.t += *p++;
        return true;
    }
};
const double PI = 3.14159265358979;
Vec2 rot(Vec2 v, double deg) {      // KiCad angles are counter-clockwise, y points down
    double a = deg * PI / 180, c = cos(a), s = sin(a); return {v.x * c + v.y * s, -v.x * s + v.y * c};
}
bool layerHas(const Node* l, const char* side) {
    if (!l) return false;
    for (size_t i = 1; i < l->k.size(); i++) { const std::string& t = l->k[i].t;
        if (t == side || t == "*.Cu" || (t == "F&B.Cu")) return true; }
    return false;
}
// Three point arc -> polyline
std::vector<Vec2> arc3(Vec2 a, Vec2 m, Vec2 b) {
    double d = 2 * (a.x * (m.y - b.y) + m.x * (b.y - a.y) + b.x * (a.y - m.y));
    if (fabs(d) < 1e-9) return {a, b};
    double A = a.x * a.x + a.y * a.y, M = m.x * m.x + m.y * m.y, B = b.x * b.x + b.y * b.y;
    Vec2 c{(A * (m.y - b.y) + M * (b.y - a.y) + B * (a.y - m.y)) / d, (A * (b.x - m.x) + M * (a.x - b.x) + B * (m.x - a.x)) / d};
    double r = hypot(a.x - c.x, a.y - c.y), t0 = atan2(a.y - c.y, a.x - c.x), t1 = atan2(m.y - c.y, m.x - c.x), t2 = atan2(b.y - c.y, b.x - c.x);
    auto norm = [](double v) { while (v < 0) v += 2 * PI; while (v >= 2 * PI) v -= 2 * PI; return v; };
    double sweep = norm(t2 - t0); if (norm(t1 - t0) > sweep) sweep -= 2 * PI;
    int n = std::max(4, (int)(fabs(sweep) / 0.2)); std::vector<Vec2> o;
    for (int i = 0; i <= n; i++) { double t = t0 + sweep * i / n; o.push_back({c.x + r * cos(t), c.y + r * sin(t)}); }
    return o;
}
Vec2 xy(const Node* n) { return n ? Vec2{n->num(1), n->num(2)} : Vec2{}; }
}

std::string loadKicad(const std::string& path, Board& B) {
    bool ok; std::string s = readFile(path, ok);
    if (!ok) return "Cannot open " + path;
    Node r; Parser ps{s.data(), s.data() + s.size()};
    if (!ps.read(r) || r.head() != "kicad_pcb") return "This is not a KiCad board file (.kicad_pcb), or it is damaged.";
    B = Board(); B.path = path; B.name = std::filesystem::u8path(path).stem().u8string();
    std::map<std::string, int> byNum;           // KiCad 5-9: numbered nets. KiCad 10: names only.
    auto netOf = [&](const Node* n) -> int {
        if (!n || n->k.size() < 2) return -1;
        std::string a = n->at(1), b = n->at(2);
        if (n->k.size() > 2) { if (b.empty()) return -1; auto it = byNum.find(a); if (it != byNum.end()) return it->second; return B.addNet(b); }
        auto it = byNum.find(a); if (it != byNum.end()) return it->second;
        return a.empty() || a == "0" ? -1 : B.addNet(a);
    };
    if (auto l = r.get("layers")) for (auto& c : l->k) if (c.list) { std::string n = c.at(1);
        if (n.size() > 3 && n.substr(n.size() - 3) == ".Cu") B.layers.push_back(n); }
    // KiCad 9+ lists F.Cu and B.Cu before the inner layers
    std::stable_sort(B.layers.begin(), B.layers.end(), [](const std::string& a, const std::string& b) {
        auto k = [](const std::string& s) { return s == "F.Cu" ? 0 : s == "B.Cu" ? 999 : s.rfind("In", 0) == 0 ? atoi(s.c_str() + 2) : 500; }; return k(a) < k(b); });
    if (B.layers.empty()) B.layers = {"F.Cu", "B.Cu"};
    auto layerOf = [&](const std::string& n) { for (size_t i = 0; i < B.layers.size(); i++) if (B.layers[i] == n) return (int)i; return -1; };
    if (auto t = r.get("title_block")) if (auto tt = t->get("title")) B.title = tt->at(1);
    for (auto& c : r.k) if (c.head() == "net" && c.k.size() > 2) {
        if (c.at(2).empty()) byNum[c.at(1)] = -1; else { B.nets.push_back(c.at(2)); byNum[c.at(1)] = (int)B.nets.size() - 1; } }
    bool any = false; B.lo = {1e9, 1e9}; B.hi = {-1e9, -1e9};
    auto grow = [&](Vec2 v) { any = true; B.lo.x = std::min(B.lo.x, v.x); B.lo.y = std::min(B.lo.y, v.y); B.hi.x = std::max(B.hi.x, v.x); B.hi.y = std::max(B.hi.y, v.y); };
    auto edge = [&](const Node& g, Vec2 o, double ang) {
        auto L = g.get("layer"); if (!L || L->at(1) != "Edge.Cuts") return;
        std::string h = g.head(); h = h.substr(3); std::vector<Vec2> q;
        Vec2 a = xy(g.get("start")), b = xy(g.get("end"));
        if (h == "line") q = {a, b};
        else if (h == "rect") q = {a, {b.x, a.y}, b, {a.x, b.y}, a};
        else if (h == "circle") { Vec2 c = xy(g.get("center")); double R = hypot(b.x - c.x, b.y - c.y); for (int i = 0; i <= 48; i++) q.push_back({c.x + R * cos(i * PI / 24), c.y + R * sin(i * PI / 24)}); }
        else if (h == "arc") {
            if (g.get("mid")) q = arc3(a, xy(g.get("mid")), b);
            else if (g.get("angle")) { double A = g.get("angle")->num(1); int n = 16;   // old style: start = centre
                for (int i = 0; i <= n; i++) { double t = A * i / n * PI / 180; Vec2 d{b.x - a.x, b.y - a.y}; q.push_back({a.x + d.x * cos(t) - d.y * sin(t), a.y + d.x * sin(t) + d.y * cos(t)}); } }
        } else if (h == "poly") { if (auto p = g.get("pts")) for (auto& v : p->k) if (v.head() == "xy") q.push_back({v.num(1), v.num(2)}); if (!q.empty()) q.push_back(q[0]); }
        else if (h == "curve" || h == "bezier") { if (auto p = g.get("pts")) for (auto& v : p->k) if (v.head() == "xy") q.push_back({v.num(1), v.num(2)}); }
        for (auto& v : q) { v = rot(v, ang); v.x += o.x; v.y += o.y; grow(v); }
        for (size_t i = 1; i < q.size(); i++) B.outline.push_back({q[i - 1], q[i]});
    };
    for (auto& c : r.k) {
        const std::string& h = c.head();
        if (h == "footprint" || h == "module") {
            Footprint f; f.lib = c.at(1);
            if (auto l = c.get("layer")) f.back = l->at(1) == "B.Cu";
            if (auto a = c.get("at")) { f.pos = xy(a); f.angle = a->num(3); }
            f.lo = {1e9, 1e9}; f.hi = {-1e9, -1e9};
            for (auto& g : c.k) {
                const std::string& gh = g.head();
                if (gh == "fp_text") { if (g.at(1) == "reference") f.ref = g.at(2); if (g.at(1) == "value") f.value = g.at(2); }
                else if (gh == "property") { if (g.at(1) == "Reference") f.ref = g.at(2); if (g.at(1) == "Value") f.value = g.at(2); }
                else if (gh == "pad") {
                    Pad p; p.num = g.at(1); auto a = g.get("at"); Vec2 o = rot(xy(a), f.angle);
                    p.pos = {f.pos.x + o.x, f.pos.y + o.y}; p.angle = a ? a->num(3) : 0; p.size = xy(g.get("size"));
                    p.round = g.at(3) == "circle" || g.at(3) == "oval";
                    if (auto d = g.get("drill")) p.drill = d->at(1) == "oval" ? std::min(d->num(2), d->num(3, d->num(2))) : d->num(1);
                    p.front = layerHas(g.get("layers"), "F.Cu"); p.back = layerHas(g.get("layers"), "B.Cu");
                    p.net = netOf(g.get("net")); if (auto q = g.get("pinfunction")) p.fn = q->at(1);
                    double R = std::max(p.size.x, p.size.y) / 2, aa = p.angle * PI / 180;
                    double ex = std::min(R, fabs(p.size.x / 2 * cos(aa)) + fabs(p.size.y / 2 * sin(aa))), ey = std::min(R, fabs(p.size.x / 2 * sin(aa)) + fabs(p.size.y / 2 * cos(aa)));
                    f.lo.x = std::min(f.lo.x, p.pos.x - ex); f.hi.x = std::max(f.hi.x, p.pos.x + ex); f.lo.y = std::min(f.lo.y, p.pos.y - ey); f.hi.y = std::max(f.hi.y, p.pos.y + ey);
                    f.pads.push_back(p);
                } else if (gh.rfind("fp_", 0) == 0) edge(g, f.pos, f.angle);
            }
            if (f.pads.empty()) continue;
            B.parts.push_back(f);
        } else if (h == "segment" || h == "arc") {
            auto L = c.get("layer"); int l = L ? layerOf(L->at(1)) : -1; if (l < 0) continue;
            double w = c.get("width") ? c.get("width")->num(1) : .2; int n = netOf(c.get("net"));
            Vec2 a = xy(c.get("start")), b = xy(c.get("end"));
            std::vector<Vec2> q = h == "arc" && c.get("mid") ? arc3(a, xy(c.get("mid")), b) : std::vector<Vec2>{a, b};
            for (size_t i = 1; i < q.size(); i++) B.tracks.push_back({q[i - 1], q[i], w, l, n});
        } else if (h == "via") {
            Via v; v.p = xy(c.get("at")); if (c.get("size")) v.d = c.get("size")->num(1); if (c.get("drill")) v.drill = c.get("drill")->num(1); v.net = netOf(c.get("net")); B.vias.push_back(v);
        } else if (h == "zone") {
            int n = netOf(c.get("net")); auto L = c.get("layer");
            for (auto& z : c.k) if (z.head() == "filled_polygon") {
                auto zl = z.get("layer"); int l = layerOf(zl ? zl->at(1) : L ? L->at(1) : ""); auto p = z.get("pts"); if (l < 0 || !p) continue;
                Fill f; f.layer = l; f.net = n;
                for (auto& v : p->k) { if (v.head() == "xy") f.pts.push_back({v.num(1), v.num(2)});
                    else if (v.head() == "arc") for (auto& q : arc3(xy(v.get("start")), xy(v.get("mid")), xy(v.get("end")))) f.pts.push_back(q); }
                std::vector<std::vector<std::array<double, 2>>> poly(1); for (auto& v : f.pts) poly[0].push_back({v.x, v.y});
                f.tri = mapbox::earcut<unsigned>(poly); B.fills.push_back(std::move(f));
            }
        } else if (h.rfind("gr_", 0) == 0) edge(c, {0, 0}, 0);
    }
    if (!any) for (auto& f : B.parts) { grow(f.lo); grow(f.hi); }
    if (B.parts.empty()) return "The board has no parts with pads.";
    return "";
}
