#include "control.h"
#include "ino.h"
#include "boardsim_plugin.h"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <algorithm>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
typedef SOCKET Sock;
#define CLOSE closesocket
#undef min
#undef max
#undef IN
#undef OUT
#else
#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int Sock;
#define CLOSE ::close
#endif
using std::string; using std::vector;

string jsonStr(const string& s) { string o = "\""; char b[8]; for (unsigned char c : s) { if (c == '"' || c == '\\') { o += '\\'; o += (char)c; } else if (c == '\n') o += "\\n"; else if (c == '\r') o += "\\r"; else if (c == '\t') o += "\\t"; else if (c < 32) { snprintf(b, sizeof b, "\\u%04x", c); o += b; } else o += (char)c; } return o + "\""; }
static string num(double v) { char b[40]; if (!std::isfinite(v)) return "null"; snprintf(b, sizeof b, "%.6g", v); return b; }
static string okj(const string& more = "") { return "{\"ok\":true" + (more.empty() ? "" : "," + more) + "}"; }
static string errj(const string& m) { return "{\"ok\":false,\"error\":" + jsonStr(m) + "}"; }
static vector<string> split(const string& l) { vector<string> o; size_t i = 0; while (i < l.size()) { while (i < l.size() && isspace((unsigned char)l[i])) i++; if (i >= l.size()) break; string w; bool q = false; while (i < l.size() && (q || !isspace((unsigned char)l[i]))) { if (l[i] == '"') q = !q; else w += l[i]; i++; } o.push_back(w); } return o; }

static Control* self;                       // the plugin interface is plain C and has no object pointer
static const BsApi API = {1, [] { return self->sim.time; }, [](const char* n) { return self->sim.board.net(n); }, [](int n) { return self->sim.volts(n); },
    [](int n, double a) { if (n >= 0 && n < (int)self->sim.inject.size()) self->sim.inject[n] += a; },
    [](const char* r, char w) { Part* p = self->sim.find(r); return !p ? 0.0 : w == 'v' ? p->v : w == 'i' ? p->i : w == 'w' ? p->watts : w == 't' ? p->temp : 0.0; },
    [](const char* r, const char* k) { Part* p = self->sim.find(r); return p ? p->g(k) : 0.0; },
    [](const char* r, const char* k, double v) { Part* p = self->sim.find(r); if (!p || !p->p.count(k)) return 0; p->p[k] = v; p->sync(); return 1; },
    [](const char* l) { static string a; a = self->exec(l); return a.c_str(); }, [](const char* t) { self->say(t); }};

Control::Control(Sim& s) : sim(s) { self = this;
#ifdef _WIN32
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#endif
    hook(); }
Control::~Control() { closePort(); unloadPlugins(); sim.onStep = nullptr; sim.pluginPart = nullptr; }
void Control::say(const string& s) { log.push_back(s); if (log.size() > 500) log.pop_front(); event("{\"event\":\"log\",\"text\":" + jsonStr(s) + "}"); }
void Control::hook() {
    sim.onStep = [this] { inStep = true; if (!plugs.empty()) for (size_t i = 0; i < plugs.size(); i++) if (plugs[i].step) plugs[i].step(sim.time, sim.dt); while (!sim.events.empty()) { string e = sim.events.front(); sim.events.erase(sim.events.begin()); say(e); }
        for (auto& c : cl) for (auto& w : c.watch) { double v = sim.volts(w.first); if (fabs(v - w.second) > .05 + .02 * fabs(w.second)) { w.second = v; c.out += "{\"event\":\"net\",\"name\":" + jsonStr(sim.board.nets[w.first]) + ",\"time\":" + num(sim.time) + ",\"volts\":" + num(v) + "}\n"; } } inStep = false; };
    sim.pluginPart = [this](Part& p, const double* v, double* i, double dt) { double k[3] = {p.g("a"), p.g("b"), p.g("c")}; int n = (int)std::min<size_t>(8, p.t.size()); for (auto& g : plugs) if (g.part) g.part(p.ref.c_str(), n, v, i, k, dt); };
}
void Control::afterLoad() { for (auto& m : sim.mcus) { string r = m.first; m.second->onSerial = [this, r](const string& t) { for (auto& g : plugs) if (g.serial) g.serial(r.c_str(), t.c_str()); event("{\"event\":\"serial\",\"mcu\":" + jsonStr(r) + ",\"text\":" + jsonStr(t) + "}"); }; } }
void Control::event(const string& j) { for (auto& c : cl) if (c.events) c.out += j + "\n"; }

static const char* HELP = "load FILE | save FILE | run SECONDS | pause | resume | speed X | reset | state | nets | net NAME | parts | part REF | set REF KEY VALUE | press REF | release REF | add KIND NAME NET NET ... | delete NAME | kind REF KIND NET ... | gpio REF NUMBER NET | remove REF | short REF | restore REF | upload REF FILE | send REF TEXT | serial REF | var REF NAME | warnings | trace SECONDS SAMPLES NET ... | watch NET | events on/off | plugin FILE | listen PORT | quit";
string Control::exec(const string& line) {
    auto w = split(line); if (w.empty()) return errj("empty command"); const string& c = w[0]; auto A = [&](size_t i) { return i < w.size() ? w[i] : string(); };
    auto rest = [&](int n) { size_t i = 0; for (int k = 0; k < n; k++) { while (i < line.size() && isspace((unsigned char)line[i])) i++; bool q = false; while (i < line.size() && (q || !isspace((unsigned char)line[i]))) { if (line[i] == '"') q = !q; i++; } } while (i < line.size() && isspace((unsigned char)line[i])) i++; return line.substr(i); };
    auto pj = [&](const Part& p) { string o = "\"ref\":" + jsonStr(p.ref) + ",\"kind\":" + jsonStr(info(p.kind).name) + ",\"value\":" + jsonStr(p.value) + ",\"volts\":" + num(p.v) + ",\"amps\":" + num(p.i) + ",\"watts\":" + num(p.watts) + ",\"temp\":" + num(p.temp); if (p.kind == Kind::Motor) o += ",\"rpm\":" + num(p.s0 * 9.5493); if (p.removed) o += ",\"removed\":true"; if (p.blown) o += ",\"blown\":true"; return o; };
    static const vector<string> outside = {"load", "run", "trace", "add", "delete", "kind", "gpio", "plugin", "upload", "reset"}; if (inStep && std::find(outside.begin(), outside.end(), c) != outside.end()) return errj("'" + c + "' cannot be used from inside a simulation step");
    if (c == "help") return okj("\"commands\":" + jsonStr(HELP));
    if (c == "load") { string f = rest(1); if (f.size() > 1 && f[0] == '"') f = A(1); string e = f.size() > 10 && f.substr(f.size() - 10) == ".kicad_pcb" ? sim.load(f) : sim.loadSetup(f); afterLoad(); if (sim.parts.empty()) return errj(e); return okj("\"parts\":" + std::to_string(sim.parts.size()) + ",\"nets\":" + std::to_string(sim.board.nets.size()) + (e.empty() ? "" : ",\"problems\":" + jsonStr(e))); }
    if (c == "save") { string e = sim.save(A(1)); return e.empty() ? okj() : errj(e); }
    if (c == "run") { double s = atof(A(1).c_str()); if (!(s > 0 && s <= 3600)) return errj("run needs seconds between 0 and 3600"); double e = sim.time + s; while (sim.time < e - 1e-12) sim.step(); return okj("\"time\":" + num(sim.time)); }
    if (c == "pause") { running = false; return okj(); } if (c == "resume") { running = true; return okj(); } if (c == "speed") { double s = atof(A(1).c_str()); if (s <= 0) return errj("speed must be above 0"); speed = std::min(s, 10.0); return okj(); } if (c == "reset") { sim.reset(); return okj(); }
    if (c == "state") { string o = "\"time\":" + num(sim.time) + ",\"running\":" + (running ? "true" : "false") + ",\"board\":" + jsonStr(sim.board.name) + ",\"warnings\":" + std::to_string(sim.warnings().size()) + ",\"mcus\":["; bool f = true; for (auto& m : sim.mcus) { o += (f ? "" : ",") + jsonStr(m.first); f = false; } return okj(o + "]"); }
    if (c == "nets") { string o = "\"nets\":{"; for (size_t i = 0; i < sim.board.nets.size(); i++) o += (i ? "," : "") + jsonStr(sim.board.nets[i]) + ":" + num(sim.volts((int)i)); return okj(o + "}"); }
    if (c == "net") { int n = sim.board.net(A(1)); return n < 0 ? errj("no net " + A(1)) : okj("\"volts\":" + num(sim.volts(n))); }
    if (c == "parts") { string o = "\"parts\":["; bool f = true; for (auto& p : sim.parts) { o += (f ? "{" : ",{") + pj(p) + "}"; f = false; } return okj(o + "]"); }
    if (c == "warnings") { string o = "\"warnings\":["; bool f = true; for (auto& s : sim.warnings()) { o += (f ? "" : ",") + jsonStr(s); f = false; } return okj(o + "]"); }
    if (c == "trace") { double s = atof(A(1).c_str()); int n = atoi(A(2).c_str()); if (!(s > 0 && s <= 3600) || n < 1 || n > 100000 || w.size() < 4) return errj("trace SECONDS SAMPLES NET ..."); vector<int> q; for (size_t i = 3; i < w.size(); i++) { int k = sim.board.net(w[i]); if (k < 0) return errj("no net " + w[i]); q.push_back(k); } string t = "\"time\":["; vector<string> col(q.size()); double t0 = sim.time; for (int i = 0; i < n; i++) { double e = t0 + s * (i + 1) / n; while (sim.time < e - 1e-12) sim.step(); t += (i ? "," : "") + num(sim.time); for (size_t k = 0; k < q.size(); k++) col[k] += (i ? "," : "") + num(sim.volts(q[k])); } t += "]"; for (size_t k = 0; k < q.size(); k++) t += "," + jsonStr(w[3 + k]) + ":[" + col[k] + "]"; return okj(t); }
    if (c == "plugin") { string e = loadPlugin(rest(1)); return e.empty() ? okj() : errj(e); } if (c == "listen") { string e = listen(atoi(A(1).c_str())); return e.empty() ? okj() : errj(e); }
    if (c == "add" && w.size() >= 3) { string e = sim.loadText(line); if (e.empty()) afterLoad(); return e.empty() ? okj() : errj(e); } if (c == "delete") { Part* p = sim.find(A(1)); if (!p || p->fp >= 0) return errj("no bench part " + A(1)); sim.removeBench(A(1)); return okj(); }
    static const vector<string> partCmd = {"part", "set", "press", "release", "kind", "gpio", "remove", "short", "restore", "upload", "send", "serial", "var"}; if (std::find(partCmd.begin(), partCmd.end(), c) == partCmd.end()) return errj("unknown command '" + c + "', try help");
    Part* p = sim.find(A(1)); if (!p) return errj("no part " + A(1));
    if (c == "part") { string o = pj(*p) + ",\"params\":{"; bool f = true; for (auto& k : p->p) { o += (f ? "" : ",") + jsonStr(k.first) + ":" + num(k.second); f = false; } o += "},\"pins\":{"; auto& t = info(p->kind).terms; f = true; for (size_t i = 0; i < p->t.size() && i < t.size(); i++) if (p->t[i] >= 0) { o += (f ? "" : ",") + jsonStr(t[i]) + ":" + jsonStr(sim.board.nets[p->t[i]]); f = false; } for (auto& g : p->gpio) if (g.second >= 0) o += ",\"GPIO" + std::to_string(g.first) + "\":" + jsonStr(sim.board.nets[g.second]); return okj(o + "}"); }
    if (c == "set") { if (!p->p.count(A(2)) || w.size() < 4) return errj(p->ref + " has no parameter '" + A(2) + "'"); p->p[w[2]] = atof(w[3].c_str()); p->sync(); if (w[2] == "r") sim.rebuild(); return okj(); }
    if (c == "press" || c == "release") { if (p->kind != Kind::Switch) return errj(p->ref + " is not a switch"); p->p["on"] = c == "press"; p->sync(); return okj(); }
    if (c == "kind" || c == "gpio" || c == "remove" || c == "short" || c == "restore") { string e = sim.loadText(line); if (e.empty()) afterLoad(); return e.empty() ? okj() : errj(e); }
    Mcu* m = sim.mcu(p->ref); if (!m) return errj(p->ref + " is not a microcontroller");
    if (c == "upload") { bool ok; string f = rest(2); if (f.size() > 1 && f[0] == '"') f = A(2); string s = readSketch(f, ok); if (!ok) return errj("cannot open " + f); string e = sim.uploadTo(p->ref, s); return e.empty() ? okj() : errj(e); }
    if (c == "send") { m->input += rest(2) + "\n"; return okj(); } if (c == "serial") return okj("\"text\":" + jsonStr(m->serial)); if (c == "var") { string v = m->global(A(2)); return v.empty() ? errj("no global variable " + A(2)) : okj("\"value\":" + jsonStr(v)); }
    return errj("unknown command");
}

// ---- TCP, bound to 127.0.0.1 only
static void nonBlocking(Sock s) {
#ifdef _WIN32
    u_long on = 1; ioctlsocket(s, FIONBIO, &on);
#else
    fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
#endif
}
string Control::listen(int port) {
    closePort(); if (port < 1 || port > 65535) return "port must be between 1 and 65535"; Sock s = socket(AF_INET, SOCK_STREAM, 0); if ((long long)s < 0) return "no socket available"; int on = 1;
#ifndef _WIN32
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char*)&on, sizeof on);
#else
    setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char*)&on, sizeof on);
#endif
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons((unsigned short)port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); if (bind(s, (sockaddr*)&a, sizeof a) || ::listen(s, 4)) { CLOSE(s); return "port " + std::to_string(port) + " is in use"; } nonBlocking(s); srv = (long long)s; portNo = port; say("control port open on 127.0.0.1:" + std::to_string(port)); return "";
}
void Control::closePort() { for (auto& c : cl) CLOSE((Sock)c.fd); cl.clear(); if (srv >= 0) CLOSE((Sock)srv); srv = -1; portNo = 0; }
void Control::sendNow(Client& c) { while (!c.out.empty()) { int n = (int)::send((Sock)c.fd, c.out.data(), (int)std::min<size_t>(c.out.size(), 65536), 0); if (n <= 0) break; c.out.erase(0, n); } if (c.out.size() > (8u << 20)) c.out.clear(); }
void Control::poll() {
    if (srv < 0) return; for (;;) { Sock s = accept((Sock)srv, nullptr, nullptr); if ((long long)s < 0 || s == (Sock)-1) break; nonBlocking(s); Client c; c.fd = (long long)s; cl.push_back(c); }
    for (size_t i = 0; i < cl.size();) { bool gone = false; char b[4096]; for (;;) { int n = (int)recv((Sock)cl[i].fd, b, sizeof b, 0); if (n > 0) { cl[i].in.append(b, n); continue; } if (n == 0) gone = true; break; } if (cl[i].in.size() > (1u << 20)) gone = true;
        size_t e; while (!gone && (e = cl[i].in.find('\n')) != string::npos) { string l = cl[i].in.substr(0, e); cl[i].in.erase(0, e + 1); while (!l.empty() && l.back() == '\r') l.pop_back(); if (l.empty()) continue; if (l.rfind("GET ", 0) == 0 || l.rfind("POST ", 0) == 0 || l.rfind("OPTIONS ", 0) == 0) { gone = true; break; }   // refuse web pages that try to talk to the port
            auto w = split(l); string a; if (w[0] == "events") { cl[i].events = w.size() < 2 || w[1] != "off"; a = okj(); } else if (w[0] == "watch") { int n = w.size() > 1 ? sim.board.net(w[1]) : -1; if (n < 0) a = errj("no such net"); else { cl[i].watch.push_back({n, sim.volts(n)}); a = okj(); } } else if (w[0] == "listen") a = errj("already connected"); else if (w[0] == "quit") { gone = true; break; } else a = exec(l); cl[i].out += a + "\n"; }
        sendNow(cl[i]); if (gone) { CLOSE((Sock)cl[i].fd); cl.erase(cl.begin() + i); } else i++; }
}
// ---- plugins
string Control::loadPlugin(const string& path) {
    Plug g{}; g.name = std::filesystem::u8path(path).filename().u8string();
#ifdef _WIN32
    HMODULE h = LoadLibraryW(std::filesystem::absolute(std::filesystem::u8path(path)).wstring().c_str()); auto sym = [&](const char* n) { return (void*)GetProcAddress(h, n); };
#else
    void* h = dlopen(std::filesystem::absolute(path).c_str(), RTLD_NOW); auto sym = [&](const char* n) { return dlsym(h, n); };
#endif
    if (!h) return "cannot load " + path; g.h = (void*)h; auto init = (void (*)(const BsApi*))sym("bs_init"); g.step = (void (*)(double, double))sym("bs_step"); g.serial = (void (*)(const char*, const char*))sym("bs_serial"); g.part = (void (*)(const char*, int, const double*, double*, const double*, double))sym("bs_part"); g.exit = (void (*)())sym("bs_exit");
    if (!init && !g.step && !g.serial && !g.part) return g.name + " exports none of the bs_ functions"; if (init) init(&API); plugs.push_back(g); say("plugin " + g.name + " loaded"); return "";
}
void Control::loadPluginFolder(const string& d) { std::error_code e; for (auto& f : std::filesystem::directory_iterator(std::filesystem::u8path(d), e)) { string x = f.path().extension().u8string(); if (x == ".dll" || x == ".so") { string r = loadPlugin(f.path().u8string()); if (!r.empty()) say(r); } } }
void Control::unloadPlugins() { for (auto& g : plugs) { if (g.exit) g.exit();
#ifdef _WIN32
        FreeLibrary((HMODULE)g.h);
#else
        dlclose(g.h);
#endif
    } plugs.clear(); }
vector<string> Control::pluginNames() const { vector<string> o; for (auto& g : plugs) o.push_back(g.name); return o; }
