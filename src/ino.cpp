#include "ino.h"
#include "sim.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <set>
#include "font5x7.h"
#ifdef _WIN32
#include <windows.h>
#undef IN
#undef OUT
#undef min
#undef max
#undef VOID
#undef CALLBACK
#undef ERROR
#else
#include <ucontext.h>
#endif
using std::string; using std::vector; using std::shared_ptr;

// ------------------------------------------------------------------ fiber: the sketch keeps its own stack
struct Fiber {
    std::function<void()> fn; bool done = false, kill = false;
#ifdef _WIN32
    void *self = nullptr, *host = nullptr;
    static void* mainFiber() { static thread_local void* m = nullptr; if (!m) m = IsThreadAFiber() ? GetCurrentFiber() : ConvertThreadToFiber(nullptr); return m; }
    static void WINAPI entry(void* p) { Fiber* f = (Fiber*)p; f->fn(); f->done = true; SwitchToFiber(f->host); }
    Fiber(std::function<void()> f) : fn(std::move(f)) { mainFiber(); self = CreateFiber(1 << 20, entry, this); }
    ~Fiber() { if (!done) { kill = true; resume(); } DeleteFiber(self); }
    void resume() { if (done) return; host = mainFiber(); SwitchToFiber(self); }
    void yield() { SwitchToFiber(host); }
#else
    ucontext_t ctx, host; vector<char> stack;
    static void entry(unsigned a, unsigned b) { Fiber* f = (Fiber*)(((uintptr_t)a << 32) | b); f->fn(); f->done = true; swapcontext(&f->ctx, &f->host); }
    Fiber(std::function<void()> f) : fn(std::move(f)), stack(1 << 20) { getcontext(&ctx); ctx.uc_stack.ss_sp = stack.data(); ctx.uc_stack.ss_size = stack.size(); ctx.uc_link = nullptr; uintptr_t p = (uintptr_t)this; makecontext(&ctx, (void (*)())entry, 2, (unsigned)(p >> 32), (unsigned)p); }
    ~Fiber() { if (!done) { kill = true; resume(); } }
    void resume() { if (!done) swapcontext(&host, &ctx); }
    void yield() { swapcontext(&ctx, &host); }
#endif
};
struct Killed {};

// ------------------------------------------------------------------ types and values
enum TK { Void, Bool, I8, U8, I16, U16, I32, U32, I64, U64, F32, F64, Str, Ptr, Arr, Struct, Obj, Func };
struct Type { TK k = Void; bool ref = false; shared_ptr<Type> el; int n = 0; int sd = -1; string cls; };
static Type mk(TK k) { Type t; t.k = k; return t; }
struct Cell;
struct Val { TK k = Void; int64_t i = 0; double d = 0; shared_ptr<Cell> o; };
struct Cell { string s; vector<Val> a; Type el; };            // string text, array elements or struct fields
static bool isF(TK k) { return k == F32 || k == F64; }
static bool isI(TK k) { return k >= Bool && k <= U64; }
static Val vi(int64_t x, TK k = I32) { Val v; v.k = k; v.i = x; return v; }
static Val vd(double x, TK k = F64) { Val v; v.k = k; v.d = x; return v; }
static Val vs(const string& s) { Val v; v.k = Str; v.o = std::make_shared<Cell>(); v.o->s = s; return v; }
struct Err { int line; string msg; };
static int64_t wrap(int64_t x, TK k) { switch (k) { case Bool: return x != 0; case I8: return (int8_t)x; case U8: return (uint8_t)x; case I16: return (int16_t)x; case U16: return (uint16_t)x; case I32: return (int32_t)x; case U32: return (uint32_t)x; default: return x; } }

// ------------------------------------------------------------------ tokens and preprocessor
enum TT { Id, Num, Lit, Chr, Op, End };
struct Tok { TT t; string s; int line; Val v; };
static const char* OPS[] = {"<<=", ">>=", "...", "->", "++", "--", "<<", ">>", "<=", ">=", "==", "!=", "&&", "||", "+=", "-=", "*=", "/=", "%=", "&=", "|=", "^=", "::", "##"};
static vector<Tok> lexLine(const string& s, int line, bool& inComment) {
    vector<Tok> o; size_t i = 0, n = s.size();
    while (i < n) {
        if (inComment) { size_t e = s.find("*/", i); if (e == string::npos) return o; i = e + 2; inComment = false; continue; }
        unsigned char c = s[i]; if (isspace(c)) { i++; continue; }
        if (c == '/' && i + 1 < n && s[i + 1] == '/') break;
        if (c == '/' && i + 1 < n && s[i + 1] == '*') { inComment = true; i += 2; continue; }
        if (isalpha(c) || c == '_') { size_t j = i; while (j < n && (isalnum((unsigned char)s[j]) || s[j] == '_')) j++; string w = s.substr(i, j - i); i = j; if ((w == "F" ) && i < n && s[i] == '(') { size_t k = i + 1; while (k < n && isspace((unsigned char)s[k])) k++; if (k < n && s[k] == '"') { o.push_back({Id, "F", line, {}}); continue; } } o.push_back({Id, w, line, {}}); continue; }
        if (isdigit(c) || (c == '.' && i + 1 < n && isdigit((unsigned char)s[i + 1]))) {
            size_t j = i; bool fl = false; Val v; if (c == '0' && i + 1 < n && (s[i + 1] == 'x' || s[i + 1] == 'X')) { j = i + 2; while (j < n && (isxdigit((unsigned char)s[j]) || s[j] == '\'')) j++; } else if (c == '0' && i + 1 < n && (s[i + 1] == 'b' || s[i + 1] == 'B')) { j = i + 2; while (j < n && (s[j] == '0' || s[j] == '1' || s[j] == '\'')) j++; }
            else while (j < n && (isdigit((unsigned char)s[j]) || s[j] == '.' || s[j] == '\'' || s[j] == 'e' || s[j] == 'E' || ((s[j] == '+' || s[j] == '-') && (s[j - 1] == 'e' || s[j - 1] == 'E')))) { if (s[j] == '.' || s[j] == 'e' || s[j] == 'E') fl = true; j++; }
            string w = s.substr(i, j - i); w.erase(std::remove(w.begin(), w.end(), '\''), w.end()); bool u = false, l2 = false, f = false; while (j < n && strchr("uUlLfF", s[j])) { char q = (char)tolower(s[j]); if (q == 'u') u = true; if (q == 'l') { if (l2) {} l2 = true; } if (q == 'f') f = true; j++; }
            if (fl || f) v = vd(atof(w.c_str()), f ? F32 : F64); else { uint64_t x = w.size() > 1 && (w[1] == 'b' || w[1] == 'B') ? strtoull(w.c_str() + 2, 0, 2) : strtoull(w.c_str(), 0, 0); v = vi((int64_t)x, x > 0xffffffffull ? I64 : u ? U32 : x > 0x7fffffffull ? U32 : I32); }
            o.push_back({Num, s.substr(i, j - i), line, v}); i = j; continue; }
        if (c == '"' || c == '\'') { string w; size_t j = i + 1; while (j < n && s[j] != (char)c) { if (s[j] == '\\' && j + 1 < n) { j++; char e = s[j]; if (e == 'x') { int x = 0; j++; while (j < n && isxdigit((unsigned char)s[j])) { x = x * 16 + (isdigit((unsigned char)s[j]) ? s[j] - '0' : (tolower(s[j]) - 'a' + 10)); j++; } w += (char)x; continue; } w += e == 'n' ? '\n' : e == 'r' ? '\r' : e == 't' ? '\t' : e == '0' ? '\0' : e; } else w += s[j]; j++; } if (j >= n) throw Err{line, "missing closing quote"}; i = j + 1; if (c == '"') { if (!o.empty() && o.back().t == Lit) o.back().s += w; else o.push_back({Lit, w, line, {}}); } else o.push_back({Chr, w, line, vi(w.empty() ? 0 : (signed char)w[0], I8)}); continue; }
        bool hit = false; for (auto p : OPS) { size_t l = strlen(p); if (s.compare(i, l, p) == 0) { o.push_back({Op, p, line, {}}); i += l; hit = true; break; } } if (hit) continue;
        o.push_back({Op, string(1, (char)c), line, {}}); i++;
    }
    return o;
}
struct Macro { bool fn = false; vector<string> par; vector<Tok> body; };
static void expand(const vector<Tok>& in, vector<Tok>& out, const std::map<string, Macro>& m, std::set<string> hide, int line) {
    for (size_t i = 0; i < in.size(); i++) { Tok t = in[i]; if (line) t.line = line;
        auto it = t.t == Id ? m.find(t.s) : m.end(); if (it == m.end() || hide.count(t.s)) { out.push_back(t); continue; }
        auto h2 = hide; h2.insert(t.s); if (!it->second.fn) { expand(it->second.body, out, m, h2, t.line); continue; }
        if (i + 1 >= in.size() || in[i + 1].s != "(" || in[i + 1].t != Op) { out.push_back(t); continue; }
        vector<vector<Tok>> args(1); int d = 1; size_t j = i + 2; for (; j < in.size() && d; j++) { if (in[j].t == Op) { if (in[j].s == "(") d++; else if (in[j].s == ")" && --d == 0) break; else if (in[j].s == "," && d == 1) { args.emplace_back(); continue; } } args.back().push_back(in[j]); }
        vector<Tok> b; for (auto& q : it->second.body) { size_t k = 0; for (; k < it->second.par.size(); k++) if (q.t == Id && q.s == it->second.par[k]) break; if (k < it->second.par.size() && k < args.size()) { vector<Tok> e; expand(args[k], e, m, hide, t.line); b.insert(b.end(), e.begin(), e.end()); } else b.push_back(q); }
        expand(b, out, m, h2, t.line); i = j; }
}
static int64_t ppExpr(const vector<Tok>& t, size_t& i, int lvl) {
    auto op = [&](const char* s) { return i < t.size() && t[i].t == Op && t[i].s == s; }; int64_t a = 0;
    if (i < t.size()) { if (op("!")) { i++; a = !ppExpr(t, i, 9); } else if (op("-")) { i++; a = -ppExpr(t, i, 9); } else if (op("(")) { i++; a = ppExpr(t, i, 0); i++; } else { a = t[i].t == Num ? t[i].v.i : t[i].s == "true"; i++; if (i < t.size() && op("(")) { int d = 0; do { if (op("(")) d++; if (op(")")) d--; i++; } while (d && i < t.size()); } } }
    static const std::map<string, int> pr = {{"||", 1}, {"&&", 2}, {"==", 4}, {"!=", 4}, {"<", 5}, {">", 5}, {"<=", 5}, {">=", 5}, {"+", 6}, {"-", 6}, {"*", 7}, {"/", 7}};
    while (i < t.size() && t[i].t == Op) { auto p = pr.find(t[i].s); if (p == pr.end() || p->second <= lvl) break; string o = t[i++].s; int64_t b = ppExpr(t, i, p->second); a = o == "||" ? a || b : o == "&&" ? a && b : o == "==" ? a == b : o == "!=" ? a != b : o == "<" ? a < b : o == ">" ? a > b : o == "<=" ? a <= b : o == ">=" ? a >= b : o == "+" ? a + b : o == "-" ? a - b : o == "*" ? a * b : b ? a / b : 0; }
    return a;
}
static vector<Tok> preprocess(const string& src, std::map<string, Macro> m) {
    vector<Tok> raw, out; vector<int> st; bool com = false; size_t p = 0; int line = 0; vector<Tok> pend;
    auto active = [&] { for (int s : st) if (s != 1) return false; return true; };
    while (p <= src.size()) { size_t e = src.find('\n', p); if (e == string::npos) e = src.size(); string l = src.substr(p, e - p); p = e + 1; line++; int l0 = line;
        size_t f = l.find_first_not_of(" \t"); bool dir = !com && f != string::npos && l[f] == '#';
        while (dir && !l.empty() && (l.back() == '\\' || (l.size() > 1 && l.back() == '\r' && l[l.size() - 2] == '\\')) && p <= src.size()) { while (!l.empty() && (l.back() == '\r' || l.back() == '\\')) l.pop_back(); e = src.find('\n', p); if (e == string::npos) e = src.size(); l += " " + src.substr(p, e - p); p = e + 1; line++; }
        if (!dir) { if (active()) { auto t = lexLine(l, l0, com); pend.insert(pend.end(), t.begin(), t.end()); } else { size_t a = l.find("/*"); if (a != string::npos && l.find("*/", a) == string::npos) com = true; } continue; }
        expand(pend, out, m, {}, 0); pend.clear();
        size_t q = f + 1; while (q < l.size() && isspace((unsigned char)l[q])) q++; size_t z = q; while (z < l.size() && isalpha((unsigned char)l[z])) z++; string d = l.substr(q, z - q), rest = z < l.size() ? l.substr(z) : "";
        if (d == "include") continue; if (d == "line") { line = atoi(rest.c_str()) - 1; continue; }
        if (d == "error" || d == "warning" || d == "pragma") { if (d == "error" && active()) throw Err{l0, "#error" + rest}; continue; }
        auto t = lexLine(rest, l0, com);
        if (d == "define") { if (!active() || t.empty()) continue; Macro mc; size_t i = 1; size_t np = rest.find(t[0].s) + t[0].s.size(); if (np < rest.size() && rest[np] == '(') { mc.fn = true; i = 2; while (i < t.size() && t[i].s != ")") { if (t[i].t == Id) mc.par.push_back(t[i].s); i++; } i++; } mc.body.assign(t.begin() + std::min(i, t.size()), t.end()); m[t[0].s] = mc; }
        else if (d == "undef") { if (active() && !t.empty()) m.erase(t[0].s); }
        else if (d == "ifdef" || d == "ifndef") { bool on = !t.empty() && m.count(t[0].s); st.push_back(active() ? (on == (d == "ifdef") ? 1 : 0) : 2); }
        else if (d == "if" || d == "elif") { auto ev = [&] { vector<Tok> u, w; for (size_t i = 0; i < t.size(); i++) if (t[i].s == "defined") { bool par = i + 1 < t.size() && t[i + 1].s == "("; i += par ? 2 : 1; bool on = i < t.size() && m.count(t[i].s); u.push_back({Num, "", l0, vi(on)}); if (par) i++; } else u.push_back(t[i]); expand(u, w, m, {}, l0); size_t i = 0; return ppExpr(w, i, 0) != 0; };
            if (d == "if") st.push_back(active() ? (ev() ? 1 : 0) : 2); else { if (st.empty()) throw Err{l0, "#elif without #if"}; if (st.back() == 1) st.back() = 2; else if (st.back() == 0) { st.back() = 1; bool par = active(); st.back() = 0; if (par && ev()) st.back() = 1; } } }
        else if (d == "else") { if (st.empty()) throw Err{l0, "#else without #if"}; st.back() = st.back() == 0 ? 1 : 2; }
        else if (d == "endif") { if (st.empty()) throw Err{l0, "#endif without #if"}; st.pop_back(); }
    }
    expand(pend, out, m, {}, 0); if (!st.empty()) throw Err{line, "missing #endif"};
    vector<Tok> j; for (auto& t : out) if (t.t == Lit && !j.empty() && j.back().t == Lit) j.back().s += t.s; else j.push_back(t);
    j.push_back({End, "end of file", line, {}}); return j;
}

// ------------------------------------------------------------------ syntax tree
enum NK { NConst, NLocal, NGlobal, NUn, NPre, NPost, NBin, NAnd, NOr, NCond, NAssign, NOpAssign, NIndex, NField, NDeref, NAddr, NCall, NBuiltin, NMethod, NCast, NInitList, NFunc, NSizeof, NComma,
          SExpr, SDecl, SBlock, SIf, SWhile, SDo, SFor, SForEach, SSwitch, SCase, SBreak, SContinue, SReturn, SEmpty, SStatic };
struct Nd { NK k; int line = 0, slot = 0, op = 0, fn = -1; Val v; Type t; string s; vector<shared_ptr<Nd>> c; };
using N = shared_ptr<Nd>;
struct Param { string name; Type t; N def; };
struct Fn { string name; Type ret; vector<Param> par; N body; int slots = 0, line = 0; int owner = -1; };
struct Field { string name; Type t; N init; };
struct SDef { string name; vector<Field> f; std::map<string, int> fn; bool ctor = false; };
struct GVar { string name; Type t; N init; int line; bool isStatic; };
using Frame = vector<Val>;

struct Program {
    Mcu* m; vector<Tok> tk; size_t p = 0;
    vector<Fn> fns; std::map<string, int> fnId; vector<SDef> sds; std::map<string, int> sdId; std::map<string, Type> types; vector<GVar> gv; std::map<string, int> gId; std::map<string, Val> consts;
    vector<Val> G; vector<char> sInit; vector<std::pair<N, int>> late;       // calls that are resolved after parsing
    vector<std::map<string, std::pair<int, Type>>> scope; int slots = 0, maxSlots = 0; int curFn = -1, curSd = -1; int depth = 0;
    Program(Mcu* mc) : m(mc) {}

    // ---------- parser helpers
    const Tok& cur() const { return tk[p]; } const Tok& peek(int n = 1) const { return tk[std::min(p + n, tk.size() - 1)]; }
    bool is(const char* s) const { return (tk[p].t == Op || tk[p].t == Id) && tk[p].s == s; }
    bool eat(const char* s) { if (is(s)) { p++; return true; } return false; }
    [[noreturn]] void fail(const string& s) const { throw Err{cur().line, s}; }
    void need(const char* s) { if (!eat(s)) { int l = cur().line; if (p && tk[p - 1].line < l && (!strcmp(s, ";") || !strcmp(s, ")"))) l = tk[p - 1].line; throw Err{l, string("expected '") + s + "' before '" + cur().s + "'"}; } }
    N nd(NK k, vector<N> c = {}) { auto n = std::make_shared<Nd>(); n->k = k; n->line = cur().line; n->c = std::move(c); return n; }
    N cst(Val v) { auto n = nd(NConst); n->v = v; return n; }

    static const std::map<string, TK>& prim() { static const std::map<string, TK> t = {{"void", Void}, {"bool", Bool}, {"boolean", Bool}, {"char", I8}, {"byte", U8}, {"int8_t", I8}, {"uint8_t", U8}, {"short", I16}, {"int16_t", I16}, {"uint16_t", U16}, {"word", U16}, {"int", I32}, {"int32_t", I32}, {"uint32_t", U32}, {"long", I32}, {"int64_t", I64}, {"uint64_t", U64}, {"size_t", U32}, {"uint", U32}, {"float", F32}, {"double", F64}, {"float_t", F32}, {"String", Str}, {"time_t", I64}, {"gpio_num_t", I32}, {"esp_err_t", I32}, {"auto", Obj}}; return t; }
    static bool lib(const string& s) { static const std::set<string> q = {"Preferences", "Servo", "HardwareSerial", "Adafruit_SSD1306", "Adafruit_SH1106G", "LiquidCrystal_I2C", "DHT", "OneWire", "DallasTemperature", "Adafruit_BME280", "Adafruit_BMP280", "Adafruit_NeoPixel", "TwoWire"}; return q.count(s) > 0; }
    static bool qual(const string& s) { static const std::set<string> q = {"const", "static", "volatile", "constexpr", "inline", "extern", "register", "IRAM_ATTR", "ICACHE_RAM_ATTR", "DRAM_ATTR", "RTC_DATA_ATTR", "PROGMEM", "unsigned", "signed", "struct", "enum", "mutable", "explicit"}; return q.count(s) > 0; }
    bool isType(size_t i) const { if (tk[i].t != Id) return false; const string& s = tk[i].s; if (qual(s) || prim().count(s) || types.count(s)) return true; return lib(s); }
    Type base(bool* st = nullptr) {
        bool uns = false, sig = false, any = false; Type t; t.k = I32; int lng = 0;
        for (;;) { if (cur().t != Id) break; const string& s = cur().s;
            if (s == "unsigned") { uns = any = true; p++; continue; } if (s == "signed") { sig = any = true; p++; continue; } if (s == "static") { if (st) *st = true; p++; continue; } if (qual(s)) { p++; continue; }
            if (s == "long") { lng++; any = true; p++; continue; }
            auto i = prim().find(s); if (i != prim().end()) { if (any && t.k != I32 && i->second != I32) break; if (i->second != I32 || s == "int" || s == "int32_t") t.k = i->second; if (s == "double" && lng) t.k = F64; any = true; p++; continue; }
            if (any) break; auto u = types.find(s); if (u != types.end()) { t = u->second; p++; any = true; continue; }
            if (lib(s)) { t.k = Obj; t.cls = s; p++; any = true; continue; } break; }
        if (!any) fail("unknown type '" + cur().s + "'"); (void)sig; if (lng >= 2 && t.k == I32) t.k = I64; if (uns) { if (t.k == I8) t.k = U8; else if (t.k == I16) t.k = U16; else if (t.k == I32) t.k = U32; else if (t.k == I64) t.k = U64; }
        return t;
    }
    Type ptrs(Type t) { while (is("*") || is("&") || is("const") || is("volatile") || is("&&")) { if (is("*")) { if (t.k == I8 && !t.ref) t = mk(Str); else { Type q = mk(Ptr); q.el = std::make_shared<Type>(t); t = q; } } else if (is("&")) t.ref = true; p++; } return t; }
    Type dims(Type t) { vector<int> d; while (eat("[")) { if (is("]")) d.push_back(0); else { N e = cond(); Val v = constant(e); d.push_back((int)v.i); } need("]"); } for (size_t i = d.size(); i--;) { Type q = mk(Arr); q.el = std::make_shared<Type>(t); q.n = d[i]; t = q; } return t; }
    Val constant(N e) { Frame f(64); try { return rv(*e, f); } catch (Err& x) { throw Err{e->line, "a constant value is needed here"}; } }

    int newSlot(const string& n, const Type& t) { scope.back()[n] = {slots, t}; maxSlots = std::max(maxSlots, slots + 1); return slots++; }

    // ---------- expressions
    N expr() { N a = assign(); while (is(",")) { p++; a = nd(NComma, {a, assign()}); } return a; }
    N assign() {
        N a = cond(); static const std::map<string, int> ops = {{"+=", '+'}, {"-=", '-'}, {"*=", '*'}, {"/=", '/'}, {"%=", '%'}, {"&=", '&'}, {"|=", '|'}, {"^=", '^'}, {"<<=", 'l'}, {">>=", 'r'}};
        if (is("=")) { p++; N b = is("{") ? initList() : assign(); N n = nd(NAssign, {a, b}); n->line = a->line; return n; }
        if (cur().t == Op) { auto i = ops.find(cur().s); if (i != ops.end()) { p++; N n = nd(NOpAssign, {a, assign()}); n->op = i->second; n->line = a->line; return n; } } return a;
    }
    N cond() { N a = bin(0); if (!eat("?")) return a; N b = assign(); need(":"); N c = assign(); N n = nd(NCond, {a, b, c}); n->line = a->line; return n; }
    static int prec(const Tok& t, int& op) { if (t.t != Op) return -1; static const std::map<string, std::pair<int, int>> m = {{"||", {1, 'O'}}, {"&&", {2, 'A'}}, {"|", {3, '|'}}, {"^", {4, '^'}}, {"&", {5, '&'}}, {"==", {6, 'e'}}, {"!=", {6, 'n'}}, {"<", {7, '<'}}, {">", {7, '>'}}, {"<=", {7, 'L'}}, {">=", {7, 'G'}}, {"<<", {8, 'l'}}, {">>", {8, 'r'}}, {"+", {9, '+'}}, {"-", {9, '-'}}, {"*", {10, '*'}}, {"/", {10, '/'}}, {"%", {10, '%'}}}; auto i = m.find(t.s); if (i == m.end()) return -1; op = i->second.second; return i->second.first; }
    N bin(int lvl) { N a = unary(); for (;;) { int op, q = prec(cur(), op); if (q <= lvl) return a; int ln = cur().line; p++; N b = bin(q); N n = nd(op == 'O' ? NOr : op == 'A' ? NAnd : NBin, {a, b}); n->op = op; n->line = ln; a = n; } }
    N unary() {
        int ln = cur().line; if (cur().t == Op) { const string s = cur().s;
            if (s == "!" || s == "-" || s == "~" || s == "+") { p++; N n = nd(NUn, {unary()}); n->op = s[0]; n->line = ln; return n; }
            if (s == "++" || s == "--") { p++; N n = nd(NPre, {unary()}); n->op = s[0]; n->line = ln; return n; }
            if (s == "*") { p++; N n = nd(NDeref, {unary()}); n->line = ln; return n; } if (s == "&") { p++; N n = nd(NAddr, {unary()}); n->line = ln; return n; }
            if (s == "(" && isType(p + 1)) { size_t q = p; p++; Type t = ptrs(base()); if (eat(")")) { N n = nd(NCast, {unary()}); n->t = t; n->line = ln; return n; } p = q; }
        }
        if (is("sizeof")) { p++; need("("); Type t; N e; if (isType(p)) t = ptrs(base()); else e = expr(); need(")"); N n = nd(NSizeof); n->t = t; if (e) n->c.push_back(e); return n; }
        if (is("static_cast") || is("reinterpret_cast") || is("const_cast")) { p++; need("<"); Type t = ptrs(base()); need(">"); need("("); N e = expr(); need(")"); N n = nd(NCast, {e}); n->t = t; return n; }
        return post(primary());
    }
    vector<N> args() { vector<N> a; need("("); if (eat(")")) return a; do a.push_back(is("{") ? initList() : assign()); while (eat(",")); need(")"); return a; }
    N post(N a) {
        for (;;) { int ln = cur().line;
            if (eat("[")) { N i = expr(); need("]"); a = nd(NIndex, {a, i}); a->line = ln; }
            else if (is(".") || is("->")) { p++; string f = cur().s; if (cur().t != Id) fail("expected a name after '.'"); p++; if (is("(")) { auto v = args(); v.insert(v.begin(), a); a = nd(NMethod, v); } else a = nd(NField, {a}); a->s = f; a->line = ln; }
            else if (is("++") || is("--")) { a = nd(NPost, {a}); a->op = cur().s[0]; p++; } else return a; }
    }
    N initList() { N n = nd(NInitList); need("{"); while (!is("}")) { if (is(".") && peek().t == Id) { p += 2; need("="); } n->c.push_back(is("{") ? initList() : assign()); if (!eat(",")) break; } need("}"); return n; }
    N lambda() { need("["); while (!is("]")) { if (cur().t == End) fail("unfinished lambda"); p++; } need("]"); Fn f; f.name = "lambda"; f.ret = mk(Void); f.line = cur().line; if (is("(")) f.par = params(); while (cur().t == Id) p++; if (eat("->")) f.ret = ptrs(base()); int id = (int)fns.size(); fns.push_back(f); body(id); N n = nd(NFunc); n->fn = id; return n; }
    N primary() {
        const Tok t = cur(); if (t.t == Num || t.t == Chr) { p++; return cst(t.v); } if (t.t == Lit) { p++; return cst(vs(t.s)); }
        if (is("(")) { p++; N e = expr(); need(")"); return e; } if (is("[")) return lambda(); if (is("{")) return initList();
        if (t.t != Id) fail("unexpected '" + t.s + "'");
        if (t.s == "true" || t.s == "false") { p++; return cst(vi(t.s == "true", Bool)); } if (t.s == "nullptr" || t.s == "NULL") { p++; return cst(vi(0)); }
        if (t.s == "F" && peek().s == "(") { p++; need("("); N e = expr(); need(")"); return e; }
        for (size_t i = scope.size(); i--;) { auto it = scope[i].find(t.s); if (it != scope[i].end()) { p++; N n = nd(it->second.first < 0 ? NGlobal : NLocal); n->slot = it->second.first < 0 ? -it->second.first - 1 : it->second.first; n->t = it->second.second; n->s = t.s; n->line = t.line; if (is("(")) { auto a = args(); a.insert(a.begin(), n); N c = nd(NCall, a); c->s = ""; c->line = t.line; return c; } return n; } }
        if (curSd >= 0) for (auto& f : sds[curSd].f) if (f.name == t.s) { p++; N self = nd(NLocal); self->slot = 0; N n = nd(NField, {self}); n->s = t.s; n->line = t.line; return n; }
        if (t.s == "this") { p++; N self = nd(NLocal); self->slot = 0; N n = nd(NAddr, {self}); return n; }
        if (types.count(t.s) && types[t.s].k == I32 && peek().s == "::") { p += 2; return primary(); }   // EnumClass::Value
        if (isType(p)) { Type ty = base(); if (is("{")) { N l = initList(); N n = nd(NCast, {l}); n->t = ty; return n; } auto a = args(); N n = nd(NCast, a); n->t = ty; n->line = t.line; return n; }
        p++; if (peek(0).s == "::") { p++; return primary(); }
        if (is("(")) { N n = nd(NCall, args()); n->s = t.s; n->line = t.line; n->slot = curSd; late.push_back({n, t.line}); return n; }
        auto g = gId.find(t.s); if (g != gId.end()) { N n = nd(NGlobal); n->slot = g->second; n->t = gv[g->second].t; n->s = t.s; n->line = t.line; return n; }
        auto c = consts.find(t.s); if (c != consts.end()) return cst(c->second);
        N n = nd(NFunc); n->s = t.s; n->line = t.line; late.push_back({n, t.line}); return n;
    }

    // ---------- statements
    N decl(bool global) {
        bool st = false; Type b = base(&st); N blk = nd(SBlock); blk->op = 1;      // op 1: no own scope
        if (is(";")) { p++; return blk; }
        do { Type t = ptrs(b); string nm = cur().s; int ln = cur().line; if (cur().t != Id) fail("expected a variable name"); p++; t = dims(t); N init; bool ctor = false;
            if (eat("=")) init = is("{") ? initList() : assign(); else if (is("{")) init = initList(); else if (is("(")) { auto a = args(); ctor = true; if (t.k == Struct || t.k == Obj || a.size() != 1) { init = nd(NCast, a); init->t = t; } else init = a[0]; } (void)ctor;
            if (t.k == Arr && t.n == 0 && init) t.n = init->k == NInitList ? (int)init->c.size() : init->k == NConst && init->v.k == Str ? (int)init->v.o->s.size() + 1 : 0;
            if (t.k == Obj && t.cls.empty() && init) t = guessType(init);
            if (global || st) { int id = (int)gv.size(); gv.push_back({nm, t, init, ln, !global}); if (global) { if (gId.count(nm)) throw Err{ln, "'" + nm + "' is defined twice"}; gId[nm] = id; } else { scope.back()[nm] = {-id - 1, t}; N s = nd(SStatic); s->slot = id; s->line = ln; blk->c.push_back(s); } }
            else { N s = nd(SDecl); s->line = ln; s->t = t; if (init) s->c.push_back(init); s->slot = newSlot(nm, t); blk->c.push_back(s); }
        } while (eat(",")); need(";"); return blk;
    }
    Type guessType(const N& e) { switch (e->k) { case NConst: return e->v.k == Str ? mk(Str) : mk(e->v.k); case NLocal: case NGlobal: return e->t; case NCast: return e->t; case NBin: { Type a = guessType(e->c[0]), b = guessType(e->c[1]); return isF(a.k) ? a : isF(b.k) ? b : a; } case NCall: { auto f = fnId.find(e->s); if (f != fnId.end()) return fns[f->second].ret; if (e->s == "millis" || e->s == "micros") return mk(U32); return mk(I32); } default: return mk(I32); } }
    N stmt() {
        int ln = cur().line; if (is("{")) return block(); if (eat(";")) return nd(SEmpty);
        if (eat("if")) { eat("constexpr"); need("("); N c = expr(); need(")"); N a = stmt(); N n = nd(SIf, {c, a}); if (eat("else")) n->c.push_back(stmt()); n->line = ln; return n; }
        if (eat("while")) { need("("); N c = expr(); need(")"); N n = nd(SWhile, {c, stmt()}); n->line = ln; return n; }
        if (eat("do")) { N b = stmt(); if (!eat("while")) fail("expected 'while'"); need("("); N c = expr(); need(")"); need(";"); N n = nd(SDo, {c, b}); n->line = ln; return n; }
        if (eat("for")) { need("("); scope.emplace_back(); int sv = slots; N a = nd(SEmpty), c, d;
            if (isType(p)) { size_t q = p; Type t = ptrs(base()); if (cur().t == Id && peek().s == ":") { string nm = cur().s; p += 2; N e = expr(); need(")"); if (t.k == Obj) t = guessType(e).el ? *guessType(e).el : mk(I32); N n = nd(SForEach, {e}); n->slot = newSlot(nm, t); n->t = t; n->c.push_back(stmt()); n->line = ln; scope.pop_back(); slots = sv; return n; } p = q; a = decl(false); } else if (!eat(";")) { a = nd(SExpr, {expr()}); need(";"); }
            if (!is(";")) c = expr(); need(";"); if (!is(")")) d = expr(); need(")"); N b = stmt(); N n = nd(SFor, {a, c, d, b}); n->line = ln; scope.pop_back(); slots = sv; return n; }
        if (eat("switch")) { need("("); N c = expr(); need(")"); N n = nd(SSwitch, {c, block()}); n->line = ln; return n; }
        if (eat("case")) { N c = cond(); need(":"); N n = nd(SCase); n->v = constant(c); n->op = 1; return n; } if (is("default") && peek().s == ":") { p += 2; return nd(SCase); }
        if (eat("break")) { need(";"); return nd(SBreak); } if (eat("continue")) { need(";"); return nd(SContinue); }
        if (eat("return")) { N n = nd(SReturn); if (!is(";")) n->c.push_back(is("{") ? initList() : expr()); need(";"); n->line = ln; return n; }
        if (is("goto") || is("try") || is("asm")) fail("'" + cur().s + "' is not supported in the simulator");
        if (isType(p) && !(peek().s == "(") && !(peek().s == "::")) return decl(false);
        N n = nd(SExpr, {expr()}); n->line = ln; need(";"); return n;
    }
    N block() { need("{"); scope.emplace_back(); int sv = slots; N n = nd(SBlock); while (!is("}")) { if (cur().t == End) fail("missing '}' at the end of the file"); n->c.push_back(stmt()); } p++; scope.pop_back(); slots = sv; return n; }
    vector<Param> params() { vector<Param> v; need("("); if (is("void") && peek().s == ")") p++; while (!is(")")) { Param q; q.t = ptrs(base()); if (is("(")) { need("("); need("*"); q.name = cur().s; p++; need(")"); int d = 0; do { if (is("(")) d++; if (is(")")) d--; p++; } while (d); q.t = mk(Func); } else { if (cur().t == Id) { q.name = cur().s; p++; } if (is("[")) { Type a = dims(q.t); q.t = mk(Ptr); q.t.el = a.el; } } if (eat("=")) q.def = assign(); v.push_back(q); if (!eat(",")) break; } need(")"); return v; }
    void body(int id) { auto sc = scope; int sl = slots, ms = maxSlots, cf = curFn; scope.clear(); scope.emplace_back(); slots = maxSlots = 0; curFn = id; if (fns[id].owner >= 0) { slots = maxSlots = 1; } for (auto& q : fns[id].par) newSlot(q.name.empty() ? "?" + std::to_string(slots) : q.name, q.t); N b = block(); fns[id].body = b; fns[id].slots = maxSlots + 1; scope = sc; slots = sl; maxSlots = ms; curFn = cf; }
    void structDef() {
        p++; string nm; if (cur().t == Id) { nm = cur().s; p++; } while (!is("{")) p++; p++; int id = (int)sds.size(); SDef d; d.name = nm; sds.push_back(d); Type st = mk(Struct); st.sd = id; if (!nm.empty()) types[nm] = st, sdId[nm] = id; int cs = curSd;
        vector<std::pair<int, size_t>> bodies;
        while (!is("}")) { if (cur().t == End) fail("missing '}'"); if ((is("public") || is("private") || is("protected")) && peek().s == ":") { p += 2; continue; }
            if (cur().s == nm && peek().s == "(") { fail("constructors are not supported in the simulator"); }
            Type b = base(); if (is(";")) { p++; continue; }
            do { Type t = ptrs(b); string fn = cur().s; p++; if (is("(")) { Fn f; f.name = nm + "." + fn; f.ret = t; f.line = cur().line; f.owner = id; f.par = params(); eat("const"); int fi = (int)fns.size(); fns.push_back(f); sds[id].fn[fn] = fi; if (is("{")) { bodies.push_back({fi, p}); int q = 0; do { if (is("{")) q++; if (is("}")) q--; p++; if (cur().t == End) fail("missing '}'"); } while (q); } else need(";"); goto next; }
                t = dims(t); N in; if (eat("=")) in = is("{") ? initList() : assign(); else if (is("{")) in = initList(); sds[id].f.push_back({fn, t, in}); } while (eat(",")); need(";"); next:; }
        p++; size_t back = p; curSd = id; for (auto& q : bodies) { p = q.second; body(q.first); } p = back; curSd = cs;
        if (!is(";")) { do { Type t = st; string v = cur().s; int ln = cur().line; p++; t = dims(t); N in; if (eat("=")) in = initList(); else if (is("{")) in = initList(); if (scope.empty()) { if (types.count(v)) {} gId[v] = (int)gv.size(); gv.push_back({v, t, in, ln, false}); } } while (eat(",")); } need(";");
    }
    void parse(const string& src) {
        std::map<string, Macro> mac; auto def = [&](const char* n, int64_t v) { Macro q; q.body.push_back({Num, std::to_string(v), 0, vi(v)}); mac[n] = q; };
        def("ESP32", 1); def("ARDUINO", 10819); def("ARDUINO_ARCH_ESP32", 1); def("ESP_ARDUINO_VERSION_MAJOR", 3); def("BOARDSIM", 1); tk = preprocess(src, mac);
        static const std::map<string, int> C = {{"HIGH", 1}, {"LOW", 0}, {"INPUT", 1}, {"OUTPUT", 3}, {"INPUT_PULLUP", 5}, {"INPUT_PULLDOWN", 9}, {"RISING", 1}, {"FALLING", 2}, {"CHANGE", 3}, {"DEC", 10}, {"HEX", 16}, {"OCT", 8}, {"BIN", 2}, {"ADC_0db", 0}, {"ADC_2_5db", 1}, {"ADC_6db", 2}, {"ADC_11db", 3}, {"ADC_ATTEN_DB_11", 3}, {"SERIAL_8N1", 0x800001c}, {"MSBFIRST", 1}, {"LSBFIRST", 0}, {"SSD1306_SWITCHCAPVCC", 2}, {"SSD1306_WHITE", 1}, {"SSD1306_BLACK", 0}, {"SSD1306_INVERSE", 2}, {"SH110X_WHITE", 1}, {"SH110X_BLACK", 0}, {"WHITE", 1}, {"BLACK", 0}, {"INVERSE", 2}, {"DHT11", 11}, {"DHT22", 22}, {"DHT21", 21}, {"AM2302", 22}, {"NEO_GRB", 0x52}, {"NEO_RGB", 6}, {"NEO_KHZ800", 0}, {"NEO_KHZ400", 256}, {"DEVICE_DISCONNECTED_C", -127}, {"LED_BUILTIN", m->sim->find(m->ref) && m->sim->find(m->ref)->g("bits") == 10 ? 13 : 2}};
        for (auto& c : C) consts[c.first] = vi(c.second); for (int i = 0; i < 16; i++) { consts["A" + std::to_string(i)] = vi(m->sim->find(m->ref) && m->sim->find(m->ref)->g("bits") == 10 ? 14 + i : i); consts["D" + std::to_string(i)] = vi(i); } for (int q = 0; q < 8; q++) for (int i = 0; i < 16; i++) consts[string("P") + (char)('A' + q) + std::to_string(i)] = vi(q * 16 + i); for (int i = 0; i < 49; i++) consts["GPIO_NUM_" + std::to_string(i)] = vi(i);
        consts["PI"] = vd(3.14159265358979); consts["TWO_PI"] = vd(6.28318530717959); consts["HALF_PI"] = vd(1.5707963267949); consts["DEG_TO_RAD"] = vd(.0174532925); consts["RAD_TO_DEG"] = vd(57.2957795); consts["INT_MAX"] = vi(INT32_MAX); consts["UINT32_MAX"] = vi(UINT32_MAX, U32); consts["UINT16_MAX"] = vi(65535); consts["UINT8_MAX"] = vi(255); consts["INT32_MAX"] = vi(INT32_MAX); consts["INT16_MAX"] = vi(32767);
        for (const char* s : {"Serial", "Serial1", "Serial2", "Serial0", "ESP", "EEPROM", "Wire"}) { Type t = mk(Obj); t.cls = s; gId[s] = (int)gv.size(); gv.push_back({s, t, nullptr, 0, true}); }
        while (cur().t != End) {
            if (eat(";")) continue; if (is("using") || is("namespace")) { while (!is(";") && cur().t != End) p++; continue; } if (is("extern") && peek().t == Lit) fail("extern \"C\" blocks are not supported in the simulator");
            if (is("template")) fail("templates are not supported in the simulator");
            if (is("typedef")) { p++; if (is("struct")) { size_t q = p; p++; if (cur().t == Id) p++; if (is("{")) { p = q; int n0 = (int)sds.size(); int g0 = (int)gv.size(); structDef(); while ((int)gv.size() > g0) { Type t = mk(Struct); t.sd = n0; types[gv.back().name] = t; gId.erase(gv.back().name); gv.pop_back(); } continue; } p = q; } if (is("enum")) { enumDef(true); continue; } Type t = ptrs(base()); types[cur().s] = t; p++; need(";"); continue; }
            if (is("enum")) { enumDef(false); continue; }
            if ((is("struct") || is("class")) && (peek().s == "{" || peek(2).s == "{" || peek(2).s == ":")) { structDef(); continue; } if ((is("struct") || is("class")) && peek(2).s == ";") { p += 3; continue; }
            size_t q = p; Type t = ptrs(base()); while (cur().t == Id && qual(cur().s)) p++; if (cur().t != Id) fail("unexpected '" + cur().s + "'"); string nm = cur().s; int ln = cur().line; p++;
            bool isFn = is("(") && (peek().s == ")" || isType(p + 1)); if (!isFn) { p = q; decl(true); continue; }
            Fn f; f.name = nm; f.ret = t; f.line = ln; f.par = params(); while (cur().t == Id && qual(cur().s)) p++; int id; auto it = fnId.find(nm); if (it != fnId.end() && !(fns[it->second].body && is("{"))) { id = it->second; auto o = fns[id].par; for (size_t i = 0; i < f.par.size() && i < o.size(); i++) if (!f.par[i].def) f.par[i].def = o[i].def; } else { if (it != fnId.end()) { string on = nm + "/" + std::to_string(f.par.size()); if (fns[it->second].par.size() == f.par.size()) throw Err{ln, "function '" + nm + "' is defined twice"}; id = (int)fns.size(); fns.push_back(f); fnId[on] = id; body(id); continue; } id = (int)fns.size(); fns.push_back(f); fnId[nm] = id; }
            auto keep = fns[id].body; fns[id] = f; fns[id].body = keep; if (eat(";")) continue; body(id);
        }
        for (auto& l : late) { Nd& n = *l.first; if (n.k == NFunc) { auto f = fnId.find(n.s); if (f == fnId.end()) throw Err{l.second, "'" + n.s + "' is not declared"}; n.fn = f->second; continue; }
            auto o = fnId.find(n.s + "/" + std::to_string(n.c.size())); if (n.slot >= 0 && sds[n.slot].fn.count(n.s)) { n.fn = sds[n.slot].fn[n.s]; n.op = 1; } else if (o != fnId.end()) n.fn = o->second; else { auto f = fnId.find(n.s); if (f != fnId.end()) n.fn = f->second; else { n.slot = builtinId(n.s); if (n.slot < 0) throw Err{l.second, "'" + n.s + "' is not known. Either it is misspelled or the simulator has no model for it"}; n.k = NBuiltin; continue; } }
            size_t mx = fns[n.fn].par.size(), mn = 0; for (auto& q : fns[n.fn].par) if (!q.def) mn++; if (n.c.size() > mx || n.c.size() < mn) throw Err{l.second, "'" + n.s + "' takes " + std::to_string(mx) + " values, but gets " + std::to_string(n.c.size())}; if (!fns[n.fn].body) throw Err{l.second, "'" + n.s + "' is declared, but has no body"}; }
        if (!fnId.count("setup") || !fnId.count("loop")) throw Err{1, "a sketch needs setup() and loop()"};
    }
    void enumDef(bool td) { p++; bool cls = eat("class") || eat("struct"); (void)cls; if (cur().t == Id) { types[cur().s] = mk(I32); p++; } if (eat(":")) base(); if (eat("{")) { int64_t v = 0; while (!is("}")) { string n = cur().s; if (cur().t != Id) fail("expected a name in enum"); p++; if (eat("=")) v = constant(cond()).i; consts[n] = vi(v++); if (!eat(",")) break; } need("}"); } if (td) { types[cur().s] = mk(I32); p++; } else while (!is(";")) { Type t = mk(I32); string n = cur().s; int ln = cur().line; p++; N in; if (eat("=")) in = assign(); gId[n] = (int)gv.size(); gv.push_back({n, t, in, ln, false}); if (!eat(",")) break; } need(";"); }

    // ------------------------------------------------------------------ run time
    void tick(int c = 1) { if (m->inIsr) { if (++isrOps > 200000) throw Err{0, "interrupt function takes too long"}; return; } m->budget -= c; while (m->budget <= 0) yieldNow(); }
    long isrOps = 0; Fiber* fib = nullptr;
    void yieldNow() { if (!fib) { m->budget = 1 << 30; return; } fib->yield(); if (fib->kill) throw Killed(); }
    void sleep(double s) { if (m->inIsr) return; if (!fib) return; double e = m->now + s; m->wake = e; do yieldNow(); while (m->now < e - 1e-9); }

    Val zero(const Type& t) { Val v; v.k = t.k; if (t.k == Str) return vs(""); if (t.k == Arr) { v.o = std::make_shared<Cell>(); v.o->el = *t.el; for (int i = 0; i < t.n; i++) v.o->a.push_back(zero(*t.el)); } else if (t.k == Struct) { v.i = t.sd; v.o = std::make_shared<Cell>(); Frame f(8); for (auto& q : sds[t.sd].f) v.o->a.push_back(q.init ? init(q.t, *q.init, f) : zero(q.t)); } else if (t.k == Obj) { v.o = std::make_shared<Cell>(); v.o->s = t.cls; v.i = -1; } else if (t.k == Ptr) v.i = 0; return v; }
    Val init(const Type& t, const Nd& e, Frame& f) {
        if (e.k == NInitList) { if (t.k == Arr) { Val v = zero(t); if (e.c.size() > v.o->a.size()) throw Err{e.line, "too many values in { }"}; for (size_t i = 0; i < e.c.size(); i++) v.o->a[i] = init(*t.el, *e.c[i], f); return v; } if (t.k == Struct) { Val v = zero(t); auto& fd = sds[t.sd].f; for (size_t i = 0; i < e.c.size() && i < fd.size(); i++) v.o->a[i] = init(fd[i].t, *e.c[i], f); return v; } if (e.c.empty()) return zero(t); return init(t, *e.c[0], f); }
        if (t.k == Arr) { Val s = rv(e, f); if (s.k == Str) { Val v = zero(t); for (size_t i = 0; i < s.o->s.size() && i < v.o->a.size(); i++) v.o->a[i].i = s.o->s[i]; return v; } return copy(s); } if (t.k == Obj) return e.k == NCast ? rv(e, f) : zero(t);
        return conv(copy(rv(e, f)), t, e.line);
    }
    static Val copy(const Val& v) { if (v.k == Str) return vs(v.o->s); if (v.k == Struct || v.k == Arr) { Val r = v; r.o = std::make_shared<Cell>(); r.o->el = v.o->el; for (auto& x : v.o->a) r.o->a.push_back(copy(x)); return r; } return v; }
    static double D(const Val& v) { return isF(v.k) ? v.d : v.k == U64 ? (double)(uint64_t)v.i : (double)v.i; }
    static int64_t I(const Val& v) { return isF(v.k) ? (std::isfinite(v.d) ? (int64_t)std::max(-9.2e18, std::min(9.2e18, v.d)) : 0) : v.i; }
    static bool T(const Val& v) { return isF(v.k) ? v.d != 0 : v.k == Str ? true : v.k == Ptr ? v.o != nullptr : v.i != 0; }
    static string S(const Val& v) { char b[64]; if (v.k == Str) return v.o->s; if (v.k == Arr || v.k == Ptr) { string s; if (v.o) for (size_t i = v.k == Ptr ? v.i : 0; i < v.o->a.size() && v.o->a[i].i; i++) s += (char)v.o->a[i].i; return s; } if (v.k == I8 ) return string(1, (char)v.i); if (isF(v.k)) { snprintf(b, sizeof b, "%.2f", v.d); return b; } if (v.k == U64) snprintf(b, sizeof b, "%llu", (unsigned long long)v.i); else snprintf(b, sizeof b, "%lld", (long long)v.i); return b; }
    Val conv(const Val& v, const Type& t, int line) { if (t.k == v.k && t.k != F32) return v; if (isF(t.k)) { Val r = vd(D(v), t.k); if (v.k == Str || v.k == Struct) throw Err{line, "cannot turn this into a number"}; if (t.k == F32) r.d = (float)r.d; return r; }
        if (isI(t.k)) { if (v.k == Str || v.k == Struct) { if (t.k == Bool) return vi(1, Bool); throw Err{line, "cannot turn this into a number"}; } if (v.k == Func || v.k == Ptr) return vi(T(v), t.k); return vi(t.k == Bool && isF(v.k) ? v.d != 0 : wrap(I(v), t.k), t.k); } if (t.k == Str) return vs(S(v)); if (t.k == Ptr) { if (v.k == Arr) { Val r; r.k = Ptr; r.o = v.o; return r; } Val r; r.k = Ptr; if (v.k == Ptr) return v; return r; } if (t.k == Void) return Val(); return v; }

    Val* lv(const Nd& n, Frame& f) {
        switch (n.k) { case NLocal: { Val* v = &f[n.slot]; return v->k == Ptr && n.t.ref ? &v->o->a[v->i] : v; } case NGlobal: return &G[n.slot];
        case NIndex: { Val* a = nullptr; Val tmp; if (n.c[0]->k == NLocal || n.c[0]->k == NGlobal || n.c[0]->k == NIndex || n.c[0]->k == NField) a = lv(*n.c[0], f); else { tmp = rv(*n.c[0], f); a = &tmp; } int64_t i = I(rv(*n.c[1], f)); tick(); if (a->k == Str) throw Err{n.line, "single characters of a String can only be read"}; if (!a->o) throw Err{n.line, "this pointer is empty"}; if (a->k == Ptr) i += a->i; if (i < 0 || i >= (int64_t)a->o->a.size()) throw Err{n.line, "index " + std::to_string(i) + " is outside the array (" + std::to_string(a->o->a.size()) + " elements)"}; return &a->o->a[i]; }
        case NField: { Val* a = nullptr; Val tmp; if (n.c[0]->k == NCall) { tmp = rv(*n.c[0], f); hold.push_back(tmp); a = &hold.back(); } else a = lv(*n.c[0], f); if (a->k == Ptr) { if (!a->o) throw Err{n.line, "this pointer is empty"}; a = &a->o->a[a->i]; } if (a->k != Struct) throw Err{n.line, "'." + n.s + "' used on something that is not a struct"}; auto& fd = sds[a->i].f; for (size_t i = 0; i < fd.size(); i++) if (fd[i].name == n.s) return &a->o->a[i]; throw Err{n.line, "no field '" + n.s + "'"}; }
        case NDeref: { Val v = rv(*n.c[0], f); if (v.k == Arr) return &v.o->a.at(0); if (v.k != Ptr || !v.o || v.i < 0 || v.i >= (int64_t)v.o->a.size()) throw Err{n.line, "this pointer is empty or outside its array"}; return &v.o->a[v.i]; }
        case NAssign: case NOpAssign: case NPre: rv(n, f); return lv(*n.c[0], f); case NComma: rv(*n.c[0], f); return lv(*n.c[1], f); case NCond: return T(rv(*n.c[0], f)) ? lv(*n.c[1], f) : lv(*n.c[2], f);
        default: throw Err{n.line, "cannot assign to this"}; }
    }
    std::vector<Val> hold;
    Val bin(int op, const Val& a, const Val& b, int line) {
        if (a.k == Str || b.k == Str) { if (op == '+') return vs(S(a) + S(b)); if ((a.k == Str && (b.k == Str || b.k == Arr || b.k == Ptr)) || (b.k == Str && (a.k == Arr || a.k == Ptr))) { int c = S(a).compare(S(b)); switch (op) { case 'e': return vi(c == 0, Bool); case 'n': return vi(c != 0, Bool); case '<': return vi(c < 0, Bool); case '>': return vi(c > 0, Bool); } } if (op == 'e' || op == 'n') return vi((op == 'n'), Bool); throw Err{line, "this operation does not work with text"}; }
        if (a.k == Arr || a.k == Ptr || b.k == Ptr) { Val r = a.k == Arr ? conv(a, mk(Ptr), line) : a; if (op == '+' || op == '-') { if (b.k == Ptr) return vi(a.i - b.i); r.i += op == '+' ? I(b) : -I(b); return r; } if (op == 'e' || op == 'n') { bool e = a.o == b.o && (!a.o || a.i == b.i); return vi(e == (op == 'e'), Bool); } if (b.k == Ptr) { int64_t x = a.i, y = b.i; return vi(op == '<' ? x < y : op == '>' ? x > y : op == 'L' ? x <= y : x >= y, Bool); } }
        if (a.k == Struct || b.k == Struct || a.k == Void || b.k == Void) throw Err{line, a.k == Void || b.k == Void ? "a function without return value is used in a calculation" : "this operation does not work with a struct"};
        if (isF(a.k) || isF(b.k)) { double x = D(a), y = D(b); TK k = a.k == F64 || b.k == F64 ? F64 : F32; switch (op) { case '+': x += y; break; case '-': x -= y; break; case '*': x *= y; break; case '/': x /= y; break; case 'e': return vi(x == y, Bool); case 'n': return vi(x != y, Bool); case '<': return vi(x < y, Bool); case '>': return vi(x > y, Bool); case 'L': return vi(x <= y, Bool); case 'G': return vi(x >= y, Bool); default: throw Err{line, "this operator needs whole numbers, not float"}; } return vd(k == F32 ? (float)x : x, k); }
        TK k = a.k == U64 || b.k == U64 ? U64 : a.k == I64 || b.k == I64 ? I64 : op == 'l' || op == 'r' ? (a.k == U32 ? U32 : I32) : a.k == U32 || b.k == U32 ? U32 : I32; int64_t x = wrap(a.i, k), y = op == 'l' || op == 'r' ? b.i : wrap(b.i, k); bool u = k == U64;
        switch (op) { case '+': x = (int64_t)((uint64_t)x + (uint64_t)y); break; case '-': x = (int64_t)((uint64_t)x - (uint64_t)y); break; case '*': x = (int64_t)((uint64_t)x * (uint64_t)y); break; case '/': case '%': if (!y) throw Err{line, "division by zero"}; if (u) x = op == '/' ? (int64_t)((uint64_t)x / (uint64_t)y) : (int64_t)((uint64_t)x % (uint64_t)y); else if (y == -1) x = op == '/' ? -x : 0; else x = op == '/' ? x / y : x % y; break; case '&': x &= y; break; case '|': x |= y; break; case '^': x ^= y; break; case 'l': x = y < 0 || y > 63 ? 0 : (int64_t)((uint64_t)x << y); break; case 'r': x = y > 63 ? 0 : u ? (int64_t)((uint64_t)x >> y) : x >> y; break;
            case 'e': return vi(x == y, Bool); case 'n': return vi(x != y, Bool); case '<': return vi(u ? (uint64_t)x < (uint64_t)y : x < y, Bool); case '>': return vi(u ? (uint64_t)x > (uint64_t)y : x > y, Bool); case 'L': return vi(u ? (uint64_t)x <= (uint64_t)y : x <= y, Bool); case 'G': return vi(u ? (uint64_t)x >= (uint64_t)y : x >= y, Bool); }
        return vi(wrap(x, k), k);
    }
    void store(Val* d, const Val& s, int line) { TK k = d->k; if (k == Void) { *d = copy(s); return; } Type t = mk(k); Val r = conv(s, t, line); if (k == Str) { if (d->o.use_count() > 1) d->o = std::make_shared<Cell>(); d->o->s = S(r); } else if (k == Struct || k == Arr) { if (s.k != k) throw Err{line, "types do not match"}; *d = copy(s); } else *d = r; }
    Val callFn(int id, vector<Val>& a, vector<Val*>& refs, int line, Val* self = nullptr) {
        Fn& fn = fns[id]; if (!fn.body) throw Err{line, "'" + fn.name + "' has no body"}; if (++depth > 200) { depth = 0; throw Err{line, "stack overflow in '" + fn.name + "' (endless recursion)"}; }
        struct DG { int& d; ~DG() { d--; } } dg{depth}; Frame f(fn.slots); int o = 0; if (fn.owner >= 0) { if (self) f[0] = *self; o = 1; } tick(4);
        for (size_t i = 0; i < fn.par.size(); i++) { auto& q = fn.par[i]; if (i >= a.size()) { Frame e(8); f[i + o] = conv(rv(*q.def, e), q.t, line); } else if (q.t.ref && refs[i]) { refCells.push_back(refs[i]); Val r; r.k = Obj; r.i = (int64_t)(intptr_t)refs[i]; r.d = 1; f[i + o] = r; } else f[i + o] = q.t.k == Func ? a[i] : conv(copy(a[i]), strip(q.t), line); }
        Val ret; exec(*fn.body, f, ret); return fn.ret.k == Void ? Val() : conv(ret, strip(fn.ret), line);
    }
    vector<Val*> refCells; static Type strip(Type t) { t.ref = false; return t; }
    // references are stored as raw address in an Obj value with d == 1
    static Val* deref(Val* v) { return v->k == Obj && v->d == 1 ? (Val*)(intptr_t)v->i : v; }

    Val rv(const Nd& n, Frame& f) {
        tick();
        switch (n.k) {
        case NConst: return n.v; case NLocal: return *deref(&f[n.slot]); case NGlobal: return G[n.slot];
        case NUn: { Val a = rv(*n.c[0], f); switch (n.op) { case '!': return vi(!T(a), Bool); case '-': if (isF(a.k)) return vd(-a.d, a.k); { TK k = a.k < I32 ? I32 : a.k; return vi(wrap(-a.i, k), k); } case '~': { TK k = a.k < I32 ? I32 : a.k; return vi(wrap(~a.i, k), k); } default: return a; } }
        case NPre: case NPost: { Val* d = deref(lv2(*n.c[0], f)); Val old = *d; store(d, bin(n.op, old, vi(1), n.line), n.line); return n.k == NPre ? *d : old; }
        case NBin: { Val a = rv(*n.c[0], f); Val b = rv(*n.c[1], f); return bin(n.op, a, b, n.line); }
        case NAnd: return vi(T(rv(*n.c[0], f)) && T(rv(*n.c[1], f)), Bool); case NOr: return vi(T(rv(*n.c[0], f)) || T(rv(*n.c[1], f)), Bool);
        case NCond: return T(rv(*n.c[0], f)) ? rv(*n.c[1], f) : rv(*n.c[2], f); case NComma: rv(*n.c[0], f); return rv(*n.c[1], f);
        case NAssign: { if (n.c[1]->k == NInitList) { Val* d = deref(lv2(*n.c[0], f)); if (d->k == Struct) { Type t = mk(Struct); t.sd = (int)d->i; Val v = init(t, *n.c[1], f); *deref(lv2(*n.c[0], f)) = v; return v; } throw Err{n.line, "{ } works here only for a struct"}; } Val s = rv(*n.c[1], f); Val* d = deref(lv2(*n.c[0], f)); store(d, s, n.line); return *d; }
        case NOpAssign: { Val s = rv(*n.c[1], f); Val* d = deref(lv2(*n.c[0], f)); store(d, bin(n.op, *d, s, n.line), n.line); return *d; }
        case NIndex: { Val a = rv(*n.c[0], f); if (a.k == Str) { int64_t i = I(rv(*n.c[1], f)); return vi(i >= 0 && i < (int64_t)a.o->s.size() ? a.o->s[i] : 0, I8); } return *lv2(n, f); }
        case NField: { Val a; const Nd& b = *n.c[0]; if (b.k == NCall || b.k == NCast || b.k == NMethod) { a = rv(b, f); if (a.k == Struct) { auto& fd = sds[a.i].f; for (size_t i = 0; i < fd.size(); i++) if (fd[i].name == n.s) return a.o->a[i]; } } return *lv2(n, f); }
        case NDeref: return *lv2(n, f);
        case NAddr: { const Nd& e = *n.c[0]; if (e.k == NFunc) return rv(e, f); Val r; r.k = Ptr; if (e.k == NIndex) { Val a = rv(*e.c[0], f); int64_t i = I(rv(*e.c[1], f)); if (a.k == Arr || a.k == Ptr) { r.o = a.o; r.i = i + (a.k == Ptr ? a.i : 0); return r; } } Val* v = deref(lv2(e, f)); if (v->k == Arr) { r.o = v->o; return r; } r.o = std::make_shared<Cell>(); r.o->a.push_back(*v); if (v->k != Struct) { Val q; q.k = Obj; q.d = 1; q.i = (int64_t)(intptr_t)v; r.o->a[0] = q; } return r; }
        case NCall: { if (n.fn < 0) { Val fv = rv(*n.c[0], f); if (fv.k != Func) throw Err{n.line, "this is not a function"}; vector<Val> a; vector<Val*> rf; for (size_t i = 1; i < n.c.size(); i++) { a.push_back(rv(*n.c[i], f)); rf.push_back(nullptr); } return callFn((int)fv.i, a, rf, n.line); }
            Fn& fn = fns[n.fn]; vector<Val> a; vector<Val*> rf; a.reserve(n.c.size()); for (size_t i = 0; i < n.c.size(); i++) { Val* r = nullptr; if (fn.par[i].t.ref) { NK k = n.c[i]->k; if (k == NLocal || k == NGlobal || k == NIndex || k == NField || k == NDeref) r = deref(lv2(*n.c[i], f)); } a.push_back(r ? *r : n.c[i]->k == NInitList ? init(strip(fn.par[i].t), *n.c[i], f) : rv(*n.c[i], f)); rf.push_back(r); } Val* self = n.op == 1 ? &f[0] : nullptr; return callFn(n.fn, a, rf, n.line, self); }
        case NBuiltin: { vector<Val> a; for (auto& c : n.c) a.push_back(rv(*c, f)); return builtin(n.slot, a, n.line, &n, f); }
        case NMethod: return method(n, f);
        case NCast: { if (n.t.k == Struct) { if (n.c.size() == 1 && n.c[0]->k == NInitList) return init(n.t, *n.c[0], f); if (n.c.size() == 1) return copy(rv(*n.c[0], f)); return zero(n.t); } if (n.t.k == Obj) { Val v = zero(n.t); for (auto& c : n.c) v.o->a.push_back(rv(*c, f)); return v; } if (n.c.empty()) return zero(n.t); if (n.c[0]->k == NInitList) return init(n.t, *n.c[0], f); Val a = rv(*n.c[0], f); if (n.t.k == Str && n.c.size() > 1) { int b = (int)I(rv(*n.c[1], f)); if (isF(a.k)) { char z[64]; snprintf(z, sizeof z, "%.*f", b, a.d); return vs(z); } return vs(radix(a, b)); } return conv(a, strip(n.t), n.line); }
        case NFunc: { Val v; v.k = Func; v.i = n.fn; return v; }
        case NSizeof: { Type t = n.t; if (!n.c.empty()) { Val v = rv(*n.c[0], f); return vi(szv(v), U32); } return vi(sz(t.k), U32); }
        case NInitList: throw Err{n.line, "{ } is not allowed here"};
        default: throw Err{n.line, "internal: expression"};
        }
    }
    Val* lv2(const Nd& n, Frame& f) { if (n.k == NLocal) return deref(&f[n.slot]); if (n.k == NDeref) return deref(lv(n, f)); if (n.k == NField || n.k == NIndex) { const Nd& b = *n.c[0]; if (b.k == NLocal) { Val* v = deref(&f[b.slot]); Nd q = n; (void)q; if (v != &f[b.slot]) { Frame g(1); g[0] = *v; Nd c = n; auto l = std::make_shared<Nd>(); l->k = NLocal; l->slot = 0; if (n.k == NIndex) { Val ix = rv(*n.c[1], f); auto k = std::make_shared<Nd>(); k->k = NConst; k->v = ix; c.c = {l, k}; } else c.c = {l}; return lv(c, g); } } } return lv(n, f); }
    static int sz(TK k) { switch (k) { case Bool: case I8: case U8: return 1; case I16: case U16: return 2; case I64: case U64: case F64: return 8; default: return 4; } }
    static int szv(const Val& v) { if (v.k == Arr || v.k == Struct) { int s = 0; for (auto& x : v.o->a) s += szv(x); return s; } if (v.k == Str) return (int)v.o->s.size() + 1; return sz(v.k); }

    enum Flow { Go, Brk, Cont, Ret };
    Flow exec(const Nd& n, Frame& f, Val& ret) {
        switch (n.k) {
        case SEmpty: case SCase: return Go; case SExpr: rv(*n.c[0], f); hold.clear(); return Go;
        case SDecl: if (n.t.ref && !n.c.empty()) { Val* d = deref(lv2(*n.c[0], f)); Val r; r.k = Obj; r.d = 1; r.i = (int64_t)(intptr_t)d; f[n.slot] = r; return Go; } f[n.slot] = n.c.empty() ? zero(n.t) : init(n.t, *n.c[0], f); tick(); return Go;
        case SStatic: if (!sInit[n.slot]) { sInit[n.slot] = 1; auto& g = gv[n.slot]; G[n.slot] = g.init ? init(g.t, *g.init, f) : zero(g.t); } return Go;
        case SBlock: for (auto& c : n.c) { Flow r = exec(*c, f, ret); if (r != Go) return r; } return Go;
        case SIf: if (T(rv(*n.c[0], f))) return exec(*n.c[1], f, ret); return n.c.size() > 2 ? exec(*n.c[2], f, ret) : Go;
        case SWhile: while (T(rv(*n.c[0], f))) { Flow r = exec(*n.c[1], f, ret); if (r == Brk) break; if (r == Ret) return r; } return Go;
        case SDo: do { Flow r = exec(*n.c[1], f, ret); if (r == Brk) break; if (r == Ret) return r; } while (T(rv(*n.c[0], f))); return Go;
        case SFor: exec(*n.c[0], f, ret); while (!n.c[1] || T(rv(*n.c[1], f))) { Flow r = exec(*n.c[3], f, ret); if (r == Brk) break; if (r == Ret) return r; if (n.c[2]) rv(*n.c[2], f); tick(); } return Go;
        case SForEach: { Val a = rv(*n.c[0], f); if (a.k != Arr) throw Err{n.line, "this loop needs an array"}; for (size_t i = 0; i < a.o->a.size(); i++) { if (n.t.ref) { Val r; r.k = Obj; r.d = 1; r.i = (int64_t)(intptr_t)&a.o->a[i]; f[n.slot] = r; } else f[n.slot] = conv(copy(a.o->a[i]), n.t, n.line); Flow r = exec(*n.c[1], f, ret); if (r == Brk) break; if (r == Ret) return r; } return Go; }
        case SSwitch: { int64_t v = I(rv(*n.c[0], f)); auto& b = n.c[1]->c; size_t s = b.size(); for (size_t i = 0; i < b.size(); i++) if (b[i]->k == SCase && b[i]->op && b[i]->v.i == v) { s = i; break; } if (s == b.size()) for (size_t i = 0; i < b.size(); i++) if (b[i]->k == SCase && !b[i]->op) { s = i; break; } for (size_t i = s; i < b.size(); i++) { Flow r = exec(*b[i], f, ret); if (r == Brk) return Go; if (r != Go) return r; } return Go; }
        case SBreak: return Brk; case SContinue: return Cont; case SReturn: if (!n.c.empty()) { Val v = n.c[0]->k == NInitList ? init(strip(fnRet(f)), *n.c[0], f) : rv(*n.c[0], f); ret = v.k == Arr ? v : copy(v); } return Ret;
        default: rv(n, f); return Go; }
    }
    Type fnRet(Frame&) { return mk(I32); }
    static string radix(const Val& v, int b) { if (b == 10 || b < 2) return S(v.k == I8 || v.k == U8 ? vi(v.i) : v); uint64_t x = (uint64_t)wrap(I(v), v.k < I64 ? U32 : U64); if (!x) return "0"; string s; while (x) { s = "0123456789ABCDEF"[x % b] + s; x /= b; } return s; }
    string format(const vector<Val>& a, size_t i0, int line) { string o, s = S(a[i0]); size_t k = i0 + 1; for (size_t i = 0; i < s.size(); i++) { if (s[i] != '%') { o += s[i]; continue; } if (i + 1 < s.size() && s[i + 1] == '%') { o += '%'; i++; continue; } string sp = "%"; i++; while (i < s.size() && strchr("-+ #0123456789.*", s[i])) { if (s[i] == '*') { sp += std::to_string(k < a.size() ? I(a[k]) : 0); k++; } else sp += s[i]; i++; } while (i < s.size() && strchr("lhzjt", s[i])) i++; if (i >= s.size()) break; char c = s[i]; if (k >= a.size()) throw Err{line, "printf: a value is missing for '" + sp + c + "'"}; const Val& v = a[k++]; char b[400]; if (c == 's') snprintf(b, sizeof b, (sp + "s").c_str(), S(v).c_str()); else if (c == 'c') snprintf(b, sizeof b, (sp + "c").c_str(), (int)I(v)); else if (strchr("fFeEgG", c)) snprintf(b, sizeof b, (sp + c).c_str(), D(v)); else if (c == 'd' || c == 'i') snprintf(b, sizeof b, (sp + "lld").c_str(), (long long)(v.k == U32 ? (int32_t)v.i : I(v))); else if (strchr("uxXo", c)) snprintf(b, sizeof b, (sp + "ll" + c).c_str(), (unsigned long long)(v.k >= I64 ? I(v) : (int64_t)(uint32_t)I(v))); else throw Err{line, string("printf: unknown format %") + c}; o += b; } return o; }

    // ---------- Arduino functions
    static const vector<string>& names() { static const vector<string> n = {"pinMode", "digitalWrite", "digitalRead", "analogRead", "analogReadMilliVolts", "analogWrite", "ledcAttach", "ledcWrite", "ledcSetup", "ledcAttachPin", "ledcDetach", "delay", "delayMicroseconds", "millis", "micros", "attachInterrupt", "detachInterrupt", "digitalPinToInterrupt", "noInterrupts", "interrupts", "min", "max", "abs", "constrain", "map", "sqrt", "pow", "sin", "cos", "tan", "exp", "log", "floor", "ceil", "round", "random", "randomSeed", "analogSetPinAttenuation", "analogReadResolution", "analogSetAttenuation", "yield", "bitRead", "bitSet", "bitClear", "bitWrite", "bit", "isnan", "fabs", "lround", "sprintf", "snprintf", "strlen", "strcmp", "atoi", "atof", "tone", "noTone", "pulseIn", "digitalToggle", "analogWriteFrequency", "analogWriteResolution", "fmod", "atan2", "log10", "lowByte", "highByte", "isDigit", "isAlpha", "isSpace", "memset", "strcpy", "strncpy", "vTaskDelay", "esp_timer_get_time", "sq", "fmin", "fmax", "fminf", "fmaxf", "fabsf", "roundf", "sqrtf", "powf", "analogContinuous", "ledcWriteTone", "ledcChangeFrequency", "pdMS_TO_TICKS", "portENTER_CRITICAL", "portEXIT_CRITICAL", "isinf", "trunc", "atan", "asin", "acos", "gpio_set_level", "gpio_get_level", "toupper", "tolower", "setCpuFrequencyMhz", "btStop", "swap", "isdigit", "isalpha", "isspace"}; return n; }
    static int builtinId(const string& s) { static std::map<string, int> m; if (m.empty()) for (size_t i = 0; i < names().size(); i++) m[names()[i]] = (int)i; auto i = m.find(s); return i == m.end() ? -1 : i->second; }
    std::map<int, int> chan; std::map<int, std::pair<double, int>> chCfg; int awBits = 8, arBits = 0;
    void pwm(int pin, double duty) { auto& q = m->pin[pin]; q.mode = Mcu::OUT; q.pwm = true; q.duty = std::max(0.0, std::min(1.0, duty)); }
    string& chars(const Val&) { static string s; return s; }
    void putStr(const Val& d, const string& s, size_t n) { if (d.k == Arr || d.k == Ptr) { if (!d.o) return; size_t o = d.k == Ptr ? d.i : 0; size_t l = std::min(s.size(), n ? n - 1 : 0); for (size_t i = 0; i <= l && o + i < d.o->a.size(); i++) d.o->a[o + i].i = i < l ? s[i] : 0; } }
    Val builtin(int id, vector<Val>& a, int line, const Nd* nd, Frame& f) {
        const string& s = names()[id]; static const std::map<string, int> cnt = {{"pinMode", 2}, {"digitalWrite", 2}, {"digitalRead", 1}, {"analogRead", 1}, {"analogReadMilliVolts", 1}, {"analogWrite", 2}, {"ledcAttach", 3}, {"ledcWrite", 2}, {"ledcSetup", 3}, {"ledcAttachPin", 2}, {"delay", 1}, {"delayMicroseconds", 1}, {"attachInterrupt", 3}, {"min", 2}, {"max", 2}, {"constrain", 3}, {"map", 5}, {"pow", 2}, {"bitRead", 2}, {"bitWrite", 3}, {"bitSet", 2}, {"bitClear", 2}, {"abs", 1}, {"sqrt", 1}, {"strcmp", 2}, {"sprintf", 2}, {"snprintf", 3}, {"fmod", 2}, {"atan2", 2}, {"random", 1}, {"fmin", 2}, {"fmax", 2}, {"strcpy", 2}, {"strncpy", 3}};
        auto c = cnt.find(s); if (c != cnt.end() && (int)a.size() < c->second) throw Err{line, "'" + s + "' needs " + std::to_string(c->second) + " values"}; auto P = [&](size_t i) { return i < a.size() ? (int)I(a[i]) : 0; }; auto X = [&](size_t i) { return i < a.size() ? D(a[i]) : 0.0; };
        tick(3);
        if (s == "digitalRead" || s == "gpio_get_level") return vi(m->read(P(0))); if (s == "digitalWrite" || s == "gpio_set_level") { auto& q = m->pin[P(0)]; q.high = P(1) != 0; q.pwm = false; return Val(); } if (s == "digitalToggle") { auto& q = m->pin[P(0)]; q.high = !q.high; return Val(); }
        if (s == "pinMode") { auto& q = m->pin[P(0)]; int k = P(1); if (!m->sim->find(m->ref)->gpio.count(P(0)) && warned.insert(P(0)).second) m->print("[simulator] GPIO " + std::to_string(P(0)) + " is not connected on this board\n"); q.mode = k == 3 ? Mcu::OUT : k == 5 ? Mcu::UP : k == 9 ? Mcu::DOWN : Mcu::IN; if (k != 3) q.pwm = false; return Val(); }
        if (s == "millis") return vi((int64_t)wrap((int64_t)((m->now - m->startAt) * 1e3 + 1e-6), U32), U32); if (s == "micros" || s == "esp_timer_get_time") return vi(wrap((int64_t)((m->now - m->startAt) * 1e6 + .5), U32), U32);
        if (s == "delay" || s == "vTaskDelay") { sleep(X(0) * 1e-3); return Val(); } if (s == "delayMicroseconds") { sleep(X(0) * 1e-6); return Val(); } if (s == "yield") { sleep(0); return Val(); }
        if (s == "analogRead" || s == "analogReadMilliVolts") { if (!m->inIsr) tick(200); Part* p = m->sim->find(m->ref); double v = m->adcVolts(P(0)), fs = p->g("adc") > 0 ? p->g("adc") : m->vdd; int bits = arBits ? arBits : (int)p->g("bits"); v = std::max(0.0, std::min(v, fs)); if (s.size() > 10) return vi((int64_t)(v * 1000 + .5), U32); return vi((int64_t)(v / fs * ((1 << bits) - 1) + .5)); }
        if (s == "ledcAttach") { auto& q = m->pin[P(0)]; q.freq = X(1); q.bits = P(2); pwm(P(0), 0); return vi(1, Bool); } if (s == "ledcSetup") { chCfg[P(0)] = {X(1), P(2)}; return vd(X(1)); } if (s == "ledcAttachPin") { chan[P(1)] = P(0); auto& q = m->pin[P(0)]; q.freq = chCfg[P(1)].first; q.bits = chCfg[P(1)].second; pwm(P(0), 0); return Val(); }
        if (s == "ledcWrite") { int pn = chan.count(P(0)) ? chan[P(0)] : P(0); int fs = (1 << m->pin[pn].bits); double d = X(1); pwm(pn, d >= fs - 1 ? 1 : d / fs); return vi(1, Bool); } if (s == "ledcChangeFrequency") { m->pin[P(0)].freq = X(1); return vi(1); } if (s == "ledcDetach") { m->pin[P(0)].pwm = false; return vi(1); } if (s == "ledcWriteTone" || s == "tone") { m->pin[P(0)].freq = X(1); pwm(P(0), X(1) > 0 ? .5 : 0); return vi(1); } if (s == "noTone") { m->pin[P(0)].pwm = false; m->pin[P(0)].high = false; return Val(); }
        if (s == "analogWrite") { m->pin[P(0)].bits = awBits; if (!m->pin[P(0)].pwm) m->pin[P(0)].freq = awFreq; pwm(P(0), X(1) / ((1 << awBits) - 1)); return Val(); } if (s == "analogWriteResolution") { awBits = P(a.size() - 1); return Val(); } if (s == "analogWriteFrequency") { awFreq = X(a.size() - 1); return Val(); } if (s == "analogReadResolution") { arBits = P(0); return Val(); }
        if (s == "attachInterrupt") { if (a[1].k != Func) throw Err{line, "attachInterrupt needs a function"}; auto& q = m->pin[P(0)]; q.isr = (int)a[1].i; q.edge = P(2); q.last = m->read(P(0)); return Val(); } if (s == "detachInterrupt") { m->pin[P(0)].isr = -1; return Val(); } if (s == "digitalPinToInterrupt" || s == "pdMS_TO_TICKS") return a[0];
        if (s == "min" || s == "fmin" || s == "fminf") return T(bin('<', a[1], a[0], line)) ? same(a[1], a[0]) : same(a[0], a[1]); if (s == "max" || s == "fmax" || s == "fmaxf") return T(bin('>', a[1], a[0], line)) ? same(a[1], a[0]) : same(a[0], a[1]); if (s == "abs" || s == "fabs" || s == "fabsf") return isF(a[0].k) ? vd(fabs(a[0].d), a[0].k) : vi(std::llabs(a[0].i), a[0].k < I32 ? I32 : a[0].k); if (s == "constrain") return T(bin('<', a[0], a[1], line)) ? a[1] : T(bin('>', a[0], a[2], line)) ? a[2] : a[0];
        if (s == "map") { int64_t d = I(a[2]) - I(a[1]); if (!d) throw Err{line, "map: both input limits are equal"}; return vi((I(a[0]) - I(a[1])) * (I(a[4]) - I(a[3])) / d + I(a[3])); } if (s == "sq") return bin('*', a[0], a[0], line);
        static const std::map<string, double (*)(double)> F1 = {{"sqrt", ::sqrt}, {"sqrtf", ::sqrt}, {"sin", ::sin}, {"cos", ::cos}, {"tan", ::tan}, {"exp", ::exp}, {"log", ::log}, {"log10", ::log10}, {"floor", ::floor}, {"ceil", ::ceil}, {"round", ::round}, {"roundf", ::round}, {"trunc", ::trunc}, {"atan", ::atan}, {"asin", ::asin}, {"acos", ::acos}}; auto f1 = F1.find(s); if (f1 != F1.end()) return vd(f1->second(X(0))); if (s == "pow" || s == "powf") return vd(pow(X(0), X(1))); if (s == "fmod") return vd(fmod(X(0), X(1))); if (s == "atan2") return vd(atan2(X(0), X(1))); if (s == "lround") return vi(llround(X(0))); if (s == "isnan") return vi(std::isnan(X(0)), Bool); if (s == "isinf") return vi(std::isinf(X(0)), Bool);
        if (s == "random") { int64_t lo = a.size() > 1 ? I(a[0]) : 0, hi = I(a.back()); return vi(hi > lo ? lo + (int64_t)((uint64_t)rand() * 32768u + rand()) % (hi - lo) : lo); } if (s == "randomSeed") { srand((unsigned)I(a[0])); return Val(); }
        if (s == "bitRead") return vi(I(a[0]) >> P(1) & 1); if (s == "bit") return vi(1ll << P(0), U32); if (s == "lowByte") return vi(I(a[0]) & 255, U8); if (s == "highByte") return vi(I(a[0]) >> 8 & 255, U8); if (s == "bitSet" || s == "bitClear" || s == "bitWrite") { Val* d = deref(lv2(*nd->c[0], f)); int64_t b = 1ll << P(1); bool on = s == "bitSet" || (s == "bitWrite" && P(2)); d->i = wrap(on ? d->i | b : d->i & ~b, d->k); return Val(); }
        if (s == "swap") { Val *x = deref(lv2(*nd->c[0], f)), *y = deref(lv2(*nd->c[1], f)); std::swap(*x, *y); return Val(); }
        if (s == "sprintf") { string t = format(a, 1, line); putStr(a[0], t, 1 << 20); return vi((int64_t)t.size()); } if (s == "snprintf") { string t = format(a, 2, line); putStr(a[0], t, (size_t)I(a[1])); return vi((int64_t)t.size()); } if (s == "strlen") return vi((int64_t)S(a[0]).size(), U32); if (s == "strcmp") return vi(S(a[0]).compare(S(a[1]))); if (s == "atoi") return vi(atoi(S(a[0]).c_str())); if (s == "atof") return vd(atof(S(a[0]).c_str())); if (s == "strcpy") { putStr(a[0], S(a[1]), 1 << 20); return Val(); } if (s == "strncpy") { putStr(a[0], S(a[1]), (size_t)I(a[2]) + 1); return Val(); } if (s == "memset") { if (a[0].o) { size_t n = (size_t)I(a[2]) / std::max(1, a[0].o->a.empty() ? 1 : sz(a[0].o->a[0].k)); for (size_t i = 0; i < n && i < a[0].o->a.size(); i++) { a[0].o->a[i].i = P(1); a[0].o->a[i].d = 0; } } return Val(); }
        if (s == "isDigit" || s == "isdigit") return vi(isdigit(P(0) & 255) != 0, Bool); if (s == "isAlpha" || s == "isalpha") return vi(isalpha(P(0) & 255) != 0, Bool); if (s == "isSpace" || s == "isspace") return vi(isspace(P(0) & 255) != 0, Bool); if (s == "toupper") return vi(toupper(P(0) & 255), I8); if (s == "tolower") return vi(tolower(P(0) & 255), I8);
        if (s == "pulseIn") { auto& q0 = m->pin[P(0)]; if (P(1) && a.size() && direct(P(0))) { double to = a.size() > 2 ? X(2) * 1e-6 : 1, t0 = m->now; while (!(q0.rise >= t0 && q0.fall > q0.rise)) { if (m->now - t0 > to) return vi(0, U32); sleep(1e-9); } return vi((int64_t)((q0.fall - q0.rise) * 1e6 + .5), U32); } bool lv = P(1) != 0; double to = a.size() > 2 ? X(2) * 1e-6 : 1, t0 = m->now; while (m->read(P(0)) == lv) { if (m->now - t0 > to) return vi(0, U32); sleep(1e-9); } while (m->read(P(0)) != lv) { if (m->now - t0 > to) return vi(0, U32); sleep(1e-9); } double t1 = m->now; while (m->read(P(0)) == lv) { if (m->now - t0 > to) return vi(0, U32); sleep(1e-9); } return vi((int64_t)((m->now - t1) * 1e6), U32); }
        return Val();
    }
    bool direct(int g) { int n = netOfPin(g); for (auto& s : m->sim->parts) if (n >= 0 && !s.removed && ((s.kind == Kind::Signal && s.t[0] == n) || (s.kind == Kind::Sonar && s.t[2] == n))) return true; return false; }
    std::set<int> warned; double awFreq = 1000;
    static Val same(const Val& v, const Val& o) { if (isF(o.k) && !isF(v.k)) return vd(D(v), o.k); return v; }
    Val method(const Nd& n, Frame& f) {
        const string& s = n.s; Val* ob = nullptr; Val tmp; NK k = n.c[0]->k; if (k == NLocal || k == NGlobal || k == NIndex || k == NField || k == NDeref) ob = deref(lv2(*n.c[0], f)); else { tmp = rv(*n.c[0], f); ob = &tmp; } if (ob->k == Ptr && ob->o) ob = &ob->o->a[ob->i];
        if (ob->k == Struct) { auto it = sds[ob->i].fn.find(s); if (it == sds[ob->i].fn.end()) throw Err{n.line, "no function '" + s + "' in '" + sds[ob->i].name + "'"}; vector<Val> a; vector<Val*> rf; for (size_t i = 1; i < n.c.size(); i++) { a.push_back(rv(*n.c[i], f)); rf.push_back(nullptr); } if (a.size() > fns[it->second].par.size()) throw Err{n.line, "too many values for '" + s + "'"}; Val self = *ob; return callFn(it->second, a, rf, n.line, &self); }
        vector<Val> a; for (size_t i = 1; i < n.c.size(); i++) a.push_back(rv(*n.c[i], f)); auto P = [&](size_t i) { return i < a.size() ? (int)I(a[i]) : 0; }; tick(5);
        if (ob->k == Str) { string& t = ob->o->s; auto A = [&](size_t i) { return i < a.size() ? S(a[i]) : string(); };
            if (s == "length") return vi((int64_t)t.size(), U32); if (s == "toInt") return vi(atoi(t.c_str())); if (s == "toFloat" || s == "toDouble") return vd(atof(t.c_str()), F32); if (s == "c_str") return vs(t); if (s == "isEmpty") return vi(t.empty(), Bool); if (s == "indexOf") { size_t q = t.find(A(0), P(1)); return vi(q == string::npos ? -1 : (int)q); } if (s == "lastIndexOf") { size_t q = t.rfind(A(0)); return vi(q == string::npos ? -1 : (int)q); } if (s == "substring") { int b = std::max(0, std::min(P(0), (int)t.size())), e = a.size() > 1 ? std::max(b, std::min(P(1), (int)t.size())) : (int)t.size(); return vs(t.substr(b, e - b)); } if (s == "charAt") return vi(P(0) >= 0 && P(0) < (int)t.size() ? t[P(0)] : 0, I8); if (s == "equals") return vi(t == A(0), Bool); if (s == "equalsIgnoreCase") { string x = t, y = A(0); for (auto& c : x) c = (char)tolower(c); for (auto& c : y) c = (char)tolower(c); return vi(x == y, Bool); } if (s == "startsWith") return vi(t.rfind(A(0), 0) == 0, Bool); if (s == "endsWith") { string y = A(0); return vi(t.size() >= y.size() && t.compare(t.size() - y.size(), y.size(), y) == 0, Bool); } if (s == "toUpperCase") { for (auto& c : t) c = (char)toupper(c); return Val(); } if (s == "toLowerCase") { for (auto& c : t) c = (char)tolower(c); return Val(); } if (s == "trim") { size_t b = t.find_first_not_of(" \t\r\n"), e = t.find_last_not_of(" \t\r\n"); t = b == string::npos ? "" : t.substr(b, e - b + 1); return Val(); } if (s == "replace") { string x = A(0), y = A(1); if (!x.empty()) for (size_t q = 0; (q = t.find(x, q)) != string::npos; q += y.size()) t.replace(q, x.size(), y); return Val(); } if (s == "remove") { if (P(0) < (int)t.size()) t.erase(P(0), a.size() > 1 ? P(1) : string::npos); return Val(); } if (s == "concat") { t += A(0); return vi(1, Bool); } if (s == "reserve") return vi(1, Bool); throw Err{n.line, "String has no function '" + s + "'"}; }
        if (ob->k != Obj) throw Err{n.line, "'." + s + "()' used on something that has no functions"}; const string cls = ob->o ? ob->o->s : "";
        if (cls.rfind("Serial", 0) == 0 || cls == "HardwareSerial") { bool main = cls == "Serial" || cls == "Serial0";
            if (s == "print" || s == "println") { string o; if (!a.empty()) { if (a.size() > 1 && isF(a[0].k)) { char b[64]; snprintf(b, sizeof b, "%.*f", P(1), a[0].d); o = b; } else if (a.size() > 1) o = radix(a[0], P(1)); else o = a[0].k == U8 ? std::to_string(a[0].i) : S(a[0]); } if (s == "println") o += "\n"; if (main) m->print(o); return vi((int64_t)o.size()); } if (s == "printf") { if (a.empty()) throw Err{n.line, "printf needs a text"}; string o = format(a, 0, n.line); if (main) m->print(o); return vi((int64_t)o.size()); } if (s == "write") { string o = a[0].k == Str ? S(a[0]) : string(1, (char)P(0)); if (main) m->print(o); return vi(1); }
            if (s == "available") return vi(main ? (int)m->input.size() : 0); if (s == "read" || s == "peek") { if (!main || m->input.empty()) return vi(-1); int c = (unsigned char)m->input[0]; if (s == "read") m->input.erase(0, 1); return vi(c); } if (s == "readString" || s == "readStringUntil") { string o; char e = s.size() > 10 ? (char)P(0) : 0; double t0 = m->now; while (m->now - t0 < 1) { if (m->input.empty()) { sleep(1e-3); continue; } char c = m->input[0]; m->input.erase(0, 1); if (s.size() > 10 && c == e) break; o += c; } return vs(o); } if (s == "parseInt" || s == "parseFloat") { double x = atof(m->input.c_str()); m->input.clear(); return s == "parseInt" ? vi((int64_t)x) : vd(x, F32); } if (s == "begin" || s == "end" || s == "flush" || s == "setTimeout" || s == "setDebugOutput" || s == "setTxTimeoutMs") return Val(); throw Err{n.line, "Serial has no function '" + s + "' in the simulator"}; }
        if (cls == "Preferences") { auto& fl = m->flash; string key = a.empty() ? "" : S(a[0]); if (s == "begin") { ob->o->el.cls = key; return vi(1, Bool); } if (s == "end") return Val(); string full = ob->o->el.cls + "/" + key; if (s == "isKey") return vi(fl.count(full) > 0, Bool); if (s == "remove") { fl.erase(full); return vi(1, Bool); } if (s == "clear") { string pre = ob->o->el.cls + "/"; for (auto it = fl.begin(); it != fl.end();) if (it->first.rfind(pre, 0) == 0) it = fl.erase(it); else ++it; return vi(1, Bool); }
            if (s.rfind("put", 0) == 0 && a.size() > 1) { char b[64]; if (a[1].k == Str) fl[full] = S(a[1]); else if (isF(a[1].k)) { snprintf(b, sizeof b, "%.17g", a[1].d); fl[full] = b; } else fl[full] = std::to_string(a[1].i); return vi(4, U32); } if (s.rfind("get", 0) == 0) { auto it = fl.find(full); if (it == fl.end()) return a.size() > 1 ? a[1] : s == "getString" ? vs("") : vi(0); if (s == "getString") return vs(it->second); if (s == "getFloat" || s == "getDouble") return vd(atof(it->second.c_str()), F32); return vi(strtoll(it->second.c_str(), 0, 10), s[3] == 'U' ? U32 : s == "getBool" ? Bool : I32); } }
        if (cls == "Servo") { if (s == "attach") { ob->i = P(0); auto& q = m->pin[P(0)]; q.freq = 50; q.bits = 16; pwm(P(0), 1500e-6 * 50); return vi(1); } if (s == "write" || s == "writeMicroseconds") { double us = P(0); if (s == "write" && us <= 200) us = 544 + us / 180 * (2400 - 544); if (ob->i >= 0) pwm((int)ob->i, us * 1e-6 * 50); ob->o->el.n = P(0); return Val(); } if (s == "read") return vi(ob->o->el.n); if (s == "detach") { if (ob->i >= 0) m->pin[(int)ob->i].pwm = false; return Val(); } if (s == "setPeriodHertz" || s == "attached") return vi(ob->i >= 0); }
        if (cls != "ESP" && cls != "EEPROM" && cls != "Preferences" && cls != "Servo") return library(cls, s, *ob, a, n.line);
        if (cls == "ESP") { if (s == "restart") throw Err{-1, "restart"}; if (s == "getFreeHeap") return vi(300000, U32); if (s == "getChipModel") return vs("simulated"); if (s == "getCpuFreqMHz") return vi(160); }
        if (cls == "EEPROM") { if (s == "begin" || s == "commit") return vi(1, Bool); string key = "ee/" + (a.empty() ? "" : S(a[0])); if (s == "read") return vi(m->flash.count(key) ? atoi(m->flash[key].c_str()) : 255, U8); if (s == "write" || s == "update") { m->flash[key] = std::to_string(P(1) & 255); return Val(); } if (s == "length") return vi(4096); }
        throw Err{n.line, cls + " has no function '" + s + "' in the simulator"};
    }
    // ---------- displays and sensors, modelled at the level of their Arduino libraries
    struct Dev { int cx = 0, cy = 0, sz = 1, col = 1, w = 128, h = 64, bright = 255; bool inv = false; vector<unsigned char> buf; double temp = -127; };
    std::map<Cell*, Dev> devs;
    int netOfPin(int g) { Part* p = m->sim->find(m->ref); auto i = p->gpio.find(g); return i == p->gpio.end() ? -1 : i->second; }
    Part* i2c(Kind k) { Part* me = m->sim->find(m->ref); int a = m->sda, c = m->scl; if (a < 0) { string n = me->mcuName; for (auto& x : n) x = (char)toupper((unsigned char)x); bool s3 = n.find("C3") != string::npos || n.find("S3") != string::npos; if (me->g("bits") == 10) a = 18, c = 19; else if (n.find("ESP-12") != string::npos || n.find("8266") != string::npos) a = 4, c = 5; else a = s3 ? 8 : 21, c = s3 ? 9 : 22; }
        int na = netOfPin(a), nc = netOfPin(c); if (na < 0 || nc < 0) return nullptr; for (auto& p : m->sim->parts) if (p.kind == k && !p.removed && p.t[2] == na && p.t[3] == nc && m->sim->volts(p.t[0]) - m->sim->volts(p.t[1]) > 2) return &p; return nullptr; }
    Part* onPin(Kind k, int pin, int term) { int nt = netOfPin(pin); if (nt < 0) return nullptr; vector<int> q{nt}; for (auto& r : m->sim->parts) if (r.kind == Kind::Resistor && !r.removed && r.g("r") < 2000) { if (r.t[0] == nt) q.push_back(r.t[1]); if (r.t[1] == nt) q.push_back(r.t[0]); } for (auto& p : m->sim->parts) if (p.kind == k && !p.removed && std::find(q.begin(), q.end(), p.t[term]) != q.end()) return &p; return nullptr; }
    void dot(Dev& d, int x, int y, int c) { if (x < 0 || y < 0 || x >= d.w || y >= d.h) return; auto& b = d.buf[y * d.w + x]; b = c == 2 ? !b : c != 0; }
    void glyph(Dev& d, unsigned char ch) { if (ch == '\n') { d.cx = 0; d.cy += 8 * d.sz; return; } if (ch == '\r') return; if (d.cx + 6 * d.sz > d.w) { d.cx = 0; d.cy += 8 * d.sz; } if (ch >= 32 && ch < 127) for (int x = 0; x < 5; x++) for (int y = 0; y < 8; y++) if (FONT5X7[ch - 32][x] >> y & 1) for (int i = 0; i < d.sz * d.sz; i++) dot(d, d.cx + x * d.sz + i % d.sz, d.cy + y * d.sz + i / d.sz, d.col); d.cx += 6 * d.sz; }
    string printed(const string& s, vector<Val>& a, int line) { string o; if (s == "printf") return format(a, 0, line); if (!a.empty()) { if (a.size() > 1 && isF(a[0].k)) { char b[64]; snprintf(b, sizeof b, "%.*f", (int)I(a[1]), a[0].d); o = b; } else if (a.size() > 1) o = radix(a[0], (int)I(a[1])); else o = s == "write" && a[0].k != Str ? string(1, (char)I(a[0])) : a[0].k == U8 ? std::to_string(a[0].i) : S(a[0]); } if (s == "println") o += "\n"; return o; }
    Val library(const string& cls, const string& s, Val& ob, vector<Val>& a, int line) {
        Dev& d = devs[ob.o.get()]; auto P = [&](size_t i) { return i < a.size() ? (int)I(a[i]) : 0; }; auto A = [&](size_t i) { return i < ob.o->a.size() ? (int)I(ob.o->a[i]) : 0; }; bool print = s == "print" || s == "println" || s == "printf" || s == "write"; static const Val none;
        if (cls == "TwoWire" || cls == "Wire") { if (s == "begin") { if (a.size() > 1) m->sda = P(0), m->scl = P(1); return vi(1, Bool); } if (s == "setClock" || s == "end") return vi(1); if (s == "beginTransmission") { d.cx = P(0); return none; } if (s == "endTransmission") { sleep(1e-4); bool ok = ((d.cx == 0x3C || d.cx == 0x3D) && i2c(Kind::Oled)) || ((d.cx == 0x27 || d.cx == 0x3F) && i2c(Kind::Lcd)) || ((d.cx == 0x76 || d.cx == 0x77) && i2c(Kind::Bme280)); return vi(ok ? 0 : 2); } throw Err{line, "Wire." + s + " is not simulated. Displays and sensors work through their Arduino libraries"}; }
        if (cls == "Adafruit_SSD1306" || cls == "Adafruit_SH1106G") {
            if (d.buf.empty()) { d.w = A(0) ? A(0) : 128; d.h = A(1) ? A(1) : 64; if (d.w > 256 || d.h > 256 || d.w < 1 || d.h < 1) throw Err{line, "display size is not possible"}; d.buf.assign(d.w * d.h, 0); } Part* p = i2c(Kind::Oled);
            if (s == "begin") { if (!p) m->print("[simulator] no powered OLED on the I2C pins\n"); return vi(p != nullptr, Bool); } if (print) { string o = printed(s, a, line); for (char c : o) glyph(d, (unsigned char)c); tick((int)o.size() * 40); return vi((int64_t)o.size()); }
            if (s == "display") { sleep(.022); p = i2c(Kind::Oled); if (p) { p->px.assign(128 * 64, 0); for (int y = 0; y < d.h && y < 64; y++) for (int x = 0; x < d.w && x < 128; x++) p->px[y * 128 + x] = d.buf[y * d.w + x] != d.inv; } return none; }
            if (s == "clearDisplay") { std::fill(d.buf.begin(), d.buf.end(), 0); return none; } if (s == "fillScreen") { std::fill(d.buf.begin(), d.buf.end(), P(0) != 0); return none; } if (s == "setCursor") { d.cx = P(0); d.cy = P(1); return none; } if (s == "setTextSize") { d.sz = std::max(1, std::min(8, P(0))); return none; } if (s == "setTextColor") { d.col = P(0); return none; } if (s == "invertDisplay") { d.inv = P(0) != 0; return none; } if (s == "drawPixel") { dot(d, P(0), P(1), P(2)); return none; } if (s == "width") return vi(d.w); if (s == "height") return vi(d.h); if (s == "getCursorX") return vi(d.cx); if (s == "getCursorY") return vi(d.cy);
            auto lim = [&](int v) { return std::max(-1000, std::min(1000, v)); }; int x = lim(P(0)), y = lim(P(1)), u = lim(P(2)), v = lim(P(3)); auto ln = [&](int x0, int y0, int x1, int y1, int c) { int dx = abs(x1 - x0), dy = -abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, e = dx + dy; for (;;) { dot(d, x0, y0, c); if (x0 == x1 && y0 == y1) break; int q = 2 * e; if (q >= dy) { e += dy; x0 += sx; } if (q <= dx) { e += dx; y0 += sy; } } };
            if (s == "drawLine") { ln(x, y, u, v, P(4)); return none; } if (s == "drawFastHLine") { for (int i = 0; i < u; i++) dot(d, x + i, y, P(3)); return none; } if (s == "drawFastVLine") { for (int i = 0; i < u; i++) dot(d, x, y + i, P(3)); return none; } if (s == "fillRect" || s == "fillRoundRect") { int c = P(a.size() - 1); for (int j = 0; j < v; j++) for (int i = 0; i < u; i++) dot(d, x + i, y + j, c); return none; } if (s == "drawRect" || s == "drawRoundRect") { int c = P(a.size() - 1); for (int i = 0; i < u; i++) dot(d, x + i, y, c), dot(d, x + i, y + v - 1, c); for (int i = 1; i < v - 1; i++) dot(d, x, y + i, c), dot(d, x + u - 1, y + i, c); return none; }
            if (s == "drawCircle" || s == "fillCircle") { for (int j = -u; j <= u; j++) for (int i = -u; i <= u; i++) { double r = sqrt((double)i * i + j * j); if (s[0] == 'f' ? r <= u + .4 : fabs(r - u) < .5) dot(d, x + i, y + j, P(3)); } return none; } if (s == "drawTriangle" || s == "fillTriangle") { int w3 = lim(P(4)), h3 = lim(P(5)), c = P(6); if (s[0] == 'd') { ln(x, y, u, v, c); ln(u, v, w3, h3, c); ln(w3, h3, x, y, c); } else for (int j = 0; j < d.h; j++) for (int i = 0; i < d.w; i++) { long e0 = (long)(u - x) * (j - y) - (long)(v - y) * (i - x), e1 = (long)(w3 - u) * (j - v) - (long)(h3 - v) * (i - u), e2 = (long)(x - w3) * (j - h3) - (long)(y - h3) * (i - w3); if ((e0 >= 0 && e1 >= 0 && e2 >= 0) || (e0 <= 0 && e1 <= 0 && e2 <= 0)) dot(d, i, j, c); } return none; }
            if (s == "drawBitmap") { const Val& bm = a.size() > 2 ? a[2] : none; if (!bm.o) throw Err{line, "drawBitmap needs an array"}; int w = P(3), h = P(4), bw = (w + 7) / 8; size_t off = bm.k == Ptr ? (size_t)bm.i : 0; for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) { size_t q = off + j * bw + i / 8; if (q < bm.o->a.size() && (bm.o->a[q].i >> (7 - i % 8) & 1)) dot(d, x + i, y + j, P(5)); } return none; }
            if (s == "dim" || s == "setTextWrap" || s == "setRotation" || s == "cp437" || s == "ssd1306_command" || s == "stopscroll" || s == "setContrast") return none; throw Err{line, "the display has no function '" + s + "' in the simulator"}; }
        if (cls == "LiquidCrystal_I2C") { Part* p = i2c(Kind::Lcd); int C = A(1) ? A(1) : 16, R = A(2) ? A(2) : 2; if (d.buf.size() != 80) { d.buf.assign(80, ' '); d.h = 0; d.w = C; } auto show = [&] { if (!p) return; int pc = (int)p->g("cols"), pr = (int)p->g("rows"); p->px.assign(pc * pr + 1, ' '); for (int r = 0; r < pr && r < R; r++) for (int c = 0; c < pc && c < C; c++) p->px[r * pc + c] = d.buf[std::min(79, r * C + c)]; p->px.back() = (unsigned char)d.h; };
            if (s == "init" || s == "begin") { if (!p) m->print("[simulator] no powered LCD on the I2C pins\n"); std::fill(d.buf.begin(), d.buf.end(), ' '); show(); sleep(.05); return none; } if (s == "backlight" || s == "noBacklight" || s == "setBacklight") { d.h = s == "backlight" || (s[0] == 's' && P(0)); show(); return none; } if (s == "clear" || s == "home") { if (s == "clear") std::fill(d.buf.begin(), d.buf.end(), ' '); d.cx = d.cy = 0; show(); sleep(.002); return none; } if (s == "setCursor") { d.cx = P(0); d.cy = P(1); return none; }
            if (print) { string o = printed(s == "println" ? "print" : s, a, line); for (char c : o) { if (d.cx >= 0 && d.cx < C && d.cy >= 0 && d.cy < R && d.cy * C + d.cx < 80) d.buf[d.cy * C + d.cx] = (unsigned char)c < 8 ? '#' : (unsigned char)c; d.cx++; } show(); sleep(o.size() * 1e-4); return vi((int64_t)o.size()); } if (s == "createChar" || s == "display" || s == "noDisplay" || s == "cursor" || s == "noCursor" || s == "blink" || s == "noBlink") return none; throw Err{line, "the LCD has no function '" + s + "' in the simulator"}; }
        if (cls == "DHT") { if (s == "begin") return none; Part* p = onPin(Kind::Dht, A(0), 1); bool ok = p && p->v > 2.8; sleep(.02); if (s == "readTemperature") return vd(ok ? (P(0) ? round(p->g("temp") * 18 + 320) / 10 : round(p->g("temp") * 10) / 10) : NAN, F32); if (s == "readHumidity") return vd(ok ? round(p->g("hum") * 10) / 10 : NAN, F32); if (s == "computeHeatIndex") return vd(D(a[0]), F32); throw Err{line, "DHT has no function '" + s + "' in the simulator"}; }
        if (cls == "OneWire") return vi(0); if (cls == "DallasTemperature") { int pin = -1; if (!ob.o->a.empty() && ob.o->a[0].k == Ptr && ob.o->a[0].o) { Val* w = deref(&ob.o->a[0].o->a[0]); if (w->o && !w->o->a.empty()) pin = (int)I(w->o->a[0]); } Part* p = onPin(Kind::Ds18b20, pin, 1); bool ok = p && p->v > 2.8; if (s == "begin" || s == "setResolution" || s == "setWaitForConversion") return none; if (s == "getDeviceCount") return vi(ok); if (s == "requestTemperatures") { sleep(.75); d.temp = ok ? round(p->g("temp") * 16) / 16 : -127; return none; } if (s == "getTempCByIndex") return vd(d.temp, F32); if (s == "getTempFByIndex") return vd(d.temp * 1.8 + 32, F32); throw Err{line, "DallasTemperature has no function '" + s + "' in the simulator"}; }
        if (cls == "Adafruit_BME280" || cls == "Adafruit_BMP280") { Part* p = i2c(Kind::Bme280); if (s == "begin") return vi(p != nullptr, Bool); if (s == "setSampling") return none; sleep(1e-3); if (s == "readTemperature") return vd(p ? p->g("temp") : NAN, F32); if (s == "readHumidity") return vd(p ? p->g("hum") : NAN, F32); if (s == "readPressure") return vd(p ? p->g("press") * 100 : NAN, F32); if (s == "readAltitude") return vd(p ? 44330 * (1 - pow(p->g("press") / (a.empty() ? 1013.25 : D(a[0])), .1903)) : NAN, F32); throw Err{line, cls + " has no function '" + s + "' in the simulator"}; }
        if (cls == "Adafruit_NeoPixel") { int cnt = std::max(1, std::min(2000, A(0))); if (d.buf.size() != (size_t)cnt * 3) d.buf.assign(cnt * 3, 0); if (s == "begin" || s == "updateType") return none; if (s == "numPixels") return vi(cnt); if (s == "setBrightness") { d.bright = P(0) & 255; return none; } if (s == "clear") { std::fill(d.buf.begin(), d.buf.end(), 0); return none; } if (s == "Color") return vi((int64_t)(P(0) & 255) << 16 | (P(1) & 255) << 8 | (P(2) & 255), U32); if (s == "gamma32") return a[0];
            if (s == "ColorHSV") { double h = (P(0) & 65535) / 65536.0 * 6, sa = a.size() > 1 ? (P(1) & 255) / 255.0 : 1, v = a.size() > 2 ? (P(2) & 255) : 255; auto k = [&](double o) { double q = fmod(o + h, 6); return (int)(v * (1 - sa * std::max(0.0, std::min({q, 4 - q, 1.0})))); }; return vi((int64_t)k(5) << 16 | k(3) << 8 | k(1), U32); }
            auto put = [&](int i, int64_t c) { if (i >= 0 && i < cnt) { d.buf[i * 3] = c >> 16 & 255; d.buf[i * 3 + 1] = c >> 8 & 255; d.buf[i * 3 + 2] = c & 255; } }; if (s == "setPixelColor") { put(P(0), a.size() > 3 ? (int64_t)(P(1) & 255) << 16 | (P(2) & 255) << 8 | (P(3) & 255) : I(a[1])); return none; } if (s == "fill") { int st = P(1), n = a.size() > 2 && P(2) ? P(2) : cnt - st; for (int i = 0; i < n && i < cnt; i++) put(st + i, a.empty() ? 0 : I(a[0])); return none; }
            if (s == "show") { sleep(cnt * 30e-6 + 50e-6); Part* p = onPin(Kind::NeoPixel, A(1), 1); int i = 0, guard = 0; while (p && i < cnt && guard++ < 2000) { int k = (int)p->g("count"); if (p->v > 2.5) { p->px.assign(k * 3, 0); for (int q = 0; q < k * 3 && i * 3 + q < cnt * 3; q++) p->px[q] = (unsigned char)(d.buf[i * 3 + q] * d.bright / 255); } i += k; int nx = p->t[3]; Part* q = nullptr; if (nx >= 0) for (auto& z : m->sim->parts) if (z.kind == Kind::NeoPixel && !z.removed && z.t[1] == nx) q = &z; p = q; } return none; } throw Err{line, "NeoPixel has no function '" + s + "' in the simulator"}; }
        throw Err{line, cls + " has no function '" + s + "' in the simulator"};
    }
    void initGlobals() { devs.clear(); G.assign(gv.size(), Val()); sInit.assign(gv.size(), 0); Frame f(64); for (size_t i = 0; i < gv.size(); i++) if (!gv[i].isStatic || gv[i].t.k == Obj) G[i] = gv[i].init ? init(gv[i].t, *gv[i].init, f) : zero(gv[i].t); }
    void budget0() { m->budget = 1 << 30; fibOff([&] { initGlobals(); }); m->budget = 100; call("setup"); for (;;) { call("loop"); tick(20); } }
    template <class Fx> void fibOff(Fx fx) { Fiber* k = fib; fib = nullptr; fx(); fib = k; }
    void call(const char* n) { vector<Val> a; vector<Val*> r; callFn(fnId[n], a, r, 0); hold.clear(); refCells.clear(); }
};

// ------------------------------------------------------------------ microcontroller
Mcu::Mcu(Sim* s, const string& r) : sim(s), ref(r) {}
Mcu::~Mcu() { stop(); }
void Mcu::stop() { if (fib) fib.reset(); if (prog) prog->fib = nullptr; }
static string lineOf(const string& s, int n) { size_t p = 0; while (--n > 0) { p = s.find('\n', p); if (p == string::npos) return ""; p++; } size_t e = s.find('\n', p); string l = s.substr(p, e == string::npos ? e : e - p); size_t b = l.find_first_not_of(" \t"); while (!l.empty() && l.back() == '\r') l.pop_back(); return b == string::npos ? "" : l.substr(b); }
string Mcu::compile(const string& src) {
    auto np = std::make_unique<Program>(this); try { np->parse(src); np->m->budget = 1 << 30; np->initGlobals(); } catch (Err& e) { return error = "line " + std::to_string(e.line) + ": " + e.msg + "\n    " + lineOf(src, e.line); } catch (std::exception& e) { return error = string("compile failed: ") + e.what(); }
    stop(); prog = std::move(np); source = src; error.clear(); reset(); return "";
}
void Mcu::reset(bool cold) { stop(); pin.clear(); running = wasOn = started = halted = false; inIsr = false; sda = scl = -1; if (cold) { serial.clear(); input.clear(); resets = 0; } }
void Mcu::print(const string& s) { serial += s; if (serial.size() > 200000) serial.erase(0, 100000); if (onSerial) onSerial(s); }
void Mcu::power(bool on, double t) {
    if (on && !wasOn) { wasOn = true; startAt = t; } else if (!on && wasOn) { bool had = running; reset(); if (had) { resets++; print("[simulator] supply lost, chip switched off\n"); } return; }
    running = wasOn && prog && !halted && t - startAt > .02;       // 20 ms boot time
}
double Mcu::level(int g, double t) const { auto i = pin.find(g); if (i == pin.end()) return 0; auto& q = i->second; if (!q.pwm) return q.high; if (q.duty <= 0) return 0; if (q.duty >= 1) return 1; double f = std::min(q.freq, 1 / (10 * sim->dt)); return fmod(t * f, 1) < q.duty; }
bool Mcu::read(int g) {
    if (inIsr && g == isrPin) return isrLevel; Part* p = sim->find(ref); auto i = p->gpio.find(g); auto& q = pin[g]; if (i == p->gpio.end() || i->second < 0) return q.mode == OUT ? q.high : q.mode == UP; if (q.mode == OUT) return level(g, now) > .5;
    double v = sim->volts(i->second) - sim->volts(p->t[1]); bool b = q.last ? v > .35 * vdd : v > .6 * vdd; if (q.isr < 0) q.last = b; return b;
}
double Mcu::adcVolts(int g) { Part* p = sim->find(ref); auto i = p->gpio.find(g); return i == p->gpio.end() ? 0 : sim->volts(i->second) - sim->volts(p->t[1]); }
static void crash(Mcu* m, const Err& e) { m->print("[simulator] program stopped, line " + std::to_string(e.line) + ": " + e.msg + "\n"); m->error = "line " + std::to_string(e.line) + ": " + e.msg; }
void Mcu::edge(int g, double t, bool lv) {
    auto& q = pin[g]; (lv ? q.rise : q.fall) = t; if (q.isr < 0 || !running || !prog || inIsr) { q.last = lv; return; } q.last = lv; if (!(lv ? q.edge & 1 : q.edge & 2)) return;
    double keep = now; now = t; inIsr = true; isrPin = g; isrLevel = lv; prog->isrOps = 0; vector<Val> a; vector<Val*> r; int d = prog->depth; try { prog->callFn(q.isr, a, r, 0); } catch (Err& e) { crash(this, e); halted = true; } prog->depth = d; inIsr = false; now = std::max(keep, t);
}
void Mcu::run(double t0, double t1) {
    if (!running) return; now = std::max(t0, startAt);
    Part* p = sim->find(ref); for (auto& k : pin) if (k.second.isr >= 0 && p->gpio.count(k.first)) { int net = p->gpio[k.first]; bool direct = false; for (auto& s : sim->parts) if (!s.removed && ((s.kind == Kind::Remote && s.t[1] == net) || (s.kind == Kind::Signal && s.t[0] == net) || (s.kind == Kind::Sonar && s.t[2] == net))) direct = true; if (direct) continue; double v = sim->volts(net) - sim->volts(p->t[1]); bool b = k.second.last ? v > .35 * vdd : v > .6 * vdd; if (b != k.second.last) edge(k.first, t0, b); }
    if (halted) return;
    if (!fib) { prog->m = this; prog->depth = 0; fib.reset(new Fiber([this] { try { prog->budget0(); } catch (Killed&) {} catch (Err& e) { if (e.line == -1) { print("[simulator] ESP.restart()\n"); } else { crash(this, e); halted = true; } } catch (std::exception& e) { print(string("[simulator] program stopped: ") + e.what() + "\n"); halted = true; } })); prog->fib = fib.get(); }
    if (wake > t1 + 1e-12 && wake > t0) return;
    budget = std::max(20L, (long)((t1 - t0) * 12e6)); now = wake > t0 && wake <= t1 ? wake : t0; fib->resume();
    if (fib->done) { bool h = halted; fib.reset(); prog->fib = nullptr; if (!h) { pin.clear(); startAt = t1; wasOn = true; running = false; wake = 0; } else for (auto& k : pin) k.second = Pin(); }
}
string Mcu::global(const string& n) const { if (!prog) return ""; auto i = prog->gId.find(n); if (i == prog->gId.end() || i->second >= (int)prog->G.size()) return ""; const Val& v = prog->G[i->second]; if (v.k == Struct) { string o = "{"; for (size_t k = 0; k < v.o->a.size(); k++) { auto& x = v.o->a[k]; o += (k ? ", " : " ") + prog->sds[v.i].f[k].name + "=" + (x.k == I8 || x.k == Bool ? std::to_string(x.i) : x.k == Arr || x.k == Struct ? "..." : Program::S(x)); } return o + " }"; } if (v.k == Arr) { string o = "["; for (size_t k = 0; k < v.o->a.size() && k < 12; k++) o += (k ? ", " : "") + (v.o->a[k].k == Arr || v.o->a[k].k == Struct ? string("...") : Program::S(v.o->a[k])); return o + "]"; } if (v.k == Obj || v.k == Func || v.k == Ptr) return "..."; return v.k == I8 ? std::to_string(v.i) : Program::S(v); }
vector<std::pair<string, string>> Mcu::globals() const { vector<std::pair<string, string>> o; if (prog) for (auto& g : prog->gv) if (!g.isStatic && g.t.k != Obj) o.push_back({g.name, global(g.name)}); return o; }

string readSketch(const string& path, bool& ok) {
    namespace fs = std::filesystem; fs::path p = fs::u8path(path); std::error_code ec; fs::path dir = fs::is_directory(p, ec) ? p : p.parent_path(); string ext = p.extension().u8string();
    if (!fs::is_directory(p, ec)) { string s = readFile(path, ok); if (!ok) return s; bool real = s.find("loop") != string::npos && s.find("setup") != string::npos; if (real || ext != ".ino") return s; }
    vector<fs::path> h, c; for (auto& e : fs::directory_iterator(dir, ec)) { string x = e.path().extension().u8string(); if (x == ".h" || x == ".hpp") h.push_back(e.path()); else if (x == ".ino" || x == ".cpp") c.push_back(e.path()); } std::sort(h.begin(), h.end()); std::sort(c.begin(), c.end()); h.insert(h.end(), c.begin(), c.end());
    string o; for (auto& f : h) { bool k; o += "// ---- " + f.filename().u8string() + "\n" + readFile(f.u8string(), k) + "\n"; } ok = !h.empty(); return o;
}
