// Example plugin: writes a CSV log, switches the winch off at 60 C, and adds a simple thermistor chip.
//   Windows:  x86_64-w64-mingw32-g++ -shared -static -O2 -o example.dll example.cpp
//   Linux:    g++ -shared -fPIC -O2 -o example.so example.cpp
#include "../src/boardsim_plugin.h"
#include <cmath>
#include <cstdio>
#include <cstring>
static const BsApi* api; static FILE* csv; static double next;

extern "C" BS_EXPORT void bs_init(const BsApi* a) { api = a; csv = fopen("boardsim_log.csv", "w"); if (csv) fprintf(csv, "time;vbat;motor_amps;driver_temp\n"); api->log("example plugin loaded, logging to boardsim_log.csv"); }
extern "C" BS_EXPORT void bs_step(double t, double) {
    if (t < next && next - t < 1) return; next = t + 0.01;                       // 100 lines per second
    if (csv) fprintf(csv, "%.4f;%.3f;%.3f;%.1f\n", t, api->volts(api->net("VBAT")), api->measure("WINCH", 'i'), api->measure("U4", 't'));
    static bool off = false; if (!off && api->measure("U4", 't') > 60) { off = true; api->command("set BATTERY on 0"); api->log("example plugin: U4 above 60 C, battery disconnected"); }
}
extern "C" BS_EXPORT void bs_serial(const char* mcu, const char* text) { if (strstr(text, "Gestoppt")) { char b[200]; snprintf(b, sizeof b, "example plugin saw on %s: %.120s", mcu, text); api->log(b); } }
// Part type "Plugin": a = resistance at 25 C, b = beta, c = temperature. Terminals 1 and 2.
extern "C" BS_EXPORT void bs_part(const char*, int n, const double* v, double* i, const double* p, double) { if (n < 2 || p[0] <= 0) return; double r = p[0] * exp(p[1] * (1 / (p[2] + 273.15) - 1 / 298.15)); i[0] = (v[0] - v[1]) / r; i[1] = -i[0]; }
extern "C" BS_EXPORT void bs_exit() { if (csv) fclose(csv); csv = nullptr; }
