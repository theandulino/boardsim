// Runs Arduino C++ sketches: parser, interpreter and the simulated microcontroller.
#pragma once
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
class Sim; struct Program; struct Fiber;

// Reads a sketch: a single file, or a folder / .ino with all .ino, .cpp and .h files next to it.
std::string readSketch(const std::string& path, bool& ok);

struct Mcu {
    enum Mode { IN, OUT, UP, DOWN };
    struct Pin { Mode mode = IN; bool high = false, pwm = false; double duty = 0, freq = 1000; int bits = 8; int isr = -1, edge = 0; bool last = false; double rise = -1, fall = -1; };
    Mcu(Sim* s, const std::string& ref); ~Mcu();
    Sim* sim; std::string ref; std::map<int, Pin> pin;
    std::string source, error, serial;        // serial: everything the sketch printed
    std::string input;                        // characters waiting for Serial.read()
    std::map<std::string, std::string> flash; // Preferences / EEPROM, survives a reset
    bool running = false; double vdd = 0; int resets = 0;
    std::function<void(const std::string&)> onSerial;
    std::string compile(const std::string& src);
    void reset(bool cold = false);
    void power(bool on, double t);
    void run(double t0, double t1);
    void edge(int gpio, double t, bool level);
    double level(int gpio, double t) const;
    std::string global(const std::string& name) const;   // value of a global variable as text
    std::vector<std::pair<std::string, std::string>> globals() const;
    // used by the interpreter
    double now = 0, until = 0, wake = 0; int isrPin = -1; bool isrLevel = false;
    double startAt = 0; long budget = 0; bool inIsr = false; bool halted = false;
    int sda = -1, scl = -1;                   // I2C pins, set by Wire.begin
    bool read(int gpio); double adcVolts(int gpio); void print(const std::string& s);
private:
    std::unique_ptr<Program> prog; std::unique_ptr<Fiber> fib; bool wasOn = false, started = false;
    void stop();
};
