// Everything that hooks into the simulator: text commands, TCP port and plugins.
#pragma once
#include "sim.h"
#include <deque>
struct Control {
    Sim& sim; bool running = true; double speed = 1; std::deque<std::string> log;
    explicit Control(Sim& s); ~Control();
    std::string exec(const std::string& line);          // one command, answer is one line of JSON
    void afterLoad();                                   // call after a board was loaded
    std::string listen(int port);                       // empty text = ok; only reachable from this computer
    void closePort(); int port() const { return portNo; } int clients() const { return (int)cl.size(); }
    void poll();                                        // serve connections, call often
    std::string loadPlugin(const std::string& path); void loadPluginFolder(const std::string& dir); void unloadPlugins();
    std::vector<std::string> pluginNames() const;
    void say(const std::string& s);
private:
    struct Client { long long fd; std::string in, out; bool events = false; std::vector<std::pair<int, double>> watch; };
    struct Plug { std::string name; void* h; void (*step)(double, double); void (*serial)(const char*, const char*); void (*part)(const char*, int, const double*, double*, const double*, double); void (*exit)(); };
    std::vector<Client> cl; std::vector<Plug> plugs; long long srv = -1; int portNo = 0; bool inStep = false;
    void hook(); void event(const std::string& json); void sendNow(Client& c);
};
std::string jsonStr(const std::string& s);
