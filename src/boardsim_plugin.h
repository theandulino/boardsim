/* BoardSim plugin interface (plain C, works from C, C++, Rust, ...).
   Build a shared library, put it into the folder "plugins" next to the program, or load it in the Hooks tab.
   Every function below is optional. Export the ones you need. */
#ifndef BOARDSIM_PLUGIN_H
#define BOARDSIM_PLUGIN_H
#ifdef _WIN32
#define BS_EXPORT __declspec(dllexport)
#else
#define BS_EXPORT __attribute__((visibility("default")))
#endif
#ifdef __cplusplus
extern "C" {
#endif
typedef struct BsApi {
    int version;                                                    /* 1 */
    double (*time)(void);                                           /* simulated seconds */
    int (*net)(const char* name);                                   /* net number, -1 if missing */
    double (*volts)(int net);
    void (*inject)(int net, double amps);                           /* push current into a net for the next step */
    double (*measure)(const char* ref, char what);                  /* 'v' volts, 'i' amps, 'w' watts, 't' temperature */
    double (*get)(const char* ref, const char* key);                /* part parameter */
    int (*set)(const char* ref, const char* key, double value);     /* returns 1 on success */
    const char* (*command)(const char* line);                       /* any control command, answer is JSON */
    void (*log)(const char* text);
} BsApi;

/* void bs_init(const BsApi* api);                   once after loading
   void bs_step(double time, double dt);             after every simulation step
   void bs_serial(const char* mcu, const char* text) when a sketch prints
   void bs_part(const char* ref, int n, const double* volts, double* amps, const double* params, double dt);
        behaviour of parts of type "Plugin": set amps[k] to the current flowing INTO terminal k. params = a, b, c.
        It is called several times per step to find a stable solution, so keep time-dependent state in bs_step.
        Do not call the api from here: the circuit is being solved (the Rust version answers 0).
   void bs_exit(void); */
#ifdef __cplusplus
}
#endif
#endif
