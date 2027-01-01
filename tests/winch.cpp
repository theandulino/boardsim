// Runs the real winch firmware on the real board file.
#include "../src/sim.h"
#include "../src/ino.h"
#include <cstdio>
#include <cmath>
#include <chrono>
static int bad=0;static void run(Sim&s,double t){double e=s.time+t;while(s.time<e-1e-12)s.step();}
#define WANT(n,c) do{bool o=(c);if(!o)bad++;printf("%s %s\n",o?"ok  ":"FAIL",n);}while(0)
int main(int c,char**v){Sim s;std::string e=s.loadSetup(v[1]);printf("%s",e.c_str());WANT("setup loads and firmware compiles",e.empty());
 auto V=[&](const char*n){return s.volts(s.board.net(n));};Mcu*m=s.mcu("U3");auto P=[&](const char*r)->Part&{return *s.find(r);};
 auto key=[&](double k){P("REMOTE").p["key"]=k;};auto st=[&](const char*w){printf("  %6.2fs %-16s VBAT %.2f 3V3 %.3f VIN5 %.2f motor %.2f V %.2f A %.0f rpm | U4 %.0fC cells=%s fault=%s run=%s duty=%s amps=%s\n",s.time,w,V("VBAT"),V("+3V3"),V("VIN_5"),V("MOT_A")-V("MOT_B"),P("WINCH").i,P("WINCH").s0*9.549,P("U4").temp,m->global("cells").c_str(),m->global("fault").c_str(),m->global("running").c_str(),m->global("duty").c_str(),m->global("amps").c_str());};
 auto t0=std::chrono::steady_clock::now();run(s,1);st("boot");WANT("3.3 V rail",fabs(V("+3V3")-3.3)<.05);WANT("detects 4S",m->global("cells")=="4");
 P("SW3").p["on"]=1;run(s,2.5);P("SW3").p["on"]=0;run(s,.3);key(1);run(s,.5);key(0);run(s,.5);key(2);run(s,.5);key(0);run(s,2.5);printf("%s",m->serial.c_str());WANT("remote learned",m->global("cfg").find("codeIn=5913624")!=std::string::npos);
 key(1);run(s,1.5);st("key A");WANT("motor runs in",P("WINCH").s0>1000);double vm=V("MOT_A")-V("MOT_B");WANT("average motor voltage limited to 11.1 V",fabs(vm-11.1)<.4);key(0);run(s,1);st("released");WANT("stops when released",fabs(P("WINCH").s0)<1);
 key(2);run(s,1.5);st("key B");WANT("motor runs out",P("WINCH").s0<-1000);P("WINCH").p["jam"]=1;run(s,1);st("jammed");WANT("stall shutdown",m->global("running")=="0"&&fabs(P("WINCH").i)<.1);P("WINCH").p["jam"]=0;key(0);run(s,.5);
 m->input="status\n";run(s,.2);printf("%s",m->serial.substr(m->serial.size()>330?m->serial.size()-330:0).c_str());m->input="endschalter=1\n";run(s,.2);P("ENDSTOP").p["on"]=1;key(1);run(s,1);WANT("limit switch blocks pulling in",fabs(P("WINCH").s0)<1);key(0);P("ENDSTOP").p["on"]=0;m->input="rc=1\n";run(s,.3);
 auto&rc=P("RC_RECEIVER");rc.p["on"]=1;rc.p["pulse"]=1900;run(s,1);st("RC 1900us");WANT("RC receiver pulls in",P("WINCH").s0>1000);rc.p["pulse"]=1500;run(s,.5);WANT("RC centre stops",fabs(P("WINCH").s0)<1);rc.p["on"]=0;
 P("BATTERY").p["v"]=12.9;run(s,.5);key(1);run(s,2.5);st("empty battery");WANT("low battery shutdown",m->global("running")=="0");key(0);
 P("BATTERY").p["v"]=-16;s.reset();run(s,.5);st("reversed");WANT("reverse polarity is blocked",fabs(V("VBAT"))<1.5&&fabs(P("BATTERY").i)<.01);
 P("BATTERY").p["v"]=0;P("BATTERY").p["on"]=0;P("USB").p["on"]=1;s.reset();run(s,1);st("USB only");WANT("runs from USB",fabs(V("+3V3")-3.3)<.05&&V("VBAT")<1);
 P("USB").p["on"]=0;P("BATTERY").p["on"]=1;P("BATTERY").p["v"]=16;P("C1").shorted=true;s.rebuild();s.reset();run(s,1);WANT("short blows the fuse",P("F1").blown);for(auto&w:s.warnings())printf("  warning: %s\n",w.c_str());
 double w=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();printf("%ld steps, %.1fx real time (last part), hard steps %ld\n%d failed\n",s.steps,0/w,s.hardSteps,bad);printf("wall %.1f s\n",w);return bad!=0;}
