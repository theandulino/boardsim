use boardsim::part::Kind;
use boardsim::sim::Sim;
fn sim(s: &str, t: f64) -> Sim { let mut m = Sim::new(); m.blank("t"); let e = m.load_text(s); assert!(e.is_empty(), "{e}"); m.reset(); m.run(t); m }
fn near(name: &str, v: f64, want: f64, tol: f64) { assert!((v - want).abs() <= tol, "{name}: {v}, expected {want}"); println!("ok {name} {v:.5}"); }
#[test]
fn physics() {
    let rc = "add Battery B A GND\nset B v 10\nadd Resistor R1 A M\nset R1 r 1000\nadd Resistor R2 M GND\nset R2 r 3000\nadd Capacitor C M GND\nset C c 1e-5\n"; near("RC after 1 tau", sim(rc, 7.5e-3).net_volts("M"), 7.5 * (1.0 - (-1.0f64).exp()), 0.02); near("divider", sim(rc, 0.1).net_volts("M"), 7.5, 0.002);
    let s = sim("add Battery B A GND\nset B v 5\nadd Resistor R A L\nset R r 220\nadd LED D L GND\n", 1e-3); near("LED current", s.parts[2].i, s.parts[1].i, 1e-6);
    let mut s = Sim::new(); s.blank("t"); s.load_text("add Battery B A GND\nset B v 10\nadd Inductor L A M\nset L l 1e-3\nset L r 0.0001\nadd Resistor R M GND\nset R r 10\n"); s.dt = 1e-6; s.reset(); s.run(1e-4); near("RL after 1 tau", s.parts[2].i, 1.0 - (-1.0f64).exp(), 0.01);
    let s = sim("add Battery B A GND\nset B v 12\nadd Resistor R A C\nset R r 1000\nadd Resistor RB I B1\nset RB r 10000\nadd Battery V I GND\nset V v 3.3\nadd NPN Q B1 C GND\n", 1e-3); near("NPN saturated", s.net_volts("C"), 0.05, 0.1); near("NPN Vbe", s.net_volts("B1"), 0.7, 0.1);
    let mut s = sim("add Battery B A GND\nset B v 12\nadd Resistor R A D\nset R r 100\nadd NMOS Q G D GND\nset Q ron 0.03\nadd Battery V G GND\nset V v 10\n", 1e-3); near("NMOS on", s.net_volts("D"), 0.12 * 0.03, 0.0005); s.part("V").unwrap().set("v", 0.0); s.run(1e-3); near("NMOS off", s.net_volts("D"), 12.0, 0.01);
    near("Zener", sim("add Battery B A GND\nset B v 12\nadd Resistor R A Z\nset R r 470\nadd Zener D GND Z\nset D vz 5.1\n", 1e-3).net_volts("Z"), 5.1, 0.2);
    near("op amp gain 10", sim("add Battery B A GND\nset B v 12\nadd OpAmp U P M O A GND\nadd Battery V P GND\nset V v 1\nadd Resistor R1 O M\nset R1 r 9000\nadd Resistor R2 M GND\nset R2 r 1000\n", 1e-3).net_volts("O"), 10.0, 0.05);
    let s = sim("add Battery B A GND\nset B v 12\nadd LDO U A O GND -\nset U vout 5\nadd Capacitor C O GND\nset C c 1e-5\nadd Load L O GND\nset L amp 0.2\n", 0.01); near("LDO", s.net_volts("O"), 5.0, 0.05); near("LDO heat", s.parts[1].watts, 1.4, 0.05);
    let mut s = sim("add Battery B A GND\nset B v 12\nset B r 0.001\nadd Motor M A GND\n", 1.0); near("motor speed", s.parts[1].s[0], (12.0 - 0.004 / 0.0058 * 1.2) / 0.0058, 5.0); s.parts[1].set("jam", 1.0); s.run(0.05); near("motor stall", s.parts[1].i, 10.0, 0.05);
}
fn sketch(src: &str) -> String { let mut s = Sim::new(); s.blank("t"); s.load_text("add Battery B V GND\nset B v 3.3\nadd MCU U V GND -\n"); if let Err(e) = s.upload("U", src) { return e; } s.reset(); s.run(0.3); let o = s.mcus[0].hw.borrow().serial.clone(); o }
#[test]
fn sketches() {
    for (name, src, want) in [
        ("integer maths", "void setup(){int a=7/2;uint8_t b=250;b+=10;uint32_t c=0;c-=1;int16_t d=40000;Serial.printf(\"%d %d %u %d %d\",a,b,c,d,-7%3);}void loop(){}", "3 4 4294967295 -25536 -1"),
        ("float", "float f=1.0/3;void setup(){Serial.println(f,4);Serial.print(3*1.5f);Serial.print(5/2.0);}void loop(){}", "0.3333\n4.502.50"),
        ("arrays, loops", "int sq(int x){return x*x;}int a[5]={1,2,3,4,5};void setup(){int s=0;for(int i=0;i<5;i++){if(i==3)continue;s+=sq(a[i]);}int j=0;while(true){if(++j>9)break;}Serial.print(s);Serial.print('x');Serial.print(j);}void loop(){}", "39x10"),
        ("references, structs", "struct P{int x=3;float y=1.5;int sum(){return x+(int)y;}};P p;void inc(int&a){a++;}bool get(int&o){o=42;return true;}void setup(){inc(p.x);int q;if(get(q))Serial.printf(\"%d %d %d\",p.x,q,p.sum());}void loop(){}", "4 42 5"),
        ("struct arrays, nested", "struct S{int id;bool on;};S s[2]={{1,false},{7,true}};void setup(){S c=s[1];c.id=9;for(auto&x:s)if(x.on)x.id+=1;Serial.printf(\"%d %d\",s[1].id,c.id);int m[2][3]={{1,2,3},{4,5,6}};Serial.print(m[1][2]);}void loop(){}", "8 96"),
        ("switch, enum, macros", "#define TWICE(x) ((x)*2)\nenum S{A,B=5,C};void setup(){S s=C;switch(s){case A:Serial.print(0);break;case C:Serial.print(TWICE(C)+1);default:Serial.print(\"d\");}\n#if defined(ESP32) && 1>0\nSerial.print(\"esp\");\n#else\nerror here\n#endif\n}void loop(){}", "13desp"),
        ("String", "void setup(){String s=\"ab=\";s+=12;s+=\",\"+String(3.14159,2);Serial.print(s);Serial.print(s.indexOf('='));Serial.print(s.substring(3).toInt());if(s.startsWith(\"ab\"))Serial.print('!');}void loop(){}", "ab=12,3.14212!"),
        ("char buffer, pointer", "char b[20];void setup(){snprintf(b,sizeof(b),\"%05.1f|%-3d|%02X\",3.14159,7,10);Serial.print(b);int x=5;int*p=&x;*p=9;Serial.print(x);}void loop(){}", "003.1|7  |0A9"),
        ("static, millis, delay", "void setup(){}void loop(){static int n=0;n++;delay(50);if(n==3)Serial.print(millis()/10);}", "17"),
        ("lambda, ranged for", "void setup(){auto f=[](int a){return a*2;};int v[]={1,2,3};int s=0;for(int x:v)s+=f(x);Serial.print(s>5?\"big\":\"small\");}void loop(){}", "big"),
        ("restart", "int n=0;void setup(){Serial.print(\"boot \");}void loop(){delay(100);ESP.restart();}", "boot [simulator] ESP.restart()\nboot"),
        ("error line", "void setup(){\n int a=1\n int b;}\nvoid loop(){}", "line 2"), ("unknown function", "void setup(){\n fooBar(3);}\nvoid loop(){}", "'fooBar' is not known"), ("crash", "int a[3];void setup(){int i=5;a[i]=1;}void loop(){}", "outside the array"), ("recursion", "int f(int a){return f(a+1);}void setup(){f(1);}void loop(){}", "stack overflow"), ("division", "void setup(){int z=0;Serial.print(5/z);}void loop(){}", "division by zero"),
    ] { let o = sketch(src); assert!(o.contains(want), "{name}: got {o:?}"); println!("ok {name}"); }
}
#[test]
fn screens_and_sensors() {
    let mut s = Sim::new(); let e = s.load_setup("../examples/sensor-station/Sensor-Station.boardsim").unwrap(); assert!(e.is_empty(), "{e}"); s.part("HC-SR04").unwrap().set("cm", 123.0); s.part("DHT22").unwrap().set("temp", 21.3); s.part("POT").unwrap().set("pos", 0.5); s.run(1.5);
    let o = s.mcus[0].hw.borrow().serial.clone(); println!("{}", o.lines().last().unwrap_or("")); assert!(o.contains("21.3 C  45 %  123 cm"), "{o}"); let get = |n: &str| &s.parts[s.find(n).unwrap()]; assert!(get("OLED").px.iter().map(|c| *c as u32).sum::<u32>() > 400); let lcd = String::from_utf8_lossy(&get("LCD").px[..32]).into_owned(); assert!(lcd.starts_with("Light "), "{lcd}"); assert!(lcd[16..].starts_with("Servo"), "{lcd}"); assert!((get("SERVO").s[0] - 95.0).abs() < 3.0, "{}", get("SERVO").s[0]); assert_eq!(get("STRIP").px.len(), 24); assert!(s.warnings().is_empty(), "{:?}", s.warnings());
}
#[test]
fn demo_boards() {
    let Ok(d) = std::fs::read_dir("/usr/share/kicad/demos") else { return };
    for f in d.flatten().flat_map(|d| std::fs::read_dir(d.path()).into_iter().flatten().flatten()).map(|f| f.path()).filter(|p| p.extension().is_some_and(|e| e == "kicad_pcb")) {
        let mut s = Sim::new(); s.load(&f.to_string_lossy()).unwrap(); let vcc = ["VBAT", "+5V", "VCC", "+3V3", "+12V", "VBUS"].iter().find_map(|n| s.board.net(n)); if let (Some(v), g) = (vcc, s.gnd) { let i = s.add_bench(Kind::Battery, "SUPPLY", &[Some(v), g]); s.parts[i].set("v", 5.0); } s.reset(); s.run(0.02); assert!(s.v.iter().all(|x| x.is_finite() && x.abs() < 1e4)); println!("ok {} unknown {} of {}, hard {}", s.board.name, s.parts.iter().filter(|p| p.kind == Kind::Unknown).count(), s.parts.len(), s.hard);
    }
}
