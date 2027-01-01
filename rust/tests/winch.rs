//! Runs the real winch firmware on the real board file.
use boardsim::sim::Sim;
#[test]
fn winch() {
    let mut s = Sim::new(); let e = s.load_setup("../examples/rc-winde/RC-Winde.boardsim").unwrap(); assert!(e.is_empty(), "{e}"); let t0 = std::time::Instant::now();
    fn set(s: &mut Sim, p: &str, k: &str, v: f64) { assert!(s.part(p).unwrap().set(k, v)); } fn rpm(s: &Sim) -> f64 { s.parts[s.find("WINCH").unwrap()].s[0] } fn var(s: &Sim, n: &str) -> String { s.mcus[0].global(n).unwrap() }
    s.run(1.0); assert!((s.net_volts("+3V3") - 3.3).abs() < 0.05, "3.3 V rail {}", s.net_volts("+3V3")); assert_eq!(var(&s, "cells"), "4");
    set(&mut s, "SW3", "on", 1.0); s.run(2.5); set(&mut s, "SW3", "on", 0.0); s.run(0.3); set(&mut s, "REMOTE", "key", 1.0); s.run(0.5); set(&mut s, "REMOTE", "key", 0.0); s.run(0.5); set(&mut s, "REMOTE", "key", 2.0); s.run(0.5); set(&mut s, "REMOTE", "key", 0.0); s.run(2.5); println!("{}", s.mcus[0].hw.borrow().serial); assert!(var(&s, "cfg").contains("codeIn=5913624"), "remote not learned: {}", var(&s, "cfg"));
    set(&mut s, "REMOTE", "key", 1.0); s.run(1.5); assert!(rpm(&s) > 1000.0, "runs in"); let vm = s.net_volts("MOT_A") - s.net_volts("MOT_B"); assert!((vm - 11.1).abs() < 0.4, "motor {vm} V"); set(&mut s, "REMOTE", "key", 0.0); s.run(1.0); assert!(rpm(&s).abs() < 1.0);
    set(&mut s, "REMOTE", "key", 2.0); s.run(1.5); assert!(rpm(&s) < -1000.0, "runs out"); set(&mut s, "WINCH", "jam", 1.0); s.run(1.0); assert_eq!(var(&s, "running"), "0", "stall shutdown"); set(&mut s, "WINCH", "jam", 0.0); set(&mut s, "REMOTE", "key", 0.0); s.run(0.5);
    s.mcus[0].hw.borrow_mut().input += "endschalter=1\n"; s.run(0.2); set(&mut s, "ENDSTOP", "on", 1.0); set(&mut s, "REMOTE", "key", 1.0); s.run(1.0); assert!(rpm(&s).abs() < 1.0, "limit switch"); set(&mut s, "REMOTE", "key", 0.0); set(&mut s, "ENDSTOP", "on", 0.0);
    s.mcus[0].hw.borrow_mut().input += "rc=1\n"; s.run(0.3); set(&mut s, "RC_RECEIVER", "on", 1.0); set(&mut s, "RC_RECEIVER", "pulse", 1900.0); s.run(1.0); assert!(rpm(&s) > 1000.0, "RC in"); set(&mut s, "RC_RECEIVER", "pulse", 1500.0); s.run(0.5); assert!(rpm(&s).abs() < 1.0, "RC centre"); set(&mut s, "RC_RECEIVER", "on", 0.0);
    set(&mut s, "BATTERY", "v", 12.9); s.run(0.5); set(&mut s, "REMOTE", "key", 1.0); s.run(2.5); assert_eq!(var(&s, "running"), "0", "low battery"); set(&mut s, "REMOTE", "key", 0.0);
    set(&mut s, "BATTERY", "v", -16.0); s.reset(); s.run(0.5); assert!(s.net_volts("VBAT").abs() < 1.5 && s.part("BATTERY").unwrap().i.abs() < 0.01, "reverse polarity");
    set(&mut s, "BATTERY", "on", 0.0); set(&mut s, "USB", "on", 1.0); s.reset(); s.run(1.0); assert!((s.net_volts("+3V3") - 3.3).abs() < 0.05 && s.net_volts("VBAT") < 1.0, "USB only");
    set(&mut s, "USB", "on", 0.0); set(&mut s, "BATTERY", "on", 1.0); set(&mut s, "BATTERY", "v", 16.0); s.part("C1").unwrap().shorted = true; s.rebuild(); s.reset(); s.run(1.0); assert!(s.part("F1").unwrap().blown, "short blows the fuse"); println!("hard steps {}, {:.1} s", s.hard, t0.elapsed().as_secs_f64());
}
