//! Commands and the TCP port.
use boardsim::control::Control;
use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
#[test]
fn commands_and_port() {
    let mut c = Control::new(); let r = c.exec("load \"../examples/rc-winde/RC-Winde.boardsim\""); assert!(r.contains("\"ok\":true") && !r.contains("problems"), "{r}");
    for (l, want) in [("run 1", "\"time\":1"), ("press SW1", "ok\":true"), ("run 1.5", "ok\":true"), ("part WINCH", "\"rpm\":16"), ("release SW1", "ok\":true"), ("net +3V3", "\"volts\":3.3"), ("var U3 cells", "\"4\""), ("set BATTERY v abc", "not a number"), ("press U4", "not a switch"), ("nonsense", "unknown command"), ("run -1", "between"), ("trace 0.01 2 VBAT", "\"VBAT\":["), ("add Resistor RX VBAT NEWNET", "ok\":true"), ("delete RX", "ok\":true"), ("delete U4", "no bench part")] { let a = c.exec(l); assert!(a.contains(want), "{l}: {a}"); }
    let Some(port) = (47800..47900).find(|p| c.listen(*p).is_ok()) else { panic!("no free port") };
    let t = std::thread::spawn(move || { let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap(); s.write_all(b"state\nevents on\nwatch NOPE\n").unwrap(); let mut r = BufReader::new(s.try_clone().unwrap()).lines(); let a: Vec<String> = (0..3).map(|_| r.next().unwrap().unwrap()).collect(); let mut w = TcpStream::connect(("127.0.0.1", port)).unwrap(); w.write_all(b"POST / HTTP/1.1\r\n\r\nset BATTERY on 0\n").unwrap(); let mut b = String::new(); let n = BufReader::new(w).read_line(&mut b).unwrap_or(0); (a, n) });
    while !t.is_finished() { c.poll(); std::thread::sleep(std::time::Duration::from_millis(2)); } let (a, n) = t.join().unwrap(); assert!(a[0].contains("RC-Winde") && a[1].contains("true") && a[2].contains("no such net"), "{a:?}"); assert_eq!(n, 0, "a web page must not get an answer"); assert!(c.sim.part("BATTERY").unwrap().on("on"));
}
