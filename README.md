# BoardSim

A desktop simulator for circuit boards. Open a KiCad board, connect a supply, and watch voltages, currents and heat on the real copper while your Arduino/ESP32 sketch runs on the simulated chip.

![2D view](docs/board-2d.png)
![3D view](docs/board-3d.png)
![Sensors and displays](docs/sensors.png)

There are two versions with the same features, the same setup files and the same hooks:

| Version | Folder | Interface |
|---|---|---|
| C++ | [`src`](src) | Dear ImGui |
| Rust | [`rust`](rust) | egui |

## What it does

- **Opens KiCad boards** (`.kicad_pcb`, KiCad 5 to 10). Boards from Eagle, Altium or EasyEDA work after importing them into KiCad.
- **Recognises parts** from reference, value, footprint and pin names: resistors, capacitors, inductors, diodes, LEDs, Zener/TVS, MOSFETs, transistors, fuses, linear and switching regulators, op amps, half bridges, ESP32/ESP8266/Arduino and others. For anything else, pick a model and its pins in the Parts tab.
- **Solves the circuit over time** and shows voltage, current, power and temperature. It warns about hot parts, short circuits, capacitors above their rating and pins above their supply.
- **Runs Arduino C++**: paste or open a sketch, press Upload, use the serial monitor, watch global variables. Interrupts, PWM, ADC and timing are simulated.
- **2D and 3D view** of the board. Press buttons and flip switches directly on it: hold to press, right click to lock.
- **Displays and sensors**: OLED 128x64, character LCD, DHT, DS18B20, BME280, HC-SR04, potentiometer, light sensor, NTC, motion sensor, servo, buzzer, NeoPixel, 433 MHz remote, RC pulse source.
- **Hooks**: plugins (C interface), a local control port, and a command line mode.

## Start

Get the Windows zip from [Releases](../../releases). If there is none yet, open the newest run under [Actions](../../actions) and download it from the artifacts (needs a GitHub login). Unpack it and run `BoardSim.exe`. It opens the winch controller example. Drop a `.kicad_pcb`, `.boardsim`, `.ino` or `.dll` onto the window to open it.

| Key | Action |
|---|---|
| Ctrl + / Ctrl - / Ctrl 0 | bigger, smaller, normal interface |
| F11 | full screen |
| Ctrl Enter | upload the code |
| Mouse wheel, drag | zoom, move (2D) or rotate (3D), Shift + drag moves in 3D |

Wide windows show the bench controls in their own column.

## Build

### C++

```
cmake -S . -B build
cmake --build build -j
ctest --test-dir build
```

Dear ImGui and GLFW are downloaded automatically. Linux needs the X11 and OpenGL development packages. To build for Windows from Linux, add `-DCMAKE_TOOLCHAIN_FILE=mingw.cmake`.

### Rust

```
cd rust
cargo build --release
cargo test --release
```

The program is `rust/target/release/boardsim`. It needs OpenGL 3.

![Rust version](docs/rust-version.png)

## Hook into it

**Control port.** Switch it on in the Hooks tab or start with `--listen 7777`. It accepts connections from the same computer only. Send one command per line, get one line of JSON back:

```python
import socket, json
f = socket.create_connection(("127.0.0.1", 7777)).makefile("rw")
def cmd(line):
    f.write(line + "\n"); f.flush()
    return json.loads(f.readline())
cmd("press SW1")
print(cmd("net VBAT"), cmd("part WINCH"))
```

`help` lists all commands. After `events on` or `watch NET`, lines with an `event` field arrive between the answers. Any program running on your computer can use the port while it is open.

**Command line.** `BoardSim --headless board.boardsim` reads the same commands from standard input. Useful for automatic tests.

**Plugins.** A shared library that exports functions from [`boardsim_plugin.h`](src/boardsim_plugin.h). See [`plugins/example.cpp`](plugins/example.cpp): it logs to CSV, reacts to temperature and adds a thermistor model. Files in the folder `plugins` next to the program load at start. Plugins are native code with full access to your computer, so load only ones you trust. The same plugin files work with both versions.

## Setup files

A `.boardsim` file next to the board stores what is connected to it, changed parts and the sketch. It is plain text, see [`examples`](examples).

## Limits

- This is a functional simulation with simplified part models. It does not replace measuring a real board, and it does not cover signal integrity, radio, EMI or precise thermal behaviour.
- Switching regulators and motor bridges are averaged. Their ripple is not shown.
- Sketches are interpreted from source. Compiled `.bin` files do not run. Templates, class constructors, direct register access, WiFi, Bluetooth and FreeRTOS tasks are not supported. Displays and sensors work through the common Arduino libraries, not through raw I2C.
- A net that is connected only through a switched off diode can float to the voltage behind it, because leakage is simulated and no load pulls it down.
- Traces and planes count as ideal connections. Their resistance is not calculated.
- 3D parts are simplified shapes, not the KiCad 3D models.

Third-party software: see [THIRD_PARTY.md](THIRD_PARTY.md) for C++ and [rust/THIRD_PARTY.txt](rust/THIRD_PARTY.txt) for Rust.
