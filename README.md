Supported on Linux and macOS. On Windows, use WSL2.

## Run ngspice platform

Install ngspice with its shared-library development files before building
(`brew install ngspice` on macOS, `sudo apt install libngspice0-dev` on Ubuntu/WSL2).

```
mkdir -p ./build
cd ./build
cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON ..
make
./ngspice_platform
```

### Two nodes and fault injection

The ngspice platform simulates two test benches, A and B, joined by a tie line.
Each runs its own copy of the library, and they coordinate over a simulated
LoRa radio (60 ms per message). When one loses its source, the other feeds its
critical load through the tie.

```
./ngspice_platform --scenario ../scenarios/a_outage.txt
```

A scenario file lists timed changes, one per line: `<time_s> <target> <value>`.

| Target | Value |
| --- | --- |
| `a.source`, `b.source` | fraction of normal voltage (1 = healthy, 0 = dead) |
| `a.load1`, `a.load2`, `b.load1`, `b.load2` | resistance in ohms (24 = normal 0.5 A) |
| `radio` | fraction of radio messages lost (0 = perfect, 1 = link down) |

See `docs/WALKTHROUGH.md` for how the code works.

## Run Arduino platform

Requires `arduino-cli` with the `arduino:avr` core, and `simavr` to emulate
(`brew tap osx-cross/avr && brew install simavr` on macOS, `sudo apt install simavr` on Ubuntu/WSL2).
The sketch also needs the LoRa library: `arduino-cli lib install LoRa@0.8.0`.

```
cd ./build
make arduino_hello                                  # build
make arduino_emulate                                # run in simavr (Ctrl-C to quit)
cmake -DARDUINO_PORT=/dev/cu.usbmodemXXXX ..        # port from `arduino-cli board list`
make arduino_upload                                 # flash a real board
```
