# Hardware-in-the-loop demo

The laptop flies the 6-DOF parafoil, the wind and the sensors in simulation. A
NodeMCU (ESP8266) runs the merged algorithm and pulls two brake lines with
servos. Every 50 ms the laptop sends the board what the GPS, compass and gyro
would read; the board answers with a steering command.

| File | What it is |
|---|---|
| `brain/brain.h` | The merged algorithm in C++: heading fusion, the two skid-aware filters and their Bayes weights, the wind forecast, the lag prediction, the out-and-back weave. No Arduino calls. |
| `brain/brain.ino` | The NodeMCU program: serial link, two servos, a self-test at power-up. |
| `host/host.cpp` | `brain.h` built for a laptop, same protocol on stdin/stdout, for testing without a board. |
| `hil.py` | The laptop side: physics, sensors, live display, and the published EKF on the same drop for comparison. |

## Parts and wiring

Two SG90 servos, a micro-USB data cable, a mini breadboard and eight jumper
wires (4 male–female, 4 male–male).

| From | To |
|---|---|
| D5 | left servo, orange |
| D6 | right servo, orange |
| VU (USB 5 V) | breadboard 5 V row; both servo reds |
| G | breadboard ground row; both servo browns |

## Run

1. Arduino IDE: open `brain/brain.ino`, board **NodeMCU 1.0 (ESP-12E Module)**,
   CPU Frequency **160 MHz**, upload. The servos pull left, then right.
2. Close the Serial Monitor. `python -m pip install pyserial`, then
   `python hil.py --board` (or `--board COM5`).
3. Without a board: `python hil.py`.

Options: `--drop N` (0–149, the held-out seed set 1; default 50, where both
algorithms land near their median miss), `--gusty`, `--speed 2`, `--log run.csv`.

## What has been checked

- With the laptop brain, `hil.py` lands exactly where `sixdof.simulate6` lands
  (`tests/test_model.py`, `Demo`).
- `host.cpp` built in double precision makes the same steering decision as the
  Python at every step. Built in float, as on the board, it lands where the
  Python lands on all 300 held-out drops (steady and gusty, seed set 1):
  median 4.49 m steady, 5.32 m gusty. Rerun with
  `python check_port.py PATH/TO/brain_float.exe`; the last run is
  `figures/port_check_run.log`.
- `brain.ino` compiles for the NodeMCU with no warnings (37% of RAM;
  `figures/port_compile_run.log`).

`paper_figures.py` draws the demonstrator figure in the synopsis (SVG sources in
`figures/`, PNGs in `../figures/`).

Not yet checked: the program running on a real NodeMCU, and its time per step.
The display shows that time live.
