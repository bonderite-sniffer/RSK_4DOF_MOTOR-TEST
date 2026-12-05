# rs05_hal System Guide

A 4-joint test rig for RobStride **RS05** (EduLite 05) and **RS02** actuators. The motors are driven
from a PC, either directly through a CANable adapter or through an STM32H723 board with two CAN buses.

| # | Section | What's in it |
|---|---|---|
| 1 | [System map](#1-system-map) | how every piece of code connects, from GUI to motor |
| 2 | [List of commands](#2-list-of-commands) | CLI scripts, GUI controls, Python / MATLAB API, STM USB protocol, motor CAN frames |
| 3 | [How to connect and use](#3-how-to-connect-and-use) | wiring, setup, the three ways to run, step-by-step operation |
| 4 | [Disclaimers](#4-disclaimers) | safety, verification status, unconfirmed values |
| 5 | [How each code works](#5-how-each-code-works) | role and important functions of every file |
| A | [Appendix](#appendix) | where each setting lives, per-motor impedance, troubleshooting |

> The diagrams use **Mermaid**. They render on GitHub, and in VS Code with a Mermaid preview extension
> (e.g. *Markdown Preview Mermaid Support*). Without one, you'll see the diagram source as text.

More detail lives in:
- [python/canable/README.md](python/canable/README.md) (Indonesian),
  [MIT_GUIDE.md](python/canable/MIT_GUIDE.md) and [MULTI_GUIDE.md](python/canable/MULTI_GUIDE.md)
- [Firmware_Gateway/README.md](Firmware_Gateway/README.md) and
  [Firmware/CUBEMX_SETUP.md](Firmware/CUBEMX_SETUP.md) (pinout and clocks, Indonesian)
- [matlab/README_MATLAB.md](matlab/README_MATLAB.md) and [WORK_SUMMARY.md](WORK_SUMMARY.md)

---

## 1. System map

### 1.1 Everything, end to end

```mermaid
flowchart LR
    subgraph PC["PC"]
        direction TB
        subgraph UI["User tools"]
            GUI1["rs05_gui.py<br/>single-motor GUI"]
            GUI4["rs05_multi_gui.py<br/>4-motor GUI"]
            CLI1["rs05_canable_test.py<br/>single-motor CLI"]
            CLI4["rs05_multi.py<br/>4-motor CLI"]
            PROT["rs05_protocol.py<br/>protocol detect / switch"]
        end
        CTRL["rs05_controller.py<br/>Controller: 100 Hz safety supervisor<br/>FrictionTest, StepTest"]
        CAN["rs05_can.py<br/>RS05 motor class, MODELS, BusHub,<br/>scan / deep scan, open_bus"]
        subgraph BUSES["python-can bus backends"]
            SLCAN["slcan / gs_usb<br/>CANable driver"]
            STMBUS["rs05_stm.py<br/>StmBus, interface 'stm'"]
            VIRT["virtual bus"]
        end
        subgraph SIM["Simulation, no hardware"]
            FAKE["rs05_sim.py<br/>FakeRS05 motors"]
            EMU["rs05_stm_emu.py<br/>simulated STM, 'stm-sim'"]
        end
        subgraph LEG["STM-control tools, protocol v2"]
            HOST["rs05_host.py<br/>RS05Link"]
            TESTS["rs05_tests.py / live_plot.py / plot_log.py"]
            ML["MATLAB: RS05Link.m,<br/>RS05App.m, RS05Block.m"]
        end
    end

    subgraph STM["STM32H723, Firmware_Gateway"]
        direction TB
        USB["usb_link.c + link.c<br/>USB CDC, A5 5A framing, CRC16"]
        CMD["command.c<br/>CMD_* decoder, CFG keys"]
        GW["gateway.c<br/>USB to CAN bridge, watchdog"]
        MC["motor_ctrl.c<br/>500 Hz MIT / VEL / POS + safety"]
        CAL["calib.c<br/>zero, homing, set ID, save"]
        TM["telemetry.c<br/>telem, health, events"]
        RS["robstride.c<br/>frame build / decode, RS_MODELS"]
        CB["can_bus.c<br/>per-bus send / poll / scan"]
        MCP["mcp2515.c + spi_bus.c<br/>MCP2515 driver over SPI"]
        APP["app.c<br/>main loop + TIM6 tick"]
    end

    subgraph HW["CAN buses"]
        CAN1["CAN1: MCP2515 #1, SPI1<br/>J1, J2"]
        CAN2["CAN2: MCP2515 #2, SPI2<br/>J3, J4"]
        CANBENCH["single CAN bus<br/>up to 4 motors"]
    end

    GUI1 --> CTRL
    GUI4 --> CLI4
    CLI4 --> CTRL
    CLI1 --> CAN
    PROT --> BUSES
    CTRL --> CAN
    CAN --> BUSES
    SLCAN -- "mode A: CANable" --> CANBENCH
    STMBUS -- "mode B: USB, CMD_CAN_TX / EVT_CAN_RX" --> USB
    VIRT --> FAKE
    STMBUS -. "stm-sim" .-> EMU
    EMU --> FAKE
    TESTS --> HOST
    HOST -- "mode C: USB, CMD_POS / VEL / MIT" --> USB
    ML -- "mode C" --> USB

    APP --> CB
    APP --> CMD
    APP --> GW
    APP --> MC
    USB --> CMD
    CMD --> GW
    CMD --> MC
    CMD --> CAL
    MC --> CAL
    MC --> RS
    CAL --> RS
    MC --> TM
    TM --> USB
    GW --> CB
    GW --> USB
    RS --> CB
    CB --> MCP
    CB -- "every RX frame" --> GW
    CB -- "every RX frame" --> RS
    MCP --> CAN1
    MCP --> CAN2
```

### 1.2 The three ways to run it

```mermaid
flowchart LR
    subgraph A["A. Bench: CANable"]
        PA["Python tools"] -->|USB| CA["CANable v2"] -->|CAN| MA["motors"]
    end
    subgraph B["B. STM32 gateway, recommended"]
        PB["Python tools<br/>interface 'stm'"] -->|USB| SB["STM32: forwards frames<br/>in order + 300 ms watchdog"] -->|CAN1 / CAN2| MB["J1,J2 / J3,J4"]
    end
    subgraph C["C. STM32 standalone control"]
        PC2["rs05_tests.py / MATLAB"] -->|"USB setpoints, 100 Hz telemetry"| SC["STM32: 500 Hz control,<br/>soft limits, homing"] -->|CAN1 / CAN2| MC2["J1,J2 / J3,J4"]
    end
```

| | A. CANable | B. Gateway | C. STM control |
|---|---|---|---|
| Who runs the control loop | PC, 100 Hz | PC, 100 Hz | STM32, 500 Hz |
| Tools | `rs05_gui.py`, `rs05_multi_gui.py`, CLIs | the same tools, interface `stm` | `rs05_tests.py`, `live_plot.py`, MATLAB |
| Safety supervisor | Python | Python, plus the STM watchdog | STM32 |
| Practise without hardware | `--sim` | interface `stm-sim` | `Firmware/tests` (PC build) |

B and C run **the same firmware**. After reset the board is in C. When a Python `StmBus` connects it
switches the board to B (`CMD_GATEWAY`), and from then on the STM-side motion commands answer `BUSY`.

### 1.3 One MIT command, traced through mode B

```mermaid
sequenceDiagram
    participant G as GUI / Controller (100 Hz)
    participant R as RS05.mit()
    participant S as StmBus
    participant F as STM gateway.c
    participant M as Motor
    G->>R: set_mit(kp, kd, target)
    R->>S: python-can Message, type 1, 29-bit ID
    S->>F: CMD_CAN_TX over USB (bus, id, data)
    F->>M: MCP2515 sends on CAN1 or CAN2, in order
    M-->>F: type 2 feedback (pos, vel, torque, temp)
    F-->>S: EVT_CAN_RX batch (+ timestamp)
    S-->>R: decode with this motor's model scaling
    R-->>G: Feedback, then limit / wall / trip checks
    Note over S,F: heartbeat every 100 ms. Silence for more than 300 ms means STOP to every motor
```

---

## 2. List of commands

Run the Python commands from the activated venv (section 3.2).

### 2.1 Command-line scripts

**`python/canable/rs05_canable_test.py`: one motor, modes A and B**

Common options: `-p COM9`, `--iface slcan|gs_usb|stm`, `--id 0x7F`, `--host 0xFD`,
`--bitrate 1000000`, `-y` (skip confirmations). With no command it opens an interactive menu.

| Command | What it does | Key options |
|---|---|---|
| `scan` | finds motor IDs 1..127 | `--deep` (IDs 0..255 + stop probe), `--all-bitrates`, `--no-stop` |
| `monitor` | live position / speed / torque / iq / VBUS / temperature, motor off | `--log` |
| `params` | reads the important parameters | |
| `zero` | sets the current position as 0 | `--save` (to flash) |
| `stop` | stops the motor | `--clear` (clears faults) |
| `setid` | changes the motor's CAN ID | `--new N` |
| `speed` | velocity steps | `--vel 2 5 -5`, `--hold`, `--cur`, `--acc`, `--max-vel` |
| `pos` | position steps | `--mode pp\|csp`, `--deg 90 -90 0`, `--rel`, `--vmax`, `--cur`, `--dwell` |
| `mit` | MIT / impedance steps, or a spring hold | `--deg`, `--spring`, `--kp`, `--kd`, `--tff`, `--vmax`, `--time`, `--max-kp` |
| `current` | idle current draw, or current-mode steps (**lock the shaft**) | `--iq 0.3 0.6`, `--max-iq`, `--vel-guard` |

**`python/canable/rs05_multi.py`: 4 motors, headless**

| Command | What it does |
|---|---|
| `python rs05_multi.py -p COM9 --check-ids --ids 1 2 3 4` | ID check: one UID per ID, no stray IDs |
| `python rs05_multi.py -p COM9 --duration 60` | runs the plan in `rs05_multi_plan.json` for 60 s |
| options | `--iface slcan\|gs_usb\|stm\|stm-sim`, `--sim`, `--plan file.json`, `-y` |

**`python/canable/rs05_protocol.py`: is the motor speaking the private protocol?**

| Command | What it does |
|---|---|
| `python rs05_protocol.py -p COM9` | detects private / MIT / CANopen motors (`--all-bitrates`) |
| `python rs05_protocol.py -p COM9 --boot 15` | also listens for 15 s while you power-cycle |
| `python rs05_protocol.py -p COM9 --to-private mit --id 0x7F` | switches a motor back to private, then power-cycle it |
| `python rs05_protocol.py --sim mit` | practises against a simulated motor |

**GUIs**

| Command | |
|---|---|
| `python rs05_gui.py [--sim] [-p COM9] [--id 0x7F]` | single-motor GUI |
| `python rs05_multi_gui.py [--sim] [-p COM9]` | 4-motor GUI |

**`python/rs05_tests.py`: mode C (STM control)**

Common options: `-p COM8` (required), `--ids M1 M2 M3 M4` (**pass `--ids 1 2 3 4` for Firmware_Gateway**,
the default is `1 2 1 2`), `--soft-min/--soft-max` (deg), `--temp-max`. `-m 1 2` or `-m all` selects motors.

| Command | What it does | Key options |
|---|---|---|
| `info` | ping, ID scan, CAN health, VBUS | |
| `health` | CAN / SPI health counters | |
| `monitor` | live values, motors idle | |
| `setid` | changes one motor's CAN ID | `--motor 2 --new 2` |
| `zero` | zeroes at the current pose | `-m all` |
| `save` | saves the motor parameters to flash | `-m` |
| `disable` | stops the motors | `--clear` |
| `home` | hard-stop homing | `--dir -1\|1`, `--speed`, `--cur`, `--backoff` |
| `pos` | CSP position steps | `--targets 90 -90 45 -45`, `--vlim`, `--cur`, `--dwell` |
| `vel-sweep` | speed sweep (**motor spins**) | `--rpm 20 300 20`, `--cur`, `--i-understand-rotation` |
| `torque` | MIT torque steps (kp = 0) | `--steps 0.1 0.2`, `--kd`, `--both-dirs` |
| `mit` | MIT hold / spring | `--p`, `--v`, `--kp`, `--kd`, `--t`, `--duration` |
| `param` | reads / writes one motor parameter | `--motor 1 --read 0x701A`, `--write 0x7018 2.0` |

| Other scripts | |
|---|---|
| `python live_plot.py -p COM8 [--win 10] [--log f.csv]` | live plot of the 4 motors (mode C) |
| `python plot_log.py logs/<file>.csv` | plots a CSV from `rs05_tests.py` |

### 2.2 GUI controls

| Control | Where | What it does |
|---|---|---|
| **STOP / `Esc`** | both GUIs | stops every motor immediately |
| Connect / Scan IDs | top bar | Interface = `slcan`, `gs_usb`, `stm`, `stm-sim` or `sim` |
| Setup → A | `rs05_gui` | Zero (optionally save to flash) |
| Setup → B | `rs05_gui` | teach the joint MIN/MAX by hand, or tick *free shaft* |
| Setup → C | `rs05_gui` | **motor model (RS05/RS02)**, current limit, max temperature |
| Setup → D | `rs05_gui` | change CAN ID, deep scan, detect protocol |
| Tabs 2–6 | `rs05_gui` | Position, Velocity, **MIT / Impedance**, Friction, Tuning (step test + motor loop gains) |
| Plan table | `rs05_multi_gui` | one row per motor: ID, Model, mode, steps, limits, **Kp / Kd / Ramp**, End |
| Check IDs / Identify / RUN TEST / STOP ALL | `rs05_multi_gui` | ID check, wiggle a joint, run the plan, stop everything |

### 2.3 Python API

**`rs05_can.RS05`: one motor, modes A and B**
```python
from rs05_can import RS05, open_bus, MODE_SPEED, MODE_MIT
bus = open_bus("slcan", "COM9")          # or open_bus("stm", "COM8")
m = RS05(bus, motor_id=1); m.set_model("RS02")
m.set_mode(MODE_MIT); m.mit(p=0.0, v=0.0, kp=5.0, kd=0.3, t=0.0)
print(m.s.fb, m.read("iqf")); m.stop(); m.close(); bus.shutdown()
```
| Group | Methods |
|---|---|
| Motor | `enable()`, `stop(clear_fault)`, `set_zero()`, `save_params()`, `set_model()`, `active_report(on)` |
| Control | `set_mode(run_mode)`, `mit(p, v, kp, kd, t)`, `write(name, value)` |
| Read | `read(name)`, `request(name)`, `start_polling(hz)`, `wait_feedback()`, `s.fb` (latest feedback) |
| IDs | `get_id()`, `ping(id)`, `scan()`, `set_can_id(new)`; module-level `deep_scan()`, `deep_scan_bitrates()` |

**`rs05_controller.Controller`: one motor with safety**

`start_pos(kind)`, `set_pos_target(rad)`, `start_vel()`, `set_vel(v)`, `start_mit()`,
`set_mit(target, kp, kd, tff, ramp)`, `zero_here(save)`, `teach("min"|"max")`, `set_limits(lo, hi)`,
`stop(reason)`, `clear_faults()`.

**`rs05_host.RS05Link`: mode C** (motors numbered 1..4; `mask(1, 3)` selects M1 and M3)

| Group | Methods |
|---|---|
| Link | `ping()`, `get_health()`, `scan(bus_mask)`, `estop()`, `close()` |
| Config | `set_cfg(key, value)`, `set_motor_id(motor, id)`, `set_motor_model(motor, "RS05"\|"RS02")` |
| Motion | `pos(m, target, vel_lim, cur_lim)`, `vel(m, v, cur_lim, acc)`, `mit(m, p, v, kp, kd, t)`, `disable(m, clear_fault)` |
| Calibration | `zero_here(m)`, `home(m, dir, speed, cur_lim, backoff)`, `set_can_id(motor, new)`, `save_params(m)` |
| Parameters | `read_param(motor, index)`, `write_param(motor, index, value)` |
| Data | `latest`, `wait_telem()`, `collect(seconds)`, `start_log(path)` / `stop_log()`, `wait_event(code)` |

**MATLAB `RS05Link.m`: mode C.** It mirrors the Python names: `ping`, `setCfg`, `setMotorId`,
`setMotorModel`, `pos`, `vel`, `mit`, `disable`, `zeroHere`, `home`, `setCanId`, `saveParams`,
`readParam`, `history`, `startRecording` / `stopRecording`.

### 2.4 STM USB protocol (PC to STM32, protocol v3)

Framing: `A5 5A | type | len | payload | crc16`, little-endian. A motor mask uses bit 0 = M1 … bit 3 = M4.

| Command | Code | Payload | Reply |
|---|---|---|---|
| `CMD_PING` | 0x01 | — | `EVT_PONG` (FW version, rate, motor count) |
| `CMD_ESTOP` | 0x02 | — | stops everything |
| `CMD_HEARTBEAT` | 0x03 | — | no reply; feeds the watchdog |
| `CMD_SET_CFG` | 0x05 | `u8 key, f32 value` | ACK |
| `CMD_SCAN` | 0x06 | `u8 bus_mask` | `EVT_SCAN` |
| `CMD_GET_HEALTH` | 0x07 | — | `EVT_HEALTH` |
| `CMD_DISABLE` | 0x11 | `u8 mask, u8 clear_fault` | ACK |
| `CMD_POS` | 0x20 | `u8 mask, f32 target, vel_lim, cur_lim` (CSP) | ACK |
| `CMD_VEL` | 0x21 | `u8 mask, f32 vel, cur_lim, acc` | ACK |
| `CMD_MIT` | 0x22 | `u8 mask, f32 p, v, kp, kd, t` | ACK |
| `CMD_READ_PARAM` | 0x30 | `u8 motor, u16 index` | `EVT_PARAM` |
| `CMD_WRITE_PARAM` | 0x31 | `u8 motor, u16 index, u8 is_float, u32 raw` | ACK |
| `CMD_CALIB` | 0x40 | `u8 op, u8 mask, f32 a, b, c, d` | ACK + `EVT_EVENT` when done |
| `CMD_GATEWAY` | 0x50 | `u8 enable, u16 wd_ms` | ACK |
| `CMD_CAN_TX` | 0x51 | 1..8 × `{u8 bus, flags, dlc, u32 id, u8 data[8]}` | ACK only on error |

| `CMD_SET_CFG` key | # | Meaning |
|---|---|---|
| `TSCALE` | 1 | deprecated, accepted and ignored |
| `TELEM_DIV` | 2 | telemetry every N control ticks |
| `SOFTLIM_EN`, `POS_MIN`, `POS_MAX` | 3, 4, 5 | soft limits (rad) |
| `TEMP_MAX` | 6 | °C |
| `WD_MS` | 7 | host watchdog, 0 = off |
| `HOST_ID` | 10 | CAN host ID |
| `SAFE_KP`, `SAFE_KD` | 11, 12 | MIT gains used at a soft limit |
| `MOTOR_ID0..3` | 16..19 | CAN ID of motor index 0..3 (firmware table only) |
| `MOTOR_MODEL0..3` | 20..23 | model of motor index 0..3: 0 = RS05, 1 = RS02 (motor must be idle) |

| `CMD_CALIB` op | # | Arguments |
|---|---|---|
| `ZERO_HERE` | 1 | mask |
| `HOME` | 2 | a = dir ±1, b = speed rad/s, c = current A, d = backoff rad |
| `SET_CAN_ID` | 3 | exactly one motor in the mask, a = new ID |
| `SAVE` | 4 | mask |

The STM replies with `EVT_ACK` 0x80, `EVT_TELEM` 0x81, `EVT_SCAN` 0x82, `EVT_PARAM` 0x83,
`EVT_EVENT` 0x84, `EVT_PONG` 0x85, `EVT_HEALTH` 0x86, `EVT_CAN_RX` 0x87 and `EVT_GW_STATS` 0x88.
ACK status codes: 0 OK, −1 BAD_LEN, −2 BUSY, −4 BAD_ARG, −5 CAN_ERR, −6 UNKNOWN.

### 2.5 Motor CAN frames (RobStride private protocol)

29-bit ID = `type << 24 | data2 << 8 | target_id`, 1 Mbit/s.

| Type | Meaning | Type | Meaning |
|---|---|---|---|
| 0 | get ID (reply has the UID) | 7 | set CAN ID |
| 1 | MIT control (p, v, kp, kd, torque) | 17 / 18 | read / write parameter |
| 2 | feedback | 21 | fault frame |
| 3 / 4 | enable / stop | 22 | save to flash |
| 6 | set zero | 24 | active report on/off |

`run_mode` (0x7005): 0 MIT, 1 PP, 2 velocity, 3 current, 5 CSP.

---

## 3. How to connect and use

### 3.1 Hardware connections

| Connection | Detail |
|---|---|
| Motor power | 48 V PSU (RS05: 15–60 V). **Set the PSU current limit to 1–2 A** for bring-up |
| CAN wiring | CAN-H / CAN-L daisy-chained, **120 Ω termination at both ends of each bus** |
| Mode A | PC USB → CANable v2 (slcan firmware) → one CAN bus |
| Modes B / C | PC USB-C → STM32H723. SPI1 → MCP2515 #1 → CAN1 (J1, J2); SPI2 → MCP2515 #2 → CAN2 (J3, J4) |
| STM pins | MCP2515 CS / INT: PA4 / PC4 (CAN1), PD8 / PD9 (CAN2). SPI1 SCK PB3, MISO PA6, MOSI PA7. SPI2 SCK PA9, MISO PB14, MOSI PC1. Full table in [CUBEMX_SETUP.md](Firmware/CUBEMX_SETUP.md) |
| Joint IDs | J1..J4 = CAN ID 1..4. Every ID must be unique, across both buses too |

### 3.2 PC setup (once)

```powershell
cd rs05_hal
.venv\Scripts\Activate.ps1
pip install -r python\requirements.txt
cd python\canable
```

### 3.3 Practise first, with no hardware

```powershell
python rs05_gui.py --sim            # one simulated motor, hard stops at ±120°
python rs05_multi_gui.py --sim      # 4 simulated motors
# in either GUI, Interface = stm-sim practises the STM gateway path
```

### 3.4 Bring up each motor, one at a time (mode A)

1. Connect **one** motor. New motors are ID 127 (0x7F).
2. Run `python rs05_gui.py`, pick the CANable COM port and ID 0x7F, then **Connect**. If nothing answers,
   use Setup → D → *Deep scan*, or `python rs05_protocol.py -p COM9` to check the protocol.
3. **Setup → C:** set the **model** (RS05 or RS02), the current limit and the max temperature.
4. **Setup → D:** change the ID to the joint number. Repeat steps 1–4 for every motor.
5. Put the joint in its reference pose → **Setup → A → Zero**. Power-cycle and check the zero survived
   (if not, zero with *save to flash*).
6. **Setup → B:** move the joint by hand to each end and press *Set MIN / MAX here*.
7. Test in this order: Position → Velocity → **MIT** (start with the *Soft spring* preset) → Friction.
   The MIT test protocol is in [MIT_GUIDE.md](python/canable/MIT_GUIDE.md).

### 3.5 All 4 motors (mode A or B)

1. `python rs05_multi_gui.py`, with Interface `slcan` (CANable) or `stm` (STM COM port).
2. Fill in the plan table: one row per motor, including **Model** and, for `mit` rows, **Kp / Kd / Ramp**.
3. **Connect → Check IDs** (it must PASS), then **Identify** to see which joint is which.
4. Set the joint limits (MIN / MAX by hand, or Free).
5. **RUN TEST.** Press **STOP ALL / Esc** at any time. The report and CSV go to `logs/multi_*`.

### 3.6 Using the STM32 board

**Flash the firmware once:**
1. Copy `Firmware_Gateway/Core/Inc/*` and `Core/Src/*` into the CubeIDE project (a copy of TA_4DOF).
   See [Firmware_Gateway/README.md §2](Firmware_Gateway/README.md).
2. In [app_config.h](Firmware_Gateway/Core/Inc/app_config.h), set `APP_MOTOR_IDS`, `APP_MOTOR_BUS`,
   **`APP_MOTOR_MODELS`** and `MCP2515_OSC_HZ` (match your crystal).
3. Build, then flash with the ST-Link. The board appears as a USB COM port.

**Mode B (recommended):** use any tool from 3.4 and 3.5 with Interface **`stm`** and the STM's COM port
(CLI: `--iface stm -p COM8`).

**Mode C:**
```powershell
cd rs05_hal\python
python rs05_tests.py -p COM8 --ids 1 2 3 4 info
python rs05_tests.py -p COM8 --ids 1 2 3 4 zero -m all
python rs05_tests.py -p COM8 --ids 1 2 3 4 mit -m 1 --kp 5 --kd 0.3
python live_plot.py -p COM8
```
```python
from rs05_host import RS05Link, mask
with RS05Link("COM8") as L:
    L.set_motor_model(3, "RS02")               # J3 is an RS02 (motor must be idle)
    L.set_cfg("POS_MIN", -1.5); L.set_cfg("POS_MAX", 1.5)
    L.mit(mask(1), p=0.0, kp=5.0, kd=0.3)      # soft J1
    L.mit(mask(3), p=0.0, kp=30.0, kd=1.0)     # stiff J3
    L.disable(mask(1, 3))
```
MATLAB: run `RS05App`, or use `RS05Link` / `RS05Block` in Simulink (see `matlab/README_MATLAB.md`).

**Watch it live** in CubeIDE (Debug → Live Expressions): `g_motor[i]`, `g_live`, `g_gw`,
`g_can[0..1].mcp.st`, `g_app.loop_count`.

---

## 4. Disclaimers

> **Read this before you power the motors.**

1. **This is not a safety system.** The joint limits, virtual walls, watchdogs and trips are software
   protection for a test bench. They are not certified, and they can fail: bugs, a frozen PC, a lost USB
   link, wrong configuration. **Keep the PSU switch within reach** and set a PSU current limit.
2. **Real-hardware status.** The Python tools have been verified on the simulator and the STM emulator
   only. `Firmware_Gateway` compiles, but it has **not yet run on the board**. The defaults (gains,
   thresholds, limits) are starting points, not tuned values.
3. **Unconfirmed values (VERIFY).**
   - The RS02 current limit of **23 A** is from memory of the RS02 manual. Check it.
   - The CAN frames for type 7 (set ID) and type 22 (save to flash) are taken from other RobStride
     manuals.
   - The CANopen "switch to private" frame.
4. **Motor model.** If you use the wrong model (RS05 vs RS02), torque and speed are scaled wrongly, so
   commands and limits are wrong too. Set the model for every motor before you enable it.
5. **The CAN hardware is out of spec.** The MCP2515 modules have 8 MHz crystals, and 1 Mbit/s is out of
   spec at that clock. It works on a short bench bus; for a real robot, fit 16 MHz crystals.
6. **iq is not PSU current.** The current shown is the motor's phase (q-axis) current.
7. **Changing ID, protocol or flash** (set ID, protocol switch, save to flash) changes the motor
   permanently. Do these with one motor on the bus, while it is stopped.
8. Only `Firmware_Gateway` has per-motor RS05 / RS02 support. The older `Firmware/` tree does not.
9. Always check against the official RobStride manuals. This project is provided as-is, for coursework
   and research, with no warranty.

---

## 5. How each code works

### 5.1 Firmware (`Firmware_Gateway/Core`)

**Main loop** ([app.c](Firmware_Gateway/Core/Src/app.c)). `app_init()` runs once from `main.c`; `app_loop()` runs forever.
1. `can_bus_poll(0/1)`: drain both MCP2515s. Every frame goes to `rs_on_frame()` and, in gateway mode,
   to `gw_on_rx()`.
2. `command_poll()`: decode USB commands.
3. `gw_poll()`: gateway TX queues, RX batches, watchdog.
4. `mc_tick()` at 500 Hz, timed by TIM6 (1 kHz, `HAL_TIM_PeriodElapsedCallback`).
5. `can_bus_health_update()` at 10 Hz, then `usb_link_poll()` to push queued frames to USB.

| File | Role | Important functions |
|---|---|---|
| [app_config.h](Firmware_Gateway/Core/Inc/app_config.h) | all board / setup constants | `APP_MOTOR_BUS`, `APP_MOTOR_IDS`, `APP_MOTOR_MODELS`, `APP_CTRL_HZ`, `MCP2515_OSC_HZ`, `APP_GW_WD_MS` |
| [robstride.c](Firmware_Gateway/Core/Src/robstride.c) | motor protocol + motor table `g_motor[]` | `RS_MODELS[]` (RS05 / RS02 ranges), `rs_lim(i)`, `rs_set_model()`; `rs_make_mit()` scales p / v / kp / kd / τ to u16; `rs_on_frame()` decodes feedback, parameter replies and faults; `rs_enable/stop/set_zero/read/write_f32/set_can_id/save` |
| [motor_ctrl.c](Firmware_Gateway/Core/Src/motor_ctrl.c) | mode C controller | `mc_cmd_pos/vel/mit()` check each motor's limits and set the mode; `mc_enter_run_mode()` (stop → run_mode → enable); `step_motor()` sends the mode's frame each tick, applies the soft limits (switching MIT to `safe_kp/kd`), and stops on offline / over-temperature / fault; `mc_tick()` also runs the host watchdog and the `g_live` mirror. Passive while the gateway is on |
| [calib.c](Firmware_Gateway/Core/Src/calib.c) | calibration state machines | `calib_start()`: zero + verify, hard-stop homing (seek → stall → zero → back off → zero → hold), set CAN ID with verification, save to flash; `calib_step()` runs each tick |
| [gateway.c](Firmware_Gateway/Core/Src/gateway.c) | mode B: USB ↔ CAN bridge | `gw_set()` turns it on/off; `gw_cmd_can_tx()` queues host frames per bus; `feed_bus()` sends the next frame only when the MCP2515 is idle (keeps the order); `gw_on_rx()` batches RX frames with a µs timestamp; `gw_stop_all()` is used by the watchdog / E-stop |
| [command.c](Firmware_Gateway/Core/Src/command.c) | USB command decoder | `command_execute()` checks each command's length, refuses motion while the gateway is on, and dispatches; `set_cfg()` handles every CFG key, including the motor model |
| [telemetry.c](Firmware_Gateway/Core/Src/telemetry.c) | MCU → PC messages | `tm_tick()` (100 Hz telemetry), `tm_send_ack/event/param/pong/health()` |
| [can_bus.c](Firmware_Gateway/Core/Src/can_bus.c) | per-bus CAN layer | `can_bus_send()`, `can_bus_send_ordered()` (waits until the TX buffers are free), `can_bus_poll()`, `can_bus_scan()`, health counters; also the µs clock (`app_micros`) |
| [mcp2515.c](Firmware_Gateway/Core/Src/mcp2515.c) | MCP2515 register driver | `mcp2515_init()` (bit timing from `MCP2515_OSC_HZ`), `mcp2515_send/recv()`, `mcp2515_service_errors()`, counters |
| [mcp2515_diag.c](Firmware_Gateway/Core/Src/mcp2515_diag.c) | boot self-test | `mcp2515_diag_run()` → `g_diag[]` in Live Expressions |
| [spi_bus.c](Firmware_Gateway/Core/Src/spi_bus.c) | SPI with chip select | `spi_xfer()` |
| [link.c](Firmware_Gateway/Core/Src/link.c) / [usb_link.c](Firmware_Gateway/Core/Src/usb_link.c) | framing and USB CDC | `link_encode()`, `link_parser_feed()` (CRC16); `usb_link_rx_isr()` is called from `usbd_cdc_if.c`; TX FIFO + `usb_link_poll()` |
| [protocol.h](Firmware_Gateway/Core/Inc/protocol.h) | the PC ↔ STM contract | every `CMD_*`, `EVT_*`, `CFG_*` and packed struct. Keep it in sync with `rs05_host.py`, `rs05_stm.py` and `RS05Link.m` |

### 5.2 Python, modes A and B (`python/canable`)

| File | Role | Important functions / classes |
|---|---|---|
| [rs05_can.py](python/canable/rs05_can.py) | protocol library, the base of everything | `MODELS` (RS05 / RS02 ranges); `RS05`, which runs a receive thread and decodes feedback with `u2f_fb()` (corrects the motor's truncation bias) and has the commands from 2.3; `BusHub` (several motors share one bus); `open_bus()` (slcan / gs_usb / stm / virtual); `deep_scan()` |
| [rs05_controller.py](python/canable/rs05_controller.py) | safety supervisor and tests | `JointConfig` (per-motor settings, saved to `rs05_gui_config.json`); `Controller`: a 100 Hz loop that clamps targets, brakes before limits, adds the MIT damping zone and virtual wall (`WALL_KP/KD`), and trips on overshoot / lost feedback / fault / temperature; `FrictionTest` (sweep + `τ = Fc·sign(ω) + B·ω` fit + breakaway); `StepTest` (rise time, overshoot, settling) |
| [rs05_gui.py](python/canable/rs05_gui.py) | single-motor Tkinter GUI (`App`) | the tabs from 2.2; live plot; `MIT_PRESETS`; CSV recording |
| [rs05_multi.py](python/canable/rs05_multi.py) | 4-motor engine + CLI | `MotorPlan` (one row), `MultiRig` (one Controller per motor on a shared bus), `check_ids()`, `identify()`, `MultiTest` (runs all plans at 50 Hz, collects stats, writes the report) |
| [rs05_multi_gui.py](python/canable/rs05_multi_gui.py) | 4-motor GUI (`MultiApp`) | plan table, Check IDs, RUN TEST, STOP ALL |
| [rs05_stm.py](python/canable/rs05_stm.py) | `StmBus`: the STM32 as a python-can bus | handshake + `CMD_GATEWAY`; heartbeat thread; `route()` learns each ID's channel (unknown IDs go to both); `send()` → `CMD_CAN_TX`; `stats_text()` |
| [rs05_protocol.py](python/canable/rs05_protocol.py) | protocol detective | `probe()` (private / MIT / CANopen probes), `switch_to_private()` |
| [rs05_canable_test.py](python/canable/rs05_canable_test.py) | single-motor CLI | the commands in 2.1; CSV logs; safety caps (`--max-*`) |
| [rs05_sim.py](python/canable/rs05_sim.py) | `FakeRS05` | simulated motor with inertia, friction, hard stops, and its internal MIT / PP / CSP / velocity / current loops |
| [rs05_stm_emu.py](python/canable/rs05_stm_emu.py) | `StmEmulator` | emulates the gateway firmware over a fake serial port with two virtual buses (`stm-sim`) |

### 5.3 Python and MATLAB, mode C

| File | Role | Important functions |
|---|---|---|
| [rs05_host.py](python/rs05_host.py) | `RS05Link` library | serial thread + `FrameParser`; heartbeat at 20 Hz; telemetry decoded into `latest`; the methods in 2.3 |
| [rs05_tests.py](python/rs05_tests.py) | bench test CLI | the commands in 2.1; Ctrl+C = E-stop |
| [live_plot.py](python/live_plot.py) / [plot_log.py](python/plot_log.py) | plotting | live 4-motor plot / CSV plots |
| [RS05Link.m](matlab/RS05Link.m) | MATLAB library | the same protocol as `rs05_host.py`; `history()`, recording |
| [RS05App.m](matlab/RS05App.m) | MATLAB GUI (programmatic `uifigure`) | connect, modes, plots, settings |
| [RS05Block.m](matlab/RS05Block.m) / `build_rs05_model.m` | Simulink System block | inputs enable / mode / mask / MIT / vel / pos; outputs pos, vel, torque, temperature, iq per motor |

---

## Appendix

### A.1 Where each setting lives

| Setting | Modes A / B (Python) | Mode C (STM) |
|---|---|---|
| Motor model | GUI Setup → C, or the plan *Model* column (`rs05_gui_config.json`) | `APP_MOTOR_MODELS`, or `set_motor_model()` / `setMotorModel()` |
| CAN ID | GUI Setup → D (changes the motor) | `APP_MOTOR_IDS` / `set_motor_id()` (table only); `rs05_tests.py setid` (changes the motor) |
| Bus per joint | learned by `StmBus` | `APP_MOTOR_BUS` |
| Joint limits | GUI Setup → B | `POS_MIN`, `POS_MAX`, `SOFTLIM_EN` |
| Current limit | GUI Setup → C, plan *I lim* | `CMD_POS` / `CMD_VEL` argument (checked against the model's max) |
| Max temperature | GUI Setup → C | `TEMP_MAX` (default 75 °C) |
| Watchdog | 300 ms (`APP_GW_WD_MS`) | `WD_MS` (default 500 ms) |

### A.2 Per-motor impedance (Kp / Kd)

MIT mode is impedance control: `τ = Kp·(p_des − p) + Kd·(v_des − v) + τ_ff`, computed inside the motor.

| Where | How |
|---|---|
| Single-motor GUI | tab 4 sliders and presets. Saved per ID (`mit_kp`, `mit_kd`) |
| Multi-motor GUI / CLI | Kp / Kd / Ramp columns, one row per motor |
| Python | `Controller.set_mit(kp=, kd=)` per motor, or `RS05.mit()` |
| Mode C | one `CMD_MIT` per motor with a single-bit mask: `L.mit(mask(1), kp=5, kd=0.3)` |
| Overridden near limits | Python wall Kp ≥ 40 / Kd ≥ 1.5; STM `SAFE_KP` / `SAFE_KD` (8 / 0.4, global) |

The motor loop gains (`loc_kp`, `spd_kp`, `spd_ki`, GUI tab 6) only affect PP / CSP / velocity, **not MIT**.

### A.3 Troubleshooting

| Symptom | Fix |
|---|---|
| Motor doesn't answer the scan | deep scan; `rs05_protocol.py` (stuck in MIT / CANopen?); termination; bitrate |
| Two UIDs for one ID | duplicate ID: re-ID one motor while it is alone on the bus |
| RS02 torque about 3× too small | model left as RS05 |
| Motion refused | joint limits not taught (or tick *free shaft*) |
| `BUSY` from the STM | the gateway is on, or the motor isn't idle |
| `BAD_ARG` on POS / VEL | speed or current above that motor's model limit |
| no-ACK / RX overflow on the STM | 8 MHz crystals → fit 16 MHz and set `MCP2515_OSC_HZ 16000000u` |
| ±0.085 rad/s spikes at rest | one encoder count; normal |
| Zero lost after power-cycle | zero again with *save to flash* |
