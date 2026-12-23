# AGENTS.md — AI Coding Agent Guide for `robotics-forklift`

This file gives AI coding agents the architecture, hardware constraints, protocols, and verification rules needed to work safely and effectively on this repository.

---

## 1. Project Overview

This repository controls a LEGO Mindstorms EV3 running **`ev3dev-stretch`** from a Windows/Linux PC over a **Bluetooth PAN** TCP connection using **newline-delimited JSON (`\n`)**.

There are two independent, self-contained control stacks in this repo:

1. **G1 Forklift Stack (`forklift/`) — Primary**
   - **EV3 Agent:** `forklift/ev3_forklift_lab.py` (connects outbound to PC TCP port `50009`).
   - **PC Server & Bridge:** `forklift/pc_forklift_lab.py` (TCP server on `0.0.0.0:50009`, Flask web server on `127.0.0.1:5001`).
   - **Web UIs:**
     - `/` → `forklift/templates/forklift.html` (4-motor inspection lab, relative angle jogs, hold-to-run, release/coast, drive trim, live 4 Hz telemetry).
     - `/sequences` → `forklift/templates/sequences.html` (calibrated pick/lift/carry/place sequence builder, presets, live encoders, instant E-STOP).

2. **EV3 Car / AI Console Stack (`ev3/`, `pc/`, `templates/`)**
   - **EV3 Agent:** `ev3/ev3_agent.py` (connects outbound to PC TCP port `50008`).
   - **PC Server & Bridge:** `pc/app.py` + `pc/bridge.py` + `pc/protocol.py` + `pc/nlp.py` + `pc/speech.py` (TCP server on `192.168.0.2:50008`, Flask web server on `127.0.0.1:5000`).
   - **Web UIs:** `/` (`index.html`), `/chat` (`chat.html`), `/phone` (`phone.html`), `/gestures` (`gestures.html`).

---

## 2. Critical Constraints (DO NOT VIOLATE)

### EV3 Python 3.5 Compatibility
- Both **`forklift/ev3_forklift_lab.py`** and **`ev3/ev3_agent.py`** run on **`ev3dev-stretch` (Python 3.5)**.
- **NEVER** use Python 3.6+ syntax in EV3 scripts:
  - No f-strings (`f"..."`) — use `"...".format(...)`.
  - No variable type annotations (`x: int = 0`).
  - No walrus operator (`:=`).
  - No `from __future__ import annotations`.
- Both scripts are automatically checked via AST inspection in `tests/test_forklift_lab.py` and `tests/test_protocol_bridge.py`. Always run the test suite after editing EV3 files.

### Line Endings on EV3
- Windows edits may introduce CRLF (`\r\n`), which breaks `#!/usr/bin/env python3` on Linux/ev3dev.
- When deploying via SCP, always normalize to LF:
  ```powershell
  scp .\forklift\ev3_forklift_lab.py robot@192.168.0.1:/home/robot/ev3_forklift_lab.py
  ssh robot@192.168.0.1 "sed -i 's/\r$//' /home/robot/ev3_forklift_lab.py && chmod u+x /home/robot/ev3_forklift_lab.py"
  ```

### Mechanical & Safety Rules (G1 Forklift)
- **Port A (`MediumMotor`, Lift carriage):** Crank-and-link mechanism, **non-self-locking**. Default stop action is **`hold`** so the carriage does not drop under load. Keep jog speeds conservative (default `15%`, capped at `60%`).
- **Port D (`MediumMotor`, Gripper jaws):** Dual 24T gears. Default stop action is **`hold`** with **`stall_protect=True`** (grace period `STALL_GRACE_SEC = 0.18s`) so closing onto an object stops safely without burning out the motor.
- **Ports B & C (`LargeMotor`, Left & Right drive):** Default stop action is **`brake`**. Straight driving (`drive_action` forward/backward) uses:
  - **Soft-start ramp** (`SOFT_START_SEC = 0.20s`, starting at 45% speed) to prevent front-wheel slip.
  - **Closed-loop encoder sync** (`DEFAULT_SYNC_KP = 0.30`) proportional controller comparing `delta_b` and `delta_c * (left_ratio / right_ratio)`.
  - **Left/right trim ratios** (`left_ratio`, `right_ratio`, range `0.5..1.5`) tunable live via `set_drive_config`.
- **Watchdogs & E-STOP:**
  - Continuous `motor_run` and `drive` commands have a watchdog timeout (default `0.35s`) so a dropped network packet or released button never causes a runaway motor.
  - `stop` (port `"all"` or omitted) immediately cancels active sequences (`_sequence_cancel` event), active drive actions, jogs, and continuous runs.
  - On agent exit/disconnect, `ForkliftAgent` releases all motors (`coast`).

### Dependencies & Secrets
- PC code intentionally uses minimal dependencies: **only `flask`** (`requirements.txt`); HTTP calls in `pc/nlp.py` and `pc/speech.py` use Python stdlib `urllib.request`.
- **NEVER** commit `.env` (contains `GEMINI_API_KEY` / `CHATGPT_API_KEY`). Use `.env.example` for documentation.
- **NEVER** commit large video files (`demos/` is gitignored).

---

## 3. Protocol Reference (JSON-Lines TCP)

Every message is a single compact UTF-8 JSON object terminated by `\n`. The EV3 initiates the TCP connection to the PC server and sends a `hello` message.

### G1 Forklift Protocol (`forklift/ev3_forklift_lab.py` ↔ `forklift/pc_forklift_lab.py`, TCP `:50009`)

**PC → EV3:**
- `{"type": "ping", "id": "..."}` → `pong`
- `{"type": "get_info", "id": "..."}` → `info` (state, 4-motor snapshots, `drive_config`)
- `{"type": "set_drive_config", "id": "...", "left_ratio": 0.985, "right_ratio": 1.0, "encoder_sync": true, "soft_start": true, "sync_kp": 0.3}` → `ack`
- `{"type": "motor_jog", "id": "...", "port": "A"|"B"|"C"|"D", "degrees": 60, "speed": 15, "stop_action": "hold"|"brake"|"coast", "stall_protect": true}` → `ack`, then `jog_done` (`reason`: `completed` | `stalled` | `timeout` | `stopped` | `preempted` | `released`)
- `{"type": "motor_run", "id": "...", "port": "A"|"B"|"C"|"D", "speed": 20, "timeout": 0.35, "stop_action": "...", "stall_protect": true}` → `ack` (watchdog auto-stops after `timeout`; emits `event: stall_stop` if stalled)
- `{"type": "motor_release", "id": "...", "port": "A"|"B"|"C"|"D"|"all"}` → `ack` (sets `coast`)
- `{"type": "reset_encoders", "id": "...", "port": "A"|"B"|"C"|"D"|"all"}` → `ack`
- `{"type": "drive", "id": "...", "left": 25, "right": 25, "timeout": 0.35}` → `ack` (continuous B+C tank drive with watchdog)
- `{"type": "drive_action", "id": "...", "action": "forward"|"backward"|"turn_left"|"turn_right", "speed": 25, "duration"?: 1.2, "rotations"?: 1.0, "turn_degrees"?: 90}` → `ack`, then `done` (`reason`: `completed` | `timeout` | `stopped` | `preempted`)
- `{"type": "stop", "id": "...", "port"?: "all"|"drive"|"A"|"B"|"C"|"D", "stop_action"?: "brake"|"hold"|"coast"}` → `ack`
- `{"type": "beep", "id": "...", "freq": 650, "duration_ms": 110}` → `ack`
- `{"type": "quit", "id": "..."}` → `ack` (coasts all motors and exits)

**EV3 → PC:** `hello`, `ack`, `info`, `pong`, `done`, `jog_done`, `event` (`stall_stop`), `telemetry` (4 Hz), `error`.

### Forklift PC REST API (`forklift/pc_forklift_lab.py`, HTTP `:5001`)
- `GET /` — Motor Inspection Lab UI
- `GET /sequences` — Movement Sequences UI
- `GET /api/status` — `{status, messages, sequence}`
- `POST /api/ping`, `GET /api/info`, `POST /api/beep`
- `POST /api/motor/jog`, `POST /api/motor/run`, `POST /api/motor/release`, `POST /api/motor/reset`
- `POST /api/drive`, `POST /api/drive_action`, `POST /api/drive_config`
- `POST /api/sequence/run` — Runs a list of steps (`pause`, `drive_action`, `motor_jog`, `motor_release`, `beep`, `stop`) in a background `SequenceRunner` thread
- `POST /api/stop` — Instant stop (also sets `_sequence_cancel`)
- `POST /api/raw` — Send arbitrary JSON protocol command

### EV3 Car Protocol (`ev3/ev3_agent.py` ↔ `pc/bridge.py`, TCP `:50008`, HTTP `:5000`)
- Supports `ping`, `get_info`, `set_config` (`ticks_per_turn_degree`), `drive`, `action` (including `stop_on_color` for `INPUT_3`), `stop`, `reset_encoders`, `set_telemetry`, `beep`, `quit`.
- `pc/app.py` adds `/api/nl`, `/api/chat`, `/api/chat/reset`, `/api/transcribe`, `/api/tts`.

---

## 4. Development & Verification Commands

```powershell
# Run full test suite (loopback TCP bridges, sequence runner, NLP, Flask UI, Py3.5 AST checks)
python -m unittest discover -s tests -v

# Start G1 Forklift PC server
python -m forklift.pc_forklift_lab

# Start EV3 Car PC server
python -m pc.app
```

When adding new features to `forklift/`:
1. Keep `forklift/ev3_forklift_lab.py` strictly Python 3.5 compatible and non-blocking inside the 50 Hz `select` loop.
2. Add or update loopback tests in `tests/test_forklift_lab.py` using `FakeForkliftHardware`.
3. Verify `python -m unittest discover -s tests -v` passes completely before finishing.
