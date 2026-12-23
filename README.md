# LEGO EV3 Forklift & PC Control Suite (`robotics-forklift`)

PC-powered bidirectional JSON-lines TCP control stack for a LEGO Mindstorms EV3 (`ev3dev-stretch`) over Bluetooth PAN.

Includes:
1. **G1 EV3 Forklift Motor Lab & Sequence Runner** (`forklift/`) — 4-motor control (lift, gripper, left/right drive), encoder sync, soft-start, stall protection, trim calibration, and multi-step pick-and-place sequences.
2. **EV3 Car Console** (`ev3/` + `pc/` + `templates/`) — differential-drive car control with floor color sensor, web console, AI natural-language chat, voice STT/TTS, phone controller, and hand-gesture control.

---

## Repository Structure

```text
├── forklift/                      # G1 EV3 Forklift stack (primary)
│   ├── ev3_forklift_lab.py        # EV3 brick agent (Python 3.5, connects to PC :50009)
│   ├── pc_forklift_lab.py         # PC TCP bridge + Flask web server (:5001)
│   └── templates/
│       ├── forklift.html          # Motor Inspection Lab UI (/)
│       └── sequences.html         # Movement Sequences & Presets UI (/sequences)
├── ev3/
│   └── ev3_agent.py               # EV3 Car brick agent (Python 3.5, connects to PC :50008)
├── pc/                            # PC server for EV3 Car stack
│   ├── app.py                     # Flask web console & REST API (:5000)
│   ├── bridge.py                  # TCP JSON-lines bridge server
│   ├── protocol.py                # Shared message builders/parsers
│   ├── nlp.py                     # Local + Gemini/OpenAI NL command planner
│   └── speech.py                  # OpenAI STT/TTS helpers
├── templates/                     # Web UIs for pc/app.py (/, /chat, /phone, /gestures)
├── tests/                         # Automated loopback & Python 3.5 compatibility tests
├── requirements.txt               # PC Python dependencies
├── .env.example                   # Optional API key template for AI/voice features
└── AGENTS.md                      # Technical reference & guidelines for AI coding agents
```

---

## Hardware Port Mapping

### G1 Forklift (`forklift/ev3_forklift_lab.py`)
| Port | Motor Type | Role | Default Stop Mode | Notes |
|---|---|---|---|---|
| `OUTPUT_A` | `MediumMotor` | Lift carriage | `hold` | Crank & link mechanism (non-self-locking — needs `hold` under load) |
| `OUTPUT_B` | `LargeMotor` | Left drive wheel | `brake` | Supports soft-start, encoder sync, and L/R trim ratios |
| `OUTPUT_C` | `LargeMotor` | Right drive wheel | `brake` | Supports soft-start, encoder sync, and L/R trim ratios |
| `OUTPUT_D` | `MediumMotor` | Gripper jaws | `hold` | Dual 24T gears; automatic stall protection enabled by default |

### EV3 Car (`ev3/ev3_agent.py`)
| Port | Device | Role |
|---|---|---|
| `OUTPUT_B` | `LargeMotor` | Left drive wheel |
| `OUTPUT_C` | `LargeMotor` | Right drive wheel |
| `INPUT_3` | `ColorSensor` | Floor-facing color sensor (`COL-COLOR`) |

---

## Quickstart (PC + EV3)

### 1. PC Setup
Requires Python 3.10+ on the PC.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

*(Optional, only needed for AI Chat / Voice in `pc/app.py`)*: copy `.env.example` to `.env` and add your `GEMINI_API_KEY` and/or `CHATGPT_API_KEY`. The Forklift Lab does **not** need any API keys.

### 2. Network (Bluetooth PAN)
Default IPs used by the scripts:
- **EV3 Brick:** `192.168.0.1` (SSH user: `robot`)
- **PC Server:** `192.168.0.2`

*(If your PC IP is different, pass `--host <PC_IP>` when starting the EV3 script.)*

### 3. Deploy & Run the G1 Forklift Lab

1. **Copy the EV3 forklift agent to the brick** (and strip Windows `\r` line endings):
   ```powershell
   scp .\forklift\ev3_forklift_lab.py robot@192.168.0.1:/home/robot/ev3_forklift_lab.py
   ssh robot@192.168.0.1 "sed -i 's/\r$//' /home/robot/ev3_forklift_lab.py && chmod u+x /home/robot/ev3_forklift_lab.py"
   ```
2. **Start the PC Forklift Bridge & Web UI:**
   ```powershell
   python -m forklift.pc_forklift_lab
   ```
   - TCP bridge listens on `0.0.0.0:50009`
   - Open **`http://127.0.0.1:5001`** (Motor Inspection Lab) or **`http://127.0.0.1:5001/sequences`** (Movement Sequences & Presets)
3. **Start the agent on the EV3** (via SSH or Brickman File Browser):
   ```bash
   python3 /home/robot/ev3_forklift_lab.py --host 192.168.0.2 --port 50009
   ```

### 4. Deploy & Run the EV3 Car Console (Optional)

1. **Copy `ev3/ev3_agent.py` to the EV3:**
   ```powershell
   scp .\ev3\ev3_agent.py robot@192.168.0.1:/home/robot/ev3_agent.py
   ssh robot@192.168.0.1 "sed -i 's/\r$//' /home/robot/ev3_agent.py && chmod u+x /home/robot/ev3_agent.py"
   ```
2. **Start the PC Car Bridge & Web UI:**
   ```powershell
   python -m pc.app
   ```
   - TCP bridge listens on `192.168.0.2:50008` (override with `--ev3-host 0.0.0.0`)
   - Open **`http://127.0.0.1:5000`** (`/`, `/chat`, `/phone`, `/gestures`)
3. **Run on EV3:**
   ```bash
   python3 /home/robot/ev3_agent.py --host 192.168.0.2 --port 50008
   ```

---

## Running Tests

All loopback TCP bridge tests, NLP tests, Flask UI render tests, and EV3 Python 3.5 compatibility checks run without physical EV3 hardware:

```powershell
python -m unittest discover -s tests -v
```
