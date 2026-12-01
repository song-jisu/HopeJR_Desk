# HopeJR Desk

A **research Robot Operating Interface** for the HopeJR right arm + hand — a
web dashboard inspired by Franka Research 3's *Desk*, redesigned for HopeJR's
low-cost hardware (Feetech servos, tendon-driven hand, ROS2 + lerobot runtime).

The goal is to let a researcher run most experiments —
monitoring, control, teaching, grasping, dataset recording — **from a browser,
without editing code**.

> Status: **MVP**. Working today — Dashboard, Robot Control, Hand Control,
> Configuration, Logs — driven by a live telemetry stream, over either a **mock
> simulator** (no robot needed) or the **real robot via ROS2**. Teaching, Task
> Editor, and Dataset Recording are scaffolded in the plan and API shape but not
> yet implemented (see [Roadmap](#roadmap)).

---

## Setup

From a Git checkout or the registration source archive, follow the
[installation and verification instructions](registration/README.md).
They cover the Python environment, frontend build, local robot descriptions,
and the camera-to-replay workflow.

Use the [submission manifest](registration/submission-files.txt) to assemble
the source archive. The [browser license notices](frontend/public/THIRD_PARTY_NOTICES.txt)
are copied into the built frontend.

### Python environment (`.venv`)

The backend needs FastAPI / uvicorn / pydantic / numpy. Create a virtualenv at
the repo root — `.venv/` is already in `.gitignore`:

```bash
# with uv (recommended — works even without the python3-venv system package)
uv venv .venv --python 3.12 --prompt .
uv pip install --python .venv/bin/python -r backend/requirements.txt

# ...or with stock venv (Debian/Ubuntu: sudo apt install python3.12-venv first)
python3 -m venv .venv --prompt .
.venv/bin/pip install -r backend/requirements.txt
```

`--prompt .` makes the shell show `(HopeJR_Desk)` instead of a useless `(.venv)`.

Activate it with `source .venv/bin/activate` (Windows: `.venv\Scripts\activate`),
or just call `.venv/bin/python` directly. Smoke-test it:

```bash
cd backend && HOPEJR_BACKEND=mock ../.venv/bin/python -m uvicorn app.main:app --port 8000
# -> http://localhost:8000/docs
```

> In mock mode `scripts/run_backend.sh` shells out to `uv run --with …`, so it uses its
> own ephemeral env rather than this `.venv`. The command above is the way to run mock
> mode *inside* `.venv`.

This env covers **mock mode**, which is all you need for UI work. It is
deliberately *not* enough for the real-robot paths:

| Need | Not in `.venv` | Where it comes from |
|---|---|---|
| `serial` mode | `lerobot`, `scservo_sdk` | the existing lerobot env — see [serial mode](#real-robot--serial-mode-simplest-no-ros2) |
| `ros` mode | `rclpy`, `std_msgs`, `sensor_msgs` | the system ROS2 install (not pip-installable) |
| `scripts/` helpers | `opencv-python`, `scipy`, `pyrealsense2` | `pip install` them as needed |

For ROS mode in one env, source ROS2 first and build the venv with system
packages visible: `python3 -m venv --system-site-packages .venv`.

---

## Architecture

HopeJR Desk consists of a **web layer and Robot Manager Server** with mock,
direct serial, and ROS2 modes. The ROS2 backend uses the existing HopeJR
command topics. The 3D viewer uses the installed robot description packages
in `ros2_ws/src`.

```
   Browser (React, FR3-Desk-style UI)
        │  REST /api/*      WebSocket /ws/telemetry
        ▼
   Robot Manager Server  (FastAPI, backend/)
        │  RobotManager: telemetry loop · finger state machines · config · logs
        │
        ├── mock backend   ── in-process servo simulator (default; no HW)
        │
        ├── serial backend ── lerobot FeetechMotorsBus (no ROS2)
        │        ├─ writes Goal_Position ─► /dev/hopejr_arm (7, proto 0)
        │        │                          /dev/hopejr_hand (16, proto 1)  ─► HopeJR
        │        └─ reads Present_Position/Current/Temperature ◄─ (live feedback)
        │
        └── ros backend ── Float64MultiArray
                 ├──/arm_goals  (7) ──┐
                 └──/hand_goals (16) ──┴─► teleop_server.py ─► Feetech Servo Bus ─► HopeJR
                          ▲
                 /joint_states (feedback, when a publisher runs)
```

The **same REST/WebSocket API** works in every mode — pick with
`HOPEJR_BACKEND=mock|serial|ros`:

| mode | talks to | needs | feedback (current/temp) | use when |
|---|---|---|---|---|
| `mock` | in-process sim | nothing | simulated | dev / demo, no robot |
| `serial` | Feetech bus via **lerobot** | lerobot env, serial port | **live** (arm current, hand load) | robot on the **same machine** as Desk |
| `ros` | `teleop_server.py` over DDS | ROS2 sourced + teleop_server | needs a feedback publisher | robot on a **separate machine** (network) |

> **Serial vs ROS — which for a real-time (PreemptRT) control box?**
> Serial is always the physical layer regardless of mode. If the robot and Desk
> run on the **same** RT machine, use `serial`: the tight write/read control loop
> lives in the Desk process, so the PreemptRT kernel directly reduces its jitter.
> If you **split** Desk (dev laptop) from the control box (RT), run `teleop_server.py`
> on the RT box (it owns the serial loop, protected by RT scheduling) and point
> Desk's `ros` backend at it over the network. Note: Python + pyserial is *soft*
> real-time (GIL/userspace) — fine for Feetech position servos at 50–100 Hz; a
> C++ node is the path only if you later need *hard* RT.

Mock mode simulates position tracking, current (∝ position error) and
temperature so the whole UI and telemetry pipeline can be developed and demoed
with no hardware attached.

### How it relates to the existing `hopejr_right_arm` stack

| Existing (`hopejr_right_arm`) | Role | In Desk |
|---|---|---|
| `hopejr_*_description` | URDF / meshes / RViz | install compatible local models in `ros2_ws/src/` for the viewer and mesh-based experiments |
| `hopejr_state_publisher` (+ gui) | Qt sliders → `/joint_states` (motor values) | optional with an existing ROS2 workspace |
| `hopejr_real_bridge` | sim (rad) → real (normalized) goals | optional with an existing ROS2 workspace |
| `teleop_server.py` | `/arm_goals`,`/hand_goals` → Feetech bus | supplied separately for the ROS2 path |
| `mujoco/` (`hopejr_arm.xml`, `compare_live.py`) | MuJoCo model + live sim↔real compare | stays in `hopejr_right_arm`; referenced for future Digital Twin |

The reference ROS2 repositories are under
[`song-jisu`](https://github.com/song-jisu). Check each asset or code package's
terms before copying or serving it.

---

## Features

Mapped to [`PLAN.md`](PLAN.md). ✅ implemented · 🟡 partial · ⬜ planned.

### ✅ Dashboard (PLAN §3, §9)
Live robot state over WebSocket (~20 Hz): connection, servo on/off, e-stop,
current task, per-joint **position / velocity / current / temperature**, servos
online (arm 7 / hand 16), comm delay, packet loss, and per-finger state.

### ✅ Robot Control (PLAN §4)
Servo enable/disable, **Home**, joint reset, **Emergency Stop / Recover**,
per-joint jog (normalized −100..100), servo reboot, servo scan (id/model/online).

### ✅ Hand Control (PLAN §7)
- **Grip patterns** by finger digits — `1`=Thumb `2`=Index `3`=Middle `4`=Ring
  `5`=Pinky, so `"15"` = thumb + pinky, `"123"` = thumb + index + middle.
- **Per-finger** aperture sliders (0 open .. 100 closed).
- **Finger state machine**: `idle → closing → holding(contact) → release`.
- **Contact detection** from servo current — a finger is in contact when it is
  *commanded to keep closing but has stalled while drawing high current*
  (current alone false-triggers during fast free motion). Threshold adjustable.

### ✅ Hand-Guiding — two kinds (PLAN §5)

**Teaching** (`/api/teaching`) cuts *arm* torque so the arm can be backdriven by
hand while positions record. Simple, but heavy joints sag the moment torque
drops, so the arm has to be supported.

**Admittance** (`/api/admittance`) keeps the servos **powered**: the arm holds
itself up and moves when you push it. There is no force sensor — the push is
recovered from the identified gravity model:

```
tau_drive = k_tau * Present_Load          measured, the servo's own signed drive effort
tau_g     = A cos(th) + B sin(th)         predicted, from backend/identification/
tau_ext   = tau_g - tau_drive             what is left: your hand
```

`tau_ext` then drives a per-joint second-order admittance
(`M v' + D v = tau_ext`, goal `+= v dt`). Gains are **multipliers on per-joint
values derived from each joint's own identified friction**, since shoulder_pitch
and wrist_roll cannot share one absolute gain. The deadband is that friction:
below it a residual is indistinguishable from the joint's own stiction, and
integrating it is what makes an arm drift by itself.

**The friction is not a constant.** In a geared servo it rides on the normal
forces in the gear train, so it scales with the torque being transmitted: the
same `shoulder_pitch` measures 0.48 N·m swept near its gravity zero crossing and
1.26 across its full arc. A single median is wrong at both ends — too wide at a
light pose (a real push goes unanswered) and too narrow at a heavy one (the
joint creeps on its own). Both were seen on the arm. So the deadband is
`a + b·|tau_g(q)|`, fitted per joint, and it breathes with the pose:

| held-out run | measured | `a + b·|τ_g|` | single constant |
|---|---|---|---|
| `elbow_flex` | 0.399 | **0.427** (err 0.043) | 0.669 (err 0.297) |
| `shoulder_pitch` | 0.723 | **0.745** (err 0.145) | 0.911 (err 0.278) |

Joints whose gravity barely varies over their sweeps have no leverage on `b` and
returned noise (`shoulder_roll` came back at `b = -1.245` — a band that *shrinks*
under load, unphysical and the unsafe direction), so those keep the constant.

The **abort ceiling** deliberately does not breathe: it is "no hand applies this
much", not a sensitivity, and tying it to the load-dependent band made it 11 N·m
at a heavy shoulder pose — toothless exactly where the arm has the most
authority.

### Where `tau_g` comes from — the physical link model

Gravity torque is **linear in the link inertial parameters**, so one parameter
vector explains every joint at every pose:

```
tau_j = SUM_i  M_i (t_i - o_j)·(g × a_j)  +  H_i · R_i^T (g × a_j)
        \________ URDF geometry ________/    \___ URDF geometry ___/
   M_i = body mass,  H_i = M_i c_i = first moment
```

`identification/fit_links.py` fits that over **every sweep run at once** (35
runs, 742 pose equations) and writes `identification/link_fit.json`. Fitting the
first moment `H` rather than the mass alone is the crux: the earlier attempt
pinned `c` at the URDF's placeholder value and solved for mass, and with a wrong
CoM *direction* the only way to match a torque of the opposite sign is a
**negative mass** — the model error lands on the mass because nothing else is
free to absorb it.

This replaces the per-joint `A cos θ + B sin θ` curves
(`identification/gravity_model.json`, still the fallback). Those were fitted
one joint at a time with the rest of the arm parked, so they have nowhere to put
the fact that turning `wrist_roll` reorients `wrist_pitch`'s axis relative to
gravity. Leave-one-run-out over the recorded sweeps:

| | physical | per-joint |
|---|---|---|
| all joints | **0.21 N·m** | 0.38 |
| shoulder_pitch (9.5 N·m span) | **0.18** | 0.44 |

**All seven joints are guidable now.** `shoulder_yaw` and `wrist_yaw` had no
curve at all, which was never defensible for `shoulder_yaw` — it carries every
link distal to it, a 2.3 N·m span in the data.

> **Gravity cannot measure link masses.** Only **14 of the 28** parameters are
> observable — two per joint — and the deficiency is *structural*, not a shortage
> of data: the other 14 directions produce no torque at **any** pose (verified to
> 2e-14 over 4000 random poses). No amount of extra sweeping changes that; it
> needs a scale or known payloads. `tau_g` itself is fully determined everywhere,
> so the model is complete even though the masses in `link_fit.json` are one
> arbitrary point in that null space and are **not measurements**.

Four things bound a sign error or a runaway: the **leash** (the goal may never
lead the *measured* position by more than `max_lead`), the **speed cap**, an
**abort** on sustained extreme `tau_ext`, and **Monitor mode** (`dry_run`) which
publishes every number and commands nothing.

> **Start in Monitor.** Push each joint and check `tau_ext` goes *positive* when
> you push it toward a higher position value. If every joint reads backwards,
> flip `direction` to `-1`. Only then enable motion.

`tau_ext` also rides in every telemetry snapshot (`external_torque`), session or
not, so the Admittance page's torque readout is live before anything is started.

### ✅ Robot Configuration (PLAN §8)
Per-servo command limits (`cmd_min`/`cmd_max`) and `home` offset, editable live;
applied to command clamping and homing.

### ✅ Logs (PLAN §11)
In-memory event/error log (servo, motion, e-stop, config), polled by the UI.

### 🟡 Diagnostics (PLAN §9)
`GET /api/diagnostics` (max temp/current, errors, offline, comm). Live on real
hardware in **serial** mode (reads `Present_Current`/`Load`/`Temperature`); in
**ros** mode it needs a servo-feedback publisher — see
[backend/README.md](backend/README.md) *Feedback TODO*.

### ⬜ Not yet: Task Editor (§6), Dataset Recording (§10), Settings (§12)
Planned in `PLAN.md`. The manager/telemetry structure is designed to host them.

---

## Repository layout

```
HopeJR_Desk/
├── README.md           this file
├── backend/            FastAPI Robot Manager Server  (see backend/README.md)
│   ├── app/            main, manager, hardware, models, backends/, routers/
│   └── requirements.txt
├── frontend/           React + Vite web UI
│   └── src/            App, api, components, pages/{Dashboard,Control,Hand,
│                        Teaching,Admittance,Calibration,Config,Logs}
├── registration/      source manifest and setup instructions
├── ros2_ws/src/        local robot models, installed separately
├── test/hand_identification/
│                       RGB-D placement, capture, fitting, and replay tools
└── scripts/            run_backend / run_frontend  (.sh for WSL, .ps1 for Windows)
```

---

## Quick start

Two processes: **backend** (:8000) and **frontend dev server** (:5173, proxies
`/api` and `/ws` to the backend).

### Mock mode — no robot (works on Windows or WSL)

Windows PowerShell:
```powershell
.\scripts\run_backend.ps1      # terminal 1  (uses uv)
.\scripts\run_frontend.ps1     # terminal 2  (npm)
```
WSL / Linux / macOS:
```bash
./scripts/run_backend.sh       # terminal 1
./scripts/run_frontend.sh      # terminal 2
```
Open **http://localhost:5173**. API docs at **http://localhost:8000/docs**.

> ⚠️ **Mock mode never touches hardware** — enabling servo and jogging only
> moves simulated numbers. To move the real robot, use `serial` (or `ros`) mode.

### Serial device names — `/dev/hopejr_arm` / `/dev/hopejr_hand`

The two servo buses are addressed by these fixed names (defaults in
[`backend/app/backends/serial_bus.py`](backend/app/backends/serial_bus.py);
override with `HOPEJR_ARM_PORT` / `HOPEJR_HAND_PORT`):

| Symlink | Servos | Model | Protocol |
|---|---|---|---|
| `/dev/hopejr_arm` | 7 | sm8512bl / sts3250 | 0 |
| `/dev/hopejr_hand` | 16 | scs0009 | 1 |

They are **udev symlinks**, so a bare `/dev/ttyUSB0` never has to be guessed and
the two buses can't swap on reboot. Create them with the helper — plug in the
adapters **one at a time** and run `detect` after each to see which tty is which:

```bash
bash scripts/hopejr_udev.sh detect                          # identify the adapters
bash scripts/hopejr_udev.sh generate /dev/ttyUSB0 /dev/ttyUSB1   # preview the rule
bash scripts/hopejr_udev.sh install  /dev/ttyUSB0 /dev/ttyUSB1   # write + reload (sudo)
```
(argument order is **arm first, hand second**). It writes
`/etc/udev/rules.d/99-hopejr.rules`, reloads udev, and prints the resulting
symlinks. Serial permission is a separate one-time step:

```bash
sudo usermod -aG dialout $USER   # then log out/in (or: newgrp dialout)
```

The rule pins each adapter by its **USB serial number** when it has one. Adapters
without a serial number are indistinguishable to udev, so the rule falls back to
the **USB port path** — those must always go back into the same physical port.
(The CH340 `1a86:7523` boards ship without a serial number; the CH9102 `1a86:55d3`
ones have one.)

**Coexisting with the system's own rules.** Every rule that names a tty uses
`SYMLINK+=` (append), never `SYMLINK=` (assign), so `/dev/hopejr_*` is added
alongside the `/dev/serial/by-id/…` and `by-path` links rather than replacing
them — an adapter already covered by other rules is fine.

The one system service that *does* interfere is **ModemManager**: it treats any
new serial port as a possible modem (`ID_MM_CANDIDATE=1`) and probes it with AT
commands, which can garble the first servo connection. The generated rule sets
`ENV{ID_MM_DEVICE_IGNORE}="1"` to exempt both buses. If a bus still misbehaves
right after plug-in, confirm the exemption took:

```bash
udevadm info -q property -n /dev/hopejr_hand | grep ID_MM   # want ID_MM_DEVICE_IGNORE=1
systemctl status ModemManager                               # or disable it outright
```

`brltty` (braille terminal support) is the other classic thief of CH340 ports.
It is inactive on this machine; if a `/dev/ttyUSB*` vanishes seconds after being
plugged in, that is the usual culprit — `sudo systemctl mask brltty`.

Don't want udev at all? Skip it and pass the real paths instead; the stable
`/dev/serial/by-id/...` names survive reboots on their own:

```bash
HOPEJR_ARM_PORT=/dev/serial/by-id/usb-...-if00 HOPEJR_HAND_PORT=/dev/ttyUSB1 ...
```

### Real robot — `serial` mode (simplest, no ROS2)

Runs on the machine physically wired to the servos (WSL, or a dedicated Linux
box). Uses the **lerobot** environment (here, the `hopejr_right_arm/.venv`).

```bash
# Prerequisites: the symlinks + dialout membership above, plus an env with
# lerobot + fastapi/uvicorn/pydantic (the existing lerobot .venv has both).

# start the backend with that interpreter, pointing at your ports:
cd backend
HOPEJR_BACKEND=serial \
HOPEJR_ARM_PORT=/dev/hopejr_arm HOPEJR_HAND_PORT=/dev/hopejr_hand \
  /path/to/hopejr_right_arm/.venv/bin/python -m uvicorn app.main:app --host 0.0.0.0 --port 8000

# frontend as usual:
./scripts/run_frontend.sh
```

Then in the UI: **Robot Control → Servo Enable → jog / Home / grip**. The
Dashboard shows *real* joint positions, current (arm) / load (hand), and
temperature. If it still won't move, check the two gotchas above (mock mode /
serial permission) and the **Logs** tab (`backend start failed …` means the port
couldn't be opened).

### Real robot — `ros` mode (distributed / reuse existing stack)

Supply your ROS2 workspace, compatible teleoperation driver, and robot
descriptions separately.

```bash
# Source the ROS2 environment and start your driver on the configured topics.
# From the Desk source directory, start the backend and frontend.
HOPEJR_BACKEND=ros ./scripts/run_backend.sh
./scripts/run_frontend.sh
```

The RViz + Qt-slider visualization from the original stack still works
independently:
```bash
ros2 launch hopejr_right_arm_description view_robot.launch.py
```

### Requirements
- Backend: Python 3.10+, FastAPI/uvicorn/pydantic/numpy (`backend/requirements.txt`),
  or `uv` — see [Python environment (`.venv`)](#python-environment-venv).
  ROS mode additionally needs a working ROS2 (`rclpy`, `std_msgs`, `sensor_msgs`).
- Frontend: Node 18+ / npm.

---

## Hardware reference

| Bus | Servos | Model | Norm. range |
|---|---|---|---|
| Arm | 7 (`shoulder_pitch/yaw/roll`, `elbow_flex`, `wrist_roll/yaw/pitch`) | sm8512bl / sts3250 | −100..100 |
| Hand | 16 (thumb ×4, index/middle/ring/pinky ×3) | scs0009 | 0..100 |

Fingers: `1` Thumb · `2` Index · `3` Middle · `4` Ring · `5` Pinky.
Single source of truth: [`backend/app/hardware.py`](backend/app/hardware.py)
(derived from `teleop_server.py` and `hopejr_real_bridge/config.py`).

---

## API summary

| Method | Path | Purpose |
|---|---|---|
| GET | `/api/health` | backend mode / readiness |
| GET | `/api/status` | full Telemetry snapshot |
| GET | `/api/robot`, `/api/diagnostics` | robot status / diagnostics |
| WS  | `/ws/telemetry` | Telemetry stream (~20 Hz) |
| POST | `/api/control/servo/enable`\|`disable` | servo power |
| POST | `/api/control/home`\|`reset`\|`estop`\|`recover` | motions / safety |
| POST | `/api/control/joint` `{name,position}` | jog a joint |
| POST | `/api/control/servo/{name}/reboot`, GET `/api/control/scan` | servo ops |
| GET/POST | `/api/hand/finger`\|`grip`\|`contact-threshold`\|`state` | hand control |
| GET/POST | `/api/teaching/*` | torque-off hand-guiding: record / save / replay |
| GET | `/api/admittance/status` | live per-joint τ drive / τ gravity / τ ext + gains |
| POST | `/api/admittance/config` | admittance gains (scales, leash, speed cap) |
| POST | `/api/admittance/start` `{dry_run,record}` | monitor (no motion) or guide |
| POST | `/api/admittance/stop` | end the session, hold where the arm is |
| GET/POST | `/api/identify/*` | gravity/friction identification sweeps |
| — | `identification/fit_links.py` | offline: fit link parameters over all runs |
| — | `identification/analyze.py` | offline: per-joint curve + k_tau from two runs |
| GET/POST | `/api/config`, GET `/api/logs` | configuration / logs |

---

## Roadmap

Next per `PLAN.md`, roughly in order:

1. **Servo feedback node** (real current/temperature) → live Diagnostics + real contact detection.
3. **Dataset Recording** (§10) — HDF5/CSV/ROS Bag, VLA/imitation-learning ready.
4. **Task Editor** (§6) — drag-and-drop Move/Grasp/Wait/Loop.
5. **3D viewer / Digital Twin** — reuse the URDF + `mujoco/` model in the browser.
