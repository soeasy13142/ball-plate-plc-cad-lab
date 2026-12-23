<div align="center">

# ball-plate-plc-cad-lab

**2-DOF Ball-and-Plate Digital Twin · Siemens S7-1500 Dual Native `PID_Compact` × SOLIDWORKS 2026 1:1 R-S-S / ADAMS × 60 FPS WebGL Co-Simulation**

[简体中文](./README.md) | **English**

[![Release: v1.0.0](https://img.shields.io/badge/Release-v1.0.0-2ea44f.svg)](./CHANGELOG.md)
[![PLC: Siemens S7-1500 Dual PID_Compact](https://img.shields.io/badge/PLC-Siemens%20TIA%20V21.1%20%7C%20S7--1500%20PID__Compact-009999.svg)](./plc/README.md)
[![CAD & Motion: SOLIDWORKS 2026](https://img.shields.io/badge/CAD%20%26%20Motion-SOLIDWORKS%202026%20%7C%20R--S--S%20%26%20ADAMS-E31837.svg)](./cad/README.md)
[![Co-Sim: PLCSIM Adv ↔ RK4 ↔ SW COM](https://img.shields.io/badge/Co--Sim-PLCSIM%20Adv%20V9%20%E2%86%94%20RK4%20%E2%86%94%20SW%20COM-0A66C2.svg)](./docs/eval/phase2-l2-cosim-and-adams-report.md)
[![Tests: 32/32 pytest](https://img.shields.io/badge/Offline%20Tests-32%2F32%20Passed-brightgreen.svg)](./tests/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

<br />

<img src="./docs/assets/ball_plate_demo.gif" alt="SOLIDWORKS 2026 1:1 2-DOF Ball-and-Plate Circle and Square Closed-Loop Playback Demo" width="88%" />

<sub>SOLIDWORKS 2026 1:1 parametric R-S-S ball-and-plate assembly (11 parts / 15 instances / 0 interferences across 5 extreme poses) driven along live <code>S7-PLCSIM Advanced V9.0</code> Circle (<code>R = 80 mm</code>) and Square (<code>140×140 mm</code>) closed-loop trajectories</sub>

</div>

---

## Overview

`ball-plate-plc-cad-lab` is an end-to-end **mechatronics, industrial PLC control, and digital-twin hardware-in-the-loop (HIL) engineering project** built around a **desktop-scale 2-DOF ball-and-plate platform (`400×400 mm` 6061 aluminum plate + central Cardan U-joint + dual orthogonal rotary-servo R-S-S spherical linkages + `Ø25 mm` AISI 304 steel ball)**.

It closes the full engineering loop from **Phase 0 hardware/API probes → frozen electromechanical contracts → Siemens S7-1500 `OB30` dual native `PID_Compact` & WinCC HMI → SOLIDWORKS 2026 1:1 zero-interference assembly → decoupled 200 Hz RK4 Lagrangian physics × PLCSIM Advanced × async SW COM × 60 FPS WebGL PBR dashboard → SolidWorks Motion (ADAMS) short-window 3D contact calibration**.

All dimensions, R-S-S kinematics, `DB100 (196 B)` byte offsets, safety invariants, and quantitative `TC-01 ~ TC-07B` acceptance gates are frozen in [`specs/`](./specs/README.md). The repository also bundles **11 lightweight SolidWorks-exported PBR `.glb` meshes (`~810 KB` total)** and a 1:1 SCL-isomorphic `MockPLC`, enabling any visitor with Python 3.11+ to run all 32 tests and the 60 FPS Web 3D oscilloscope twin in 30 seconds without installing industrial software.

### Verified Engineering KPIs

| Domain | Verified Live Benchmark | Evidence |
| --- | --- | --- |
| **Siemens S7-1500 Dual `PID_Compact`** | **`1,211 LOC`** modular `SCL`/`DB` (7 sources + 2 native `PID_Compact` TOs + 3-screen `KTP1200 Basic PN`), TIA Portal V21.1 compile **`0 Errors`**; deterministic `OB30 (20 ms / 50 Hz)`; `DB100 (196 B)` S7 RTT **`0.209 ms`** (`0.422 ms` concurrent with WinCC Simulator, `0` conflicts) | [`plc/src/`](./plc/src/) · [`BallPlate_S7_1500.zap21`](./plc/archive/BallPlate_S7_1500.zap21) |
| **1:1 Parametric R-S-S CAD** | SOLIDWORKS 2026 **11 parts / 15 instances / 42 mates**, **`0` interferences** across 5 extreme poses, **`0.0000°`** 3D IK match; live async COM rendered **`1,309` frames** at **`64.67 ms` (`15.46 FPS`)**, `0` mate flips | [`cad/models/`](./cad/models/) · [`cad/scripts/`](./cad/scripts/) |
| **L2 Closed-Loop Control Precision** | **`TC-01 ~ TC-06` 6/6 ALL PASS** on `PLCSIM Adv + 200 Hz RK4 + SW 2026`: Step `Mp = 0.99% / 0.98%` (`Ts = 1.62 s`); Circle + FF `track_RMSE = 0.779 mm` (**-70%**), `contour_RMSE = 0.420 mm` (**-83%**); `+150 mm/s` impulse recovered in **`1.08 s`** | [`sim/verify_l2_cosim.py`](./sim/verify_l2_cosim.py) · [`Phase 2 Report`](./docs/eval/phase2-l2-cosim-and-adams-report.md) |
| **Dual HMI & ADAMS Physics Calibration** | Native `KTP1200 Basic PN` (`WinCC RT Advanced Simulator`) + 60 FPS FastAPI / Three.js PBR Web dashboard; `TC-07A` `2.5 s` ADAMS contact calibration + $t^2$ open-loop drift proof & `TC-07B` kinematic playback | [`bridge/`](./bridge/README.md) · [`sim/adams_export_and_compare.py`](./sim/adams_export_and_compare.py) |
| **Offline Automated Regression** | Zero-industrial-software `pytest` across 9 modules (contracts, 961-pt R-S-S kinematics, `196 B` codec, 5 ms RK4 physics, isomorphic `TC-01~06`, security/safety hardening, Web API & ADAMS parser): **`32 / 32 PASSED`** | [`tests/`](./tests/) |

---

## Software & Engineering Proficiency Matrix

| Discipline | Industrial Software / Stack | Applied Scope & Verified Deliverables | Entry Points |
| --- | --- | --- | --- |
| **PLC Closed-Loop Control** | **Siemens TIA Portal V21.1**<br>(`S7-1500` `CPU 1511-1 PN`, `SCL`, Native `PID_Compact`) | Dual native `PID_Compact` TOs inside deterministic `OB30 (20 ms)` with explicit `20 ms` cycle locking (avoiding the `1.0 s` default trap); bidirectional origin-entry `HOMING` for zero-bump `DWeighting (0↔1)` switching, analytical acceleration feedforward, exact 3D R-S-S IK, 3-tier fault latch & IEEE-754 `NaN/Inf` guards | [`plc/`](./plc/README.md)<br>[`Cyclic_20ms.scl`](./plc/src/Cyclic_20ms.scl) |
| **PLC SIL Verification** | **S7-PLCSIM Advanced V9.0**<br>(Virtual Ethernet · S7 PUT/GET) | `TCPIPSingleAdapter` (`192.168.0.1`) with strict `SimSensor (72..103)` zone-isolated writes; `0.209 ms` mean RTT across 200 samples; automated `TC-01 ~ TC-06` black-box HIL acceptance | [`verify_l2_cosim.py`](./sim/verify_l2_cosim.py)<br>[`probe_a_plcsim_concurrent.py`](./plc/scripts/probe_a_plcsim_concurrent.py) |
| **Native Industrial HMI** | **WinCC Basic / RT Advanced V21.1**<br>(`KTP1200 Basic PN` `1280×800`) | 3-screen `HMI_1` (`Main_Board`, `PID_Curves_Tuning`, `Alarms_Diagnostics`) bound to 28 `DB100` tags; soak-tested concurrently with `python-snap7` on `WinCC RT Advanced Simulator` (`0.422 ms` RTT, zero write collisions) | [`wincc-setup-checklist.md`](./plc/wincc-setup-checklist.md)<br>[`ADR-0001`](./docs/adr/0001-plc-pid-and-wincc-architecture.md) |
| **3D CAD & COM Automation** | **SOLIDWORKS 2026 SP05.4**<br>(1:1 R-S-S Assembly / Python COM / PBR `.glb`) | 100% Python COM generation of 11 parts / 15 instances / 42 mates using first-class `RefPoint` spherical joints and `90°`-offset non-flipping angle drivers; `0` interference across 5 extreme poses; `15.46 FPS` live async STA COM thread | [`cad/`](./cad/README.md)<br>[`build_assembly.py`](./cad/scripts/build_assembly.py) |
| **Multibody Calibration (ADAMS)** | **SOLIDWORKS Motion (ADAMS)**<br>(`cmotionsw.dll` · 3D Solid Contact) | Probed late-bound `cmotionsw.dll` COM boundaries; built `TC-07A` `2.5 s` data-point motor CSV exporter, automated rolling-friction grid fitter, and double-integrator open-loop $t^2$ divergence analysis | [`adams_export_and_compare.py`](./sim/adams_export_and_compare.py)<br>[`ADR-0002`](./docs/adr/0002-sw-linkage-and-adams-workflow.md) |
| **Physics Kernel & Web Twin** | **Python 3.11** (`NumPy`, `FastAPI`, `python-snap7`, `pywin32`, `pytest`) + **Three.js PBR** | `5 ms (200 Hz)` RK4 coupled Euler-Lagrange physics engine (2nd-order servo dynamics, viscous/Coulomb friction, rim bounce, toggleable sensor noise/static bias/impulse disturbance) + 1:1 `MockPLC` + 60 FPS PBR Web oscilloscope HMI | [`bridge/`](./bridge/README.md)<br>[`bridge/physics.py`](./bridge/physics.py) |

---

## Engineering Deliverables & Live Captures

### 1. Siemens S7-1500 `OB30` Dual Native `PID_Compact` & WinCC HMI Deep-Dive

Targeting **`CPU 1511-1 PN` (`6ES7 511-1AK01-0AB0/V2.5`)**, the PLC software consists of **7 plain-text sources (`1,211 LOC`)** orchestrating two native **`PID_Compact` Technology Objects (`PID_Compact_X`, `PID_Compact_Y`)** inside a deterministic `20 ms (50 Hz)` cyclic interrupt (`Cyclic_20ms [OB30]`), paired with a native 3-screen **`KTP1200 Basic PN`** WinCC HMI.

#### 1.1 Deterministic `OB30 (20 ms)` Pipeline & Block Inventory

```mermaid
flowchart LR
    OB30["Cyclic_20ms (OB30 · 298 LOC)<br/>Deterministic 20 ms / 50 Hz Interrupt"] -->|"1. Sensor Select"| PLANT["FB_InternalPlant (120 LOC)<br/>Standalone Self-Test Plant"]
    PLANT -->|"2. Fault Latch &amp; NaN Guards"| FSM["FB_SafetyFSM (236 LOC)<br/>99>90>91 Latch / Clamps / AlarmWord"]
    FSM -->|"3. Bumpless Traj &amp; FF"| TRAJ["FB_TrajectoryGen (300 LOC)<br/>Setpoint/Circle/Square + Origin DWeight"]
    TRAJ -->|"4. Native 20 ms Dual PID"| PID["PID_Compact_X &amp; PID_Compact_Y<br/>Native TIA TOs (Mode=3, ±15°)"]
    PID -->|"5. + Accel FF / Fault Ramp"| KIN["FB_Kinematics (146 LOC)<br/>Exact 3D Orthogonal R-S-S IK"]
    KIN -->|"6. Publish Actuator &amp; Telemetry"| DB100["BallPlateIO_DB (DB100 · 196 B)<br/>Standard Non-Optimized Shared DB"]
```

| Source File | TIA Block | Access Mode | LOC | Core Responsibilities |
| --- | --- | --- | --- | --- |
| [`Main.scl`](./plc/src/Main.scl) | `Main [OB1]` | Optimized | `9` | Non-real-time heartbeat echo; all closed-loop math runs deterministically in `OB30` |
| [`Cyclic_20ms.scl`](./plc/src/Cyclic_20ms.scl) | `Cyclic_20ms [OB30]` | Optimized | `298` | 8-step `50 Hz` scheduler: locks `PID_Compact_X/Y` `20 ms` sampling & bipolar limits, generates `ModeActivate` edges, fuses feedforward, and ramps flat (`≤30°/s`) on fault/idle |
| [`FB_SafetyFSM.scl`](./plc/src/FB_SafetyFSM.scl) | `FB_SafetyFSM` | Optimized | `236` | 3-tier fault latch (`99 > 90 > 91`), `±150 mm` reset hysteresis, strict non-bypass of `SimResetPulse`, IEEE-754 `NaN/Inf` guards & 6-bit `AlarmWord` |
| [`FB_TrajectoryGen.scl`](./plc/src/FB_TrajectoryGen.scl) | `FB_TrajectoryGen` | Optimized | `300` | `SETPOINT` / `CIRCLE` / `SQUARE` generator, bidirectional origin-entry `HOMING (10)` zero-bump `DWeighting (0↔1)` switch & analytical `(Ax_ff, Ay_ff)` |
| [`FB_Kinematics.scl`](./plc/src/FB_Kinematics.scl) | `FB_Kinematics` | Optimized | `146` | Exact 3D orthogonal R-S-S spherical linkage inverse kinematics (`±15° → [-39.0°, +39.9°]`) matching `bridge/kinematics.py` |
| [`FB_InternalPlant.scl`](./plc/src/FB_InternalPlant.scl) | `FB_InternalPlant` | Optimized | `120` | Built-in 4-substep ball-and-plate plant active only when `UseExternalSensor = FALSE` |
| [`BallPlateIO_DB.db`](./plc/src/BallPlateIO_DB.db) | `BallPlateIO_DB [DB100]` | **Standard (Non-Opt.)** | `102` | Fixed `196 B` big-endian memory map supporting zone-isolated `python-snap7` & WinCC tag access |

<table>
  <tr>
    <td width="56%" align="center">
      <img src="./docs/eval/tia_hmi_compile_0_errors.png" alt="TIA Portal V21.1 S7-1500 and KTP1200 Basic PN compile 0 errors capture" width="100%" /><br />
      <sub><b>TIA Portal V21.1 Live Capture</b>: <code>PLC_1 [CPU 1511-1 PN]</code> &amp; <code>HMI_1 [KTP1200 Basic PN]</code> (3 screens, 28 tags) compiled with <code>0 Errors</code></sub>
    </td>
    <td width="44%" align="center">
      <img src="./docs/eval/wincc_simulator_verified.png" alt="WinCC RT Advanced Simulator KTP1200 Basic PN connected to PLCSIM Advanced" width="100%" /><br />
      <sub><b>WinCC RT Advanced Simulator Live</b>: Connected online to <code>192.168.0.1</code> displaying live <code>CycleCounter (+331333)</code> concurrently with <code>python-snap7</code> (<code>0.422 ms</code> RTT, 0 conflicts)</sub>
    </td>
  </tr>
</table>

#### 1.2 8-State Safety FSM & Key Control Engineering Highlights

```mermaid
stateDiagram-v2
    [*] --> IDLE : Boot / Manual Reset Flat (0°, 0°)
    IDLE --> ACTIVE_SETPOINT : Enable=1 &amp; Mode=1 (DWeighting=0)
    IDLE --> HOMING : Enable=1 &amp; Mode=2/3 &amp; |SP| > 1 mm
    IDLE --> ACTIVE_CIRCLE : Enable=1 &amp; Mode=2 (Origin Entry, c=1)
    IDLE --> ACTIVE_SQUARE : Enable=1 &amp; Mode=3 (Origin Entry, c=1)

    ACTIVE_SETPOINT --> HOMING : Switch to CIRCLE/SQUARE (1.0 s Cosine Home)
    HOMING --> ACTIVE_CIRCLE : Flip c=1 at (0,0) → 1.5 s C1 Entry Ramp
    HOMING --> ACTIVE_SQUARE : Flip c=1 at (0,0) → 1.5 s C1 Entry Ramp
    ACTIVE_CIRCLE --> HOMING : Switch to SETPOINT (Reverse Bumpless Home)
    ACTIVE_SQUARE --> HOMING : Switch to SETPOINT (Reverse Bumpless Home)
    HOMING --> ACTIVE_SETPOINT : Flip c=0 at (0,0) → 0.8 s Cosine Ramp

    state "3-Tier Latched Faults (<=20 ms Preempt, <=30°/s Level Ramp)" as FAULT {
        FAULT_ESTOP : 99 E-Stop Latch (Highest Priority)
        FAULT_BALL_OFF : 90 Ball-Off-Plate (|x|>175 or |y|>175 or !Detected)
        FAULT_TILT_LIMIT : 91 Servo Envelope / Sensor NaN or Fault
    }
    FAULT --> IDLE : All Sources Cleared &amp; |x|,|y|<=150 mm + FaultReset Rising Edge
```

1. **Solving the Native `PID_Compact` `1.0 s` Default Cycle Trap (`ADR-0001`)**: Phase 0 `Probe-A` proved that even inside a `20 ms` `OB30`, `PID_Compact` silently freezes its output for 50 scans unless `CycleTime.EnEstimation := FALSE; CycleTime.Value := 0.02; Retain.CtrlParams.Cycle := 0.02;` are explicitly locked every scan.
2. **Bidirectional Zero-Bump `DWeighting (0 ↔ 1)` Switching**: Uses `DWeighting = 0` during `SETPOINT` steps (zero derivative kick) and `DWeighting = 1` on smooth `CIRCLE`/`SQUARE` paths (eliminating velocity lag). Whenever switching modes away from the origin, `HOMING (10)` smoothly returns `ActiveSp` to `(0, 0)` before flipping `c`, yielding **`0.000°`** switching bump.
3. **Analytical Acceleration Feedforward**: Adding $\theta_{\text{ff}} = \text{FFGain} \cdot a_{\text{ref}} / K_{\text{plant}}$ ($K_{\text{plant}} \approx 122.29\text{ mm/s}^2/\text{deg}$) reduces live circle tracking RMSE by **`70%`** (`2.635 → 0.779 mm`) and geometric contour RMSE by **`83%`** (`2.547 → 0.420 mm`).
4. **Zone-Isolated `DB100 (196 B)` Protocol**: `bridge/plc_client.py` writes **only `SimSensor` (`bytes 72..103`)** on every cycle, never overwriting `Cmd` (`0..71`), guaranteeing collision-free concurrent access with `WinCC RT Advanced Simulator`.

| `DB100` Zone | Byte Range | Size | Write Ownership | Key Signals |
| --- | --- | --- | --- | --- |
| **`Cmd`** | `0 .. 71` | `72 B` | Event-driven HMI / Script only | `Enable`, `EStop`, `FaultReset`, `FeedforwardEnable`, `UseExternalSensor`, `Mode (0..3)`, `ManualSp`, Circle/Square params, dual `Kp/Ti/Td`, `TiltLimit_deg`, `FFGain` |
| **`SimSensor`** | **`72 .. 103`** | **`32 B`** | **`bridge/plc_client.py` cyclic exclusive** | `BallDetected`, `SensorStatus`, `BallX/Y_mm`, `BallVx/Vy_mm_s`, `ServoActualX/Y_deg`, `SimHeartbeat` |
| **`Actuator`** | `104 .. 135` | `32 B` | PLC write / Host read | `PlateTiltCmdX/Y_deg`, `ServoCmdX/Y_deg`, `PidOutX/Y_deg`, `FfOutX/Y_deg` |
| **`Telemetry`** | `136 .. 195` | `60 B` | PLC write / HMI read | `SystemState`, `PidStateX/Y`, `ActiveDWeightMode`, `ActiveSpX/Y`, `ErrX/Y/Norm`, `SimTime_s`, `PidErrorBitsX/Y`, `CycleCounter`, `PlateTiltActualX/Y`, `AlarmWord`, `HeartbeatEcho` |

---

### 2. SOLIDWORKS 2026 1:1 Parametric R-S-S Assembly & ADAMS Calibration

- Built 100% programmatically from `specs/dimensions.yaml` via [`build_parts.py`](./cad/scripts/build_parts.py) and [`build_assembly.py`](./cad/scripts/build_assembly.py): **11 unique `.SLDPRT` parts / 15 instances / 42 mates** (`4.1835 kg` 6061 balance plate, `0.065450 kg` AISI 304 `Ø25 mm` ball with verified $I/(mR^2) = 0.400000$, `±18°` Cardan U-joint, orthogonal R-S-S linkages with `45.4°` minimum transmission angle).
- All spherical joints use first-class `RefPoint` features and `90°`-offset angle mates (`[75°, 105°]`) eliminating zero-crossing flips: **5 extreme poses pass `InterferenceDetectionManager` with `0` interferences**, 3D crank angles match analytical IK to **`0.0000°`**, and live async COM achieves **`15.46 FPS` (`64.67 ms` mean across 1,309 frames)**.

<table>
  <tr>
    <td width="48%" align="center">
      <img src="./docs/eval/sw_assembly_preview.png" alt="SOLIDWORKS 2026 1:1 R-S-S Ball-and-Plate assembly preview" width="100%" /><br />
      <sub><b>1:1 Parametric R-S-S Assembly</b>: Translucent plate reveals the central Cardan U-joint and dual orthogonal servo linkages (0 interference at all 5 extreme poses)</sub>
    </td>
    <td width="52%" align="center">
      <img src="./docs/eval/l2_traces/sw_kinematic_storyboard.png" alt="TC-07B SOLIDWORKS 2026 16 s circle and square 8-frame storyboard" width="100%" /><br />
      <sub><b>TC-07B 8-Frame Storyboard</b>: Automated SOLIDWORKS 2026 kinematic playback along the live 16 s Circle + Square trace (<code>4.31 s</code> render time)</sub>
    </td>
  </tr>
</table>

- **`TC-07A` SolidWorks Motion (ADAMS) Calibration & $t^2$ Drift Proof**: Because a rolling ball is a critically unstable double integrator ($\ddot{x} \approx \frac{5}{7}g\sin\theta_x$), even a **`0.05°`** open-loop tilt bias drifts `6.19 mm` at `2.5 s` and explodes to `17.39 mm` at `6.0 s` (`56.6 mm` at `0.10°`). [`sim/adams_export_and_compare.py`](./sim/adams_export_and_compare.py) therefore pairs a **`0..2.5 s` ADAMS 3D-contact friction calibration (`TC-07A`)** with **`16 s` automated SW COM kinematic playback (`TC-07B`)**.

<p align="center">
  <img src="./docs/eval/l2_traces/adams_drift_analysis.png" alt="TC-07A rolling friction sensitivity envelope and double-integrator open-loop drift proof" width="84%" />
  <br />
  <sub><b>TC-07A Friction Envelope &amp; Open-Loop Divergence Proof</b>: Left shows <code>+3.0°</code> free-roll rim bounce sensitivity; right quantifies quadratic drift justifying the <code>2.5 s</code> ADAMS calibration window</sub>
</p>

---

### 3. Live L2 Acceptance (`TC-01 ~ TC-06` 6/6 PASS) & 60 FPS Web PBR 3D Dashboard

Run live via [`sim/verify_l2_cosim.py`](./sim/verify_l2_cosim.py) against **`S7-PLCSIM Advanced V9.0 + 200 Hz RK4 Physics + SOLIDWORKS 2026 COM`** (raw JSON log: [`l2_cosim_results.json`](./docs/eval/l2_traces/l2_cosim_results.json)):

| Test Case | Scenario & Excitation | Verified Live Result | Contract Gate | Verdict |
| --- | --- | --- | --- | --- |
| **TC-01** | Diagonal step `(0,0)→(80,60) mm` | `Mp = 0.99% / 0.98%`, `Ts = 1.62 s`, `e_ss = (0.774, 0.577) mm`, `PID State = 3/3`, `Err = 0/0` | `Mp ≤ 10%`, `Ts ≤ 3.0 s`, `\|e_ss\| ≤ 1.0 mm` | **✅ PASS** |
| **TC-02** | Circle `R=80 mm, T=8 s` (Pure PID) | `track_RMSE = 2.635 mm`, `contour_RMSE = 2.547 mm`, `max_err = 3.028 mm` | `≤ 5.0 mm` both | **✅ PASS** |
| **TC-02** | **Circle `R=80 mm, T=8 s` (PID + FF)** | **`track_RMSE = 0.779 mm (-70%)`**, **`contour_RMSE = 0.420 mm (-83%)`** | `≤ 2.5 mm` both | **✅ PASS** |
| **TC-03** | Square `140×140 mm, 3 s/edge` | Corner overshoot **`7.216 mm`**; mid-edge `track = 0.837 mm`, `contour = 0.620 mm` | Corner `≤ 12.0 mm`, mid `≤ 3.5 / 3.0 mm` | **✅ PASS** |
| **TC-04** | Impulse disturbance `+150 mm/s (X)` | Peak excursion **`24.635 mm`** (`< 175 mm`), recovered in **`1.08 s`** (`-0.204 mm` steady) | No ball-off, recovery `≤ 3.0 s` | **✅ PASS** |
| **TC-05** | Live online `PID_Compact` tuning | Monotonic overshoot **`32.30% > 1.01% > 0.87%`**, hot-switch bump **`0.000°`**, `Err = 0` | Clear separation, bump `≤ 3.0°` | **✅ PASS** |
| **TC-06** | Ball-off & E-Stop safety interlocks | Single-scan latches `90` / `99`, smooth ramp to `0.0°`, premature reset rejected outside `±150 mm` | 1-scan latch, safe level, hysteresis reset | **✅ PASS** |
| **Perf** | S7 RTT (200 samples) &amp; SW COM (1,309 fr.) | S7 RTT **`0.209 ms`** mean (`0.338 ms` P95); SW COM **`64.67 ms` (`15.46 FPS`)**, `0` flips | RTT `< 5 ms`, SW `≥ 4 FPS` | **✅ PASS** |

<p align="center">
  <img src="./docs/eval/l2_traces/web_hmi_live.png" alt="60 FPS FastAPI Three.js PBR Web 3D dashboard and live f(x)/f(t) oscilloscope" width="96%" />
  <br />
  <sub><b>60 FPS Web PBR 3D &amp; Oscilloscope Dashboard</b>: Mounts all 11 SolidWorks <code>.glb</code> meshes with live <code>f(x)</code>/<code>f(t)</code> plots, online PID tuning, noise/bias/impulse injection, and real-time S7 telemetry (<code>CIRCLE 30</code>, <code>S7 RTT = 0.23 ms</code>, <code>PID S3/S3</code>)</sub>
</p>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/step_overshoot.png" alt="TC-01 live diagonal step overshoot and tilt plot" width="100%" /><br />
      <sub><b>TC-01 Step Response</b>: <code>Mp = 0.99% / 0.98%</code>, <code>Ts = 1.62 s</code>, <code>e_ss = (0.77, 0.58) mm</code></sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/circle_ff_comparison.png" alt="TC-02 circle tracking pure PID vs feedforward comparison" width="100%" /><br />
      <sub><b>TC-02 Circle FF Comparison</b>: Analytical feedforward cuts <code>track_RMSE</code> by <code>70%</code> and <code>contour_RMSE</code> by <code>83%</code></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/square_tracking.png" alt="TC-03 square trajectory tracking plot" width="100%" /><br />
      <sub><b>TC-03 Square Tracking</b>: <code>7.22 mm</code> corner overshoot, <code>0.62 mm</code> mid-edge contour RMSE</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/disturbance_and_tuning.png" alt="TC-04 impulse recovery and TC-05 online PID tuning comparison" width="100%" /><br />
      <sub><b>TC-04 Disturbance &amp; TC-05 Live Tuning</b>: <code>1.08 s</code> recovery from <code>+150 mm/s</code> impulse; strictly monotonic tuning presets</sub>
    </td>
  </tr>
</table>

---

## 30-Second Offline Quickstart (Zero Industrial Software Needed)

With the bundled 1:1 SCL-isomorphic `MockPLC` and 11 lightweight SolidWorks PBR `.glb` meshes (`~810 KB`), anyone with Python 3.11+ can run the full test suite and interactive 60 FPS 3D oscilloscope dashboard immediately:

```powershell
# 1. Create virtual environment & install dependencies (Python 3.11 / 3.12 recommended)
python -m venv .venv
.venv\Scripts\pip.exe install -r requirements.txt

# 2. Run all 32 offline unit, contract, control, safety & API tests
.venv\Scripts\python.exe -m pytest -v tests/

# 3. Launch the 60 FPS Web PBR 3D + Oscilloscope HMI (open http://127.0.0.1:8765/)
.venv\Scripts\python.exe bridge\run_l2.py --backend mock --port 8765
```

<details>
<summary>Expand live HIL co-simulation, CAD rebuild &amp; ADAMS commands (requires PLCSIM Advanced V9.0 / SOLIDWORKS 2026)</summary>

```powershell
# A. Full live L2 loop (S7-PLCSIM Advanced 192.168.0.1 + SOLIDWORKS 2026 COM + Web HMI)
.venv\Scripts\python.exe bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765

# B. Run automated live TC-01 ~ TC-06 acceptance suite
.venv\Scripts\python.exe sim\verify_l2_cosim.py --host 192.168.0.1 --sw

# C. Rebuild all 11 parametric parts, 0-interference assembly, .glb meshes & 48-frame Hero GIF
.venv\Scripts\python.exe cad\scripts\build_parts.py
.venv\Scripts\python.exe cad\scripts\build_assembly.py
.venv\Scripts\python.exe cad\scripts\export_meshes.py
.venv\Scripts\python.exe cad\scripts\render_long_trajectory.py --hero-gif --frames 48

# D. TC-07A ADAMS 2.5 s motor CSV export & automated friction calibration
.venv\Scripts\python.exe sim\adams_export_and_compare.py export
.venv\Scripts\python.exe sim\adams_export_and_compare.py compare --adams-csv <adams_csv> --scenario free_roll
```

See [`docs/environment.md`](./docs/environment.md) and [`.mcp.json.example`](./.mcp.json.example) for desktop setup details.
</details>

---

## Repository Structure

| Directory / File | Contents & Responsibility |
| --- | --- |
| [`specs/`](./specs/README.md) | Frozen `v1.0.0` single-source contracts (`dimensions.yaml`, `io-map.md`, `state-machine.md`, `control-spec.md`) |
| [`plc/`](./plc/README.md) | 7 plain-text S7-1500 sources (`1,211 LOC`), `BallPlate_S7_1500.zap21` archive, `KTP1200` setup checklist & PLCSIM probes |
| [`cad/`](./cad/README.md) | SOLIDWORKS 2026 1:1 assembly (11 `.SLDPRT` + 1 `.SLDASM`), 11 bundled PBR `.glb` meshes & COM build/render scripts |
| [`bridge/`](./bridge/README.md) | `5 ms` RK4 physics kernel, R-S-S kinematics, `196 B` codec, isomorphic `MockPLC`, zone-isolated S7 client, STA COM driver & 60 FPS Web HMI |
| [`sim/`](./sim/README.md) &amp; [`tests/`](./tests/) | Live `TC-01 ~ TC-06` verifier, `TC-07A` ADAMS calibration pipeline & 32-test offline `pytest` regression suite |
| [`docs/`](./docs/environment.md) | [`System Design Spec`](./docs/2026-12-22-ball-plate-design.md), [`Environment Guide`](./docs/environment.md), [`ADRs`](./docs/adr/README.md), [`Evaluation Reports`](./docs/eval/README.md) &amp; [`docs/assets/`](./docs/assets/) |

---

## Roadmap

| Phase | Scope | Status & Deliverables |
| --- | --- | --- |
| **Phase 0** | Boundary Probes & ADRs | ✅ Done — `Probe-A` (`PID_Compact` + WinCC concurrency) & `Probe-B` (R-S-S mates + Motion COM) locked in `ADR-0001` / `ADR-0002` |
| **Phase 1** | **L1 Contract, PLC & 1:1 CAD** | ✅ Done — Frozen `specs/`, 0-error S7-1500 dual `PID_Compact` + `KTP1200`, 0-interference 15-instance assembly & PBR `.glb` |
| **Phase 2** | **L2 Live Co-Sim, Web 3D & ADAMS** | ✅ Done — `TC-01 ~ TC-06` 6/6 live PASS (`15.46 FPS` SW / `0.209 ms` RTT), 60 FPS Web HMI, `TC-07A/B` & 32/32 offline tests |
| **Phase 3** | **Advanced Extensions (Planned)** | 🔜 Planned — Figure-8 Lissajous trajectory, SOLIDWORKS Simulation FEA on U-joint/brackets & physical camera/servo HIL |

---

## Related Projects

Part of the same contract-first industrial PLC × SOLIDWORKS digital-twin showcase series:

- **[`elevator-plc-cad-lab`](https://github.com/soeasy13142/elevator-plc-cad-lab)** — 5-Floor Full-Collective Passenger Elevator (800 kg / 1:1 scale): Siemens S7-1500 `SCL` (1,410 LOC / `TC-01~16`) × SOLIDWORKS 2026 21-instance assembly & Simulation FEA stiffening optimization × Real-Time Co-Sim.

---

## License

Released under the [MIT License](./LICENSE). See [`CHANGELOG.md`](./CHANGELOG.md) for milestone history.
