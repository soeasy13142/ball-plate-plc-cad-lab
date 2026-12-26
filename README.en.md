<div align="center">

# ball-plate-plc-cad-lab

**2-DOF Ball-and-Plate Digital Twin · Siemens S7-1500 Dual Native `PID_Compact` × SOLIDWORKS 2026 1:1 R-S-S Assembly × 60 FPS WebGL Co-Simulation**

[简体中文](./README.md) | **English**

[![PLC: Siemens S7-1500 Dual PID_Compact](https://img.shields.io/badge/PLC-Siemens%20TIA%20V21.1%20%7C%20S7--1500%20PID__Compact-009999.svg)](./plc/README.md)
[![CAD & Motion: SOLIDWORKS 2026](https://img.shields.io/badge/CAD%20%26%20Motion-SOLIDWORKS%202026%20%7C%20R--S--S%20%26%20ADAMS-E31837.svg)](./cad/README.md)
[![Co-Sim: PLCSIM Adv ↔ RK4 ↔ SW COM](https://img.shields.io/badge/Co--Sim-PLCSIM%20Adv%20V9%20%E2%86%94%20RK4%20%E2%86%94%20SW%20COM-0A66C2.svg)](./docs/eval/phase2-l2-cosim-and-adams-report.md)
[![Tests: 32/32 pytest](https://img.shields.io/badge/Offline%20Tests-32%2F32%20Passed-brightgreen.svg)](./tests/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

<br />

<img src="./docs/assets/ball_plate_demo.gif" alt="SOLIDWORKS 2026 1:1 2-DOF Ball-and-Plate Circle and Square Closed-Loop Playback Demo" width="88%" />

<sub>SOLIDWORKS 2026 1:1 parametric R-S-S ball-and-plate assembly (11 parts / 15 instances / 0 interferences across 5 extreme poses) replaying live <code>S7-PLCSIM Advanced V9.0</code> closed-loop Circle (<code>R = 80 mm</code>) and Square (<code>140×140 mm</code>) trajectories</sub>

</div>

---

## Overview & Engineering Highlights

An end-to-end hardware-in-the-loop (HIL) digital twin for a **desktop 2-DOF ball-and-plate system** (`400×400 mm` aluminum plate + central Cardan U-joint + dual orthogonal rotary-servo R-S-S spherical linkages + `Ø25 mm` steel ball), closing the full loop from **Siemens S7-1500 dual native `PID_Compact` & WinCC HMI → SOLIDWORKS 2026 zero-interference 1:1 assembly → 200 Hz RK4 nonlinear physics × PLCSIM Advanced × async SW COM × 60 FPS WebGL co-simulation → ADAMS short-window 3D contact calibration**.

- **Dual Native `PID_Compact` Control & Bumpless Feedforward**: Implemented `1,211 LOC` of modular `SCL`/`DB` inside deterministic `OB30 (20 ms / 50 Hz)` plus a 3-screen `KTP1200 Basic PN` HMI (TIA Portal V21.1 compile **`0 Errors`**). Explicitly locked `20 ms` sampling to eliminate the native `1.0 s` default cycle trap, introduced bidirectional origin-entry `HOMING` for **`0.000°` bumpless `DWeighting (0↔1)` switching**, and added analytical acceleration feedforward cutting circle tracking RMSE by **`70%`** (`0.779 mm`) and contour RMSE by **`83%`** (`0.420 mm`).
- **SOLIDWORKS 2026 1:1 Parametric R-S-S Zero-Interference CAD**: Generated **11 parts / 15 instances / 42 mates** programmatically via Python COM from a single dimension contract. First-class `RefPoint` spherical joints and `90°`-offset angle mates eliminate zero-crossing flips—achieving **`0` interferences** across 5 extreme poses, **`0.0000°`** 3D crank IK agreement, and **`15.46 FPS`** live async COM rendering (`1,309` frames, `0` flips).
- **Real-Time Decoupling & Zone-Isolated `DB100` Concurrency**: Decoupled `200 Hz` RK4 Euler-Lagrange physics and `50 Hz` S7 communication from slow CAD rendering via a `latest-frame-wins` STA COM thread. Cyclic polling writes exclusively to `SimSensor (bytes 72..103)` in non-optimized `DB100 (196 B)`, running `python-snap7` (**`0.209 ms`** RTT) concurrently with `WinCC RT Simulator` (**`0.422 ms`** RTT) with zero write collisions.
- **ADAMS Contact Calibration & 30-Second Offline Reproducibility**: Quantified double-integrator open-loop `t²` divergence to separate `0..2.5 s` SolidWorks Motion (ADAMS) friction calibration from long-horizon kinematic playback. Ships with **11 lightweight PBR `.glb` meshes (`~810 KB`)** and a 1:1 SCL-isomorphic `MockPLC`, running all `32/32 pytest` checks and the 60 FPS Web 3D dashboard in 30 seconds without industrial software.

---

## System Architecture

```mermaid
flowchart LR
    Specs["specs/ Unified Contract<br/>Dimensions · R-S-S · DB100(196B) · Gates"]
    Specs --> PLC["plc/ Siemens S7-1500 (TIA V21.1)<br/>OB30 Dual PID_Compact + KTP1200 WinCC"]
    Specs --> CAD["cad/ SOLIDWORKS 2026 1:1 Assembly<br/>11 Parts / 15 Inst. · 0 Interf. · PBR .glb"]
    PLC <-->|"Zone-Isolated DB100(72..103)<br/>50 Hz · 0.209 ms RTT"| Bridge["bridge/ Real-Time Twin Core<br/>200 Hz RK4 Physics + FastAPI + 60 FPS WebGL"]
    Bridge -->|"Async STA COM<br/>15.46 FPS · Non-Blocking"| CAD
    Bridge -->|"2.5 s Servo CSV"| ADAMS["sim/ &amp; ADAMS Verification<br/>TC-07A Contact Calib. · 32/32 pytest"]
```

> See [`plc/README.md`](./plc/README.md), [`specs/README.md`](./specs/README.md), and [`docs/adr/`](./docs/adr/README.md) for the `OB30` pipeline, 8-state safety FSM, `DB100` memory map, and ADRs.

---

## Live Showcase & Closed-Loop Verification

<p align="center">
  <img src="./docs/eval/l2_traces/web_hmi_live.png" alt="60 FPS FastAPI Three.js PBR Web 3D dashboard and live f(x)/f(t) oscilloscope" width="96%" />
  <br />
  <sub><b>60 FPS Web PBR 3D &amp; Oscilloscope Dashboard</b>: Renders all 11 SolidWorks <code>.glb</code> meshes with real-time <code>f(x)</code>/<code>f(t)</code> plots, live <code>PID_Compact</code> hot-tuning, feedforward toggle, disturbance injection, and E-Stop controls (header shows live <code>S7 RTT = 0.23 ms</code>, <code>PID S3/S3</code>)</sub>
</p>

<table>
  <tr>
    <td width="55%" align="center">
      <img src="./docs/eval/tia_hmi_compile_0_errors.png" alt="TIA Portal V21.1 S7-1500 and KTP1200 Basic PN compile 0 errors capture" width="100%" /><br />
      <sub><b>TIA Portal V21.1 Compile (<code>0 Errors</code>)</b>: <code>CPU 1511-1 PN</code> dual native <code>PID_Compact</code> &amp; <code>KTP1200 Basic PN</code> 3-screen / 28-tag configuration</sub>
    </td>
    <td width="45%" align="center">
      <img src="./docs/eval/sw_assembly_preview.png" alt="SOLIDWORKS 2026 1:1 high-contrast R-S-S Ball-and-Plate assembly preview" width="100%" /><br />
      <sub><b>SOLIDWORKS 2026 1:1 Parametric Assembly</b>: Matte silver aluminum plate, bright red <code>Ø25 mm</code> steel ball, central Cardan U-joint &amp; orthogonal R-S-S linkages (<code>0</code> interference across 5 extreme poses)</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/circle_ff_comparison.png" alt="TC-02 circle tracking pure PID vs feedforward comparison" width="100%" /><br />
      <sub><b>TC-02 Circle Feedforward</b>: Analytical feedforward reduces <code>track_RMSE</code> by <code>70%</code> (<code>0.78 mm</code>) and <code>contour_RMSE</code> by <code>83%</code> (<code>0.42 mm</code>)</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/disturbance_and_tuning.png" alt="TC-04 impulse recovery and TC-05 online PID tuning comparison" width="100%" /><br />
      <sub><b>TC-04 Disturbance &amp; TC-05 Live Tuning</b>: Recovers from <code>+150 mm/s</code> impulse in <code>1.08 s</code>; strictly monotonic overshoot across 3 online PID presets</sub>
    </td>
  </tr>
</table>

### Live L2 Closed-Loop Benchmarks (`PLCSIM Adv V9.0 + 200 Hz RK4 + SW 2026`)

Automated verification scripts and raw logs are archived in [`sim/verify_l2_cosim.py`](./sim/verify_l2_cosim.py), [`l2_cosim_results.json`](./docs/eval/l2_traces/l2_cosim_results.json), and the [`Phase 2 Acceptance Report`](./docs/eval/phase2-l2-cosim-and-adams-report.md):

| Case | Scenario & Excitation | Verified Live Result | Contract Gate | Verdict |
| --- | --- | --- | --- | --- |
| **TC-01** | Diagonal step `(0,0)→(80,60) mm` | `Mp = 0.99% / 0.98%`, `Ts = 1.62 s`, `e_ss = (0.77, 0.58) mm` | `Mp ≤ 10%`, `Ts ≤ 3.0 s`, `\|e_ss\| ≤ 1.0 mm` | **✅ PASS** |
| **TC-02** | Circle `R=80 mm, T=8 s` (PID → **+FF**) | `track`: `2.635 →` **`0.779 mm (-70%)`**; `contour`: `2.547 →` **`0.420 mm (-83%)`** | PID `≤ 5.0 mm`; +FF `≤ 2.5 mm` | **✅ PASS** |
| **TC-03** | Square `140×140 mm, 3 s/edge` | Corner overshoot **`7.22 mm`**; mid-edge `track = 0.84 mm` / `contour = 0.62 mm` | Corner `≤ 12.0 mm`, mid `≤ 3.5 / 3.0 mm` | **✅ PASS** |
| **TC-04** | Impulse disturbance `+150 mm/s (X)` | Peak **`24.64 mm`** (`< 175 mm` ball-off), settled in **`1.08 s`** | No ball-off, recovery `≤ 3.0 s` | **✅ PASS** |
| **TC-05** | Online 3-preset `PID_Compact` tuning | Overshoot **`32.30% > 1.01% > 0.87%`**, bump **`0.000°`**, `Err = 0` | Clear separation, bump `≤ 3.0°` | **✅ PASS** |
| **TC-06** | Ball-off & E-Stop safety interlocks | Single-scan latch `90 / 99`, ramp to `0.0°`, reset blocked outside `±150 mm` | `≤ 20 ms` latch, hysteresis reset | **✅ PASS** |
| **Perf** | S7 RTT (200) &amp; SW COM (1,309 fr.) | S7 RTT **`0.209 ms`** (P95 `0.338 ms`); SW COM **`15.46 FPS`**, `0` flips | RTT `< 5 ms`, SW `≥ 4 FPS` | **✅ PASS** |

<details>
<summary><b>Expand Additional Captures</b>: TC-01 Step, TC-03 Square, TC-07A ADAMS Calibration, TC-07B 8-Frame Storyboard &amp; Live WinCC Simulator</summary>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/step_overshoot.png" alt="TC-01 live diagonal step overshoot and tilt plot" width="100%" /><br />
      <sub><b>TC-01 Diagonal Step</b>: <code>Mp = 0.99% / 0.98%</code>, <code>Ts = 1.62 s</code>, <code>e_ss = (0.77, 0.58) mm</code></sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/square_tracking.png" alt="TC-03 140x140 mm square trajectory tracking plot" width="100%" /><br />
      <sub><b>TC-03 Square Tracking</b>: <code>7.22 mm</code> corner overshoot, <code>0.62 mm</code> mid-edge contour RMSE</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/adams_drift_analysis.png" alt="TC-07A rolling friction sensitivity envelope and open-loop drift proof" width="100%" /><br />
      <sub><b>TC-07A ADAMS Calibration &amp; t<sup>2</sup> Drift Proof</b>: <code>+3.0°</code> free-roll friction envelope &amp; <code>2.5 s</code> calibration window</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/sw_kinematic_storyboard.png" alt="TC-07B SOLIDWORKS 2026 16 s circle and square 8-frame storyboard" width="100%" /><br />
      <sub><b>TC-07B 8-Frame Storyboard</b>: Automated SOLIDWORKS 2026 playback along the live 16 s Circle + Square trace (<code>4.31 s</code> render)</sub>
    </td>
  </tr>
</table>

<p align="center">
  <img src="./docs/eval/wincc_simulator_verified.png" alt="WinCC RT Advanced Simulator KTP1200 Basic PN connected to PLCSIM Advanced" width="68%" />
  <br />
  <sub><b>WinCC RT Advanced Simulator Online</b>: <code>KTP1200 Basic PN</code> connected to <code>192.168.0.1</code> refreshing <code>CycleCounter (+331333)</code> concurrently with <code>python-snap7</code> (<code>0.422 ms</code> RTT, 0 collisions)</sub>
</p>

</details>

---

## 30-Second Offline Quickstart (Zero Industrial Software Needed)

With the bundled 1:1 SCL-isomorphic `MockPLC` and 11 SolidWorks `.glb` meshes, run all tests and the 60 FPS Web 3D dashboard in 3 commands (Python 3.11+):

```powershell
python -m venv .venv
.venv\Scripts\pip.exe install -r requirements.txt
.venv\Scripts\python.exe -m pytest -v tests/                               # 32/32 offline regression tests
.venv\Scripts\python.exe bridge\run_l2.py --backend mock --port 8765       # Open http://127.0.0.1:8765/
```

<details>
<summary>Expand live HIL co-simulation, CAD rebuild &amp; ADAMS commands (requires PLCSIM Advanced V9.0 / SOLIDWORKS 2026)</summary>

```powershell
.venv\Scripts\python.exe bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765  # Live L2 loop
.venv\Scripts\python.exe sim\verify_l2_cosim.py --host 192.168.0.1 --sw                        # TC-01~06 live suite
.venv\Scripts\python.exe cad\scripts\build_parts.py                                            # Rebuild 11 parametric parts
.venv\Scripts\python.exe cad\scripts\build_assembly.py                                         # Rebuild 0-interference assembly
.venv\Scripts\python.exe cad\scripts\export_meshes.py                                          # Export 11 PBR .glb meshes
.venv\Scripts\python.exe cad\scripts\render_long_trajectory.py --hero-gif --frames 48          # Render 48-frame Hero GIF
.venv\Scripts\python.exe sim\adams_export_and_compare.py export                                # TC-07A ADAMS CSV export
```

See [`docs/environment.md`](./docs/environment.md) for desktop toolchain versions and setup details.
</details>

---

## Repository Navigation & Related Projects

| Directory | Contents & Deep-Dive Entry Points |
| --- | --- |
| [`specs/`](./specs/README.md) | Frozen electromechanical & control contracts: `dimensions.yaml`, `io-map.md` (`DB100 196 B`), `state-machine.md`, `control-spec.md` |
| [`plc/`](./plc/README.md) | 7 plain-text S7-1500 sources (`1,211 LOC`), `BallPlate_S7_1500.zap21` archive, `KTP1200` checklist & PLCSIM probes |
| [`cad/`](./cad/README.md) | SOLIDWORKS 2026 assembly (11 `.SLDPRT` + 1 `.SLDASM`), 11 bundled PBR `.glb` meshes & COM build/check scripts |
| [`bridge/`](./bridge/README.md) | `5 ms` RK4 physics kernel, R-S-S kinematics, `196 B` codec, `MockPLC`, zone-isolated S7 client, STA COM driver & Web HMI |
| [`sim/`](./sim/README.md) &amp; [`tests/`](./tests/) | Live `TC-01~06` verifier, `TC-07A` ADAMS calibration pipeline & 32-test offline `pytest` regression suite |
| [`docs/`](./docs/eval/README.md) | [`System Design Spec`](./docs/2026-12-22-ball-plate-design.md) · [`ADRs`](./docs/adr/README.md) · [`Evaluation Report`](./docs/eval/phase2-l2-cosim-and-adams-report.md) · [`Environment Guide`](./docs/environment.md) |

**Related Industrial Digital-Twin Project**: [**`elevator-plc-cad-lab`**](https://github.com/soeasy13142/elevator-plc-cad-lab) — 5-Floor Full-Collective Passenger Elevator (800 kg / 1:1 scale): Siemens S7-1500 `SCL` (1,410 LOC / `TC-01~16`) × SOLIDWORKS 2026 21-instance assembly & Simulation FEA stiffening optimization × Real-Time Co-Sim.

---

<sub>Released under the [MIT License](./LICENSE) · Version history in [`CHANGELOG.md`](./CHANGELOG.md)</sub>
