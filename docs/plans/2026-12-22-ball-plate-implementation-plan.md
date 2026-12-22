# 2-DOF Ball-and-Plate Balancing System Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a complete digital-twin HIL 2-DOF ball-and-plate balancing system under `projects/ball-plate/` combining a 1:1 parametric SolidWorks 2026 R-S-S linkage assembly + ADAMS Motion short-window physics calibration, a Siemens S7-1500 `OB30 (20 ms)` dual native `PID_Compact` controller (0 Error/0 Warning), a native `WinCC RT Advanced` HMI (`f(x)`/`f(t)` curves), and a `5 ms` RK4 Lagrangian co-simulation bridge with a 60 FPS WebGL/oscilloscope acceptance panel.

**Architecture:** Dual-engine closed-loop co-simulation — a `5 ms` (`200 Hz`) Python Euler-Lagrange nonlinear physics engine communicates with `S7-PLCSIM Advanced V9.0` (`OB30 20 ms`, `DB100` 196 B non-optimized block, `~0.3 ms` RTT) while decoupled async threads drive live SolidWorks 2026 COM (`5–10 FPS`) and a 60 FPS Three.js/oscilloscope Web UI alongside `WinCC RT Advanced Simulator`. Short-horizon (`2–3 s`) closed-loop/free-roll servo traces are cross-validated in SolidWorks Motion (ADAMS) under real 3D contact/gravity/rolling friction, while full `12–16 s` circle/square runs are rendered kinematically in SolidWorks.

**Tech Stack:** Python 3.11 (`.venv`, `pyyaml`, `numpy`, `pywin32`, `python-snap7`, `fastapi`, `uvicorn`, `matplotlib`, `pytest`), SOLIDWORKS 2026 SP05.4 (`cmotionsw.dll` Motion), Siemens TIA Portal V21.1 (`CPU 1511-1 PN V2.5`, `OB30`, native `PID_Compact` TO, `WinCC RT Advanced V21.1 + Simulator`), `S7-PLCSIM Advanced V9.0` (`192.168.0.1`), Three.js + HTML5 Canvas.

**Spec:** [`projects/ball-plate/docs/2026-12-22-ball-plate-design.md`](../2026-12-22-ball-plate-design.md)

---

## Global Constraints

- **Subproject Isolation:** All new assets live strictly inside `projects/ball-plate/`; do NOT modify any existing elevator files in root `cad/`, `plc/`, `bridge/`, `specs/`, `sim/`, or `tests/`.
- **External TIA Workspace:** Unpacked TIA Portal project lives outside the git repo at `<PARENT_DIR>\ball-plate-tia-workspace\BallPlate_S7_1500`; git only stores exported `.scl`/`.db` in `projects/ball-plate/plc/src/` and compressed `.zap21` in `projects/ball-plate/plc/archive/`.
- **Single-IDE Mutual Exclusion:** Never run TIA Portal and SolidWorks COM automation simultaneously; verify zero blocking modal dialogs before desktop COM/Openness calls.
- **Native-First + Guided GUI Policy:** Do NOT replace native `PID_Compact` TO with a fake SCL PID unless explicitly approved in writing by the user; for Openness/COM gaps (`PID_Compact` TO creation, WinCC `f(x)`/`f(t)` widgets, ADAMS 3D contact/CSV motor import), provide exact step-by-step GUI checklists.
- **Coordinate & Sign Convention:** SolidWorks `+Y` up (`Y_sw=0` at base bottom, `Y_pivot=180.0 mm`, `Y_plate_top=212.0 mm`); 2D board `+x = +X_sw`, `+y = -Z_sw`; `θ_x > 0` / `θ_y > 0` tilts `+x` / `+y` edge DOWN so both `PID_Compact_X` and `PID_Compact_Y` use positive plant gain (`InvertControlLogic = FALSE`).
- **Mechanical Envelope & Flat Surface:** `400×400 mm` rolling area (`±200 mm`, physical wall bounce `±187.5 mm`, software `BallOffPlate` trip `±175 mm`), `Ø25.0 mm` steel ball (`R_b=12.5 mm`), R-S-S linkage (`L_a=135 mm, r_c=55 mm, L_rod=100 mm`, servo shafts `(80, 80, 0)` / `(0, 80, -80) mm`, compact `Ø8×32 mm` U-joint cross), working tilt `[-15°, +15°]²`, mechanical clearance `±18°`, zero grooves on rolling surface.
- **SolidWorks 2026 COM Rules:** Follow `.agents/skills/solidworks-elevator-com/SKILL.md` (explicit `gb_part.prtdot`/`gb_assembly.asmdot`, dynamic `RefPlane` discovery, `AddToDB=True`, `com_get`, `AddMate5` 15-arg `VT_BYREF`, `SaveAs3`, `ActivateModelTab` before L2 driving).
- **Rebuildable Meshes:** Root `.gitignore` ignores `*.glb` / `*.stl`; `cad/exports/` is generated locally by `cad/scripts/export_meshes.py` and never committed.
- **Phase Gate Discipline:** Complete Phase 0 (`Probe-A` & `Probe-B` + ADRs) and confirm with user before freezing `specs/` (Phase 1); confirm Phase 1 L1 evidence before starting Phase 2.

---

## Review Focus

1. **Invalid/NaN/Out-of-Range HMI or Web Parameters (`Kp <= 0`, `Ti < 0`, `Td < 0`, `TiltLimit_deg > 15`, `CircleRadius_mm > 150`, `NaN`/`Inf`):** Must be rejected (`400` in Web API) or safely clamped in `protocol.py`, `kinematics.py`, and PLC `OB1`/`FB_SafetyFSM` so neither `PID_Compact` nor SolidWorks mates ever receive `NaN` or hit kinematic lockup. *(Pinned in Tasks 4, 7, 11)*
2. **Mid-Motion Mode Switch (`SETPOINT ↔ CIRCLE ↔ SQUARE`) & Online Tuning / `DWeighting` Switch Bump:** Switching mode or updating `Kp/Ti/Td` while the ball is moving must be bumpless (single-cycle tilt jump `≤ 3.0°`, zero `PID_Compact` error bits, smooth trajectory entry). *(Pinned in Tasks 1, 5, 12)*
3. **Ball-Off-Plate (`|x|>175`, `|y|>175`, or `BallDetected=FALSE`) & E-Stop Latched Recovery:** Must latch `FAULT_BALL_OFF (90)` or `FAULT_ESTOP (99)` within 1 `OB30` cycle (`20 ms`), ramp plate smoothly to `(0°, 0°)` (max ramp rate `30°/s`), refuse re-enable while fault persists, and recover cleanly to `IDLE` only on `FaultReset` rising edge after safe condition returns. *(Pinned in Tasks 5, 7, 12)*
4. **Slow/Stalled SolidWorks COM Rebuild or Locked Motion Tab:** Must never stall or add jitter to the `5 ms` physics / `20 ms` PLC loop; must invoke `ActivateModelTab` on attach, drop superseded frames (latest-wins), skip idle deadband frames, and clamp angles to `[-15°, +15°]` / `[-60°, +60°]` before writing mates. *(Pinned in Task 10)*
5. **Concurrent `DB100` Write Race Between `WinCC RT Advanced Simulator` and Python Bridge:** Periodic L2 bridge ticks must ONLY write `SimSensor` bytes (`72..103`) and NEVER overwrite `Cmd` bytes (`0..71`) unless executing an explicit user command, preventing stale cache from clobbering live WinCC edits. *(Pinned in Tasks 1, 9)*

---

## File Structure

```text
projects/ball-plate/
├── README.md                                  # Quickstart, architecture overview & run commands
├── requirements.txt                           # Subproject Python deps (extends root: numpy, fastapi, uvicorn, matplotlib, httpx)
├── docs/
│   ├── 2026-12-22-ball-plate-design.md        # Approved design specification
│   ├── plans/2026-12-22-ball-plate-implementation-plan.md
│   ├── adr/
│   │   ├── 0001-plc-pid-and-wincc-architecture.md   # Probe-A outcomes (PID_Compact TO, DWeighting, WinCC+snap7)
│   │   └── 0002-sw-linkage-and-adams-workflow.md    # Probe-B outcomes (R-S-S mates FPS, SW Motion COM vs GUI)
│   └── eval/
│       ├── phase0-probe-a-plc-wincc.md              # Probe-A measurements & evidence
│       ├── phase0-probe-b-sw-motion.md              # Probe-B measurements & evidence
│       └── phase2-l2-cosim-and-adams-report.md      # Full TC-01..TC-07B acceptance report + KPIs + plots
├── specs/
│   ├── dimensions.yaml                        # Single source of truth for CAD geometry, mass/inertia & mate names
│   ├── io-map.md                              # Exact 196-byte DB100 (BallPlateIO_DB) offset & bit contract
│   ├── state-machine.md                       # Safety/mode FSM states, transitions & interlock invariants
│   └── control-spec.md                        # OB30 20ms PID_Compact gains, feedforward & TC-01..TC-07B KPI gates
├── cad/
│   ├── scripts/
│   │   ├── sw_common.py                       # Reusable SolidWorks 2026 COM helpers (com_get, AddMate5, RefPlane, SaveAs3)
│   │   ├── probe_b_rss_and_motion.py          # Phase 0 Probe-B: minimal R-S-S mate bench + cmotionsw.dll capability probe
│   │   ├── build_parts.py                     # Parametric builder for all 11 .SLDPRT parts + mass/bbox validation
│   │   ├── build_assembly.py                  # Parametric builder for BallPlateAssembly.SLDASM + 5-pose 0-interference check
│   │   ├── export_meshes.py                   # Exports per-part .glb/.STL to cad/exports/ (local, gitignored)
│   │   └── render_long_trajectory.py          # TC-07B: kinematic playback of 12-16s circle/square trace in SW -> frames/AVI
│   └── models/                                # Committed .SLDPRT (11 files) + BallPlateAssembly.SLDASM
├── plc/
│   ├── src/                                   # Exported TIA text sources: BallPlateIO_DB.db, OB1/OB30/FB_*.scl
│   ├── archive/BallPlate_S7_1500.zap21        # Compressed TIA V21.1 archive (PLC + PID_Compact TOs + WinCC RT Adv)
│   └── scripts/
│       ├── probe_a_plcsim_concurrent.py       # Phase 0 Probe-A: OB30 PID_Compact, DWeighting & WinCC+snap7 byte-isolation probe
│       └── verify_plcsim_standalone.py        # Phase 1 standalone PLCSIM Advanced verification (UseExternalSensor=FALSE)
├── bridge/
│   ├── __init__.py
│   ├── kinematics.py                          # Exact R-S-S inverse & forward kinematics + workspace/singularity validation
│   ├── protocol.py                            # Strict 196-byte DB100 pack/unpack (Cmd, SimSensor, Actuator, Telemetry)
│   ├── physics.py                             # 5 ms RK4 coupled Lagrangian ball-plate dynamics + servo 2nd-order + non-idealities
│   ├── mock_plc.py                            # Pure-Python reference S7-1500 OB30/PID_Compact/FSM backend for offline TDD
│   ├── plc_client.py                          # Zone-isolated python-snap7 client + MockPLCClient adapter
│   ├── sw_driver.py                           # Decoupled STA COM worker thread driving SolidWorks 2026 at 5-10 FPS
│   ├── engine.py                              # 200 Hz physics + 50 Hz PLC coordinator, KPI metrics, trace recorder
│   ├── web_server.py                          # FastAPI + SSE/WebSocket API with strict input validation
│   ├── run_l2.py                              # CLI entrypoint (--backend snap7|mock, --sw, --host, --port)
│   └── web/
│       ├── index.html                         # Industrial control/oscilloscope/3D dashboard layout
│       ├── styles.css                         # Responsive layout & telemetry styling
│       ├── app.js                             # Live f(x) trajectory & f(t) overshoot Canvas plots, tuning & disturbance controls
│       └── viewer3d.js                        # 60 FPS Three.js viewer loading local SW-exported .glb parts
├── sim/
│   ├── verify_l2_cosim.py                     # End-to-end TC-01..TC-06 runner against live PLCSIM Adv + SW + Web
│   └── adams_export_and_compare.py            # TC-07A: exports 2-3s motor CSVs, parses ADAMS output CSV, calibrates friction & plots
└── tests/
    ├── test_specs_contract.py                 # Validates dimensions.yaml, 961-pt R-S-S reach, U-joint clearance, DB100 offsets
    ├── test_kinematics.py                     # R-S-S IK/FK round-trip, 961-pt transmission angle >=45°, NaN/clamp safety
    ├── test_protocol.py                       # 196-byte DB100 round-trip, exact Siemens alignment, NaN/Inf rejection
    ├── test_physics_and_mock_plc.py           # Energy/rolling 5/7g verification, servo lag, wall bounce, offline TC-01..TC-06 & bumpless switch
    ├── test_plc_client.py                     # Byte-range write isolation (SimSensor never touches Cmd), reconnect handling
    ├── test_sw_driver.py                      # Latest-wins drop, ActivateModelTab call, angle clamps, idle deadband (mocked COM)
    ├── test_engine.py                         # KPI computation (Mp, Ts, ess, track/contour RMSE), disturbance injection, CSV export
    └── test_web_api.py                        # FastAPI endpoints, SSE stream, 400 validation on NaN/out-of-range tuning/commands
```

---

## Phase 0 — Feasibility Probes & Architecture Decisions (ADR Gate)

### Task 1: Phase 0 `Probe-A` — TIA Portal `PID_Compact` + `OB30` + `PLCSIM Advanced` + `WinCC RT Advanced` 并发探针与 `ADR-0001`

**Files:**
- Create: `projects/ball-plate/requirements.txt`
- Create: `projects/ball-plate/plc/scripts/probe_a_plcsim_concurrent.py`
- Create: `projects/ball-plate/docs/eval/phase0-probe-a-plc-wincc.md`
- Create: `projects/ball-plate/docs/adr/0001-plc-pid-and-wincc-architecture.md`

**Interfaces:**
- Consumes: Installed `TIA Portal V21.1`, `tia-portal` MCP, `S7-PLCSIM Advanced V9.0` (`192.168.0.1`), `WinCC RT Advanced Simulator`.
- Produces: Verified facts & ADR locking (1) `PID_Compact` TO creation path (Openness XML vs guided GUI), (2) runtime `DWeighting` (`c=0↔1`) live-switch behavior in Auto mode (or exact fallback), (3) simultaneous `WinCC RT Advanced Simulator` + `python-snap7` zone-isolated `DB100` access RTT and conflict check.

- [ ] **Step 1: Prepare Python 3.11 virtual environment & subproject dependencies**

Create `projects/ball-plate/requirements.txt` listing `pyyaml>=6.0`, `numpy>=1.26`, `pywin32>=306; sys_platform == "win32"`, `python-snap7>=2.0`, `fastapi>=0.115`, `uvicorn[standard]>=0.30`, `matplotlib>=3.9`, `pytest>=8.0`, `httpx>=0.27`.
Run: `uv venv --python 3.11 .venv && uv pip install --python .venv\Scripts\python.exe -r requirements.txt -r projects\ball-plate\requirements.txt`
Expected: Exit code `0`; `.venv\Scripts\python.exe -c "import snap7, win32com.client, numpy, fastapi, matplotlib; print('OK')"` prints `OK`.

- [ ] **Step 2: Create minimal TIA probe project outside repo (`<PARENT_DIR>\ball-plate-phase0-probes\probe-a\`)**

Ensure SolidWorks is closed and TIA Portal V21.1 is open. Create a minimal `S7-1500 CPU 1511-1 PN V2.5` (`192.168.0.1`) probe project via `tia-portal` MCP (or brief GUI create + `bind_project` if `read-write` confirmation times out per `tia-portal-s7-1500-scl` skill). Add non-optimized `DB100`, `OB30 (CyclicInterrupt, 20000 µs)`, and attempt Openness XML import of a native `PID_Compact` TO; if Openness rejects TO instantiation, record the exact Siemens exception and guide the user through the 30-second GUI step (`Add new object -> Technology object -> PID Control -> PID_Compact`).

- [ ] **Step 3: Write `projects/ball-plate/plc/scripts/probe_a_plcsim_concurrent.py`**

Implement CLI script connecting to `192.168.0.1` via `python-snap7` that:
1. Measures 200 cycles of `DB100` `SimSensor`-only write + `Actuator`/`Telemetry` read RTT (`mean`, `p95`, `max`);
2. Exercises `PID_Compact` in Auto mode (`Mode=3`) at `OB30 = 20 ms`, toggling `DWeighting` from `0.0` to `1.0` while non-zero setpoint/PV ramp is active, logging `PidState`, `ErrorBits`, and single-cycle output delta `|u[k] - u[k-1]|` to verify bumplessness (Review Focus #2);
3. Runs a 10-second byte-range isolation soak while `WinCC RT Advanced Simulator` writes `Cmd` (`offset 0..71`) and Python writes ONLY `SimSensor` (`offset 72..103`), asserting zero overwritten `Cmd` bytes (Review Focus #5).

- [ ] **Step 4: Execute `Probe-A` on live `PLCSIM Advanced V9.0` + `WinCC RT Advanced Simulator`**

Download probe PLC to `PLCSIM Advanced V9.0` (`192.168.0.1`), start minimal `WinCC RT Advanced Simulator` pointing at `DB100`, and run:
`.\.venv\Scripts\python.exe projects\ball-plate\plc\scripts\probe_a_plcsim_concurrent.py --host 192.168.0.1`
Expected: `PID_Compact` runs in `Mode=3` (`ErrorBits=0`), RTT `< 5 ms`, concurrent WinCC + snap7 write test logs `0` clobbered `Cmd` bytes, and `DWeighting` behavior is conclusively measured.

- [ ] **Step 5: Document `Probe-A` report and `ADR-0001`, then commit**

Write `projects/ball-plate/docs/eval/phase0-probe-a-plc-wincc.md` with raw numbers and `projects/ball-plate/docs/adr/0001-plc-pid-and-wincc-architecture.md` locking the exact `PID_Compact` TO workflow, `DWeighting` mode-switch strategy (live switch vs brief transition/vel+acc FF fallback), and WinCC RT Advanced collaboration boundary. Close TIA project with `close_project(saveBeforeClose=true)` and close TIA GUI before Task 2.
Commit: `git add projects/ball-plate/requirements.txt projects/ball-plate/plc/scripts/probe_a_plcsim_concurrent.py projects/ball-plate/docs/eval/phase0-probe-a-plc-wincc.md projects/ball-plate/docs/adr/0001-plc-pid-and-wincc-architecture.md && git commit -m "docs(ball-plate): complete Phase 0 Probe-A (PID_Compact + WinCC) and ADR-0001"`

---

### Task 2: Phase 0 `Probe-B` — SolidWorks R-S-S 球铰配合性能与 `SolidWorks Motion (cmotionsw.dll)` 探针与 `ADR-0002`

**Files:**
- Create: `projects/ball-plate/cad/scripts/sw_common.py`
- Create: `projects/ball-plate/cad/scripts/probe_b_rss_and_motion.py`
- Create: `projects/ball-plate/docs/eval/phase0-probe-b-sw-motion.md`
- Create: `projects/ball-plate/docs/adr/0002-sw-linkage-and-adams-workflow.md`

**Interfaces:**
- Produces in `sw_common.py`:
  - `com_get(obj, attr: str)` — late-binding property/method safe accessor
  - `connect_sw() -> Any` — attaches/launches SolidWorks 2026
  - `get_ref_planes(model) -> tuple[str, str, str]` — discovers `[Front, Top, Right]` localized RefPlane names
  - `activate_model_tab(asm) -> None` — invokes `ModelViewManager.ActivateModelTab` via `DISPATCH_METHOD`
  - `add_mate_15(asm, mate_type: int, align: int, flip: bool, dist_m: float = 0.0, angle_rad: float = 0.0) -> int` — full 15-arg `AddMate5` with `VT_BYREF | VT_I4` error check (`1 == NoError`)
  - `save_silent(model, path: str) -> int` — `SaveAs3(path, 0, 1)`
  - `get_mass_properties(model) -> dict[str, float]` — extracts mass (kg), CoM (mm), and principal inertia tensor (kg·mm²)

- [ ] **Step 1: Implement `projects/ball-plate/cad/scripts/sw_common.py`**

Encapsulate all 10 proven `pywin32` late-binding COM rules from `.agents/skills/solidworks-elevator-com/SKILL.md` plus explicit template path constants (`gb_part.prtdot`, `gb_assembly.asmdot`) and `get_mass_properties`.

- [ ] **Step 2: Write `projects/ball-plate/cad/scripts/probe_b_rss_and_motion.py`**

Build a minimal probe assembly outside the repo (`<PARENT_DIR>\ball-plate-phase0-probes\probe-b\`) containing a base, U-joint plate (`400×400`), `Ø25 mm` ball, and one R-S-S crank-rod linkage (`L_a=135, r_c=55, L_rod=100, Y_servo=80, Y_pivot=180`).
Benchmark:
1. 40-step angle sweep across `[-15°, +15°]` via `EditRebuild3`, recording `mean / p95 / max` frame time (ms), effective FPS, zero mate flips, and exact world-bbox verification;
2. Load `cmotionsw.dll`, acquire `MotionStudyManager` via `DISPATCH_METHOD`, set `StudyType = 4 (SolidWorksMotion)`, inspect/probe COM APIs for creating Gravity, 3D Solid Contact (ball-plate), and Data-Points Rotary Motor CSV import/result export, recording exact DISPIDs and any unsupported write operations.

- [ ] **Step 3: Execute `Probe-B` against live SolidWorks 2026**

Ensure TIA Portal is closed, then run:
`.\.venv\Scripts\python.exe projects\ball-plate\cad\scripts\probe_b_rss_and_motion.py`
Expected: 40/40 R-S-S rebuild steps complete with `0` mate errors/flips, `mean <= 250 ms` (`>= 4 FPS`), and definitive COM capability matrix for Gravity / 3D Contact / Data-Points Motor / CSV Export.

- [ ] **Step 4: Document `Probe-B` report and `ADR-0002`, commit, and pause for Phase 0 Gate approval**

Write `projects/ball-plate/docs/eval/phase0-probe-b-sw-motion.md` and `projects/ball-plate/docs/adr/0002-sw-linkage-and-adams-workflow.md` locking (1) L2 CAD mate driving strategy (driving `(θ_x, θ_y)` plate angle mates vs `(β_x, β_y)` crank mates based on measured rebuild speed & stability) and (2) exact `TC-07A` ADAMS COM vs guided-GUI CSV workflow.
Commit: `git add projects/ball-plate/cad/scripts/sw_common.py projects/ball-plate/cad/scripts/probe_b_rss_and_motion.py projects/ball-plate/docs/eval/phase0-probe-b-sw-motion.md projects/ball-plate/docs/adr/0002-sw-linkage-and-adams-workflow.md && git commit -m "docs(ball-plate): complete Phase 0 Probe-B (SW R-S-S + Motion) and ADR-0002"`
**PHASE 0 GATE:** Present `ADR-0001` & `ADR-0002` evidence to user and obtain confirmation before freezing `specs/` in Phase 1.

---

## Phase 1 — L1 Frozen Contracts, Parametric CAD, S7-1500 PLC & WinCC RT Advanced

### Task 3: 冻结 `projects/ball-plate/specs/` 四份机电契约与契约一致性单测

**Files:**
- Create: `projects/ball-plate/specs/dimensions.yaml`
- Create: `projects/ball-plate/specs/io-map.md`
- Create: `projects/ball-plate/specs/state-machine.md`
- Create: `projects/ball-plate/specs/control-spec.md`
- Test: `projects/ball-plate/tests/test_specs_contract.py`

**Interfaces:**
- Produces:
  - `specs/dimensions.yaml` (schema `v1.0.0`): exact dimensions (`BasePlate 420×420×15`, `Y_pivot=180.0`, `Y_plate_top=212.0`, `h_p=32.0`, `BalancePlate 400×400` inner / `416×416` outer, `SteelBall Ø25.0`, `L_a=135.0`, `r_c=55.0`, `L_rod=100.0`, `X_servo=80.0`, `Z_servo=-80.0`, `Y_servo=80.0`, `UJ_Cross Ø8×32`, `cad_mate_drivers` exact mate names, initial nominal mass/inertia to be verified in Task 6).
  - `specs/io-map.md`: exact 196-byte `DB100` (`BallPlateIO_DB`) layout (`Cmd 0..71`, `SimSensor 72..103`, `Actuator 104..135`, `Telemetry 136..195`), 4-byte aligned `REAL`/`DINT`/`DWORD` offsets, `AlarmWord` bit definitions.
  - `specs/state-machine.md`: `SystemState` (`0, 10, 20, 30, 40, 90, 91, 99`), fault latch rules, smooth homing ramp (`<= 30°/s`), `FaultReset` rising-edge conditions, hard safety invariants.
  - `specs/control-spec.md`: `OB30 = 20 ms`, `PID_Compact` baseline gains (`Kp=0.12`, `Ti=35.0`, `Td=0.50`, `a=0.10`, `b=1.0`, mode-adaptive `c` per `ADR-0001`), feedforward formula, `TC-01..TC-07B` quantitative thresholds.

- [ ] **Step 1: Write failing contract validation test `projects/ball-plate/tests/test_specs_contract.py`**

Assert:
- `specs/dimensions.yaml` loads cleanly with `schema_version == "1.0.0"`, `plate.working_size_mm == 400.0`, `ball.diameter_mm == 25.0`, `linkage.L_a_mm == 135.0`, `linkage.r_c_mm == 55.0`, `linkage.L_rod_mm == 100.0`;
- Plate underside at `±18°` simultaneous diagonal tilt clears `UJ_LowerYoke` ear top by `>= 9.0 mm`;
- Lowest servo crank tip at `-45°` clears `BasePlate` top (`Y=15 mm`) by `>= 20.0 mm`;
- `specs/io-map.md` parses all 4 `DB100` sections covering `0..195` (`total_bytes == 196`) with zero offset overlap and every `Real`/`DInt`/`DWord` on a 4-byte multiple.

- [ ] **Step 2: Run test to verify it fails**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_specs_contract.py -v`
Expected: FAIL (`FileNotFoundError` for `specs/dimensions.yaml`).

- [ ] **Step 3: Author all 4 frozen spec files under `projects/ball-plate/specs/`**

Write `dimensions.yaml`, `io-map.md`, `state-machine.md`, and `control-spec.md` reflecting `2026-12-22-ball-plate-design.md`, `ADR-0001`, and `ADR-0002` verbatim.

- [ ] **Step 4: Run test to verify it passes and commit**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_specs_contract.py -v`
Expected: PASS.
Commit: `git add projects/ball-plate/specs projects/ball-plate/tests/test_specs_contract.py && git commit -m "docs(ball-plate): freeze v1.0.0 electromechanical contracts in specs/"`

---

### Task 4: 实现 `bridge/kinematics.py`（R-S-S 精确正/逆运动学）与 `bridge/protocol.py`（DB100 196 B 编解码）

**Files:**
- Create: `projects/ball-plate/bridge/__init__.py`
- Create: `projects/ball-plate/bridge/kinematics.py`
- Create: `projects/ball-plate/bridge/protocol.py`
- Test: `projects/ball-plate/tests/test_kinematics.py`
- Test: `projects/ball-plate/tests/test_protocol.py`

**Interfaces:**
- Consumes: `projects/ball-plate/specs/dimensions.yaml`, `projects/ball-plate/specs/io-map.md`.
- Produces in `kinematics.py`:
  - `@dataclass(frozen=True) class LinkageGeometry` + `LinkageGeometry.from_yaml(path: Path) -> LinkageGeometry`
  - `inverse_kinematics(theta_x_deg: float, theta_y_deg: float, geom: LinkageGeometry) -> tuple[float, float]` — returns `(beta_x_deg, beta_y_deg)`, clamping inputs to `[-15°, +15°]` and rejecting `NaN`/`Inf` with `ValueError`
  - `forward_kinematics(beta_x_deg: float, beta_y_deg: float, geom: LinkageGeometry) -> tuple[float, float]` — Newton-Raphson solver returning `(theta_x_deg, theta_y_deg)` accurate to `< 1e-6 deg`
  - `transmission_angle_deg(theta_x_deg: float, theta_y_deg: float, geom: LinkageGeometry) -> tuple[float, float]`
- Produces in `protocol.py`:
  - `DB100_SIZE = 196`, `CMD_OFFSET = 0`, `CMD_SIZE = 72`, `SENSOR_OFFSET = 72`, `SENSOR_SIZE = 32`, `ACTUATOR_OFFSET = 104`, `ACTUATOR_SIZE = 32`, `TELEMETRY_OFFSET = 136`, `TELEMETRY_SIZE = 60`
  - Dataclasses `CmdData`, `SimSensorData`, `ActuatorData`, `TelemetryData`, `BallPlateSnapshot`
  - `pack_cmd(cmd: CmdData) -> bytes` (72 B), `unpack_cmd(buf: bytes) -> CmdData`
  - `pack_sim_sensor(sensor: SimSensorData) -> bytes` (32 B), `unpack_sim_sensor(buf: bytes) -> SimSensorData`
  - `pack_actuator(act: ActuatorData) -> bytes` (32 B), `unpack_actuator(buf: bytes) -> ActuatorData`
  - `pack_telemetry(tel: TelemetryData) -> bytes` (60 B), `unpack_telemetry(buf: bytes) -> TelemetryData`
  - `unpack_snapshot(buf: bytes) -> BallPlateSnapshot` (196 B)

- [ ] **Step 1: Write failing tests `test_kinematics.py` and `test_protocol.py`**

In `test_kinematics.py`, assert:
- Neutral `(0°, 0°)` maps to `(0.0°, 0.0°)`;
- Across 961-point grid `[-15°, +15°]²`: `beta_x, beta_y ∈ [-41.0°, +41.0°]`, `min(transmission_angle_deg) >= 45.0°`, and `forward_kinematics(*inverse_kinematics(tx, ty))` recovers `(tx, ty)` within `1e-5 deg`;
- Positive `θ_x > 0` drops `+x` joint (`β_x < 0`), positive `θ_y > 0` drops `+y` (`-Z_sw`) joint (`β_y < 0`);
- **(Review Focus #1)** Passing `NaN` or `Inf` raises `ValueError`; passing `±25°` clamps cleanly to `±15°`.

In `test_protocol.py`, assert:
- Big-endian S7 packing round-trips all 4 structs (`len == 72, 32, 32, 60`, total `196`) with bit-exact `Cmd` flags, `AlarmWord` bits, and `REAL` tolerance `1e-5`;
- Exact byte offsets match `specs/io-map.md` (spot-checking `Mode@2`, `ManualSpX_mm@4`, `Kp_X@28`, `TiltLimit_deg@60`, `BallDetected@72.0`, `BallX_mm@76`, `PlateTiltCmdX_deg@104`, `SystemState@136`, `ActiveSpX_mm@144`, `CycleCounter@176`, `AlarmWord@188`, `HeartbeatEcho@192`);
- **(Review Focus #1)** `pack_cmd` / `pack_sim_sensor` reject `NaN`/`Inf` floats with `ValueError` and clamp `TiltLimit_deg` to `[1.0, 15.0]`, `Kp` to `[0.005, 1.0]`, `CircleRadius_mm` to `[10.0, 140.0]`.

- [ ] **Step 2: Run tests to verify they fail**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_kinematics.py projects\ball-plate\tests\test_protocol.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `kinematics.py` and `protocol.py`**

Implement closed-form circle-sphere intersection IK (`R_x(-θ_y) R_z(-θ_x)`), 2×2 Jacobian Newton-Raphson FK, and strict big-endian (`struct` `>`) S7 DB100 codec with input validation/clamping.

- [ ] **Step 4: Run tests to verify they pass and commit**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_kinematics.py projects\ball-plate\tests\test_protocol.py -v`
Expected: PASS.
Commit: `git add projects/ball-plate/bridge/__init__.py projects/ball-plate/bridge/kinematics.py projects/ball-plate/bridge/protocol.py projects/ball-plate/tests/test_kinematics.py projects/ball-plate/tests/test_protocol.py && git commit -m "feat(ball-plate): add R-S-S kinematics and 196B DB100 S7 protocol codec"`

---

### Task 5: 实现 `bridge/physics.py`（5 ms RK4 拉格朗日非线性物理引擎）与 `bridge/mock_plc.py`（离线闭环参考 PLC）

**Files:**
- Create: `projects/ball-plate/bridge/physics.py`
- Create: `projects/ball-plate/bridge/mock_plc.py`
- Test: `projects/ball-plate/tests/test_physics_and_mock_plc.py`

**Interfaces:**
- Consumes: `bridge/kinematics.py`, `bridge/protocol.py`, `specs/dimensions.yaml`, `specs/control-spec.md`.
- Produces in `physics.py`:
  - `@dataclass class PhysicsConfig` (mass `m_b`, radius `R_b`, inertia `I_b`, `h_p=32 mm`, `viscous_damp`, `coulomb_mu_r`, `servo_wn=35.0`, `servo_zeta=0.8`, `servo_max_rate_deg_s=300.0`, `wall_limit_mm=187.5`, `wall_restitution=0.4`, `noise_enabled=False`, `noise_sigma_mm=0.15`, `bias_enabled=False`, `bias_x_deg=0.2`, `bias_y_deg=-0.15`)
  - `@dataclass class BallPlateState` (`x_mm, vx_mm_s, y_mm, vy_mm_s, beta_x_deg, dbeta_x_deg_s, beta_y_deg, dbeta_y_deg_s, theta_x_deg, theta_y_deg, sim_time_s`)
  - `class BallPlatePhysics`:
    - `reset(x_mm: float = 0.0, y_mm: float = 0.0) -> BallPlateState`
    - `inject_impulse(dvx_mm_s: float, dvy_mm_s: float) -> None`
    - `step(beta_cmd_x_deg: float, beta_cmd_y_deg: float, dt: float = 0.005) -> BallPlateState`
    - `read_sensor(heartbeat: int) -> SimSensorData`
- Produces in `mock_plc.py`:
  - `class MockBallPlatePLC`:
    - `step_ob30(cmd: CmdData, sensor: SimSensorData, dt: float = 0.020) -> tuple[ActuatorData, TelemetryData]` — exact discrete Python twin of S7-1500 `OB30` (`FB_SafetyFSM` + `FB_TrajectoryGen` + dual `PID_Compact` discrete law with `ADR-0001` `DWeighting` rule + `FB_Kinematics`).

- [ ] **Step 1: Write failing test `projects/ball-plate/tests/test_physics_and_mock_plc.py`**

Assert:
- **Free-roll physics check**: Fixed `θ_x = +5.0°, θ_y = 0°` with damping/friction disabled produces acceleration within `0.5%` of `(5/7) * 9810 * sin(5°) = 610.7 mm/s²`;
- **Wall bounce check**: Ball rolling into `x = +187.5 mm` reverses velocity with restitution `~0.4` and never penetrates `|x| > 187.6 mm`;
- **Non-ideality toggles**: Enabling `bias_enabled=True` (`+0.2°`) is rejected to `|e_ss| <= 1.2 mm` by `MockBallPlatePLC`'s integral term; enabling `noise_enabled=True` keeps ball stably bounded without diverging;
- **Offline full KPI suite (`TC-01..TC-06`)**:
  - `TC-01` step `(0,0) -> (80,60) mm`: `Mp <= 10%`, `Ts <= 3.0 s`, `|e_ss| <= 1.0 mm`;
  - `TC-02` circle (`R=80, T=8 s`, cycle 2): FF OFF `track_RMSE <= 5.0 mm` & `contour_RMSE <= 5.0 mm`; FF ON `track_RMSE <= 2.5 mm` & `contour_RMSE <= 2.5 mm`;
  - `TC-03` square (`140 mm, 3 s/edge`): corner overshoot `<= 12.0 mm`, mid-edge tracking error `<= 3.5 mm` and mid-edge contour error `<= 3.0 mm`;
  - `TC-04` impulse `+150 mm/s`: `max(|x|) < 175 mm`, recovers within `<= 3.0 s`;
  - `TC-05` online tuning switch (Review Focus #2): switching `Kp/Ti/Td` and switching `SETPOINT -> CIRCLE -> SQUARE` produces single-cycle tilt delta `<= 3.0°` and zero `PidErrorBits`;
  - `TC-06` safety latches (Review Focus #3): forcing `BallX = 180 mm` or `EStop = True` latches `FAULT_BALL_OFF (90)` / `FAULT_ESTOP (99)` in 1 cycle (`20 ms`), ramps plate to `(0°, 0°)` at `<= 30°/s`, stays latched until ball returns inside `±150 mm` + `EStop=False` + `FaultReset` rising edge.

- [ ] **Step 2: Run test to verify it fails**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_physics_and_mock_plc.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `bridge/physics.py` and `bridge/mock_plc.py`**

Implement 4th-order Runge-Kutta coupled Euler-Lagrange integrator (including Coriolis/centrifugal term `-x*dtheta_x^2`, pivot offset `h_p`, servo 2nd-order dynamics + `300°/s` slew clamp + FK, rolling damping/friction, wall restitution) and the exact discrete `OB30` reference controller aligned with `ADR-0001`.

- [ ] **Step 4: Run tests to verify all offline KPIs pass and commit**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_physics_and_mock_plc.py -v`
Expected: PASS (all `TC-01..TC-06` and Review Focus #2/#3 tests green).
Commit: `git add projects/ball-plate/bridge/physics.py projects/ball-plate/bridge/mock_plc.py projects/ball-plate/tests/test_physics_and_mock_plc.py && git commit -m "feat(ball-plate): add 5ms RK4 Lagrangian physics engine and offline OB30 MockPLC"`

---

### Task 6: 构建 1:1 桌面级 SolidWorks 2026 参数化零件与装配体（0 干涉）及网格导出

**Files:**
- Create: `projects/ball-plate/cad/scripts/build_parts.py`
- Create: `projects/ball-plate/cad/scripts/build_assembly.py`
- Create: `projects/ball-plate/cad/scripts/export_meshes.py`
- Create: `projects/ball-plate/cad/models/*.SLDPRT` (11 parametric parts)
- Create: `projects/ball-plate/cad/models/BallPlateAssembly.SLDASM`
- Modify: `projects/ball-plate/specs/dimensions.yaml` (sync verified SW `GetMassProperties` mass & inertia)

**Interfaces:**
- Consumes: `specs/dimensions.yaml`, `cad/scripts/sw_common.py`, `ADR-0002`.
- Produces:
  - 11 `.SLDPRT` parts: `BasePlate`, `CenterPillar`, `UJ_LowerYoke`, `UJ_CrossSpider`, `UJ_UpperYoke`, `BalancePlate`, `SteelBall`, `ServoBracket`, `ServoBody`, `ServoCrank`, `TieRod` (with spherical joint ends).
  - `BallPlateAssembly.SLDASM` with exact Plane-to-Plane / Concentric / Spherical mates named per `specs/dimensions.yaml` `cad_mate_drivers` (`Plate_Tilt_X`, `Plate_Tilt_Y`, `Servo_Crank_X`, `Servo_Crank_Y`, `Ball_X_Dist`, `Ball_Z_Dist`).
  - Local `cad/exports/*.glb` & `*.STL` generated by `export_meshes.py` (gitignored).

- [ ] **Step 1: Implement `projects/ball-plate/cad/scripts/build_parts.py`**

Read all geometry strictly from `specs/dimensions.yaml`; create each `.SLDPRT` using `gb_part.prtdot`, `AddToDB = True`, `DisplayWhenAdded = False`; verify `len(model.GetBodies2(0, True)) >= 1` and bounding-box accuracy `<= 0.1 mm`; assign AISI 304 steel material to `SteelBall` and 6061 aluminum to `BalancePlate`; read `GetMassProperties` for `SteelBall` and `BalancePlate` and output JSON summary; ensure `BalancePlate` top rolling surface is 100% flat (no grooves).

- [ ] **Step 2: Run `build_parts.py` against live SolidWorks 2026 and sync mass properties**

Ensure TIA Portal is closed, then run:
`.\.venv\Scripts\python.exe projects\ball-plate\cad\scripts\build_parts.py`
Expected: All 11 `.SLDPRT` created with `0` errors, bounding-box errors `<= 0.1 mm`, `SteelBall` mass within `0.5%` of `0.0642 kg`, inertia factor `I_b/(m_b*R_b^2) == 0.400 ± 0.002`. Update verified mass/inertia values in `specs/dimensions.yaml`.

- [ ] **Step 3: Implement `projects/ball-plate/cad/scripts/build_assembly.py`**

Assemble all components into `BallPlateAssembly.SLDASM` using `gb_assembly.asmdot`, establishing all mates per `ADR-0002` & `specs/dimensions.yaml` (`AddMate5` 15-arg `err == 1`). Automatically drive 5 extreme poses — `(0°, 0°)`, `(+15°, +15°)`, `(+15°, -15°)`, `(-15°, +15°)`, `(-15°, -15°)` — running `InterferenceDetectionManager` at each pose (asserting **`0` interferences** across all 5 poses) and validating world-bbox positions of `BalancePlate`, `ServoCrank_X/Y`, and `SteelBall`. Reset to `(0°, 0°)` neutral pose and save via `SaveAs3`.

- [ ] **Step 4: Run `build_assembly.py` and `export_meshes.py`, verify 0 interference & GLB export**

Write `projects/ball-plate/cad/scripts/export_meshes.py` (activates each part doc before exporting per `solidworks-elevator-com` skill and writes per-component `.glb` + full assembly `.glb` into `projects/ball-plate/cad/exports/`).
Run:
`.\.venv\Scripts\python.exe projects\ball-plate\cad\scripts\build_assembly.py && .\.venv\Scripts\python.exe projects\ball-plate\cad\scripts\export_meshes.py`
Expected: `5/5` extreme poses report `InterferenceCount == 0`; `cad/exports/` contains valid non-empty `.glb` files; capture isometric viewport screenshot to `projects/ball-plate/docs/eval/sw_assembly_preview.png`. Close SolidWorks before Task 7.

- [ ] **Step 5: Re-run `test_specs_contract.py` and commit CAD models & scripts**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_specs_contract.py -v`
Commit: `git add projects/ball-plate/specs/dimensions.yaml projects/ball-plate/cad/scripts projects/ball-plate/cad/models projects/ball-plate/docs/eval/sw_assembly_preview.png && git commit -m "feat(ball-plate): build 1:1 SolidWorks 2026 R-S-S assembly with 0-interference check"`

---

### Task 7: 实现 S7-1500 (`CPU 1511-1 PN V2.5`) 完整 SCL 工程与原生双轴 `PID_Compact` (`OB30 20 ms`)

**Files:**
- Create: `projects/ball-plate/plc/src/BallPlateIO_DB.db`
- Create: `projects/ball-plate/plc/src/FB_SafetyFSM.scl`
- Create: `projects/ball-plate/plc/src/FB_TrajectoryGen.scl`
- Create: `projects/ball-plate/plc/src/FB_Kinematics.scl`
- Create: `projects/ball-plate/plc/src/FB_InternalPlant.scl`
- Create: `projects/ball-plate/plc/src/Main.scl`
- Create: `projects/ball-plate/plc/src/Cyclic_20ms.scl`
- Create: `projects/ball-plate/plc/scripts/verify_plcsim_standalone.py`
- Create: `projects/ball-plate/plc/archive/BallPlate_S7_1500.zap21`

**Interfaces:**
- Consumes: `specs/io-map.md`, `specs/state-machine.md`, `specs/control-spec.md`, `ADR-0001`.
- Produces:
  - Compiled S7-1500 PLC (`0 Error / 0 Warning`) running two native `PID_Compact` TOs (`PID_Compact_X`, `PID_Compact_Y`) inside `OB30 (Cyclic_20ms, 20000 µs)` with `DB100` (`BallPlateIO_DB`, 196 B non-optimized) matching `specs/io-map.md` byte-for-byte.
  - Standalone `verify_plcsim_standalone.py` verifying `OB30` execution & `PID_Compact` closed-loop step/circle/fault using `UseExternalSensor = FALSE` (`FB_InternalPlant`).

- [ ] **Step 1: Author canonical `.db` / `.scl` sources in `projects/ball-plate/plc/src/`**

Write all 7 source files strictly matching `specs/io-map.md`, `specs/state-machine.md`, `specs/control-spec.md`, and `ADR-0001`:
- `BallPlateIO_DB.db`: `{ S7_Optimized_Access := 'FALSE' }`, exact 196 B `Cmd / SimSensor / Actuator / Telemetry` layout;
- `FB_SafetyFSM.scl`: clamps all `Cmd` tuning/radius/limit bounds (Review Focus #1), latches `FAULT_ESTOP (99)` / `FAULT_BALL_OFF (90)` / `FAULT_TILT_LIMIT (91)` within 1 cycle (Review Focus #3), ramps plate tilt smoothly to `(0°, 0°)` at `<= 30°/s`, populates `AlarmWord`;
- `FB_TrajectoryGen.scl`: `20 ms` discrete Setpoint / Circle / Square generator with bumpless mode entry and analytical `(Ax_ff, Ay_ff)` (plus `(Vx_ref, Vy_ref)` if needed per `ADR-0001`);
- `FB_Kinematics.scl`: exact closed-form R-S-S inverse kinematics matching `bridge/kinematics.py` to `< 0.01°` and clamping servo output to `±60°`;
- `FB_InternalPlant.scl`: lightweight discrete ball-plate plant active only when `UseExternalSensor = FALSE` for standalone PLC self-check;
- `Main.scl (OB1)` & `Cyclic_20ms.scl (OB30)`: calls `FB_SafetyFSM`, `FB_TrajectoryGen`, native `PID_Compact_X` & `PID_Compact_Y` (applying `TuningApplyPulse` & mode-adaptive `DWeighting` per `ADR-0001`), `FB_Kinematics`, and updates `Telemetry`.

- [ ] **Step 2: Create TIA Portal V21.1 project outside repo & instantiate native `PID_Compact_X` / `PID_Compact_Y` TOs**

Ensure SolidWorks is closed and TIA Portal V21.1 is open. Create `<PARENT_DIR>\ball-plate-tia-workspace\BallPlate_S7_1500` with `CPU 1511-1 PN V2.5` (`192.168.0.1`), create `PID_Compact_X` and `PID_Compact_Y` Technology Objects per `ADR-0001` (Openness or guided 30-second GUI checklist), create `DB100` (remove `<MemoryReserve>` when switching to non-optimized standard layout per `tia-portal-s7-1500-scl` skill), and push all SCL blocks via `tia-portal` MCP `plc_write`.

- [ ] **Step 3: Run `compile_check(plcName="PLC_1")` and verify `DB100` byte offsets**

Invoke `compile_check(plcName="PLC_1")` and assert `overallState == "Success"`, `totalErrorCount == 0`, `totalWarningCount == 0`. Inspect exported `DB100` XML / compiled offsets and verify every field offset matches `specs/io-map.md` and `bridge/protocol.py` (`total == 196 B`).

- [ ] **Step 4: Run standalone PLCSIM Advanced verification (`verify_plcsim_standalone.py`)**

Download `PLC_1` to `PLCSIM Advanced V9.0` (`192.168.0.1`). Write & run `projects/ball-plate/plc/scripts/verify_plcsim_standalone.py --host 192.168.0.1` (`UseExternalSensor = FALSE`), asserting:
- `CycleCounter` advances at `~50 Hz` (`OB30 = 20 ms`);
- `PID_Compact_X/Y` enter `State = 3 (Automatic)` with `ErrorBits = 0`;
- Step `(0,0) -> (80,60) mm` settles within `<= 3.0 s`, `Mp <= 10%`;
- Circle `R=80 mm` completes smoothly and `EStop` latches `SystemState = 99` immediately.

- [ ] **Step 5: Export finalized `.scl`/`.db`, save `.zap21` archive, and commit**

Sync any compiled formatting back into `projects/ball-plate/plc/src/`, archive project (`DiscardRestorableDataAndCompressed`) to `projects/ball-plate/plc/archive/BallPlate_S7_1500.zap21`, and commit:
`git add projects/ball-plate/plc/src projects/ball-plate/plc/scripts/verify_plcsim_standalone.py projects/ball-plate/plc/archive/BallPlate_S7_1500.zap21 && git commit -m "feat(ball-plate): implement S7-1500 OB30 dual PID_Compact PLC (0 Error/0 Warning)"`

---

### Task 8: 集成 `WinCC RT Advanced` 三画面组态并完成本地 Simulator 连通验收（Phase 1 Gate）

**Files:**
- Create: `projects/ball-plate/plc/wincc-setup-checklist.md` (reproducible screen/tag/trend binding specification)
- Modify: `projects/ball-plate/plc/archive/BallPlate_S7_1500.zap21` (updated archive including WinCC RT Advanced PC-System)
- Create: `projects/ball-plate/docs/eval/wincc_simulator_verified.png` (evidence screenshot)

**Interfaces:**
- Consumes: `DB100` (`BallPlateIO_DB`) tags in `BallPlate_S7_1500`, `specs/io-map.md`.
- Produces: Live-runnable `WinCC RT Advanced` HMI station with 3 screens (`Main_Trajectory` `f(x)` plot, `PID_Curves_Tuning` `f(t)` overshoot curves + online tuning I/O fields, `Alarms_Diagnostics` discrete alarms bound to `Telemetry.AlarmWord`).

- [ ] **Step 1: Author concise guided WinCC RT Advanced configuration checklist (`wincc-setup-checklist.md`)**

Document the exact tags (`DB100` symbolic bindings, `100 ms` acquisition cycle for curves), HMI connection (`IE General <-> PLC_1 192.168.0.1`), and exact 3-screen widget layout (`f(x)` Function Trend View binding `(ActiveSpX_mm, ActiveSpY_mm)` + `(BallX_mm, BallY_mm)`; `f(t)` Trend View binding `ActiveSpX/BallX`, `ActiveSpY/BallY`, `PlateTiltCmdX/Y`; discrete alarms on `AlarmWord.0..5`).

- [ ] **Step 2: Configure `WinCC RT Advanced` station in TIA Portal V21.1 (guided GUI collaboration)**

Guide the user through the minimal TIA GUI steps to add PC-System (`WinCC RT Advanced V21.1`), connect to `PLC_1`, import/bind `DB100` HMI tags, and place the 3 screens' `f(x)` / `f(t)` / Alarm controls. Run full HMI compile (`0 Error`).

- [ ] **Step 3: Launch `WinCC RT Advanced Simulator` against `PLCSIM Advanced V9.0` and verify live plots**

Run `UseExternalSensor = FALSE` standalone Circle + Step on `PLCSIM Advanced`, verify live `f(x)` circle trace and `f(t)` step overshoot curve render in `WinCC RT Advanced Simulator`, test Mode switch / E-Stop / online `Kp` edit directly from WinCC, and capture `projects/ball-plate/docs/eval/wincc_simulator_verified.png`.

- [ ] **Step 4: Re-archive `.zap21`, close TIA Portal cleanly, commit, and pass Phase 1 Gate**

Archive updated TIA project (PLC + WinCC RT Advanced) to `projects/ball-plate/plc/archive/BallPlate_S7_1500.zap21`, call `close_project(saveBeforeClose=true)`, and commit:
`git add projects/ball-plate/plc/wincc-setup-checklist.md projects/ball-plate/plc/archive/BallPlate_S7_1500.zap21 projects/ball-plate/docs/eval/wincc_simulator_verified.png && git commit -m "feat(ball-plate): add WinCC RT Advanced 3-screen HMI (f(x)/f(t)/alarms) and verify Simulator"`
**PHASE 1 GATE:** Present L1 evidence (0-interference CAD, 0-Error PLC + `PID_Compact`, WinCC RT Advanced Simulator live curves) for user confirmation before Phase 2.

---

## Phase 2 — L2 Real-Time Closed-Loop Co-Simulation, Web 3D/Oscilloscope & ADAMS Verification

### Task 9: 实现 `bridge/plc_client.py`（分区隔离 S7 读写）与 `bridge/engine.py`（200 Hz 物理 + 50 Hz PLC 调度与 KPI 统计）

**Files:**
- Create: `projects/ball-plate/bridge/plc_client.py`
- Create: `projects/ball-plate/bridge/engine.py`
- Test: `projects/ball-plate/tests/test_plc_client.py`
- Test: `projects/ball-plate/tests/test_engine.py`

**Interfaces:**
- Consumes: `bridge/protocol.py`, `bridge/physics.py`, `bridge/mock_plc.py`.
- Produces in `plc_client.py`:
  - `class PLCClientProtocol(Protocol)`: `connect()`, `disconnect()`, `read_snapshot() -> BallPlateSnapshot`, `write_sim_sensor(sensor: SimSensorData) -> None`, `write_cmd(cmd: CmdData) -> None`
  - `class Snap7PLCClient(PLCClientProtocol)`: writes ONLY bytes `72..103` in `write_sim_sensor`, ONLY bytes `0..71` in `write_cmd`, measures per-call RTT (ms)
  - `class MockPLCClient(PLCClientProtocol)`: wraps `MockBallPlatePLC` for offline testing and `--backend mock`
- Produces in `engine.py`:
  - `@dataclass class LiveMetrics` (`rtt_mean_ms, rtt_p95_ms, sw_fps, sw_mean_ms, err_norm_mm, step_mp_pct, step_ts_s, step_ess_mm, circle_track_rmse_mm, circle_contour_rmse_mm`)
  - `class CoSimEngine`:
    - `start() / stop()`
    - `send_cmd(patch: dict[str, Any]) -> CmdData` (validates & writes ONLY `Cmd` zone)
    - `set_non_idealities(noise_enabled: bool, bias_enabled: bool) -> None`
    - `inject_disturbance(dvx_mm_s: float, dvy_mm_s: float) -> None`
    - `get_state() -> dict[str, Any]`
    - `export_trace_csv(path: Path) -> Path`
    - `compute_step_metrics(trace, target_x, target_y) -> dict[str, float]`
    - `compute_circle_metrics(trace, radius_mm) -> dict[str, float]`
    - `compute_square_metrics(trace, side_mm) -> dict[str, float]`

- [ ] **Step 1: Write failing tests `test_plc_client.py` and `test_engine.py`**

In `test_plc_client.py`, using a fake `snap7.client.Client` spy:
- **(Review Focus #5)** Assert `write_sim_sensor(...)` calls `db_write(100, 72, buf)` with `len(buf) == 32` and NEVER writes bytes `0..71`;
- Assert `write_cmd(...)` calls `db_write(100, 0, buf)` with `len(buf) == 72` and NEVER touches bytes `72..195`;
- Assert `read_snapshot()` calls `db_read(100, 0, 196)` and returns parsed `BallPlateSnapshot`.

In `test_engine.py`, assert:
- Running `CoSimEngine` with `MockPLCClient` steps physics 4× (`5 ms`) per `OB30` (`20 ms`), records trace samples, computes exact `Mp`, `Ts`, `e_ss`, `track_RMSE`, `contour_RMSE`, and writes valid CSV trace with columns `t_s,sp_x,sp_y,ball_x,ball_y,theta_x,theta_y,beta_x,beta_y,state`.

- [ ] **Step 2: Run tests to verify they fail**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_plc_client.py projects\ball-plate\tests\test_engine.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `bridge/plc_client.py` and `bridge/engine.py`**

Implement thread-safe S7 client (lock around snap7 socket, strict offset isolation, RTT ring buffer) and `CoSimEngine` (high-resolution `perf_counter` scheduler, observer callback hook for SSE/WebSocket & async SW driver, deterministic KPI calculators).

- [ ] **Step 4: Run tests to verify they pass and commit**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_plc_client.py projects\ball-plate\tests\test_engine.py -v`
Expected: PASS.
Commit: `git add projects/ball-plate/bridge/plc_client.py projects/ball-plate/bridge/engine.py projects/ball-plate/tests/test_plc_client.py projects/ball-plate/tests/test_engine.py && git commit -m "feat(ball-plate): add zone-isolated S7 client and 200Hz/50Hz CoSimEngine"`

---

### Task 10: 实现 `bridge/sw_driver.py`（异步 SolidWorks 2026 COM 实时驱动）

**Files:**
- Create: `projects/ball-plate/bridge/sw_driver.py`
- Test: `projects/ball-plate/tests/test_sw_driver.py`

**Interfaces:**
- Consumes: `cad/scripts/sw_common.py`, `specs/dimensions.yaml`.
- Produces:
  - `@dataclass(frozen=True) class SWPose`: `theta_x_deg, theta_y_deg, beta_x_deg, beta_y_deg, ball_x_mm, ball_y_mm`
  - `class AsyncSolidWorksDriver`:
    - `start() / stop()` (dedicated STA thread calling `pythoncom.CoInitialize()`)
    - `submit_pose(pose: SWPose) -> None` (non-blocking latest-wins overwrite; never stalls caller)
    - `get_stats() -> dict[str, Any]` (`frames_rendered, frames_dropped, idle_skipped, mean_ms, p95_ms, fps, clamped_count, last_error`)

- [ ] **Step 1: Write failing test `projects/ball-plate/tests/test_sw_driver.py`**

With a mocked COM backend (Review Focus #4), assert:
- On attach, `activate_model_tab(asm)` is invoked before any mate write;
- Submitting 20 poses while a simulated slow rebuild sleeps `50 ms` returns immediately (`< 5 ms` total caller time) and renders only the latest pose (`frames_dropped >= 15`);
- Submitting identical poses within deadband (`< 0.05°` and `< 0.2 mm`) increments `idle_skipped` without invoking `EditRebuild3`;
- Submitting extreme out-of-range pose (`theta_x = 25.0°, ball_x = 250.0 mm`) clamps to `15.0°` and `187.5 mm` and increments `clamped_count`.

- [ ] **Step 2: Run test to verify it fails**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_sw_driver.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `bridge/sw_driver.py`**

Implement single-slot latest-wins queue (`threading.Condition`), dedicated COM STA thread attaching to open `BallPlateAssembly.SLDASM` (calling `activate_model_tab`), angle/position clamps, mate driver updates per `ADR-0002`, `EditRebuild3`, and timing telemetry.

- [ ] **Step 4: Run test to verify it passes and commit**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_sw_driver.py -v`
Expected: PASS.
Commit: `git add projects/ball-plate/bridge/sw_driver.py projects/ball-plate/tests/test_sw_driver.py && git commit -m "feat(ball-plate): add decoupled async SolidWorks 2026 COM driver"`

---

### Task 11: 实现 `bridge/web/`（FastAPI + 60 FPS Three.js 3D + 高速 `f(x)`/`f(t)` 示波与调参面板）

**Files:**
- Create: `projects/ball-plate/bridge/web_server.py`
- Create: `projects/ball-plate/bridge/run_l2.py`
- Create: `projects/ball-plate/bridge/web/index.html`
- Create: `projects/ball-plate/bridge/web/styles.css`
- Create: `projects/ball-plate/bridge/web/app.js`
- Create: `projects/ball-plate/bridge/web/viewer3d.js`
- Test: `projects/ball-plate/tests/test_web_api.py`

**Interfaces:**
- Consumes: `bridge/engine.py`, `bridge/sw_driver.py`, local `cad/exports/*.glb`.
- Produces HTTP/SSE endpoints in `web_server.py`:
  - `GET /` — serves `bridge/web/index.html`, `/static/*`, and `/meshes/*` (mapped to `cad/exports/`)
  - `GET /api/state` — current `BallPlateSnapshot`, `LiveMetrics`, non-ideality toggles, SW stats
  - `GET /api/events` — SSE stream (`25–30 Hz`) pushing compact JSON telemetry frames
  - `POST /api/cmd` — mode (`0..3`), `enable`, `feedforward_enable`, `manual_sp_x/y`, circle/square params
  - `POST /api/tuning` — online `kp_x/y`, `ti_x/y`, `td_x/y`, `tilt_limit_deg` (triggers `TuningApplyPulse`)
  - `POST /api/safety` — `estop`, `fault_reset`, `sim_reset`
  - `POST /api/disturbance` — `dvx_mm_s`, `dvy_mm_s`, `noise_enabled`, `bias_enabled`
  - `POST /api/export-csv` — dumps current trace CSV

- [ ] **Step 1: Write failing test `projects/ball-plate/tests/test_web_api.py`**

Using FastAPI `TestClient` with `MockPLCClient`, assert:
- `GET /` returns `200` with `text/html`;
- `GET /api/state` returns valid `system_state`, `ball_x_mm`, `metrics`;
- `POST /api/cmd` switches to `CIRCLE` and `POST /api/disturbance` injects velocity impulse returning `200`;
- **(Review Focus #1)** `POST /api/tuning` with `kp_x = -0.5`, `tilt_limit_deg = 25.0`, or `NaN` string returns `400` / `422` without mutating engine state; `POST /api/cmd` with `circle_radius_mm = 250.0` or `mode = 9` returns `400` / `422`.

- [ ] **Step 2: Run test to verify it fails**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_web_api.py -v`
Expected: FAIL (`ModuleNotFoundError`).

- [ ] **Step 3: Implement `web_server.py`, `run_l2.py`, and frontend (`index.html`, `styles.css`, `app.js`, `viewer3d.js`)**

Build clean responsive 3-panel industrial dashboard:
- Panel 1: 60 FPS Three.js 3D viewport loading SW-exported `.glb` parts (with graceful geometric fallback if `.glb` not yet generated) synced in real time to `(theta_x, theta_y, beta_x, beta_y, ball_x, ball_y)`;
- Panel 2: High-rate dual Canvas oscilloscope — `f(x)` 2D XY target vs actual ball trail (`±200 mm` board + `±175 mm` safety boundary) AND `f(t)` dual-axis step overshoot & control-effort curves;
- Panel 3: Mode switcher (`IDLE / SETPOINT / CIRCLE / SQUARE`), Feedforward toggle, online PID tuning sliders/inputs, Noise/Bias toggles, Impulse Disturbance button, E-Stop/Reset, live KPI badges (`Mp / Ts / RMSE / RTT / SW FPS`).

- [ ] **Step 4: Run test to verify it passes and commit**

Run: `.\.venv\Scripts\python.exe -m pytest projects\ball-plate\tests\test_web_api.py -v`
Expected: PASS.
Commit: `git add projects/ball-plate/bridge/web_server.py projects/ball-plate/bridge/run_l2.py projects/ball-plate/bridge/web projects/ball-plate/tests/test_web_api.py && git commit -m "feat(ball-plate): add FastAPI backend, 60 FPS Three.js 3D view and oscilloscope Web HMI"`

---

### Task 12: 真机 L2 闭环端到端自动化验收（`TC-01 ~ TC-06`）

**Files:**
- Create: `projects/ball-plate/sim/verify_l2_cosim.py`
- Create: `projects/ball-plate/docs/eval/l2_traces/` (CSV/PNG evidence artifacts — note `.csv`/`.png` allowed, `.mp4`/`.avi` gitignored)

**Interfaces:**
- Consumes: Live `PLCSIM Advanced V9.0` (`192.168.0.1`), live `SolidWorks 2026` (`BallPlateAssembly.SLDASM`), live `WinCC RT Advanced Simulator`, `bridge/engine.py`, `bridge/sw_driver.py`, `bridge/web_server.py`.
- Produces: Machine-readable JSON/PNG results for `TC-01 ~ TC-06` verifying every quantitative KPI in `specs/control-spec.md`, plus saved closed-loop servo traces for Task 13 (`TC-07A` & `TC-07B`).

- [ ] **Step 1: Implement `projects/ball-plate/sim/verify_l2_cosim.py`**

Automate sequential live execution of `TC-01` (Step `0->80,60 mm`), `TC-02` (Circle `R=80, T=8 s`, FF OFF & FF ON), `TC-03` (Square `140 mm, 3 s/edge`), `TC-04` (Impulse `+150 mm/s`), `TC-05` (Online PID tuning switch under-damped / nominal / over-damped + bumpless check), and `TC-06` (E-Stop + Ball-Off-Plate `>175 mm` latch & reset). Assert every threshold from `specs/control-spec.md`, generate high-DPI Matplotlib summary figures (`step_overshoot.png`, `circle_ff_comparison.png`, `square_tracking.png`, `disturbance_and_tuning.png`), and save `step_2s_trace.csv` & `circle_square_trace.csv` for Task 13.

- [ ] **Step 2: Run full offline `pytest` regression first**

Run: `.\.venv\Scripts\python.exe -m pytest -v projects\ball-plate\tests\`
Expected: `100% PASSED` with `0` failures.

- [ ] **Step 3: Execute live L2 end-to-end verification (`PLCSIM Advanced + SolidWorks + WinCC RT Advanced + Web`)**

Close TIA Portal IDE (keeping `PLCSIM Advanced V9.0`, `WinCC RT Advanced Simulator`, and `SolidWorks 2026` open — ~1 GB RAM total).
Run: `.\.venv\Scripts\python.exe projects\ball-plate\sim\verify_l2_cosim.py --host 192.168.0.1 --sw`
Expected: `6/6` (`TC-01 ~ TC-06`) **PASS**, `S7 RTT < 5 ms`, `SW COM >= 4 FPS` with `0` crashes/flips, `0` WinCC write conflicts. Also visually inspect Web HMI (`http://127.0.0.1:8765/`) in browser and capture `web_hmi_live.png`.

- [ ] **Step 4: Commit `verify_l2_cosim.py` and L2 verification plots**

Commit: `git add projects/ball-plate/sim/verify_l2_cosim.py projects/ball-plate/docs/eval/l2_traces && git commit -m "test(ball-plate): pass live L2 co-sim acceptance TC-01..TC-06"`

---

### Task 13: `TC-07A` ADAMS 短时真物理标定对比 + `TC-07B` 长时运动学动画渲染 + 全量验收报告

**Files:**
- Create: `projects/ball-plate/sim/adams_export_and_compare.py`
- Create: `projects/ball-plate/cad/scripts/render_long_trajectory.py`
- Create: `projects/ball-plate/docs/eval/phase2-l2-cosim-and-adams-report.md`
- Create: `projects/ball-plate/README.md`

**Interfaces:**
- Consumes: `step_2s_trace.csv` & `circle_square_trace.csv` from Task 12, `BallPlateAssembly.SLDASM`, `ADR-0002`.
- Produces:
  - `TC-07A`: ADAMS motor CSVs (2.5 s free-roll at `3°` tilt + 2.5 s closed-loop step initial window), quantitative Python-vs-ADAMS trajectory comparison figure (`adams_comparison.png`), calibrated rolling damping value, and explicit open-loop double-integrator long-horizon drift analysis.
  - `TC-07B`: High-resolution SolidWorks kinematic playback snapshots/animation for `12–16 s` full circle & square tracking.
  - Complete `phase2-l2-cosim-and-adams-report.md` and `projects/ball-plate/README.md`.

- [ ] **Step 1: Implement `projects/ball-plate/sim/adams_export_and_compare.py`**

Implement two subcommands:
- `export`: converts `2.5 s` free-roll (`θ_x = +3°`) and `2.5 s` closed-loop step start servo angles `(β_x(t), β_y(t))` into SolidWorks Motion Data-Points Rotary Motor CSV files (`time_s, angle_deg`), executing COM Motion setup or emitting the exact guided GUI checklist per `ADR-0002`;
- `compare`: parses exported ADAMS ball center `(X_sw(t), Z_sw(t))` CSV, transforms to board `(x, y)` (`+x = +X_sw, +y = -Z_sw`), fits rolling resistance parameter to minimize RMSE against `physics.py`, outputs quantitative error table + `adams_comparison.png`, and documents expected `t²` open-loop divergence past `3 s`.

- [ ] **Step 2: Execute `TC-07A` ADAMS short-window calibration & comparison**

Run `export`, execute SolidWorks Motion (`StudyType = 4`, Gravity `-9810 mm/s² Y`, 3D Solid Contact Steel-Aluminum with rolling friction, `200 fps` solver), export ADAMS ball position CSV, and run `compare`.
Expected: ADAMS solves cleanly with zero penetration/errors; calibrated short-horizon (`0..2.5 s`) Python-vs-ADAMS comparison figure generated and error quantified.

- [ ] **Step 3: Implement & run `projects/ball-plate/cad/scripts/render_long_trajectory.py` (`TC-07B`)**

Drive `BallPlateAssembly.SLDASM` kinematically along recorded `circle_square_trace.csv` (model tab active, `DisplayMode = 5`, shaded with edges) exporting keyframe storyboard PNGs to `docs/eval/l2_traces/sw_kinematic_storyboard.png` and local demo video (gitignored).

- [ ] **Step 4: Write full acceptance report & subproject `README.md`, run final regression, and commit**

Write `projects/ball-plate/docs/eval/phase2-l2-cosim-and-adams-report.md` summarizing all `TC-01 ~ TC-07B` live measurements, WinCC/Web/SW screenshots, RTT/FPS benchmarks, and ADAMS physics correlation; write `projects/ball-plate/README.md` with exact reproduction steps.
Run final verification across BOTH subproject and root elevator tests (ensuring zero regression to existing elevator repo):
`.\.venv\Scripts\python.exe -m pytest -v projects\ball-plate\tests\ tests\`
Expected: `100% PASSED`.
Commit: `git add projects/ball-plate/sim/adams_export_and_compare.py projects/ball-plate/cad/scripts/render_long_trajectory.py projects/ball-plate/docs/eval/phase2-l2-cosim-and-adams-report.md projects/ball-plate/README.md && git commit -m "docs(ball-plate): complete TC-07A/B ADAMS validation and final Phase 2 report"`
