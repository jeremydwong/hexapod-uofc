# Repo layout

| Path | Whose | Contents |
| --- | --- | --- |
| `rig/` | ours | Everything we write. `rig/uofc_hexa/`: the Python package (`uofc_hexa.hexapod`: `level_move`, `test_from_park`, `report`; `uofc_hexa.vendor`: finds the SDK bindings). `rig/hexapod_simulink/`: the same waypoint sequence on the vendor Simulink blocks. The Option E code (PLAN.md) goes here too. |
| `code/`, `examples/`, `plugins/`, `readme.txt` | Motion Systems | ForceSeatDI SDK as shipped: the API headers and bindings (`code/`), vendor examples, Simulink/Unity/Unreal plugins. Kept unmodified, so a newer SDK can be copied over it. |
| `docs/` | Motion Systems PDFs, our index | Unmodified vendor manuals and the PS-6TL-350 tech sheet; `docs/README.md` and `sources.json` are our notes on them (sources, revisions, hashes, useful pages). |

The vendor DLL/.so files are not in the repo; copy them from the SDK
(`ForceSeatDI64.dll` on Windows, `ForceSeatDI64.LinuxPC.so` on Linux).

Progress and the next lab steps: LABLOG.md.

License: proprietary, all rights reserved (see LICENSE). The MotionSystems
SDK and manuals are excluded and remain under MotionSystems' own terms.

## Running our Python tools

One uv project at the repo root (`pyproject.toml`, `uv.lock`). Install name
`uofc-hexa`, import name `uofc_hexa` (source in `rig/uofc_hexa/`).
`uofc_hexa/vendor.py` finds the vendor's Python bindings: in this repo it
reads them from `code/`; an installed wheel carries its own copy of the two
binding files. The native DLL/.so is never bundled.

```
git clone git@github.com:jeremydwong/hexapod-uofc.git && cd hexapod-uofc
uv sync                                   # exact versions from uv.lock
$env:FORCESEATDI_LIBRARY = "C:\path\to\ForceSeatDI64.dll"   # PowerShell; or pass --library each time
uv run hexapod-park-test --hardware --run-byte 0 --output output/sequence
uv run hexapod-report --output output/sequence
uv run hexapod-move --help                # single-axis level move
uv run hexapod-envelope --report          # reachable sway x surge area per height (paused probe, no motion)
```

`hexapod-envelope` writes `output/envelope.json` and, with `--report`,
`output/surge-range-of-motion.html`. To ask whether a level pose is reachable without a
device, use the saved M10 sweep: `from uofc_hexa.hexapod.reachability import Reachability`
(`Reachability.load().reachable(sway, surge, heave)`; 10 mm safety margin by default).
`uv run hexapod-reachability-report --folder rig/data/reachability --output reports/hexapod-reachability.html`
rebuilds the shareable report.

The commands work from any folder inside the repo; `--output` (default
`output`) is relative to where you run them, and `/output/` at the repo root
is gitignored.

From another repo: `uv add --editable ../hexapod-uofc` (checkout on the same
machine; edits show up immediately) or
`uv add "uofc-hexa @ git+ssh://git@github.com/jeremydwong/hexapod-uofc.git"`
(installs a copy; pin a tag or commit with `@<ref>`). Then
`from uofc_hexa.hexapod import level_move`.

Close ForceSeatPM (and any
Simulink model using the ForceSeatDI blocks) first: only one program can
hold the device. `--serial` defaults to the M10 imitator; pass the platform
controller's serial (or use `hexapod-move --ip`) for the real platform.

## Pilot testing checklist (host)

After pulling onto the host PC (Windows or Linux):

```bash
git pull
uv sync
```

- **Windows one-click launchers & Taskbar shortcuts:** run `.\create_desktop_shortcut.ps1` once in PowerShell to create BOTH **Hexapod Experiment** (`launch_hexapod_expt.bat`) and **Hexapod Builder** (`launch_hexapod_builder.bat`) Desktop shortcuts (with the 3D hexapod icon, wrapped in `cmd.exe /c` so either can be dragged onto the Taskbar). `launch_hexapod_expt.bat` checks for `ForceSeatPM.exe` / `MotionSystems Com64` / `AppWatcher64` and stops them in the background without delaying startup (no UAC prompt if already stopped), keeps a live console open for stdout/errors, and `hexapod-expt-run` automatically duplicates all terminal logs + crash tracebacks to `<out_dir>\<run>.log`. `ForceSeatDI64.dll` is auto-discovered under `~/Documents/MotionSystems/ForceSeatDI_*` (or set `$env:FORCESEATDI_LIBRARY`).
- **Linux:** copy `ForceSeatDI64.LinuxPC.so` (or `ForceSeatDI64.so`) to the repo root or `/usr/local/lib`, or export `FORCESEATDI_LIBRARY=/path/to/ForceSeatDI64.LinuxPC.so`.
- **Speedgoat auto-boot (skip `--start-target`):** in MATLAB on the Speedgoat PC, run `cd rig/speedgoat; install_startup_expt` once (plates empty). Simply running `setStartupApp(tg, 'expt_rt')` without `install(tg, 'expt_rt.mldatx')` does not persist across reboots; `install_startup_expt` installs to the Speedgoat SSD, sets the startup app, and verifies `getStartupApp(tg)`.

### Protocol JSON folder (default)

Protocols created by the Experiment Builder default to the current user's `Documents/hexapod` folder:

- **Windows:** `C:\Users\<user>\Documents\hexapod\` (resolved via Windows Shell Documents path)
- **Linux:** `~/Documents/hexapod/` (or `$XDG_DOCUMENTS_DIR/hexapod`)
- **macOS:** `~/Documents/hexapod/`

Check the exact path on the current machine:

```bash
uv run hexapod-expt-protocol dir --create
```

`hexapod-expt-run --protocol <name>.json` automatically searches this folder if the path is not found locally (repo demos also remain in `experiments/demo_*.json`).

### 1. Delta-read SDK timing test (start here — NO motion)

Measure how fast and reliably ForceSeatDI pose readbacks land (inter-read `dt` p50/p95/p99/max, call duration, stalls, and `SDK error 2`) while the platform stays parked:

```bash
# Read-only sweep at 100, 250, 500, 1000 Hz (10 s each, no motion):
uv run hexapod-read-timing --serial any --rates 100,250,500,1000 --seconds 10 --out output/timing/read_only.csv

# Paused-send + read sweep (still NO motion — checks whether active sends trigger SDK error 2):
uv run hexapod-read-timing --serial any --paused-send --rates 100,250 --seconds 20 --out output/timing/paused_send.csv
```

*(Pass `--ip 10.1.1.75` instead of `--serial any` if testing over Ethernet, or `--mock --seconds 2` to sanity-check without hardware.)*

- **What to look for:** `rd_err = 0`, `stalls = 0`, and `dt p99` close to the target period (`10 ms` at 100 Hz, `4 ms` at 250 Hz, `1 ms` at 1000 Hz). If `rd_err > 0` (`e2`) appears under `--paused-send` on Windows, test on Linux or Ethernet and use `--read-every 5` (20 Hz readback) as fallback.

### 2. Experiment Builder GUI (create/edit JSON protocols)

```bash
uv run hexapod-expt-builder
```

- Load a starter preset (e.g., **2x2 Predictability (PD-PT / PD-UT / UD-PT / UD-UT)** or **Quick Pilot**) or build custom trial types (surge, sway, catch `0 mm`, **+ Quiet Stance...** recording blocks of any duration, or **+ Mag Sweep...** fixed amplitude lists) and blocks (`predictable_blocked`, `unpredictable_random`, `unpredictable_pseudo`, `alternating`; delay `none`, `fixed`, `random_uniform`, or **truncated `random_exponential`** with min/median/cap).
- Inspect the color-coded sequential **Experiment Flow** cards on the right, the **Timeline Plot**, and the **Velocity Profiles** tab (comparing fastest vs. slowest smoothstep moves against the rig's 0.66 G / 500 mm/s limits).
- Click **Export JSON** (or **Export Per-Block JSONs**) — saves validated JSON(s) directly to `<User Documents>/hexapod/`.
- Inspect any JSON from the terminal:

```bash
uv run hexapod-expt-protocol show quick_pilot.json
```

### 3. Unified live dashboard & 1 kHz dry run (emulator + mock hexapod, no hardware)

Both `hexapod-expt-run` and `hexapod-live` now default to a **unified single-window web dashboard** (`--ui web`, served locally on `http://127.0.0.1:7070/` in a frameless Edge/Chrome `--app` window) combining the top-down CoP plot, live Three.js 3D hexapod view, plate forces/moments, FSM/setpoint/SD/stability plots, a prominent `0xB2` KNEEL yellow-button banner, and single-click experiment controls in one 60 fps window:

- **Keyboard shortcuts** (in `hexapod-expt-run`): `M` = **Measure CoP** (5 s audio countdown by default for solo testing, override with `--cop-countdown`), `Space` = **Start** (when idle) / **Stop** (when running or measuring). Click **Quit** (or press `Ctrl+C` in the terminal) to finish cleanly and park.
- **Session bar (Protocol dropdown, Subject metadata, Live Scope):**
  - **Protocol dropdown + Reload:** switch or force-reload any protocol JSON from `<Documents>/hexapod` or `experiments/` without restarting the app or re-lifting the platform (automatically locked while a protocol is running; unlocked when idle or done).
  - **Subject metadata:** enter **Subject name**, **Height (cm)**, and **Leg length (cm)** live in the UI — saved automatically into `meta_json["subject"]` of the exported `.npz`.
  - **Wake motion & Pause blocks:** check **Wake motion** (default on) to run a deterministic gentle 2 s heave (`±5 mm`, `unpause_motion()`) before Start/Resume so all 6 actuators wake up without wasting Trial 1 to an idle soft-start; check **Pause blocks** to auto-pause cleanly at block boundaries (the **Start** button switches to **Resume** and runs the wake heave before starting the next block).
  - **Optional Live Scope (`Scope` button):** toggle a lightweight 4-trace live oscilloscope (zero overhead when closed) to plot Speedgoat DAC outputs (`sg:ao1` Delsys trigger gate, `sg:ao2` onset pulse), raw aux/accelerometer inputs (`sg:ai13`–`sg:ai16`), force-plate AI/FSM variables, or custom Python intermediate variables pushed via `ScopeRegistry.push(name, t, value)` (`rig/uofc_hexa/expt/scope.py`). Note: `sg:ao1`/`sg:ao2`/`sg:ai13..ai16` require rebuilding `expt_rt` on the Speedgoat (v3 packet, 360 B); legacy v2 Speedgoat packets (312 B) remain seamlessly supported.
- **Read-only monitor:** `uv run hexapod-live` (or `uv run hexapod-live --pose`) opens the same unified dashboard in read-only mode (`--snapshot out.png` remains headless).
- **Options & fallback:** pass `--ui matplotlib` (or `--matplotlib`) to use the legacy Matplotlib window + optional separate `--scene` 3D view; pass `--dashboard-port <port>`, `--no-browser`, or `--window-mode pywebview` (when `pywebview` is installed) to customize the web dashboard window.

Verifies the isolated 3-process realtime stack (1 kHz IO/logger process + relay process + unified dashboard process) with zero hardware risk:

```bash
# Terminal 1 — 1 kHz Speedgoat emulator (empty plates):
uv run hexapod-expt-emulator --fz 0

# Terminal 2 — 3-process runner with mock hexapod + CSV export:
uv run hexapod-expt-run --target 127.0.0.1 --mock-hexapod --protocol experiments/demo_surge.json --export-csv
```

- Click **Start** (or press `Space`) in the unified dashboard window.
- **What to look for:** at exit, the printed `Session integrity report` shows `lost 0`, `seq gaps 0`, `effective ~1000 Hz`, and `relay stalls 0`, and writes `<Documents>/hexapod-data-shortterm/expt/<name>_<timestamp>.npz` (+ `.log`, and `.csv` when `--export-csv` is passed).

### 4. Real Speedgoat + Hexapod tests (area clear, E-stop in hand)

1. **Idle soft-start & zero-stall window-open check** (plates empty, `demo_idle.json` waits 5/15/25/40 s):
   ```bash
   uv run hexapod-expt-run --hexapod --protocol experiments/demo_idle.json
   uv run hexapod-expt-run --hexapod --accel-profile rapid --protocol experiments/demo_idle.json
   ```
   Verify the relay does **not** stall when the unified dashboard window opens, and check whether `--accel-profile rapid` eliminates the >20 s idle lag.
2. **Pilot protocol from `<Documents>/hexapod/`** (replace with the filename you exported from the builder; pass `--read-every 1` for 100 Hz readback if Step 1 passed cleanly with 0 errors):
   ```bash
   uv run hexapod-expt-run --hexapod --protocol quick_pilot.json --export-csv
   ```
3. **Inspect / recover any recording** (raw crash-safe streams are preserved in `<name>_<timestamp>_raw/` if a run ever crashes before export, or when `--keep-raw` is passed; on clean exit they are auto-cleaned after the `.npz` is verified):
   ```bash
   uv run hexapod-expt-export <path/to/session_raw_or_file.npz> --csv
   ```
4. **If a fault ever leaves the platform paused up in the air:**
   ```bash
   uv run kneel
   ```

### 5. Speedgoat TTL trigger sync & unloaded IMU cancellation check

`expt_rt` outputs two hardware **0 / +5 V TTL** sync signals on **IO324 Analog Output (DAC 1 & DAC 2)** ([sync_ttl.m](rig/speedgoat/sync_ttl.m)):
- **DAC 1 (`sync_gate_v`):** `+5 V` while running (`HOMED` / `MOVETGT` / `WAIT_COP` / `RETURN`), `0 V` in `IDLE` / `DONE` / `FAULT` → wire to **Delsys Trigger Module Start/Stop Trigger In** (rising = start, falling = stop).
- **DAC 2 (`sync_pulse_v`):** **50 ms `+5 V`** pulse on every perturbation onset (`events` bit 1) → per-trial marker / IMU `SyncIn` / drift verification.

Next steps on the lab PC (see `LABLOG.md`, 2026-12-07 for full details):
1. **Rebuild & install onto Speedgoat SSD (plates empty)** in MATLAB:
   ```matlab
   cd rig/speedgoat
   test_host_rx                % desktop check of host_rx + cop_from_plates + sync_ttl
   install_startup_expt(true)  % rebuilds with DAC 1/2 TTL, installs to SSD, sets startup app
   ```
2. **Verify voltages on DAC 1 & DAC 2** (scope / multimeter) with `uv run hexapod-expt-run --protocol experiments/demo_one.json` (no hexapod needed): DAC 1 goes `0 → 5 V` on Start and `5 → 0 V` on DONE; DAC 2 pulses `+5 V` for 50 ms at onset.
3. **Test Delsys Trigger sync & unloaded cancellation:** wire DAC 1 → Delsys Trigger In, rigidly mount a Trigno Avanti pod in its highest-rate IMU-only mode on the top frame, run unloaded `demo_fast.json` + 15 cm/s surges, measure fixed lag $\Delta t$ and RF dropouts, and fit per-plate $6\times 3$ regression $\hat{\mathbf{F}} = \mathbf{K}\mathbf{a} + \mathbf{b}$ to check whether unloaded residuals drop to ~1–2 N (or whether to install a permanent wired `Movella MTi-610`).

### 6. Automated unit & 1 kHz integration tests

```bash
uv run python -m unittest discover -s tests -v
```

---

## Parsing recorded session files (`.npz`)

Every `hexapod-expt-run` session saves into a date-and-subject folder under `<User Documents>/hexapod-data-shortterm/expt/YYYY-MM-DD_<subject>/` (or `YYYY-MM-DD/` if no subject name is entered in the GUI or `--subject-name`; override base folder with `--out` or disable subfolders with `--flat-out`):

- `<protocol>_<YYYYMMDD_HHMMSS>.npz` — compact, compressed 1 kHz aligned session bundle (**format v2**, ~3 MB for a 5-trial block). Leading/trailing `IDLE` padding is automatically trimmed to **5 s before Start → 2 s after Done** (quiet-stance all-`IDLE` sessions are kept intact; pass `--keep-idle` to disable trimming).
- `<protocol>_<YYYYMMDD_HHMMSS>.log` — full live copy of terminal stdout, stderr, and any crash tracebacks.

### Arrays inside the `.npz`

| Key | Shape | Dtype | Description / Units |
| --- | --- | --- | --- |
| `t` | `(N,)` | `float64` | Authoritative 1 kHz Speedgoat clock (`s`). Use this (not `data[:, col["t"]]`) for full double precision. |
| `seq` | `(N,)` | `float64` | Monotonic Speedgoat 1 kHz packet counter (`0, 1, 2, ...`). Check `np.diff(seq) == 1` for zero drops. |
| `host_t` | `(N,)` | `float64` | Host monotonic receive timestamp (`s`) for arrival-jitter diagnostics. |
| `data` | `(N, K)` | `float32` | 1 kHz Speedgoat state packets (`K = 45` for v3, `K = 39` for legacy v2). Index by `fields`! |
| `fields` | `(K,)` | `str` | Column names for `data` (see below). |
| `cop_mm` | `(N, 2)` | `float32` | Combined force-plate CoP `[x, y]` in `mm` (`+x` right/sway, `+y` front/surge); `NaN` when unloaded. |
| `pose_1khz_mm` | `(N, 3)` | `float32` | Actual hexapod platform pose `[sway, surge, heave]` (`mm`), interpolated from 100 Hz relay onto `t` (`NaN` across read errors/gaps). |
| `cmd_1khz_mm` | `(N, 3)` | `float32` | Commanded hexapod setpoint `[sway, surge, heave]` (`mm`), aligned onto `t`. |
| `rpy_1khz_rad` | `(N, 3)` | `float32` | Actual hexapod `[roll, pitch, yaw]` (`rad`), aligned onto `t`. |
| `dev_state_1khz` | `(N,)` | `int32` | ForceSeatDI device state bitmask (zero-order hold; `0xB2` = KNEEL yellow button pressed, `-1` = no relay). |
| `read_err_1khz` | `(N,)` | `int16` | ForceSeatDI pose readback error code (`0` = OK, `2` = USB read error, `-1` = no relay). |
| `relay` | `(M, 17)` | `float32` | Raw ~100 Hz hexapod relay rows (columns listed in `relay_fields`; Speedgoat sequence in `relay_sg_seq`). |
| `meta_json` | scalar | JSON str | Session metadata: `subject`, `protocol`, `protocol_history`, `stats`, `rt_info` (incl. `cop_baseline`), `log_file`. |

### Columns in `data` (`fields`)

Always index `data` by name (`col = {f: i for i, f in enumerate(z["fields"])}`) so analysis scripts work identically on both **v3 (45 cols)** and older **v2 (39 cols)** files:

- **Timing & FSM:** `seq`, `t` (use top-level `float64` `z["t"]`/`z["seq"]`), `state` (`0=IDLE, 1=HOMED, 2=MOVETGT, 3=WAIT_COP, 4=RETURN, 5=DONE, 9=FAULT`), `trial` (1-based), `t_state` (`s`), `events` bitmask (`1=perturbation start`, `2=arrived`, `4=return start`, `8=trial done`, `16=fault`).
- **Setpoints & Speedgoat CoP:** `sp_sway`, `sp_surge`, `sp_heave` (`mm`), `cop_x`, `cop_y`, `cop_sd`, `center_x`, `center_y`, `radius`, `sd_thr` (`mm`), `stable_s`, `stable_need` (`s`), `fz_total` (`N`).
- **Force-plate analog inputs (zeroed V):** `ai1`–`ai6` = **Right plate** `[Fx, Fy, Fz, Mx, My, Mz]`; `ai7`–`ai12` = **Left plate** `[Fx, Fy, Fz, Mx, My, Mz]`. Convert to `N` / `N·m` with `uofc_hexa.expt.forces.plate_loads(ai12)` (or multiply each 6-ch block by Bertec gains `[500, 500, 1000, 150, 100, 75]`).
- **Aux / Accelerometer raw inputs (v3, un-tared V):** `ai13`–`ai16` (raw IO324 AI 13–16 volts, e.g., ADXL354 X/Y/Z).
- **Hardware TTL DAC outputs (v3, V):** `ao1` = Delsys Start/Stop gate (`0 / +5 V`), `ao2` = 50 ms per-trial onset pulse (`0 / +5 V`).

### Python loading & trial-slicing example

```python
import json
import numpy as np
from uofc_hexa.expt import forces  # optional: converts ai1..ai12 -> (N, 2, 6) forces/moments

with np.load("predictability_2x2_20261210_130041.npz", allow_pickle=False) as z:
    t = z["t"]                                 # (N,) float64, seconds (1 kHz)
    seq = z["seq"]                             # (N,) float64, packet sequence
    data = z["data"]                           # (N, K) float32
    col = {str(f): i for i, f in enumerate(z["fields"])}
    cop_mm = z["cop_mm"]                       # (N, 2) float32 [x, y] mm
    pose_mm = z["pose_1khz_mm"]                # (N, 3) float32 [sway, surge, heave] mm
    cmd_mm = z["cmd_1khz_mm"]                  # (N, 3) float32 [sway, surge, heave] mm
    meta = json.loads(str(z["meta_json"]))

# 1. Subject & session metadata
subject = meta.get("subject", {})              # {"name": ..., "height_cm": ..., "leg_length_cm": ...}
stats = meta["stats"]                          # packets_received, packets_lost, effective_hz, relay_stalls, ...
cop_baseline = (meta.get("rt_info") or {}).get("cop_baseline")

# 2. Plate forces & moments: shape (N, 2, 6) -> plate 0 = Right, plate 1 = Left; [Fx, Fy, Fz, Mx, My, Mz]
ai12 = data[:, col["ai1"]:col["ai1"] + 12].astype(np.float64)
loads = forces.plate_loads(ai12)               # or: ai12.reshape(-1, 2, 6) * [500, 500, 1000, 150, 100, 75]
fz_total_N = loads[:, :, 2].sum(axis=1)
fy_total_N = loads[:, :, 1].sum(axis=1)        # AP shear force (+ front)

# 3. Optional v3 channels: Delsys TTL outputs & raw accelerometer voltages
ao1_gate_v = data[:, col["ao1"]] if "ao1" in col else None
ao2_pulse_v = data[:, col["ao2"]] if "ao2" in col else None
accel_raw_v = data[:, col["ai13"]:col["ai16"] + 1] if "ai13" in col else None

# 4. Slice each perturbation trial around onset (events bit 1 = MOVETGT start)
events = np.rint(data[:, col["events"]]).astype(np.int64)
onset_idx = np.flatnonzero((events & 1) != 0)
pre, post = 500, 2000  # -0.5 s to +2.0 s at 1 kHz
for k, idx in enumerate(onset_idx, start=1):
    sl = slice(max(0, idx - pre), min(len(t), idx + post))
    t_rel = t[sl] - t[idx]                     # 0.0 s = Speedgoat perturbation command onset
    surge_cmd = cmd_mm[sl, 1]
    surge_act = pose_mm[sl, 1]
    trial_fy = fy_total_N[sl]
    print(f"Trial {k}: peak actual surge = {np.nanmax(np.abs(surge_act)):.1f} mm, peak |Fy| = {np.nanmax(np.abs(trial_fy)):.1f} N")
```

### Interactive trial reviewer & per-type averager

Flip through recorded trials one-by-one, exclude outliers (such as an idle soft-start Trial 1), and plot/export **mean ± SD** averages across shared trial types:

```bash
# Open the latest recorded .npz in <Documents>/hexapod-data-shortterm/expt:
uv run hexapod-expt-review

# Open a specific session, or jump straight to Type-Average view (auto-excluding soft-start lags):
uv run hexapod-expt-review path/to/session.npz --mode avg --auto-exclude-soft-start

# Headless export of mean ± SD PNG + averages .npz:
uv run hexapod-expt-review path/to/session.npz --mode avg --save-png avg.png --export-avg avg.npz
```

- **Shortcuts:** `←`/`→` flip trials (or types in Avg mode), `A`/`Tab` toggle **Trial ↔ Type Avg**, `V` overlay **All Types**, `G` cycle grouping (**Condition+Type → Perturbation Type → Kinematics**), `E` **Exclude/Include** current trial from averages, `O` toggle peer-trial traces, `B` toggle baseline-relative vs absolute CoP, `S` save PNG.

### Demo HTML report & PNG figures (`hexapod-expt-report`)

Generate standalone figures (overview, trial-aligned tracking/forces/CoP, packet/command/read drop diagnostics, and AI 13–15 accelerometer inertial compensation) plus a single self-contained HTML report you can open in any browser:

```bash
# Latest session across <Documents>/hexapod-data-shortterm/expt (incl. date/subject subfolders):
uv run hexapod-expt-report --open

# Specific .npz session into a chosen folder (auto-overlays accel_cal.json if present alongside .npz):
uv run hexapod-expt-report path/to/session.npz --out-dir path/to/report --open
```

### Pre- & Post-Experiment Accelerometer Calibration (`Cal Accel` & `hexapod-accel-cal`)

Run the optional ~30 s unloaded 3D sweep (**plates empty**, `< 100 N` safety interlock) anytime before or after an experiment to calibrate `ai13–ai15` → platform acceleration (`[sway, surge, heave]` m/s², 3×3 matrix compensating arbitrary housing tilt/roll/pitch/yaw), measure exact SDK pose lag (`Δt_pose`), fit pure unloaded plate inertia (`K_plate` across `Fx, Fy, Fz, Mx, My, Mz`), check for a loose/wiggling mount, and verify the sensor did not shift between pre and post runs:

- **One-click in the live dashboard:** enter the Subject name (optional) and click **`Cal Accel`** in the session bar (automatically runs a ~4 s 4-move vertical heave sweep `±45 mm` on the host relay followed seamlessly by Speedgoat's horizontal `experiments/accel_cal_sweep.json` — no Speedgoat rebuild needed).
  - **Immediate results on `DONE`:** automatically saves timestamped `accel_cal_<YYYYMMDD_HHMMSS>.json` + `.png` straight into the subject's folder (`<Documents>/hexapod-data-shortterm/expt/YYYY-MM-DD_<subject>/`), updates the live **`Cal:`** badge, and restores your previous experiment protocol automatically.
  - **Automatic loose-mount / wiggle check (`mount_health`):** every calibration checks >20 Hz rattle, post-stop ringing, mid-sweep resting tilt slip, fitted axis orthogonality (`~90°`), cross-axis sensitivity spread, and per-move fit RMS, surfacing `OK` / `WARN` / `FAIL` in the JSON, diagnostic PNG, terminal summary, and live **`Cal:`** badge.
  - **Automatic pre- vs. post-mount check:** clicking **`Cal Accel`** a second time at the end of the session automatically compares against the earlier calibration in that subject folder and displays **`PASS` / `WARN` / `FAIL`** (3D `Δθ°`, gain drift `%`, cross-validated `Fx/Fy/Fz` residual `N`).
  - **Live true-accel & inertia-subtracted Scope channels:** once calibrated (or auto-loaded from an existing file in the subject folder), open the **`Scope`** drawer to plot `cal_a_surge_ms2`, `cal_a_sway_ms2`, `cal_fy_comp_N`, and `cal_fx_comp_N` live.
- **Offline calibration CLI (for any saved `.npz`):**

```bash
# 1. Pre-experiment calibration (saves accel_cal.json + accel_cal_report.png alongside the .npz):
uv run hexapod-accel-cal path/to/accel_cal_sweep_pre.npz

# 2. Pre vs. post mount-stability check (3D angle shift, gain drift, cross-validated force cancellation):
uv run hexapod-accel-cal path/to/accel_cal_sweep_pre.npz --post path/to/accel_cal_sweep_post.npz
```

- **Post-hoc inertial force compensation & drift removal (non-destructive; standalone script in [`examples/compensate_forces.py`](examples/compensate_forces.py) has zero repo dependencies and can be shared directly with collaborators):**

```bash
# CLI summary + optional save to <session>_compensated.npz:
python examples/compensate_forces.py path/to/session.npz path/to/accel_cal_<timestamp>.json --save
```

```python
from uofc_hexa.expt import accel_cal
import numpy as np

cal = accel_cal.load_calibration_json("path/to/accel_cal_<timestamp>.json")
with np.load("path/to/session.npz", allow_pickle=False) as z:
    col = {str(f): i for i, f in enumerate(z["fields"])}
    out = accel_cal.apply_plate_inertial_compensation(
        z["data"], col, cal, t=z["t"], track_drift=True, lp_hz=30.0
    )
# out["F_total_comp"] (N, 6) [Fx, Fy, Fz, Mx, My, Mz], out["cop_comp_mm"] (N, 2), out["accel_ms2"] (N, 3)
```

### Exporting to flat CSV (for MATLAB / R / Excel)

```bash
# Convert any .npz (or crash-recovered _raw/ folder) to a flat 1 kHz .csv and print integrity stats:
uv run hexapod-expt-export path/to/session.npz --csv

# Re-export an older uncompressed/untrimmed .npz into the compact format:
uv run hexapod-expt-export path/to/old_session.npz --out path/to/compact.npz
```

# Architecture notes (Jeremy, 2026-09-23)

## Proposed wiring and communication (per Ryan/Tyler emails below)

```
                    ┌───────────────────────────┐
                    │  Python GUI (any PC)       │  experiment config: trial list,
                    │  "master"                  │  randomization, profiles, channel toggles
                    └─────────────┬─────────────┘
                                  │ TCP/UDP or Simulink Real-Time API (config + start/stop)
                                  ▼
 force plates ──12 AI──►┌───────────────────────────┐
 EMG ─────────── AI ───►│  Speedgoat (real-time)     │  1 kHz fixed step, hard deadlines
 platform sync ─ AI ───►│  - sample all AI channels  │
                        │  - CoP position/velocity   │
 EVS stimulator ◄─ AO ──│  - trigger logic + jitter  │
                        │  - AO stimulator waveform  │
                        │  - log per-trial data      │
                        └─────────────┬─────────────┘
                                      │ UDP packet: "perturb: axis, profile, amplitude, t0"
                                      ▼
                        ┌───────────────────────────┐
                        │  Hexapod host (Linux/Win)   │  any ForceSeatDI binding: C/C++,
                        │  "slave"                    │  Python, C#, or the Simulink blocks
                        │  - receive UDP command       │  (Simulink blocks: Windows only)
                        │  - generate pose trajectory  │
                        │  - SendTopTablePosPhy @10 ms │
                        └─────────────┬─────────────┘
                                      │ USB or Ethernet — ForceSeatDI64.dll / ForceSeatDI64.so
                                      ▼
                        ┌───────────────────────────┐
                        │  PS-6TL-350 controller      │  inverse kinematics, ramps,
                        │  (in the platform)          │  actuator servo loops
                        └─────────────┬─────────────┘
                                      │ 6 actuators
                                      ▼
                                  top frame  ──►  participant on force plates
```

The hexapod cannot hang off the Speedgoat directly: ForceSeatDI ships only
for Windows x64 (`ForceSeatDI64.dll`), Linux x64 (`ForceSeatDI64.LinuxPC.so`;
the C loader expects it renamed to `./ForceSeatDI64.so`) and Raspberry Pi
(`ForceSeatDI64.RSPi_4_*.so`). That is the only reason the hexapod host exists
in the chain. The host does not have to be Windows or Simulink: the same API
is callable from C/C++, Python (rig/uofc_hexa) or C#, and only the
vendor's Simulink blocks are Windows-only. "Host" here means the machine that
drives the hexapod; if a Speedgoat is used, the separate Simulink Real-Time
development computer that builds and deploys models to it is Windows, but it
does not need to be in the real-time path.

## Trigger-to-motion latency, Option A as proposed (estimates, nothing measured yet)

This is for the chain drawn above with a Windows host running Simulink. See
Option E below for the tighter Linux design.

| Hop | Typical | Jitter | Basis |
| --- | --- | --- | --- |
| CoP condition met → Speedgoat detects | ≤1 ms | ~0 | one 1 kHz step |
| Speedgoat → host, UDP on a direct LAN cable | 0.1–1 ms | <1 ms | normal for a dedicated link |
| Host Simulink picks up the packet | 0–10 ms | ~10 ms | depends on model step; vendor examples run at 10 ms |
| Windows scheduling on top of that | 1–5 ms | up to 15 ms | not real-time; worst case when the OS is busy |
| SDK call → controller receives command | 1–2 ms USB, ~1 ms Ethernet | ~1 ms | USB HID polling interval |
| Controller ramp → first measurable motion | 10–30 ms | small, deterministic | acceleration profile; 0.66 g max means ~17 ms to 1 mm |
| **Total trigger → motion** | **~20–50 ms** | **~10–20 ms** | dominated by the host PC hops |

Consequences:

1. The Speedgoat will not know when the platform actually moved. It must
   record a ground-truth onset signal: an accelerometer on the top frame, or a
   digital sync line, sampled as one more channel. Relaying the SDK's
   reported pose back over UDP is second best (it carries the same jitter).
2. The command itself should be stamped with a Speedgoat timestamp so the
   per-trial file can record intended vs actual onset.
3. The host step size should be as small as the vendor library tolerates
   (10 ms is proven by their own examples; 5 ms is used in their Python demo).
4. Measured 2026-09-29 on this Windows laptop (Python 100 Hz loop, M10 over
   USB): mean period 10.2 ms, but a 110–156 ms stall every 5–15 s, and all
   gaps quantised to the 15.6 ms Windows timer tick. The platform held its
   last setpoint through each stall. Windows is fine for testing, not for
   time-locked perturbation onset.

## Do we need Speedgoat at all?

Not strictly. What the experiment actually needs is (a) deterministic
sampling of ~14+ analog inputs and one analog output, (b) a trigger decision
inside a few ms, (c) time-locked per-trial recording, and (d) hexapod
commands. Two ways to get that:

**Option A, as proposed: Speedgoat + Windows Simulink host.** Two computers, one UDP
hop, Simulink everywhere. Pros: hard real-time I/O with vendor-supported DAQ
modules; the lab's own staff can maintain Simulink models after the contract;
if the lab already owns the Speedgoat and I/O modules this costs nothing
extra. Cons: the extra hop and the Windows host add ~10–20 ms jitter to
perturbation onset; two machines to configure; MATLAB/Simulink Real-Time
licences.

**Option B: one Linux PC in C (or Python + C).** ForceSeatDI ships a Linux
x64 build, so a single box with a PREEMPT_RT kernel and a DAQ card (e.g. NI,
MCC, or a Comedi-supported board) could sample the plates, compute CoP,
decide to trigger, and call SendTopTablePosPhy in the same process. Pros:
removes the UDP hop and the Windows jitter entirely; one machine; no
MATLAB licence in the loop; we already have working DI code. Cons: someone
writes and maintains a real-time C application and DAQ driver integration;
the lab loses the Simulink workflow they asked for; DAQ vendor Linux driver
support varies; the vendor notes ForceSeatDI on Linux wants root for USB
(connecting over Ethernet avoids that).

**Option C: Windows host does everything, no Speedgoat.** A Windows DAQ
card sampled from the same process that drives the hexapod. Simplest, but
Windows cannot guarantee sample timing, so EMG/force-plate recordings would
have jitter in the ms range and the trigger loop is at the mercy of the
scheduler. Acceptable for pilot work, not for the time-locked recordings
Ryan describes.

**Option D: Speedgoat speaks the controller's Ethernet protocol directly.**
The controller accepts network connections (ConnectToNetworkDevice), so in
principle the Speedgoat could send packets itself and the hexapod host would
disappear along with its jitter. Blockers: the protocol is proprietary and
undocumented, and the DI library does more than framing. The Linux readme
says the library computes the work envelope on the PC, so inverse
kinematics and reachability checking almost certainly live in the DLL, not
the controller. Going this route means hand-rolling IK (needs NDA joint
geometry), envelope checks, keepalive/timeout semantics, handshake and
licence checks, and tracking protocol changes across firmware versions.
Firmware-side safeties (actuator stops, servo limits, thermal, E-stop, park)
would remain. Worth one question to the vendor ("is the network protocol
available under NDA for a real-time target?"); do not plan around it.

**Option E (proposed, tightest): Linux RT is the controller; Speedgoat is
only I/O and the logger.** The decision loop moves off the Speedgoat onto a
PREEMPT_RT Linux box, which commands the hexapod directly and reports the
hexapod's state back to the Speedgoat so the log carries it.

```
                  ┌────────────────────────┐
                  │  Python GUI (any PC)    │  config, trial list, start/stop
                  └───────────┬────────────┘  (TCP, not in the real-time path)
                              ▼
┌──────────────────────┐  UDP 1 kHz, NIC 1   ┌─────────────────────────────┐
│ Speedgoat: I/O+logger │ ──────────────────► │ Linux PREEMPT_RT "brain"      │
│ - sample force/EMG AI │  sample idx + force │ - CoP position/velocity       │
│   on its own clock    │                     │ - trigger state machine       │
│ - AO: EVS waveform    │ ◄────────────────── │   (conditions, jitter,        │
│   generated locally   │  echo sample idx,   │    randomisation, catch)      │
│ - logs everything,    │  events, commanded  │ - profile generator           │
│   one master clock    │  + SDK-reported     │ - ForceSeatDI64.so            │
│ - AI: accelerometer   │  pose, stim on/off  └──────────────┬──────────────┘
│   on top frame        │                                    │ Ethernet, NIC 2
└──────────▲───────────┘                                    ▼  (no root needed)
           │ accelerometer (ground-truth onset)   ┌─────────────────────────┐
           └──────────────────────────────────────│ PS-6TL-350 controller    │
                                                  └─────────────────────────┘
```

Loop design:

1. **The Speedgoat clocks the loop.** It sends one small UDP packet per
   1 kHz step: sample index plus the 12 force-plate channels (EMG is only
   logged, not streamed). The Linux control thread blocks on that socket, so
   its loop is paced by Speedgoat samples, not a second clock. If packets stop
   for more than a few ms, a watchdog holds the platform and pauses.
2. **The Linux control thread** (SCHED_FIFO, pinned to an isolated core)
   computes CoP and its velocity, runs the trigger state machine and profile
   generator, and writes the latest setpoint to shared memory. It never calls
   the SDK itself, so a slow SDK call cannot delay the decision.
3. **The Linux hexapod thread** (second isolated core) sends setpoints with
   `SendTopTablePosPhy` at the fastest rate the controller accepts (10 ms is
   proven, 5 ms is in vendor demos; measure 1–2 ms). On a trigger it is woken
   immediately (eventfd), so the first command goes out within about a
   millisecond instead of waiting for the next tick. It reads back the SDK
   pose and platform state each cycle.
4. **Everything is reported back to the Speedgoat.** Each Linux → Speedgoat
   packet echoes the sample index it is responding to and carries events
   (trigger fired, profile id, catch trial), the commanded and SDK-reported
   pose, and the platform state bits. The Speedgoat logs these next to its
   analog data on one clock, so every trial file has samples, decision,
   command and reported motion aligned. The top-frame accelerometer on a
   Speedgoat AI channel gives the true onset, independent of every software
   hop.
5. **The EVS stimulator waveform is generated on the Speedgoat**
   (deterministic AO). Linux only sends start/stop and a seed, so the
   stimulus stays sample-exact.

Linux RT setup: mainline kernel ≥ 6.12 with `PREEMPT_RT` (in mainline
since 6.12); `isolcpus`/`nohz_full`/`rcu_nocbs` for the two real-time cores;
`mlockall`; `SCHED_FIFO`; performance CPU governor and `cpu_dma_latency` = 0
(no deep C-states); two NICs on direct cables (Speedgoat, hexapod) with their
interrupts pinned to the real-time cores; busy-polling receive on the
Speedgoat socket. Written in C++; the Python GUI talks to it over TCP and is
never in the loop.

Trigger-to-motion budget for Option E (estimates, to be measured):

| Hop | Typical | Jitter |
| --- | --- | --- |
| CoP condition in the samples → Speedgoat sends packet | ≤1 ms | ~0 |
| UDP to Linux, direct cable, busy poll | 0.05–0.2 ms | <0.1 ms |
| CoP + decision on Linux | <0.05 ms | ~0 |
| Wake hexapod thread + SDK call → controller (Ethernet) | ~1 ms | ~1 ms |
| Controller ramp → first measurable motion | 10–30 ms | small |
| **Total** | **~12–33 ms** | **~1–2 ms** |

Compared with Option A, jitter drops from ~10–20 ms to ~1–2 ms. What is left
is the platform itself: the controller's ramp dominates the latency, and how
often it accepts a new setpoint sets the jitter floor. Neither can be tuned
from our side, so measure them first. With the M10 on hand, still before the
platform: SDK call duration distribution over Ethernet and USB on Linux, and
the fastest setpoint rate the controller accepts. On the platform: trigger →
accelerometer onset over a few hundred trials.

Note that Option E is Option B with the Speedgoat as the DAQ. If the lab
later drops the Speedgoat, a hardware-timed DAQ card on the Linux box
replaces it and the control code does not change.

Recommendation: Option E if the lab keeps the Speedgoat, Option B if it does
not. The file-by-file build plan for Option E is in PLAN.md. Either way the real-time logic is plain C++ in git, the Simulink side is
a thin I/O-and-logging model, and the lab keeps its MATLAB data files.
Before committing, still ask (1) whether the Speedgoat and its I/O modules
are already bought, and (2) who maintains the system after the contract. If
the maintainers only work in Simulink, Option A with the onset-sync channel
(point 1 of the latency notes) is the fallback. The hexapod-side work in
rig/uofc_hexa and the API notes carry over to all of these.

## Hardware on hand

PS-6TL-350 platform (rating label, photo in hexapodserial.jpg):

| Field | Value |
| --- | --- |
| Model / revision | PS-6TL-350, Rev 1.4.2 |
| Serial number | 249B-B66E0BF594 |
| Manufacture date | 2024-10-28 |

M10 Motion Imitator:

| Field | Value |
| --- | --- |
| USB ID / name | `0483:A110`, enumerates as `ForceSeatMP1` |
| Controller S/N (ForceSeatPM Devices window; also reported by USB and ForceSeatDI) | 5f0051-000150-344335-353720 |

Read-only SDK probe on 2026-09-24 (ForceSeatDI64.dll, USB): connection OK, no
module errors, referenced, not paused, soft-parked (state `0x52`), heave
-165.65 mm, and `GetLicenseStatus` false. The ForceSeatDI license lives on the
device and is activated once through ForceSeatPM: Tools and Diagnostic →
Devices → Quick Codes, then power-cycle and check Features shows FSDI
(docs/ForceSeatDI-manual.pdf, section 2).

2026-09-29: after entering the M10 quick codes below, `GetLicenseStatus`
returns true. Park-to-park surge and sway tests ran on the M10
(`uv run hexapod-park-test`, `hexapod-report`). ForceSeatPM must be
closed while the SDK is connected; it holds the USB device and the connect
call fails.

---

# SOP: Tyler 2026-09-15 13:30
Hi Jeremy,

Yes, and we'd like to have a library of standardized blocks for position control (displacement, ramp up and down time, etc.) and velocity control. I would like step, linear and sigmoidal profiles, all configurable from the GUI. 

I'd also like the flexibility to randomize different perturbation conditions within the overall experiment - fully randomized, pseudo/block randomized, and catch trials. Finally, some random component on the perturbation timing once they've met the CoP position and velocity conditions to apply the perturbation. I think the human in the loop approach will be important for managing response variability. 

Last, I would like configurable analog recordings - a list of accessible channels with a toggle button to record or not. 

In the long run, I would also like some visual stimuli that we can integrate, but let's get the platform going. 

# SOP: Ryan 2026-09-15 12:30

Hi Jeremy,

Yes, those items would be the first things to tackle here. A GUI (Python likely) that can be used to configure experiments, and some basic perturbations to start makes good sense. 

The way we think the controller should be setup is essentially Speedgoat realtime performing I/O (sampling the 12 force plate channels, EMG channels, etc, and outputting stimulator waveforms), calculating CoP, and triggering perturbations. Speedgoat will communicate via UDP to the host computer’s Simulink program which is receiving UDP commands and running the Motion Systems blocks. The Motion Systems blocks output and control the hexapod hardware. The Python GUI would essentially be used to configure/control the Speedgoat realtime level (master) and the host computer just does what it’s told (slave). I think this makes sense, and GPT agrees that this architecture will work for our purposes.

For example, the user configures an experiment on the Python GUI to run 10 surge perturbations, which are triggered after some fixed delay (plus some timing jitter), only when the CoP is near the centre of the plates and CoP velocity has fallen below some threshold (i.e., it triggers only when the participant is standing straight and relatively still). All analog input channels would be sampled around the time of triggering each perturbation and stored in separate data files/matlab data structures for each perturbation (like Kinarm). During some subset of perturbations, we can output a white noise signal that will drive an EVS stimulator to mess with vestibular sensory reliability. This is essentially all the functionality we’d need to have in place. 

Happy to discuss details further, but I think this gives you a good idea of what we’d be after. Time and money permitting we could look at other functionality such as implementing marker less motion capture with this setup, which is time-locked to the analog input recordings. Just a thought - there may be other things we think of later that we can extend the contract for.

Cheers,

Ryan


# Communication with Motion Systems

Hello.

    Regarding of the 3D models and signing NDA, please contact our Sales team trough the PRODUCT ENQUIRY form, following the link : https://qubicsystem.com/contact/

    Our software does not support MacOS, ForceSaetPM runs on Windows only. ForceSeatDI supports Windows and Linux (x64 + Raspberry), but it offers no simulation calculations.

    Could you, please elaborate what exactly you need from us exactly as your last sentence is not exactly unclear to us ?

Regards

## Activation codes and cabinet identifiers

Transcribed from `~/Downloads/code1.png` and `~/Downloads/code2.png`
(email thread “Platform arrived!”), 2026-09-24. Wrapped lines in the screenshots
are joined below; copy each code as one uninterrupted string.

The email labels the first code **SDK MI** (ForceSeatMI) and the second
**Motion Theater**. It does not explicitly label either as a ForceSeatPM
activation code. The cabinet license is recorded separately with its original
label. These have been transcribed, not tested for activation.

### M10 quick codes (serial 5F0051-000150-344335-353720)

Sent by Motion Systems by email for the M10 Motion Imitator. They were
entered via ForceSeatPM Quick Codes, and the M10 was reported working on
2026-09-29. Copy each code as one uninterrupted string.

SDK MI:

```text
c0e8d75cfa98016e37b73eaa41e83bc05dd0693b6e79fd6e528bbb5303fcbfc2590974fb6e2f00fb4f817556c39908c0eb3b5c5946fd27c90632ef83873a69f1aafd8fabc2a6d930f8283267dfdd1853cf6d5ceb0e02ef5c5de4a9d0ada62206201406d0b0df47e8
```

SDK DI:

```text
638ce3ae8ab9fa619fa0fa89264db9ecd4c6831c4f019840d58e4192
```

Motion Theater:

```text
689d51ca6d64085dbb864418b6b4e6af7fc2f54be678f8d09db0f4809c2a2303618e5493d10a6dd1615c9eb0faef4b58213f03aa5a3b263ca19f074bc6a98d3f2fcf7b04cbf8406acbb26e80346670e26af2d727d07871b55da35562d55be8f582bc3291b456cb32
```

### Power cabinet

- Serial number: `24A7-C7CE73286A`
- License number: `3A0034-001551-303338-353336`

### M10 delivery note

The second screenshot says an M10 had been purchased but was missing from the
crate. Motion Systems replied that it should have been included and would be
shipped immediately. This confirms the purchase and promised shipment, not
subsequent delivery or a local installation.

### OLD DOES NOT WORK SDK MI activation code

```text
7dc8b6297f1bafe6f83cd4e0b6290154cba6db65f7b9eaeed58e4192
```

### OLD DOES NOT WORK Motion Theater activation code

```text
8e7f37a60268692f663a33f467b81e8125e0df977b045beeb792ceac3126802d5b6c7eaf6c16ce8f598060a1c230c35125fd712e313bffe06c28bb8be52ba7ad0566413255e167990c68062d1f28a89e909edbf2219d08cfcdace6bcb07117c5a257d8496d43f96f
```
