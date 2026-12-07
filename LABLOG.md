# Lab log

Newest entry first. What was done, what is known, what to try next.

## 2026-12-07: unified web dashboard, Speedgoat TTL sync outputs, IMU cancellation plan

### Done

- **Multi-process 1 kHz realtime stack + Experiment Builder GUI** (`io_worker.py`, `relay_worker.py`, `shm_bus.py`, `recorder.py`, `rt_os.py`, `builder.py`, `read_timing.py`): 3 isolated OS processes with lock-free SharedMemory ring buffer, crash-safe binary logging (`state_stream.bin` / `relay_stream.bin` -> aligned 1 kHz `.npz` / `.csv`), and `<User Documents>/hexapod` default protocol folder.
- **Host UX & safety fixes:** explicit `0xB2` KNEEL yellow-button warnings everywhere; **Measure CoP** button with cross-platform audio countdown (`audio.py`); upfront warning when `ForceSeatPM.exe` / Motion Systems services own USB (`vendor.warn_if_ms_running`); `install_startup_expt.m` (calls `install(tg, app)` + `setStartupApp(tg, 'expt_rt')` so standalone Speedgoat boot persists across power cycles).
- **Unified single-window 2D + 3D + Controls web dashboard** (`dashboard.py`, `web/dashboard.{html,css,js}`): replaces Matplotlib + separate browser tab as the default `--ui web` in `hexapod-expt-run` and `hexapod-live` (`--ui matplotlib` kept as fallback). Frameless Chrome/Edge `--app` window (or `pywebview`), ~1.1 ms/frame Python build time on 20k rows, 60 fps Three.js + HiDPI HTML5 Canvas charts, single-click `Measure CoP` (`M`) / `Start` / `Stop` (`Space`) controls, `0xB2` KNEEL alert banner. All 23 unit/integration tests pass.
- **Speedgoat hardware 0/5 V TTL sync outputs (`rig/speedgoat/sync_ttl.m`, `expt_params.m`, `build_expt_rt.m`, `test_host_rx.m`):**
  - Uses IO324 Analog output **DAC 1** and **DAC 2** (`±5 V` scalar Model Step mode, reset to `0 V` on stop; no change to the 312 B UDP packet, 100% wire-compatible with the host):
    - **DAC 1 (`sync_gate_v`):** `+5.0 V` while the experiment is active (`HOMED` / `MOVETGT` / `WAIT_COP` / `RETURN`), `0 V` in `IDLE` / `DONE` / `FAULT` (rising edge = Start, falling edge = Stop/Done → **Delsys Trigger Module Start/Stop Trigger In**).
    - **DAC 2 (`sync_pulse_v`):** `+5.0 V` pulse for **50 ms** on every perturbation onset (`events` bit 1 → per-trial marker / IMU `SyncIn` / drift check).
  - Both signals are also logged to the Speedgoat target file log. **Requires one Speedgoat rebuild on MATLAB R2025b.**

### Next: IMU trigger sync & unloaded inertial-cancellation tests

1. **Rebuild & install `expt_rt` on the Speedgoat (plates empty):**
   - In MATLAB on the Speedgoat PC:
     ```matlab
     cd rig/speedgoat
     test_host_rx                  % desktop check: verifies host_rx + cop_from_plates + sync_ttl
     install_startup_expt(true)    % forces rebuild with DAC 1/2 TTL outputs, installs to SSD, sets startup app
     ```
   - Inspect the `build_expt_rt` dialog checklist to confirm `AnalogSetup` has DAC 1 & 2 enabled (`±5 V`, `Model Step`, `EnableFrame = off`) and `AnalogOut` has channels `[1 2]` at `0.001 s`.
   - Test standalone boot: `reboot(tg)` (plates empty) → after ~30 s, `uv run hexapod-expt-run --protocol experiments/demo_surge.json` should receive 1 kHz packets without `--start-target`.
2. **Verify hardware 0/5 V TTL outputs before connecting Delsys:**
   - Measure **IO324 DAC 1** and **DAC 2** BNCs with a multimeter / oscilloscope (or loop DAC 2 into a spare IO324 AI channel) while running `experiments/demo_one.json` (no hexapod needed):
     - Confirm **DAC 1** steps cleanly `0 V → +5.0 V` on **Start** and drops `+5.0 V → 0 V` on **DONE / Stop**.
     - Confirm **DAC 2** emits one crisp `+5.0 V`, **50 ms** pulse per trial right at `MOVETGT` (`events` bit 1).
3. **Verify Delsys Trigger Module sync (Speedgoat = master):**
   - Connect **DAC 1 → Delsys Trigger Module Start/Stop Trigger In** (configure Delsys software to Start on Rising Edge, Stop on Falling Edge).
   - Mount one Trigno Avanti pod rigidly onto the hexapod top frame between the force plates, configured in its **highest-rate IMU-only mode** (avoid 148 Hz EMG+IMU mode if a 370/518 Hz IMU-only mode is available).
   - Arm Delsys, click **Start** in the unified web dashboard, confirm Delsys starts and stops automatically and total duration matches Speedgoat `t_end - t_start` to within a few ms.
4. **Run unloaded inertial-cancellation experiment (decides Delsys vs. wired `Movella MTi-610`):**
   - With the **plates completely empty**, run `experiments/demo_fast.json` (0.41 g surge) plus Michael's 15 cm/s (400 ms) AP surges (and ±1.125° rolls once roll is added), logging 1 kHz forces on Speedgoat + Delsys IMU.
   - Offline in Python:
     1. Cross-correlate unloaded $F_x, F_y$ against Delsys $a_x, a_y$ to measure exact fixed pipeline lag $\Delta t$ (ms) and check whether $\Delta t$ stays constant across the first vs. last trial (clock drift check).
     2. Check for any RF packet dropouts near the servo drives.
     3. Fit a $6 \times 3$ empirical regression matrix $\mathbf{K}$ per plate ($\hat{\mathbf{F}}_{\text{artefact}} = \mathbf{K}\mathbf{a} + \mathbf{b}$) on half the unloaded trials and evaluate residuals on the held-out half.
   - **Decision threshold:**
     - Unloaded residual **~1–2 N** (comparable to Bertec static noise) with zero RF drops → Delsys is viable for pilot offline cancellation (and natively time-locks EMG to $T_0$).
     - Unloaded residual **> 5–10 N** at onset/deceleration, lag jitter, or RF dropouts — or for zero-setup permanent lab operation across all future studies → order wired **`Movella (Xsens) MTi-610`** (~$1.3k CAD w/ breakout cable) + wire `SyncOut`/`SyncIn` to Speedgoat.

## 2026-10-21: readback faults, tolerant relay, 3D viewer, tunable calibration

### Found

- **Speed is not capped.** demo_fast (14 surges of 100 mm in 0.375 s): 12 followed within
  45-90 ms and settled ~50 ms after the command. Two lagged 1.2 s and crept up slowly: the first
  move of the run and one after 25 s idle (others came after 10-18 s idle). Suspect a controller
  soft start after ~20 s without motion: `experiments/demo_idle.json` (waits 5/15/25/40 s) tests it,
  with and without `--accel-profile rapid`.
- **SDK error 2 = the pose/actuator readback dies, sends keep working** (the pause sent after
  each fault always took effect). Before it, ~200 ms loop stalls about every 20 s while holding,
  likely WinUSB read timeouts. The DLL never resets a halted pipe; Motion Systems' examples ignore
  failed reads, so their software would not notice. One fault dropped the controller off USB
  entirely (SDK error 3 on connect).
- **The Motion Systems services came back on their own** (Automatic; seen Running after a
  replug) although stop_ms_processes.bat had stopped them. A running Com64 holds the device:
  `pnputil /restart-device` then queues a reboot.
- **Software replug works:** `pnputil /remove-device "USB\VID_0483&PID_A110\<serial>"` then
  `pnputil /scan-devices` (admin, nothing holding the device) revived the readback.
- USB selective suspend is on (AC) on this PC; not yet changed.

### Done

- Relay and streaming tolerate failed reads (log, keep sending); reads at 20 Hz without the
  actuator read; readback dead 30 s -> stop after the current trial. Log always saved; `read_err`
  column. After read failures the run resets the USB link (admin) or prints the pnputil commands.
- Our tools refuse to connect while the Motion Systems services run; `start_ms_processes.bat`
  restores them for ForceSeatPM users.
- `uv run kneel`: lower to park at 50 mm/s and Park. hexapod-expt-run lifts/lowers at 50 mm/s.
- Lift stall check no longer trips when the lift starts at home.
- 3D viewer (`scene3d.py`, tornado + three.js, one message per frame): ~57 fps headless (meshcat 35).
  Forces in N with C = diag([500 500 1000 150 100 75]); GRF arrows at each plate's CoP (centres
  ±125 mm); fixed force ranges that widen to 1.1x the 20 s peak.
- Speedgoat calibration is tunable (`expt_cal.m`, `apply_expt_cal`, `retare_expt`); desktop tests
  pass. **Not yet built for the target**: one final rebuild with the plates empty.

### Next

1. Admin PowerShell: stop_ms_processes.bat, then demo_idle (auto, then rapid). Check stalls,
   read_err and the idle lags.
2. If stalls persist with the services stopped: rear/USB 2.0 port, short shielded cable, USB
   selective suspend off, USB isolator.
3. Final Speedgoat rebuild (plates empty), verify setparam/getparam; Fz sign check with a press.
4. **Relay in its own process.** A later demo run (14:58) faulted on a 587 ms relay loop stall
   (> STALL_ABORT_S 0.5) right as the plot window and 3D view opened: the relay thread shares the
   GIL with matplotlib and the viewer server. That run saved no data file (the rest of its
   terminal output was not captured). Move the relay to a separate process; the plot/3D read its
   pose. Also needed for the Linux PREEMPT_RT port.
5. `start_expt_rt` only rebuilds when a model source is newer than expt_rt.mldatx (the next call
   will: the tunable conversion). After it, `setStartupApp(tg, 'expt_rt')` boots the app with the
   Speedgoat (tares in the first 2 s: plates empty), no MATLAB needed day to day.

## 2026-10-20: Speedgoat app live, first platform motion, USB link drops pose reads

### Done

- **Speedgoat `expt_rt` built and running** on TargetPC1 (192.168.7.5), R2025b. Fixes needed on the
  way: UDP blocks live in `slrealtimeiplib`; receive width is `rcvWidth`; UDP Send has a Length
  input (double, 312); both UDP blocks need `useHostTargetConn` (the 10.10.10.x default fails at
  start); the IO324 Analog input has **one output port per channel**, so a Mux builds the 12-wide
  vector (before, only AI 1 reached the CoP block). Host gets 1000 packets/s, 0 lost.
- **Host firewall:** the Speedgoat cable is a Public network and uv's python.exe had inbound
  Block rules (from a cancelled prompt). Disabled them; added an allow rule for UDP 25000 from
  192.168.7.5 only.
- **Tare + gate:** load cells zeroed over the first 2 s after app start (plates must be empty);
  perturbation waits for a centred CoP; below `P.noise_floor_N` (empty plates) both CoP gates
  pass. Zero check with amplifiers on: all 12 channels within ±0.9 mV, SD ~0.2 mV.
- **Channel map:** the professor's ReadForcePlates.slx (identical to `simulink/`) reads only AI 3;
  its unsaved Aug 31 autosave (the version last built) reads AI 1-12 as two scopes of 6. No
  volts-to-force mapping anywhere on the PC (`ReadForcePlatescal.mat` is the code generator's
  empty parameter file). A y-push moved AI 2 and AI 8, so assumed order Fx Fy Fz Mx My Mz holds
  for Fy; **AI 1-6 = right plate, AI 7-12 = left**. `C` still `eye(6)`.
- **Real platform over USB:** connects with `--serial any` (S/N 3a0034-001551-303338-353336;
  enumerates as ForceSeatMP1, like the M10). Parked = state 0x52, heave -165.65 mm.
- **First motion under our software:** `hexapod-park-test --run-byte 0 --serial any --sequence
  "surge:+10,home"`: lift, +10.00 mm, home all clean (10.0 ms loops). **Run byte 0 = run on the
  PS-6TL-350.** The lower then aborted on one 212 ms loop stall (paused at heave -32.5 mm);
  lowered and parked by hand-run script.
- **Live view:** `hexapod-live --pose` adds a 3D platform panel (SDK pose read-only, Speedgoat
  setpoint as a ghost, RGB right/front/up triad; footprint and heights from the tech sheet, top
  size estimated, legs schematic). Analog legend labelled R/L Fx..Mz.
- **Protocols:** `experiments/demo_one.json` (+50 mm at 100 mm/s) and `demo_fast.json` (+100 mm at
  500 mm/s = 74% of the 680 mm/s maximum; 0.375 s, 0.42 G). Dry runs on the Speedgoat (platform
  untouched) match the plan exactly.
- **Relay / one-liner:** `uv run hexapod-expt-run --hexapod --protocol experiments/demo_fast.json`
  (defaults: serial any, run byte 0, maxSpeed 65535, tilt abort 1.0 deg, DLL found under
  ~/Documents/MotionSystems). Loop stalls under 0.5 s are held and logged; lowers to the park
  height at the end.

### Problem: pose/actuator reads fail with SDK error 2

The fast run aborted 8 s into the lift (heave -164.75 mm, paused) after three ~200 ms stalls:
`GetActuatorsPosLog failed; SDK error 2`. Afterwards every `GetTopTablePosPhy` and
`GetActuatorsPosLog` fails with error 2 in any new connection; `GetPlatformInfo` still works and
reports no module error. A USB replug clears it. Tests after the replug:

- Reads only, 30 s at 100 Hz: 9000 calls, max 1.7 ms, no failures.
- Paused sends at the parked pose (no motion): state 0x52 -> 0x11, then reads fail with error 2
  again, until the next replug.

**Likely cause:** the Windows services **MotionSystems Com64** and **MotionSystems AppWatcher64**
(ForceSeatPM's background services) are running and probably share the USB device with our
ForceSeatDI connection. Closing the ForceSeatPM window and tray icon does not stop them. The
controller is not on Ethernet (10.1.1.75 unreachable); the Speedgoat only talks to the host.

### Next

1. Double-click `stop_ms_processes.bat` (repo root; elevates itself, stops both services and
   ForceSeatPM), then replug the USB. Rerun the paused-send timing test (no motion). If there are no stalls and no
   error 2, the services were the cause; set them to Manual startup on this PC.
2. Then the 75% run: `uv run hexapod-expt-run --hexapod --protocol experiments/demo_fast.json`
   (area clear, E-stop in hand; lift starts at once, the surge on Start).
3. If error 2 persists with the services stopped: USB directly into the PC, USB selective suspend
   off; ask Motion Systems what `GetRecentErrorCode` 2 means (DLL 2.177); try Ethernet.
4. Force calibration (scale factors from the lab, amplifier output ±5 V; halve them for ±10 V):
   `C = diag([500 500 1000 150 100 75])` per plate (N/V for Fx Fy Fz, N·m/V for Mx My Mz). Check the Fz sign with a press first (a negative Fz
   would read as empty plates and trigger the override). Rebuild with the plates empty (re-tare).
5. Verify the rest of the channel order (Fz, moments) by pressing on each plate; set
   `P.noise_floor_N` from the empty-plate Fz noise once `C` is real.

## 2026-10-08: transient tilt during fast moves, and what the force plates can tell us

- **The 0.5° tilt guard** (`TILT_LIMIT_DEG` in `level_move.py`, used by `hexapod-park-test`)
  is an abort threshold on the SDK-reported roll/pitch/yaw; we always command zero rotation.
  On the M10, smooth 300 mm moves in 0.7–1.0 s reported 0.18–0.44° and a 0.5 s move 0.46°,
  so fast runs on the robot may trip it mid-move. To do: a `--tilt-limit` option (default
  0.5°) so fast runs can raise it deliberately and report the peak.
- **Cause:** the six actuator servos lag their targets by different amounts during fast
  moves, so the top frame twists in transit. The reported tilt is forward kinematics of
  the measured actuator positions, not a measurement of the frame.
- **Ways to reduce it, in order:** gentler profiles (longer, or higher-order S-curves); try
  the controller's acceleration profiles on the robot (the M10 ignores them); iterative
  learning control: repeat a profile, record the reported tilt, feed back the opposite
  roll/pitch/yaw (lag-shifted) as feedforward until it converges, learnt with a
  representative load. Not recommended: real-time tilt feedback, or per-actuator commands
  via `SendActuatorsPosLog` (needs confidential geometry, bypasses the vendor checks).
- **Force plates cannot separate tilt from acceleration** (tilt shows as shear W·θ, about
  6 N for 0.5° on 700 N; a 0.15 g acceleration shows as about 105 N in the same channels).
  They are fine for static tilt with an inert load, not mid-move or with a person on them.
- **Plate inertial artefact:** the plates' own top mass produces forces during
  accelerations even when unloaded, so force and CoP during perturbations contain an
  artefact. Correct by subtracting unloaded recordings of each profile, or with an
  accelerometer. Together with true onset timing and frame tilt, this argues for a small
  IMU (gyro + accelerometer) on the top frame, logged on the Speedgoat. Raise with Ryan
  and Tyler: what transient tilt is acceptable for the paradigm?

## 2026-10-07: where we are, and the Ethernet checklist for tomorrow

### Done

- **Reachability measured on the M10 imitator** (`hexapod-envelope`, paused probe,
  nothing moves; 70 heights in 3 s). At home height surge reaches −306.2 / +272.7 mm and
  sway ±265.6 mm: matches the tech sheet to 0.5 mm, so the probe measures the real
  PS-6TL-350 kinematics. Widest surge: 638 mm at heave −30 (−336 / +302).
- **30 cm surge answer:** at home height centre the stroke, −167 → +133 mm (139 mm spare
  each end). It fits with ≥ 25 mm spare from heave −80 to +90. Spec-limited minimum time
  0.55 s; 0.83 s with our S-curve; first fast try ~1.2 s (`--rate 470 --max-speed 65535`).
- **Imitator speed tests** (`hexapod-dynamics`, refuses any controller except the M10):
  the M10 ignores `maxSpeed` and `accelerationProfile`, steps 300 mm in 0.37 s (~1.5 m/s,
  faster than the real platform can), tilts ~1° during instant steps. Windows sender
  stalls of 65–130 ms show up as lurches in fast streamed moves.
- **Report:** `uv run hexapod-reachability-report` → `output/reachability/hexapod-reachability.html`
  (3D M10 reach, mm height slider, side view, speed section, API table).
  The measurements behind it are committed in `rig/data/reachability/` (imitator sweep,
  speed tests; CSV gzipped), so the report rebuilds on any machine without the M10. Fresh
  measurements in `output/reachability/` take precedence.
- **Experiment FSM:** `rig/speedgoat/` (fsm_expt, cop_from_plates, pack_state, trial CSV,
  desktop test, wiring README) and host tools `hexapod-live` (live UDP plot) and
  `hexapod-expt-emulator`. Python mirror tested end to end (1–2 kHz, no lost packets).
  MATLAB files not yet run (no MATLAB on the dev laptop).
- **Robot connection:** USB with `--serial any` failed (ConnectToUsbDevice, error 3).
  ForceSeatPM shows the controller at **10.1.1.75**. Host "Ethernet" adapter is
  192.168.7.2/24 (probably the Speedgoat link) and we added 10.1.1.10/24 to it. Ping to
  10.1.1.75 fails and `--ip 10.1.1.75` has **not** connected yet. Ethernet 2 and 3 are
  unplugged.

### Tomorrow at the lab: get the controller connection working

Prep: `git pull`, `uv sync`, `$env:FORCESEATDI_LIBRARY = "...\ForceSeatDI64.dll"` (the file,
not its folder). Administrator PowerShell. Write down every result below.

1. **Trace the cables.** Which PC port goes to the Speedgoat, which to the hexapod
   cabinet (or a switch)? Is there also a USB cable from the cabinet to the PC?
2. **How does ForceSeatPM connect?** With ForceSeatPM open and showing the platform
   connected:
   ```powershell
   arp -a | Select-String "10.1.1.75"
   Find-NetRoute -RemoteIPAddress 10.1.1.75 | Select-Object InterfaceAlias, IPAddress
   Get-NetTCPConnection -OwningProcess (Get-Process ForceSeatPM).Id -ErrorAction SilentlyContinue | Format-Table RemoteAddress, RemotePort, State
   Get-NetUDPEndpoint -OwningProcess (Get-Process ForceSeatPM).Id -ErrorAction SilentlyContinue | Format-Table LocalAddress, LocalPort
   Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_0483' }
   ```
   Also screenshot ForceSeatPM → Tools and Diagnostic → Devices (USB or network?).
   - 10.1.1.75 in `arp` with a real MAC → ForceSeatPM uses Ethernet; go to step 3.
   - Not in `arp` but a `VID_0483` device present → ForceSeatPM uses USB; close
     ForceSeatPM (tray icon too) and try `--serial any` (step 5).
3. **Give the controller its own port (recommended).** If the cabinet cable is on the
   Speedgoat's port or a switch, move it to Ethernet 2, then:
   ```powershell
   Remove-NetIPAddress -InterfaceAlias "Ethernet" -IPAddress 10.1.1.10 -Confirm:$false
   New-NetIPAddress -InterfaceAlias "Ethernet 2" -IPAddress 10.1.1.10 -PrefixLength 24
   ```
4. **Firewall.** ForceSeatPM gets through because its installer added firewall rules;
   uv's Python has none, and the new network is probably classed "Public".
   ```powershell
   Get-NetConnectionProfile | Format-Table InterfaceAlias, NetworkCategory
   Get-NetFirewallApplicationFilter | Where-Object Program -like "*ForceSeat*" | Format-List Program
   $py = (uv run python -c "import sys; print(sys._base_executable)")
   New-NetFirewallRule -DisplayName "ForceSeatDI (uv python)" -Direction Inbound -Program $py -Action Allow -Profile Any
   ```
   If that is not enough, a one-minute test with the Public profile firewall off tells
   us whether the firewall is the cause at all (turn it straight back on; check this is
   allowed on the lab PC):
   ```powershell
   Set-NetFirewallProfile -Profile Public -Enabled False   # test only
   # run step 5
   Set-NetFirewallProfile -Profile Public -Enabled True
   ```
5. **Connect (ForceSeatPM fully closed).** Nothing moves past the path check unless it
   connects; this run is +10 mm surge only.
   ```powershell
   uv run hexapod-park-test --hardware --run-byte 0 --ip 10.1.1.75 --sequence "surge:+10,home" --output output/first
   uv run hexapod-park-test --hardware --run-byte 0 --serial any --sequence "surge:+10,home" --output output/first
   ```
   Record the last line: `Connected to controller S/N ...`, or the exact
   `... failed; SDK error N`. Different error numbers mean different problems.
6. **Speedgoat address while we are at it:** `Test-Connection 192.168.7.5 -Count 2`, and in
   MATLAB `tg = slrealtime; tg.TargetSettings`.

### Once connected

1. Note the controller serial and the working transport (`--ip` or `--serial`) in README.
2. Robot reach, no motion: `uv run hexapod-envelope --ip 10.1.1.75 --heave-step 5 --output output/reachability/robot.json`,
   then `uv run hexapod-reachability-report`: the robot appears as a third 3D view.
3. Slow motion check: `hexapod-park-test` default ±250 mm sequence at 10 mm/s, area clear,
   E-stop in hand. Then the 300 mm stroke at increasing `--rate` (100 → 235 → 340 → 470),
   checking each `hexapod-report` for lag, overshoot and lurches.
4. Undo the firewall test if used; remove the 10.1.1.10 address from whichever adapter
   does not need it.

### Open items

- Force-plate make, channel order and calibration (for `cop_from_plates.m`).
- Host heartbeat into the Speedgoat (`host_ok`), and the host relay that forwards the FSM
  setpoint to the hexapod and sends back the reported pose.
- The vendor Simulink blocks never call a connect function: check whether they can reach
  an Ethernet controller at all before relying on them.
