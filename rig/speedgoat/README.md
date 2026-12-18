# Speedgoat experiment model: expt_rt (force channels, FSM, host link)

The Speedgoat (Simulink Real-Time, QNX) is the I/O box and master clock. It runs the trial
state machine at 1 kHz on the force-plate CoP, takes its trial table and Start from the host,
and streams its state back. The host program sends the protocol, starts the run and
live-plots it:

```
host (Windows)                                       Speedgoat (expt_rt, 1 kHz)
hexapod-expt-run --- UDP 25001, 100 Hz ---------->  host_rx: heartbeat, Start (0/1/2/3), home, 12-col row
  protocol JSON      168 B (v2): seq, start,             | table + start + host_ok + hold_gate
                     12-col row k, home_xyz_mm           v
  live plot  <------ UDP 25000, 1 kHz ------------  fsm_expt <-- cop_from_plates <-- IO324 AI
  + .npz record      360 B (v3): state, CoP, echo,       |
                     12 zeroed AI + 4 raw aux AI +   pack_state --> UDP Send
                     2 DAC TTL outputs (ao1, ao2)    file log (authoritative record)
```

**Status:** block functions tested in plain MATLAB (`test_host_rx.m`, `test_fsm_expt.m`),
byte layouts cross-checked against the Python side, host program tested end to end against
the emulator. `build_expt_rt.m` runs on R2025b and the model compiles (Update Diagram); not
yet built and run on the Speedgoat itself. The host relay to the hexapod (`--hexapod`) is
written but not yet run against a controller.

## Running the demo

On the lab PC (MATLAB R2025b with Simulink Real-Time, Speedgoat I/O libraries):

```matlab
cd rig/speedgoat
build_expt_rt        % once: generates expt_rt.slx; read the "Check in the block dialogs" list
start_expt_rt        % builds if needed, loads and starts it on the Speedgoat
```

Then in a terminal (Windows asks once to let Python through the firewall; allow it):

```powershell
uv run hexapod-expt-run --protocol experiments/demo_surge.json
```

It waits for the state stream, sends the table until the Speedgoat echoes every row with the
same checksum, then enables **Start**. `--auto-start` skips the button; `--start-target` runs
`start_expt_rt` through `matlab -batch` first. Closing the window sets Start = 0, keeps the
heartbeat until the Speedgoat is idle, and saves the stream to `output/expt/<name>_<time>.npz`.

**Plates empty when the app starts:** `cop_from_plates` zeroes the load cells over the first
`P.tare_s` (2 s) and the FSM ignores Start until then. The host plots the zeroed volts. To
re-zero without a restart (plates empty, idle): `retare_expt`.

**Calibration is tunable, no rebuild:** gains `C1`/`C2`, plate centres, `dz`, `min_fz_N` and
`noise_floor_N` live in `expt_cal.m`. `start_expt_rt` pushes them after every load; to change
them on the running app, edit `expt_cal.m` and run `apply_expt_cal`. They reach the model as
`CAL_*` Simulink.Parameters (`expt_tunables.m`, ExportedGlobal) read by Constant blocks, and
editing them never makes the build stale.

With `--hexapod --run-byte 0` (plus `--ip 10.1.1.75` for the platform on Ethernet; default is
the M10 imitator on USB) the host also drives the platform (`rig/uofc_hexa/expt/relay.py`):
before Start it checks every protocol target paused (FullMatch; nothing moves on a rejection)
and lifts from park to home; during the run it sends the Speedgoat's setpoint every 10 ms,
slew-limited, and pauses the platform on a stale stream (> 0.5 s), a Speedgoat FAULT, a pose
outside the bound or tilt limit, or any SDK error; after the run it lowers and parks. What it
sent and what the SDK reported are saved in the same `.npz` (`relay`, `relay_fields`).
The E-stop remains the real stop.

Without a Speedgoat: `uv run hexapod-expt-emulator` in one terminal (`--fz 0` for empty
plates), then `uv run hexapod-expt-run --target 127.0.0.1`.

## Protocols (why no file on the target)

A protocol is JSON on the host (`experiments/*.json`, format in `rig/uofc_hexa/expt/protocol.py`;
`uv run hexapod-expt-protocol demo` writes the demo). The host streams it to the target as
rows of the command packet, so there is no file on the QNX side and no rebuild per protocol:

- The table and `home_xyz_mm` only change while Start is 0 (stop) or 3 (paused-hold, which keeps `start = 0` to `fsm_expt` while asserting `hold_gate = 1` so `sync_ttl` holds DAC 1 at `+5 V` across inter-block/mid-run Pauses and Kneels), so they are frozen for a run.
- `host_rx.m` re-checks `home_xyz_mm` (`P.home_heave_mm` = `[-30, 0]`, `|home_xy| <= 50 mm`) and
  every row's absolute start and target poses (`home + row`) against the convex kite through
  `P.limits_mm` (widened to `P.limits_low_mm` when home heave is in `[-30, -15] mm`) and
  `P.max_peak_speed_mm_s`; a bad row or bad home is counted in `n_rejected` and blocks Start.
- The checksum echo (`home·[1 2 3] + Σ TT(k,j)·(12k+j)`) proves the target holds exactly the host's
  table and home before Start.
- The Speedgoat setpoint `sp` stays relative to `home_xyz_mm`; the host relay sends `home + sp`.
- The table and every row arrive in the target's file log, so the run is self-describing.

Alternatives considered: scp a file to the target (it accepts SSH) and read it in the model,
which needs custom file I/O code in the real-time app; or bake the table into the build,
which means a rebuild (minutes) for every protocol change.

## Files

| File | Role |
| --- | --- |
| `build_expt_rt.m` | Generates `expt_rt.slx` (IO324 blocks copied from `simulink/ReadForcePlates.slx`) |
| `start_expt_rt.m` | Build if stale, load and start on the target |
| `host_rx.m` | MATLAB Function block: command packet → Start, host_ok, trial table, echo |
| `fsm_expt.m` | MATLAB Function block: the trial state machine and open-loop setpoints |
| `cop_from_plates.m` | MATLAB Function block: tare, then analog inputs → combined CoP and total Fz |
| `sync_ttl.m` | MATLAB Function block: hardware 0/5 V TTL sync on IO324 DAC 1 (run gate) & DAC 2 (50 ms onset pulse) |
| `pack_state.m` | MATLAB Function block: the 45-double (v3, 360 B) state packet (+ raw `ai13..ai16`, `ao1`, `ao2`) |
| `install_startup_expt.m` | Build if needed, `install` to Speedgoat SSD, `setStartupApp`, verify `getStartupApp`, start |
| `expt_params.m` | Build-time parameters `P` (limits, CoP filter, AI channels, plate channels) and `net` |
| `expt_cal.m` | Tunable calibration: plate gains, centres, dz, `min_fz_N`, `noise_floor_N` (no rebuild) |
| `expt_tunables.m` | Creates the `CAL_*` Simulink.Parameters for the build |
| `apply_expt_cal.m` | Pushes `expt_cal.m` onto the loaded or running app |
| `retare_expt.m` | Re-zeroes the load cells on the running app (plates empty) |
| `load_trials.m` | Trial CSV (8- or 12-column) → 500×12 table matrix, for the desktop tests |
| `trials_example.csv`, `trials_stationkeep.csv` | Desktop test CSVs (return_always and stationkeep) |
| `test_host_rx.m`, `test_fsm_expt.m` | Desktop tests (plain MATLAB, no Simulink) |

Python side (`rig/uofc_hexa/expt/`): `command.py` (command packet, `host_rx` mirror),
`packet.py` (state packet), `fsm.py` (FSM mirror), `protocol.py`, `run_expt.py`
(`hexapod-expt-run`), `relay.py` (setpoint → hexapod), `live_view.py` (`hexapod-live`), `emulator.py`. Keep each mirror in step
with its MATLAB block.

## States

```
IDLE --Start=1--> [optional RETURN glide to row 1 start] --> PRE_COP (CoP centred + min_pre_s) --> HOMED (Beep 1)
  ^                  ^                                                                                |
  |                  |                                                             random_s elapsed   | (CoP unconstrained)
  |                  |                                                                                v
  |                  +--- stationkeep (return_mode=1, Start=1, k<n; skip RETURN) --- WAIT_COP <-- MOVETGT
  |                  '--- return_always / last / Stop / Pause ---> RETURN -----------'
  |                                                                  |
  '-- Start=0 (Stop) or Start=2 (Pause, after recovery) -------------+--> last trial --> DONE (sp = 0)
host_ok = 0 in PRE_COP/HOMED/MOVETGT/WAIT_COP/RETURN --> FAULT (setpoint frozen; restart the app)
```

Moves are open-loop smoothsteps: duration = 1.875 × distance / peak speed (minimum 0.2 s).
Heave stays 0 (relative to the protocol's `home_xyz_mm`). "CoP centred" (`PRE_COP` and `WAIT_COP`)
= total Fz at least `min_fz_N`, CoP within `cop_radius_mm` of the centre, running SD below
`cop_sd_mm`. `PRE_COP` waits until both `t_state >= min_pre_s` (optional feedback speech window)
and the CoP gate passes (CoP gate bypassed if plates are empty or `distance_mm == 0` for quiet
stance). Once `HOMED` begins (Beep 1), CoP is unconstrained so anticipatory postural adjustments
are never gated or delayed. In `return_stationkeep` (`return_mode = 1`), `WAIT_COP` advances
directly to the next trial at the current offset (carrying over earned CoP-stability credit unless
it timed out), skipping `RETURN`; the last trial, Stop (`start = 0`), and Pause (`start = 2`, which
lets `WAIT_COP` finish cleanly) always glide back to `[0, 0, 0]` via `RETURN` before `IDLE`/`DONE`.
On mid-block Resume with a non-zero row-1 start pose, the FSM glides there smoothly via `RETURN`
(without emitting onset bit 1) before `PRE_COP`. **Empty-plate override:** with total Fz below
`noise_floor_N` both CoP gates pass, so the protocol runs on an empty platform; loads between the
noise floor and `min_fz_N` (both in `expt_cal.m`; someone stepping on or off) wait. `max_wait_s`
ends `WAIT_COP` if the CoP never settles.

## Before a real run

1. **Force-channel map.** `simulink/ReadForcePlates.slx` reads only AI 3 of the IO324-200k
   (±5.12 V, single-ended). Set `P.ai_channels` to the plates' 12 channels, and
   `P.plate_channels` rows to positions within that list. Fill in `C1`, `C2`, `origin_mm` and `dz_mm` in `expt_cal.m`, then
   check signs by standing on each corner while watching the analog and CoP panels.
2. **UDP blocks.** Check the dialog values `build_expt_rt` lists (ports 25001 in, 25000 out to
   192.168.7.2). Speedgoat recommends a dedicated real-time Ethernet port for UDP if the target
   has one; the host-target link works for a demo. Avoid ports 1–1023 and 5500–5560.
3. **Noise floor.** `noise_floor_N` in `expt_cal.m` (50 N) is a placeholder: set it from the zeroed, empty
   plates' Fz noise once `C` is real.
4. **Relay on hardware.** First on the M10 imitator, then the platform at a short protocol with
   the area clear and E-stop in hand. The relay runs on the host because the controller is only
   reachable through ForceSeatDI, a Windows DLL; the Speedgoat (QNX) cannot call it.
