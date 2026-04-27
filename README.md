# MPC Brain · Maze Visualizer

A real-time browser visualizer for the MPC Brain maze experiment.
Sits at `H:\mpc-visualizer\` so it doesn't weigh down the main project.

Renders the engine traversing procedurally-generated mazes with live
phase classification, dynamical-gate state, FDR release events,
energy and τ trajectories, symbolic-forebrain action log, and full
cluster bookkeeping.

## What it shows

- **Maze** — procedurally generated, configurable size; A* shortest
  path drawn faintly underneath; goal cell pulses.
- **Agent** — glowing dot that moves smoothly through the maze. Color
  encodes the current phase (C/S/K/R). Trail fades out behind it.
- **Phase indicator** — large letter on the right showing the engine's
  current phase, color-coded.
- **Dynamical gate** — live `τ_E` value, pinned / unpinned state, last
  cached FDR slope, total releases since start. When the gate fires
  (basin entry → FDR measurement), the agent gets an expanding-ring
  pulse and a `FDR fired` line lands in the action log.
- **Pinned ring** — when the engine is in the pinned regime
  (`tau_E < 0.05`), a dashed blue ring appears around the agent.
- **Charts** — last 500 steps of `E(v)` and `τ_E` (log scale).
- **Action log** — scrolling stream of phase transitions, forebrain
  add/remove proposition events, and FDR releases, color-coded.
- **Stats** — cells visited, registered constraint handles, current
  budget, total commits.

## How to run

Pre-requisites:
- Python 3.12+ with the MPC Brain pack stack installed (numpy, scipy,
  matplotlib, z3-solver). The visualizer imports from `H:\mpc-brain`.
- `mpc_engine_rfc001.py` at `H:\mpc-brain\` (Ron-supplied).
- A modern browser (Chrome, Firefox, Edge — Safari should also work).

```powershell
# From any shell:
python H:\mpc-visualizer\server.py
```

Then open <http://localhost:18765> in a browser.

The server is single-client by design — opening a second tab restarts
the run. Override host/port with `MPC_VIS_HOST` / `MPC_VIS_PORT` env
vars (default `127.0.0.1:18765`). On Windows, ports in Hyper-V's
excluded range (commonly chunks of 1024–8000) error out at bind with
`WinError 10013`; ports in 18000–18999 or 30000+ usually work.

## Controls

The footer has live controls; clicking **restart** starts a new run
with the current settings:

| Control | What it does |
|---|---|
| **maze** | Maze edge length (square; e.g. 7 = 7×7 cells, 20 = 20×20). |
| **steps** | Maximum simulation steps per maze. The engine usually doesn't reach the goal in 1500 steps with the default forebrain rules. |
| **rate** | On-wire event rate (Hz). The engine itself runs as fast as Python; this caps how many step-events go to the browser. Higher = smoother + faster playback. |
| **loop** | If checked, immediately starts a new randomised maze on completion. Uncheck to stop after one. |

Run-time URL parameters (passed to `/stream`): `w`, `h`, `n`, `rate`,
`loop`, `seed`. The UI sets `seed` to a fresh random value on each
**restart**.

## Tips for video recording

- Resize the browser window to 1920×1080 or 1280×720 before
  recording — the maze canvas auto-scales to fill its panel.
- Use a recorder like OBS to capture the browser window.
- Bigger mazes (20×20+) look more impressive. With `rate=120` and
  `steps=3000`, a single run takes ~25 seconds on screen.
- `loop` mode + a long recording window gives you continuous footage
  with seamless transitions between mazes.
- Press **F11** for fullscreen browser; the layout adapts.

## Architecture

```
┌─ browser ────────────────────────────────────────────┐
│  EventSource('/stream')                              │
│  Canvas renderer + Chart.js + DOM updates            │
└──────────────────────┬───────────────────────────────┘
                       │ Server-Sent Events (NDJSON)
                       │
┌─ Python (stdlib HTTP) ───────────────────────────────┐
│  ThreadingHTTPServer                                  │
│  /stream → SSE handler                                │
│      └─ MazeRunner thread                             │
│              ├─ MazeWorld(w, h, seed)                 │
│              ├─ PersistenceCluster + DynamicalEngine  │
│              ├─ SymbolicForebrain plan loop           │
│              └─ emit() per step / event → queue       │
└──────────────────────────────────────────────────────┘
                       │ imports
                       ▼
                 H:\mpc-brain\
                 (pack stack: dynamical_gate, persistence_substrate,
                  metareasoner, symbolic_forebrain, z3_socket, ...)
```

No third-party Python dependencies; only stdlib + the MPC Brain
project. Frontend pulls Chart.js from a CDN; everything else is
hand-rolled in `static/visualizer.js`.

## Event protocol

The server streams NDJSON over SSE. Event types:

| `type` | Fields |
|---|---|
| `maze_init` | `width`, `height`, `openings`, `start`, `goal`, `astar_path`, `n_steps`, `loop_iter`, `seed`, `rate_hz`, `dim` |
| `step` | `step`, `position` (dim-D), `cell`, `phase`, `energy`, `tau_estimate`, `is_pinned`, `cached_fdr_slope`, `release_count`, `n_handles`, `local_budget`, `n_effector_events`, `cells_visited` |
| `phase_transition` | `step`, `from`, `to`, `energy`, `fdr_slope` |
| `plan_action` | `step`, `kind` (`add_proposition` / `remove_proposition` / …), `label` |
| `fdr_release` | `step`, `slope` |
| `complete` | `loop_iter`, `step`, `cells_visited`, `reached_goal`, `release_count`, `cached_fdr_slope` |
| `error` | `msg` |
| `shutdown` | (worker exited cleanly; client should close the SSE) |

## Known limitations

- **Single client.** Opening a second tab restarts the run.
- **Substrate dim ≠ 2.** The maze runs at `dim=4` per the Session-5
  config; only the first two coordinates are used for the visual cell
  mapping (which is what `MazeWorld.position_to_cell` does anyway).
  No information is hidden — the energy, gate, and phase reflect the
  full-dim dynamics.
- **No client-side replay or scrubbing.** The visualizer is a live
  view of the running engine; if you want to scrub through a run,
  record the screen.
- **The maze experiment doesn't usually reach the goal** with the
  current Session-5 forebrain rules; the agent commits to a small
  neighbourhood and stays. That's a known open item in the main repo
  (the M6 "remove-behind-cell" rule, deferred). The visualizer shows
  this honestly — you'll see the agent commit and oscillate, with
  goal-reaching as a bonus rather than the norm.
