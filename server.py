"""H:\\mpc-visualizer\\server.py — MPC Brain real-time visualizer.

Stdlib HTTP server with Server-Sent Events streaming. Runs the maze
experiment with a step callback that pushes JSON events to the
browser. Loop mode auto-spawns a new randomised maze on completion.

Usage:

    python H:\\mpc-visualizer\\server.py
    # Then open http://localhost:8765

Configurable via URL query params on /stream:

    ?w=10&h=10&n=2000&rate=120&loop=1&seed=42

No third-party Python deps; pulls Chart.js from CDN on the frontend.
Imports the maze stack from H:\\mpc-brain.
"""

from __future__ import annotations

import json
import os
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional
from urllib.parse import parse_qs, urlparse

# ── Wire H:\\mpc-brain into sys.path so we can import its packs ────────────

_HERE = os.path.dirname(os.path.abspath(__file__))
_BRAIN_ROOT = r"H:\mpc-brain"
if _BRAIN_ROOT not in sys.path:
    sys.path.insert(0, _BRAIN_ROOT)

import numpy as np  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use("Agg")  # the maze imports it; we never render

from mpc_engine_rfc001 import EventBus, Network  # noqa: E402
from mpc_kernel.rfc001.events import PhaseTransitionEvent  # noqa: E402
from mpc_packs.dynamical_gate import (  # noqa: E402
    DynamicalEngine,
    DynamicalGate,
    StreamingObservables,
)
from mpc_packs.metareasoner.pack import Metareasoner  # noqa: E402
from mpc_packs.persistence_substrate.pack import (  # noqa: E402
    Effector,
    PersistenceCluster,
)
from mpc_packs.physics_primitives import run_langevin  # noqa: E402
from mpc_packs.symbolic_forebrain.pack import SymbolicForebrain  # noqa: E402
from mpc_packs.z3_socket.pack import Z3SymbolicSocket  # noqa: E402

from experiments.maze.maze_rules import _build_maze_rules  # noqa: E402
from experiments.maze.maze_world import MazeWorld  # noqa: E402


# ── Defaults (matched to the Session-5 maze experiment) ────────────────────

DIM = 4
E_STAR_INIT = 8.0
MAX_ENGINES = 2
TAU_BASE = 200.0
USAGE_COEF = 1.0
OUTCOME_COEF = 0.3
WINDOW = 50
E_C = 0.5
E_S = 3.0
GOAL_STIFFNESS = 0.05
NEIGHBOUR_STIFFNESS = 0.4
PLAN_INTERVAL = 20

# Per-event pacing (events/sec sent to the client). Engine itself runs as
# fast as Python; this caps the on-wire rate so the browser can keep up.
DEFAULT_RATE_HZ = 100
DEFAULT_MAZE_SIZE = 7
DEFAULT_N_STEPS = 1500


# ── Worker: builds maze, runs DynamicalEngine, streams events ──────────────


class MazeRunner:
    """Owns one maze run; pushes JSON events to a thread-safe queue.

    Loop mode: on completion, immediately starts a new maze with a fresh
    seed. Stop request is honoured between steps.
    """

    def __init__(
        self,
        q: queue.Queue,
        maze_w: int,
        maze_h: int,
        n_steps: int,
        seed: int,
        loop: bool,
        rate_hz: int,
    ):
        self.q = q
        self.maze_w = max(3, int(maze_w))
        self.maze_h = max(3, int(maze_h))
        self.n_steps = max(50, int(n_steps))
        self.seed = int(seed)
        self.loop = bool(loop)
        self.rate_hz = max(10, int(rate_hz))
        self._stop = threading.Event()

    def stop(self) -> None:
        self._stop.set()

    def emit(self, event: dict) -> None:
        try:
            self.q.put_nowait(event)
        except queue.Full:
            pass  # drop if client is too slow

    def run(self) -> None:
        loop_iter = 0
        while not self._stop.is_set():
            try:
                self._run_once(loop_iter)
            except Exception as exc:  # pragma: no cover
                self.emit({"type": "error", "msg": f"{type(exc).__name__}: {exc}"})
                return
            loop_iter += 1
            if not self.loop:
                break
        self.emit({"type": "shutdown"})

    # ── Internal ────────────────────────────────────────────────────────────

    def _run_once(self, loop_iter: int) -> None:
        seed = self.seed + loop_iter
        np.random.seed(seed)

        maze = MazeWorld(self.maze_w, self.maze_h, seed=seed)
        astar_path = maze.astar()

        # Serialize openings as sorted lists for JS-friendly lookup.
        openings_list = []
        for op in maze._openings:
            pair = sorted([list(c) for c in op])
            openings_list.append(pair)

        self.emit({
            "type": "maze_init",
            "loop_iter": loop_iter,
            "seed": seed,
            "width": maze.width,
            "height": maze.height,
            "openings": openings_list,
            "start": list(maze.start),
            "goal": list(maze.goal),
            "astar_path": [list(c) for c in astar_path],
            "n_steps": self.n_steps,
            "dim": DIM,
            "rate_hz": self.rate_hz,
        })

        # Build the brain stack.
        bus = EventBus()
        network = Network(bus=bus)
        effector = Effector().attach(bus)
        mr = Metareasoner(window=WINDOW).attach(bus)
        socket = Z3SymbolicSocket(dim=DIM)
        cluster = PersistenceCluster(
            dim=DIM, E_star=E_STAR_INIT, max_engines=MAX_ENGINES, bus=bus,
            E_c=E_C, E_s=E_S,
            tau_base=TAU_BASE,
            usage_coefficient=USAGE_COEF,
            outcome_coefficient=OUTCOME_COEF,
        )
        cluster.cluster_id = "main"
        for eng in cluster.engines:
            eng.cluster_id = "main"

        # Upgrade engines to DynamicalEngine with their own gate + observables.
        center = maze.cell_to_position(
            (maze.width // 2, maze.height // 2), DIM,
        )
        U_bath = lambda v: 0.05 * np.sum((v - center) ** 2)
        bath = run_langevin(
            U_bath, center, 500, rng=np.random.default_rng(7 + seed),
        )
        V_obs = cluster.sub.energy

        new_engines = []
        for old in cluster.engines:
            gate = DynamicalGate(
                window=300, tau_floor=0.05, recompute_interval=50,
            )
            obs = StreamingObservables(
                V_A_fn=V_obs, window=300, bath_trajectory=bath,
            )
            new_eng = DynamicalEngine(
                substrate=old.sub, bus=old.bus,
                gate=gate, observables=obs, V_obs=V_obs, h_mag=0.05,
                async_release=True,
                E_star=old.E_star, dt=old.dt,
                barrier_strength=old.barrier_strength,
                cluster_id=old.cluster_id,
            )
            new_eng.v = old.v.copy()
            new_eng.attention_scarcity = old.attention_scarcity
            new_engines.append(new_eng)
        cluster.engines = new_engines

        network.clusters["main"] = cluster
        effector.register_cluster("main", lambda_avg=NEIGHBOUR_STIFFNESS)
        mr.register_cluster("main", e_star=E_STAR_INIT)

        start_pos = maze.cell_to_position(maze.start, DIM)
        for eng in cluster.engines:
            eng.v = start_pos.copy()
            eng.attention_scarcity = 0.05

        forebrain = SymbolicForebrain(
            network, mr, socket,
            plan_library=_build_maze_rules(
                maze,
                goal_stiffness=GOAL_STIFFNESS,
                neighbour_stiffness=NEIGHBOUR_STIFFNESS,
            ),
        )

        # Stream PhaseTransitionEvent emissions in real time.
        cur_step = {"v": 0}

        def on_pt(e):
            self.emit({
                "type": "phase_transition",
                "step": cur_step["v"],
                "from": e.from_phase.name,
                "to": e.to_phase.name,
                "energy": float(e.energy),
                "fdr_slope": (
                    float(e.fdr_slope) if e.fdr_slope is not None else None
                ),
            })

        bus.subscribe(PhaseTransitionEvent, on_pt)

        # Run loop.
        eng = cluster.engines[0]
        sleep_dt = 1.0 / self.rate_hz
        visited_cells: set = set()
        last_release_count = 0

        for step in range(self.n_steps):
            if self._stop.is_set():
                return
            cur_step["v"] = step
            cluster.step()
            cluster.sub.decay_step()
            mr.tick()

            v = eng.v
            cell = maze.position_to_cell(v)
            visited_cells.add(cell)

            self.emit({
                "type": "step",
                "step": step,
                "loop_iter": loop_iter,
                "position": [float(x) for x in v],
                "cell": list(cell),
                "phase": eng.phase.name,
                "energy": float(cluster.sub.energy(v)),
                "tau_estimate": (
                    float(eng.gate.tau_estimate)
                    if eng.gate.tau_estimate is not None else None
                ),
                "is_pinned": bool(eng.gate.is_pinned),
                "cached_fdr_slope": (
                    float(eng.cached_fdr_slope)
                    if eng.cached_fdr_slope is not None else None
                ),
                "release_count": int(eng.release_count),
                "n_handles": len(cluster._handles),
                "local_budget": float(cluster.local_budget),
                "n_effector_events": len(effector.effector_events("main")),
                "cells_visited": len(visited_cells),
            })

            if eng.release_count > last_release_count:
                last_release_count = eng.release_count
                self.emit({
                    "type": "fdr_release",
                    "step": step,
                    "slope": (
                        float(eng.cached_fdr_slope)
                        if eng.cached_fdr_slope is not None else None
                    ),
                })

            if step > 0 and step % PLAN_INTERVAL == 0:
                actions = forebrain.plan_step()
                for cid, action in actions.items():
                    if action.kind != "noop":
                        tag = (
                            action.payload.get("label")
                            or action.payload.get("new_budget")
                            or ""
                        )
                        self.emit({
                            "type": "plan_action",
                            "step": step,
                            "kind": action.kind,
                            "label": str(tag),
                            "n_handles": len(cluster._handles),
                        })

            time.sleep(sleep_dt)

        # Drain any pending background FDR worker.
        for e in cluster.engines:
            if hasattr(e, "wait_for_release"):
                e.wait_for_release()

        self.emit({
            "type": "complete",
            "loop_iter": loop_iter,
            "step": self.n_steps,
            "cells_visited": len(visited_cells),
            "reached_goal": maze.position_to_cell(eng.v) == maze.goal,
            "release_count": int(eng.release_count),
            "cached_fdr_slope": (
                float(eng.cached_fdr_slope)
                if eng.cached_fdr_slope is not None else None
            ),
        })


# ── HTTP server ────────────────────────────────────────────────────────────


class VizServer(ThreadingHTTPServer):
    """Holds the current MazeRunner reference. Single client at a time;
    reconnects (or /restart) tear down the previous worker."""

    runner: Optional[MazeRunner] = None
    worker_thread: Optional[threading.Thread] = None
    _runner_lock = threading.Lock()

    def stop_runner(self) -> None:
        with self._runner_lock:
            r = self.runner
            t = self.worker_thread
            self.runner = None
            self.worker_thread = None
        if r is not None:
            r.stop()
        if t is not None and t.is_alive():
            t.join(timeout=2.0)


class Handler(BaseHTTPRequestHandler):
    server: VizServer  # type: ignore

    def log_message(self, fmt, *args):  # noqa: D401
        # Quieter than the default; only print non-200 events.
        if "200 -" in (fmt % args):
            return
        sys.stderr.write(
            f"[{self.log_date_time_string()}] {fmt % args}\n"
        )

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            return self._serve_static("index.html", "text/html")
        if path.startswith("/static/"):
            name = path[len("/static/"):]
            if "/" in name or ".." in name:
                return self.send_error(404)
            ext = os.path.splitext(name)[1]
            ct = {
                ".html": "text/html", ".css": "text/css",
                ".js": "application/javascript",
            }.get(ext, "application/octet-stream")
            return self._serve_static(name, ct)
        if path == "/stream":
            return self._handle_sse()
        if path == "/restart":
            self.server.stop_runner()
            self.send_response(204)
            self.end_headers()
            return
        self.send_error(404)

    # ── Helpers ────────────────────────────────────────────────────────────

    def _serve_static(self, name: str, content_type: str):
        full = os.path.join(_HERE, "static", name)
        if not os.path.isfile(full):
            self.send_error(404)
            return
        with open(full, "rb") as f:
            data = f.read()
        self.send_response(200)
        self.send_header("Content-Type", content_type + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _handle_sse(self):
        qs = parse_qs(urlparse(self.path).query)

        def _q_int(name, default):
            try:
                return int(qs.get(name, [str(default)])[0])
            except ValueError:
                return default

        maze_w = _q_int("w", DEFAULT_MAZE_SIZE)
        maze_h = _q_int("h", DEFAULT_MAZE_SIZE)
        n_steps = _q_int("n", DEFAULT_N_STEPS)
        rate = _q_int("rate", DEFAULT_RATE_HZ)
        seed = _q_int("seed", 42)
        loop = qs.get("loop", ["1"])[0] not in ("0", "false", "False")

        # Replace any prior worker.
        self.server.stop_runner()

        q: queue.Queue = queue.Queue(maxsize=10000)
        runner = MazeRunner(q, maze_w, maze_h, n_steps, seed, loop, rate)
        self.server.runner = runner
        t = threading.Thread(target=runner.run, daemon=True)
        self.server.worker_thread = t
        t.start()

        # SSE response headers.
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()

        try:
            while not runner._stop.is_set():
                try:
                    event = q.get(timeout=2.0)
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
                    continue
                self.wfile.write(
                    ("data: " + json.dumps(event) + "\n\n").encode("utf-8")
                )
                self.wfile.flush()
                if event.get("type") == "shutdown":
                    break
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            runner.stop()


# ── Main ───────────────────────────────────────────────────────────────────


def main():
    host = os.environ.get("MPC_VIS_HOST", "127.0.0.1")
    port = int(os.environ.get("MPC_VIS_PORT", "18765"))
    try:
        server = VizServer((host, port), Handler)
    except PermissionError as exc:
        sys.stderr.write(
            f"Could not bind {host}:{port}: {exc}\n"
            "On Windows this often means the port falls inside Hyper-V's "
            "excluded range. Override with `set MPC_VIS_PORT=NNNN` and pick "
            "a port in 18000-18999 or 30000+.\n"
        )
        sys.exit(1)
    print(f"MPC Brain visualizer running at http://{host}:{port}")
    print("Open the URL in a browser. Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nstopping...")
        server.stop_runner()
        server.server_close()


if __name__ == "__main__":
    main()
