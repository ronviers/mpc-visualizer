// MPC Brain visualizer — frontend.
// SSE client, canvas maze renderer with smooth agent + trail, live charts.

'use strict';

// ── Constants ───────────────────────────────────────────────────────────────

const PHASE_COLORS = {
    C: '#7ee787',  // committed   — green
    S: '#f2cc60',  // suspended   — gold
    K: '#ff7b72',  // conflict    — red
    R: '#79c0ff',  // reset       — blue
};
const PHASE_NAMES = {
    C: 'committed',
    S: 'suspended',
    K: 'conflict',
    R: 'reset',
};

const HISTORY_LEN = 500;   // how many step samples to retain in the charts
const TRAIL_LEN = 80;      // how many recent positions to keep in the agent trail

// ── State ───────────────────────────────────────────────────────────────────

let maze = null;            // {width, height, openings(Set), walls, start, goal, astar_path}
let currentStep = null;     // most recent step event
let prevStep = null;        // previous step event (for interpolation)
let interpStartTime = 0;    // ms when currentStep was received
let visitedCells = new Set();
let trail = [];             // [{pos: [x,y], ts: ms}, ...]
let pulseUntil = 0;         // ms; agent ring pulse for FDR releases

let energyHistory = [];     // numbers (last HISTORY_LEN energies)
let tauHistory = [];        // numbers (last HISTORY_LEN tau estimates)

let evtSource = null;

// ── DOM refs ────────────────────────────────────────────────────────────────

const canvas        = document.getElementById('maze-canvas');
const statusDot     = document.getElementById('status-dot');
const statusText    = document.getElementById('status-text');
const loopIterEl    = document.getElementById('loop-iter');
const stepCounterEl = document.getElementById('step-counter');
const phaseLetter   = document.getElementById('phase-letter');
const phaseName     = document.getElementById('phase-name');
const tauValue      = document.getElementById('tau-value');
const pinnedValue   = document.getElementById('pinned-value');
const slopeValue    = document.getElementById('slope-value');
const releaseCount  = document.getElementById('release-count');
const cellsVisitedEl= document.getElementById('cells-visited');
const handleCount   = document.getElementById('handle-count');
const budgetValue   = document.getElementById('budget-value');
const commitCount   = document.getElementById('commit-count');
const actionList    = document.getElementById('action-list');

const sizeInput     = document.getElementById('size-input');
const stepsInput    = document.getElementById('steps-input');
const rateInput     = document.getElementById('rate-input');
const loopCheckbox  = document.getElementById('loop-checkbox');
const restartBtn    = document.getElementById('restart-btn');

// ── Charts ──────────────────────────────────────────────────────────────────

function chartOpts(logScale) {
    return {
        animation: false,
        responsive: true,
        maintainAspectRatio: false,
        plugins: { legend: {display: false}, tooltip: {enabled: false} },
        scales: {
            x: { display: false },
            y: {
                display: true,
                type: logScale ? 'logarithmic' : 'linear',
                grid: { color: 'rgba(125, 133, 144, 0.15)' },
                ticks: { color: '#7d8590', font: {size: 10}, maxTicksLimit: 4 },
            },
        },
    };
}

const energyChart = new Chart(
    document.getElementById('energy-chart').getContext('2d'),
    {
        type: 'line',
        data: {
            labels: [],
            datasets: [{
                data: [],
                borderColor: '#79c0ff',
                backgroundColor: 'rgba(121,192,255,0.18)',
                fill: true,
                tension: 0.25,
                pointRadius: 0,
                borderWidth: 1.5,
            }],
        },
        options: chartOpts(false),
    }
);

const tauChart = new Chart(
    document.getElementById('tau-chart').getContext('2d'),
    {
        type: 'line',
        data: {
            labels: [],
            datasets: [{
                data: [],
                borderColor: '#f2cc60',
                backgroundColor: 'rgba(242,204,96,0.18)',
                fill: true,
                tension: 0.25,
                pointRadius: 0,
                borderWidth: 1.5,
            }],
        },
        options: chartOpts(true),
    }
);

// ── SSE plumbing ────────────────────────────────────────────────────────────

function connect(params) {
    if (evtSource) evtSource.close();

    const qs = new URLSearchParams(params).toString();
    evtSource = new EventSource('/stream?' + qs);

    evtSource.onopen = () => {
        statusDot.classList.add('live');
        statusDot.classList.remove('error');
        statusText.textContent = 'streaming';
    };
    evtSource.onerror = () => {
        statusDot.classList.remove('live');
        statusDot.classList.add('error');
        statusText.textContent = 'disconnected';
    };
    evtSource.onmessage = (msg) => {
        let evt;
        try { evt = JSON.parse(msg.data); }
        catch { return; }
        handleEvent(evt);
    };
}

function handleEvent(evt) {
    switch (evt.type) {
        case 'maze_init':       onMazeInit(evt); break;
        case 'step':            onStep(evt); break;
        case 'phase_transition':onPhaseTransition(evt); break;
        case 'plan_action':     onPlanAction(evt); break;
        case 'fdr_release':     onFdrRelease(evt); break;
        case 'complete':        onComplete(evt); break;
        case 'error':           onError(evt); break;
    }
}

// ── Event handlers ──────────────────────────────────────────────────────────

function onMazeInit(evt) {
    // Convert openings from list-of-pairs to a Set keyed by sorted "c1,r1|c2,r2".
    const openingSet = new Set();
    for (const op of evt.openings) {
        const a = op[0].join(',');
        const b = op[1].join(',');
        openingSet.add(a < b ? a + '|' + b : b + '|' + a);
    }
    maze = {
        width: evt.width,
        height: evt.height,
        openings: openingSet,
        start: evt.start,
        goal: evt.goal,
        astar_path: evt.astar_path,
        n_steps: evt.n_steps,
    };

    visitedCells = new Set();
    trail = [];
    pulseUntil = 0;
    currentStep = null;
    prevStep = null;
    energyHistory = [];
    tauHistory = [];
    energyChart.data.labels = [];
    energyChart.data.datasets[0].data = [];
    energyChart.update('none');
    tauChart.data.labels = [];
    tauChart.data.datasets[0].data = [];
    tauChart.update('none');

    addAction({
        cls: '',
        text: `maze ${evt.width}×${evt.height} loaded · A* len ${evt.astar_path.length}`,
        step: 0,
    });
    loopIterEl.textContent = `loop ${evt.loop_iter}`;
    resizeCanvas();
}

function onStep(evt) {
    prevStep = currentStep;
    currentStep = evt;
    interpStartTime = performance.now();

    visitedCells.add(evt.cell.join(','));
    trail.push({ pos: evt.position.slice(), ts: performance.now() });
    if (trail.length > TRAIL_LEN) trail.shift();

    energyHistory.push(evt.energy);
    if (energyHistory.length > HISTORY_LEN) energyHistory.shift();
    energyChart.data.labels = energyHistory.map((_, i) => i);
    energyChart.data.datasets[0].data = energyHistory;
    energyChart.update('none');

    if (evt.tau_estimate !== null && evt.tau_estimate !== undefined) {
        tauHistory.push(Math.max(evt.tau_estimate, 1e-4));
        if (tauHistory.length > HISTORY_LEN) tauHistory.shift();
        tauChart.data.labels = tauHistory.map((_, i) => i);
        tauChart.data.datasets[0].data = tauHistory;
        tauChart.update('none');
    }

    // Sidebar panel.
    stepCounterEl.textContent = `step ${evt.step}`;
    const phase = (evt.phase || 'R')[0];
    phaseLetter.textContent = phase;
    phaseLetter.className = phase.toLowerCase();
    phaseName.textContent = PHASE_NAMES[phase] || phase;

    tauValue.textContent = (evt.tau_estimate !== null && evt.tau_estimate !== undefined)
        ? evt.tau_estimate.toFixed(4) : '—';
    pinnedValue.textContent = evt.is_pinned ? 'YES' : 'no';
    pinnedValue.style.color = evt.is_pinned ? 'var(--accent)' : 'var(--fg)';
    slopeValue.textContent = (evt.cached_fdr_slope !== null && evt.cached_fdr_slope !== undefined)
        ? evt.cached_fdr_slope.toFixed(3) : '—';
    releaseCount.textContent = evt.release_count;
    cellsVisitedEl.textContent = evt.cells_visited;
    handleCount.textContent = evt.n_handles;
    budgetValue.textContent = evt.local_budget.toFixed(2);
    commitCount.textContent = evt.n_effector_events;
}

function onPhaseTransition(evt) {
    const slope = (evt.fdr_slope !== null && evt.fdr_slope !== undefined)
        ? `  fdr=${evt.fdr_slope.toFixed(3)}` : '';
    addAction({
        cls: 'transition',
        text: `${evt.from} → ${evt.to}  E=${evt.energy.toFixed(3)}${slope}`,
        step: evt.step,
    });
}

function onPlanAction(evt) {
    const cls = evt.kind === 'add_proposition' ? 'add'
              : evt.kind === 'remove_proposition' ? 'remove' : '';
    addAction({
        cls,
        text: `${evt.kind} ${evt.label}`,
        step: evt.step,
    });
}

function onFdrRelease(evt) {
    addAction({
        cls: 'fdr',
        text: `FDR fired  slope=${evt.slope !== null ? evt.slope.toFixed(3) : '—'}`,
        step: evt.step,
    });
    pulseUntil = performance.now() + 800;
}

function onComplete(evt) {
    const reached = evt.reached_goal ? '✓ reached goal' : '✗ goal not reached';
    addAction({
        cls: '',
        text: `complete · ${evt.cells_visited} cells · ${reached}`,
        step: evt.step,
    });
}

function onError(evt) {
    addAction({ cls: 'remove', text: `ERROR: ${evt.msg}`, step: 0 });
    statusText.textContent = 'error';
    statusDot.classList.add('error');
    statusDot.classList.remove('live');
}

function addAction(a) {
    const li = document.createElement('li');
    li.className = a.cls;
    li.innerHTML = `<time>${a.step}</time>${a.text}`;
    actionList.insertBefore(li, actionList.firstChild);
    while (actionList.children.length > 80) {
        actionList.removeChild(actionList.lastChild);
    }
}

// ── Canvas rendering ────────────────────────────────────────────────────────

function resizeCanvas() {
    if (!maze) return;
    const parent = canvas.parentElement;
    const W = parent.clientWidth - 32;
    const H = parent.clientHeight - 32;
    const cellSize = Math.max(8, Math.floor(Math.min(W / maze.width, H / maze.height)));
    canvas.width = cellSize * maze.width;
    canvas.height = cellSize * maze.height;
    canvas.dataset.cellSize = cellSize;
}

window.addEventListener('resize', () => {
    resizeCanvas();
});

function isOpening(a, b) {
    if (!maze) return false;
    const ka = a.join(',');
    const kb = b.join(',');
    const key = ka < kb ? ka + '|' + kb : kb + '|' + ka;
    return maze.openings.has(key);
}

function posToCanvas(pos, cs) {
    // Maze cells span pos[0] in [0, width-1] and pos[1] in [0, height-1].
    // The substrate is dim-D but only the first two components matter for cell mapping.
    return [
        (pos[0] + 0.5) * cs,
        (pos[1] + 0.5) * cs,
    ];
}

function colorWithAlpha(hex, alpha) {
    const r = parseInt(hex.slice(1, 3), 16);
    const g = parseInt(hex.slice(3, 5), 16);
    const b = parseInt(hex.slice(5, 7), 16);
    return `rgba(${r},${g},${b},${alpha})`;
}

function lerp(a, b, t) {
    return a + (b - a) * t;
}

function interpolatedAgentPos(cs) {
    if (!currentStep) return null;
    if (!prevStep) return posToCanvas(currentStep.position, cs);

    // Interpolate over the inter-event interval (1 / rate_hz).
    const rateHz = (maze && maze.rate_hz) || 100;
    const dt = (performance.now() - interpStartTime) / 1000;
    const t = Math.min(1, dt * rateHz);

    const ix = lerp(prevStep.position[0], currentStep.position[0], t);
    const iy = lerp(prevStep.position[1], currentStep.position[1], t);
    return [
        (ix + 0.5) * cs,
        (iy + 0.5) * cs,
    ];
}

function draw() {
    requestAnimationFrame(draw);
    if (!maze || !canvas.dataset.cellSize) return;

    const cs = parseInt(canvas.dataset.cellSize, 10);
    const ctx = canvas.getContext('2d');

    // Background.
    ctx.fillStyle = '#0d1117';
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    // Cells (visited tinting).
    for (let r = 0; r < maze.height; r++) {
        for (let c = 0; c < maze.width; c++) {
            const visited = visitedCells.has(`${c},${r}`);
            ctx.fillStyle = visited ? '#1f3041' : '#161b22';
            ctx.fillRect(c * cs, r * cs, cs, cs);
        }
    }

    // A* path overlay.
    if (maze.astar_path && maze.astar_path.length > 1) {
        ctx.strokeStyle = 'rgba(121,192,255,0.18)';
        ctx.lineWidth = Math.max(2, cs * 0.18);
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.beginPath();
        for (let i = 0; i < maze.astar_path.length; i++) {
            const cell = maze.astar_path[i];
            const x = cell[0] * cs + cs / 2;
            const y = cell[1] * cs + cs / 2;
            if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
        }
        ctx.stroke();
    }

    // Walls.
    ctx.strokeStyle = '#f0f6fc';
    ctx.lineWidth = Math.max(1, cs * 0.06);
    ctx.lineCap = 'square';
    drawWalls(ctx, cs);

    // Start marker (small green square).
    const start = maze.start, goal = maze.goal;
    ctx.fillStyle = '#7ee787';
    ctx.fillRect(start[0] * cs + cs * 0.36, start[1] * cs + cs * 0.36, cs * 0.28, cs * 0.28);

    // Goal — pulsing ring.
    {
        const t = performance.now() / 1000;
        const pulse = 0.5 + 0.5 * Math.sin(t * 3);
        ctx.strokeStyle = `rgba(255,123,114,${0.45 + 0.45 * pulse})`;
        ctx.lineWidth = Math.max(2, cs * 0.08);
        ctx.beginPath();
        ctx.arc(goal[0] * cs + cs / 2, goal[1] * cs + cs / 2, cs * 0.32, 0, Math.PI * 2);
        ctx.stroke();
    }

    // Agent trail (motion-blur fade).
    if (currentStep) {
        const phase = (currentStep.phase || 'R')[0];
        const baseColor = PHASE_COLORS[phase] || '#79c0ff';
        const now = performance.now();
        for (let i = 0; i < trail.length - 1; i++) {
            const age = (now - trail[i].ts) / 1000;
            const alpha = Math.max(0, 0.55 - age * 0.7);
            if (alpha <= 0.02) continue;
            const [px, py] = posToCanvas(trail[i].pos, cs);
            const [nx, ny] = posToCanvas(trail[i + 1].pos, cs);
            ctx.strokeStyle = colorWithAlpha(baseColor, alpha);
            ctx.lineWidth = Math.max(1, cs * 0.08 * alpha);
            ctx.lineCap = 'round';
            ctx.beginPath();
            ctx.moveTo(px, py);
            ctx.lineTo(nx, ny);
            ctx.stroke();
        }

        // Agent itself (interpolated for smoothness).
        const agentPos = interpolatedAgentPos(cs);
        if (agentPos) {
            const [ax, ay] = agentPos;

            // Glow halo.
            const grad = ctx.createRadialGradient(ax, ay, 0, ax, ay, cs * 0.7);
            grad.addColorStop(0.0, colorWithAlpha(baseColor, 0.7));
            grad.addColorStop(0.5, colorWithAlpha(baseColor, 0.25));
            grad.addColorStop(1.0, colorWithAlpha(baseColor, 0));
            ctx.fillStyle = grad;
            ctx.beginPath();
            ctx.arc(ax, ay, cs * 0.7, 0, Math.PI * 2);
            ctx.fill();

            // Core.
            ctx.fillStyle = baseColor;
            ctx.beginPath();
            ctx.arc(ax, ay, cs * 0.18, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = '#0d1117';
            ctx.lineWidth = 1.5;
            ctx.stroke();

            // FDR pulse (expanding ring).
            if (now < pulseUntil) {
                const phase01 = (pulseUntil - now) / 800;
                ctx.strokeStyle = `rgba(121,192,255,${phase01})`;
                ctx.lineWidth = Math.max(2, cs * 0.1 * phase01);
                ctx.beginPath();
                ctx.arc(ax, ay, cs * (0.32 + (1 - phase01) * 1.1), 0, Math.PI * 2);
                ctx.stroke();
            }

            // Pinned indicator (dashed ring around agent).
            if (currentStep.is_pinned) {
                ctx.strokeStyle = '#79c0ff';
                ctx.lineWidth = 2;
                ctx.setLineDash([4, 3]);
                ctx.beginPath();
                ctx.arc(ax, ay, cs * 0.32, 0, Math.PI * 2);
                ctx.stroke();
                ctx.setLineDash([]);
            }
        }
    }
}

function drawWalls(ctx, cs) {
    // Outer border.
    ctx.beginPath();
    ctx.rect(0, 0, canvas.width, canvas.height);
    ctx.stroke();

    // Inner walls — for each cell, draw right and bottom edges if no opening.
    for (let r = 0; r < maze.height; r++) {
        for (let c = 0; c < maze.width; c++) {
            if (c + 1 < maze.width && !isOpening([c, r], [c + 1, r])) {
                ctx.beginPath();
                ctx.moveTo((c + 1) * cs, r * cs);
                ctx.lineTo((c + 1) * cs, (r + 1) * cs);
                ctx.stroke();
            }
            if (r + 1 < maze.height && !isOpening([c, r], [c, r + 1])) {
                ctx.beginPath();
                ctx.moveTo(c * cs, (r + 1) * cs);
                ctx.lineTo((c + 1) * cs, (r + 1) * cs);
                ctx.stroke();
            }
        }
    }
}

// ── Controls ────────────────────────────────────────────────────────────────

function startWithControls() {
    connect({
        w: sizeInput.value,
        h: sizeInput.value,
        n: stepsInput.value,
        rate: rateInput.value,
        loop: loopCheckbox.checked ? '1' : '0',
        seed: Math.floor(Math.random() * 1e6),
    });
}

restartBtn.addEventListener('click', startWithControls);

// ── Boot ────────────────────────────────────────────────────────────────────

requestAnimationFrame(draw);
startWithControls();
