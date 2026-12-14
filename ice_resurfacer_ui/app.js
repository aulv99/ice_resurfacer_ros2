// ==========================================
// UI VIEW SWITCHER & TOASTS
// ==========================================
function switchView(targetViewId, btnEl) {
    if (targetViewId !== 'view-sequence' && typeof stopTeleop === 'function') {
        stopTeleop();
    }
    document.querySelectorAll('.view-section').forEach(view => {
        view.style.display = 'none';
    });
    const target = document.getElementById(targetViewId);
    if (target) target.style.display = 'block';

    document.querySelectorAll('.nav-btn').forEach(btn => {
        btn.classList.remove('active');
    });
    if (btnEl) btnEl.classList.add('active');

    if (targetViewId === 'view-charts') {
        drawRinkOverlay();
        drawRobotOnRink();
    }
}

function showToast(message, type = 'info') {
    const container = document.getElementById('toast-container');
    if (!container) return;
    const toast = document.createElement('div');
    toast.className = `toast toast-${type}`;
    toast.innerText = message;
    container.appendChild(toast);
    setTimeout(() => {
        toast.style.opacity = '0';
        toast.style.transition = 'opacity 0.25s ease';
        setTimeout(() => toast.remove(), 260);
    }, 3200);
}

// ==========================================
// VELOCITY TREND CHART (DUAL-LINE, 4 Hz)
// ==========================================
const VEL_HISTORY_LEN = 160; // 40 seconds @ 4 Hz
const ctxVel = document.getElementById('velocityChart').getContext('2d');
const velocityChart = new Chart(ctxVel, {
    type: 'line',
    data: {
        labels: Array(VEL_HISTORY_LEN).fill(''),
        datasets: [
            {
                label: 'Todellinen (km/h)',
                data: Array(VEL_HISTORY_LEN).fill(0),
                borderColor: '#00E676',
                backgroundColor: 'rgba(0, 230, 118, 0.10)',
                fill: true,
                borderWidth: 2.5,
                tension: 0.2,
                pointRadius: 0
            },
            {
                label: 'Ohjaus (km/h)',
                data: Array(VEL_HISTORY_LEN).fill(0),
                borderColor: '#58a6ff',
                borderDash: [5, 4],
                fill: false,
                borderWidth: 2,
                tension: 0.1,
                pointRadius: 0
            }
        ]
    },
    options: {
        responsive: true,
        maintainAspectRatio: false,
        scales: {
            y: {
                min: -3,
                max: 11,
                title: { display: true, text: 'km/h', color: '#8a8f98' },
                grid: {
                    color: (ctx) => ctx.tick && ctx.tick.value === 0
                        ? 'rgba(255, 255, 255, 0.28)'
                        : 'rgba(255, 255, 255, 0.07)'
                },
                ticks: { color: '#8a8f98', stepSize: 2 }
            },
            x: { display: false }
        },
        plugins: { legend: { display: false } },
        animation: false
    }
});

// ==========================================
// GLOBAL TELEMETRY & STATE
// ==========================================
let latestCmdVelKmh = 0.0;
let latestOdomVelKmh = 0.0;
let latestOdomVx = 0.0;

let isMissionActive = false;
let secondsElapsed = 0;

let currentControlMode = 'MANUAL'; // Default safe mode
let currentOperationState = 'IDLE';
let lastActivePhase = 'IDLE';

let lidarSafetyStatus = 'CLEAR';
let visionSafetyStatus = 'CLEAR';

// Rink geometry constants (matches autonomy_seq.py & rink_map_2cm.yaml)
const RINK_HALF_LEN = 30.0;
const RINK_HALF_WID = 15.0;
const RINK_CORNER_R = 8.5;

let mapResolution = 0.1;
let mapOriginX = -30.0;
let mapOriginY = -15.0;
let mapWidth = 600;
let mapHeight = 300;

// Smooth map-frame robot pose (AMCL-anchored + 20 Hz EKF interpolation)
let latestOdomPose = null;
let mapToOdom = { tx: -34.5, ty: -10.25, dYaw: 0.0 };
let robotMapPose = { x: -34.5, y: -10.25, yaw: 0.0 };

// Subsystem heartbeats (ms timestamps)
let rosConnected = false;
const heartbeats = {
    ekf: 0,
    amcl: 0,
    lidar: 0,
    yolo: 0,
    cond: 0
};

function quatToYaw(q) {
    return Math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    );
}

function formatDuration(totalSec) {
    const mins = String(Math.floor(totalSec / 60)).padStart(2, '0');
    const secs = String(totalSec % 60).padStart(2, '0');
    return `${mins}:${secs}`;
}

function escapeHtml(str) {
    return String(str)
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;');
}

// ==========================================
// INDUSTRIAL ALARM MANAGER (ISA-18.2 STYLE)
// ==========================================
const alarmListData = [];
const activeAlarmsByKey = new Map();
let alarmFilterMode = 'ALL';
let nextAlarmId = 1;

function raiseStatefulAlarm(key, severity, description, source) {
    const existing = activeAlarmsByKey.get(key);
    if (existing && existing.active) {
        if (existing.desc !== description || existing.severity !== severity) {
            existing.desc = description;
            existing.severity = severity;
            existing.time = new Date().toLocaleTimeString('en-GB', { hour12: false });
            updateAlarmUI();
        }
        return;
    }

    const entry = {
        id: nextAlarmId++,
        key: key,
        time: new Date().toLocaleTimeString('en-GB', { hour12: false }),
        severity: severity, // 'CRIT' | 'WARN'
        desc: description,
        src: source,
        active: true,
        acked: false
    };
    activeAlarmsByKey.set(key, entry);
    alarmListData.unshift(entry);
    if (alarmListData.length > 80) {
        const removed = alarmListData.pop();
        if (removed && activeAlarmsByKey.get(removed.key) === removed) {
            activeAlarmsByKey.delete(removed.key);
        }
    }
    updateAlarmUI();
}

function clearStatefulAlarm(key) {
    const existing = activeAlarmsByKey.get(key);
    if (existing && existing.active) {
        existing.active = false;
        activeAlarmsByKey.delete(key);
        updateAlarmUI();
    }
}

function addTransientAlarm(severity, description, source) {
    // Anti-spam: skip duplicate if same description+source was logged within last 10s
    const nowMs = Date.now();
    const recent = alarmListData.find(
        a => a.src === source && a.desc === description && (nowMs - (a.createdMs || 0)) < 10000
    );
    if (recent) return;

    const entry = {
        id: nextAlarmId++,
        key: null,
        createdMs: nowMs,
        time: new Date().toLocaleTimeString('en-GB', { hour12: false }),
        severity: severity,
        desc: description,
        src: source,
        active: false,
        acked: false
    };
    alarmListData.unshift(entry);
    if (alarmListData.length > 80) alarmListData.pop();
    updateAlarmUI();
}

function acknowledgeAlarm(id) {
    const item = alarmListData.find(a => a.id === id);
    if (item) {
        item.acked = true;
        updateAlarmUI();
    }
}

function acknowledgeAllAlarms() {
    alarmListData.forEach(a => { a.acked = true; });
    updateAlarmUI();
}

function clearResolvedAlarms() {
    for (let i = alarmListData.length - 1; i >= 0; i--) {
        if (!alarmListData[i].active && alarmListData[i].acked) {
            alarmListData.splice(i, 1);
        }
    }
    updateAlarmUI();
}

function setAlarmFilter(mode, btnEl) {
    alarmFilterMode = mode;
    document.querySelectorAll('.filter-chip').forEach(b => b.classList.remove('active'));
    if (btnEl) btnEl.classList.add('active');
    updateAlarmUI();
}

function updateAlarmUI() {
    // Update navigation tab badge
    const badge = document.getElementById('alarm-badge');
    const unackedOrActive = alarmListData.filter(a => a.active || !a.acked);
    const hasCrit = unackedOrActive.some(a => a.severity === 'CRIT');
    if (badge) {
        if (unackedOrActive.length > 0) {
            badge.style.display = 'inline-flex';
            badge.innerText = unackedOrActive.length;
            badge.classList.toggle('badge-warn', !hasCrit);
        } else {
            badge.style.display = 'none';
        }
    }

    const listEl = document.getElementById('alarm-list');
    if (!listEl) return;

    const filtered = alarmListData.filter(a => {
        if (alarmFilterMode === 'ACTIVE') return a.active;
        if (alarmFilterMode === 'UNACK') return !a.acked;
        return true;
    });

    if (filtered.length === 0) {
        listEl.innerHTML = `<li class="alarm-empty">Ei näytettäviä hälytyksiä</li>`;
        return;
    }

    listEl.innerHTML = filtered.map(a => {
        const sevClass = a.severity === 'CRIT' ? 'sev-crit' : 'sev-warn';
        const stateClass = a.active ? 'is-active' : 'is-resolved';
        const statusBadge = a.active
            ? (a.severity === 'CRIT'
                ? '<span class="alarm-badge badge-active-crit">AKTIIVINEN</span>'
                : '<span class="alarm-badge badge-active-warn">AKTIIVINEN</span>')
            : '<span class="alarm-badge badge-cleared">POISTUNUT</span>';
        const sevLabel = a.severity === 'CRIT'
            ? '<span class="sev-pill-crit">KRIITTINEN</span>'
            : '<span class="sev-pill-warn">VAROITUS</span>';
        const ackCell = a.acked
            ? '<span class="ack-done">Kuitattu</span>'
            : `<button class="ack-btn" onclick="acknowledgeAlarm(${a.id})">Kuittaa</button>`;

        return `
            <li class="alarm-row ${sevClass} ${stateClass}">
                <span class="alarm-time">${a.time}</span>
                <span>${statusBadge}</span>
                <span>${sevLabel}</span>
                <span class="alarm-desc">${escapeHtml(a.desc)}</span>
                <span class="alarm-src" title="${escapeHtml(a.src)}">${escapeHtml(a.src)}</span>
                <span class="alarm-ack-cell">${ackCell}</span>
            </li>
        `;
    }).join('');
}

// ==========================================
// SAFETY PILLS, PHASE STEPPER & HEALTH CARDS
// ==========================================
function setDiagCard(cardId, valId, level, text) {
    const card = document.getElementById(cardId);
    const val = document.getElementById(valId);
    if (!card || !val) return;
    card.classList.remove('diag-ok', 'diag-warn', 'diag-err', 'diag-idle');
    card.classList.add(`diag-${level}`);
    val.innerText = text;
}

const LIDAR_STATUS_LABELS = {
    CLEAR: 'Ei esteitä',
    CAUTION: 'Este vaara-alueella',
    STOP: 'Välitön vaara'
};

const VISION_STATUS_LABELS = {
    CLEAR: 'Ei esteitä',
    CAUTION: 'Henkilö vaara-alueella',
    STOP: 'Välitön vaara'
};

function updateSafetyPills() {
    const applyPill = (pillId, valId, status, labels) => {
        const pill = document.getElementById(pillId);
        const val = document.getElementById(valId);
        if (!pill || !val) return;
        pill.classList.remove('status-clear', 'status-caution', 'status-stop');
        if (status === 'STOP') {
            pill.classList.add('status-stop');
            val.innerText = labels.STOP;
        } else if (status === 'CAUTION') {
            pill.classList.add('status-caution');
            val.innerText = labels.CAUTION;
        } else {
            pill.classList.add('status-clear');
            val.innerText = labels.CLEAR;
        }
    };

    applyPill('pill-lidar', 'pill-lidar-val', lidarSafetyStatus, LIDAR_STATUS_LABELS);
    applyPill('pill-yolo', 'pill-yolo-val', visionSafetyStatus, VISION_STATUS_LABELS);
}

const PHASE_ORDER = ['PHASE_1A', 'PHASE_2', 'PHASE_3A', 'PHASE_3B', 'PHASE_3C', 'PHASE_3D'];

function updatePhaseStepper(state) {
    const steps = document.querySelectorAll('#phase-stepper .phase-step');
    const activePhase = (state === 'PAUSED' || state === 'HALTED') ? lastActivePhase : state;
    const activeIdx = PHASE_ORDER.indexOf(activePhase);

    steps.forEach((el, idx) => {
        el.classList.remove('step-done', 'step-active', 'step-paused', 'step-halted');
        if (state === 'IDLE') return;
        if (idx < activeIdx) {
            el.classList.add('step-done');
        } else if (idx === activeIdx) {
            if (state === 'PAUSED') el.classList.add('step-paused');
            else if (state === 'HALTED') el.classList.add('step-halted');
            else el.classList.add('step-active');
        }
    });
}

function updateResourceBar(barId, txtId, pct, warnThresh, critThresh) {
    const clamped = Math.max(0, Math.min(100, pct));
    const bar = document.getElementById(barId);
    const txt = document.getElementById(txtId);
    if (bar) {
        bar.style.width = `${clamped.toFixed(0)}%`;
        bar.classList.toggle('fill-crit', clamped <= critThresh);
        bar.classList.toggle('fill-warn', clamped > critThresh && clamped <= warnThresh);
    }
    if (txt) {
        txt.innerText = `${clamped.toFixed(0)} %`;
    }
}

// ==========================================
// DIGITAL-TWIN HOCKEY RINK RENDERER
// ==========================================
const coverageMapCanvas = document.getElementById('coverageMapCanvas');
const ctxCoverage = coverageMapCanvas.getContext('2d');
const rinkOverlayCanvas = document.getElementById('rinkOverlayCanvas');
const ctxOverlay = rinkOverlayCanvas.getContext('2d');
const robotCanvas = document.getElementById('robotCanvas');
const ctxRobot = robotCanvas.getContext('2d');

function worldToCanvas(wx, wy, canvasW, canvasH) {
    const u = (wx - mapOriginX) / (mapWidth * mapResolution);
    const v = (wy - mapOriginY) / (mapHeight * mapResolution);
    return [u * canvasW, canvasH - v * canvasH];
}

function initBlankRinkCoverage() {
    const w = coverageMapCanvas.width;
    const h = coverageMapCanvas.height;
    const imgData = ctxCoverage.createImageData(w, h);
    const px = imgData.data;

    for (let gy = 0; gy < h; gy++) {
        const wy = mapOriginY + gy * mapResolution;
        const absY = Math.abs(wy);
        const flippedY = (h - 1) - gy;
        for (let gx = 0; gx < w; gx++) {
            const wx = mapOriginX + gx * mapResolution;
            const absX = Math.abs(wx);
            let inside = false;
            if (absX <= RINK_HALF_LEN && absY <= RINK_HALF_WID) {
                if (absX <= (RINK_HALF_LEN - RINK_CORNER_R) || absY <= (RINK_HALF_WID - RINK_CORNER_R)) {
                    inside = true;
                } else {
                    const d = Math.hypot(absX - (RINK_HALF_LEN - RINK_CORNER_R), absY - (RINK_HALF_WID - RINK_CORNER_R));
                    if (d <= RINK_CORNER_R) inside = true;
                }
            }
            const idx = (flippedY * w + gx) * 4;
            if (inside) {
                px[idx] = 220;
                px[idx + 1] = 230;
                px[idx + 2] = 239;
                px[idx + 3] = 255;
            } else {
                px[idx + 3] = 0;
            }
        }
    }
    ctxCoverage.putImageData(imgData, 0, 0);
}

function drawRinkOverlay() {
    const w = rinkOverlayCanvas.width;
    const h = rinkOverlayCanvas.height;
    const pxPerM = w / (mapWidth * mapResolution);
    const ctx = ctxOverlay;

    ctx.clearRect(0, 0, w, h);

    // Helper for rounded rink path
    const traceRinkPath = (insetPx = 0) => {
        const r = RINK_CORNER_R * pxPerM - insetPx;
        const x0 = insetPx;
        const y0 = insetPx;
        const rw = w - 2 * insetPx;
        const rh = h - 2 * insetPx;
        ctx.beginPath();
        ctx.moveTo(x0 + r, y0);
        ctx.lineTo(x0 + rw - r, y0);
        ctx.arcTo(x0 + rw, y0, x0 + rw, y0 + r, r);
        ctx.lineTo(x0 + rw, y0 + rh - r);
        ctx.arcTo(x0 + rw, y0 + rh, x0 + rw - r, y0 + rh, r);
        ctx.lineTo(x0 + r, y0 + rh);
        ctx.arcTo(x0, y0 + rh, x0, y0 + rh - r, r);
        ctx.lineTo(x0, y0 + r);
        ctx.arcTo(x0, y0, x0 + r, y0, r);
        ctx.closePath();
    };

    // Clip ice markings inside the rounded boards
    ctx.save();
    traceRinkPath(2);
    ctx.clip();

    // Red goal lines (x = +-26m)
    ctx.strokeStyle = 'rgba(202, 0, 40, 0.32)';
    ctx.lineWidth = 2.5;
    [-26.0, 26.0].forEach(gx => {
        const [cx] = worldToCanvas(gx, 0, w, h);
        ctx.beginPath();
        ctx.moveTo(cx, 0);
        ctx.lineTo(cx, h);
        ctx.stroke();
    });

    // Goal creases (semicircles facing center ice)
    ctx.fillStyle = 'rgba(56, 152, 236, 0.22)';
    ctx.strokeStyle = 'rgba(202, 0, 40, 0.42)';
    ctx.lineWidth = 2;
    const creaseR = 1.8 * pxPerM;
    {
        const [lx, ly] = worldToCanvas(-26.0, 0, w, h);
        ctx.beginPath();
        ctx.arc(lx, ly, creaseR, -Math.PI / 2, Math.PI / 2);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();

        const [rx, ry] = worldToCanvas(26.0, 0, w, h);
        ctx.beginPath();
        ctx.arc(rx, ry, creaseR, Math.PI / 2, -Math.PI / 2);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
    }

    // Blue lines (x = +-8.5m)
    ctx.strokeStyle = 'rgba(30, 100, 200, 0.36)';
    ctx.lineWidth = 5;
    [-8.5, 8.5].forEach(bx => {
        const [cx] = worldToCanvas(bx, 0, w, h);
        ctx.beginPath();
        ctx.moveTo(cx, 0);
        ctx.lineTo(cx, h);
        ctx.stroke();
    });

    // Center red line
    const [midX, midY] = worldToCanvas(0, 0, w, h);
    ctx.strokeStyle = 'rgba(202, 0, 40, 0.40)';
    ctx.lineWidth = 5;
    ctx.beginPath();
    ctx.moveTo(midX, 0);
    ctx.lineTo(midX, h);
    ctx.stroke();

    // Center faceoff circle (R = 4.5m)
    ctx.strokeStyle = 'rgba(30, 100, 200, 0.38)';
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(midX, midY, 4.5 * pxPerM, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = 'rgba(30, 100, 200, 0.55)';
    ctx.beginPath();
    ctx.arc(midX, midY, 0.35 * pxPerM, 0, Math.PI * 2);
    ctx.fill();

    // 4 End-zone faceoff circles (R = 4.5m)
    const circlePts = [[-20.0, 7.0], [-20.0, -7.0], [20.0, 7.0], [20.0, -7.0]];
    ctx.strokeStyle = 'rgba(202, 0, 40, 0.30)';
    ctx.fillStyle = 'rgba(202, 0, 40, 0.42)';
    ctx.lineWidth = 2;
    circlePts.forEach(([fx, fy]) => {
        const [cx, cy] = worldToCanvas(fx, fy, w, h);
        ctx.beginPath();
        ctx.arc(cx, cy, 4.5 * pxPerM, 0, Math.PI * 2);
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(cx, cy, 0.32 * pxPerM, 0, Math.PI * 2);
        ctx.fill();
    });

    ctx.restore();

    // Outer dasher boards rim
    traceRinkPath(2);
    ctx.strokeStyle = 'rgba(161, 185, 206, 0.85)';
    ctx.lineWidth = 4;
    ctx.stroke();

    // Highlight garage gate opening on west boards (x = -30, y in [-12.25, -8.27])
    const [gxTop, gyTop] = worldToCanvas(-30.0, -8.27, w, h);
    const [, gyBot] = worldToCanvas(-30.0, -12.25, w, h);
    ctx.strokeStyle = '#ffb300';
    ctx.lineWidth = 5;
    ctx.beginPath();
    ctx.moveTo(gxTop + 2, gyTop);
    ctx.lineTo(gxTop + 2, gyBot);
    ctx.stroke();
}

function drawRobotOnRink() {
    const w = robotCanvas.width;
    const h = robotCanvas.height;
    const pxPerM = w / (mapWidth * mapResolution);
    const ctx = ctxRobot;

    ctx.clearRect(0, 0, w, h);

    const { x, y, yaw } = robotMapPose;
    // Skip drawing if machine is far outside the rink (in snow pit / deep garage)
    if (x < mapOriginX - 4.0 || x > mapOriginX + mapWidth * mapResolution + 4.0) return;

    const [px, py] = worldToCanvas(x, y, w, h);

    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(-yaw);

    // Safety status halo when CAUTION or STOP is active
    const effWorst = (lidarSafetyStatus === 'STOP' || visionSafetyStatus === 'STOP')
        ? 'STOP'
        : ((lidarSafetyStatus === 'CAUTION' || visionSafetyStatus === 'CAUTION') ? 'CAUTION' : 'CLEAR');
    if (effWorst !== 'CLEAR') {
        ctx.fillStyle = effWorst === 'STOP' ? 'rgba(255, 23, 68, 0.28)' : 'rgba(255, 179, 0, 0.25)';
        ctx.beginPath();
        ctx.ellipse(0.5 * pxPerM, 0, 2.8 * pxPerM, 1.65 * pxPerM, 0, 0, Math.PI * 2);
        ctx.fill();
    }

    // Rear conditioner (x in [-1.47, -0.71], width 2.13m)
    const condW = 0.75 * pxPerM;
    const condH = 2.13 * pxPerM;
    ctx.fillStyle = '#1b365d';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.fillRect(-1.47 * pxPerM, -condH / 2, condW, condH);
    ctx.strokeRect(-1.47 * pxPerM, -condH / 2, condW, condH);

    // Main Zamboni body (x in [-0.71, +2.62], width 1.60m)
    const bodyL = 3.33 * pxPerM;
    const bodyW = 1.60 * pxPerM;
    ctx.fillStyle = '#f4f7fa';
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(-0.71 * pxPerM, -bodyW / 2, bodyL, bodyW, 4);
    ctx.fill();
    ctx.stroke();

    // Cab / front accent stripe & heading chevron
    ctx.fillStyle = '#2563eb';
    ctx.fillRect(-0.65 * pxPerM, -bodyW * 0.42, 0.85 * pxPerM, bodyW * 0.84);

    ctx.fillStyle = '#ff1744';
    ctx.beginPath();
    ctx.moveTo(2.45 * pxPerM, 0);
    ctx.lineTo(1.75 * pxPerM, 0.36 * pxPerM);
    ctx.lineTo(1.75 * pxPerM, -0.36 * pxPerM);
    ctx.closePath();
    ctx.fill();

    ctx.restore();
}

// ==========================================
// ROS 2 CONNECTION MANAGER
// ==========================================
const ros = new ROSLIB.Ros({
    url: 'ws://localhost:9090'
});

ros.on('connection', () => {
    rosConnected = true;
    console.log('Connected to rosbridge websocket server.');
    const navEl = document.getElementById('val-nav');
    if (navEl) {
        navEl.innerText = 'Yhdistetty';
        navEl.style.color = '#00E676';
    }
    setDiagCard('diag-ros', 'diag-ros-val', 'ok', 'Yhdistetty');
    clearStatefulAlarm('ros_disconnected');
});

ros.on('error', (error) => {
    rosConnected = false;
    console.log('Error connecting to websocket server:', error);
    const navEl = document.getElementById('val-nav');
    if (navEl) {
        navEl.innerText = 'Kommunikaatiovirhe';
        navEl.style.color = '#ff1744';
    }
    setDiagCard('diag-ros', 'diag-ros-val', 'err', 'Virhe');
    raiseStatefulAlarm('ros_disconnected', 'CRIT', 'Yhteys ROS Bridge -palvelimeen katkesi', 'rosbridge');
});

ros.on('close', () => {
    rosConnected = false;
    console.log('Connection to websocket server closed.');
    const navEl = document.getElementById('val-nav');
    if (navEl) {
        navEl.innerText = 'Ei yhteyttä';
        navEl.style.color = '#888';
    }
    setDiagCard('diag-ros', 'diag-ros-val', 'err', 'Ei yhteyttä');
    raiseStatefulAlarm('ros_disconnected', 'CRIT', 'ROS Bridge -yhteys suljettu', 'rosbridge');
});

// ==========================================
// CONTROL MODES & TELEOP (SEKVENSSI INTERLOCKS)
// ==========================================
const cmdVelPub = new ROSLIB.Topic({
    ros: ros,
    name: '/cmd_vel',
    messageType: 'geometry_msgs/Twist'
});

const TELEOP_PUBLISH_MS = 100; // 10 Hz continuous dead-man command while held
let teleopTimer = null;
let teleopActiveBtn = null;
let teleopCmd = { linear: 0.0, angular: 0.0 };
const teleopPressedKeys = new Set();

function sendCmdVel(linear, angular) {
    const twist = new ROSLIB.Message({
        linear: { x: linear, y: 0.0, z: 0.0 },
        angular: { x: 0.0, y: 0.0, z: angular }
    });
    cmdVelPub.publish(twist);
}

function publishTeleop(linear, angular) {
    if (currentControlMode === 'AUTO') {
        showToast('Manuaaliajo estetty: Järjestelmä on automaattitilassa.', 'warn');
        return;
    }
    sendCmdVel(linear, angular);
}

function startTeleop(linear, angular, btnEl = null) {
    if (currentControlMode !== 'MANUAL') {
        showToast('Manuaaliajo estetty: Järjestelmä on automaattitilassa.', 'warn');
        return;
    }
    if (teleopActiveBtn && teleopActiveBtn !== btnEl) {
        teleopActiveBtn.classList.remove('teleop-active');
    }
    teleopActiveBtn = btnEl;
    if (teleopActiveBtn) {
        teleopActiveBtn.classList.add('teleop-active');
    }

    teleopCmd = { linear, angular };
    sendCmdVel(linear, angular);

    if (linear === 0.0 && angular === 0.0) {
        if (teleopTimer !== null) {
            clearInterval(teleopTimer);
            teleopTimer = null;
        }
        return;
    }

    if (teleopTimer === null) {
        teleopTimer = setInterval(() => {
            if (currentControlMode !== 'MANUAL') {
                stopTeleop();
                return;
            }
            sendCmdVel(teleopCmd.linear, teleopCmd.angular);
        }, TELEOP_PUBLISH_MS);
    }
}

function stopTeleop(forcePublish = false) {
    const wasActive = teleopTimer !== null || teleopActiveBtn !== null || teleopPressedKeys.size > 0;
    if (teleopTimer !== null) {
        clearInterval(teleopTimer);
        teleopTimer = null;
    }
    if (teleopActiveBtn) {
        teleopActiveBtn.classList.remove('teleop-active');
        teleopActiveBtn = null;
    }
    teleopPressedKeys.clear();
    teleopCmd = { linear: 0.0, angular: 0.0 };
    if (wasActive || forcePublish) {
        sendCmdVel(0.0, 0.0);
    }
}

function isSequenceViewVisible() {
    const seqView = document.getElementById('view-sequence');
    return Boolean(seqView && seqView.style.display !== 'none');
}

function updateKeyboardTeleop() {
    if (currentControlMode !== 'MANUAL' || !isSequenceViewVisible()) {
        stopTeleop();
        return;
    }
    const fwd   = teleopPressedKeys.has('w') || teleopPressedKeys.has('arrowup');
    const rev   = teleopPressedKeys.has('s') || teleopPressedKeys.has('arrowdown');
    const left  = teleopPressedKeys.has('a') || teleopPressedKeys.has('arrowleft');
    const right = teleopPressedKeys.has('d') || teleopPressedKeys.has('arrowright');

    let lin = 0.0;
    let ang = 0.0;
    if (fwd && !rev) {
        lin = 1.0;
        if (left && !right) ang = 0.28;
        else if (right && !left) ang = -0.28;
    } else if (rev && !fwd) {
        lin = -0.7;
        if (left && !right) ang = -0.19;
        else if (right && !left) ang = 0.19;
    } else if (left && !right) {
        lin = 0.5;
        ang = 0.14;
    } else if (right && !left) {
        lin = 0.5;
        ang = -0.14;
    }

    if (lin === 0.0 && ang === 0.0) {
        stopTeleop(true);
    } else {
        startTeleop(lin, ang, null);
    }
}

function initTeleopControls() {
    const buttons = document.querySelectorAll('#teleop-grid .teleop-btn');
    buttons.forEach(btn => {
        const lin = parseFloat(btn.dataset.lin || '0');
        const ang = parseFloat(btn.dataset.ang || '0');
        const isStopBtn = (lin === 0.0 && ang === 0.0);

        btn.addEventListener('pointerdown', (e) => {
            if (btn.disabled) return;
            e.preventDefault();
            if (isStopBtn) {
                stopTeleop(true);
                return;
            }
            if (btn.setPointerCapture) {
                try { btn.setPointerCapture(e.pointerId); } catch (_) {}
            }
            startTeleop(lin, ang, btn);
        });

        const release = (e) => {
            if (teleopActiveBtn === btn) {
                if (btn.releasePointerCapture && e.pointerId !== undefined) {
                    try { btn.releasePointerCapture(e.pointerId); } catch (_) {}
                }
                stopTeleop(true);
            }
        };

        btn.addEventListener('pointerup', release);
        btn.addEventListener('pointercancel', release);
        btn.addEventListener('lostpointercapture', release);
        btn.addEventListener('contextmenu', (e) => e.preventDefault());
    });

    const teleopKeys = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);
    window.addEventListener('keydown', (e) => {
        if (currentControlMode !== 'MANUAL' || !isSequenceViewVisible()) return;
        const tag = (e.target && e.target.tagName) ? e.target.tagName.toLowerCase() : '';
        if (tag === 'input' || tag === 'textarea' || tag === 'select') return;

        const key = e.key.toLowerCase();
        if (key === ' ') {
            e.preventDefault();
            stopTeleop(true);
            return;
        }
        if (!teleopKeys.has(key)) return;
        e.preventDefault();
        if (!teleopPressedKeys.has(key)) {
            teleopPressedKeys.add(key);
            updateKeyboardTeleop();
        }
    });

    window.addEventListener('keyup', (e) => {
        const key = e.key.toLowerCase();
        if (teleopPressedKeys.delete(key)) {
            updateKeyboardTeleop();
        }
    });

    // Dead-man safety: always halt if browser loses focus or tab is hidden
    window.addEventListener('blur', () => stopTeleop());
    document.addEventListener('visibilitychange', () => {
        if (document.hidden) stopTeleop();
    });
}

function setControlMode(mode) {
    if (mode === 'MANUAL' && currentOperationState !== 'IDLE' && currentOperationState !== 'HALTED') {
        showToast('Pysäytä jäänajo vaihtaaksesi manuaalitilaan.', 'warn');
        return;
    }

    if (mode === 'AUTO') {
        stopTeleop();
    }

    currentControlMode = mode;

    const btnAuto = document.getElementById('btn-mode-auto');
    const btnManual = document.getElementById('btn-mode-manual');
    const btnStart = document.getElementById('btn-start');
    const teleopBtns = document.querySelectorAll('.teleop-btn');

    if (mode === 'AUTO') {
        btnAuto.classList.add('active-mode');
        btnManual.classList.remove('active-mode');
        btnStart.disabled = (currentOperationState !== 'IDLE');
        btnStart.style.backgroundColor = '#00E676';
        btnStart.style.color = '#111';
        teleopBtns.forEach(btn => { btn.disabled = true; });
    } else if (mode === 'MANUAL') {
        btnManual.classList.add('active-mode');
        btnAuto.classList.remove('active-mode');
        btnStart.disabled = true;
        btnStart.style.backgroundColor = '';
        btnStart.style.color = '';
        teleopBtns.forEach(btn => { btn.disabled = false; });
    }
}

// ==========================================
// ROS 2 OPERATION SERVICES
// ==========================================
const startService = new ROSLIB.Service({ ros, name: '/start_sequence', serviceType: 'std_srvs/srv/Trigger' });
const stopService  = new ROSLIB.Service({ ros, name: '/stop_sequence',  serviceType: 'std_srvs/srv/Trigger' });
const resetService = new ROSLIB.Service({ ros, name: '/reset_zamboni',  serviceType: 'std_srvs/srv/Trigger' });
const pauseService = new ROSLIB.Service({ ros, name: '/pause_sequence', serviceType: 'std_srvs/srv/Trigger' });
const resumeService = new ROSLIB.Service({ ros, name: '/resume_sequence', serviceType: 'std_srvs/srv/Trigger' });

function callOperationService(command) {
    const request = new ROSLIB.ServiceRequest({});

    if (command === 'START') {
        if (currentControlMode === 'MANUAL') {
            showToast('Aloitus estetty: Järjestelmä on manuaalitilassa.', 'warn');
            return;
        }
        startService.callService(request, (result) => {
            if (result.success) {
                document.getElementById('val-op').style.color = '#00E676';
                showToast('Jäänajo aloitettu.', 'success');
            } else {
                showToast('Aloitus estetty: ' + result.message, 'error');
            }
        });
    } else if (command === 'STOP') {
        stopService.callService(request, (result) => {
            if (result.success) {
                document.getElementById('val-op').style.color = '#ff1744';
                showToast('Hätäseis aktivoitu!', 'error');
            } else {
                showToast(result.message, 'warn');
            }
        });
    } else if (command === 'RESET') {
        resetService.callService(request, (result) => {
            if (result.success) {
                showToast('Järjestelmä nollattu ja valmiudessa.', 'success');
            } else {
                showToast('Nollaus estetty: ' + result.message, 'warn');
            }
        });
    } else if (command === 'PAUSE') {
        pauseService.callService(request, (result) => {
            if (result.success) {
                showToast('Jäänajo tauotettu.', 'warn');
            } else {
                showToast('Tauko estetty: ' + result.message, 'warn');
            }
        });
    } else if (command === 'RESUME') {
        resumeService.callService(request, (result) => {
            if (result.success) {
                document.getElementById('val-op').style.color = '#00E676';
                showToast('Jäänajo jatkuu.', 'success');
            } else {
                showToast('Jatkaminen estetty: ' + result.message, 'error');
            }
        });
    }
}

// ==========================================
// MISSION STATE LISTENER
// ==========================================
const stateListener = new ROSLIB.Topic({
    ros: ros,
    name: '/mission_state',
    messageType: 'std_msgs/String'
});

const stateDict = {
    'IDLE': 'Valmiudessa',
    'PHASE_1A': '1A: Ajetaan jäälle',
    'PHASE_2': '2: Jäänajo',
    'PHASE_3A': '3A: Ajetaan pois jäältä',
    'PHASE_3B': '3B: Lumentyhjäyspaikalle',
    'PHASE_3C': '3C: Peruutus lumikasalta',
    'PHASE_3D': '3D: Ajetaan talliin',
    'HALTED': 'Hätäseis',
    'PAUSED': 'Tauko'
};

stateListener.subscribe((message) => {
    const operationState = message.data;
    const prevState = currentOperationState;
    currentOperationState = operationState;

    if (PHASE_ORDER.includes(operationState)) {
        lastActivePhase = operationState;
    } else if (operationState === 'IDLE') {
        lastActivePhase = 'IDLE';
    }

    // Track mission timer cleanly
    if (operationState === 'PHASE_1A' && (prevState === 'IDLE' || prevState === 'HALTED')) {
        secondsElapsed = 0;
    }
    isMissionActive = PHASE_ORDER.includes(operationState);
    if (operationState === 'IDLE') {
        isMissionActive = false;
    }

    const stateText = stateDict[operationState] || operationState;
    const opEl = document.getElementById('val-op');
    if (opEl) {
        opEl.innerText = stateText;
        if (operationState === 'HALTED') opEl.style.color = '#ff1744';
        else if (operationState === 'PAUSED') opEl.style.color = '#ffb300';
        else if (isMissionActive) opEl.style.color = '#00E676';
        else opEl.style.color = '#d9d9d9';
    }
    const rinkPhase = document.getElementById('rink-phase-val');
    if (rinkPhase) rinkPhase.innerText = stateText;

    // Stateful alarms for HALTED & PAUSED
    if (operationState === 'HALTED') {
        raiseStatefulAlarm('estop_halted', 'CRIT', 'Hätäseis aktivoitu — kuittaa tallissa', 'Zamboni_AI');
    } else {
        clearStatefulAlarm('estop_halted');
    }

    if (operationState === 'PAUSED') {
        raiseStatefulAlarm('mission_paused', 'WARN', 'Sekvenssi tauotettu (odottaa jatkamista)', 'Zamboni_AI');
    } else {
        clearStatefulAlarm('mission_paused');
    }

    updatePhaseStepper(operationState);
    updateSafetyPills();

    // Sequence page interlock buttons
    const btnReset  = document.getElementById('btn-reset');
    const btnManual = document.getElementById('btn-mode-manual');
    const btnStart  = document.getElementById('btn-start');
    const btnPause  = document.getElementById('btn-pause');
    const btnResume = document.getElementById('btn-resume');

    if (btnReset) {
        if (operationState === 'HALTED') {
            btnReset.disabled = false;
            btnReset.style.backgroundColor = '#ffeb3b';
            btnReset.style.color = '#111';
        } else {
            btnReset.disabled = true;
            btnReset.style.backgroundColor = '';
            btnReset.style.color = '';
        }
    }

    if (btnManual) {
        if (operationState === 'IDLE' || operationState === 'HALTED') {
            btnManual.disabled = false;
            btnManual.title = '';
        } else {
            btnManual.disabled = true;
            btnManual.title = 'Pysäytä jäänajo vaihtaaksesi manuaalitilaan';
        }
    }

    if (btnStart) {
        btnStart.disabled = !(operationState === 'IDLE' && currentControlMode === 'AUTO');
    }

    if (btnPause && btnResume) {
        if (operationState === 'PAUSED') {
            btnPause.style.display = 'none';
            btnResume.style.display = 'inline-block';
            btnResume.disabled = false;
        } else {
            btnResume.style.display = 'none';
            btnPause.style.display = 'inline-block';
            if (operationState === 'IDLE' || operationState === 'HALTED') {
                btnPause.disabled = true;
                btnPause.style.backgroundColor = '';
                btnPause.style.color = '';
            } else {
                btnPause.disabled = false;
                btnPause.style.backgroundColor = '#ffb300';
                btnPause.style.color = '#111';
            }
        }
    }
});

// ==========================================
// VELOCITY, ODOMETRY & AMCL LISTENERS
// ==========================================
const velocityListener = new ROSLIB.Topic({
    ros: ros,
    name: '/cmd_vel',
    messageType: 'geometry_msgs/Twist'
});

velocityListener.subscribe((message) => {
    const currentVel = message.linear.x;
    const el = document.getElementById('val-lin-vel');
    if (el) el.innerText = `${currentVel.toFixed(2)} m/s`;
    latestCmdVelKmh = 3.6 * currentVel;
});

const odomListener = new ROSLIB.Topic({
    ros: ros,
    name: '/odometry/filtered',
    messageType: 'nav_msgs/Odometry'
});

odomListener.subscribe((message) => {
    heartbeats.ekf = Date.now();
    clearStatefulAlarm('ekf_timeout');

    const ox = message.pose.pose.position.x;
    const oy = message.pose.pose.position.y;
    const oyaw = quatToYaw(message.pose.pose.orientation);
    latestOdomPose = { x: ox, y: oy, yaw: oyaw };

    latestOdomVx = message.twist.twist.linear.x;
    latestOdomVelKmh = latestOdomVx * 3.6;

    const velEl = document.getElementById('val-fb-vel');
    if (velEl) velEl.innerText = `${latestOdomVelKmh.toFixed(1)} km/h`;

    // Transform smooth EKF pose into map frame via latest AMCL map->odom anchor
    const c = Math.cos(mapToOdom.dYaw);
    const s = Math.sin(mapToOdom.dYaw);
    robotMapPose.x = ox * c - oy * s + mapToOdom.tx;
    robotMapPose.y = ox * s + oy * c + mapToOdom.ty;
    robotMapPose.yaw = oyaw + mapToOdom.dYaw;

    drawRobotOnRink();
});

const amclListener = new ROSLIB.Topic({
    ros: ros,
    name: '/amcl_pose',
    messageType: 'geometry_msgs/PoseWithCovarianceStamped'
});

amclListener.subscribe((message) => {
    heartbeats.amcl = Date.now();
    const mx = message.pose.pose.position.x;
    const my = message.pose.pose.position.y;
    const myaw = quatToYaw(message.pose.pose.orientation);

    robotMapPose.x = mx;
    robotMapPose.y = my;
    robotMapPose.yaw = myaw;

    // Update rigid map->odom anchor so 20 Hz odom stays locked to AMCL
    if (latestOdomPose) {
        const dYaw = Math.atan2(
            Math.sin(myaw - latestOdomPose.yaw),
            Math.cos(myaw - latestOdomPose.yaw)
        );
        const c = Math.cos(dYaw);
        const s = Math.sin(dYaw);
        mapToOdom.dYaw = dYaw;
        mapToOdom.tx = mx - (latestOdomPose.x * c - latestOdomPose.y * s);
        mapToOdom.ty = my - (latestOdomPose.x * s + latestOdomPose.y * c);
    }

    drawRobotOnRink();
});

// ==========================================
// SAFETY LISTENERS (LiDAR & YOLO)
// ==========================================
const lidarSafetyListener = new ROSLIB.Topic({
    ros: ros,
    name: '/safety_status',
    messageType: 'std_msgs/String'
});

lidarSafetyListener.subscribe((message) => {
    heartbeats.lidar = Date.now();
    lidarSafetyStatus = message.data || 'CLEAR';
    updateSafetyPills();

    if (lidarSafetyStatus === 'STOP') {
        raiseStatefulAlarm('lidar_stop', 'CRIT', 'LiDAR: Välitön vaara — pysäytetty', 'obstacle_detection');
        clearStatefulAlarm('lidar_caution');
    } else if (lidarSafetyStatus === 'CAUTION') {
        clearStatefulAlarm('lidar_stop');
        raiseStatefulAlarm('lidar_caution', 'WARN', 'LiDAR: Este vaara-alueella — nopeutta laskettu', 'obstacle_detection');
    } else {
        clearStatefulAlarm('lidar_stop');
        clearStatefulAlarm('lidar_caution');
    }
});

const visionSafetyListener = new ROSLIB.Topic({
    ros: ros,
    name: '/vision_safety',
    messageType: 'std_msgs/String'
});

visionSafetyListener.subscribe((message) => {
    heartbeats.yolo = Date.now();
    visionSafetyStatus = message.data || 'CLEAR';
    updateSafetyPills();

    if (visionSafetyStatus === 'STOP') {
        raiseStatefulAlarm('vision_stop', 'CRIT', 'Konenäkö: Välitön vaara — henkilö liian lähellä', 'vision_node');
        clearStatefulAlarm('vision_caution');
    } else if (visionSafetyStatus === 'CAUTION') {
        clearStatefulAlarm('vision_stop');
        raiseStatefulAlarm('vision_caution', 'WARN', 'Konenäkö: Henkilö vaara-alueella', 'vision_node');
    } else {
        clearStatefulAlarm('vision_stop');
        clearStatefulAlarm('vision_caution');
    }
});

// ==========================================
// ICE COVERAGE MAP & PERCENTAGE
// ==========================================
const gridListener = new ROSLIB.Topic({
    ros: ros,
    name: '/ice_coverage_map',
    messageType: 'nav_msgs/OccupancyGrid'
});

gridListener.subscribe((message) => {
    const width = message.info.width;
    const height = message.info.height;
    const data = message.data;

    mapResolution = message.info.resolution;
    mapOriginX = message.info.origin.position.x;
    mapOriginY = message.info.origin.position.y;
    mapWidth = width;
    mapHeight = height;

    if (coverageMapCanvas.width !== width || coverageMapCanvas.height !== height) {
        coverageMapCanvas.width = width;
        coverageMapCanvas.height = height;
        drawRinkOverlay();
    }

    const imgData = ctxCoverage.createImageData(width, height);
    const pixelData = imgData.data;

    for (let i = 0; i < data.length; i++) {
        const gridValue = data[i];
        const x = i % width;
        const y = Math.floor(i / width);
        const flippedY = (height - 1) - y;
        const pixelIndex = (flippedY * width + x) * 4;

        if (gridValue === -1) {
            // Transparent outside rink so dark stage frame shows cleanly
            pixelData[pixelIndex + 3] = 0;
        } else if (gridValue === 0) {
            // Uncleaned frosted ice (#dce6ef)
            pixelData[pixelIndex] = 220;
            pixelData[pixelIndex + 1] = 230;
            pixelData[pixelIndex + 2] = 239;
            pixelData[pixelIndex + 3] = 255;
        } else {
            // Freshly resurfaced glacial blue (#56a8dc)
            pixelData[pixelIndex] = 86;
            pixelData[pixelIndex + 1] = 168;
            pixelData[pixelIndex + 2] = 220;
            pixelData[pixelIndex + 3] = 255;
        }
    }

    ctxCoverage.putImageData(imgData, 0, 0);
});

const coverageListener = new ROSLIB.Topic({
    ros: ros,
    name: '/ice_coverage_percent',
    messageType: 'std_msgs/Float32'
});

coverageListener.subscribe((message) => {
    const pct = Math.max(0, Math.min(100, message.data));
    const txt = `${pct.toFixed(1)} %`;
    const mainEl = document.getElementById('val-coverage');
    const rinkEl = document.getElementById('rink-coverage-val');
    const rinkBar = document.getElementById('rink-coverage-bar');
    if (mainEl) mainEl.innerText = txt;
    if (rinkEl) rinkEl.innerText = txt;
    if (rinkBar) rinkBar.style.width = `${pct.toFixed(1)}%`;
});

// ==========================================
// CONDITIONER, VALVE, AUGER, TANKS
// ==========================================
const conditionerListener = new ROSLIB.Topic({
    ros: ros,
    name: '/conditioner_controller/controller_state',
    messageType: 'control_msgs/JointTrajectoryControllerState'
});

conditionerListener.subscribe((message) => {
    heartbeats.cond = Date.now();
    const condPos = message.feedback && message.feedback.positions ? message.feedback.positions[0] : 0.0;
    const stateText = condPos > 0.12 ? 'Alhaalla' : 'Ylhäällä';
    const el = document.getElementById('val-cond');
    if (el) el.innerText = stateText;
});

const valveListener = new ROSLIB.Topic({
    ros: ros,
    name: '/water_valve_controller/commands',
    messageType: 'std_msgs/Float64MultiArray'
});

valveListener.subscribe((message) => {
    const valvePos = message.data[0] || 0;
    const el = document.getElementById('val-valve');
    if (el) el.innerText = `${(valvePos * 100).toFixed(0)} %`;
});

const augerListener = new ROSLIB.Topic({
    ros: ros,
    name: '/auger_velocity_controller/commands',
    messageType: 'std_msgs/Float64MultiArray'
});

augerListener.subscribe((message) => {
    const augerSpeed = message.data[0] || 0;
    const el = document.getElementById('val-auger');
    if (el) el.innerText = `${augerSpeed.toFixed(0)} rad/s`;
});

const tankListener = new ROSLIB.Topic({
    ros: ros,
    name: '/water_tank_level',
    messageType: 'std_msgs/Float64'
});

tankListener.subscribe((message) => {
    heartbeats.cond = Date.now();
    const pct = message.data;
    const el = document.getElementById('val-water');
    if (el) el.innerText = `${pct.toFixed(0)} %`;
    updateResourceBar('bar-water', 'bar-water-txt', pct, 50, 15);

    if (pct <= 15) {
        raiseStatefulAlarm('water_low', 'CRIT', `Vesisäiliö kriittisen alhainen (${pct.toFixed(0)} %)`, 'conditioner_manager');
    } else if (pct <= 50) {
        raiseStatefulAlarm('water_low', 'WARN', `Vesisäiliön taso alhainen (${pct.toFixed(0)} %)`, 'conditioner_manager');
    } else {
        clearStatefulAlarm('water_low');
    }
});

const fuelListener = new ROSLIB.Topic({
    ros: ros,
    name: '/fuel_tank_level',
    messageType: 'std_msgs/Float64'
});

fuelListener.subscribe((message) => {
    const pct = message.data;
    const el = document.getElementById('val-fuel');
    if (el) el.innerText = `${pct.toFixed(0)} %`;
    updateResourceBar('bar-fuel', 'bar-fuel-txt', pct, 25, 15);

    if (pct <= 15) {
        raiseStatefulAlarm('fuel_low', 'CRIT', `Polttoaine vähissä (${pct.toFixed(0)} %) — tankkaa ajoneuvo`, 'conditioner_manager');
    } else {
        clearStatefulAlarm('fuel_low');
    }
});

// ==========================================
// FILTERED DIAGNOSTICS & ROSOUT LISTENERS
// ==========================================
const diagnosticListener = new ROSLIB.Topic({
    ros: ros,
    name: '/diagnostics',
    messageType: 'diagnostic_msgs/DiagnosticArray'
});

diagnosticListener.subscribe((message) => {
    message.status.forEach((status) => {
        if (status.level <= 0) return;
        const msg = status.message || '';
        // Filter out noisy EKF startup / sim-clock jitter messages
        if (msg.includes('No events recorded') || msg.includes('High execution jitter')) {
            return;
        }
        const sev = status.level >= 2 ? 'CRIT' : 'WARN';
        addTransientAlarm(sev, msg, status.name || 'diagnostics');
    });
});

const rosoutListener = new ROSLIB.Topic({
    ros: ros,
    name: '/rosout',
    messageType: 'rcl_interfaces/Log'
});

const systemList = document.getElementById('system-list');
const CONSOLE_NODES = ['Zamboni_AI', 'conditioner_manager', 'obstacle_detection', 'vision_node', 'yolo_vision'];
const ALARM_LOG_NODES = [
    'Zamboni_AI', 'conditioner_manager', 'obstacle_detection',
    'vision_node', 'yolo_vision', 'planner_server', 'controller_server', 'bt_navigator'
];

rosoutListener.subscribe((message) => {
    if (message.level < 20) return;

    // Route WARN/ERROR from key autonomy/Nav2 nodes to the Alarms table
    if (message.level >= 30 && ALARM_LOG_NODES.includes(message.name)) {
        const msg = message.msg || '';
        if (!msg.includes('missed its desired rate')) {
            const sev = message.level >= 40 ? 'CRIT' : 'WARN';
            addTransientAlarm(sev, msg, message.name);
        }
    }

    if (!CONSOLE_NODES.includes(message.name)) return;

    let colorClass = 'log-info';
    if (message.level === 30) colorClass = 'log-warn';
    else if (message.level >= 40) colorClass = 'log-error';

    const timeStr = new Date().toLocaleTimeString('en-GB', { hour12: false });
    const logItem = document.createElement('li');
    logItem.className = colorClass;
    logItem.innerHTML = `<span class="log-time">${timeStr}</span><span class="log-node">[${escapeHtml(message.name)}]</span>${escapeHtml(message.msg)}`;

    systemList.prepend(logItem);
    // Fix: remove OLDEST entry (lastChild), not newest (firstChild)
    while (systemList.children.length > 100) {
        systemList.removeChild(systemList.lastChild);
    }
});

// ==========================================
// PERIODIC LOOPS (4 Hz VELOCITY TREND + 1 Hz CLOCK & WATCHDOGS)
// ==========================================
setInterval(() => {
    const actualArr = velocityChart.data.datasets[0].data;
    const cmdArr = velocityChart.data.datasets[1].data;

    actualArr.push(Number(latestOdomVelKmh.toFixed(2)));
    cmdArr.push(Number(latestCmdVelKmh.toFixed(2)));

    if (actualArr.length > VEL_HISTORY_LEN) actualArr.shift();
    if (cmdArr.length > VEL_HISTORY_LEN) cmdArr.shift();

    velocityChart.update('none');
}, 250);

setInterval(() => {
    // 1. System clock
    const now = new Date();
    const dateStr = now.toLocaleDateString('en-GB');
    const timeStr = now.toLocaleTimeString('en-GB', { hour12: false });
    const clockEl = document.getElementById('system-clock');
    if (clockEl) clockEl.innerText = `${dateStr} ${timeStr}`;

    // 2. Mission elapsed timer
    if (isMissionActive) {
        secondsElapsed++;
    }
    const durStr = formatDuration(secondsElapsed);
    const tMain = document.getElementById('val-time');
    const tOver = document.getElementById('overview-timer');
    const tRink = document.getElementById('rink-timer-val');
    if (tMain) tMain.innerText = durStr;
    if (tOver) tOver.innerText = durStr;
    if (tRink) tRink.innerText = durStr;

    // 3. Subsystem watchdog diagnostics
    const nowMs = Date.now();
    const evalHeartbeat = (hbMs, cardId, valId, timeoutMs, okText = 'OK') => {
        if (!rosConnected) {
            setDiagCard(cardId, valId, 'idle', 'Ei yhteyttä');
            return false;
        }
        if (hbMs === 0) {
            setDiagCard(cardId, valId, 'idle', 'Odottaa');
            return false;
        }
        const age = nowMs - hbMs;
        if (age > timeoutMs) {
            setDiagCard(cardId, valId, 'err', `Aikakatkaisu (${Math.floor(age / 1000)}s)`);
            return false;
        }
        setDiagCard(cardId, valId, 'ok', okText);
        return true;
    };

    const ekfOk = evalHeartbeat(heartbeats.ekf, 'diag-ekf', 'diag-ekf-val', 3000, 'OK');
    if (rosConnected && heartbeats.ekf > 0 && !ekfOk) {
        raiseStatefulAlarm('ekf_timeout', 'CRIT', 'EKF-odometria aikakatkaistu (> 3 s)', 'ekf_filter_node');
    }

    // AMCL publishes mainly on motion, so allow a longer idle window
    if (!rosConnected) {
        setDiagCard('diag-amcl', 'diag-amcl-val', 'idle', 'Ei yhteyttä');
    } else if (heartbeats.amcl === 0) {
        setDiagCard('diag-amcl', 'diag-amcl-val', 'idle', 'Odottaa');
    } else {
        setDiagCard('diag-amcl', 'diag-amcl-val', 'ok', 'Lukittu');
    }

    // LiDAR & Konenäkö publish on state changes, so show live status once connected
    if (!rosConnected) {
        setDiagCard('diag-lidar', 'diag-lidar-val', 'idle', 'Ei yhteyttä');
        setDiagCard('diag-yolo', 'diag-yolo-val', 'idle', 'Ei yhteyttä');
    } else {
        const lidarLvl = lidarSafetyStatus === 'STOP' ? 'err' : (lidarSafetyStatus === 'CAUTION' ? 'warn' : 'ok');
        const lidarTxt = LIDAR_STATUS_LABELS[lidarSafetyStatus] || LIDAR_STATUS_LABELS.CLEAR;
        setDiagCard('diag-lidar', 'diag-lidar-val', lidarLvl, lidarTxt);

        const yoloLvl = visionSafetyStatus === 'STOP' ? 'err' : (visionSafetyStatus === 'CAUTION' ? 'warn' : 'ok');
        const yoloTxt = VISION_STATUS_LABELS[visionSafetyStatus] || VISION_STATUS_LABELS.CLEAR;
        setDiagCard('diag-yolo', 'diag-yolo-val', yoloLvl, yoloTxt);
    }

    evalHeartbeat(heartbeats.cond, 'diag-cond', 'diag-cond-val', 4000, 'OK');
}, 1000);

// ==========================================
// BOOT INITIALIZATION
// ==========================================
window.onload = () => {
    initTeleopControls();
    setControlMode('MANUAL');
    initBlankRinkCoverage();
    drawRinkOverlay();
    drawRobotOnRink();
    updateSafetyPills();
    updateAlarmUI();
};
