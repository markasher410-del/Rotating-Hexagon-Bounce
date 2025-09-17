const canvas = document.getElementById('canvas');
const ctx = canvas.getContext('2d');

// ---------- Geometry & helpers ----------
function vec(x, y) { return { x, y }; }
function add(a, b) { return { x: a.x + b.x, y: a.y + b.y }; }
function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y }; }
function mul(a, s) { return { x: a.x * s, y: a.y * s }; }
function dot(a, b) { return a.x * b.x + a.y * b.y; }
function len(a) { return Math.hypot(a.x, a.y); }
function norm(a) { const l = len(a) || 1; return { x: a.x / l, y: a.y / l }; }
function perp(a) { return { x: -a.y, y: a.x }; }
function rotate(p, ang) { const c = Math.cos(ang), s = Math.sin(ang); return { x: p.x * c - p.y * s, y: p.x * s + p.y * c }; }

function clamp(x, a, b) { return Math.max(a, Math.min(b, x)); }

function closestPointOnSegment(p, a, b) {
  const ab = sub(b, a);
  const t = clamp(dot(sub(p, a), ab) / (dot(ab, ab) || 1), 0, 1);
  return add(a, mul(ab, t));
}

function makeHexVertices(radius) {
  const verts = [];
  for (let i = 0; i < 6; i++) {
    const ang = i * Math.PI / 3;
    verts.push(vec(Math.cos(ang) * radius, Math.sin(ang) * radius));
  }
  return verts;
}

// Simple jet colormap: t in [0,1] -> rgb string
function jetColor(t) {
  t = clamp(t, 0, 1);
  const r = clamp(1.5 - Math.abs(4 * t - 3), 0, 1);
  const g = clamp(1.5 - Math.abs(4 * t - 2), 0, 1);
  const b = clamp(1.5 - Math.abs(4 * t - 1), 0, 1);
  const R = Math.round(r * 255);
  const G = Math.round(g * 255);
  const B = Math.round(b * 255);
  return `rgb(${R}, ${G}, ${B})`;
}

// ---------- Simulation state ----------
const state = {
  hexRadius: 0,
  theta: 0,
  omega: 0.6, // rad/s
  omegaMax: 3, // for UI and color map
  gravity: 1800, // px/s^2
  restitution: 0.83,
  friction: 0.14, // wall-ball friction
  airDrag: 0.0006,
  // FX settings
  fxMode: 0, // 0:none, 1:neon, 2:flow
  fxIntensity: 0.75,
  fxTime: 0,
};

let baseHex = makeHexVertices(100);

function makeBall({ r, p, v, m, tint }) {
  return { r, p, v, m, tint };
}

// balls: A is bluish, B is yellow
const balls = [
  makeBall({ r: 14, p: vec(0, -120), v: vec(120, -180), m: 1.5, tint: 'blue' }),
  makeBall({ r: 16, p: vec(60, -80), v: vec(-40, -60), m: 1.5, tint: 'yellow' }),
];

function wallVelocityAtPoint(point) {
  return { x: -state.omega * point.y, y: state.omega * point.x };
}

// ---------- Integration & collisions ----------
function integrate(ball, dt) {
  ball.v.y += state.gravity * dt;
  const damp = Math.max(0, 1 - state.airDrag * Math.max(0.016, dt));
  ball.v.x *= damp;
  ball.v.y *= damp;
  ball.p.x += ball.v.x * dt;
  ball.p.y += ball.v.y * dt;
}

function resolveWallCollision(ball, rotHex) {
  // Gauss-Seidel style: fix the most violating half-plane a few times
  for (let iter = 0; iter < 4; iter++) {
    let best = null; // {pen, n, a, b, s}
    for (let i = 0; i < 6; i++) {
      const a = rotHex[i];
      const b = rotHex[(i + 1) % 6];
      const ab = sub(b, a);
      let n = norm(perp(ab)); // one of the two normals
      // Ensure n points inward by checking polygon center (0,0)
      const mid = mul(add(a, b), 0.5);
      if (dot(n, sub(vec(0, 0), mid)) < 0) n = mul(n, -1);
      const s = dot(sub(ball.p, a), n); // signed distance to the line (positive inside)
      const pen = ball.r - s; // violation of the half-plane if > 0
      if (pen > (best?.pen || 0)) best = { pen, n, a, b, s };
    }
    if (!best || best.pen <= 0) break; // all constraints satisfied

    // Contact point: foot on the line, clamped to segment
    const ab = sub(best.b, best.a);
    let q = sub(ball.p, mul(best.n, best.s)); // foot on infinite line
    const t = clamp(dot(sub(q, best.a), ab) / (dot(ab, ab) || 1), 0, 1);
    q = add(best.a, mul(ab, t));

    // Positional correction to re-enter interior
    ball.p = add(ball.p, mul(best.n, best.pen + 0.5));

    // Velocity response relative to moving wall
    const vWall = wallVelocityAtPoint(q);
    const vRel = sub(ball.v, vWall);
    const vn = dot(vRel, best.n);
    if (vn < 0) {
      const tdir = perp(best.n);
      const vt = dot(vRel, tdir);
      const vnNew = -state.restitution * vn;
      const mu = state.friction;
      const frictionScale = Math.max(0, 1 - mu * (1 + state.restitution) * Math.abs(vn) / (Math.abs(vt) + 1e-6));
      const vRelNew = add(mul(best.n, vnNew), mul(tdir, vt * frictionScale));
      ball.v = add(vRelNew, vWall);
    }
  }
}

function resolveBallBall(b1, b2) {
  const d = sub(b2.p, b1.p);
  const dist = len(d) || 1e-9;
  const minDist = b1.r + b2.r;
  if (dist >= minDist) return; // no overlap

  // Push them apart proportionally to masses
  const n = mul(d, 1 / dist);
  const penetration = minDist - dist;
  const inv1 = 1 / (b1.m || 1);
  const inv2 = 1 / (b2.m || 1);
  const invSum = inv1 + inv2;
  const corr = mul(n, penetration / (invSum || 1));
  b1.p = add(b1.p, mul(corr, -inv1));
  b2.p = add(b2.p, mul(corr, inv2));

  // Relative normal velocity
  const relv = sub(b2.v, b1.v);
  const vn = dot(relv, n);
  if (vn >= 0) return; // separating

  // 1D restitution along n
  const e = state.restitution;
  let j = -(1 + e) * vn / (invSum || 1);
  const impulse = mul(n, j);
  b1.v = sub(b1.v, mul(impulse, inv1));
  b2.v = add(b2.v, mul(impulse, inv2));
}

// ---------- Rendering ----------
function draw(rotHex) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.save();
  const w = canvas.width / (window.devicePixelRatio || 1);
  const h = canvas.height / (window.devicePixelRatio || 1);
  ctx.translate(w / 2, h / 2);

  // Draw hexagon with FX
  drawHexagonFX(rotHex);

  // Balls with simple shading
  for (const b of balls) {
    const grad = ctx.createRadialGradient(b.p.x - b.r * 0.25, b.p.y - b.r * 0.25, b.r * 0.2, b.p.x, b.p.y, b.r);
    if (b.tint === 'yellow') {
      grad.addColorStop(0, '#fff8cc');
      grad.addColorStop(1, '#ffd24d');
    } else {
      grad.addColorStop(0, '#ffffff');
      grad.addColorStop(1, '#88c9ff');
    }
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.arc(b.p.x, b.p.y, b.r, 0, Math.PI * 2);
    ctx.fill();
  }

  ctx.restore();
}

function pathHex(rotHex) {
  ctx.beginPath();
  ctx.moveTo(rotHex[0].x, rotHex[0].y);
  for (let i = 1; i < 6; i++) ctx.lineTo(rotHex[i].x, rotHex[i].y);
  ctx.closePath();
}

function drawHexagonFX(rotHex) {
  const speed01 = Math.min(1, Math.abs(state.omega) / state.omegaMax);
  const base = jetColor(speed01);

  // Crisp base stroke
  ctx.lineWidth = 6;
  ctx.strokeStyle = base;
  pathHex(rotHex);
  ctx.stroke();

  if (state.fxMode === 1) drawFXNeon(rotHex, base, speed01);
  else if (state.fxMode === 2) drawFXFlow(rotHex, base, speed01);
}

function drawFXNeon(rotHex, base, speed01) {
  const intensity = state.fxIntensity;
  ctx.save();
  ctx.globalCompositeOperation = 'lighter';
  const blur = 8 + 60 * speed01 * intensity;
  ctx.shadowColor = base;
  ctx.shadowBlur = blur;
  const layers = 2 + Math.round(3 * intensity);
  for (let k = 0; k < layers; k++) {
    ctx.lineWidth = 6 + k * (2 + 2 * intensity);
    pathHex(rotHex);
    ctx.strokeStyle = base;
    ctx.stroke();
  }
  ctx.restore();

  // Electric sparks
  const count = Math.floor((8 + 40 * intensity) * (0.5 + 1.5 * speed01));
  const jitter = 0.5 + 2.2 * speed01 * intensity;
  for (let s = 0; s < count; s++) {
    const i = (Math.random() * 6) | 0;
    const a = rotHex[i];
    const b = rotHex[(i + 1) % 6];
    const ab = sub(b, a);
    const n = norm(perp(ab));
    const t = Math.random();
    const p = add(a, mul(ab, t));
    const offset = (Math.random() * 2 - 1) * jitter;
    const q = add(p, mul(n, offset));
    const r = 0.8 + Math.random() * (2.5 * speed01 * (0.6 + intensity));

    ctx.save();
    ctx.globalCompositeOperation = 'lighter';
    ctx.fillStyle = 'rgba(255,255,255,' + (0.25 + 0.45 * speed01 * intensity).toFixed(2) + ')';
    ctx.shadowColor = base;
    ctx.shadowBlur = 6 + 16 * speed01 * intensity;
    ctx.beginPath();
    ctx.arc(q.x, q.y, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();
  }
}

function drawFXFlow(rotHex, base, speed01) {
  const intensity = state.fxIntensity;

  // Outer soft color glow
  ctx.save();
  ctx.globalCompositeOperation = 'lighter';
  ctx.shadowColor = base;
  ctx.shadowBlur = 10 + 30 * intensity * (0.3 + speed01);
  ctx.lineWidth = 8 + 6 * intensity;
  pathHex(rotHex);
  ctx.strokeStyle = base;
  ctx.stroke();
  ctx.restore();

  // Moving bright band (dashed stroke with animated offset)
  ctx.save();
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  const dash = 16 + 40 * intensity; // dash length
  const gap = 10 + 24 * (1 - intensity);
  ctx.setLineDash([dash, gap]);
  const dir = Math.sign(state.omega) || 1;
  const speedPx = 120 + 420 * speed01; // visual speed
  const offset = (state.fxTime * dir * speedPx) % (dash + gap);
  ctx.lineDashOffset = -offset;
  ctx.globalCompositeOperation = 'lighter';
  ctx.lineWidth = 6 + 6 * intensity;
  ctx.shadowColor = 'white';
  ctx.shadowBlur = 6 + 22 * intensity;
  pathHex(rotHex);
  ctx.strokeStyle = 'rgba(255,255,255,' + (0.45 + 0.35 * speed01).toFixed(2) + ')';
  ctx.stroke();
  ctx.restore();

  // Cleanup dash state
  ctx.setLineDash([]);
  ctx.lineDashOffset = 0;
}

// ---------- Layout & UI ----------
function resize() {
  const size = Math.min(window.innerWidth, window.innerHeight) * 0.9;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  canvas.style.width = `${Math.min(size, 800)}px`;
  canvas.style.height = `${Math.min(size, 800)}px`;
  canvas.width = Math.min(size, 800) * dpr;
  canvas.height = Math.min(size, 800) * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  updateGeometry();
}

function updateGeometry() {
  const rect = canvas.getBoundingClientRect();
  const radius = Math.min(rect.width, rect.height) * 0.35;
  baseHex = makeHexVertices(radius);
  state.hexRadius = radius;

  // Keep balls inside after resize or size change
  for (const b of balls) {
    const rLen = len(b.p);
    const maxLen = Math.max(0, state.hexRadius - b.r - 2);
    if (rLen > maxLen) b.p = mul(b.p, maxLen / (rLen || 1));
  }
}

function initControls() {
  const $ = (id) => document.getElementById(id);
  const setText = (id, txt) => { const el = $(id); if (el) el.textContent = txt; };

  const mass1 = $('mass1'), mass2 = $('mass2');
  const size1 = $('size1'), size2 = $('size2');
  const omega = $('omega');
  const friction = $('friction');
  const restitution = $('restitution');
  const fxMode = $('fxMode');
  const fxIntensity = $('fxIntensity');

  if (mass1) mass1.addEventListener('input', () => { balls[0].m = parseFloat(mass1.value); setText('mass1Val', `${balls[0].m.toFixed(1)} kg`); });
  if (mass2) mass2.addEventListener('input', () => { balls[1].m = parseFloat(mass2.value); setText('mass2Val', `${balls[1].m.toFixed(1)} kg`); });

  function setRadius(ballIdx, px, labelId) {
    balls[ballIdx].r = clamp(parseFloat(px), 4, 80);
    setText(labelId, `${Math.round(balls[ballIdx].r)} px`);
    updateGeometry();
  }
  if (size1) { size1.addEventListener('input', () => setRadius(0, size1.value, 'size1Val')); setRadius(0, size1.value, 'size1Val'); }
  if (size2) { size2.addEventListener('input', () => setRadius(1, size2.value, 'size2Val')); setRadius(1, size2.value, 'size2Val'); }

  if (omega) omega.addEventListener('input', () => { state.omega = parseFloat(omega.value); setText('omegaVal', `${state.omega.toFixed(2)} rad/s`); });
  if (friction) friction.addEventListener('input', () => { state.friction = parseFloat(friction.value); setText('frictionVal', state.friction.toFixed(2)); });
  if (restitution) restitution.addEventListener('input', () => { state.restitution = parseFloat(restitution.value); setText('restitutionVal', state.restitution.toFixed(2)); });
  if (fxMode) {
    fxMode.addEventListener('change', () => {
      state.fxMode = parseInt(fxMode.value, 10) || 0;
      const map = {0:'无',1:'电光特效',2:'流动光带'};
      setText('fxModeVal', map[state.fxMode] || '无');
    });
    // init display
    fxMode.value = String(state.fxMode);
    const map = {0:'无',1:'电光特效',2:'流动光带'};
    setText('fxModeVal', map[state.fxMode] || '无');
  }
  if (fxIntensity) {
    fxIntensity.addEventListener('input', () => {
      state.fxIntensity = parseFloat(fxIntensity.value);
      setText('fxIntensityVal', state.fxIntensity.toFixed(2));
    });
    fxIntensity.value = String(state.fxIntensity);
    setText('fxIntensityVal', state.fxIntensity.toFixed(2));
  }

  const resetBtn = $('resetBtn');
  const kickBtn = $('kickBtn');
  if (resetBtn) resetBtn.addEventListener('click', resetBalls);
  if (kickBtn) kickBtn.addEventListener('click', () => {
    for (const b of balls) {
      b.v.x += (Math.random() * 2 - 1) * 200;
      b.v.y += (Math.random() * 2 - 1) * 200;
    }
  });

  // Initialize values displays
  setText('mass1Val', `${balls[0].m.toFixed(1)} kg`);
  setText('mass2Val', `${balls[1].m.toFixed(1)} kg`);
  setText('omegaVal', `${state.omega.toFixed(2)} rad/s`);
  setText('frictionVal', state.friction.toFixed(2));
  setText('restitutionVal', state.restitution.toFixed(2));
}

function resetBalls() {
  // Put balls apart along lower-left edge
  balls[0].p = vec(0, -state.hexRadius * 0.2);
  balls[0].v = vec(120, -180);
  balls[1].p = vec(state.hexRadius * 0.15, -state.hexRadius * 0.25);
  balls[1].v = vec(-60, -120);
}

// ---------- Main loop ----------
let last = performance.now();
function frame(now) {
  const dt = Math.min(0.032, (now - last) / 1000);
  last = now;
  state.theta += state.omega * dt;
  state.fxTime += Math.abs(state.omega) * dt;
  const rotHex = baseHex.map(v => rotate(v, state.theta));

  // Integrate
  for (const b of balls) integrate(b, dt);

  // Constraint solver: a few passes of wall + ball-ball to avoid tunneling/escape
  for (let it = 0; it < 2; it++) {
    for (const b of balls) resolveWallCollision(b, rotHex);
    resolveBallBall(balls[0], balls[1]);
    for (const b of balls) resolveWallCollision(b, rotHex);
  }

  draw(rotHex);
  requestAnimationFrame(frame);
}

// Simple click to reset
window.addEventListener('click', (ev) => {
  // Avoid clicks on any control panel (left or right)
  if ((ev.target instanceof HTMLElement) && ev.target.closest('.panel')) return;
  resetBalls();
});

// Initialize
function boot() {
  resize();
  initControls();
  resetBalls();
  requestAnimationFrame(frame);
}
window.addEventListener('resize', resize);
boot();
