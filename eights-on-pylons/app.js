/* Eights on Pylons — Cessna 172 teaching app.
   Sources: FAA-H-8083-3C Airplane Flying Handbook ch. 7 (pp. 7-14 to 7-18); FAA-S-ACS-7B Area V Task E.
   Units: simulation in feet and seconds (X east, Y north). Scene in metres (x east, y up, z south). */
(() => {
'use strict';
const $ = s => document.querySelector(s);
const PI = Math.PI, D2R = PI / 180, R2D = 180 / PI, KT = 1.68781, FT = 0.3048, G = 32.174;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const lerp = (a, b, t) => a + (b - a) * t;
const fmt = n => Math.round(n).toLocaleString('en-US');
const norm = a => ((a % (2 * PI)) + 2 * PI) % (2 * PI);
const hdgTxt = r => String(Math.round(norm(r) * R2D) % 360 || 360).padStart(3, '0') + '°';

/* ---------------- settings ---------------- */
const P = { mode: 'eight', tas: 100, wind: 15, wdir: 360, elev: 300, r0: 2200, lab: 'above', labBank: 30, seat: 'A' };

/* ---------------- simulation ---------------- */
const DT = 0.05;
const U = ps => ({ x: Math.sin(ps), y: Math.cos(ps) });      // heading unit vector
const RN = ps => ({ x: Math.cos(ps), y: -Math.sin(ps) });    // right-wing unit vector

function simEight(p) {
  const V = p.tas * KT, W = p.wind * KT, w = { x: 0, y: -W }, r0 = p.r0; // maneuver frame: wind from north
  // pinned turn: pylon held exactly on the lateral axis. psi' = s(V + w.u)/r, r' = -s(w.rn)
  function turn(psi, r, pyl, s, next, sN, out) {
    let turned = 0, prevF = null;
    for (let i = 0; i < 40000; i++) {
      const u = U(psi), n = RN(psi), px = pyl.x - r * s * n.x, py = pyl.y - r * s * n.y;
      const vg = { x: V * u.x + w.x, y: V * u.y + w.y };
      if (out) out.push({ x: px, y: py, psi, r, vx: vg.x, vy: vg.y, kind: 'turn', pyl: pyl.i, s });
      if (turned > PI * 0.8) { // roll out when holding this heading puts the next pylon abeam at r0
        const vu = vg.x * u.x + vg.y * u.y, ts = ((next.x - px) * u.x + (next.y - py) * u.y) / vu;
        if (ts > 0) {
          const qx = px + vg.x * ts, qy = py + vg.y * ts, lat = ((next.x - qx) * n.x + (next.y - qy) * n.y) * sN;
          const f = lat - r0;
          if (prevF !== null && prevF < 0 && f >= 0) return { psi, x: px, y: py, ts };
          prevF = f;
        }
      }
      const dpsi = s * (V + w.x * u.x + w.y * u.y) / r, dr = -s * (w.x * n.x + w.y * n.y);
      psi += dpsi * DT; r = Math.max(200, r + dr * DT); turned += Math.abs(dpsi * DT);
      if (turned > PI * 2.3) return null;
    }
    return null;
  }
  function leg(x, y, psi, pyl, out) {
    const u = U(psi), vg = { x: V * u.x + w.x, y: V * u.y + w.y };
    for (let i = 0; i < 40000; i++) {
      if ((pyl.x - x) * u.x + (pyl.y - y) * u.y <= 0) break;
      if (out) out.push({ x, y, psi, r: Math.hypot(pyl.x - x, pyl.y - y), vx: vg.x, vy: vg.y, kind: 'leg', pyl: pyl.i, s: 0 });
      x += vg.x * DT; y += vg.y * DT;
    }
    return { x, y, psi, r: Math.hypot(pyl.x - x, pyl.y - y) };
  }
  const pyls = D => [{ x: -D, y: 0, i: 0 }, { x: D, y: 0, i: 1 }];
  function fixed(D) { // A roll-in heading so the eight closes on itself (mirror symmetry)
    const [A, B] = pyls(D); let psi0 = 1.5 * PI, res = null;
    for (let k = 0; k < 7; k++) {
      const ro = turn(psi0, r0, A, 1, B, -1, null); if (!ro) return null;
      const lg = leg(ro.x, ro.y, ro.psi, B, null);
      res = { psi0, ts: ro.ts, r1: lg.r };
      psi0 = norm(2 * PI - lg.psi);
    }
    res.psi0 = psi0; return res;
  }
  // pylon spacing: straight-and-level 4 s between pylons (AFH: 3 to 5 s)
  let lo = r0 * 0.4, hi = r0 * 6, best = null;
  for (let k = 0; k < 26; k++) {
    const mid = (lo + hi) / 2, f = fixed(mid);
    if (!f) { lo = mid; continue; }
    best = { D: mid, f };
    if (f.ts > 4) hi = mid; else lo = mid;
  }
  if (!best) return null;
  const D = best.D, [A, B] = pyls(D), raw = [];
  const ro1 = turn(best.f.psi0, r0, A, 1, B, -1, raw);
  const l1 = leg(ro1.x, ro1.y, ro1.psi, B, raw);
  const ro2 = turn(l1.psi, l1.r, B, -1, A, 1, raw);
  leg(ro2.x, ro2.y, ro2.psi, A, raw);
  return finish(raw, p, [A, B], 'eight');
}

function simLab(p) {
  const V = p.tas * KT, phi = p.labBank * D2R, PA = V * V / G, s = -1, om = G * Math.tan(phi) / V, Rt = V / om, desc = p.lab === 'descend';
  // above/below/at: start with the pylon on the line and hold the bank for about half a turn (AFH Fig. 7-13).
  // descend: the AFH demonstration, a steady medium-banked descending turn; the pylon is at the centre of the turn.
  const dur = desc ? 2 * PI * 1.15 / om : 0.92 * PI / om;
  const hOf = t => p.lab === 'above' ? PA + 300 : p.lab === 'below' ? PA - 300 : p.lab === 'at' ? PA : PA + 450 - 900 * (t / dur);
  const pyl = { x: -2600, y: 0, i: 0 }, h0 = hOf(0), r = desc ? Rt : h0 / Math.tan(phi);
  let psi = PI / 2, x = pyl.x, y = pyl.y - r; const raw = [];
  for (let t = 0; t < dur; t += DT) {
    const u = U(psi), n = RN(psi), h = hOf(t), d = h / Math.tan(phi); // d: where the reference line meets the ground
    raw.push({ x, y, psi, r: Math.hypot(pyl.x - x, pyl.y - y), vx: V * u.x, vy: V * u.y, kind: 'turn', pyl: 0, s, h, phi: s * phi, rx: x + s * n.x * d, ry: y + s * n.y * d });
    psi += s * G * Math.tan(phi) / V * DT; x += V * u.x * DT; y += V * u.y * DT;
  }
  return finish(raw, Object.assign({}, p, { wind: 0 }), [pyl, { x: 2600, y: 0, i: 1 }], 'lab', PA);
}

function finish(raw, p, pyl, kind, labPA) {
  const N = raw.length, S = raw;
  S.forEach((q, i) => { q.t = i * DT; q.gs = Math.hypot(q.vx, q.vy) / KT; q.pa = q.gs * q.gs / 11.3; });
  if (kind === 'eight') {
    // altitude: pivotal altitude in turns, held level between pylons (blended across the short leg)
    for (let i = 0; i < N; i++) if (S[i].kind === 'turn') S[i].h = S[i].pa;
    for (let i = 0; i < N; i++) if (S[i].kind === 'leg') {
      let a = i; while (S[a].kind === 'leg') a = (a - 1 + N) % N;
      let b = i; while (S[b].kind === 'leg') b = (b + 1) % N;
      const span = ((b - a + N) % N), k = ((i - a + N) % N) / span;
      S[i].h = lerp(S[a].h, S[b].h, k);
    }
    smooth(S, 'h', Math.round(2 / DT), true);
    for (const q of S) q.phi = q.kind === 'turn' ? q.s * Math.atan(q.h / q.r) : 0;
    smooth(S, 'phi', Math.round(1.6 / DT), true);
  }
  // vertical speed (fpm)
  for (let i = 0; i < N; i++) {
    const a = S[(i - 10 + N) % N], b = S[(i + 10) % N];
    const dt = kind === 'eight' ? 20 * DT : (Math.min(N - 1, i + 10) - Math.max(0, i - 10)) * DT;
    const hb = kind === 'eight' ? b.h : S[Math.min(N - 1, i + 10)].h, ha = kind === 'eight' ? a.h : S[Math.max(0, i - 10)].h;
    S[i].vs = (hb - ha) / dt * 60;
  }
  // rotate maneuver frame so the wind comes from P.wdir
  const al = (kind === 'lab' ? 0 : p.wdir % 360) * D2R, ca = Math.cos(al), sa = Math.sin(al);
  const rot = (x, y) => ({ x: x * ca + y * sa, y: -x * sa + y * ca });
  for (const q of S) { const r = rot(q.x, q.y); q.x = r.x; q.y = r.y; const v = rot(q.vx, q.vy); q.vx = v.x; q.vy = v.y; q.psi = norm(q.psi + al); }
  const pylons = pyl.map(q => rot(q.x, q.y));
  // phases
  const W = kind === 'lab' ? 0 : p.wind;
  let k0 = 0;
  for (let i = 0; i < N; i++) {
    const q = S[i];
    if (kind === 'lab') { q.phase = 'lab'; continue; }
    if (q.kind === 'leg') { q.phase = q.pyl === 1 ? 'leg1' : 'leg2'; continue; }
    // seconds since roll-in / until roll-out
    let a = i; while (S[(a - 1 + N) % N].kind === 'turn' && i - a < N) a--;
    let b = i; while (S[(b + 1) % N].kind === 'turn' && b - i < N) b++;
    const since = (i - a) * DT, until = (b - i) * DT;
    q.hw = W * Math.cos(q.psi - al); // headwind component (maneuver-frame wind is from the north)
    if (since < 4) q.phase = 'rollin';
    else if (until < 4) q.phase = 'rollout';
    else if (W < 1) q.phase = 'turn';
    else if (q.hw > 0.6 * W) q.phase = 'upwind';
    else if (q.hw < -0.6 * W) q.phase = 'downwind';
    else q.phase = 'cross';
    k0++;
  }
  const hs = S.map(q => q.h), gss = S.map(q => q.gs);
  return { S, N, dur: N * DT, pylons, kind, wind: W, wdir: p.wdir, labPA,
    hMin: Math.min(...hs), hMax: Math.max(...hs), gsMin: Math.min(...gss), gsMax: Math.max(...gss),
    bankMax: Math.max(...S.map(q => Math.abs(q.phi))) * R2D, legT: S.filter(q => q.kind === 'leg').length * DT / 2 };
}
function smooth(S, key, win, circ) {
  const N = S.length, src = S.map(q => q[key]), h = win >> 1;
  for (let i = 0; i < N; i++) {
    let sum = 0, c = 0;
    for (let k = -h; k <= h; k++) { let j = i + k; if (circ) j = (j + N) % N; else if (j < 0 || j >= N) continue; sum += src[j]; c++; }
    S[i][key] = sum / c;
  }
}

/* ---------------- phase text (FAA-H-8083-3C ch. 7) ---------------- */
const PH = {
  rollin: { n: 'Roll-in', c: '#ffd166', d: 'As the airplane approaches a position where the pylon appears just ahead of the wingtip, begin the turn by lowering the upwind wing until the visual reference line aligns with the pylon. The first turn is made into the wind.' },
  upwind: { n: 'Heading into the wind', c: '#4aa3ff', d: 'As the airplane heads upwind, the groundspeed decreases, which lowers the pivotal altitude, so descend to hold the visual reference line on the pylon. Groundspeed and pivotal altitude are lowest when heading straight into the wind.' },
  cross: { n: 'Crosswind, upwind side', c: '#8fd16a', d: 'As the turn progresses on the upwind side of the pylon, the wind becomes more of a crosswind. The turn does not have to be a constant radius, so no drift correction is needed. Just keep the reference line on the pylon.' },
  downwind: { n: 'Heading downwind', c: '#ff9a3c', d: 'With a tailwind the groundspeed is at its highest, so the pivotal altitude is highest: the airplane is at the top of its climb here. Turning toward downwind, climb; turning away from it, start down.' },
  turn: { n: 'Turning around the pylon', c: '#8fd16a', d: 'With no wind the groundspeed, and so the pivotal altitude, stays the same all the way around.' },
  rollout: { n: 'Roll-out', c: '#c792ea', d: 'As the airplane turns toward a downwind heading, roll out so it proceeds diagonally to a point on the downwind side of the next pylon, with the wind correction angle set to correct for drift.' },
  leg1: { n: 'Straight and level to Pylon 2', c: '#9aa7b4', d: 'Fly diagonally across the wind to a point downwind of the second pylon, the same distance from it as the entry point was from the first pylon. The straight-and-level segment should last 3 to 5 seconds.' },
  leg2: { n: 'Straight and level to Pylon 1', c: '#9aa7b4', d: 'Fly diagonally across the wind to a point downwind of the first pylon so the next turn is again made into the wind. This is also the entry: start the maneuver flying diagonally crosswind between the pylons.' },
  lab: { n: 'Pivotal altitude lab', c: '#6fb2ff', d: '' }
};

/* ---------------- state ---------------- */
let SIM = null, tNow = 0, playing = false, speed = 1, view = 'cockpit', dirty = true;
let pylonZoom = 17, look = { yaw: 0, pitch: -4 * D2R }, chase = { yaw: 18 * D2R, pitch: 14 * D2R, dist: 46 };
const show = { track: true, wall: true, lines: true };

function sampleAt(t) {
  const S = SIM.S, N = SIM.N; t = ((t % SIM.dur) + SIM.dur) % SIM.dur;
  const f = t / DT, i = Math.floor(f) % N, j = SIM.kind === 'lab' ? Math.min(N - 1, i + 1) : (i + 1) % N, k = f - Math.floor(f);
  const a = S[i], b = S[j], dpsi = Math.atan2(Math.sin(b.psi - a.psi), Math.cos(b.psi - a.psi));
  return Object.assign({}, a, { x: lerp(a.x, b.x, k), y: lerp(a.y, b.y, k), h: lerp(a.h, b.h, k), phi: lerp(a.phi, b.phi, k), psi: a.psi + dpsi * k, gs: lerp(a.gs, b.gs, k), pa: lerp(a.pa, b.pa, k), vs: lerp(a.vs, b.vs, k), t, i });
}

/* ---------------- three.js scene ---------------- */
const viewEl = $('#view'), ov = $('#ov'), ctx = ov.getContext('2d');
const R = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true, powerPreference: 'high-performance' });
R.domElement.className = 'gl'; viewEl.prepend(R.domElement);
const DPR = Math.min(window.devicePixelRatio || 1, 2.5);
R.setPixelRatio(DPR); R.outputEncoding = THREE.sRGBEncoding; R.toneMapping = THREE.ACESFilmicToneMapping; R.toneMappingExposure = 1.0;
R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap;
const maxA = R.capabilities.getMaxAnisotropy();
const scene = new THREE.Scene();
const HAZE = new THREE.Color(0xc4d6e6);
scene.fog = new THREE.FogExp2(HAZE, 0.000042);
const cam = new THREE.PerspectiveCamera(70, 1, 0.03, 90000);
const orbit = new THREE.OrbitControls(cam, R.domElement);
orbit.enableDamping = true; orbit.maxPolarAngle = PI * 0.47; orbit.screenSpacePanning = false; orbit.enabled = false;

const cvs = (w, h) => { const c = document.createElement('canvas'); c.width = w; c.height = h; return c; };
function mulberry(a) { return () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
function pnoise(size, periods, seed) { // periodic fbm value noise, 0..1
  const r = mulberry(seed), out = new Float32Array(size * size); let amp = 1, tot = 0;
  for (const per of periods) {
    const L = Float32Array.from({ length: per * per }, () => r());
    for (let y = 0; y < size; y++) for (let x = 0; x < size; x++) {
      const fx = x / size * per, fy = y / size * per, ix = Math.floor(fx), iy = Math.floor(fy);
      let tx = fx - ix, ty = fy - iy; tx = tx * tx * (3 - 2 * tx); ty = ty * ty * (3 - 2 * ty);
      const g = (a, b) => L[((b + per) % per) * per + ((a + per) % per)];
      out[y * size + x] += amp * lerp(lerp(g(ix, iy), g(ix + 1, iy), tx), lerp(g(ix, iy + 1), g(ix + 1, iy + 1), tx), ty);
    }
    tot += amp; amp *= 0.55;
  }
  for (let i = 0; i < out.length; i++) out[i] /= tot;
  return out;
}
function noiseTex(size, periods, seed, contrast) {
  const n = pnoise(size, periods, seed), c = cvs(size, size), x = c.getContext('2d'), im = x.createImageData(size, size);
  let mn = 1, mx = 0; for (const v of n) { mn = Math.min(mn, v); mx = Math.max(mx, v); }
  for (let i = 0; i < n.length; i++) { const v = clamp(((n[i] - mn) / (mx - mn) - 0.5) * contrast + 0.5, 0, 1) * 255; im.data[i * 4] = im.data[i * 4 + 1] = im.data[i * 4 + 2] = v; im.data[i * 4 + 3] = 255; }
  x.putImageData(im, 0, 0);
  const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = maxA; return t;
}

/* sky dome and environment */
const SUN = new THREE.Vector3(-0.55, 0.72, 0.42).normalize(); // from the south-west, high
{
  const g = new THREE.SphereGeometry(80000, 48, 24);
  const m = new THREE.ShaderMaterial({ side: THREE.BackSide, depthWrite: false, fog: false,
    uniforms: { sun: { value: SUN } },
    vertexShader: 'varying vec3 vD;\n#include <common>\n#include <logdepthbuf_pars_vertex>\nvoid main(){vD=normalize(position);vec4 mv=modelViewMatrix*vec4(position,1.);gl_Position=projectionMatrix*mv;\n#include <logdepthbuf_vertex>\n}',
    fragmentShader: '#include <common>\n#include <logdepthbuf_pars_fragment>\nuniform vec3 sun;varying vec3 vD;void main(){\n#include <logdepthbuf_fragment>\nfloat h=vD.y;vec3 zen=vec3(.18,.42,.80),hor=vec3(.74,.84,.93),gnd=vec3(.62,.70,.74);vec3 c=h>0.?mix(hor,zen,pow(clamp(h,0.,1.),.55)):mix(hor,gnd,clamp(-h*8.,0.,1.));float s=max(dot(vD,sun),0.);c+=vec3(1.,.93,.8)*(pow(s,800.)*4.+pow(s,12.)*.18);gl_FragColor=vec4(c,1.);\n#include <tonemapping_fragment>\n#include <encodings_fragment>\n}' });
  scene.add(new THREE.Mesh(g, m));
  // environment for reflections on the paint
  const c = cvs(1024, 512), x = c.getContext('2d'), gr = x.createLinearGradient(0, 0, 0, 512);
  [[0, '#2f69b8'], [0.42, '#a9cbe9'], [0.5, '#e6eef4'], [0.52, '#7d8a5a'], [1, '#4b5534']].forEach(([o, col]) => gr.addColorStop(o, col));
  x.fillStyle = gr; x.fillRect(0, 0, 1024, 512);
  x.fillStyle = 'rgba(255,250,235,.95)'; x.beginPath(); x.arc(300, 110, 22, 0, 7); x.fill();
  const et = new THREE.CanvasTexture(c); et.mapping = THREE.EquirectangularReflectionMapping; et.encoding = THREE.sRGBEncoding;
  const pm = new THREE.PMREMGenerator(R); scene.environment = pm.fromEquirectangular(et).texture; pm.dispose();
}
scene.add(new THREE.HemisphereLight(0xcfe4ff, 0x5d6b3a, 0.55));
const sun = new THREE.DirectionalLight(0xfff1dc, 2.6);
sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096); sun.shadow.bias = -0.0002; sun.shadow.normalBias = 0.02;
scene.add(sun, sun.target);

/* ---------------- ground ---------------- */
const WM = 7200, TX = 4096;           // detailed ground: 7.2 km square at 1.76 m per pixel
const trees = [], cones = [], bldg = [], bins = [];
const groundU = { uT: { value: 0 }, uWind: { value: new THREE.Vector2() }, uWdir: { value: new THREE.Vector2(0, 1) }, uWamp: { value: 1 },
  uDetail: { value: null }, uCloud: { value: null }, uMask: { value: null }, uMaskOn: { value: 1 } };
function buildGroundCanvas() {
  const rnd = mulberry(20261208), c = cvs(TX, TX), x = c.getContext('2d'), s = TX / WM;
  const mc = cvs(1024, 1024), mx = mc.getContext('2d'), ms = 1024 / WM;
  const X = v => (v + WM / 2) * s, Z = v => (v + WM / 2) * s;
  x.fillStyle = '#5f7535'; x.fillRect(0, 0, TX, TX);
  mx.fillStyle = '#000'; mx.fillRect(0, 0, 1024, 1024);
  const SEC = 1609.34, OFF = 380, RW = 4;
  const lines = []; for (let v = OFF - SEC * 4; v < WM / 2 + 1; v += SEC) if (v > -WM / 2) lines.push(v);
  const crops = [
    { c: ['#2f5a1c', '#376320', '#2b5319'], row: '#203f12', p: 3, wave: 0.5, w: 4 },   // corn
    { c: ['#5b8f2a', '#64992f', '#518427'], row: '#44721f', p: 4, wave: 0.6, w: 3 },   // soybeans
    { c: ['#c9a548', '#d3ae50', '#bf9b40'], row: '#a8873a', p: 3, wave: 1, w: 3 },     // wheat
    { c: ['#6e4c30', '#7a563a', '#62432a'], row: '#4f3622', p: 3, wave: 0, w: 2 },     // plowed
    { c: ['#6f8738', '#78903c', '#667d33'], row: null, p: 0, wave: 0.9, w: 2 },        // pasture
    { c: ['#4c8a2e', '#559533', '#447f29'], row: '#3a7024', p: 6, wave: 0.8, w: 2 },   // alfalfa
    { c: ['#a8924f', '#b29b56', '#9c8848'], row: '#8a7840', p: 5, wave: 0.7, w: 1 }    // stubble
  ];
  const pick = () => { let t = rnd() * crops.reduce((a, b) => a + b.w, 0); for (const k of crops) { t -= k.w; if (t <= 0) return k; } return crops[0]; };
  function field(x0, z0, x1, z1, crop, clip) {
    const px = X(x0), pz = Z(z0), pw = (x1 - x0) * s, ph = (z1 - z0) * s;
    x.save(); x.beginPath(); if (clip) clip(x); else x.rect(px, pz, pw, ph); x.clip();
    const g = x.createLinearGradient(px, pz, px + pw, pz + ph);
    g.addColorStop(0, crop.c[0]); g.addColorStop(0.5, crop.c[1]); g.addColorStop(1, crop.c[2]);
    x.fillStyle = g; x.fillRect(px - 2, pz - 2, pw + 4, ph + 4);
    const nm = Math.round(pw * ph / 900) + 6;
    for (let k = 0; k < nm; k++) { // mottling: soil and moisture patches
      const cx = px + rnd() * pw, cz = pz + rnd() * ph, rr = (8 + rnd() * 40) * s, gg = x.createRadialGradient(cx, cz, 0, cx, cz, rr);
      const dark = rnd() < 0.6; gg.addColorStop(0, dark ? 'rgba(25,35,8,.13)' : 'rgba(255,240,190,.07)'); gg.addColorStop(1, 'rgba(0,0,0,0)');
      x.fillStyle = gg; x.fillRect(cx - rr, cz - rr, rr * 2, rr * 2);
    }
    if (crop.row) { // planting rows / tractor passes
      x.strokeStyle = crop.row; x.globalAlpha = 0.45; x.lineWidth = 1;
      const vert = rnd() < 0.5; x.beginPath();
      if (vert) for (let a = px; a < px + pw; a += crop.p) { x.moveTo(a, pz); x.lineTo(a, pz + ph); }
      else for (let a = pz; a < pz + ph; a += crop.p) { x.moveTo(px, a); x.lineTo(px + pw, a); }
      x.stroke(); x.globalAlpha = 1;
    }
    x.restore();
    if (crop.wave) { mx.save(); mx.beginPath(); if (clip) { mx.scale(ms / s, ms / s); clip(mx); mx.setTransform(1, 0, 0, 1, 0, 0); } else mx.rect(x0 * ms + 512, z0 * ms + 512, (x1 - x0) * ms, (z1 - z0) * ms); mx.clip(); mx.fillStyle = `rgb(${crop.wave * 255},0,0)`; mx.fillRect(0, 0, 1024, 1024); mx.restore(); }
    // field border grass strip
    x.strokeStyle = 'rgba(70,95,40,.9)'; x.lineWidth = 2.2; if (!clip) x.strokeRect(px, pz, pw, ph);
  }
  const homes = [];
  for (let i = 0; i < lines.length - 1; i++) for (let j = 0; j < lines.length - 1; j++) {
    const ax = lines[i] + RW + 6, bx = lines[i + 1] - RW - 6, az = lines[j] + RW + 6, bz = lines[j + 1] - RW - 6, mxp = (ax + bx) / 2, mzp = (az + bz) / 2;
    const lay = rnd();
    if (lay < 0.22) { // center pivot quarter(s)
      for (const [qx0, qz0, qx1, qz1] of [[ax, az, mxp, mzp], [mxp, az, bx, mzp], [ax, mzp, mxp, bz], [mxp, mzp, bx, bz]]) {
        if (rnd() < 0.6) {
          const cx = (qx0 + qx1) / 2, cz = (qz0 + qz1) / 2, rr = (qx1 - qx0) / 2 - 6;
          field(qx0, qz0, qx1, qz1, crops[6]);
          const crop = crops[rnd() < 0.5 ? 0 : 1 + Math.floor(rnd() * 2)];
          field(qx0, qz0, qx1, qz1, crop, ctx2 => { ctx2.arc(X(cx), Z(cz), rr * s, 0, 2 * PI); });
          x.strokeStyle = 'rgba(60,70,40,.5)'; x.lineWidth = 1.5; x.beginPath(); x.moveTo(X(cx), Z(cz)); const a = rnd() * 2 * PI; x.lineTo(X(cx + Math.cos(a) * rr), Z(cz + Math.sin(a) * rr)); x.stroke();
          for (let k = 1; k < 8; k++) { x.strokeStyle = 'rgba(40,60,25,.18)'; x.beginPath(); x.arc(X(cx), Z(cz), rr * s * k / 8, 0, 2 * PI); x.stroke(); }
        } else field(qx0, qz0, qx1, qz1, pick());
      }
    } else if (lay < 0.5) { field(ax, az, bx, mzp, pick()); field(ax, mzp, bx, bz, pick()); }
    else if (lay < 0.72) { field(ax, az, mxp, bz, pick()); field(mxp, az, bx, bz, pick()); }
    else { for (const [qx0, qz0, qx1, qz1] of [[ax, az, mxp, mzp], [mxp, az, bx, mzp], [ax, mzp, mxp, bz], [mxp, mzp, bx, bz]]) {
      if (rnd() < 0.3) { const m2 = (qz0 + qz1) / 2; field(qx0, qz0, qx1, m2, pick()); field(qx0, m2, qx1, qz1, pick()); } else field(qx0, qz0, qx1, qz1, pick()); } }
    if (rnd() < 0.55) { // farmstead on the road edge
      const side = rnd() < 0.5, hx = side ? ax + 70 : bx - 70, hz = az + 70 + rnd() * (bz - az - 140);
      homes.push({ x: hx, z: hz, ew: side ? -1 : 1 });
    }
  }
  // creek with trees along it
  const creek = []; { let cx = -WM / 2, cz = 1250; while (cx < WM / 2) { creek.push([cx, cz]); cx += 30; cz += Math.sin(cx / 420) * 14 + (rnd() - 0.5) * 22; } }
  x.lineCap = x.lineJoin = 'round';
  x.strokeStyle = 'rgba(46,72,34,.95)'; x.lineWidth = 30 * s; x.beginPath(); creek.forEach(([a, b], i) => i ? x.lineTo(X(a), Z(b)) : x.moveTo(X(a), Z(b))); x.stroke();
  x.strokeStyle = '#3d5c63'; x.lineWidth = 6 * s; x.stroke();
  creek.forEach(([a, b], i) => { if (i % 2) return; for (const sd of [-1, 1]) if (rnd() < 0.8) trees.push({ x: a + (rnd() - 0.5) * 20, z: b + sd * (8 + rnd() * 10), h: 9 + rnd() * 8, r: 4 + rnd() * 3 }); });
  // roads (gravel section lines, one paved highway)
  const hwy = lines.reduce((a, v) => Math.abs(v + 1300) < Math.abs(a + 1300) ? v : a, lines[0]);
  for (const v of lines) {
    for (const [a0, a1, b0, b1] of [[v, v, -WM / 2, WM / 2], [-WM / 2, WM / 2, v, v]]) {
      const paved = a0 !== a1 && v === hwy;
      x.strokeStyle = 'rgba(60,80,40,.8)'; x.lineWidth = (paved ? 22 : 14) * s; x.beginPath(); x.moveTo(X(a0), Z(b0)); x.lineTo(X(a1), Z(b1)); x.stroke();
      x.strokeStyle = paved ? '#4a4c4f' : '#b9ad92'; x.lineWidth = (paved ? 9 : 6) * s; x.stroke();
      if (paved) { x.setLineDash([6, 8]); x.strokeStyle = '#d9c25a'; x.lineWidth = 0.8; x.stroke(); x.setLineDash([]); }
    }
  }
  // farmsteads: yard, buildings, bins, windbreaks
  for (const hm of homes) {
    x.fillStyle = '#7d8a55'; x.fillRect(X(hm.x - 60), Z(hm.z - 60), 120 * s, 120 * s);
    x.fillStyle = '#b7ab90'; x.fillRect(X(hm.x - 25), Z(hm.z - 20), 50 * s, 40 * s);
    x.strokeStyle = '#b9ad92'; x.lineWidth = 4 * s; x.beginPath(); x.moveTo(X(hm.x), Z(hm.z)); x.lineTo(X(hm.x + hm.ew * 75), Z(hm.z)); x.stroke();
    bldg.push({ x: hm.x - 10, z: hm.z - 28, w: 14, d: 10, h: 6, c: 0xf1efe8, roof: 0x5b5048 });               // house
    bldg.push({ x: hm.x + 18, z: hm.z + 10, w: 16, d: 24, h: 9, c: 0x9c2a22, roof: 0x8a8f94 });               // barn
    bldg.push({ x: hm.x - 20, z: hm.z + 22, w: 28, d: 16, h: 7, c: 0xb9bec3, roof: 0xc9ced2 });               // machine shed
    const nb = 1 + Math.floor(rnd() * 3); for (let k = 0; k < nb; k++) bins.push({ x: hm.x + 30, z: hm.z - 25 + k * 11, r: 4.5, h: 9 });
    for (let k = 0; k < 16; k++) { cones.push({ x: hm.x - 58 + k * 7.5 + rnd() * 2, z: hm.z - 56 + rnd() * 3, h: 9 + rnd() * 5, r: 2.6 + rnd() }); cones.push({ x: hm.x - 56 + rnd() * 3, z: hm.z - 50 + k * 7, h: 9 + rnd() * 5, r: 2.6 + rnd() }); }
    for (let k = 0; k < 8; k++) trees.push({ x: hm.x - 40 + rnd() * 80, z: hm.z - 40 + rnd() * 80, h: 10 + rnd() * 6, r: 4 + rnd() * 2.5 });
  }
  // scattered field-edge trees
  for (let k = 0; k < 700; k++) { const v = lines[Math.floor(rnd() * lines.length)], a = (rnd() - 0.5) * WM, o = (rnd() < 0.5 ? -1 : 1) * (12 + rnd() * 4); if (rnd() < 0.5) trees.push({ x: v + o, z: a, h: 8 + rnd() * 7, r: 3.5 + rnd() * 2.5 }); else trees.push({ x: a, z: v + o, h: 8 + rnd() * 7, r: 3.5 + rnd() * 2.5 }); }
  // pond
  x.fillStyle = '#35565e'; x.beginPath(); x.ellipse(X(-1900), Z(-2300), 70 * s, 45 * s, 0.4, 0, 2 * PI); x.fill();
  // shadows under trees and buildings (sun from the south-west, shadows fall north-east)
  const sh = (ax, az, rr, len) => { const g = x.createRadialGradient(X(ax + len * 0.55), Z(az - len * 0.42), 0, X(ax + len * 0.55), Z(az - len * 0.42), rr * s * 1.3); g.addColorStop(0, 'rgba(15,25,8,.55)'); g.addColorStop(1, 'rgba(15,25,8,0)'); x.fillStyle = g; x.fillRect(X(ax + len * 0.55) - rr * s * 1.4, Z(az - len * 0.42) - rr * s * 1.4, rr * s * 2.8, rr * s * 2.8); };
  trees.forEach(t => sh(t.x, t.z, t.r, t.h * 0.7)); cones.forEach(t => sh(t.x, t.z, t.r, t.h * 0.7)); bldg.forEach(b => sh(b.x, b.z, Math.max(b.w, b.d) * 0.6, b.h)); bins.forEach(b => sh(b.x, b.z, b.r, b.h));
  return { c, mc };
}
let ground, farGround;
function buildGround() {
  const { c, mc } = buildGroundCanvas();
  const tex = new THREE.CanvasTexture(c); tex.encoding = THREE.sRGBEncoding; tex.anisotropy = maxA;
  const mask = new THREE.CanvasTexture(mc);
  groundU.uDetail.value = noiseTex(256, [8, 16, 32, 64], 3, 1.6);
  groundU.uCloud.value = noiseTex(512, [4, 8, 16, 32], 11, 1.5);
  groundU.uMask.value = mask;
  const patch = (mat, maskOn) => {
    mat.onBeforeCompile = sh => {
      Object.assign(sh.uniforms, groundU, { uMaskOn: { value: maskOn } });
      sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying vec2 vW;')
        .replace('#include <begin_vertex>', '#include <begin_vertex>\nvW=(modelMatrix*vec4(position,1.)).xz;');
      sh.fragmentShader = sh.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec2 vW;uniform sampler2D uDetail,uCloud,uMask;uniform float uT,uWamp,uMaskOn;uniform vec2 uWind,uWdir;')
        .replace('#include <map_fragment>', `#include <map_fragment>
float dn=texture2D(uDetail,vW/41.).r*.55+texture2D(uDetail,vW/7.3).r*.45;
diffuseColor.rgb*=.80+.40*dn;
if(uMaskOn>.5){float m=texture2D(uMask,vUv).r;float ph=dot(vW,uWdir)/23.-uT*(1.2+uWamp*1.6)+texture2D(uDetail,vW/170.).r*7.;
diffuseColor.rgb*=1.+m*uWamp*(.055*sin(ph)+.03*sin(ph*2.3+1.7));}
float cl=texture2D(uCloud,(vW-uWind*uT)/3100.).r;diffuseColor.rgb*=1.-.36*smoothstep(.58,.78,cl);`);
    };
  };
  const gm = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.96, metalness: 0 }); patch(gm, 1);
  ground = new THREE.Mesh(new THREE.PlaneGeometry(WM, WM, 1, 1).rotateX(-PI / 2), gm); ground.receiveShadow = true; scene.add(ground);
  const ft = tex.clone(); ft.needsUpdate = true; ft.wrapS = ft.wrapT = THREE.MirroredRepeatWrapping; ft.repeat.set(24, 24);
  const fm = new THREE.MeshStandardMaterial({ map: ft, roughness: 0.97, metalness: 0, polygonOffset: true, polygonOffsetFactor: 4, polygonOffsetUnits: 4 }); patch(fm, 0);
  farGround = new THREE.Mesh(new THREE.PlaneGeometry(WM * 24, WM * 24).rotateX(-PI / 2), fm); farGround.position.y = -1.5; scene.add(farGround);
  // vegetation
  const lm = new THREE.MeshStandardMaterial({ roughness: 0.95, metalness: 0 });
  lm.onBeforeCompile = sh => { // trees sway with the wind
    Object.assign(sh.uniforms, { uT: groundU.uT, uWdir: groundU.uWdir, uWamp: groundU.uWamp });
    sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nuniform float uT,uWamp;uniform vec2 uWdir;')
      .replace('#include <project_vertex>', `vec4 mvPosition=vec4(transformed,1.);
#ifdef USE_INSTANCING
mvPosition=instanceMatrix*mvPosition;
float ph=instanceMatrix[3].x*.07+instanceMatrix[3].z*.05;
float hh=max(mvPosition.y-instanceMatrix[3].y,0.);
mvPosition.xz+=uWdir*uWamp*hh*.022*(.65+.35*sin(uT*1.9+ph))+vec2(sin(uT*2.7+ph),cos(uT*2.3+ph))*hh*.004*uWamp;
#endif
mvPosition=modelViewMatrix*mvPosition;gl_Position=projectionMatrix*mvPosition;`);
  };
  const col = new THREE.Color(), m4 = new THREE.Matrix4(), q = new THREE.Quaternion(), sc = new THREE.Vector3(), ps = new THREE.Vector3(), rnd = mulberry(5);
  const crownG = new THREE.IcosahedronGeometry(1, 2), coneG = new THREE.ConeGeometry(1, 1, 9).translate(0, 0.5, 0), trunkG = new THREE.CylinderGeometry(0.12, 0.22, 1, 6).translate(0, 0.5, 0);
  const inT = trees.filter(t => Math.abs(t.x) < WM / 2 && Math.abs(t.z) < WM / 2);
  const crowns = new THREE.InstancedMesh(crownG, lm, inT.length), trunks = new THREE.InstancedMesh(trunkG, new THREE.MeshStandardMaterial({ color: 0x4a3a2a, roughness: 1 }), inT.length);
  inT.forEach((t, i) => {
    ps.set(t.x, t.h * 0.6, t.z); q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), rnd() * 6); sc.set(t.r, t.h * 0.42, t.r * (0.85 + rnd() * 0.3));
    crowns.setMatrixAt(i, m4.compose(ps, q, sc)); col.setHSL(0.24 + rnd() * 0.06, 0.45 + rnd() * 0.2, 0.17 + rnd() * 0.08); crowns.setColorAt(i, col);
    ps.set(t.x, 0, t.z); sc.set(1.4, t.h * 0.45, 1.4); trunks.setMatrixAt(i, m4.compose(ps, q, sc));
  });
  const conesM = new THREE.InstancedMesh(coneG, lm, cones.length);
  cones.forEach((t, i) => { ps.set(t.x, 0.8, t.z); q.identity(); sc.set(t.r, t.h, t.r); conesM.setMatrixAt(i, m4.compose(ps, q, sc)); col.setHSL(0.3 + rnd() * 0.04, 0.4, 0.13 + rnd() * 0.05); conesM.setColorAt(i, col); });
  scene.add(crowns, trunks, conesM);
  // buildings
  const wallM = new THREE.MeshStandardMaterial({ roughness: 0.8 }), roofM = new THREE.MeshStandardMaterial({ roughness: 0.55, metalness: 0.3 });
  const box = new THREE.BoxGeometry(1, 1, 1).translate(0, 0.5, 0);
  const roofG = (() => { const s = new THREE.Shape(); s.moveTo(-0.55, 0); s.lineTo(0, 0.45); s.lineTo(0.55, 0); s.lineTo(-0.55, 0); const g = new THREE.ExtrudeGeometry(s, { depth: 1.04, bevelEnabled: false }); g.translate(0, 0, -0.52); return g; })();
  const walls = new THREE.InstancedMesh(box, wallM, bldg.length), roofs = new THREE.InstancedMesh(roofG, roofM, bldg.length);
  bldg.forEach((b, i) => {
    ps.set(b.x, 0, b.z); q.identity(); sc.set(b.w, b.h, b.d); walls.setMatrixAt(i, m4.compose(ps, q, sc)); walls.setColorAt(i, col.setHex(b.c));
    ps.set(b.x, b.h, b.z); sc.set(b.w, b.w * 0.9, b.d); roofs.setMatrixAt(i, m4.compose(ps, q, sc)); roofs.setColorAt(i, col.setHex(b.roof));
  });
  const binG = new THREE.CylinderGeometry(1, 1, 1, 20).translate(0, 0.5, 0), binTop = new THREE.ConeGeometry(1.05, 0.45, 20).translate(0, 0.225, 0);
  const binM = new THREE.MeshStandardMaterial({ color: 0xc8ccd0, roughness: 0.35, metalness: 0.8 });
  const b1 = new THREE.InstancedMesh(binG, binM, bins.length), b2 = new THREE.InstancedMesh(binTop, binM, bins.length);
  bins.forEach((b, i) => { ps.set(b.x, 0, b.z); sc.set(b.r, b.h, b.r); b1.setMatrixAt(i, m4.compose(ps, q, sc)); ps.y = b.h; sc.set(b.r, b.r, b.r); b2.setMatrixAt(i, m4.compose(ps, q, sc)); });
  scene.add(walls, roofs, b1, b2);
}

/* ---------------- pylons ---------------- */
const PYL = [new THREE.Group(), new THREE.Group()];
const pylonTop = [36, 44];
function buildPylons() {
  const conc = new THREE.MeshStandardMaterial({ color: 0xd9d5cc, roughness: 0.75 }), red = new THREE.MeshStandardMaterial({ color: 0x9c2a22, roughness: 0.7 }), grey = new THREE.MeshStandardMaterial({ color: 0x8c9096, roughness: 0.5, metalness: 0.4 });
  const white = new THREE.MeshStandardMaterial({ color: 0xf2f4f6, roughness: 0.35, metalness: 0.2 }), steel = new THREE.MeshStandardMaterial({ color: 0x7c8590, roughness: 0.4, metalness: 0.7 });
  const pad = (g, r, c) => { const m = new THREE.Mesh(new THREE.CircleGeometry(r, 48).rotateX(-PI / 2), new THREE.MeshStandardMaterial({ color: c, roughness: 1, polygonOffset: true, polygonOffsetFactor: -2 })); m.position.y = 0.05; m.receiveShadow = true; g.add(m); };
  // Pylon 1: concrete grain elevator with a red barn and house
  { const g = PYL[0]; pad(g, 42, 0xb3a98f);
    for (let k = 0; k < 3; k++) { const s = new THREE.Mesh(new THREE.CylinderGeometry(4.2, 4.2, 30, 32), conc); s.position.set(-4.5 + k * 8.6, 15, 0); const d = new THREE.Mesh(new THREE.SphereGeometry(4.2, 32, 12, 0, 2 * PI, 0, PI / 2), conc); d.position.set(s.position.x, 30, 0); g.add(s, d); }
    const hd = new THREE.Mesh(new THREE.BoxGeometry(6, 8, 6), grey); hd.position.set(4.1, 34, 0); g.add(hd);
    const barn = new THREE.Mesh(new THREE.BoxGeometry(18, 9, 12), red); barn.position.set(-6, 4.5, 20); g.add(barn);
    const rf = new THREE.Mesh(new THREE.CylinderGeometry(6.6, 6.6, 18.4, 3, 1, false), grey); rf.rotation.z = PI / 2; rf.rotation.x = PI / 6; rf.position.set(-6, 11.6, 20); g.add(rf);
    const house = new THREE.Mesh(new THREE.BoxGeometry(12, 6, 9), white); house.position.set(20, 3, 18); g.add(house);
    const hr = new THREE.Mesh(new THREE.CylinderGeometry(5.4, 5.4, 12.4, 3), new THREE.MeshStandardMaterial({ color: 0x4d443c, roughness: 0.7 })); hr.rotation.z = PI / 2; hr.rotation.x = PI / 6; hr.position.set(20, 8.6, 18); g.add(hr);
    const ch = new THREE.Mesh(new THREE.BoxGeometry(1.2, 4, 1.2), red); ch.position.set(24, 10, 17); g.add(ch); g.userData.chimney = new THREE.Vector3(24, 12.2, 17);
  }
  // Pylon 2: water tower
  { const g = PYL[1]; pad(g, 30, 0xa9a48c);
    const tank = new THREE.Mesh(new THREE.SphereGeometry(8, 40, 24), white); tank.scale.y = 0.78; tank.position.y = 38; g.add(tank);
    const cap = new THREE.Mesh(new THREE.ConeGeometry(3, 2.5, 24), steel); cap.position.y = 45.4; g.add(cap);
    for (let k = 0; k < 4; k++) { const a = k * PI / 2 + PI / 4, leg = new THREE.Mesh(new THREE.CylinderGeometry(0.45, 0.6, 34, 10), steel); leg.position.set(Math.cos(a) * 5.4, 17, Math.sin(a) * 5.4); leg.rotation.set(Math.sin(a) * 0.1, 0, -Math.cos(a) * 0.1); g.add(leg); }
    const rs = new THREE.Mesh(new THREE.CylinderGeometry(1.1, 1.1, 32, 12), steel); rs.position.y = 16; g.add(rs);
    const band = new THREE.Mesh(new THREE.TorusGeometry(7.3, 0.25, 8, 48), steel); band.rotation.x = PI / 2; band.position.y = 36; g.add(band);
    const shed = new THREE.Mesh(new THREE.BoxGeometry(8, 4, 6), grey); shed.position.set(14, 2, 8); g.add(shed);
  }
  PYL.forEach(g => { g.traverse(o => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } }); scene.add(g); });
  // ground shadows for the pylon objects
  const st = (() => { const c = cvs(128, 128), x = c.getContext('2d'), g = x.createRadialGradient(64, 64, 4, 64, 64, 64); g.addColorStop(0, 'rgba(0,0,0,.5)'); g.addColorStop(1, 'rgba(0,0,0,0)'); x.fillStyle = g; x.fillRect(0, 0, 128, 128); return new THREE.CanvasTexture(c); })();
  PYL.forEach((g, i) => { const ring = new THREE.Mesh(new THREE.RingGeometry(52, 62, 64).rotateX(-PI / 2), new THREE.MeshBasicMaterial({ color: i ? 0x7fd3ff : 0xffd166, transparent: true, opacity: 0.95, depthWrite: false })); ring.position.y = 1.6; ring.renderOrder = 4; ring.name = 'mark'; g.add(ring); });
  PYL.forEach((g, i) => { const m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1).rotateX(-PI / 2), new THREE.MeshBasicMaterial({ map: st, transparent: true, depthWrite: false })); m.scale.set(60, 1, 18); m.rotation.y = 0.65; m.position.set(26, 0.2, -20); g.add(m); });
}

/* chimney smoke and drifting clouds: they show the wind */
const smoke = [], clouds = [];
function buildEffects() {
  const puff = (() => { const c = cvs(128, 128), x = c.getContext('2d'), g = x.createRadialGradient(64, 64, 0, 64, 64, 64); g.addColorStop(0, 'rgba(255,255,255,1)'); g.addColorStop(0.5, 'rgba(255,255,255,.55)'); g.addColorStop(1, 'rgba(255,255,255,0)'); x.fillStyle = g; x.fillRect(0, 0, 128, 128); return new THREE.CanvasTexture(c); })();
  for (let k = 0; k < 46; k++) { const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: puff, color: 0xdedede, transparent: true, depthWrite: false, opacity: 0 })); s.userData.age = k / 46 * 9; scene.add(s); smoke.push(s); }
  const rnd = mulberry(77);
  for (let k = 0; k < 22; k++) {
    const g = new THREE.Group(), n = 7 + Math.floor(rnd() * 7);
    for (let j = 0; j < n; j++) { const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: puff, color: 0xffffff, transparent: true, depthWrite: false, opacity: 0.85, fog: true })); const sz = 260 + rnd() * 380; s.scale.set(sz, sz * 0.62, 1); s.position.set((rnd() - 0.5) * 700, (rnd() - 0.2) * 120, (rnd() - 0.5) * 380); g.add(s); }
    g.position.set((rnd() - 0.5) * 18000, 1500 + rnd() * 500, (rnd() - 0.5) * 18000); scene.add(g); clouds.push(g);
  }
}

/* ---------------- flight path visuals ---------------- */
let track = null, wall = null, wallTop = null, refTrail = null;
const trackMat = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.95, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -6 });
const wallMat = new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.13, side: THREE.DoubleSide, depthWrite: false });
const topMat = new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide });
const cLo = new THREE.Color(0x4aa3ff), cHi = new THREE.Color(0xff8a2a);
const toW = (x, y, h) => new THREE.Vector3(x * FT, h * FT, -y * FT);
function buildPath() {
  [track, wall, wallTop, refTrail].forEach(m => { if (m) { scene.remove(m); m.geometry.dispose(); } }); refTrail = null;
  if (SIM.kind === 'lab') { // where the reference line has touched the ground: shows it sliding back or forward
    const S = SIM.S, pos = [], ix = [], wd = view === 'top' ? 10 : 3;
    for (let i = 0; i < SIM.N; i++) { const q = S[i], j = Math.min(SIM.N - 1, i + 1), a = toW(q.rx, q.ry, 0), b = toW(S[j].rx, S[j].ry, 0); let dx = b.x - a.x, dz = b.z - a.z; const l = Math.hypot(dx, dz) || 1; dx /= l; dz /= l; pos.push(a.x - dz * wd, 1.4, a.z + dx * wd, a.x + dz * wd, 1.4, a.z - dx * wd); if (i < SIM.N - 1) ix.push(i * 2, i * 2 + 1, i * 2 + 2, i * 2 + 1, i * 2 + 3, i * 2 + 2); }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(ix);
    refTrail = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: 0xff3d7f, transparent: true, opacity: 0.95, depthWrite: false, side: THREE.DoubleSide })); refTrail.frustumCulled = false; refTrail.renderOrder = 4; scene.add(refTrail);
  }
  const S = SIM.S, N = SIM.N, step = 2, idx = []; for (let i = 0; i < N; i += step) idx.push(i);
  const M = idx.length, width = view === 'top' ? 24 : 2.6;
  const tp = new Float32Array(M * 2 * 3), tc = new Float32Array(M * 2 * 3), wp = new Float32Array(M * 2 * 3), wc = new Float32Array(M * 2 * 3), up = new Float32Array(M * 2 * 3), uc = new Float32Array(M * 2 * 3), ti = [];
  const span = Math.max(1, SIM.hMax - SIM.hMin), c = new THREE.Color();
  idx.forEach((i, k) => {
    const q = S[i], d = Math.hypot(q.vx, q.vy) || 1, nx = -q.vy / d, ny = q.vx / d, p = toW(q.x, q.y, 0);
    const ox = nx * width / 2, oz = -ny * width / 2;
    tp.set([p.x + ox, 1.2, p.z + oz, p.x - ox, 1.2, p.z - oz], k * 6);
    const hh = q.h * FT; wp.set([p.x, 0.5, p.z, p.x, hh, p.z], k * 6);
    c.copy(cLo).lerp(cHi, (q.h - SIM.hMin) / span); wc.set([c.r, c.g, c.b, c.r, c.g, c.b], k * 6); uc.set([c.r, c.g, c.b, c.r, c.g, c.b], k * 6);
    const tw = view === 'top' ? 9 : 0.9; up.set([p.x + nx * tw, hh, p.z - ny * tw, p.x - nx * tw, hh, p.z + ny * tw], k * 6);
    if (k < M - 1 || SIM.kind === 'eight') { const a = k * 2, b = ((k + 1) % M) * 2; ti.push(a, a + 1, b, a + 1, b + 1, b); }
  });
  const mk = (pos, colr, mat) => { const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.BufferAttribute(colr, 3)); g.setIndex(ti); const m = new THREE.Mesh(g, mat); m.frustumCulled = false; scene.add(m); return m; };
  track = mk(tp, tc, trackMat); track.userData.idx = idx; track.renderOrder = 2;
  wall = mk(wp, wc, wallMat); wall.renderOrder = 3;
  wallTop = mk(up, uc, topMat);
  applyToggles();
}
function paintTrack(iNow) {
  if (!track) return;
  const col = track.geometry.attributes.color, idx = track.userData.idx, fl = new THREE.Color(0xff6a00), ah = new THREE.Color(0xffffff);
  for (let k = 0; k < idx.length; k++) {
    const i = idx[k], flown = i <= iNow;
    const c = flown ? fl : ah; col.setXYZ(k * 2, c.r, c.g, c.b); col.setXYZ(k * 2 + 1, c.r, c.g, c.b);
  }
  col.needsUpdate = true;
  if (refTrail) refTrail.geometry.setDrawRange(0, Math.max(0, iNow) * 6);
}
function applyToggles() {
  if (track) track.visible = show.track;
  if (wall) { wall.visible = show.wall && view !== 'cockpit'; wallTop.visible = show.wall && view !== 'cockpit'; }
}

/* sight lines: pilot's eye to the pylon, and the lateral-axis reference line */
const beamG = new THREE.CylinderGeometry(1, 1, 1, 10, 1, true).translate(0, 0.5, 0).rotateX(PI / 2);
const losMesh = new THREE.Mesh(beamG, new THREE.MeshBasicMaterial({ color: 0x43d17a, transparent: true, opacity: 0.9, depthWrite: false }));
const refMesh = new THREE.Mesh(beamG, new THREE.MeshBasicMaterial({ color: 0xff7a1a, transparent: true, opacity: 0.9, depthWrite: false }));
const refDot = new THREE.Mesh(new THREE.RingGeometry(0.75, 1, 40).rotateX(-PI / 2), new THREE.MeshBasicMaterial({ color: 0xff7a1a, transparent: true, opacity: 0.9, depthWrite: false, side: THREE.DoubleSide }));
[losMesh, refMesh, refDot].forEach(m => { m.frustumCulled = false; m.renderOrder = 5; scene.add(m); });
function beam(m, a, b, r) { const d = b.clone().sub(a), L = d.length(); m.position.copy(a); m.lookAt(b); m.scale.set(r, r, L); }

/* ---------------- airplane ---------------- */
const plane = new THREE.Group(); plane.rotation.order = 'YZX'; scene.add(plane);
let model = null, propG = null, propDisc = null;
const EYE = { L: new THREE.Vector3(0, 0.3, -0.27), R: new THREE.Vector3(0, 0.3, 0.27) };
function loadModel() {
  return new Promise((res, rej) => {
    new THREE.GLTFLoader().load('c172.glb', g => {
      model = g.scene;
      model.traverse(o => {
        if (o.isMesh) {
          o.castShadow = true; o.receiveShadow = true;
          const m = o.material; if (m && m.map) m.map.anisotropy = maxA;
          if (m && m.isMeshStandardMaterial) m.envMapIntensity = 0.9;
        }
        if (o.name === 'PROP') propG = o;
        if (o.name === 'PROPDISC') propDisc = o;
      });
      if (propDisc) { propDisc.material = new THREE.MeshBasicMaterial({ color: 0x222222, transparent: true, opacity: 0.22, depthWrite: false, side: THREE.DoubleSide }); }
      if (propG) propG.children.forEach(ch => { if (ch !== propDisc && ch.isMesh && ch.geometry.boundingSphere === null) ch.geometry.computeBoundingSphere(); });
      plane.add(model); res();
    }, e => { if (e.total) $('#loadBar').style.width = (e.loaded / e.total * 100).toFixed(0) + '%'; }, rej);
  });
}

/* ---------------- per-frame placement ---------------- */
const tmpV = new THREE.Vector3(), tmpQ = new THREE.Quaternion();
let cur = null, prevHud = 0;
function place(q) {
  const pos = toW(q.x, q.y, q.h);
  plane.position.copy(pos);
  plane.rotation.set(q.phi, PI / 2 - q.psi, 2 * D2R);
  const sc = view === 'top' ? (SIM.kind === 'lab' ? 14 : 34) : 1; plane.scale.setScalar(sc);
  plane.updateMatrixWorld(true);
}
function eyeWorld() { const k = P.seat === 'A' ? ((cur && lateralSide(cur)) > 0 ? 'R' : 'L') : P.seat; return plane.localToWorld(EYE[k].clone()); }
function lateralSide(q) { // which side the pylon is on (+1 right, -1 left)
  return q.kind === 'turn' ? q.s : SIM.S[nextTurn(q.i)].s;
}
function nextTurn(i) { for (let k = 0; k < SIM.N; k++) { const j = (i + k) % SIM.N; if (SIM.S[j].kind === 'turn') return j; } return i; }
function pylonFor(q) { const i = q.kind === 'turn' ? q.pyl : SIM.S[nextTurn(q.i)].pyl; return i; }

function pylonRel(q) { // pylon position relative to the lateral-axis line, from the pilot's eye
  const e = eyeWorld(), pi = pylonFor(q), pw = PYL[pi].position.clone().add(new THREE.Vector3(0, 6, 0));
  const inv = plane.quaternion.clone().invert(), v = pw.sub(e).applyQuaternion(inv), s = lateralSide(q) || 1;
  const side = v.z * s; // distance along the lateral axis toward the pylon side
  return { ahead: Math.atan2(v.x, Math.abs(v.z)) * R2D, above: Math.atan2(v.y, Math.abs(v.z)) * R2D, side, pi, s };
}

function updateScene(dt, tAbs) {
  if (!SIM || !model) return;
  const q = cur = sampleAt(tNow);
  place(q);
  // pylons
  SIM.pylons.forEach((p, i) => { PYL[i].position.copy(toW(p.x, p.y, 0)); PYL[i].visible = SIM.kind === 'eight' || i === 0; const mk = PYL[i].getObjectByName('mark'); if (mk) mk.visible = view === 'top'; });
  // propeller
  if (propG) propG.rotation.x += 0.9; if (propDisc) propDisc.visible = view !== 'cockpit';
  // sun shadow follows the airplane
  const sz = view === 'top' ? 420 : 14, shc = sun.shadow.camera;
  if (shc.right !== sz) { shc.left = -sz; shc.right = sz; shc.top = sz; shc.bottom = -sz; shc.near = 1; shc.far = 4000; shc.updateProjectionMatrix(); }
  sun.target.position.copy(plane.position); sun.position.copy(plane.position).addScaledVector(SUN, 600);
  // wind effects
  const wv = windVec(); groundU.uT.value = tAbs; groundU.uWind.value.set(wv.x, wv.z); groundU.uWamp.value = clamp(SIM.wind / 15, 0.15, 2.2);
  const wl = Math.hypot(wv.x, wv.z); groundU.uWdir.value.set(wl ? wv.x / wl : 0, wl ? wv.z / wl : 1);
  for (const c of clouds) { c.position.x += wv.x * dt; c.position.z += wv.z * dt; if (c.position.x > 9000) c.position.x -= 18000; if (c.position.x < -9000) c.position.x += 18000; if (c.position.z > 9000) c.position.z -= 18000; if (c.position.z < -9000) c.position.z += 18000; c.visible = view !== 'top'; }
  const ch = PYL[0].userData.chimney ? PYL[0].localToWorld(PYL[0].userData.chimney.clone()) : null;
  smoke.forEach(s => { s.userData.age += dt; if (s.userData.age > 9) s.userData.age -= 9; const a = s.userData.age; s.position.copy(ch).add(new THREE.Vector3(wv.x * a * 0.8, a * (1.4 + 1.2 / (1 + wl)), wv.z * a * 0.8)); const z = 1.5 + a * 1.6; s.scale.set(z, z, 1); s.material.opacity = 0.55 * (1 - a / 9) * Math.min(1, a * 3); s.visible = SIM.kind === 'eight' || true; });
  // sight lines
  const e = eyeWorld(), rel = pylonRel(q), sgn = rel.s, latW = new THREE.Vector3(0, 0, sgn).applyQuaternion(plane.quaternion);
  const pw = PYL[rel.pi].position.clone().add(new THREE.Vector3(0, 6, 0));
  const linesOn = show.lines && view !== 'cockpit';
  losMesh.visible = refMesh.visible = linesOn; refDot.visible = show.lines && latW.y < -0.02;
  const bw = view === 'top' ? 4 : view === 'pylon' ? 0.5 : 0.18;
  if (linesOn) {
    const on = Math.abs(rel.ahead) < 1.5 && Math.abs(rel.above) < 1.5;
    losMesh.material.color.setHex(on ? 0x43d17a : 0xffd166);
    beam(losMesh, e, pw, bw);
    const tHit = latW.y < -0.02 ? -e.y / latW.y : 3000; beam(refMesh, e, e.clone().addScaledVector(latW, Math.min(tHit, 6000)), bw * 0.8);
  }
  if (refDot.visible) { const tHit = -e.y / latW.y; refDot.position.copy(e).addScaledVector(latW, tHit); refDot.position.y = 1.5; const r = view === 'top' ? 40 : view === 'cockpit' ? 14 : 12; refDot.scale.set(r, 1, r); }
  paintTrack(q.i);
}
function windVec() { // m/s toward which the wind blows, scene axes
  const W = (SIM ? SIM.wind : 0) * KT * FT, a = (SIM ? SIM.wdir : 360) * D2R;
  return { x: -Math.sin(a) * W, z: Math.cos(a) * W }; // from direction a, blowing the opposite way (north = -z)
}

/* ---------------- cameras ---------------- */
let topSet = false;
function fitTop() {
  const xs = SIM.S.map(q => q.x * FT), zs = SIM.S.map(q => -q.y * FT);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cz = (Math.min(...zs) + Math.max(...zs)) / 2, ext = Math.max((Math.max(...xs) - Math.min(...xs)) / cam.aspect, Math.max(...zs) - Math.min(...zs)) * 0.62 / Math.tan(cam.fov * D2R / 2);
  orbit.target.set(cx, 0, cz); cam.position.set(cx, Math.max(1500, ext), cz + 1); orbit.update();
}
function setCamera() {
  const q = cur; if (!q) return;
  if (view === 'cockpit') {
    const s = lateralSide(q) || 1, e = eyeWorld();
    cam.position.copy(e);
    const yaw = (s > 0 ? -170 : -10) * D2R - look.yaw; // look out the pylon side, a little forward of the wing
    const qLook = new THREE.Quaternion().setFromEuler(new THREE.Euler(look.pitch, yaw, 0, 'YXZ'));
    cam.quaternion.copy(plane.quaternion).multiply(qLook);
  } else if (view === 'chase') {
    const f = new THREE.Vector3(Math.sin(q.psi), 0, -Math.cos(q.psi)), back = f.clone().negate().applyAxisAngle(new THREE.Vector3(0, 1, 0), chase.yaw * (lateralSide(q) || 1));
    cam.position.copy(plane.position).addScaledVector(back, chase.dist * Math.cos(chase.pitch)).add(new THREE.Vector3(0, chase.dist * Math.sin(chase.pitch), 0));
    cam.up.set(0, 1, 0); cam.lookAt(plane.position);
  } else if (view === 'pylon') {
    const pi = pylonFor(q), p = PYL[pi].position.clone().add(new THREE.Vector3(0, pylonTop[pi] + 6, 0));
    const dir = plane.position.clone().sub(p), dist = dir.length(); cam.position.copy(p).addScaledVector(dir.normalize(), -30).add(new THREE.Vector3(0, 4, 0));
    cam.up.set(0, 1, 0); cam.lookAt(plane.position);
    const fov = clamp(2 * Math.atan(pylonZoom / (dist + 30)) * R2D, 1.5, 60); if (Math.abs(cam.fov - fov) > 0.01) { cam.fov = fov; cam.updateProjectionMatrix(); }
  } else orbit.update();
}
function setView(v) {
  view = v; document.querySelectorAll('#views button').forEach(b => b.setAttribute('aria-pressed', b.dataset.v === v));
  orbit.enabled = v === 'top'; $('#seatPill').classList.toggle('hide', v !== 'cockpit'); $('#mini').classList.toggle('hide', v === 'top');
  cam.fov = v === 'cockpit' ? (viewEl.clientWidth < 600 ? 82 : 72) : v === 'top' ? 40 : v === 'pylon' ? 36 : 50; cam.near = v === 'cockpit' ? 0.03 : 0.5; cam.updateProjectionMatrix();
  scene.fog.density = v === 'top' ? 0.000012 : 0.000042;
  if (v === 'top') { cam.up.set(0, 1, 0); fitTop(); }
  if (SIM) buildPath();
  dirty = true;
}

/* ---------------- overlay (labels, HUD reference marks) ---------------- */
const lblEls = ['Pylon 1', 'Pylon 2'].map(t => { const d = document.createElement('div'); d.className = 'lbl'; d.textContent = t; viewEl.appendChild(d); return d; });
function proj(v) { const p = v.clone().project(cam); return { x: (p.x + 1) / 2 * viewEl.clientWidth, y: (1 - p.y) / 2 * viewEl.clientHeight, ok: p.z < 1 && p.z > -1 }; }
function drawOverlay() {
  const w = viewEl.clientWidth, h = viewEl.clientHeight;
  if (ov.width !== Math.round(w * DPR)) { ov.width = Math.round(w * DPR); ov.height = Math.round(h * DPR); }
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0); ctx.clearRect(0, 0, w, h);
  if (!cur) return;
  PYL.forEach((g, i) => { const p = proj(g.position.clone().add(new THREE.Vector3(0, pylonTop[i] + (view === 'top' ? 0 : 8), 0))); const el = lblEls[i]; el.style.display = p.ok && g.visible ? '' : 'none'; el.style.left = p.x + 'px'; el.style.top = (p.y - 4) + 'px'; el.textContent = SIM.kind === 'lab' ? 'Pylon' : 'Pylon ' + (i + 1); });
  if (view === 'cockpit' && show.lines) {
    const q = cur, s = lateralSide(q) || 1, e = eyeWorld(), latW = new THREE.Vector3(0, 0, s).applyQuaternion(plane.quaternion);
    const far = proj(e.clone().addScaledVector(latW, 4000)), near = proj(e.clone().addScaledVector(latW, 1.2).add(new THREE.Vector3().copy(latW).multiplyScalar(0)));
    if (far.ok) {
      ctx.strokeStyle = 'rgba(255,122,26,.95)'; ctx.lineWidth = 2; ctx.setLineDash([10, 7]);
      if (near.ok) { ctx.beginPath(); ctx.moveTo(near.x, near.y); ctx.lineTo(far.x, far.y); ctx.stroke(); }
      ctx.setLineDash([]); ctx.beginPath(); ctx.arc(far.x, far.y, 16, 0, 2 * PI); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(far.x - 26, far.y); ctx.lineTo(far.x - 18, far.y); ctx.moveTo(far.x + 18, far.y); ctx.lineTo(far.x + 26, far.y); ctx.stroke();
      ctx.fillStyle = 'rgba(255,122,26,.95)'; ctx.font = '600 12px Barlow,sans-serif'; ctx.textAlign = 'center'; ctx.fillText('Reference line (parallel to lateral axis)', far.x, far.y + 34);
    }
  }
}

/* ---------------- minimap, profile, timeline ---------------- */
const mini = $('#mini'), mctx = mini.getContext('2d'), prof = $('#profile'), pctx = prof.getContext('2d'), bands = $('#bands'), bctx = bands.getContext('2d');
let miniT = null;
function miniXf() {
  const w = mini.clientWidth, S = SIM.S, xs = S.map(q => q.x).concat(SIM.pylons.map(p => p.x)), ys = S.map(q => q.y).concat(SIM.pylons.map(p => p.y));
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys), sc = (w - 28) / Math.max(x1 - x0, y1 - y0);
  return { sc, cx: (x0 + x1) / 2, cy: (y0 + y1) / 2, w };
}
function drawMini() {
  const w = mini.clientWidth, h = mini.clientHeight; if (mini.width !== w * DPR) { mini.width = w * DPR; mini.height = h * DPR; }
  mctx.setTransform(DPR, 0, 0, DPR, 0, 0); mctx.clearRect(0, 0, w, h); if (!SIM || !cur) return;
  const T = miniT = miniXf(), X = x => w / 2 + (x - T.cx) * T.sc, Y = y => h / 2 - (y - T.cy) * T.sc, S = SIM.S;
  mctx.lineWidth = 2; mctx.strokeStyle = 'rgba(255,255,255,.45)'; mctx.beginPath(); S.forEach((q, i) => i ? mctx.lineTo(X(q.x), Y(q.y)) : mctx.moveTo(X(q.x), Y(q.y))); if (SIM.kind === 'eight') mctx.closePath(); mctx.stroke();
  mctx.strokeStyle = '#ff7a1a'; mctx.lineWidth = 3; mctx.beginPath();
  for (let k = 0; k <= cur.i; k++) { const q = S[k]; k ? mctx.lineTo(X(q.x), Y(q.y)) : mctx.moveTo(X(q.x), Y(q.y)); } mctx.stroke();
  SIM.pylons.forEach((p, i) => { if (SIM.kind === 'lab' && i) return; mctx.fillStyle = i ? '#7fd3ff' : '#ffd166'; mctx.beginPath(); mctx.arc(X(p.x), Y(p.y), 5, 0, 2 * PI); mctx.fill(); mctx.fillStyle = '#fff'; mctx.font = '700 11px Barlow'; mctx.textAlign = 'center'; mctx.fillText(SIM.kind === 'lab' ? 'P' : String(i + 1), X(p.x), Y(p.y) - 8); });
  const ax = X(cur.x), ay = Y(cur.y); mctx.save(); mctx.translate(ax, ay); mctx.rotate(cur.psi);
  mctx.fillStyle = '#fff'; mctx.strokeStyle = '#000'; mctx.lineWidth = 1; mctx.beginPath(); mctx.moveTo(0, -9); mctx.lineTo(7, 5); mctx.lineTo(0, 2); mctx.lineTo(-7, 5); mctx.closePath(); mctx.fill(); mctx.stroke(); mctx.restore();
  // pilot's string to the pylon
  const p = SIM.pylons[pylonFor(cur)]; mctx.strokeStyle = 'rgba(67,209,122,.9)'; mctx.lineWidth = 1.5; mctx.setLineDash([3, 3]); mctx.beginPath(); mctx.moveTo(ax, ay); mctx.lineTo(X(p.x), Y(p.y)); mctx.stroke(); mctx.setLineDash([]);
  mctx.fillStyle = 'rgba(255,255,255,.7)'; mctx.font = '600 10px Barlow'; mctx.textAlign = 'left'; mctx.fillText('N ↑  drag the airplane', 6, 12);
}
function drawProfile() {
  const w = prof.clientWidth, h = prof.clientHeight; if (prof.width !== w * DPR) { prof.width = w * DPR; prof.height = h * DPR; }
  pctx.setTransform(DPR, 0, 0, DPR, 0, 0); pctx.clearRect(0, 0, w, h); if (!SIM) return;
  const S = SIM.S, N = SIM.N, L = 54, Rr = 46, T = 10, B = 20, pw = w - L - Rr, ph = h - T - B;
  const hmin = SIM.hMin + P.elev, hmax = SIM.hMax + P.elev, hpad = Math.max(60, (hmax - hmin) * 0.15), a0 = hmin - hpad, a1 = hmax + hpad;
  const g0 = SIM.gsMin - 5, g1 = SIM.gsMax + 5;
  const X = i => L + i / (N - 1) * pw, YA = v => T + (1 - (v - a0) / (a1 - a0)) * ph, YG = v => T + (1 - (v - g0) / (g1 - g0)) * ph;
  // phase bands
  let i0 = 0; for (let i = 1; i <= N; i++) if (i === N || S[i].phase !== S[i0].phase) { pctx.fillStyle = PH[S[i0].phase].c + '22'; pctx.fillRect(X(i0), T, X(i - 1) - X(i0) + 1, ph); i0 = i; }
  pctx.strokeStyle = 'rgba(255,255,255,.08)'; pctx.fillStyle = '#9aa7b4'; pctx.font = '600 11px Barlow'; pctx.textAlign = 'right';
  const stepA = (a1 - a0) > 800 ? 200 : 100; for (let v = Math.ceil(a0 / stepA) * stepA; v <= a1; v += stepA) { pctx.beginPath(); pctx.moveTo(L, YA(v)); pctx.lineTo(L + pw, YA(v)); pctx.stroke(); pctx.fillText(fmt(v), L - 6, YA(v) + 4); }
  pctx.textAlign = 'left'; pctx.fillStyle = '#7fd3ff'; for (let v = Math.ceil(g0 / 10) * 10; v <= g1; v += 10) pctx.fillText(v + ' kt', L + pw + 6, YG(v) + 4);
  pctx.strokeStyle = '#7fd3ff'; pctx.lineWidth = 1.6; pctx.setLineDash([5, 4]); pctx.beginPath(); S.forEach((q, i) => i ? pctx.lineTo(X(i), YG(q.gs)) : pctx.moveTo(X(i), YG(q.gs))); pctx.stroke(); pctx.setLineDash([]);
  if (SIM.kind === 'lab') { pctx.strokeStyle = '#43d17a'; pctx.lineWidth = 1.5; pctx.beginPath(); pctx.moveTo(L, YA(SIM.labPA + P.elev)); pctx.lineTo(L + pw, YA(SIM.labPA + P.elev)); pctx.stroke(); pctx.fillStyle = '#43d17a'; pctx.fillText('pivotal altitude', L + 6, YA(SIM.labPA + P.elev) - 5); }
  const grd = pctx.createLinearGradient(0, YA(hmax), 0, YA(hmin)); grd.addColorStop(0, '#ff8a2a'); grd.addColorStop(1, '#4aa3ff');
  pctx.strokeStyle = grd; pctx.lineWidth = 3; pctx.beginPath(); S.forEach((q, i) => i ? pctx.lineTo(X(i), YA(q.h + P.elev)) : pctx.moveTo(X(i), YA(q.h + P.elev))); pctx.stroke();
  if (cur) { const x = X(cur.i); pctx.strokeStyle = '#fff'; pctx.lineWidth = 1.5; pctx.beginPath(); pctx.moveTo(x, T); pctx.lineTo(x, T + ph); pctx.stroke(); pctx.fillStyle = '#fff'; pctx.beginPath(); pctx.arc(x, YA(cur.h + P.elev), 5, 0, 2 * PI); pctx.fill(); }
  pctx.fillStyle = '#9aa7b4'; pctx.textAlign = 'center'; pctx.fillText('ft MSL', L - 26, h - 5); pctx.fillText('drag to move the airplane', L + pw / 2, h - 5);
}
function drawBands() {
  const w = bands.clientWidth, h = bands.clientHeight; if (bands.width !== w * DPR) { bands.width = w * DPR; bands.height = h * DPR; }
  bctx.setTransform(DPR, 0, 0, DPR, 0, 0); bctx.clearRect(0, 0, w, h); if (!SIM) return;
  const S = SIM.S, N = SIM.N; let i0 = 0;
  for (let i = 1; i <= N; i++) if (i === N || S[i].phase !== S[i0].phase) { bctx.fillStyle = PH[S[i0].phase].c; bctx.globalAlpha = 0.85; bctx.fillRect(i0 / N * w, 0, (i - i0) / N * w + 0.5, h); i0 = i; }
  bctx.globalAlpha = 1;
}

/* ---------------- side panel text ---------------- */
const paFt = gs => gs * gs / 11.3;
function nowCard(q) {
  const ph = PH[q.phase], el = $('#now');
  if (SIM.kind === 'lab') {
    const rel = pylonRel(q), d = q.h - SIM.labPA, st = Math.abs(d) < 40 ? 'at' : d > 0 ? 'above' : 'below';
    const mv = P.lab === 'descend' ? (Math.abs(rel.above) < 1 ? 'is on the reference line' : rel.above < 0 ? `is ${Math.abs(rel.above).toFixed(0)}° below the reference line` : `is ${Math.abs(rel.above).toFixed(0)}° above the reference line`) : Math.abs(rel.ahead) < 1 ? 'is on the reference line' : rel.ahead > 0 ? `has moved ${Math.abs(rel.ahead).toFixed(0)}° ahead of the reference line` : `has moved ${Math.abs(rel.ahead).toFixed(0)}° behind the reference line`;
    el.innerHTML = `<span class="tag">Pivotal altitude lab</span><h2>${st === 'at' ? 'At pivotal altitude' : st === 'above' ? 'Above pivotal altitude' : 'Below pivotal altitude'}</h2>
      <p>${st === 'above' ? 'Above pivotal altitude the projected reference line moves rearward across the ground, so the pylon appears to move forward.' : st === 'below' ? 'Below pivotal altitude the projected reference line moves forward across the ground, so the pylon appears to move back.' : 'At pivotal altitude the reference line stops moving across the ground and pivots on the pylon.'}</p>
      <div class="cue">Now: ${fmt(q.h + P.elev)} ft MSL, ${d >= 0 ? '+' : '−'}${fmt(Math.abs(d))} ft from pivotal altitude. The pylon ${mv}.</div>
      ${P.lab === 'descend' ? '<p>AFH demonstration: start well above pivotal altitude in a medium-banked turn around the pylon and descend. Watch the pink trail, where the reference line touches the ground: its rearward movement slows, stops for an instant at pivotal altitude, then it moves forward below it. In this demonstration the pylon is at the centre of the turn, so it shows below the line when high and above it when low.</p>' : '<p>The pink trail shows where the reference line touches the ground. The airplane holds the same bank for half a turn, so you can see the drift build up.</p>'}
      <p class="src">Calm wind, ${P.labBank}° bank held constant, ${P.tas} kt. AFH FAA-H-8083-3C p. 7-16, Figure 7-13.</p>`;
    return;
  }
  const S = SIM.S, ahead = S[(q.i + 20) % SIM.N], dPa = ahead.pa - q.pa;
  const trend = Math.abs(q.vs) < 60 ? 'Hold altitude.' : q.vs > 0 ? `Climb about ${fmt(Math.round(q.vs / 50) * 50)} ft/min.` : `Descend about ${fmt(Math.round(-q.vs / 50) * 50)} ft/min.`;
  const gsTrend = Math.abs(dPa) < 3 ? 'steady' : dPa > 0 ? 'increasing' : 'decreasing';
  const rel = pylonRel(q);
  el.innerHTML = `<span class="tag">${q.kind === 'turn' ? 'Turning around Pylon ' + (q.pyl + 1) + (q.s > 0 ? ' · right turn' : ' · left turn') : 'Between pylons'}</span>
    <h2 style="color:${ph.c}">${ph.n}</h2><p>${ph.d}</p>
    ${q.kind === 'turn' ? `<div class="cue">Groundspeed ${Math.round(q.gs)} kt and ${gsTrend} → pivotal altitude ${gsTrend === 'steady' ? 'steady' : gsTrend === 'increasing' ? 'rising' : 'falling'} → <b>${trend}</b></div>
    <div class="cue">Heading ${hdgTxt(q.psi)} · ${Math.abs(q.hw) < 1 ? 'no headwind or tailwind' : q.hw > 0 ? Math.round(q.hw) + ' kt headwind component' : Math.round(-q.hw) + ' kt tailwind component'} · pylon ${fmt(q.r)} ft away</div>`
      : `<div class="cue">Heading ${hdgTxt(q.psi)} · wings level · ${Math.round(q.gs)} kt groundspeed. Next: Pylon ${pylonFor(q) + 1}, ${SIM.S[nextTurn(q.i)].s > 0 ? 'right' : 'left'} turn into the wind.</div>`}
    <p class="src">If the reference line moves ahead of the pylon, climb; if it moves behind, descend. Use rudder only for coordination. AFH p. 7-17.</p>`;
}
function mathCard(q) {
  const el = $('#math'), E = P.elev;
  if (SIM.kind === 'lab') {
    const gs = P.tas, pa = paFt(gs);
    el.innerHTML = `<h3>Pivotal altitude</h3><div class="f"><em>PA</em> = GS² ÷ 11.3 + pylon elevation</div>
      <div class="steps"><span>Groundspeed</span><b>${gs} kt (calm wind)</b><span>Square it</span><b>${gs} × ${gs} = ${fmt(gs * gs)}</b><span>÷ 11.3</span><b>${fmt(pa)} ft above the pylon</b><span>+ elevation</span><b>${fmt(pa)} + ${fmt(E)} = <em style="color:var(--acc);font-style:normal">${fmt(pa + E)} ft MSL</em></b></div>
      <p>Bank angle does not change pivotal altitude. Only groundspeed does. AFH p. 7-15.</p>`;
    return;
  }
  const gs = q.gs, pa = paFt(gs), W = SIM.wind, V = P.tas;
  const row = (n, g) => `<tr><td>${n}</td><td>${Math.round(g)} kt</td><td>${fmt(g * g)}</td><td class="pa">${fmt(paFt(g) + E)}</td></tr>`;
  el.innerHTML = `<h3>Pivotal altitude: the math</h3>
    <div class="f"><em>PA</em> = GS² ÷ 11.3 + pylon elevation</div>
    <p class="src" style="margin-top:0">Groundspeed in knots (use ÷ 15 for mph). AFH p. 7-15.</p>
    <div class="steps"><span>Groundspeed now</span><b>${gs.toFixed(0)} kt</b><span>Square it</span><b>${gs.toFixed(0)} × ${gs.toFixed(0)} = ${fmt(Math.round(gs) ** 2)}</b><span>÷ 11.3</span><b>${fmt(Math.round(gs) ** 2 / 11.3)} ft above the pylon</b><span>+ pylon elevation</span><b>+ ${fmt(E)} ft = <span style="color:var(--acc)">${fmt(Math.round(gs) ** 2 / 11.3 + E)} ft MSL</span></b></div>
    <p style="margin-bottom:0"><b>Preflight plan</b> · ${V} kt airspeed, wind ${String(P.wdir).padStart(3, '0')}° at ${W} kt. Work out all three before you fly (AFH p. 7-16):</p>
    <table><tr><th>Position</th><th>GS</th><th>GS²</th><th>PA MSL</th></tr>
      ${row('Upwind (headwind)', V - W)}${row('Crosswind (≈ airspeed)', V)}${row('Downwind (tailwind)', V + W)}</table>
    <p class="src">Spread from upwind to downwind: ${fmt(paFt(V + W) - paFt(V - W))} ft. The stronger the wind, the more you climb and descend around each pylon.</p>`;
}
function setupCard() {
  const el = $('#setup');
  const rg = (k, l, min, max, st, unit, small) => `<label class="rg">${l}<output id="o_${k}">${P[k]}${unit}</output><input type="range" data-k="${k}" min="${min}" max="${max}" step="${st}" value="${P[k]}">${small ? `<small>${small}</small>` : ''}</label>`;
  if (P.mode === 'lab') {
    el.innerHTML = `<h3>Lab setup</h3><p style="margin-top:0">Same airplane, calm wind, constant bank. Where is the airplane compared with pivotal altitude?</p>
      <div class="seg" id="labSeg">${[['above', 'Above (+300 ft)'], ['at', 'At pivotal'], ['below', 'Below (−300 ft)'], ['descend', 'Descend through']].map(([v, n]) => `<button data-lab="${v}" aria-pressed="${P.lab === v}">${n}</button>`).join('')}</div>
      ${rg('tas', 'Airspeed', 85, 110, 1, ' kt')}${rg('labBank', 'Bank angle', 20, 40, 1, '°', 'Try different banks at pivotal altitude: the pylon stays put. Bank does not change pivotal altitude.')}${rg('elev', 'Pylon elevation', 0, 5000, 50, ' ft')}`;
  } else {
    el.innerHTML = `<h3>Setup</h3>
      ${rg('tas', 'Airspeed (true)', 85, 110, 1, ' kt', 'AFH: fly at maneuvering speed. C172S POH V<sub>A</sub> is 105 KIAS at 2,550 lb, less when lighter.')}
      ${rg('wind', 'Wind speed', 0, 30, 1, ' kt')}${rg('wdir', 'Wind from', 10, 360, 10, '°', 'Pylons are placed on a line perpendicular to the wind (AFH).')}
      ${rg('elev', 'Pylon elevation', 0, 5000, 50, ' ft MSL', 'Read it from the sectional chart.')}
      ${rg('r0', 'Entry distance from pylon', 1500, 4000, 50, ' ft', '')}
      <div id="geo" class="src"></div>`;
  }
  el.querySelectorAll('input[type=range]').forEach(inp => inp.addEventListener('input', () => { P[inp.dataset.k] = +inp.value; $('#o_' + inp.dataset.k).innerHTML = inp.value + ({ tas: ' kt', wind: ' kt', wdir: '°', elev: P.mode === 'lab' ? ' ft' : ' ft MSL', r0: ' ft', labBank: '°' })[inp.dataset.k]; rebuildSoon(); }));
  el.querySelectorAll('[data-lab]').forEach(b => b.onclick = () => { P.lab = b.dataset.lab; el.querySelectorAll('[data-lab]').forEach(x => x.setAttribute('aria-pressed', x === b)); rebuild(); });
}
function geoNote() {
  const g = $('#geo'); if (!g || SIM.kind !== 'eight') return;
  const bad = SIM.bankMax > 40;
  g.innerHTML = `Steepest bank <b class="${bad ? 'warn' : ''}">${SIM.bankMax.toFixed(0)}°</b>${bad ? ' · over the ACS limit of 40°: move the entry point farther out' : ' (ACS: not to exceed 40°)'} · straight-and-level between pylons about ${SIM.legT.toFixed(0)} s · pylons ${fmt(2 * Math.hypot(SIM.pylons[0].x - SIM.pylons[1].x, SIM.pylons[0].y - SIM.pylons[1].y) / 2)} ft apart. Closer to the pylon means a steeper bank at the same pivotal altitude (AFH Figure 7-14).`;
}
function keysBar() {
  const el = $('#keys'), S = SIM.S, out = [];
  if (SIM.kind === 'eight') {
    const find = (f) => { let b = -1; S.forEach((q, i) => { if (f(q, i) && (b < 0)) b = i; }); return b; };
    const ext = (pi, mx) => { let b = -1; S.forEach((q, i) => { if (q.kind === 'turn' && q.pyl === pi && q.phase !== 'rollin' && q.phase !== 'rollout' && (b < 0 || (mx ? q.h > S[b].h : q.h < S[b].h))) b = i; }); return b; };
    out.push(['Roll-in, Pylon 1', 0]);
    if (SIM.wind > 0) { out.push(['Lowest (into wind), Pylon 1', ext(0, false)], ['Highest (downwind), Pylon 1', ext(0, true)]); }
    out.push(['Straight and level', find(q => q.kind === 'leg' && q.pyl === 1)]);
    out.push(['Roll-in, Pylon 2', find(q => q.kind === 'turn' && q.pyl === 1)]);
    if (SIM.wind > 0) { out.push(['Lowest, Pylon 2', ext(1, false)], ['Highest, Pylon 2', ext(1, true)]); }
  } else { out.push(['Start', 0], ['¼ turn', Math.round(SIM.N * 0.2)], ['½ turn', Math.round(SIM.N * 0.4)], ['End', SIM.N - 1]); }
  el.innerHTML = out.filter(o => o[1] >= 0).map(([n, i]) => `<button data-i="${i}">${n}</button>`).join('');
  el.querySelectorAll('button').forEach(b => b.onclick = () => { playing = false; setPlay(); tNow = +b.dataset.i * DT; dirty = true; });
}

/* ---------------- HUD ---------------- */
function hud(q) {
  $('#hAlt').textContent = fmt(q.h + P.elev);
  $('#hPa').textContent = fmt((SIM.kind === 'lab' ? SIM.labPA : q.pa) + P.elev);
  $('#hGs').textContent = Math.round(q.gs) + ' kt';
  $('#hVs').textContent = (q.vs > 30 ? '+' : q.vs < -30 ? '−' : '') + fmt(Math.abs(Math.round(q.vs / 10) * 10));
  $('#hBank').textContent = Math.abs(q.phi * R2D).toFixed(0) + '°' + (Math.abs(q.phi) > 0.02 ? (q.phi > 0 ? ' R' : ' L') : '');
  const rel = pylonRel(q), el = $('#pyl');
  if (SIM.kind === 'lab' && P.lab === 'descend') { const d = q.h - SIM.labPA; el.className = Math.abs(d) < 40 ? 'ok' : 'off'; el.textContent = Math.abs(d) < 40 ? '✓ At pivotal altitude: the reference line has stopped moving across the ground' : d > 0 ? `Above pivotal altitude by ${fmt(d)} ft: the reference line slides rearward` : `Below pivotal altitude by ${fmt(-d)} ft: the reference line slides forward`; }
  else if (q.kind === 'leg') { el.className = ''; el.textContent = `Wings level · next: Pylon ${rel.pi + 1}`; }
  else if (Math.abs(rel.ahead) < 1.5) { el.className = 'ok'; el.textContent = `✓ Pylon ${SIM.kind === 'lab' ? '' : rel.pi + 1} on the reference line`; }
  else { el.className = 'off'; el.textContent = rel.ahead > 0 ? `Pylon ${Math.abs(rel.ahead).toFixed(0)}° ahead of the line → ${SIM.kind === 'lab' ? 'airplane is above pivotal altitude' : 'descend'}` : `Pylon ${Math.abs(rel.ahead).toFixed(0)}° behind the line → ${SIM.kind === 'lab' ? 'airplane is below pivotal altitude' : 'climb'}`; }
  const m = Math.floor(tNow / 60), s = Math.floor(tNow % 60); $('#tlab').textContent = `${m}:${String(s).padStart(2, '0')} / ${Math.floor(SIM.dur / 60)}:${String(Math.floor(SIM.dur % 60)).padStart(2, '0')}`;
  $('#tl').value = Math.round(tNow / SIM.dur * 1000);
  // wind indicator: project the wind direction onto the screen
  const wv = windVec(), wl = Math.hypot(wv.x, wv.z);
  if (SIM.wind > 0 && wl > 0) {
    const a = proj(plane.position.clone()), b = proj(plane.position.clone().add(new THREE.Vector3(wv.x / wl * 200, 0, wv.z / wl * 200)));
    const ang = Math.atan2(b.x - a.x, -(b.y - a.y)); $('#wa').setAttribute('transform', `rotate(${(ang * R2D + 180).toFixed(1)})`); $('#windArrow').style.opacity = 1;
    $('#windTxt').textContent = `Wind ${String(SIM.wdir).padStart(3, '0')}° at ${SIM.wind} kt`;
  } else { $('#windArrow').style.opacity = 0.3; $('#windTxt').textContent = SIM && SIM.kind === 'lab' ? 'Calm wind (lab)' : 'Calm wind'; }
}

/* ---------------- interaction ---------------- */
function setPlay() { $('#play').innerHTML = playing ? '&#10074;&#10074;' : '&#9654;'; $('#play').setAttribute('aria-label', playing ? 'Pause' : 'Play'); }
$('#play').onclick = () => { playing = !playing; if (playing && SIM.kind === 'lab' && tNow >= SIM.dur - DT * 2) tNow = 0; setPlay(); };
$('#back').onclick = () => { playing = false; setPlay(); tNow = Math.max(0, tNow - 1); dirty = true; };
$('#fwd').onclick = () => { playing = false; setPlay(); tNow = Math.min(SIM.dur - DT, tNow + 1); dirty = true; };
$('#tl').oninput = e => { playing = false; setPlay(); tNow = e.target.value / 1000 * (SIM.dur - DT); dirty = true; };
$('#speed').onchange = e => { speed = +e.target.value; };
document.addEventListener('keydown', e => { if (e.target.matches('input,select,textarea')) return; if (e.code === 'Space') { e.preventDefault(); $('#play').click(); } if (e.code === 'ArrowLeft') { e.preventDefault(); playing = false; setPlay(); tNow = Math.max(0, tNow - (e.shiftKey ? 5 : 0.5)); dirty = true; } if (e.code === 'ArrowRight') { e.preventDefault(); playing = false; setPlay(); tNow = Math.min(SIM.dur - DT, tNow + (e.shiftKey ? 5 : 0.5)); dirty = true; } });
document.querySelectorAll('#views button').forEach(b => b.onclick = () => setView(b.dataset.v));
document.querySelectorAll('#modes button').forEach(b => b.onclick = () => { P.mode = b.dataset.mode; document.querySelectorAll('#modes button').forEach(x => x.setAttribute('aria-pressed', x === b)); setupCard(); rebuild(); tNow = 0; });
$('#tTrack').onchange = e => { show.track = e.target.checked; applyToggles(); };
$('#tWall').onchange = e => { show.wall = e.target.checked; applyToggles(); };
$('#tLines').onchange = e => { show.lines = e.target.checked; };
$('#seat').onchange = e => { P.seat = e.target.value; };
function nearestIdx(fx, fy) { let b = 0, bd = Infinity; SIM.S.forEach((q, i) => { const d = (q.x - fx) ** 2 + (q.y - fy) ** 2; if (d < bd) { bd = d; b = i; } }); return { i: b, d: Math.sqrt(bd) }; }
// minimap drag
function miniPick(e) { const r = mini.getBoundingClientRect(), T = miniT; if (!T) return; const fx = T.cx + (e.clientX - r.left - T.w / 2) / T.sc, fy = T.cy - (e.clientY - r.top - mini.clientHeight / 2) / T.sc; tNow = nearestIdx(fx, fy).i * DT; dirty = true; }
mini.addEventListener('pointerdown', e => { e.stopPropagation(); playing = false; setPlay(); mini.setPointerCapture(e.pointerId); miniPick(e); mini.onpointermove = miniPick; });
mini.addEventListener('pointerup', () => { mini.onpointermove = null; });
// profile drag
function profPick(e) { const r = prof.getBoundingClientRect(), L = 54, pw = prof.clientWidth - L - 46; const k = clamp((e.clientX - r.left - L) / pw, 0, 1); tNow = k * (SIM.N - 1) * DT; dirty = true; }
prof.addEventListener('pointerdown', e => { playing = false; setPlay(); prof.setPointerCapture(e.pointerId); profPick(e); prof.onpointermove = profPick; });
prof.addEventListener('pointerup', () => { prof.onpointermove = null; });
// 3D view: drag the airplane along the path (top view), look around (cockpit), orbit (chase)
const ray = new THREE.Raycaster(), gplane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
let drag = null;
R.domElement.addEventListener('pointerdown', e => {
  const r = R.domElement.getBoundingClientRect(), m = new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1);
  if (view === 'top') {
    ray.setFromCamera(m, cam); const hit = new THREE.Vector3(); if (!ray.ray.intersectPlane(gplane, hit)) return;
    const n = nearestIdx(hit.x / FT, -hit.z / FT), px = cam.position.y * Math.tan(cam.fov * D2R / 2) * 2 / r.height; // feet per pixel
    if (n.d * FT < Math.max(80, px * 26)) { orbit.enabled = false; drag = 'path'; playing = false; setPlay(); tNow = n.i * DT; dirty = true; R.domElement.setPointerCapture(e.pointerId); }
    return;
  }
  drag = { x: e.clientX, y: e.clientY, yaw: look.yaw, pitch: look.pitch, cy: chase.yaw, cp: chase.pitch }; R.domElement.setPointerCapture(e.pointerId);
});
R.domElement.addEventListener('pointermove', e => {
  if (!drag) return;
  if (drag === 'path') { const r = R.domElement.getBoundingClientRect(), m = new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, -(e.clientY - r.top) / r.height * 2 + 1); ray.setFromCamera(m, cam); const hit = new THREE.Vector3(); if (ray.ray.intersectPlane(gplane, hit)) { tNow = nearestIdx(hit.x / FT, -hit.z / FT).i * DT; dirty = true; } return; }
  const dx = (e.clientX - drag.x) / viewEl.clientWidth, dy = (e.clientY - drag.y) / viewEl.clientHeight;
  if (view === 'cockpit') { look.yaw = clamp(drag.yaw + dx * 2.4, -2.6, 2.6); look.pitch = clamp(drag.pitch + dy * 1.6, -1.2, 0.9); }
  if (view === 'chase') { chase.yaw = drag.cy - dx * 4; chase.pitch = clamp(drag.cp + dy * 2, -0.3, 1.45); }
});
R.domElement.addEventListener('pointerup', () => { if (drag === 'path') orbit.enabled = true; drag = null; });
R.domElement.addEventListener('dblclick', () => { look.yaw = 0; look.pitch = -4 * D2R; chase.yaw = 18 * D2R; chase.pitch = 14 * D2R; chase.dist = 46; if (view === 'top') fitTop(); });
R.domElement.addEventListener('wheel', e => { if (view === 'chase') { e.preventDefault(); chase.dist = clamp(chase.dist * (1 + Math.sign(e.deltaY) * 0.1), 14, 400); } if (view === 'pylon') { e.preventDefault(); pylonZoom = clamp(pylonZoom * (1 + Math.sign(e.deltaY) * 0.12), 8, 400); } if (view === 'cockpit') { e.preventDefault(); cam.fov = clamp(cam.fov + Math.sign(e.deltaY) * 4, 30, 95); cam.updateProjectionMatrix(); } }, { passive: false });

/* ---------------- rebuild ---------------- */
let rbT = null;
function rebuildSoon() { clearTimeout(rbT); rbT = setTimeout(rebuild, 120); }
function rebuild() {
  const frac = SIM ? tNow / SIM.dur : 0;
  const s = P.mode === 'lab' ? simLab(P) : simEight(P);
  if (!s) { $('#now').innerHTML = '<h2>Try a farther entry distance</h2><p>The eight could not be laid out with these settings.</p>'; return; }
  SIM = s; tNow = P.mode === 'lab' ? 0 : frac * SIM.dur;
  buildPath(); keysBar(); drawBands(); geoNote(); if (view === 'top') fitTop(); dirty = true;
}

/* ---------------- loop ---------------- */
function resize() { const w = viewEl.clientWidth, h = viewEl.clientHeight; R.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); drawBands(); }
new ResizeObserver(resize).observe(viewEl);
let last = performance.now(), tAbs = 0;
function frame(now) {
  const dt = Math.min(0.1, (now - last) / 1000); last = now; tAbs += dt;
  if (SIM && playing) { tNow += dt * speed; if (SIM.kind === 'lab' && tNow >= SIM.dur - DT) { tNow = SIM.dur - DT; playing = false; setPlay(); } else tNow %= SIM.dur; dirty = true; }
  if (SIM && model) {
    updateScene(dt, tAbs); setCamera(); R.render(scene, cam); drawOverlay();
    if (dirty || now - prevHud > 120) { hud(cur); drawMini(); drawProfile(); if (dirty || now - prevHud > 400) { nowCard(cur); mathCard(cur); } prevHud = now; dirty = false; }
  }
  requestAnimationFrame(frame);
}

/* ---------------- start ---------------- */
setupCard();
try { buildGround(); buildPylons(); buildEffects(); } catch (err) { console.error(err); }
rebuild();
resize(); setView('cockpit');
loadModel().then(() => { $('#load').remove(); playing = true; setPlay(); }).catch(err => { $('#load').innerHTML = '<div>Could not load the airplane model.<small>' + (err && err.message || err) + '</small></div>'; });
requestAnimationFrame(frame);
})();
