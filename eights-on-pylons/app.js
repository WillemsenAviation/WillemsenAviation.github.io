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
const P = { mode: 'eight', tas: 100, wind: 15, wdir: 360, elev: 300, r0: 2200, lab: 'above', labBank: 30, compare: true, fix: true, seat: 'L', spacing: '45', ref: 'tip', first: 'R', unit: 'kt', labWind: 15 };
const MPH = 1.15078; // statute miles per hour in one knot
const isMph = () => P.unit === 'mph', uN = () => isMph() ? 'mph' : 'kt', cvS = k => Math.round(isMph() ? k * MPH : k); // speeds are kept in knots and shown in the chosen unit
const sp = k => cvS(k) + ' ' + uN();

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
  // pylon spacing: '45' puts the diagonals 45 degrees to the wind, like AFH Figure 7-10;
  // 'short' gives 4 s of straight-and-level between pylons (AFH text: 3 to 5 s)
  const want45 = p.spacing !== 'short', target = 1.25 * PI; // diagonal heading 225 deg: 45 deg off downwind
  let lo = r0 * 0.4, hi = r0 * 8, best = null;
  for (let k = 0; k < 30; k++) {
    const mid = (lo + hi) / 2, f = fixed(mid);
    if (!f) { lo = mid; continue; }
    best = { D: mid, f };
    if (want45 ? f.psi0 > target : f.ts > 4) hi = mid; else lo = mid;
  }
  if (!best) return null;
  const D = best.D, [A, B] = pyls(D), raw = [];
  const ro1 = turn(best.f.psi0, r0, A, 1, B, -1, raw);
  const l1 = leg(ro1.x, ro1.y, ro1.psi, B, raw);
  const ro2 = turn(l1.psi, l1.r, B, -1, A, 1, raw);
  leg(ro2.x, ro2.y, ro2.psi, A, raw);
  // entry: the same diagonal as the leg into Pylon 1, started well back so it crosses between the pylons
  let tail = 0; while (raw[raw.length - 1 - tail].kind === 'leg') tail++;
  const ue = U(best.f.psi0), ve = { x: V * ue.x + w.x, y: V * ue.y + w.y };
  let E = tail + Math.round(16 / DT); E += E % 2;
  const ent = [];
  for (let k = E; k > 0; k--) { const x = raw[0].x - ve.x * k * DT, y = raw[0].y - ve.y * k * DT; ent.push({ x, y, psi: best.f.psi0, r: Math.hypot(A.x - x, A.y - y), vx: ve.x, vy: ve.y, kind: 'entry', pyl: 0, s: 0 }); }
  // exit: instead of rolling in to Pylon 1 again, hold the diagonal (45 degrees to the downwind heading), wings level
  const lq = raw[raw.length - 1], X = Math.round(18 / DT), ext = [];
  for (let k = 1; k <= X; k++) { const x = lq.x + lq.vx * k * DT, y = lq.y + lq.vy * k * DT; ext.push({ x, y, psi: lq.psi, r: Math.hypot(A.x - x, A.y - y), vx: lq.vx, vy: lq.vy, kind: 'exit', pyl: 0, s: 0 }); }
  const all = ent.concat(raw, ext), pyl = [A, B];
  if (p.first === 'L') { // mirror the eight across the wind line: the first turn is to the left (wind is unchanged)
    for (const q of all) { q.x = -q.x; q.vx = -q.vx; q.psi = norm(2 * PI - q.psi); q.s = -q.s; }
    pyl.forEach(q => { q.x = -q.x; });
  }
  return finish(all, p, pyl, 'eight', undefined, E, X);
}

const GS_ERR = 10; // kt: the groundspeed error shown by the "too high / too low" lab cases
const PITCH_KT = 1.5; // kt of airspeed traded per 100 fpm of climb or descent in the lab correction (power set, pitch only)
const LAB_DH = 200; // ft: the altitude error shown by the Above / Below lab cases
const gsErr = lab => lab === 'fast' ? GS_ERR : lab === 'slow' ? -GS_ERR : 0;
/* Lab, wind case: one turn around the pylon in a steady wind (from the north in the lab frame), starting headed into it.
   hold = false: the airplane keeps the pylon on the line by flying the pivotal altitude for the groundspeed it has right now
                 (the same pinned turn as the eight).
   hold = true:  the pilot holds one altitude, the pivotal altitude for the airspeed with no wind (see below). */
function simLabWind(p, hold) {
  const V = p.tas * KT, W = p.labWind * KT, w = { x: 0, y: -W }, s = -1, PA0 = V * V / G, r0 = PA0 / Math.tan(p.labBank * D2R);
  const pyl = { x: -2600, y: 0, i: 0 }, good = [], bad = [];
  const rec = (x, y, psi, h, lat, gx, gy) => { const u = U(psi), vx = V * u.x + w.x, vy = V * u.y + w.y;
    return { x, y, psi, r: Math.hypot(pyl.x - x, pyl.y - y), vx, vy, kind: 'turn', pyl: 0, s, h, vs: 0, phi: s * Math.atan(h / lat), rx: gx, ry: gy, labFix: 0, pal: (vx * vx + vy * vy) / G, hw: -(w.x * u.x + w.y * u.y) / KT }; };
  { let psi = 0, r = r0, turned = 0;
    while (turned < 2 * PI + 0.12 && good.length < 40000) { const u = U(psi), n = RN(psi), vx = V * u.x + w.x, vy = V * u.y + w.y;
      good.push(Object.assign(rec(pyl.x - r * s * n.x, pyl.y - r * s * n.y, psi, (vx * vx + vy * vy) / G, r, pyl.x, pyl.y), { r0: r }));
      const dpsi = s * (V + w.x * u.x + w.y * u.y) / r; psi += dpsi * DT; r = Math.max(200, r - s * (w.x * n.x + w.y * n.y) * DT); turned += Math.abs(dpsi * DT); } }
  // hold: same turn and same distance from the pylon as the good airplane, moment for moment, but at one altitude.
  // The pylon then moves along the heading at gu·(h/PA − 1): ahead while above pivotal altitude, back while below.
  if (hold) { let a = 0;
    for (const g of good) { const u = U(g.psi), n = RN(g.psi), gu = V + w.x * u.x + w.y * u.y, x = pyl.x - a * u.x - s * g.r0 * n.x, y = pyl.y - a * u.y - s * g.r0 * n.y;
      bad.push(rec(x, y, g.psi, PA0, g.r0, x + s * n.x * g.r0, y + s * n.y * g.r0)); a += gu * (PA0 / g.pal - 1) * DT; } }
  const out = finish(hold ? bad : good, Object.assign({}, p, { labW: p.labWind }), [pyl, { x: 2600, y: 0, i: 1 }], 'lab', PA0);
  for (const q of out.S) q.phase = q.hw > 0.6 * p.labWind ? 'upwind' : q.hw < -0.6 * p.labWind ? 'downwind' : 'cross';
  out.fix0 = -1; out.fixOk = -1; out.planPA = PA0; out.hold = hold; out.windLab = true;
  { const b = out.S.map(q => Math.abs(q.phi) * R2D); out.bankLo = Math.min(...b); out.bankHi = Math.max(...b); }
  return out;
}
function simLab(p) {
  if (p.lab === 'wind') return simLabWind(p, !!p.hold);
  // fast/slow: the pilot holds the pivotal altitude planned for p.tas, but the real groundspeed is off by GS_ERR,
  // so the true pivotal altitude (for the real groundspeed) is higher or lower than the altitude flown.
  const Vp = p.tas * KT, V = (p.tas + gsErr(p.lab)) * KT, phi0 = p.labBank * D2R, PA = V * V / G, planPA = Vp * Vp / G, s = -1, om = G * Math.tan(phi0) / V, Rt = V / om, desc = p.lab === 'descend';
  const err = ['above', 'below', 'fast', 'slow'].includes(p.lab), fix = err && p.fix;
  // above/below/at: start with the pylon on the line and hold the bank (AFH Fig. 7-13); the error cases stop at the largest drift.
  // descend: the AFH demonstration, a steady medium-banked descending turn; the pylon is at the centre of the turn.
  const dur = desc ? 2 * PI * 1.15 / om : 0.92 * PI / om;
  const hOf = t => p.lab === 'above' ? PA + LAB_DH : p.lab === 'below' ? PA - LAB_DH : p.lab === 'at' ? PA : gsErr(p.lab) ? planPA : PA + 450 - 900 * (t / dur);
  const pyl = { x: -2600, y: 0, i: 0 }, h0 = hOf(0), r = desc ? Rt : h0 / Math.tan(phi0);
  let psi = PI / 2, x = pyl.x, y = pyl.y - r, h = h0, phi = phi0, vs = 0, Vc = V; const raw = []; // Vc: the speed right now (it changes with pitch during the correction)
  const push = (fx) => { const u = U(psi), n = RN(psi), d = h / Math.tan(phi); // d: where the reference line meets the ground
    raw.push({ x, y, psi, r: Math.hypot(pyl.x - x, pyl.y - y), vx: Vc * u.x, vy: Vc * u.y, kind: 'turn', pyl: 0, s, h, vs: vs * 60, phi: s * phi, rx: x + s * n.x * d, ry: y + s * n.y * d, labFix: fx, pal: Vc * Vc / G }); };
  const fly = () => { const u = U(psi); psi += s * G * Math.tan(phi) / V * DT; x += V * u.x * DT; y += V * u.y * DT; h += vs * DT; };
  const total = p.labDur || dur;
  // With the bank held, the pylon slides ahead or behind the line for about the first quarter turn; after that the same
  // geometry carries it back toward the line (and out past the wingtip), which would look like the opposite drift.
  // So the error cases stop where the slide is largest, the moment a pilot should already be correcting.
  let peak = 0;
  for (let t = 0; t < (p.labDur ? Math.min(dur, total) : dur); t += DT) {
    if (!err) h = hOf(t); vs = desc ? -900 / dur : 0; push(0); fly();
    if (err) { const u = U(psi), n = RN(psi), rx = pyl.x - x, ry = pyl.y - y, ang = Math.abs(Math.atan2(rx * u.x + ry * u.y, (rx * n.x + ry * n.y) * s));
      if (ang > peak) peak = ang; else if (t > 3 && ang < peak - 0.002) break;
      if (fix && ang > 3 * D2R) break; } // with the correction on, start it as soon as the pylon is 3° off the line
  }
  let fix0 = -1, fixOk = -1;
  if (fix) {
    // The correction, flown the way the AFH teaches: elevator for altitude to put the reference line back on the pylon.
    // Pylon behind the line: climb; pylon ahead: descend. a: how far the pylon is ahead (+) or behind (−) along the path.
    fix0 = raw.length;
    // Along the flight path the reference line moves across the ground at V·(1 − h/PA): forward below pivotal altitude,
    // rearward above it. So the pilot pitches through pivotal altitude to a peak hp, just far enough that the line walks
    // back onto the pylon, and levels at pivotal altitude as it gets there. hp is found so the drift ends at zero.
    const u0 = U(psi), n0 = RN(psi), rx0 = pyl.x - x, ry0 = pyl.y - y;
    const a0 = rx0 * u0.x + ry0 * u0.y, lat0 = (rx0 * n0.x + ry0 * n0.y) * s, hS = h, sgn = PA > hS ? 1 : -1;
    const R1 = 700 / 60, R2 = 500 / 60, TAU = 4, sm = f => f * f * (3 - 2 * f);
    // Power stays set, so pitch trades airspeed for altitude: about PITCH_KT knots lost per 100 fpm of climb, gained per 100 fpm
    // of descent. Calm wind, so groundspeed changes with it, and so does pivotal altitude (AFH p. 7-16).
    const vOf = dh => V - PITCH_KT * KT * dh / (100 / 60);
    // one altitude change: vertical speed ramps up over TAU seconds, holds, ramps down over TAU seconds
    const seg = (dh, R) => { const D = Math.abs(dh), Rp = Math.max(1e-6, Math.min(R, D / TAU)), T = D / Rp + TAU, sg = Math.sign(dh);
      return { T, f: t => sg * (t <= 0 ? 0 : t < TAU ? Rp * t * t / (2 * TAU) : t < T - TAU ? Rp * TAU / 2 + Rp * (t - TAU) : t < T ? D - Rp * (T - t) * (T - t) / (2 * TAU) : D) }; };
    const prof = hp => { const A = seg(hp - hS, R1), B = seg(PA - hp, R2), T1 = A.T, T2 = B.T;
      return { T1, T2, h: t => t < T1 ? hS + A.f(t) : hp + B.f(t - T1) }; };
    const endA = hp => { const P2 = prof(hp); let a = a0; for (let t = 0; t < P2.T1 + P2.T2; t += DT) { const hn = P2.h(t), v = vOf((P2.h(t + DT) - hn) / DT); a += v * (hn / (v * v / G) - 1) * DT; } return a; };
    let lo = hS, hi = PA + sgn * 900; // bisect on how far to climb or descend before levelling at pivotal altitude
    for (let it = 0; it < 40; it++) { const mid = (lo + hi) / 2; if (Math.sign(endA(mid)) === Math.sign(a0)) lo = mid; else hi = mid; }
    const PR = prof((lo + hi) / 2), Tc = PR.T1 + PR.T2;
    let a = a0;
    for (let t = 0; t < Tc + 12; t += DT) {
      const hn = PR.h(t), dh = (PR.h(t + DT) - hn) / DT, f = sm(Math.min(1, t / Math.max(1, PR.T1)));
      h = hn; vs = dh; Vc = vOf(dh);
      const lat = lat0 + (h / Math.tan(phi) - lat0) * f; // the pylon also comes back level with the wingtip line
      const u = U(psi), n = RN(psi);
      x = pyl.x - a * u.x - s * lat * n.x; y = pyl.y - a * u.y - s * lat * n.y;
      if (fixOk < 0 && t >= Tc) fixOk = raw.length;
      push(t < Tc ? 1 : 2);
      a += Vc * (h / (Vc * Vc / G) - 1) * DT; psi += s * G * Math.tan(phi) / Vc * DT;
    }
    if (fixOk < 0) fixOk = raw.length - 1;
  }
  Vc = V;
  while (p.labDur && raw.length * DT < p.labDur - DT / 2) { vs = 0; push(0); fly(); } // the comparison airplane runs as long as the one it is compared with
  const out = finish(raw, Object.assign({}, p, { wind: 0 }), [pyl, { x: 2600, y: 0, i: 1 }], 'lab', PA);
  out.fix0 = fix0; out.fixOk = fixOk; out.planPA = planPA;
  return out;
}

function finish(raw, p, pyl, kind, labPA, e0 = 0, nx = 0) {
  const All = raw;
  All.forEach((q, i) => { q.t = i * DT; q.gs = Math.hypot(q.vx, q.vy) / KT; q.pa = q.gs * q.gs / 11.3; });
  const x0 = All.length - nx, S = All.slice(e0, x0), N = S.length; // the eight itself (all of it for the lab); the entry before it and the exit after it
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
    // bank: puts the pylon on the pilot's reference line (eye to wingtip centre is a few degrees above the lateral axis)
    for (const q of S) q.phi = q.kind === 'turn' ? q.s * (Math.atan(q.h / q.r) + refElev(q.s)) : 0;
    smooth(S, 'phi', Math.round(1.6 / DT), true);
  }
  // vertical speed (fpm)
  for (let i = 0; i < N; i++) {
    const a = S[(i - 10 + N) % N], b = S[(i + 10) % N];
    const dt = kind === 'eight' ? 20 * DT : (Math.min(N - 1, i + 10) - Math.max(0, i - 10)) * DT;
    const hb = kind === 'eight' ? b.h : S[Math.min(N - 1, i + 10)].h, ha = kind === 'eight' ? a.h : S[Math.max(0, i - 10)].h;
    S[i].vs = (hb - ha) / dt * 60;
  }
  if (e0) { // entry: level on the diagonal, then the same roll-in as the cycle's leg into Pylon 1
    let c0 = N - 1; while (S[c0 - 1].kind === 'leg') c0--;
    for (let j = 0; j < e0; j++) { const c = N - (e0 - j), src = c >= c0 ? S[c] : S[c0]; All[j].h = src.h; All[j].phi = c >= c0 ? src.phi : 0; All[j].vs = c >= c0 ? src.vs : 0; }
  }
  if (nx) { // exit: the last leg no longer rolls in to Pylon 1, so it stays wings level, then straight and level away on the diagonal
    let c0 = N - 1; while (S[c0 - 1].kind === 'leg') c0--;
    const sIn = S[0].s; for (let i = c0; i < N; i++) if (S[i].phi * sIn > 0) S[i].phi = 0;
    const hx = S[N - 1].h; for (let i = x0; i < All.length; i++) { All[i].h = hx; All[i].phi = 0; All[i].vs = 0; }
    for (let i = Math.max(c0, N - 20); i < N; i++) S[i].vs = 0;
  }
  // rotate maneuver frame so the wind comes from P.wdir
  const al = (kind === 'lab' ? 0 : p.wdir % 360) * D2R, ca = Math.cos(al), sa = Math.sin(al);
  const rot = (x, y) => ({ x: x * ca + y * sa, y: -x * sa + y * ca });
  for (const q of All) { const r = rot(q.x, q.y); q.x = r.x; q.y = r.y; const v = rot(q.vx, q.vy); q.vx = v.x; q.vy = v.y; q.psi = norm(q.psi + al); }
  const pylons = pyl.map(q => rot(q.x, q.y));
  // phases
  const W = kind === 'lab' ? (p.labW || 0) : p.wind;
  let k0 = 0;
  for (let j = 0; j < e0; j++) { All[j].phase = 'entry'; All[j].hw = W * Math.cos(All[j].psi - al); }
  for (let j = x0; j < All.length; j++) { All[j].phase = 'exit'; All[j].hw = W * Math.cos(All[j].psi - al); }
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
  const hs = All.map(q => q.h), gss = All.map(q => q.gs);
  return { S: All, N: All.length, e0, x0, dur: All.length * DT, pylons, kind, wind: W, wdir: kind === 'lab' ? 360 : p.wdir, labPA,
    hMin: Math.min(...hs), hMax: Math.max(...hs), gsMin: Math.min(...gss), gsMax: Math.max(...gss),
    bankMax: Math.max(...All.map(q => Math.abs(q.phi))) * R2D, legT: All.filter(q => q.kind === 'leg').length * DT / 2,
    diag: ((All[0].psi - al) * R2D + 360) % 360 };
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
  exit: { n: 'Exit: 45° to downwind', c: '#e8e8e8', d: 'After the turn around the second pylon, roll out on the diagonal, the same heading you entered on, 45° to the downwind heading. Instead of rolling in to the first pylon again, hold wings level, altitude and heading, and fly clear of the pylons.' },
  entry: { n: 'Entry: 45° to downwind', c: '#e8e8e8', d: 'Enter flying diagonally crosswind between the pylons, about 45° to the downwind heading, to a point downwind of the first pylon so the first turn is made into the wind (AFH p. 7-17, Figure 7-10). Be at pivotal altitude and maneuvering speed before you get there.' },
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
let SIM2 = null; // the comparison airplane (at pivotal altitude) in the lab's side-by-side view
let SIM = null, tNow = 0, playing = false, speed = 1, view = 'cockpit', dirty = true;
let pylonZoom = 17, look = { yaw: 0, pitch: -4 * D2R }, chase = { yaw: 18 * D2R, pitch: 14 * D2R, dist: 46 };
const show = { track: true, wall: true, lines: true };

function wrapT(t) { t = Math.max(0, t); return t < SIM.dur ? t : t % SIM.dur; } // entry, the eight, the exit, then again from the entry
function sampleAt(t) {
  const S = SIM.S, N = SIM.N; t = wrapT(t);
  const f = t / DT, i = Math.min(N - 1, Math.floor(f)), j = i + 1 < N ? i + 1 : i, k = f - Math.floor(f);
  const a = S[i], b = S[j], dpsi = Math.atan2(Math.sin(b.psi - a.psi), Math.cos(b.psi - a.psi));
  return Object.assign({}, a, { x: lerp(a.x, b.x, k), y: lerp(a.y, b.y, k), h: lerp(a.h, b.h, k), phi: lerp(a.phi, b.phi, k), psi: a.psi + dpsi * k, gs: lerp(a.gs, b.gs, k), pa: lerp(a.pa, b.pa, k), vs: lerp(a.vs, b.vs, k), t, i });
}

/* ---------------- three.js scene ---------------- */
const viewEl = $('#view'), ov = $('#ov'), ctx = ov.getContext('2d');
const R = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true, powerPreference: 'high-performance' });
R.domElement.className = 'gl'; viewEl.prepend(R.domElement);
// graphics quality: High by default; Ultra (opt-in) for big-texture GPUs; Light for older or battery-powered computers
const coarse = matchMedia('(pointer:coarse)').matches, bigTex = R.capabilities.maxTextureSize >= 16384;
const store = { get(k) { try { return localStorage.getItem(k); } catch (e) { return null; } }, set(k, v) { try { localStorage.setItem(k, v); } catch (e) {} } };
const QUALITY = ['ultra', 'high', 'light'].includes(store.get('eop-quality2')) ? store.get('eop-quality2') : 'high';
const ULTRA = QUALITY === 'ultra' && bigTex, LIGHT = QUALITY === 'light';
// render resolution: Ultra above screen resolution, High up to 2× (Retina), Light at 1×
const DPR = ULTRA ? Math.min((window.devicePixelRatio || 1) * 1.5, 3) : LIGHT ? 1 : Math.min(window.devicePixelRatio || 1, 2);
R.setPixelRatio(DPR); R.outputEncoding = THREE.sRGBEncoding; R.toneMapping = THREE.ACESFilmicToneMapping; R.toneMappingExposure = 1.0;
R.shadowMap.enabled = true; R.shadowMap.type = LIGHT ? THREE.PCFShadowMap : THREE.PCFSoftShadowMap;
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
sun.castShadow = true; sun.shadow.mapSize.set(ULTRA ? 8192 : LIGHT ? 2048 : 4096, ULTRA ? 8192 : LIGHT ? 2048 : 4096); sun.shadow.bias = -0.0002; sun.shadow.normalBias = 0.02;
scene.add(sun, sun.target);

/* ---------------- ground ---------------- */
const WM = 7200, TX = ULTRA ? 8192 : LIGHT ? 2048 : 4096, MX = ULTRA ? 2048 : LIGHT ? 512 : 1024; // detailed ground: 7.2 km square, 0.88 m (Ultra) or 1.76 m per pixel
const trees = [], cones = [], bldg = [], bins = [];
const groundU = { uT: { value: 0 }, uWind: { value: new THREE.Vector2() }, uWdir: { value: new THREE.Vector2(0, 1) }, uWamp: { value: 1 },
  uDetail: { value: null }, uCloud: { value: null }, uMask: { value: null }, uMaskOn: { value: 1 } };
function buildGroundCanvas() {
  const rnd = mulberry(20261208), c = cvs(TX, TX), x = c.getContext('2d'), s = TX / WM;
  const mc = cvs(MX, MX), mx = mc.getContext('2d'), ms = MX / WM;
  const X = v => (v + WM / 2) * s, Z = v => (v + WM / 2) * s;
  x.fillStyle = '#5f7535'; x.fillRect(0, 0, TX, TX);
  mx.fillStyle = '#000'; mx.fillRect(0, 0, MX, MX);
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
    if (crop.wave) { mx.save(); mx.beginPath(); if (clip) { mx.scale(ms / s, ms / s); clip(mx); mx.setTransform(1, 0, 0, 1, 0, 0); } else mx.rect(x0 * ms + MX / 2, z0 * ms + MX / 2, (x1 - x0) * ms, (z1 - z0) * ms); mx.clip(); mx.fillStyle = `rgb(${crop.wave * 255},0,0)`; mx.fillRect(0, 0, MX, MX); mx.restore(); }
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
  for (let k = 0; k < (ULTRA ? 1400 : LIGHT ? 350 : 700); k++) { const v = lines[Math.floor(rnd() * lines.length)], a = (rnd() - 0.5) * WM, o = (rnd() < 0.5 ? -1 : 1) * (12 + rnd() * 4); if (rnd() < 0.5) trees.push({ x: v + o, z: a, h: 8 + rnd() * 7, r: 3.5 + rnd() * 2.5 }); else trees.push({ x: a, z: v + o, h: 8 + rnd() * 7, r: 3.5 + rnd() * 2.5 }); }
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
  groundU.uDetail.value = noiseTex(512, [8, 16, 32, 64, 128], 3, 1.6);
  groundU.uCloud.value = noiseTex(512, [4, 8, 16, 32], 11, 1.5);
  groundU.uMask.value = mask;
  const patch = (mat, maskOn) => {
    mat.onBeforeCompile = sh => {
      Object.assign(sh.uniforms, groundU, { uMaskOn: { value: maskOn } });
      sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying vec2 vW;')
        .replace('#include <begin_vertex>', '#include <begin_vertex>\nvW=(modelMatrix*vec4(position,1.)).xz;');
      sh.fragmentShader = sh.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec2 vW;uniform sampler2D uDetail,uCloud,uMask;uniform float uT,uWamp,uMaskOn;uniform vec2 uWind,uWdir;')
        .replace('#include <map_fragment>', `#include <map_fragment>
float dn=texture2D(uDetail,vW/41.).r*.5+texture2D(uDetail,vW/7.3).r*.35+texture2D(uDetail,vW/1.9).r*.15;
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
  const crownG = new THREE.IcosahedronGeometry(1, ULTRA ? 3 : LIGHT ? 1 : 2), coneG = new THREE.ConeGeometry(1, 1, 9).translate(0, 0.5, 0), trunkG = new THREE.CylinderGeometry(0.12, 0.22, 1, 6).translate(0, 0.5, 0);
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
/* Combine pieces that never move relative to each other into one mesh per material: the Cessna (646 pieces) and the
   pylon buildings (about 420) become a few dozen draw calls each, with the same look. Moving or hidden parts are kept. */
function mergeStatic(root, keep = () => false) {
  const BGU = THREE.BufferGeometryUtils; if (!BGU || !BGU.mergeBufferGeometries) return 0;
  root.updateMatrixWorld(true);
  const inv = new THREE.Matrix4().copy(root.matrixWorld).invert(), mk = m => [m.type, m.color && m.color.getHex(), m.map && m.map.uuid,
    m.normalMap && m.normalMap.uuid, m.roughnessMap && m.roughnessMap.uuid, m.metalnessMap && m.metalnessMap.uuid, m.bumpMap && m.bumpMap.uuid,
    m.emissive && m.emissive.getHex(), m.emissiveMap && m.emissiveMap.uuid, m.roughness, m.metalness, m.side, m.vertexColors, m.alphaTest,
    m.envMapIntensity, m.flatShading, m.emissiveIntensity, m.bumpScale, m.polygonOffset, m.polygonOffsetFactor, m.depthWrite, m.depthTest, m.wireframe, m.fog, m.toneMapped].join('|');
  const buckets = new Map(), skip = o => { for (let p = o; p && p !== root; p = p.parent) if (keep(p) || !p.visible) return true; return false; };
  root.traverse(o => {
    if (!o.isMesh || o.isInstancedMesh || o.isSkinnedMesh || Array.isArray(o.material) || o.material.transparent || o.name === 'mark' || skip(o)) return;
    const g = o.geometry, sig = Object.keys(g.attributes).sort().join(',') + (g.index ? '+i' : '') + (Object.keys(g.morphAttributes).length ? '+m' : '');
    if (sig.includes('+m')) return;
    const k = mk(o.material) + '#' + sig; if (!buckets.has(k)) buckets.set(k, []); buckets.get(k).push(o);
  });
  let removed = 0;
  buckets.forEach(list => {
    if (list.length < 2) return;
    const geos = list.map(o => {
      const m = new THREE.Matrix4().multiplyMatrices(inv, o.matrixWorld), g = o.geometry.clone().applyMatrix4(m);
      if (m.determinant() < 0 && g.index) { const a = g.index.array; for (let i = 0; i < a.length; i += 3) { const t = a[i + 1]; a[i + 1] = a[i + 2]; a[i + 2] = t; } }
      return g;
    });
    const merged = BGU.mergeBufferGeometries(geos, false); geos.forEach(g => g.dispose());
    if (!merged) return;
    const mesh = new THREE.Mesh(merged, list[0].material);
    mesh.castShadow = list.some(o => o.castShadow); mesh.receiveShadow = list.some(o => o.receiveShadow);
    root.add(mesh);
    list.forEach(o => { o.parent.remove(o); o.geometry.dispose(); removed++; });
  });
  return removed;
}

const PYL = [new THREE.Group(), new THREE.Group()];
const pylonTop = [36, 44];
function buildPylons() {
  /* painted surfaces: concrete, corrugated steel, barn boards, roofing, siding (canvas textures, sized for close-up views) */
  const rnd = mulberry(4242), TS = ULTRA ? 2 : 1;
  const ctex = (w, h, draw, rep, srgb = true) => { const c = cvs(w * TS, h * TS), x = c.getContext('2d'); x.scale(TS, TS); draw(x, w, h); const t = new THREE.CanvasTexture(c); if (srgb) t.encoding = THREE.sRGBEncoding; t.anisotropy = maxA; t.wrapS = t.wrapT = THREE.RepeatWrapping; if (rep) t.repeat.set(rep[0], rep[1]); return t; };
  const speck = (x, w, h, n, dark, a) => { for (let i = 0; i < n; i++) { const v = dark ? 0 : 255; x.fillStyle = `rgba(${v},${v},${v},${(a * rnd()).toFixed(3)})`; const s = 0.6 + rnd() * 2.2; x.fillRect(rnd() * w, rnd() * h, s, s); } };
  const concDraw = (x, w, h) => {
    x.fillStyle = '#d3cdc0'; x.fillRect(0, 0, w, h); speck(x, w, h, 9000, true, 0.10); speck(x, w, h, 5000, false, 0.12);
    for (let y = 18; y < h; y += 22 + rnd() * 6) { x.fillStyle = `rgba(80,70,60,${0.06 + rnd() * 0.06})`; x.fillRect(0, y, w, 1.2); } // slip-form lifts
    for (let i = 0; i < 70; i++) { const sx = rnd() * w, len = 60 + rnd() * 380, g = x.createLinearGradient(0, 0, 0, len); g.addColorStop(0, 'rgba(70,62,52,.22)'); g.addColorStop(1, 'rgba(70,62,52,0)'); x.fillStyle = g; x.fillRect(sx, 0, 1.5 + rnd() * 5, len); } // rain streaks
    const g = x.createLinearGradient(0, h * 0.86, 0, h); g.addColorStop(0, 'rgba(110,92,64,0)'); g.addColorStop(1, 'rgba(110,92,64,.45)'); x.fillStyle = g; x.fillRect(0, h * 0.86, w, h * 0.14); // dust at the base
  };
  const corrDraw = col => (x, w, h) => {
    x.fillStyle = col; x.fillRect(0, 0, w, h);
    for (let u = 0; u < w; u += 8) { const g = x.createLinearGradient(u, 0, u + 8, 0); g.addColorStop(0, 'rgba(255,255,255,.18)'); g.addColorStop(0.5, 'rgba(0,0,0,.16)'); g.addColorStop(1, 'rgba(255,255,255,.18)'); x.fillStyle = g; x.fillRect(u, 0, 8, h); }
    for (let y = 0; y < h; y += 64) { x.fillStyle = 'rgba(0,0,0,.18)'; x.fillRect(0, y, w, 1.5); }
    speck(x, w, h, 2500, true, 0.08); for (let i = 0; i < 40; i++) { x.fillStyle = `rgba(120,70,30,${0.08 + rnd() * 0.12})`; x.fillRect(rnd() * w, rnd() * h, 2 + rnd() * 6, 6 + rnd() * 30); }
  };
  const corrBump = (x, w, h) => { for (let u = 0; u < w; u += 8) { const g = x.createLinearGradient(u, 0, u + 8, 0); g.addColorStop(0, '#000'); g.addColorStop(0.5, '#fff'); g.addColorStop(1, '#000'); x.fillStyle = g; x.fillRect(u, 0, 8, h); } };
  const boardDraw = (x, w, h) => {
    x.fillStyle = '#93281f'; x.fillRect(0, 0, w, h);
    for (let u = 0; u < w; u += 16) { x.fillStyle = `rgba(${rnd() < 0.5 ? 0 : 255},0,0,${0.04 + rnd() * 0.06})`; x.fillRect(u, 0, 16, h); x.fillStyle = 'rgba(0,0,0,.35)'; x.fillRect(u, 0, 1.6, h); x.fillStyle = 'rgba(255,255,255,.06)'; x.fillRect(u + 1.6, 0, 1, h); }
    speck(x, w, h, 4000, true, 0.12); for (let i = 0; i < 60; i++) { x.fillStyle = `rgba(210,190,170,${0.05 + rnd() * 0.08})`; x.fillRect(rnd() * w, rnd() * h, 1 + rnd() * 3, 4 + rnd() * 18); } // weathered paint
  };
  const roofDraw = col => (x, w, h) => { x.fillStyle = col; x.fillRect(0, 0, w, h); for (let u = 0; u < w; u += 24) { x.fillStyle = 'rgba(255,255,255,.22)'; x.fillRect(u, 0, 2, h); x.fillStyle = 'rgba(0,0,0,.25)'; x.fillRect(u + 2, 0, 1.5, h); } speck(x, w, h, 3000, true, 0.1); };
  const sidingDraw = (x, w, h) => { x.fillStyle = '#eef0ee'; x.fillRect(0, 0, w, h); for (let y = 0; y < h; y += 10) { const g = x.createLinearGradient(0, y, 0, y + 10); g.addColorStop(0, 'rgba(0,0,0,.16)'); g.addColorStop(0.25, 'rgba(0,0,0,0)'); x.fillStyle = g; x.fillRect(0, y, w, 10); } speck(x, w, h, 1500, true, 0.05); };
  const concT = ctex(512, 1024, concDraw, [2, 1]), concTop = ctex(256, 256, concDraw, [2, 1]);
  const corrT = ctex(256, 256, corrDraw('#a7adb3'), [4, 2]), corrB = ctex(256, 256, corrBump, [4, 2], false);
  const binT = ctex(256, 256, corrDraw('#c3c8cc'), [8, 2]), binB = ctex(256, 256, corrBump, [8, 2], false);
  const boardT = ctex(512, 256, boardDraw, [2, 1]), roofT = ctex(256, 256, roofDraw('#5d646b'), [3, 1]), roofH = ctex(256, 256, roofDraw('#4a423b'), [3, 1]), sideT = ctex(256, 256, sidingDraw, [2, 1]);
  const M = (o) => new THREE.MeshStandardMaterial(Object.assign({ roughness: 0.8, metalness: 0 }, o));
  const conc = M({ map: concT, color: 0xc4beb2, roughness: 0.92, envMapIntensity: 0.6 }), concD = M({ map: concTop, color: 0xb8b2a6, roughness: 0.92, envMapIntensity: 0.6 });
  const corr = M({ map: corrT, bumpMap: corrB, bumpScale: 0.06, roughness: 0.45, metalness: 0.55 }), bin = M({ map: binT, bumpMap: binB, bumpScale: 0.06, roughness: 0.4, metalness: 0.6 });
  const barnM = M({ map: boardT, roughness: 0.85 }), roofM = M({ map: roofT, roughness: 0.6, metalness: 0.35, envMapIntensity: 0.5 }), roofHM = M({ map: roofH, roughness: 0.92, envMapIntensity: 0.4 }), sideM = M({ map: sideT, roughness: 0.7 });
  const trim = M({ color: 0xf2efe6, roughness: 0.6 }), dark = M({ color: 0x1d2228, roughness: 0.3, metalness: 0.2 }), red = M({ color: 0x9c2a22, roughness: 0.7 });
  const white = M({ color: 0xf4f6f7, roughness: 0.32, metalness: 0.15 }), steel = M({ color: 0x7c8590, roughness: 0.4, metalness: 0.7 }), blue = M({ color: 0x2f6fae, roughness: 0.4, metalness: 0.15 });
  const mesh = (geo, mat, pos, rot) => { const m = new THREE.Mesh(geo, mat); if (pos) m.position.set(...pos); if (rot) m.rotation.set(...rot); return m; };
  const rod = (g, a, b, r, mat) => { const A = new THREE.Vector3(...a), B = new THREE.Vector3(...b), d = B.clone().sub(A), m = mesh(new THREE.CylinderGeometry(r, r, d.length(), 8), mat); m.position.copy(A).add(B).multiplyScalar(0.5); m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()); g.add(m); return m; };
  const ladder = (g, x0, z0, y0, y1, nx, nz, w = 0.5) => { const ox = -nz * w / 2, oz = nx * w / 2; rod(g, [x0 + ox, y0, z0 + oz], [x0 + ox, y1, z0 + oz], 0.05, steel); rod(g, [x0 - ox, y0, z0 - oz], [x0 - ox, y1, z0 - oz], 0.05, steel); for (let y = y0 + 0.3; y < y1; y += 0.35) rod(g, [x0 + ox, y, z0 + oz], [x0 - ox, y, z0 - oz], 0.025, steel); };
  const gable = (w, d, hgt) => { const s = new THREE.Shape(); s.moveTo(-w / 2, 0); s.lineTo(0, hgt); s.lineTo(w / 2, 0); s.lineTo(-w / 2, 0); const g = new THREE.ExtrudeGeometry(s, { depth: d, bevelEnabled: false }); g.translate(0, 0, -d / 2); return g; };
  const pad = (g, r, c) => { const m = new THREE.Mesh(new THREE.CircleGeometry(r, 64).rotateX(-PI / 2), new THREE.MeshStandardMaterial({ color: c, roughness: 1, envMapIntensity: 0.4, polygonOffset: true, polygonOffsetFactor: -2 })); m.position.y = 0.05; m.receiveShadow = true; g.add(m); };

  // Pylon 1: concrete grain elevator (three silos and a headhouse), red barn, steel bins, farmhouse
  { const g = PYL[0]; pad(g, 42, 0x968c74);
    for (let k = 0; k < 3; k++) {
      const sx = -4.5 + k * 8.6;
      g.add(mesh(new THREE.CylinderGeometry(4.2, 4.2, 30, 72, 1, true), conc, [sx, 15, 0]));
      g.add(mesh(new THREE.SphereGeometry(4.2, 72, 18, 0, 2 * PI, 0, PI / 2), concD, [sx, 30, 0]));
      g.add(mesh(new THREE.TorusGeometry(4.22, 0.12, 6, 72), conc, [sx, 30, 0], [PI / 2, 0, 0]));
      g.add(mesh(new THREE.CylinderGeometry(0.55, 0.55, 0.5, 16), steel, [sx, 34.3, 0])); // roof hatch
    }
    g.add(mesh(new THREE.BoxGeometry(6, 8, 6), corr, [4.1, 34, 0])); g.add(mesh(new THREE.BoxGeometry(6.6, 0.4, 6.6), steel, [4.1, 38.2, 0]));
    g.add(mesh(new THREE.BoxGeometry(14.4, 1.1, 1.6), steel, [0, 34.9, 0])); // gallery across the silo tops
    for (let k = 0; k < 3; k++) rod(g, [4.1, 33, 2.6], [-4.5 + k * 8.6, 34.2, 1.2], 0.18, steel); // spouts
    ladder(g, -8.75, 0, 0.3, 30, -1, 0, 0.55);
    for (let y = 3; y < 30; y += 1.6) g.add(mesh(new THREE.TorusGeometry(0.45, 0.04, 4, 16, PI), steel, [-9.2, y, 0], [PI / 2, 0, PI / 2])); // ladder cage
    g.add(mesh(new THREE.BoxGeometry(5, 5, 5), corr, [10, 2.5, -7])); rod(g, [10, 5, -7], [4.1, 31, -2.8], 0.45, steel); // dump shed and leg
    // red barn with gable roof, white trim and doors
    const barn = new THREE.Group(); barn.position.set(-6, 0, 20); g.add(barn);
    barn.add(mesh(new THREE.BoxGeometry(18, 9, 12), barnM, [0, 4.5, 0]));
    const gb = mesh(gable(12, 18, 4.6), barnM, [0, 9, 0], [0, PI / 2, 0]); barn.add(gb);
    const rl = mesh(new THREE.BoxGeometry(18.8, 0.25, 7.6), roofM, [0, 11.35, -3.05], [-Math.atan2(4.6, 6), 0, 0]), rr2 = rl.clone(); rr2.position.z = 3.05; rr2.rotation.x = Math.atan2(4.6, 6); barn.add(rl, rr2);
    [[-9.02, 0], [9.02, 0]].forEach(([dx]) => { const dr = new THREE.Group(); dr.position.set(dx, 0, 0); barn.add(dr);
      dr.add(mesh(new THREE.BoxGeometry(0.12, 6, 5), barnM, [0, 3, 0])); [[0, 0.15, 0, 5.4], [0, 6, 0, 5.4]].forEach(q => dr.add(mesh(new THREE.BoxGeometry(0.2, 0.3, q[3]), trim, [0, q[1] === 0.15 ? 0.15 : 6, 0])));
      [-2.6, 2.6].forEach(z => dr.add(mesh(new THREE.BoxGeometry(0.2, 6, 0.3), trim, [0, 3, z]))); const L = Math.hypot(6, 5.2), a = Math.atan2(6, 5.2);
      dr.add(mesh(new THREE.BoxGeometry(0.2, 0.28, L), trim, [0, 3, 0], [a, 0, 0])); dr.add(mesh(new THREE.BoxGeometry(0.2, 0.28, L), trim, [0, 3, 0], [-a, 0, 0])); });
    [[-9, 6], [9, 6], [-9, -6], [9, -6]].forEach(([x0, z0]) => barn.add(mesh(new THREE.BoxGeometry(0.35, 9, 0.35), trim, [x0, 4.5, z0])));
    for (let k = 0; k < 4; k++) barn.add(mesh(new THREE.BoxGeometry(1.2, 1.2, 0.12), dark, [-6 + k * 4, 6.6, 6.03]));
    barn.add(mesh(new THREE.BoxGeometry(1.4, 1.8, 1.4), roofM, [0, 14.4, 0])); barn.add(mesh(new THREE.ConeGeometry(1.2, 1.2, 4), roofM, [0, 15.9, 0], [0, PI / 4, 0])); // cupola
    // two corrugated steel bins with conical roofs
    [[18, -6, 3.6], [18, 3, 3.2]].forEach(([bx, bz, r]) => { g.add(mesh(new THREE.CylinderGeometry(r, r, 9, 48, 1, true), bin, [bx, 4.5, bz])); g.add(mesh(new THREE.ConeGeometry(r * 1.06, r * 0.7, 48, 1, true), bin, [bx, 9 + r * 0.35, bz])); g.add(mesh(new THREE.CylinderGeometry(0.5, 0.5, 0.6, 12), steel, [bx, 9.3 + r * 0.7, bz])); ladder(g, bx - r - 0.1, bz, 0.3, 9, -1, 0, 0.45); });
    // farmhouse with siding, shingle roof, windows, porch and chimney
    const hs = new THREE.Group(); hs.position.set(20, 0, 18); g.add(hs);
    hs.add(mesh(new THREE.BoxGeometry(12, 6, 9), sideM, [0, 3, 0])); hs.add(mesh(gable(9, 12, 3.4), sideM, [0, 6, 0], [0, PI / 2, 0]));
    const hrl = mesh(new THREE.BoxGeometry(12.8, 0.22, 5.9), roofHM, [0, 7.8, -2.3], [-Math.atan2(3.4, 4.5), 0, 0]), hrr = hrl.clone(); hrr.position.z = 2.3; hrr.rotation.x = Math.atan2(3.4, 4.5); hs.add(hrl, hrr);
    for (let k = 0; k < 4; k++) [4.52, -4.52].forEach(z => { hs.add(mesh(new THREE.BoxGeometry(1.1, 1.5, 0.08), dark, [-4.4 + k * 2.9, 3.6, z])); hs.add(mesh(new THREE.BoxGeometry(1.4, 0.16, 0.14), trim, [-4.4 + k * 2.9, 2.75, z])); });
    hs.add(mesh(new THREE.BoxGeometry(1.1, 2.3, 0.1), M({ color: 0x5a3a28 }), [0, 1.15, 4.53]));
    hs.add(mesh(new THREE.BoxGeometry(8, 0.2, 2.4), trim, [0, 0.1, 5.7])); hs.add(mesh(new THREE.BoxGeometry(8.4, 0.18, 2.8), roofHM, [0, 3, 5.8], [0.12, 0, 0])); [-3.8, 3.8].forEach(x0 => hs.add(mesh(new THREE.CylinderGeometry(0.1, 0.1, 2.9, 8), trim, [x0, 1.5, 6.8])));
    hs.add(mesh(new THREE.BoxGeometry(1.2, 4, 1.2), red, [4, 8, -1])); g.userData.chimney = new THREE.Vector3(24, 10.2, 17);
  }
  // Pylon 2: steel water tower with legs, cross bracing, catwalk and ladder
  { const g = PYL[1]; pad(g, 30, 0x8f8a74);
    const tank = mesh(new THREE.SphereGeometry(8, 96, 48), white, [0, 38, 0]); tank.scale.y = 0.78; g.add(tank);
    g.add(mesh(new THREE.CylinderGeometry(8.02, 8.02, 1.1, 96, 1, true), blue, [0, 38.2, 0])); // painted band
    g.add(mesh(new THREE.ConeGeometry(3, 2.5, 48), steel, [0, 45.4, 0])); g.add(mesh(new THREE.SphereGeometry(0.35, 12, 8), steel, [0, 46.8, 0]));
    const legs = []; for (let k = 0; k < 4; k++) { const a = k * PI / 2 + PI / 4, top = [Math.cos(a) * 5.0, 33, Math.sin(a) * 5.0], bot = [Math.cos(a) * 7.4, 0, Math.sin(a) * 7.4]; legs.push([top, bot]); rod(g, top, bot, 0.5, steel); g.add(mesh(new THREE.CylinderGeometry(0.9, 1.1, 0.6, 16), M({ color: 0xbdb8ad, roughness: 0.95 }), [bot[0], 0.3, bot[2]])); }
    const at = (L, f) => L[0].map((v, i) => v + (L[1][i] - v) * f);
    for (let k = 0; k < 4; k++) { const A = legs[k], B = legs[(k + 1) % 4]; [0.12, 0.5].forEach((f, j) => { const f2 = j ? 0.88 : 0.5; rod(g, at(A, f), at(B, f2), 0.07, steel); rod(g, at(B, f), at(A, f2), 0.07, steel); rod(g, at(A, f), at(B, f), 0.12, steel); }); }
    g.add(mesh(new THREE.CylinderGeometry(1.1, 1.1, 33, 24), steel, [0, 16.5, 0])); // riser
    g.add(mesh(new THREE.TorusGeometry(7.3, 0.25, 8, 96), steel, [0, 34.4, 0], [PI / 2, 0, 0])); g.add(mesh(new THREE.RingGeometry(6.6, 7.6, 96), M({ color: 0x6c747c, roughness: 0.6, metalness: 0.6, side: THREE.DoubleSide }), [0, 34.3, 0], [-PI / 2, 0, 0]));
    g.add(mesh(new THREE.TorusGeometry(7.6, 0.05, 4, 96), steel, [0, 35.4, 0], [PI / 2, 0, 0])); for (let k = 0; k < 40; k++) { const a = k / 40 * 2 * PI; rod(g, [Math.cos(a) * 7.6, 34.4, Math.sin(a) * 7.6], [Math.cos(a) * 7.6, 35.4, Math.sin(a) * 7.6], 0.04, steel); } // catwalk rail
    ladder(g, 7.7, 0, 1, 34.3, 1, 0, 0.5);
    g.add(mesh(new THREE.BoxGeometry(8, 4, 6), corr, [14, 2, 8])); g.add(mesh(new THREE.BoxGeometry(8.4, 0.25, 6.4), roofM, [14, 4.1, 8]));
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
    if (k < M - 1) { const a = k * 2, b = (k + 1) * 2; ti.push(a, a + 1, b, a + 1, b + 1, b); }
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
const YOKES = []; // the two control wheels (groups hinged at the panel); turned and pulled from the flight data
const YOKE_X = 0.55, YOKE_ROLL = 75 * D2R, YOKE_PULL = 0.09; // full wheel travel about ±75°, full pull 9 cm (as in the trainer)
// Yoke from the flight path: aileron to change bank (roll rate), back pressure for the load factor in the turn and to
// start a climb; centred once the bank is set (AFH: ailerons near neutral in a steady medium-banked turn).
function yokeFor(i) {
  const S = SIM.S, N = SIM.N, k = Math.max(1, Math.round(0.6 / DT)), a = S[Math.max(0, i - k)], b = S[Math.min(N - 1, i + k)], q = S[i];
  const span = (Math.min(N - 1, i + k) - Math.max(0, i - k)) * DT || 1;
  const rollRate = (b.phi - a.phi) / span * R2D;                  // deg/s, + = rolling right
  const roll = Math.max(-1, Math.min(1, rollRate / 30));          // a 15°/s roll-in takes about half the wheel travel
  const n = 1 / Math.cos(q.phi), dvs = ((b.vs || 0) - (a.vs || 0)) / span; // fpm per second
  const pull = Math.max(-0.2, Math.min(0.6, (n - 1) * 2 + Math.max(-0.06, Math.min(0.06, dvs / 2500))));
  return { roll, pull };
}
function poseYokes(q) {
  if (!YOKES.length || !SIM) return;
  const y = yokeFor(Math.min(SIM.N - 1, q.i)), sm = (v, w, f) => v + (w - v) * f, F = playing && !cmpOn() ? 0.25 : 1;
  YOKES.forEach(g => { const u = g.userData; u.r = u.r === undefined ? y.roll : sm(u.r, y.roll, F); u.p = u.p === undefined ? y.pull : sm(u.p, y.pull, F);
    g.rotation.x = u.r * YOKE_ROLL; g.position.x = YOKE_X - u.p * YOKE_PULL; });
}
// pilot's eyes and the wingtip centres, from the 172 model (the tip's mid-chord is within 12 cm of abeam the eyes)
const EYE = { L: new THREE.Vector3(0, 0.3, -0.27), R: new THREE.Vector3(0, 0.3, 0.27) };
const TIP = { L: new THREE.Vector3(0, 0.68, -5.5), R: new THREE.Vector3(0, 0.68, 5.5) };
const seatFor = () => P.seat;
const useTip = () => P.ref === 'tip' && P.mode !== 'lab';
function refDirBody(s) { // the reference line in airplane axes, toward the pylon side s
  if (!useTip()) return new THREE.Vector3(0, 0, s);
  return TIP[s > 0 ? 'R' : 'L'].clone().sub(EYE[seatFor(s)]).normalize();
}
function refElev(s) { const d = refDirBody(s); return Math.atan2(d.y, Math.abs(d.z)); }
/* Instrument drawing kit: the panel artwork from the Cessna 172 Trainer, with the flight instruments taking live values.
   Coordinates are the panel's logical layout (1024 x 480); angles are degrees clockwise from 12 o'clock. */
function panelKit(x) {
 const D = D2R;
 const T=(t,px,py,sz,col)=>{x.fillStyle=col||'#d9dde2';x.font=`600 ${sz||8}px Arial,sans-serif`;x.textAlign='center';x.textBaseline='middle';x.fillText(t,px,py);};
 const rr=(px,py,w,h,r,f)=>{x.beginPath();x.moveTo(px+r,py);x.arcTo(px+w,py,px+w,py+h,r);x.arcTo(px+w,py+h,px,py+h,r);x.arcTo(px,py+h,px,py,r);x.arcTo(px,py,px+w,py,r);x.closePath();x.fillStyle=f;x.fill();};
 const arc=(cx,cy,r,a0,a1,col,w)=>{x.beginPath();x.arc(cx,cy,r,a0*D,a1*D);x.strokeStyle=col;x.lineWidth=w;x.stroke();};
 /* instrument faces: angles are degrees clockwise from 12 o'clock */
 const pt=(cx,cy,R,a)=>[cx+Math.sin(a*D)*R,cy-Math.cos(a*D)*R],WH='#f4f4f4',GY='#d0d3d7',GN='#2fbf5f';
 const tk=(cx,cy,r0,r1,a,w,col)=>{const p=pt(cx,cy,r0,a),q=pt(cx,cy,r1,a);x.strokeStyle=col||WH;x.lineWidth=w;x.beginPath();x.moveTo(p[0],p[1]);x.lineTo(q[0],q[1]);x.stroke();};
 const nm=(t,cx,cy,R,a,sz,col)=>{const p=pt(cx,cy,R,a);T(t,p[0],p[1]+.4,sz,col||WH);};
 const ar=(cx,cy,R,a0,a1,col,w)=>arc(cx,cy,R,a0-90,a1-90,col,w);
 const dot=(cx,cy,r,f)=>{x.beginPath();x.arc(cx,cy,r,0,7);x.fillStyle=f;x.fill();};
 const ndl=(cx,cy,a,len,w,col,tail)=>{x.save();x.translate(cx,cy);x.rotate(a*D);x.shadowColor='rgba(0,0,0,.65)';x.shadowBlur=3;x.shadowOffsetY=1.5;x.fillStyle=col||'#fff';x.beginPath();x.moveTo(-w,0);x.lineTo(-w*.35,-len);x.lineTo(0,-len-w);x.lineTo(w*.35,-len);x.lineTo(w,0);x.lineTo(w*.6,tail||0);x.lineTo(-w*.6,tail||0);x.closePath();x.fill();x.restore();};
 const hub=(cx,cy,r)=>{dot(cx,cy,r,'#1a1c1f');dot(cx,cy,r*.45,'#6b7178');};
 const face=(cx,cy,r)=>{dot(cx,cy,r+7,'#070808');dot(cx,cy,r+3,'#26292d');const g=x.createRadialGradient(cx,cy-r*.3,r*.1,cx,cy,r);g.addColorStop(0,'#1c1e21');g.addColorStop(1,'#08090a');dot(cx,cy,r,g);};
 const glass=(cx,cy,r)=>{const g=x.createLinearGradient(cx-r,cy-r,cx+r*.3,cy+r*.3);g.addColorStop(0,'rgba(255,255,255,.14)');g.addColorStop(.45,'rgba(255,255,255,.02)');g.addColorStop(1,'rgba(255,255,255,0)');dot(cx,cy,r,g);};
 /* airspeed: 172N markings */
 const asi=(cx,cy,r,kt=31)=>{face(cx,cy,r);const A=v=>30+(v-40)/160*290;ar(cx,cy,r-3,A(41),A(85),WH,3);ar(cx,cy,r-7.5,A(47),A(127),GN,4);ar(cx,cy,r-7.5,A(127),A(158),'#f2c230',4);tk(cx,cy,r-12,r-1,A(158),2.6,'#e5343a');
  for(let v=40;v<=200;v+=5)tk(cx,cy,v%10?r-14:r-17,r-10,A(v),v%10?.8:1.4);for(let v=40;v<=200;v+=20)nm(String(v),cx,cy,r-23,A(v),6.2);T('AIRSPEED',cx,cy-r*.26,4.2,GY);T('KNOTS',cx,cy+r*.28,4.2,GY);ndl(cx,cy,A(clamp(kt,31,205)),r-12,2.6,'#fff',6);hub(cx,cy,4.5);glass(cx,cy,r);};
 /* three-pointer altimeter with a Kollsman window */
 const alt=(cx,cy,r,ft=1180)=>{const a10=ft/10000*36,a1=ft/1000*36,a100=(ft%1000)*.36;face(cx,cy,r);for(let i=0;i<50;i++)tk(cx,cy,i%5?r-7:r-10,r-2,i*7.2,i%5?.8:1.6);for(let i=0;i<10;i++)nm(String(i),cx,cy,r-17,i*36,7.6);
  rr(cx+r*.38,cy-4,r*.4,8,1.2,'#000');x.strokeStyle='#777';x.lineWidth=.5;x.strokeRect(cx+r*.38,cy-4,r*.4,8);T('29.92',cx+r*.58,cy+.3,4.6,WH);T('ALT',cx,cy-r*.4,4.4,GY);T('100 FT',cx,cy+r*.42,3.4,GY);
  tk(cx,cy,0,r-7,a10,.9);{const q=pt(cx,cy,r-6,a10);x.save();x.translate(q[0],q[1]);x.rotate(a10*D);x.translate(-q[0],-q[1]);x.fillStyle=WH;x.beginPath();x.moveTo(q[0],q[1]-3.5);x.lineTo(q[0]-2.4,q[1]+2);x.lineTo(q[0]+2.4,q[1]+2);x.fill();x.restore();}
  ndl(cx,cy,a1,r*.5,3.8,WH,5);ndl(cx,cy,a100,r-11,2.2,'#fff',7);hub(cx,cy,4);glass(cx,cy,r);dot(cx-r*.95,cy+r*.95,5,'#17191c');};
 const vsi=(cx,cy,r,fpm=0)=>{face(cx,cy,r);const A=v=>270+v/20*172;for(let v=-20;v<=20;v++)if(Math.abs(v)<=10||v%5===0)tk(cx,cy,v%5?r-7:r-10,r-2,A(v),v%5?.8:1.5);
  [5,10,15].forEach(v=>{nm(String(v),cx,cy,r-17,A(v),6.6);nm(String(v),cx,cy,r-17,A(-v),6.6);});nm('20',cx,cy,r-15,90,6.6);nm('0',cx,cy,r-16,270,6.6);
  T('UP',cx-r*.3,cy-r*.3,4.4,WH);T('DN',cx-r*.3,cy+r*.3,4.4,WH);T('VERTICAL SPEED',cx+r*.16,cy-r*.2,3.2,GY);T('100 FT PER MIN',cx+r*.16,cy+r*.2,3.2,GY);ndl(cx,cy,A(clamp(fpm/100,-20,20)),r-11,2.4,'#fff',6);hub(cx,cy,4.2);glass(cx,cy,r);};
 const tc=(cx,cy,r,rate=0)=>{face(cx,cy,r);[-90,90].forEach(a=>{tk(cx,cy,r-9,r-1,a,3);tk(cx,cy,r-9,r-1,a+(a<0?-18:18),3);});T('L',cx-r*.68,cy+r*.47,6);T('R',cx+r*.68,cy+r*.47,6);T('D.C. ELEC',cx,cy-r*.6,3.4,GY);T('2 MIN',cx,cy+r*.3,3.6,GY);
  x.strokeStyle='#e9e6d8';x.lineWidth=8;x.lineCap='round';x.beginPath();x.arc(cx,cy-r*.5,r*1.1,68*D,112*D);x.stroke();x.lineCap='butt';dot(cx,cy+r*.6,3.7,'#0a0a0a');x.strokeStyle='#222';x.lineWidth=.8;[-1,1].forEach(q=>{x.beginPath();x.moveTo(cx+q*4.6,cy+r*.6-4.5);x.lineTo(cx+q*4.6,cy+r*.6+4.5);x.stroke();});
  x.save();x.translate(cx,cy);x.rotate(clamp(rate/3,-1.6,1.6)*18*D);x.translate(-cx,-cy);x.shadowColor='rgba(0,0,0,.6)';x.shadowBlur=3;x.shadowOffsetY=1.5;x.fillStyle=WH;x.fillRect(cx-r*.62,cy-1.7,r*1.24,3.4);x.fillRect(cx-1.3,cy-r*.36,2.6,r*.3);x.fillRect(cx-r*.16,cy-r*.36,r*.32,2);dot(cx,cy,r*.13,WH);x.restore();
  T('TURN COORDINATOR',cx,cy+r*.86,3,GY);glass(cx,cy,r);};
 /* electronic attitude display (screen only): horizon and pitch ladder turn with the bank, roll scale fixed */
 const adi=(bank=0,pitch=0,kt=0,ft=1180)=>{const sx=137,sy=57,sw=82,sh=92,cx=sx+sw/2,cy=sy+sh*.48;x.save();x.beginPath();x.rect(sx,sy,sw,sh);x.clip();
  x.save();x.translate(cx,cy);x.rotate(-bank*D);x.translate(0,pitch*1.5);
  let g=x.createLinearGradient(0,-sh*.48,0,0);g.addColorStop(0,'#1456b8');g.addColorStop(1,'#4c9bea');x.fillStyle=g;x.fillRect(-130,-170,260,170);g=x.createLinearGradient(0,0,0,sh*.52);g.addColorStop(0,'#8a5524');g.addColorStop(1,'#54300f');x.fillStyle=g;x.fillRect(-130,0,260,170);
  x.strokeStyle='#fff';x.lineWidth=1;x.beginPath();x.moveTo(-130,0);x.lineTo(130,0);x.stroke();x.lineWidth=.8;[5,10,15,20,25,30].forEach(d=>[-1,1].forEach(q=>{const w=d%10?5:10,y=-q*d*1.5;x.beginPath();x.moveTo(-w,y);x.lineTo(w,y);x.stroke();if(!(d%10)){T(String(d),-w-5,y+.3,3.4,'#fff');T(String(d),w+5,y+.3,3.4,'#fff');}}));
  x.translate(0,-pitch*1.5);x.fillStyle='#fff';x.beginPath();x.moveTo(0,-29.5);x.lineTo(-2.6,-25);x.lineTo(2.6,-25);x.fill();x.restore();
  [0,10,20,30,45,60].forEach(d=>[-1,1].forEach(q=>tk(cx,cy,30,d%30?33:35,q*d,d%30?.7:1.1,'#fff')));ar(cx,cy,30,-60,60,'#fff',.7);x.fillStyle='#fff';x.beginPath();x.moveTo(cx,cy-31);x.lineTo(cx-2.4,cy-35);x.lineTo(cx+2.4,cy-35);x.fill();
  x.strokeStyle='#ffd23a';x.lineWidth=2.6;x.lineJoin='round';x.beginPath();x.moveTo(cx-20,cy);x.lineTo(cx-8,cy);x.lineTo(cx,cy+6);x.lineTo(cx+8,cy);x.lineTo(cx+20,cy);x.stroke();
  x.fillStyle='rgba(0,0,0,.5)';x.fillRect(sx,sy+10,15,sh-22);x.fillRect(sx+sw-17,sy+10,17,sh-22);x.strokeStyle='#fff';x.lineWidth=.6;for(let i=0;i<7;i++){const y=sy+14+i*11;x.beginPath();x.moveTo(sx+11,y);x.lineTo(sx+15,y);x.moveTo(sx+sw-17,y);x.lineTo(sx+sw-13,y);x.stroke();}
  x.fillStyle='#000';x.fillRect(sx,cy-5,15,10);x.fillRect(sx+sw-19,cy-5,19,10);x.strokeStyle='#fff';x.strokeRect(sx+.3,cy-5,14.7,10);x.strokeRect(sx+sw-19,cy-5,18.7,10);T(String(Math.round(kt)),sx+7.5,cy+.3,kt>=100?4.6:5.5,'#fff');T(String(Math.round(ft/10)*10),sx+sw-9.5,cy+.3,ft>=10000?4:5,'#fff');T('KT',sx+7.5,sy+5,3.2,'#fff');T('29.92',sx+sw-9.5,sy+sh-5,3.4,'#35d0e0');
  rr(cx-10,sy+sh-9,20,7,1,'rgba(0,0,0,.5)');dot(cx,sy+sh-5.5,2.4,'#fff');x.restore();};
 /* electronic HSI (screen only): the card turns with heading; heading bug and course 360 turn with it */
 const hsi=(hdg=0)=>{const sx=137,sy=185,sw=82,sh=92,cx=sx+sw/2,cy=sy+sh*.55;x.fillStyle='#030405';x.fillRect(sx,sy,sw,sh);x.save();x.beginPath();x.rect(sx,sy,sw,sh);x.clip();
  for(let i=0;i<72;i++)tk(cx,cy,i%2?28:26,30,i*5-hdg,i%6?.5:1,'#e8e8e8');['N','3','6','E','12','15','S','21','24','W','30','33'].forEach((t,i)=>nm(t,cx,cy,21.5,i*30-hdg,i%3?3.6:4.6,'#fff'));
  x.save();x.translate(cx,cy);x.rotate(-hdg*D);x.translate(-cx,-cy);x.fillStyle='#35d0e0';x.fillRect(cx-3.5,cy-33,7,3.2);
  x.strokeStyle='#e04bd0';x.lineWidth=2;x.beginPath();x.moveTo(cx,cy-17);x.lineTo(cx,cy-9);x.moveTo(cx,cy+9);x.lineTo(cx,cy+17);x.moveTo(cx+2.5,cy-8);x.lineTo(cx+2.5,cy+8);x.stroke();x.fillStyle='#e04bd0';x.beginPath();x.moveTo(cx,cy-20);x.lineTo(cx-3.2,cy-15);x.lineTo(cx+3.2,cy-15);x.fill();
  [-2,-1,1,2].forEach(i=>{x.strokeStyle='#e8e8e8';x.lineWidth=.6;x.beginPath();x.arc(cx+i*5,cy,1.1,0,7);x.stroke();});x.restore();
  x.fillStyle='#fff';x.beginPath();x.moveTo(cx,cy-30.5);x.lineTo(cx-2.5,cy-35);x.lineTo(cx+2.5,cy-35);x.fill();
  x.strokeStyle='#fff';x.lineWidth=1.2;x.beginPath();x.moveTo(cx,cy-3.5);x.lineTo(cx,cy+4);x.moveTo(cx-3.5,cy-.5);x.lineTo(cx+3.5,cy-.5);x.moveTo(cx-1.6,cy+3.2);x.lineTo(cx+1.6,cy+3.2);x.stroke();
  const h=((Math.round(hdg)%360)+360)%360||360;rr(cx-10,sy+1.5,20,8,1,'#000');x.strokeStyle='#fff';x.lineWidth=.5;x.strokeRect(cx-10,sy+1.5,20,8);T(String(h).padStart(3,'0')+'°',cx,sy+5.8,5,'#fff');T('GPS',sx+8,sy+6,3.6,'#e04bd0');T('ENR',sx+sw-8,sy+6,3.6,'#e04bd0');T('HDG 360',sx+14,sy+sh-4,3.4,'#35d0e0');T('CRS 360',sx+sw-14,sy+sh-4,3.4,'#e04bd0');x.restore();};
 return { T, rr, arc, pt, WH, GY, GN, tk, nm, ar, dot, ndl, hub, face, glass, asi, alt, vsi, tc, adi, hsi };
}
/* Instrument panel artwork, from the Cessna 172 Trainer (same drawing code), redrawn here at a higher resolution.
   Logical layout 1024 x 480; S = pixels per logical unit (the exported model carries S = 4). */
function panelCanvas(S) {
 const D = D2R, REG = 'N65KD', c = cvs(1024 * S, 463 * S), x = c.getContext('2d'); x.scale(S, 463 * S / 480);
 const { T, rr, arc, pt, WH, GY, GN, tk, nm, ar, dot, ndl, hub, face, glass, asi, alt, vsi, tc, adi, hsi } = panelKit(x);
 /* VOR/LOC indicator: rotating course card, needle, TO flag; gs adds the glideslope needle */
 const cdi=(cx,cy,r,gs)=>{face(cx,cy,r);for(let i=0;i<72;i++)tk(cx,cy,i%2?r-5:r-7,r-1,i*5,i%6?.6:1.1);['N','3','6','E','12','15','S','21','24','W','30','33'].forEach((t,i)=>nm(t,cx,cy,r-12,i*30,5));
  const ri=r-18;dot(cx,cy,ri,'#0c0d0f');x.strokeStyle='#3a3d42';x.lineWidth=.8;x.beginPath();x.arc(cx,cy,ri,0,7);x.stroke();
  for(let i=-2;i<=2;i++)if(i){dot(cx+i*ri*.3,cy,1.3,WH);if(gs)dot(cx,cy+i*ri*.3,1.3,WH);}x.strokeStyle=WH;x.lineWidth=.9;x.beginPath();x.arc(cx,cy,2.6,0,7);x.stroke();
  x.fillStyle=WH;x.beginPath();x.moveTo(cx+ri*.58,cy-ri*.62);x.lineTo(cx+ri*.8,cy-ri*.34);x.lineTo(cx+ri*.36,cy-ri*.34);x.fill();T(gs?'NAV 1':'NAV 2',cx,cy+ri*.6,3.4,GY);
  x.save();x.shadowColor='rgba(0,0,0,.6)';x.shadowBlur=2;x.shadowOffsetY=1;x.strokeStyle='#fff';x.lineWidth=1.7;x.beginPath();x.moveTo(cx+ri*.16,cy-ri*.88);x.lineTo(cx+ri*.16,cy+ri*.88);x.stroke();if(gs){x.beginPath();x.moveTo(cx-ri*.88,cy-ri*.1);x.lineTo(cx+ri*.88,cy-ri*.1);x.stroke();}x.restore();
  x.fillStyle='#f2c230';x.beginPath();x.moveTo(cx,cy-r+5);x.lineTo(cx-3,cy-r-1);x.lineTo(cx+3,cy-r-1);x.fill();glass(cx,cy,r);dot(cx-r*.98,cy+r*.98,5,'#17191c');T('OBS',cx-r*.98,cy+r*.98+.3,2.6,GY);};
 /* tachometer face; the needle is a moving part added below */
 const tach=(cx,cy,r)=>{face(cx,cy,r);const A=v=>225+v/35*270;ar(cx,cy,r-4,A(22),A(27),GN,4);tk(cx,cy,r-10,r-1,A(27),2.6,'#e5343a');for(let v=0;v<=35;v++)tk(cx,cy,v%5?r-11:r-14,r-7,A(v),v%5?.8:1.5);for(let v=0;v<=35;v+=5)nm(String(v),cx,cy,r-21,A(v),6.2);
  T('RPM',cx,cy-r*.34,5,GY);T('X 100',cx,cy-r*.2,3.4,GY);rr(cx-13,cy+r*.36,26,8,1,'#000');T('0274.3',cx,cy+r*.36+4.3,4.6,WH);T('HOURS',cx,cy+r*.36+12,3,GY);glass(cx,cy,r);};
 const gg=(cx,cy,r,o)=>{face(cx,cy,r);const A=v=>o.a0+(v-o.min)/(o.max-o.min)*(o.a1-o.a0);if(o.g)ar(cx,cy,r-4,A(o.g[0]),A(o.g[1]),GN,3.5);for(let v=o.min;v<=o.max+1e-6;v+=o.minor){const mj=Math.abs(v/o.major-Math.round(v/o.major))<1e-6;tk(cx,cy,mj?r-12:r-10,r-6,A(v),mj?1.4:.7);if(mj)nm(String(Math.round(v*10)/10),cx,cy,r*.56,A(v),o.fs||5.5);}
  T(o.t,cx,cy+r*.42,o.ts||4.2,GY);if(o.s)T(o.s,cx,cy+r*.6,3.2,GY);ndl(cx,cy,A(o.v),r-10,2,'#fff',5);hub(cx,cy,3.4);glass(cx,cy,r);};
 /* small engine and fuel gauges: needle pivots below the window */
 const sg=(px,py,lab,lo,hi,green,val)=>{const w=58,h=50,cx=px+w/2,cy=py+h+8,R=h+2,A=f=>-36+f*72;rr(px,py,w,h,3,'#070808');rr(px+2,py+2,w-4,h-4,2,'#111315');if(green)ar(cx,cy,R-7,A(green[0]),A(green[1]),GN,3);
  for(let i=0;i<=8;i++)tk(cx,cy,i%2?R-11:R-13,R-8.5,A(i/8),i%2?.7:1.3);tk(cx,cy,R-13,R-5,A(0),1.8,'#e5343a');T(lo,px+9,py+h-10,4.6);T(hi,px+w-9,py+h-10,4.6);
  x.save();x.beginPath();x.rect(px+2,py+2,w-4,h-4);x.clip();ndl(cx,cy,A(val),R-7,1.6,'#fff',0);x.restore();T(lab,cx,py+h+8,6.5,'#17191c');};
 x.fillStyle='#555a60';x.fillRect(0,0,1024,480);x.fillStyle='#16181b';x.fillRect(440,20,236,312);x.fillStyle='#a9adb2';x.fillRect(690,20,334,312);
 x.fillStyle='#0e0f11';x.fillRect(0,332,1024,148);x.fillStyle='#1b1d20';x.fillRect(0,0,1024,20);
 rr(262,163,56,14,2,'#0b0c0d');T(REG,290,170.4,8.5,WH);
 asi(70,105,46);tc(70,235,46);alt(290,105,46);vsi(290,235,46);dot(396,105,42,'#3f4348');dot(396,105,39,'#676c72');[45,135,225,315].forEach(a=>{const q=pt(396,105,33,a);dot(q[0],q[1],1.6,'#2a2d31');});dot(386,108,2.4,'#c8102e');rr(392,110,22,10,1,'#e8d44a');T('INOP',403,115.3,4,'#222');cdi(396,235,36,1);
 /* electronic attitude display: horizon, pitch ladder, roll scale, speed and altitude tapes */
 rr(132,52,92,108,7,'#0b0c0d');T('GARMIN',178,54.8,2.8,'#b9bfc6');adi();dot(217,153,4.5,'#1d1f22');dot(217,153,2.2,'#4a4e54');
 /* electronic HSI: compass rose, course needle with deviation bar, heading bug */
 rr(132,180,92,108,7,'#0b0c0d');T('GARMIN',178,182.8,2.8,'#b9bfc6');hsi();dot(217,281,4.5,'#1d1f22');dot(217,281,2.2,'#4a4e54');
 /* radio stack: audio panel, GTN 650, nav/com 2, transponder, autopilot */
 for(let i=0;i<8;i++)dot(462+i*27,10,5,'#2a2d31');
 rr(448,26,220,36,3,'#0a0b0c');[['#f4f4f4','A'],['#3aa0ff','O'],['#f2c230','M']].forEach((q,i)=>{dot(458+i*9,35,3,q[0]);T(q[1],458+i*9,35.3,3,'#111');});T('MKR',467,43,2.8,GY);dot(462,53,4,'#2a2d31');
 ['COM1','COM2','NAV1','NAV2','MKR','DME','ADF'].forEach((t,i)=>{rr(490+i*24.5,30,19,10,1.5,i===0?'#2c3035':'#22262b');T(t,499.5+i*24.5,35.3,3.2,'#e8e8e8');dot(506+i*24.5,31.8,.9,i===0||i===2?'#58e07c':'#333');});
 ['MIC1','MIC2','SPKR','PILOT','CREW','PA','TEST'].forEach((t,i)=>{rr(490+i*24.5,46,19,10,1.5,i===0?'#2c3035':'#22262b');T(t,499.5+i*24.5,51.3,3.2,'#e8e8e8');dot(506+i*24.5,47.8,.9,i===0?'#58e07c':'#333');});
 {const gx=448,gy=96,gw=220,gh=100,sx=gx+24,sy=gy+10,sw=160,sh=84;rr(gx,gy,gw,gh,4,'#1c1e21');rr(gx+1.5,gy+1.5,gw-3,gh-3,3,'#0d0e10');T('GARMIN',gx+gw/2,gy+5.6,4,'#b9bfc6');T('GTN 650',gx+201,gy+5.6,3.2,'#8a9098');
  dot(gx+12,gy+22,7,'#2a2d31');dot(gx+12,gy+22,4.5,'#3a3d42');tk(gx+12,gy+22,1,4.5,-30,.8,'#e8e8e8');T('VOL',gx+12,gy+34,2.8,GY);dot(gx+12,gy+42,1.6,'#3a2f2f');rr(gx+8,gy+50,8,36,1.5,'#050506');
  x.fillStyle='#000';x.fillRect(sx-1,sy-1,sw+2,sh+2);x.save();x.beginPath();x.rect(sx,sy,sw,sh);x.clip();
  /* frequency bar */
  x.fillStyle='#141a21';x.fillRect(sx,sy,sw,19);x.fillStyle='#000';x.fillRect(sx+80,sy,1,19);T('COM',sx+8,sy+5,3,'#9fb4c8');T('Vol',sx+8,sy+13,2.8,'#9fb4c8');T('122.800',sx+31,sy+6,5.6,'#58e07c');rr(sx+50,sy+2,29,15,1.5,'#0a2a3a');x.strokeStyle='#35d0e0';x.lineWidth=.6;x.strokeRect(sx+50,sy+2,29,15);T('STBY',sx+64.5,sy+5.5,2.6,'#9fd8e8');T('118.300',sx+64.5,sy+12,4.8,'#35d0e0');
  T('NAV',sx+88,sy+5,3,'#9fb4c8');T('113.00',sx+108,sy+6,5.6,'#58e07c');T('STBY',sx+142,sy+5.5,2.6,'#c9cdd2');T('110.30',sx+142,sy+12,4.8,'#f4f4f4');T('122.800 Active',sx+31,sy+14,2.6,'#9fb4c8');
  /* map page */
  const my=sy+19,mh=sh-19-12,mx=sx+18,mw=sw-18;x.fillStyle='#000';x.fillRect(sx,my,sw,mh);x.fillStyle='#10151b';x.fillRect(sx,my,18,mh);['Map','Tfc','Ter'].forEach((t,i)=>{rr(sx+1.5,my+2+i*17.5,15,15,1.5,i?'#1b222b':'#24506e');T(t,sx+9,my+9.8+i*17.5,3.2,'#e8e8e8');});
  x.fillStyle='#0c2a16';x.beginPath();x.moveTo(mx,my+30);x.lineTo(mx+30,my+18);x.lineTo(mx+62,my+26);x.lineTo(mx+90,my+10);x.lineTo(mx+mw,my+16);x.lineTo(mx+mw,my+mh);x.lineTo(mx,my+mh);x.fill();x.fillStyle='#143a1e';x.beginPath();x.moveTo(mx+40,my+mh);x.lineTo(mx+70,my+34);x.lineTo(mx+110,my+40);x.lineTo(mx+mw,my+30);x.lineTo(mx+mw,my+mh);x.fill();
  x.fillStyle='#123a66';x.beginPath();x.ellipse(mx+28,my+14,16,6,.3,0,7);x.fill();x.strokeStyle='#5a5f66';x.lineWidth=.6;x.beginPath();x.moveTo(mx,my+44);x.lineTo(mx+50,my+36);x.lineTo(mx+96,my+46);x.lineTo(mx+mw,my+38);x.stroke();
  x.strokeStyle='#8fd1ff';x.lineWidth=.5;x.setLineDash([1.5,1.5]);x.beginPath();x.arc(mx+104,my+20,17,0,7);x.stroke();x.setLineDash([]);
  x.strokeStyle='#fff';x.lineWidth=1.4;x.beginPath();x.moveTo(mx+12,my+mh-4);x.lineTo(mx+62,my+34);x.stroke();x.strokeStyle='#e04bd0';x.lineWidth=1.8;x.beginPath();x.moveTo(mx+62,my+34);x.lineTo(mx+104,my+20);x.stroke();
  dot(mx+104,my+20,2.6,'#35d0e0');dot(mx+104,my+20,1.1,'#000');T('DEST',mx+116,my+15,3.2,'#35d0e0');x.fillStyle='#fff';x.beginPath();x.moveTo(mx+62,my+31);x.lineTo(mx+65,my+35);x.lineTo(mx+59,my+35);x.fill();T('WPT1',mx+52,my+30,3,'#fff');
  x.save();x.translate(mx+70,my+31.5);x.rotate(72*D);x.fillStyle='#fff';x.strokeStyle='#000';x.lineWidth=.4;x.beginPath();x.moveTo(0,-4.5);x.lineTo(3.4,3.2);x.lineTo(0,1.6);x.lineTo(-3.4,3.2);x.closePath();x.fill();x.stroke();x.restore();
  [[mx+2,my+2,'DIS','18.4 NM'],[mx+mw-30,my+2,'DTK','072°'],[mx+2,my+mh-13,'GS','0 KT'],[mx+mw-30,my+mh-13,'ETE','--:--']].forEach(q=>{rr(q[0],q[1],28,11,1,'rgba(8,12,18,.82)');T(q[2],q[0]+6,q[1]+3.5,2.6,'#9fb4c8');T(q[3],q[0]+15,q[1]+7.6,3.6,'#e04bd0');});T('N↑',mx+mw/2+26,my+5,3.2,'#fff');T('10 NM',mx+mw/2+26,my+mh-4,3,'#35d0e0');
  /* bottom bar */
  x.fillStyle='#141a21';x.fillRect(sx,sy+sh-12,sw,12);rr(sx+1.5,sy+sh-10.5,24,9,1.5,'#24506e');T('Menu',sx+13.5,sy+sh-5.8,3.4,'#fff');T('GPS',sx+44,sy+sh-5.8,3.6,'#58e07c');T('ENR',sx+62,sy+sh-5.8,3.6,'#58e07c');T('WPT1 → DEST',sx+98,sy+sh-5.8,3.4,'#e04bd0');rr(sx+sw-26,sy+sh-10.5,24,9,1.5,'#24506e');T('Back',sx+sw-14,sy+sh-5.8,3.4,'#fff');x.restore();
  const g=x.createLinearGradient(sx,sy,sx+sw*.7,sy+sh);g.addColorStop(0,'rgba(255,255,255,.09)');g.addColorStop(.4,'rgba(255,255,255,0)');x.fillStyle=g;x.fillRect(sx,sy,sw,sh);
  rr(gx+189,gy+12,25,12,2,'#2a2d31');T('HOME',gx+201.5,gy+18.4,3.8,'#f4f4f4');rr(gx+189,gy+29,25,12,2,'#2a2d31');T('D',gx+201.5,gy+35.4,5,'#f4f4f4');x.strokeStyle='#f4f4f4';x.lineWidth=.8;x.beginPath();x.moveTo(gx+194,gy+35);x.lineTo(gx+209,gy+35);x.moveTo(gx+206.5,gy+33);x.lineTo(gx+209,gy+35);x.lineTo(gx+206.5,gy+37);x.stroke();
  dot(gx+201.5,gy+70,13,'#24272b');for(let i=0;i<24;i++)tk(gx+201.5,gy+70,11,13,i*15,.8,'#3d4147');dot(gx+201.5,gy+70,8,'#33373c');for(let i=0;i<16;i++)tk(gx+201.5,gy+70,6.5,8,i*22.5,.7,'#4a4e54');dot(gx+201.5,gy+70,3,'#1a1c1f');T('PUSH',gx+201.5,gy+88,2.6,GY);T('CRSR',gx+201.5,gy+92,2.6,GY);}
 /* GMC 507 autopilot controller for the GFC 500 */
 rr(448,66,220,26,3,'#0d0e10');dot(462,79,7.5,'#24272b');dot(462,79,4.5,'#3a3d42');T('HDG',462,89.3,2.6,GY);dot(654,79,7.5,'#24272b');dot(654,79,4.5,'#3a3d42');T('ALT',654,89.3,2.6,GY);
 [['HDG','NAV','APR','AP','LVL'],['TRK','ALT','VS','FD','IAS']].forEach((row,j)=>row.forEach((t,k)=>{rr(476+k*27,68.5+j*11.5,24,9.5,1.5,'#22262b');T(t,488+k*27,73.5+j*11.5,3.6,'#f4f4f4');if(!j&&k===3)dot(497+k*27,70.5,.9,'#58e07c');}));
 rr(616,69,22,20,2,'#1a1c1f');for(let k=0;k<6;k++){x.fillStyle=k%2?'#3a3d42':'#2a2d31';x.fillRect(618,70.5+k*2.9,18,2.5);}T('DN',609,72,2.4,GY);T('UP',609,86,2.4,GY);
 /* GNC 255A nav/com */
 rr(448,200,220,46,3,'#0d0e10');x.fillStyle='#02060a';x.fillRect(458,206,146,34);T('COM',467,212,3.2,'#9fb4c8');T('127.650',494,222,8.5,'#f4f4f4');T('↔',527,222,6,'#35d0e0');T('118.525',560,222,8.5,'#35d0e0');T('NAV',467,233,3.2,'#9fb4c8');T('110.30',494,234,5.4,'#f4f4f4');T('113.00',560,234,5.4,'#35d0e0');T('GNC 255A',640,203.5,2.6,GY);
 dot(630,226,11,'#24272b');for(let k=0;k<20;k++)tk(630,226,9.5,11,k*18,.7,'#3d4147');dot(630,226,6.5,'#33373c');dot(630,226,2.6,'#1a1c1f');['C/N','ENT','CLR'].forEach((t,k)=>{rr(646,208+k*12,18,9.5,1.5,'#22262b');T(t,655,213+k*12,3.2,'#f4f4f4');});
 /* GTX 345 transponder */
 rr(448,250,220,46,3,'#0d0e10');x.fillStyle='#02060a';x.fillRect(458,256,84,34);T('1200',492,271,12,'#f4f4f4');T('ALT',528,262,3.6,'#58e07c');T('PRESSURE ALT',500,284,2.8,'#9fb4c8');T('FL 012',528,284,3,'#f4f4f4');T('GTX 345',640,253.5,2.6,GY);
 ['0','1','2','3','4','5','6','7'].forEach((t,k)=>{rr(548+(k%4)*18,257+(k>>2)*11.5,15.5,9.5,1.5,'#22262b');T(t,555.8+(k%4)*18,262+(k>>2)*11.5,4.2,'#f4f4f4');});['IDENT','VFR','ON','ALT'].forEach((t,k)=>{rr(548+k*18,280,15.5,9,1.5,'#22262b');T(t,555.8+k*18,284.7,2.8,'#f4f4f4');});dot(642,273,9,'#24272b');dot(642,273,5.5,'#33373c');
 rr(448,300,220,28,3,'#1d1f22');[456,660].forEach(q=>[306,322].forEach(r=>dot(q,r,1.6,'#0a0b0c')));
 /* right panel as fitted to N65KD: analogue fuel gauges, a covered opening, hour meter, digital tachometer, digital oil pressure and temperature, digital volts and amps, HIGH VOLTAGE light, glove box. The LCD numbers are live parts added below. */
 const lcdw=(a,b,w,h,c)=>{rr(a-1.5,b-1.5,w+3,h+3,1.2,'#0b0c0d');rr(a,b,w,h,.8,c);};
 const dtach=(cx,cy,r)=>{face(cx,cy,r);rr(cx-27,cy-37,24,9,1.5,'#240b0b');[-22,-15,-8].forEach(d=>dot(cx+d,cy-33.5,1.9,'#ff3b30'));T('Status',cx-15,cy-29.6,2.2,GY);[[7,'#b9a23a'],[14,'#3f8f4c'],[21,'#8a2a26']].forEach(q=>dot(cx+q[0],cy-33.5,1.9,q[1]));
  rr(cx-31,cy-25,62,9,1,'#e9eaec');T('RED 2700',cx-15,cy-20.3,3.3,'#b3201c');T('GREEN 2200-2699',cx+13,cy-20.3,3,'#17191c');T('Tachometer',cx-13,cy-3,3.7,WH);T('RPM',cx+21,cy-3,3.7,WH);lcdw(cx-25,cy+2,50,16,'#9aa38f');T('Horizon Instruments, Inc.',cx,cy+22.5,2.1,GY);
  ['Hours','Clear','Trap'].forEach((t,i)=>{T(t,cx-14+i*14,cy+27.5,2.4,GY);dot(cx-14+i*14,cy+34.5,3.6,'#8d9299');dot(cx-14+i*14,cy+34,2.9,'#a9aeb4');});glass(cx,cy,r);};
 const eoil=(cx,cy,r)=>{face(cx,cy,r);for(let i=0;i<15;i++){const q=pt(cx,cy,r-6,-126+i*18);dot(q[0],q[1],1.7,i<2||i>12?'#e5343a':i<4||i>10?'#f2c230':'#2fbf5f');}T('E.I. Inc.',cx,cy-14,2.6,GY);T('PSI',cx-17,cy-21,2.8,GY);T('°F',cx+17,cy-21,2.8,GY);lcdw(cx-12.5,cy-6.5,25,11,'#b9c25e');T('OIL',cx,cy+12,5.4,WH);T('PSI',cx-14,cy+21,3.6,WH);T('TEMP',cx+13,cy+21,3.6,WH);dot(cx,cy+25,2.6,'#6b7178');dot(cx,cy+25,1.5,'#c9cdd2');glass(cx,cy,r);};
 const eva=(cx,cy,r)=>{face(cx,cy,r);dot(cx,cy-19,1.5,'#f2a230');T('HIGH VOLTS',cx-11,cy-19,1.7,GY);T('DISCHARGE',cx+11,cy-19,1.7,GY);lcdw(cx-15.5,cy-9.5,31,12,'#b9c25e');T('ELECTRONICS INTERNATIONAL',cx,cy+7,1.8,GY);T('VOLTS',cx-11,cy+13.5,3.2,WH);T('AMPS',cx+11,cy+13.5,3.2,WH);dot(cx,cy+20,2.6,'#6b7178');dot(cx,cy+20,1.5,'#c9cdd2');glass(cx,cy,r);};
 sg(720,46,'FUEL L','E','F',null,.62);sg(790,46,'FUEL R','E','F',null,.58);
 rr(860,46,58,50,3,'#070808');rr(862,48,54,46,2,'#8b9096');x.fillStyle='rgba(255,255,255,.12)';for(let k=0;k<5;k++)x.fillRect(862,52+k*9,54,1);
 rr(930,46,58,50,3,'#070808');rr(932,48,54,46,2,'#111315');T('HOBBS',959,56,3.6,GY);rr(938,62,42,13,1,'#000');['0','7','8','8','2'].forEach((t,k)=>{rr(939.5+k*8.1,63.5,7.2,10,.6,k===4?'#e9eaec':'#1c1e21');T(t,943.1+k*8.1,68.8,7,k===4?'#111':WH);});T('HOURS',950,83,3.2,GY);T('1/10',972,83,3.2,GY);T('HOURS',959,104,6.5,'#17191c');
 dtach(770,190,46);eoil(890,190,40);eva(975,190,30);dot(833,128,5,'#2a2d31');dot(833,128,3.6,'#7a1512');dot(831.8,126.8,1.2,'rgba(255,255,255,.35)');T('HIGH',833,137,3,'#17191c');T('VOLTAGE',833,141.2,3,'#17191c');
 rr(720,258,280,60,4,'#9da1a6');x.strokeStyle='#7d8186';x.lineWidth=2;x.strokeRect(722,260,276,56);rr(852,264,16,6,2,'#6b7178');
 /* lower switch panel */
 rr(40,346,34,44,3,'#c8102e');T('MASTER',57,398,7);x.beginPath();x.arc(120,372,17,0,7);x.fillStyle='#b9c0c7';x.fill();x.beginPath();x.arc(120,372,6,0,7);x.fillStyle='#17191c';x.fill();T('MAGNETOS',120,398,7);
 ['BCN','NAV','STROBE','LAND','TAXI','PITOT','PUMP'].forEach((q,i)=>{rr(182+i*36,350,20,34,3,'#e3e6ea');T(q,192+i*36,394,6.5);});
 for(let i=0;i<15;i++){x.beginPath();x.arc(48+i*27,440,9,0,7);x.fillStyle='#050506';x.fill();x.beginPath();x.arc(48+i*27,440,5,0,7);x.fillStyle='#2b2e32';x.fill();}T('CIRCUIT BREAKERS',236,462,7,'#9aa3ad');
 [[463,'CARB HEAT'],[561,'THROTTLE'],[650,'MIXTURE'],[837,'FLAPS']].forEach(q=>{x.beginPath();x.arc(q[0],403,17,0,7);x.fillStyle='#2b2e32';x.fill();x.beginPath();x.arc(q[0],403,10,0,7);x.fillStyle='#050506';x.fill();T(q[1],q[0],372,7.5);});
 rr(868,356,20,84,3,'#17191c');['UP','10','20','30','40'].forEach((q,i)=>T(q,902,364+i*17,6.5));
 return c;
}

/* live flight instruments: small canvases over the six-pack and the two Garmin screens, redrawn from the airplane's state */
const LIVE = [];
function buildLiveInstruments(panelMat) {
  const res = ULTRA ? 768 : LIGHT ? 256 : 512, pz = cx => (cx / 1024 - 0.5) * 1.04, py = cy => (0.5 - cy / 480) * 0.47;
  const slot = (cx, cy, w, h) => {
    const c = cvs(res, Math.round(res * h / w)), x = c.getContext('2d');
    x.scale(c.width / w, c.height / h); x.translate(-(cx - w / 2), -(cy - h / 2));
    const t = new THREE.CanvasTexture(c); t.encoding = THREE.sRGBEncoding; t.anisotropy = maxA;
    return { x, K: panelKit(x), t, key: '' };
  };
  const add = (kind, cx, cy, w, h, round) => {
    const s0 = slot(cx, cy, w, h), t = s0.t;
    const mat = panelMat.clone(); mat.map = t; if (panelMat.emissiveMap) mat.emissiveMap = t;
    const m = new THREE.Mesh(round ? new THREE.CircleGeometry(0.5, 72) : new THREE.PlaneGeometry(1, 1), mat);
    m.rotation.y = -PI / 2; m.scale.set(w * 1.04 / 1024, h * 0.47 / 480, 1); m.position.set(0.8392, py(cy), pz(cx));
    m.receiveShadow = true; model.add(m);
    LIVE.push({ kind, mat, emis: !!panelMat.emissiveMap, slots: [s0], mk: () => slot(cx, cy, w, h), cx, cy, w, h });
  };
  const R = 2 * (46 + 7.5);
  add('asi', 70, 105, R, R, true); add('alt', 290, 105, R, R, true); add('tc', 70, 235, R, R, true); add('vsi', 290, 235, R, R, true);
  add('adi', 178, 103, 82, 92, false); add('hsi', 178, 231, 82, 92, false);
}
function updateLive(q, k = 0) { // k: which texture set (the split-screen comparison draws two airplanes)
  if (!LIVE.length || !q) return;
  const ft = q.h + P.elev, kias = P.tas * Math.sqrt(Math.pow(1 - 6.8756e-6 * ft, 4.2559)); // indicated = true airspeed x sqrt(density ratio)
  const V = P.tas * KT, bank = q.phi * R2D, rate = G * Math.tan(q.phi) / V * R2D, pitch = Math.atan2(q.vs / 60, V) * R2D, hdg = q.psi * R2D;
  for (const L of LIVE) {
    const v = { asi: [kias.toFixed(1)], alt: [ft.toFixed(0)], vsi: [Math.round(q.vs / 5) * 5], tc: [rate.toFixed(2)], adi: [bank.toFixed(1), pitch.toFixed(1), kias.toFixed(0), ft.toFixed(0)], hsi: [hdg.toFixed(1)] }[L.kind];
    const S = L.slots[k] || (L.slots[k] = L.mk());
    if (L.mat.map !== S.t) { L.mat.map = S.t; if (L.emis) L.mat.emissiveMap = S.t; }
    const key = v.join('|'); if (key === S.key) continue; S.key = key;
    const { x, K } = S; x.fillStyle = '#555a60'; x.fillRect(L.cx - L.w / 2, L.cy - L.h / 2, L.w, L.h);
    if (L.kind === 'asi') K.asi(70, 105, 46, kias);
    else if (L.kind === 'alt') K.alt(290, 105, 46, ft);
    else if (L.kind === 'tc') K.tc(70, 235, 46, rate);
    else if (L.kind === 'vsi') K.vsi(290, 235, 46, q.vs);
    else if (L.kind === 'adi') K.adi(bank, pitch, kias, ft);
    else K.hsi(hdg);
    S.t.needsUpdate = true;
  }
}
// Where the airplane comes from. Locally: c172.glb. In the published copy the page sets window.C172_MODEL_JS,
// a script that carries the same .glb as base64 (the host does not serve .glb files).
function modelSource(onLoad, onProg, onErr) {
  if (!window.C172_MODEL_JS) { new THREE.GLTFLoader().load('c172.glb', onLoad, onProg, onErr); return; }
  let f = 0; const bar = setInterval(() => { f = Math.min(f + 2, 90); onProg({ loaded: f, total: 100 }); }, 150);
  const s = document.createElement('script'); s.src = window.C172_MODEL_JS; s.async = true;
  s.onerror = () => { clearInterval(bar); onErr(new Error('The model file did not download. Check the connection and reload.')); };
  s.onload = () => {
    clearInterval(bar); onProg({ loaded: 100, total: 100 });
    try {
      const b = atob(window.C172_B64), u = new Uint8Array(b.length);
      for (let i = 0; i < b.length; i++) u[i] = b.charCodeAt(i);
      window.C172_B64 = null;
      new THREE.GLTFLoader().parse(u.buffer, '', onLoad, onErr);
    } catch (e) { onErr(e); }
  };
  document.head.appendChild(s);
}
/* Keeps the cabin inside the fuselage. The exported cabin parts (glareshield, floor, rear seat) are simple boxes that are
   wider than the fuselage where it narrows (at the cowl and behind the rear seat), so their corners showed through the skin.
   This measures the half-width of the fuselage skin at every station and height, then pulls any cabin vertex that is
   outside it back to just inside. Run once at load, before the static merge. */
function fitCabin(root, single = true) {
  root.updateMatrixWorld(true);
  const inv = new THREE.Matrix4().copy(root.matrixWorld).invert(), bb = new THREE.Box3(), v = new THREE.Vector3(), m = new THREE.Matrix4();
  const box = o => { if (!o.geometry.boundingBox) o.geometry.computeBoundingBox(); return bb.copy(o.geometry.boundingBox).applyMatrix4(m.multiplyMatrices(inv, o.matrixWorld)); };
  const hull = [], inside = [];
  root.traverse(o => {
    if (!o.isMesh || !o.geometry.attributes.position || o.material.transparent) return;
    const b = box(o), dx = b.max.x - b.min.x, dy = b.max.y - b.min.y, dz = b.max.z - b.min.z;
    if (dx > 6 && dz > 0.9 && dz < 1.3 && dy > 1.1 && dy < 1.6) hull.push(o);
    else if (b.min.x > -1.7 && b.max.x < 1.2 && b.min.y > -0.56 && b.max.y < 0.62 && Math.max(-b.min.z, b.max.z) < 0.6) inside.push(o);
  });
  if (!hull.length) return 0;
  const B = 0.03, W = new Map(), kx = x => Math.round(x / B), A = new THREE.Vector3(), Bv = new THREE.Vector3(), C = new THREE.Vector3();
  hull.forEach(h => {
    m.multiplyMatrices(inv, h.matrixWorld); const p = h.geometry.attributes.position, ix = h.geometry.index, n = ix ? ix.count : p.count;
    for (let i = 0; i < n; i += 3) {
      A.fromBufferAttribute(p, ix ? ix.getX(i) : i).applyMatrix4(m); Bv.fromBufferAttribute(p, ix ? ix.getX(i + 1) : i + 1).applyMatrix4(m); C.fromBufferAttribute(p, ix ? ix.getX(i + 2) : i + 2).applyMatrix4(m);
      if (Math.max(A.x, Bv.x, C.x) < -1.8 || Math.min(A.x, Bv.x, C.x) > 1.3) continue;
      const N = Math.min(60, Math.max(2, Math.ceil(Math.max(A.distanceTo(Bv), Bv.distanceTo(C), C.distanceTo(A)) / 0.015)));
      for (let a = 0; a <= N; a++) for (let b = 0; b <= N - a; b++) {
        const s = a / N, t = b / N, r = 1 - s - t, k = kx(s * A.x + t * Bv.x + r * C.x) + ',' + kx(s * A.y + t * Bv.y + r * C.y), z = Math.abs(s * A.z + t * Bv.z + r * C.z);
        if (!(W.get(k) >= z)) W.set(k, z);
      }
    }
  });
  // half-width of the skin at (x, y): the narrowest of the cell and its neighbours, so a steep part of the skin is not overestimated
  const wAt = (x, y) => { let w = Infinity; const i = kx(x), j = kx(y); for (let a = -1; a <= 1; a++) for (let b = -1; b <= 1; b++) { const z = W.get((i + a) + ',' + (j + b)); if (z !== undefined && z < w) w = z; } return w; };
  let moved = 0; const back = new THREE.Matrix4();
  inside.forEach(o => {
    m.multiplyMatrices(inv, o.matrixWorld); const src = o.geometry.attributes.position, ob = box(o); m.multiplyMatrices(inv, o.matrixWorld); let p = null, deep = single && ob.min.z < -0.06 && ob.max.z > 0.06; const fix = []; // a single part that spans the centreline is a cabin part
    for (let i = 0; i < src.count; i++) {
      v.fromBufferAttribute(src, i).applyMatrix4(m); const w = wAt(v.x, v.y); if (w === Infinity) continue;
      if (Math.abs(v.z) < w - 0.06) deep = true;
      if (Math.abs(v.z) > w - 0.012) fix.push(i, Math.sign(v.z) * Math.max(0, w - 0.012));
    }
    if (!deep || !fix.length) return; // parts that sit on the skin (handles, vents, steps) are left alone
    o.geometry = o.geometry.clone(); p = o.geometry.attributes.position; back.copy(m).invert();
    for (let k = 0; k < fix.length; k += 2) { v.fromBufferAttribute(p, fix[k]).applyMatrix4(m); v.z = fix[k + 1]; v.applyMatrix4(back); p.setXYZ(fix[k], v.x, v.y, v.z); }
    p.needsUpdate = true; o.geometry.computeBoundingBox(); o.geometry.computeBoundingSphere(); moved += fix.length / 2;
  });
  return moved;
}
function loadModel() {
  return new Promise((res, rej) => {
    modelSource(g => {
      model = g.scene;
      model.traverse(o => {
        if (o.isMesh) {
          o.castShadow = true; o.receiveShadow = true;
          const m = o.material; if (m && m.map) m.map.anisotropy = maxA;
          if (m && m.isMeshStandardMaterial) m.envMapIntensity = 0.9;
        }
        if (o.name === 'PROP') propG = o;
        if (!o.isMesh && o.children.length > 4 && o.children.every(c => c.userData && c.userData.part === 'yoke') && Math.abs(o.position.x - YOKE_X) < 0.02) YOKES.push(o);
        if (o.name === 'PROPDISC') propDisc = o;
      });
      // instrument panel: on Ultra, redraw the artwork at twice the exported resolution (8192 px wide)
      try { if (ULTRA && R.capabilities.maxTextureSize >= 8192) model.traverse(o => {
        const m = o.isMesh && o.material, im = m && m.map && m.map.image;
        if (!im || im.width !== 4096 || im.height !== 1852) return;
        const t = new THREE.CanvasTexture(panelCanvas(8)); t.encoding = THREE.sRGBEncoding; t.anisotropy = maxA; t.flipY = true;
        const old = m.map; m.map = t; if (m.emissiveMap === old) m.emissiveMap = t; m.needsUpdate = true; old.dispose();
      });
      { let pm = null; model.traverse(o => { const im = o.isMesh && o.material.map && o.material.map.image; if (im && im.width >= 4096 && Math.abs(im.width / im.height - 2.212) < 0.02) pm = o.material; });
        if (pm) buildLiveInstruments(pm); }
      } catch (e) { console.warn('panel extras skipped', e); }
      try { fitCabin(model); } catch (e) { console.warn('cabin fit skipped', e); }
      // front seats: the empty one is hidden in the cockpit view so it does not block the view across the cabin
      try { model.updateMatrixWorld(true); const bb = new THREE.Box3();
      model.traverse(o => { if (!o.isMesh) return; bb.setFromObject(o);
        if (bb.min.x > -0.3 && bb.max.x < 0.02 && bb.min.y > -0.42 && bb.max.y < 0.5 && Math.max(Math.abs(bb.min.z), Math.abs(bb.max.z)) < 0.52 && bb.min.z * bb.max.z >= -0.0001)
          SEATS[(bb.min.z + bb.max.z) > 0 ? 'R' : 'L'].push(o); }); } catch (e) { console.warn('seat detection skipped', e); }
      try { const live = new Set(LIVE.map(L => L.mat)), seats = new Set([...SEATS.L, ...SEATS.R]);
        mergeStatic(model, o => o === propG || o === propDisc || YOKES.includes(o) || seats.has(o) || (o.material && live.has(o.material))); } catch (e) { console.warn('merge skipped', e); }
      try { fitCabin(model, false); } catch (e) { console.warn('cabin fit (merged parts) skipped', e); } // second pass: parts that only span the cabin once merged
      if (propDisc) { propDisc.material = new THREE.MeshBasicMaterial({ color: 0x222222, transparent: true, opacity: 0.22, depthWrite: false, side: THREE.DoubleSide }); }
      if (propG) propG.children.forEach(ch => { if (ch !== propDisc && ch.isMesh && ch.geometry.boundingSphere === null) ch.geometry.computeBoundingSphere(); });
      plane.add(model); res();
    }, e => { if (e.total) $('#loadBar').style.width = (e.loaded / e.total * 100).toFixed(0) + '%'; }, rej);
  });
}

/* ---------------- per-frame placement ---------------- */
const tmpV = new THREE.Vector3(), tmpQ = new THREE.Quaternion();
let cur = null, prevHud = 0;
const SEATS = { L: [], R: [] };
function place(q) {
  const pos = toW(q.x, q.y, q.h);
  plane.position.copy(pos);
  plane.rotation.set(q.phi, PI / 2 - q.psi, 2 * D2R);
  const sc = view === 'top' ? (SIM.kind === 'lab' ? 14 : 34) : 1; plane.scale.setScalar(sc);
  plane.updateMatrixWorld(true);
}
function eyeWorld() { return plane.localToWorld(EYE[seatFor(cur ? lateralSide(cur) || 1 : 1)].clone()); }
function lateralSide(q) { // which side the pylon is on (+1 right, -1 left)
  return q.kind === 'turn' ? q.s : SIM.S[nextTurn(q.i)].s;
}
function nextTurn(i) { for (let k = 0; k < SIM.N; k++) { const j = (i + k) % SIM.N; if (SIM.S[j].kind === 'turn') return j; } return i; }
function pylonFor(q) { const i = q.kind === 'turn' ? q.pyl : SIM.S[nextTurn(q.i)].pyl; return i; }

function pylonRel(q) { // pylon position relative to the reference line, from the pilot's eye
  const e = eyeWorld(), pi = pylonFor(q), pw = PYL[pi].position.clone().add(new THREE.Vector3(0, 6, 0));
  const inv = plane.quaternion.clone().invert(), v = pw.sub(e).applyQuaternion(inv), s = lateralSide(q) || 1, d = refDirBody(s);
  const side = v.z * s;
  return { ahead: (Math.atan2(v.x, Math.abs(v.z)) - Math.atan2(d.x, Math.abs(d.z))) * R2D, above: (Math.atan2(v.y, Math.abs(v.z)) - Math.atan2(d.y, Math.abs(d.z))) * R2D, side, pi, s };
}

function updateScene(dt, tAbs) {
  if (!SIM || !model) return;
  const q = cur = sampleAt(tNow);
  place(q); poseYokes(q);
  // pylons
  SIM.pylons.forEach((p, i) => { PYL[i].position.copy(toW(p.x, p.y, 0)); PYL[i].visible = SIM.kind === 'eight' || i === 0; const mk = PYL[i].getObjectByName('mark'); if (mk) mk.visible = view === 'top'; });
  // propeller
  ['L', 'R'].forEach(k => SEATS[k].forEach(o => { o.visible = !(view === 'cockpit' && k !== P.seat); }));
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
  const e = eyeWorld(), rel = pylonRel(q), sgn = rel.s, latW = refDirBody(sgn).applyQuaternion(plane.quaternion);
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
    const rd = refDirBody(s), yaw = (cmpOn() ? Math.atan2(-rd.x, -rd.z) : (s > 0 ? -170 : -10) * D2R) - look.yaw; // look out the pylon side, a little forward of the wing (side by side: straight along the reference line)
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
  view = v; document.querySelectorAll('#views button').forEach(b => b.setAttribute('aria-pressed', b.dataset.v === v && (!b.dataset.seat || b.dataset.seat === P.seat)));
  orbit.enabled = v === 'top'; $('#mini').classList.toggle('hide', v === 'top');
  cam.fov = v === 'cockpit' ? (viewEl.clientWidth < 600 ? 82 : 72) : v === 'top' ? 40 : v === 'pylon' ? 36 : 50; cam.near = v === 'cockpit' ? 0.03 : 0.5; cam.updateProjectionMatrix();
  scene.fog.density = v === 'top' ? 0.000012 : 0.000042;
  if (v === 'top') { cam.up.set(0, 1, 0); fitTop(); }
  if (SIM) buildPath();
  dirty = true;
}

/* ---------------- overlay (labels, HUD reference marks) ---------------- */
const lblEls = ['Pylon 1', 'Pylon 2'].map(t => { const d = document.createElement('div'); d.className = 'lbl'; d.textContent = t; viewEl.appendChild(d); return d; });
let VP = { x: 0, y: 0, w: 1, h: 1 }; // the part of the view being drawn (CSS px); half of it in the side-by-side comparison
function proj(v) { const p = v.clone().project(cam); return { x: VP.x + (p.x + 1) / 2 * VP.w, y: VP.y + (1 - p.y) / 2 * VP.h, ok: p.z < 1 && p.z > -1 }; }
function drawOverlay(k = -1) { // k: half of the side-by-side comparison, or -1 for the single view
  const w = viewEl.clientWidth, h = viewEl.clientHeight;
  if (ov.width !== Math.round(w * DPR)) { ov.width = Math.round(w * DPR); ov.height = Math.round(h * DPR); }
  ctx.setTransform(DPR, 0, 0, DPR, 0, 0); if (k <= 0) ctx.clearRect(0, 0, w, h);
  if (!cur) return;
  const lbl = (el, g, i, txt) => { const p = proj(g.position.clone().add(new THREE.Vector3(0, pylonTop[i] + (view === 'top' ? 0 : 8), 0))); el.style.display = p.ok && g.visible && p.x > VP.x && p.x < VP.x + VP.w && p.y > VP.y && p.y < VP.y + VP.h ? '' : 'none'; el.style.left = p.x + 'px'; el.style.top = (p.y - 4) + 'px'; el.textContent = txt; };
  if (k < 0) PYL.forEach((g, i) => lbl(lblEls[i], g, i, SIM.kind === 'lab' ? 'Pylon' : 'Pylon ' + (i + 1)));
  else lbl(lblEls[k], PYL[0], 0, 'Pylon');
  ctx.save(); ctx.beginPath(); ctx.rect(VP.x, VP.y, VP.w, VP.h); ctx.clip();
  if (view === 'cockpit' && show.lines) {
    const q = cur, s = lateralSide(q) || 1, e = eyeWorld(), latW = refDirBody(s).applyQuaternion(plane.quaternion);
    const far = proj(e.clone().addScaledVector(latW, 4000)), near = proj(e.clone().addScaledVector(latW, 1.2).add(new THREE.Vector3().copy(latW).multiplyScalar(0)));
    if (far.ok) {
      ctx.strokeStyle = 'rgba(255,122,26,.95)'; ctx.lineWidth = 2; ctx.setLineDash([10, 7]);
      if (near.ok) { ctx.beginPath(); ctx.moveTo(near.x, near.y); ctx.lineTo(far.x, far.y); ctx.stroke(); }
      ctx.setLineDash([]); ctx.beginPath(); ctx.arc(far.x, far.y, 16, 0, 2 * PI); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(far.x - 26, far.y); ctx.lineTo(far.x - 18, far.y); ctx.moveTo(far.x + 18, far.y); ctx.lineTo(far.x + 26, far.y); ctx.stroke();
      ctx.fillStyle = 'rgba(255,122,26,.95)'; ctx.font = '600 12px Barlow,sans-serif'; ctx.textAlign = 'center'; ctx.fillText(k >= 0 ? 'Reference line' : useTip() ? 'Reference line: your eye → wingtip centre' : 'Reference line (parallel to lateral axis)', far.x, far.y + 34);
      if (useTip()) { const tp = proj(plane.localToWorld(TIP[s > 0 ? 'R' : 'L'].clone())); if (tp.ok) { ctx.fillStyle = '#ff7a1a'; ctx.beginPath(); ctx.arc(tp.x, tp.y, 4, 0, 2 * PI); ctx.fill(); } }
    }
  }
  ctx.restore();
  if (k === 1) { ctx.fillStyle = 'rgba(10,14,20,.9)'; if (VP.x > 0) ctx.fillRect(VP.x - 1.5, 0, 3, h); else ctx.fillRect(0, VP.y - 1.5, w, 3); }
}

/* side by side: good pivot (at pivotal altitude) and bad pivot (above or below), same bank, same moment */
const cmpTags = [0, 1].map(k => { const d = document.createElement('div'); d.className = 'cmpTag' + (k ? ' bad' : ' good'); d.style.display = 'none'; viewEl.appendChild(d); return d; });
const cmpOn = () => !!(SIM2 && SIM && SIM.kind === 'lab' && view !== 'top');
function renderCompare(dt, tAbs, now) {
  const w = viewEl.clientWidth, h = viewEl.clientHeight, side = w >= h * 0.9, main = SIM, qs = [];
  const halves = side ? [[0, 0, w / 2, h], [w / 2, 0, w / 2, h]] : [[0, 0, w, h / 2], [0, h / 2, w, h / 2]];
  R.setScissorTest(true);
  [SIM2, main].forEach((S, k) => {
    SIM = S; const [x, y, ww, hh] = halves[k]; VP = { x, y, w: ww, h: hh };
    updateScene(k ? 0 : dt, tAbs); updateLive(cur, k); setCamera();
    if (Math.abs(cam.aspect - ww / hh) > 1e-4) { cam.aspect = ww / hh; cam.updateProjectionMatrix(); }
    R.setViewport(x, h - y - hh, ww, hh); R.setScissor(x, h - y - hh, ww, hh); R.render(scene, cam); drawOverlay(k);
    const rel = pylonRel(cur), d = rel.ahead, el = cmpTags[k];
    el.style.display = ''; el.style.left = (x + ww / 2) + 'px'; el.style.top = (side ? y + hh - 168 : k ? y + 6 : y + hh - 50) + 'px';
    const ln = side ? ' the reference line' : ' the line', dTxt = Math.abs(d) < 1.5 ? 'pylon on' + ln : `pylon ${Math.abs(d).toFixed(0)}° ${d > 0 ? 'ahead of' : 'behind'}${ln}`, pa = side ? 'pivotal altitude' : 'PA';
    const gsK = Math.round(Math.hypot(cur.vx, cur.vy) / KT), gsTxt = side ? `${sp(gsK)} groundspeed · ` : `${sp(gsK)} · `, wl = P.lab === 'wind';
    const bad = wl ? 'holding one altitude' : P.lab === 'fast' ? `${sp(GS_ERR)} too fast` : P.lab === 'slow' ? `${sp(GS_ERR)} too slow` : `${LAB_DH} ft ${P.lab === 'below' ? 'below' : 'above'} ${pa}`;
    const hTxt = gsErr(P.lab) || wl ? gsTxt : side ? fmt(cur.h) + ' ft above the pylon · ' : '';
    const fx = cur.labFix || 0, fxTxt = fx === 2 ? '✓ Corrected' : cur.vs > 0 ? '↑ Climbing' : '↓ Descending';
    el.className = 'cmpTag ' + (k ? (fx === 2 ? 'good' : 'bad') : 'good');
    el.innerHTML = k ? `<b>${fx ? fxTxt : '✗ Bad pivot · ' + bad}</b><span>${fx ? (fx === 1 ? fmt(Math.abs(Math.round(cur.vs / 10) * 10)) + ' fpm · ' : '') : hTxt}${dTxt}</span>`
                     : `<b>✓ Good pivot · ${wl ? 'flying' : 'at'} ${pa}</b><span>${hTxt}${dTxt}</span>`;
    qs.push(cur);
  });
  $('#pyl').style.visibility = 'hidden'; $('#mini').style.visibility = 'hidden';
  SIM = main; cur = qs[1]; R.setScissorTest(false); R.setViewport(0, 0, w, h); VP = { x: 0, y: 0, w, h };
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
  mctx.lineWidth = 2; mctx.strokeStyle = 'rgba(255,255,255,.45)'; mctx.beginPath(); S.forEach((q, i) => i ? mctx.lineTo(X(q.x), Y(q.y)) : mctx.moveTo(X(q.x), Y(q.y))); mctx.stroke();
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
  const lab = SIM.kind === 'lab', hmin = (lab ? Math.min(SIM.hMin, ...S.map(q => q.pal)) : SIM.hMin) + P.elev, hmax = (lab ? Math.max(SIM.hMax, ...S.map(q => q.pal)) : SIM.hMax) + P.elev, hpad = Math.max(60, (hmax - hmin) * 0.15), a0 = hmin - hpad, a1 = hmax + hpad;
  const g0 = SIM.gsMin - 5, g1 = SIM.gsMax + 5;
  const X = i => L + i / (N - 1) * pw, YA = v => T + (1 - (v - a0) / (a1 - a0)) * ph, YG = v => T + (1 - (v - g0) / (g1 - g0)) * ph;
  // phase bands
  let i0 = 0; for (let i = 1; i <= N; i++) if (i === N || S[i].phase !== S[i0].phase) { pctx.fillStyle = PH[S[i0].phase].c + '22'; pctx.fillRect(X(i0), T, X(i - 1) - X(i0) + 1, ph); i0 = i; }
  pctx.strokeStyle = 'rgba(255,255,255,.08)'; pctx.fillStyle = '#9aa7b4'; pctx.font = '600 11px Barlow'; pctx.textAlign = 'right';
  const stepA = (a1 - a0) > 800 ? 200 : 100; for (let v = Math.ceil(a0 / stepA) * stepA; v <= a1; v += stepA) { pctx.beginPath(); pctx.moveTo(L, YA(v)); pctx.lineTo(L + pw, YA(v)); pctx.stroke(); pctx.fillText(fmt(v), L - 6, YA(v) + 4); }
  pctx.textAlign = 'left'; pctx.fillStyle = '#7fd3ff'; { const c = isMph() ? MPH : 1; for (let m = Math.ceil(g0 * c / 10) * 10; m <= g1 * c; m += 10) pctx.fillText(m + ' ' + uN(), L + pw + 6, YG(m / c) + 4); }
  pctx.strokeStyle = '#7fd3ff'; pctx.lineWidth = 1.6; pctx.setLineDash([5, 4]); pctx.beginPath(); S.forEach((q, i) => i ? pctx.lineTo(X(i), YG(q.gs)) : pctx.moveTo(X(i), YG(q.gs))); pctx.stroke(); pctx.setLineDash([]);
  if (SIM.kind === 'lab') { pctx.strokeStyle = '#43d17a'; pctx.lineWidth = 1.5; pctx.beginPath(); S.forEach((q, i) => i ? pctx.lineTo(X(i), YA(q.pal + P.elev)) : pctx.moveTo(X(i), YA(q.pal + P.elev))); pctx.stroke(); pctx.fillStyle = '#43d17a'; pctx.fillText('pivotal altitude', L + 6, YA(SIM.labPA + P.elev) - 5); }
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
const paTx = k => isMph() ? `about ${cvS(k)}² ÷ 15` : `${Math.round(k)}² ÷ 11.3`; // the worked rule of thumb, in the chosen unit
function nowCard(q) {
  const ph = PH[q.phase], el = $('#now');
  if (SIM.kind === 'lab') {
    const rel = pylonRel(q), d = q.h - q.pal, st = Math.abs(d) < 40 ? 'at' : d > 0 ? 'above' : 'below';
    const mv = P.lab === 'descend' ? (Math.abs(rel.above) < 1 ? 'is on the reference line' : rel.above < 0 ? `is ${Math.abs(rel.above).toFixed(0)}° below the reference line` : `is ${Math.abs(rel.above).toFixed(0)}° above the reference line`) : Math.abs(rel.ahead) < 1 ? 'is on the reference line' : rel.ahead > 0 ? `has moved ${Math.abs(rel.ahead).toFixed(0)}° ahead of the reference line` : `has moved ${Math.abs(rel.ahead).toFixed(0)}° behind the reference line`;
    if (SIM.windLab) {
      const nx = SIM.S[Math.min(SIM.N - 1, q.i + 20)], dg = nx.gs - q.gs, W = SIM.wind, E = P.elev, up = q.hw > 0.6 * W, dn = q.hw < -0.6 * W;
      const tr = Math.abs(dg) < 0.15 ? 'steady' : dg > 0 ? 'rising' : 'falling', need = tr === 'steady' ? 'hold altitude' : tr === 'rising' ? 'climb' : 'descend';
      const hwT = Math.abs(q.hw) < 1 ? 'no headwind or tailwind' : q.hw > 0 ? sp(q.hw) + ' headwind' : sp(-q.hw) + ' tailwind';
      el.innerHTML = `<span class="tag">Pivotal altitude lab · wind</span><h2>${up ? 'Into the wind: groundspeed lowest' : dn ? 'Downwind: groundspeed highest' : dg > 0 ? 'Turning downwind: groundspeed rising' : 'Turning upwind: groundspeed falling'}</h2>
        <p>The airspeed never changes, but the wind changes the <b>groundspeed</b> all the way around the pylon, and pivotal altitude follows groundspeed. Turning downwind the groundspeed rises, so pivotal altitude rises: <b>climb</b>. Turning into the wind it falls: <b>descend</b>.</p>
        <div class="cue">Heading ${hdgTxt(q.psi)} · airspeed ${sp(P.tas)}, ${hwT} → groundspeed ${sp(q.gs)} and ${tr} → pivotal altitude ${fmt(q.pal + E)} ft MSL → ${need}</div>
        <div class="cue">${SIM.hold ? `This airplane holds ${fmt(q.h + E)} ft MSL, the pivotal altitude for ${sp(P.tas)} with no wind. Right now that is ${Math.abs(d) < 15 ? 'about right' : fmt(Math.abs(d)) + ' ft ' + (d > 0 ? 'above' : 'below') + ' the pivotal altitude it needs'}. Bank ${Math.abs(q.phi * R2D).toFixed(0)}°. The pylon ${mv}.` : `This airplane flies the pivotal altitude: ${fmt(q.h + E)} ft MSL, ${Math.abs(q.vs) < 40 ? 'level' : (q.vs > 0 ? 'climbing ' : 'descending ') + fmt(Math.abs(Math.round(q.vs / 10) * 10)) + ' fpm'}, bank ${Math.abs(q.phi * R2D).toFixed(0)}° (${Math.round(SIM.bankLo)}° into the wind to ${Math.round(SIM.bankHi)}° downwind). The pylon ${mv}.`}</div>
        <p>${SIM.hold ? 'Above pivotal altitude (into the wind) the pylon moves <b>ahead</b> of the reference line; below it (downwind) the pylon slides <b>behind</b>. One altitude worked out from the airspeed is only right for an instant, twice each turn.' : 'It is lowest headed into the wind and highest headed downwind, and the pylon stays on the reference line the whole way around.'} The stronger the wind, the bigger the altitude change: try the wind slider.</p>
        <p class="src">Wind 360° at ${sp(W)}, ${sp(P.tas)} airspeed, one turn to the left starting into the wind. ${SIM2 ? 'Left: flies the changing pivotal altitude. Right: holds one altitude. ' : ''}AFH FAA-H-8083-3C p. 7-15 to 7-17.</p>`;
      return;
    }
    if (q.labFix) {
      const climb = SIM.S[SIM.fix0].h < SIM.labPA, done = q.labFix === 2, ga = Math.round(q.gs), g0 = Math.round(SIM.S[SIM.fix0 - 1].gs), e = gsErr(P.lab); // e: groundspeed minus airspeed in the too high / too low cases
      el.innerHTML = `<span class="tag">Pivotal altitude lab · the correction</span><h2>${done ? 'Corrected: back on the pylon' : climb ? 'Pylon behind the line: climb' : 'Pylon ahead of the line: descend'}</h2>
        <p>${climb ? 'The pylon has slid <b>behind</b> the reference line because the airplane is <b>below</b> pivotal altitude. Raise the nose with elevator, keep the power set, and <b>climb</b>.' : 'The pylon has moved <b>ahead of</b> the reference line because the airplane is <b>above</b> pivotal altitude. Lower the nose with elevator, keep the power set, and <b>descend</b>.'}</p>
        <div class="cue">Now: ${fmt(q.h + P.elev)} ft MSL, ${d >= 0 ? '+' : '−'}${fmt(Math.abs(d))} ft from pivotal altitude (${fmt(q.pal + P.elev)} ft MSL for ${sp(ga)}) · ${done ? 'level' : (q.vs > 0 ? 'climbing ' : 'descending ') + fmt(Math.abs(Math.round(q.vs / 10) * 10)) + ' fpm'} · bank ${Math.abs(q.phi * R2D).toFixed(0)}°. The pylon ${mv}.</div>
        <p>${done ? 'At pivotal altitude the reference line stops moving across the ground, so the pylon stays put. Hold this altitude as long as the groundspeed stays the same.' : `Watch the pink trail: as you ${climb ? 'climb' : 'descend'} past pivotal altitude the reference line reverses and walks back to the pylon. You go a little past pivotal altitude to bring it back, then ease the nose ${climb ? 'down' : 'up'} and level off as the line reaches the pylon.`}</p>
        ${done ? '' : `<div class="cue">Airspeed ${sp(ga - e)}, ${ga === g0 ? 'same as' : ga < g0 ? sp(g0 - ga) + ' slower than' : sp(ga - g0) + ' faster than'} when you started (${sp(g0 - e)}).${e ? ` Groundspeed ${sp(ga)}: still ${sp(Math.abs(e))} ${e > 0 ? 'more' : 'less'} than the airspeed, as with a ${e > 0 ? 'tailwind' : 'headwind'}.` : ''} ${climb ? 'Pitching up with the power set trades airspeed for altitude: groundspeed drops, so pivotal altitude comes down toward you while you climb.' : 'Pitching down with the power set trades altitude for airspeed: groundspeed rises, so pivotal altitude comes up toward you while you descend.'} The correction works from both ends, which is why small pitch changes are enough.</div>`}
        <p>Use elevator, not rudder: skidding or slipping the pylon back onto the wingtip is a common error (ACS). The bank is held where it was, so the airplane ends up a little closer to or farther from the pylon than it started.</p>
        <p class="src">${e ? `Airspeed ${sp(g0 - e)} at the start, groundspeed ${sp(Math.abs(e))} ${e > 0 ? 'higher' : 'lower'} (what a ${e > 0 ? 'tailwind' : 'headwind'} does). Pivotal altitude goes by groundspeed.` : 'Calm wind, so groundspeed equals airspeed.'} At ${sp(g0)} groundspeed pivotal altitude is ${fmt(SIM.labPA)} ft above the pylon (${paTx(g0)})${ga === g0 ? '' : `; at ${sp(ga)} groundspeed right now it is ${fmt(q.pal)} ft`}. Climb or descent limited to 700 fpm; the airspeed change is a rule of thumb, about ${isMph() ? (PITCH_KT * MPH).toFixed(1) : PITCH_KT} ${uN()} per 100 fpm. AFH FAA-H-8083-3C p. 7-16 to 7-17.</p>`;
      return;
    }
    el.innerHTML = `<span class="tag">Pivotal altitude lab</span><h2>${st === 'at' ? 'At pivotal altitude' : st === 'above' ? 'Above pivotal altitude' : 'Below pivotal altitude'}</h2>
      <p>${st === 'above' ? 'Above pivotal altitude the projected reference line moves rearward across the ground, so the pylon appears to move forward.' : st === 'below' ? 'Below pivotal altitude the projected reference line moves forward across the ground, so the pylon appears to move back.' : 'At pivotal altitude the reference line stops moving across the ground and pivots on the pylon.'}</p>
      <div class="cue">Now: ${fmt(q.h + P.elev)} ft MSL, ${d >= 0 ? '+' : '−'}${fmt(Math.abs(d))} ft from pivotal altitude. The pylon ${mv}.</div>
      ${gsErr(P.lab) ? (() => { const gp = P.tas, ga = P.tas + gsErr(P.lab), hp = paFt(gp), ha = paFt(ga), fast = P.lab === 'fast';
        return `<p>You planned for ${sp(gp)} groundspeed and are holding its pivotal altitude, ${fmt(hp)} ft above the pylon (${paTx(gp)}). But your groundspeed is really ${sp(ga)}, and ${sp(ga)} needs ${fmt(ha)} ft (${paTx(ga)}). So you are ${fmt(Math.abs(ha - hp))} ft ${fast ? 'below' : 'above'} the pivotal altitude you need, and the pylon ${fast ? 'slides back behind' : 'moves ahead of'} the reference line.</p>
        <p><b>Fix:</b> ${fast ? 'faster groundspeed needs a higher pivotal altitude: <b>climb</b>.' : 'slower groundspeed needs a lower pivotal altitude: <b>descend</b>.'} This is exactly what the wind does in the eight: ${fast ? 'turning downwind your groundspeed goes up, so you climb.' : 'turning into the wind your groundspeed drops, so you descend.'}</p>`; })() : P.lab === 'descend' ? '<p>AFH demonstration: start well above pivotal altitude in a medium-banked turn around the pylon and descend. Watch the pink trail, where the reference line touches the ground: its rearward movement slows, stops for an instant at pivotal altitude, then it moves forward below it. In this demonstration the pylon is at the centre of the turn, so it shows below the line when high and above it when low.</p>' : '<p>The pink trail shows where the reference line touches the ground. The airplane holds the same bank and altitude and does not correct, so you can see the drift build up (about a quarter turn).</p>'}
      <p class="src">${gsErr(P.lab) ? `Airspeed ${sp(P.tas)}, groundspeed ${sp(P.tas + gsErr(P.lab))} (${sp(GS_ERR)} ${P.lab === 'fast' ? 'higher, as with a tailwind' : 'lower, as with a headwind'})` : `Calm wind, ${sp(P.tas)} groundspeed`}, ${P.labBank}° bank held constant. The lab uses the AFH reference line parallel to the lateral axis, the line that makes pivotal altitude exact. AFH FAA-H-8083-3C p. 7-16, Figure 7-13.</p>`;
    return;
  }
  const S = SIM.S, ahead = S[(q.i + 20) % SIM.N], dPa = ahead.pa - q.pa;
  const trend = Math.abs(q.vs) < 60 ? 'Hold altitude.' : q.vs > 0 ? `Climb about ${fmt(Math.round(q.vs / 50) * 50)} ft/min.` : `Descend about ${fmt(Math.round(-q.vs / 50) * 50)} ft/min.`;
  const gsTrend = Math.abs(dPa) < 3 ? 'steady' : dPa > 0 ? 'increasing' : 'decreasing';
  const rel = pylonRel(q);
  el.innerHTML = `<span class="tag">${q.kind === 'turn' ? 'Turning around Pylon ' + (q.pyl + 1) + (q.s > 0 ? ' · right turn' : ' · left turn') : q.kind === 'entry' ? 'Entry' : q.kind === 'exit' ? 'Exit' : 'Between pylons'}</span>
    <h2 style="color:${ph.c}">${q.phase === 'entry' ? `Entry: ${Math.round(Math.abs(SIM.diag - 180))}° to downwind` : q.phase === 'exit' ? `Exit: ${Math.round(Math.abs(SIM.diag - 180))}° to downwind` : ph.n}</h2><p>${ph.d}</p>
    ${q.kind === 'turn' ? `<div class="cue">Groundspeed ${sp(q.gs)} and ${gsTrend} → pivotal altitude ${gsTrend === 'steady' ? 'steady' : gsTrend === 'increasing' ? 'rising' : 'falling'} → <b>${trend}</b></div>
    <div class="cue">Heading ${hdgTxt(q.psi)} · ${Math.abs(q.hw) < 1 ? 'no headwind or tailwind' : q.hw > 0 ? sp(q.hw) + ' headwind component' : sp(-q.hw) + ' tailwind component'} · pylon ${fmt(q.r)} ft away</div>`
      : q.kind === 'exit' ? `<div class="cue">Heading ${hdgTxt(q.psi)} · wings level · ${sp(q.gs)} groundspeed · maneuver complete, exiting on the entry heading.</div>`
      : `<div class="cue">Heading ${hdgTxt(q.psi)} · wings level · ${sp(q.gs)} groundspeed. Next: Pylon ${pylonFor(q) + 1}, ${SIM.S[nextTurn(q.i)].s > 0 ? 'right' : 'left'} turn into the wind.</div>`}
    <p class="src">If the reference line moves ahead of the pylon, climb; if it moves behind, descend. Use rudder only for coordination. AFH p. 7-17.</p>`;
}
function mathCard(q) {
  const box = $('#math'), E = P.elev;
  if (!$('#mathBody')) {
    box.innerHTML = `<h3 id="mathH"></h3><div class="seg" id="unitSeg" role="group" aria-label="Groundspeed units for the math"><button data-unit="kt">Knots (÷ 11.3)</button><button data-unit="mph">MPH (÷ 15)</button></div><div id="mathBody"></div>`;
    box.querySelectorAll('[data-unit]').forEach(b => b.onclick = () => { P.unit = b.dataset.unit; setupCard(); dirty = true; mathCard(cur); });
  }
  const mph = P.unit === 'mph', u = mph ? 'mph' : 'kt', K = mph ? 15 : 11.3, cv = k => Math.round(mph ? k * MPH : k), paU = g => g * g / K;
  box.querySelectorAll('[data-unit]').forEach(b => b.setAttribute('aria-pressed', b.dataset.unit === u));
  const el = $('#mathBody'), note = mph ? 'Groundspeed in miles per hour (use ÷ 11.3 for knots). The mph answer can differ from the knots answer by a few feet: both are rounded rules of thumb. AFH p. 7-15.' : 'Groundspeed in knots (use ÷ 15 for mph). AFH p. 7-15.';
  const both = k => mph ? `${cv(k)} mph (${Math.round(k)} kt)` : `${Math.round(k)} kt`;
  if (SIM.kind === 'lab' && !SIM.windLab) {
    const gs = cv(P.tas + gsErr(P.lab)), pa = paU(gs);
    $('#mathH').textContent = 'Pivotal altitude';
    el.innerHTML = `<div class="f"><em>PA</em> = GS² ÷ ${K} + pylon elevation</div>
      <p class="src" style="margin-top:0">${note}</p>
      <div class="steps"><span>Groundspeed</span><b>${both(P.tas + gsErr(P.lab))} ${gsErr(P.lab) ? `(airspeed ${sp(P.tas)} ${gsErr(P.lab) > 0 ? '+' : '−'} ${sp(GS_ERR)})` : '(calm wind)'}</b><span>Square it</span><b>${gs} × ${gs} = ${fmt(gs * gs)}</b><span>÷ ${K}</span><b>${fmt(pa)} ft above the pylon</b><span>+ elevation</span><b>${fmt(pa)} + ${fmt(E)} = <em style="color:var(--acc);font-style:normal">${fmt(pa + E)} ft MSL</em></b></div>
      <p>Bank angle does not change pivotal altitude. Only groundspeed does. AFH p. 7-15.</p>`;
    return;
  }
  const gs = cv(q.gs), W = SIM.wind, V = P.tas;
  const row = (n, k) => { const g = cv(k); return `<tr><td>${n}</td><td>${g} ${u}</td><td>${fmt(g * g)}</td><td class="pa">${fmt(paU(g) + E)}</td></tr>`; };
  $('#mathH').textContent = 'Pivotal altitude: the math';
  el.innerHTML = `<div class="f"><em>PA</em> = GS² ÷ ${K} + pylon elevation</div>
    <p class="src" style="margin-top:0">${note}</p>
    <div class="steps"><span>Groundspeed now</span><b>${both(q.gs)}</b><span>Square it</span><b>${gs} × ${gs} = ${fmt(gs * gs)}</b><span>÷ ${K}</span><b>${fmt(paU(gs))} ft above the pylon</b><span>+ pylon elevation</span><b>+ ${fmt(E)} ft = <span style="color:var(--acc)">${fmt(paU(gs) + E)} ft MSL</span></b></div>
    <p style="margin-bottom:0"><b>Preflight plan</b> · ${both(V)} airspeed, wind ${String(SIM.wdir).padStart(3, '0')}° at ${both(W)}. Work out all three before you fly (AFH p. 7-16):</p>
    <table><tr><th>Position</th><th>GS</th><th>GS²</th><th>PA MSL</th></tr>
      ${row('Upwind (headwind)', V - W)}${row('Crosswind (≈ airspeed)', V)}${row('Downwind (tailwind)', V + W)}</table>
    <p class="src">Spread from upwind to downwind: ${fmt(paU(cv(V + W)) - paU(cv(V - W)))} ft. The stronger the wind, the more you climb and descend around each pylon.</p>`;
}
function setupCard() {
  const el = $('#setup');
  const rg = (k, l, min, max, st, unit, small) => `<label class="rg">${l}<output id="o_${k}">${unit === ' kt' ? sp(P[k]) : P[k] + unit}</output><input type="range" data-k="${k}" min="${min}" max="${max}" step="${st}" value="${P[k]}">${small ? `<small>${small}</small>` : ''}</label>`;
  if (P.mode === 'lab') {
    const labBtns = a => a.map(([v, n]) => `<button data-lab="${v}" aria-pressed="${P.lab === v}">${n}</button>`).join('');
    el.innerHTML = `<h3>Lab setup</h3><p style="margin-top:0">Same airplane, calm wind, constant bank (or one turn in a wind). Where is the airplane compared with pivotal altitude?</p>
      <div class="seg" id="labSeg">${labBtns([['above', `Above (+${LAB_DH} ft)`], ['at', 'At pivotal'], ['below', `Below (−${LAB_DH} ft)`], ['descend', 'Descend through']])}</div>
      <div style="font-weight:600;margin-top:8px">Or: right altitude, wrong groundspeed</div>
      <div class="seg">${labBtns([['fast', `Groundspeed too high (+${sp(GS_ERR)})`], ['slow', `Groundspeed too low (−${sp(GS_ERR)})`]])}</div>
      <div style="font-weight:600;margin-top:8px">Or: add wind</div>
      <div class="seg">${labBtns([['wind', 'One turn in a wind']])}</div>
      ${P.lab === 'wind' ? rg('labWind', 'Wind speed', 5, 30, 1, ' kt', 'Wind from 360°. The turn starts headed into it. Side by side: left flies the changing pivotal altitude, right holds one altitude. One airplane: use Show the correction to pick which.') : ''}
      <div style="font-weight:600;margin-top:8px">Show the correction</div>
      <div class="seg">${[[true, 'Climb or descend to fix it'], [false, 'Drift only']].map(([v, n]) => `<button data-fix="${v}" aria-pressed="${P.fix === v}">${n}</button>`).join('')}</div>
      <small class="src">Once the drift has built up, the airplane pitches to put the reference line back on the pylon, then levels at the new pivotal altitude. (Not for At pivotal or Descend through.)</small>
      <div style="font-weight:600;margin-top:8px">Good pivot vs bad pivot</div>
      <div class="seg">${[[true, 'Side by side'], [false, 'One airplane']].map(([v, n]) => `<button data-cmp="${v}" aria-pressed="${P.compare === v}">${n}</button>`).join('')}</div>
      <small class="src">Side by side: the left airplane flies at pivotal altitude, the right one ${P.lab === 'wind' ? 'holds one altitude in the wind' : gsErr(P.lab) ? `at the same altitude with the groundspeed ${sp(GS_ERR)} ${P.lab === 'fast' ? 'too high' : 'too low'}` : P.lab === 'below' ? 'below it' : 'above it'}, same bank, same moment. (Not for At pivotal or Descend through.)</small>
      ${rg('tas', gsErr(P.lab) ? 'Airspeed (the groundspeed you planned for)' : 'Airspeed', 85, 110, 1, ' kt', gsErr(P.lab) ? `The real groundspeed is ${sp(GS_ERR)} ${P.lab === 'fast' ? 'higher' : 'lower'} than this, as with a ${P.lab === 'fast' ? 'tailwind' : 'headwind'}.` : '')}${P.lab === 'wind' ? rg('labBank', 'Bank angle with no wind', 20, 40, 1, '°', 'Sets how far from the pylon the turn is flown. In the wind the bank then changes around the turn by itself: shallower into the wind, where the airplane is lower, and steeper downwind, where it is higher. More wind, bigger change.') : rg('labBank', 'Bank angle', 20, 40, 1, '°', 'Try different banks at pivotal altitude: the pylon stays put. Bank does not change pivotal altitude.')}${rg('elev', 'Pylon elevation', 0, 5000, 50, ' ft')}`;
  } else {
    el.innerHTML = `<h3>Setup</h3>
      ${rg('tas', 'Airspeed (true)', 85, 110, 1, ' kt', 'AFH: fly at maneuvering speed. C172S POH V<sub>A</sub> is 105 KIAS at 2,550 lb, less when lighter.')}
      ${rg('wind', 'Wind speed', 0, 30, 1, ' kt')}${rg('wdir', 'Wind from', 10, 360, 10, '°', 'Pylons are placed on a line perpendicular to the wind (AFH).')}
      ${rg('elev', 'Pylon elevation', 0, 5000, 50, ' ft MSL', 'Read it from the sectional chart.')}
      ${rg('r0', 'Entry distance from pylon', 1500, 4000, 50, ' ft', '')}
      <div style="font-weight:600;margin-top:8px">Reference line</div>
      <div class="seg">${[['tip', 'Eye to wingtip centre'], ['axis', 'Parallel to lateral axis (AFH)']].map(([v, n]) => `<button data-ref="${v}" aria-pressed="${P.ref === v}">${n}</button>`).join('')}</div>
      <small class="src">AFH p. 7-14: the line runs from the pilot's eyes to the pylon; it may sit ahead, behind, above or below the wingtip and differs by airplane and seat.</small>
      <div style="font-weight:600;margin-top:8px">First turn</div>
      <div class="seg">${[['R', 'Right turn first'], ['L', 'Left turn first']].map(([v, n]) => `<button data-first="${v}" aria-pressed="${P.first === v}">${n}</button>`).join('')}</div>
      <small class="src">Either direction works; the first turn is always made into the wind (AFH p. 7-17).</small>
      <div style="font-weight:600;margin-top:8px">Pylon spacing</div>
      <div class="seg" id="spSeg">${[['45', 'Diagonals 45° (Fig. 7-10)'], ['short', 'Short legs, 3–5 s']].map(([v, n]) => `<button data-sp="${v}" aria-pressed="${P.spacing === v}">${n}</button>`).join('')}</div>
      <div id="geo" class="src"></div>`;
  }
  el.querySelectorAll('input[type=range]').forEach(inp => inp.addEventListener('input', () => { P[inp.dataset.k] = +inp.value; $('#o_' + inp.dataset.k).innerHTML = ({ tas: 1, wind: 1, labWind: 1 })[inp.dataset.k] ? sp(+inp.value) : inp.value + ({ wdir: '°', elev: P.mode === 'lab' ? ' ft' : ' ft MSL', r0: ' ft', labBank: '°' })[inp.dataset.k]; rebuildSoon(); }));
  el.querySelectorAll('[data-ref]').forEach(b => b.onclick = () => { P.ref = b.dataset.ref; el.querySelectorAll('[data-ref]').forEach(x => x.setAttribute('aria-pressed', x === b)); rebuild(); });
  el.querySelectorAll('[data-first]').forEach(b => b.onclick = () => { P.first = b.dataset.first; el.querySelectorAll('[data-first]').forEach(x => x.setAttribute('aria-pressed', x === b)); rebuild(); });
  el.querySelectorAll('[data-sp]').forEach(b => b.onclick = () => { P.spacing = b.dataset.sp; el.querySelectorAll('[data-sp]').forEach(x => x.setAttribute('aria-pressed', x === b)); rebuild(); });
  el.querySelectorAll('[data-lab]').forEach(b => b.onclick = () => { P.lab = b.dataset.lab; setupCard(); rebuild(); });
  el.querySelectorAll('[data-fix]').forEach(b => b.onclick = () => { P.fix = b.dataset.fix === 'true'; setupCard(); rebuild(); playing = true; setPlay(); });
  el.querySelectorAll('[data-cmp]').forEach(b => b.onclick = () => { P.compare = b.dataset.cmp === 'true'; el.querySelectorAll('[data-cmp]').forEach(x => x.setAttribute('aria-pressed', x === b)); rebuild(); });
}
function geoNote() {
  const g = $('#geo'); if (!g || SIM.kind !== 'eight') return;
  const bad = SIM.bankMax > 40;
  g.innerHTML = `Steepest bank <b class="${bad ? 'warn' : ''}">${SIM.bankMax.toFixed(0)}°</b>${bad ? ' · over the ACS limit of 40°: move the entry point farther out' : ' (ACS: not to exceed 40°)'} · diagonals ${Math.round(Math.abs(SIM.diag - 180))}° off the downwind heading · straight-and-level between pylons about ${SIM.legT.toFixed(0)} s${P.spacing === '45' ? ' (AFH text: 3 to 5 s; choose Short legs for that)' : ''} · pylons ${fmt(2 * Math.hypot(SIM.pylons[0].x - SIM.pylons[1].x, SIM.pylons[0].y - SIM.pylons[1].y) / 2)} ft apart. Closer to the pylon means a steeper bank at the same pivotal altitude (AFH Figure 7-14).`;
}
function keysBar() {
  const el = $('#keys'), S = SIM.S, out = [];
  if (SIM.kind === 'eight') {
    const find = (f) => { let b = -1; S.forEach((q, i) => { if (f(q, i) && (b < 0)) b = i; }); return b; };
    const ext = (pi, mx) => { let b = -1; S.forEach((q, i) => { if (q.kind === 'turn' && q.pyl === pi && q.phase !== 'rollin' && q.phase !== 'rollout' && (b < 0 || (mx ? q.h > S[b].h : q.h < S[b].h))) b = i; }); return b; };
    out.push([`Entry (${Math.round(Math.abs(SIM.diag - 180))}°)`, 0], ['Roll-in, Pylon 1', SIM.e0]);
    if (SIM.wind > 0) { out.push(['Lowest (into wind), Pylon 1', ext(0, false)], ['Highest (downwind), Pylon 1', ext(0, true)]); }
    out.push(['Straight and level', find(q => q.kind === 'leg' && q.pyl === 1)]);
    out.push(['Roll-in, Pylon 2', find(q => q.kind === 'turn' && q.pyl === 1)]);
    if (SIM.wind > 0) { out.push(['Lowest, Pylon 2', ext(1, false)], ['Highest, Pylon 2', ext(1, true)]); }
    out.push([`Exit (${Math.round(Math.abs(SIM.diag - 180))}°)`, SIM.x0]);
  } else if (SIM.fix0 > 0) {
    const climb = SIM.S[SIM.fix0].h < SIM.labPA;
    out.push(['Start', 0], ['Drift builds', Math.round(SIM.fix0 * 0.6)], [climb ? 'Start the climb' : 'Start the descent', SIM.fix0], [climb ? 'Climbing' : 'Descending', Math.round((SIM.fix0 + SIM.fixOk) / 2)], ['Back on the line', SIM.fixOk], ['End', SIM.N - 1]);
  } else if (SIM.windLab) { let dn = 0; S.forEach((q, i) => { if (q.hw < S[dn].hw) dn = i; }); const c1 = S.findIndex(q => q.hw < 0), c2 = S.findIndex((q, i) => i > dn && q.hw > 0);
    out.push(['Into the wind', 0], ['Crosswind, speeding up', c1], ['Downwind', dn], ['Crosswind, slowing down', c2], ['End', SIM.N - 1]);
  } else if (['above', 'below', 'fast', 'slow'].includes(P.lab)) { out.push(['Start', 0], ['Drift builds', Math.round(SIM.N * 0.5)], ['Largest drift', SIM.N - 1]); }
  else { out.push(['Start', 0], ['¼ turn', Math.round(SIM.N * 0.2)], ['½ turn', Math.round(SIM.N * 0.4)], ['End', SIM.N - 1]); }
  el.innerHTML = out.filter(o => o[1] >= 0).map(([n, i]) => `<button data-i="${i}">${n}</button>`).join('');
  el.querySelectorAll('button').forEach(b => b.onclick = () => { playing = false; setPlay(); tNow = +b.dataset.i * DT; dirty = true; });
}

/* ---------------- HUD ---------------- */
function hud(q) {
  $('#hAlt').textContent = fmt(q.h + P.elev);
  $('#hPa').textContent = fmt((SIM.kind === 'lab' ? q.pal : q.pa) + P.elev);
  $('#hGs').textContent = sp(q.gs);
  $('#hVs').textContent = (q.vs > 30 ? '+' : q.vs < -30 ? '−' : '') + fmt(Math.abs(Math.round(q.vs / 10) * 10));
  $('#hBank').textContent = Math.abs(q.phi * R2D).toFixed(0) + '°' + (Math.abs(q.phi) > 0.02 ? (q.phi > 0 ? ' R' : ' L') : '');
  const rel = pylonRel(q), el = $('#pyl');
  if (SIM.kind === 'lab' && P.lab === 'descend') { const d = q.h - SIM.labPA; el.className = Math.abs(d) < 40 ? 'ok' : 'off'; el.textContent = Math.abs(d) < 40 ? '✓ At pivotal altitude: the reference line has stopped moving across the ground' : d > 0 ? `Above pivotal altitude by ${fmt(d)} ft: the reference line slides rearward` : `Below pivotal altitude by ${fmt(-d)} ft: the reference line slides forward`; }
  else if (q.kind === 'exit') { el.className = ''; el.textContent = `Wings level · exiting ${Math.round(Math.abs(SIM.diag - 180))}° to downwind`; }
  else if (q.kind !== 'turn') { el.className = ''; el.textContent = `Wings level · next: Pylon ${rel.pi + 1}`; }
  else if (SIM.kind === 'lab' && q.labFix === 1 && Math.abs(rel.ahead) >= 1.5 && (SIM.S[SIM.fix0].h < SIM.labPA ? q.h > q.pal : q.h < q.pal)) { el.className = 'off'; el.textContent = `Pylon ${Math.abs(rel.ahead).toFixed(0)}° ${rel.ahead < 0 ? 'behind' : 'ahead'}, coming back → ease ${q.h > q.pal ? 'down' : 'up'} to pivotal altitude`; }
  else if (Math.abs(rel.ahead) < 1.5) { el.className = 'ok'; el.textContent = `✓ Pylon ${SIM.kind === 'lab' ? '' : rel.pi + 1} on the reference line`; }
  else { el.className = 'off'; el.textContent = rel.ahead > 0 ? `Pylon ${Math.abs(rel.ahead).toFixed(0)}° ahead of the line → ${SIM.kind === 'lab' ? (q.labFix ? 'descend' : 'airplane is above pivotal altitude') : 'descend'}` : `Pylon ${Math.abs(rel.ahead).toFixed(0)}° behind the line → ${SIM.kind === 'lab' ? (q.labFix ? 'climb' : 'airplane is below pivotal altitude') : 'climb'}`; }
  const m = Math.floor(tNow / 60), s = Math.floor(tNow % 60); $('#tlab').textContent = `${m}:${String(s).padStart(2, '0')} / ${Math.floor(SIM.dur / 60)}:${String(Math.floor(SIM.dur % 60)).padStart(2, '0')}`;
  $('#tl').value = Math.round(tNow / SIM.dur * 1000);
  // wind indicator: project the wind direction onto the screen
  const wv = windVec(), wl = Math.hypot(wv.x, wv.z);
  if (SIM.wind > 0 && wl > 0) {
    const a = proj(plane.position.clone()), b = proj(plane.position.clone().add(new THREE.Vector3(wv.x / wl * 200, 0, wv.z / wl * 200)));
    const ang = Math.atan2(b.x - a.x, -(b.y - a.y)); $('#wa').setAttribute('transform', `rotate(${(ang * R2D + 180).toFixed(1)})`); $('#windArrow').style.opacity = 1;
    $('#windTxt').textContent = `Wind ${String(SIM.wdir).padStart(3, '0')}° at ${sp(SIM.wind)}`;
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
document.querySelectorAll('#views button').forEach(b => b.onclick = () => { if (b.dataset.seat && b.dataset.seat !== P.seat) { P.seat = b.dataset.seat; rebuild(); } setView(b.dataset.v); });
document.querySelectorAll('#modes button').forEach(b => b.onclick = () => { P.mode = b.dataset.mode; document.querySelectorAll('#modes button').forEach(x => x.setAttribute('aria-pressed', x === b)); setupCard(); rebuild(); tNow = 0; });
$('#tTrack').onchange = e => { show.track = e.target.checked; applyToggles(); };
$('#tWall').onchange = e => { show.wall = e.target.checked; applyToggles(); };
$('#tLines').onchange = e => { show.lines = e.target.checked; };
$('#qual').value = ULTRA ? 'ultra' : LIGHT ? 'light' : 'high'; if (!bigTex) $('#qual').querySelector('[value=ultra]').disabled = true;
$('#qual').onchange = e => { store.set('eop-quality2', e.target.value); location.reload(); };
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
  const lw = P.mode === 'lab' && P.lab === 'wind'; // wind case: side by side shows the airplane that holds one altitude next to the one that flies pivotal altitude
  const s = P.mode === 'lab' ? simLab(lw ? Object.assign({}, P, { hold: P.compare || !P.fix }) : P) : simEight(P);
  if (!s) { $('#now').innerHTML = '<h2>Try a farther entry distance</h2><p>The eight could not be laid out with these settings.</p>'; return; }
  SIM = s; tNow = P.mode === 'lab' ? 0 : frac * SIM.dur;
  SIM2 = P.mode === 'lab' && P.compare && ['above', 'below', 'fast', 'slow'].includes(P.lab) ? simLab(Object.assign({}, P, { lab: 'at', labDur: SIM.dur })) : lw && P.compare ? simLab(Object.assign({}, P, { hold: false })) : null;
  buildPath(); keysBar(); drawBands(); geoNote(); if (view === 'top') fitTop(); dirty = true;
}

/* ---------------- loop ---------------- */
function resize() { const w = viewEl.clientWidth, h = viewEl.clientHeight; R.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); drawBands(); }
new ResizeObserver(resize).observe(viewEl);
let last = performance.now(), tAbs = 0, pr = DPR, slow = 0;
const PR_MIN = LIGHT ? 0.75 : Math.min(window.devicePixelRatio || 1, 2) * 0.75;
let prevLive = 0, prevCard = 0, lastDraw = 0, needDraw = true, lastTouch = 0;
// Draw only when something changes: while playing (up to 60 fps, even on 120 Hz screens), while the user drags or
// orbits, and right after a change. When paused and untouched it redraws a few times a second (smoke, clouds).
orbit.addEventListener('change', () => { needDraw = true; });
['pointerdown', 'pointermove', 'wheel', 'touchstart', 'touchmove'].forEach(ev => R.domElement.addEventListener(ev, () => { lastTouch = performance.now(); }, { passive: true }));
new ResizeObserver(() => { needDraw = true; }).observe(viewEl);
function frame(now) {
  requestAnimationFrame(frame);
  const busy = playing || dirty || needDraw || now - lastTouch < 1500;
  if (now - lastDraw < (busy ? 15 : 250)) return;
  lastDraw = now; needDraw = false;
  const raw = (now - last) / 1000, dt = Math.min(0.1, raw); last = now; tAbs += dt;
  // keep it smooth on slower computers: lower the render resolution if frames drop below about 30 fps
  if (document.hasFocus() && document.visibilityState === 'visible' && model) {
    if (busy && raw > 1 / 28 && raw < 0.5) { if (++slow > 45 && pr > PR_MIN) { pr = Math.max(PR_MIN, pr - 0.25); R.setPixelRatio(pr); resize(); slow = 0; } } else slow = Math.max(0, slow - 1);
  }
  if (SIM && playing) { tNow += dt * speed; if (SIM.kind === 'lab' && tNow >= SIM.dur - DT) { tNow = SIM.dur - DT; playing = false; setPlay(); dirty = true; } else tNow = wrapT(tNow); }
  if (SIM && model) {
    if (cmpOn()) renderCompare(dt, tAbs, now);
    else {
      const w = viewEl.clientWidth, h = viewEl.clientHeight; VP = { x: 0, y: 0, w, h };
      if (cmpTags[0].style.display !== 'none') { cmpTags.forEach(t => t.style.display = 'none'); $('#pyl').style.visibility = ''; $('#mini').style.visibility = ''; }
      if (Math.abs(cam.aspect - w / h) > 1e-4) { cam.aspect = w / h; cam.updateProjectionMatrix(); }
      updateScene(dt, tAbs); if (now - prevLive > 33) { updateLive(cur); prevLive = now; } setCamera(); R.render(scene, cam); drawOverlay();
    }
    // instrument strip, minimap and chart about 10 times a second; the side-panel text about 4 times a second
    if (dirty || (playing && now - prevHud > 100)) { hud(cur); drawMini(); drawProfile(); prevHud = now; }
    if (dirty || (playing && now - prevCard > 250)) { nowCard(cur); mathCard(cur); prevCard = now; }
    dirty = false;
  }
}

/* ---------------- start ---------------- */
setupCard();
try { buildGround(); buildPylons(); PYL.forEach(g => mergeStatic(g)); buildEffects(); } catch (err) { console.error(err); }
rebuild();
resize(); setView('cockpit');
loadModel().then(() => { $('#load').remove(); playing = true; setPlay(); }).catch(err => { $('#load').innerHTML = '<div>Could not load the airplane model.<small>' + (err && err.message || err) + '</small></div>'; });
requestAnimationFrame(frame);
})();
