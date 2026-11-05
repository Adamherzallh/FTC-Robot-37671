// 80T HTD 5 mm ring pulley for the turret: driven by a 16T pinion (5:1), bolted to
// the turret deck, Ø100 bore so balls feed up through it. Writes turret-ring-pulley.stl
// next to this file. Run: node turret-ring-pulley.js   (no dependencies)
//
// Print with the tab flange on the bed (the STL is already that way up), no supports:
// PETG or nylon, 0.16 mm layers, 5-6 walls, 40% infill. The top flange has a 35 deg
// underside so it self-supports, and the groove roofs are ~3.8 mm bridges.
// Mount it the other way up from the print: the tab flange goes nearest the turret deck.
// Tweak after a test print: belt binds or rides high -> raise GROOVE_CLEAR.
//
// Tooth form: an APPROXIMATION of the HTD curvilinear groove, not Gates' tooling profile.
// Each groove is three tangent arcs: root arc, larger flank arc, and a convex tip fillet.
// The arcs are sized to hit the commonly published 5M groove (about 2.15 deep, about 3.78
// wide at the OD). Print a wedge and test it on the real belt before trusting it.
const fs = require('fs');
const path = require('path');

// All mm. Belt numbers.
const TEETH = 80;
const PITCH = 5;
const PLD = 0.5715;          // pitch line to tooth tip, HTD 5M (OD = PD - 1.143)
const BELT_W = 9;
const BELT_CLEAR = 1;        // total axial slack between the flanges, so channel = 10
// Groove shape, sizes before GROOVE_CLEAR.
const GROOVE_DEPTH = 2.15;   // belt tooth is 2.06 tall
const R_ROOT = 1.49;         // root arc
const R_FLANK = 4.3;         // flank arc, tangent to the root arc
const ROOT_ARC_DEG = 55;     // where root arc hands over to flank arc
const R_TIP = 0.4;           // convex fillet at the tooth tip
const GROOVE_CLEAR = 0.05;   // grows the groove per side for print squish; OD stays put
// Flanges. The tab flange is on the bed when printing and against the deck when mounted.
const OUTER_FLANGE_T = 3;    // tab is this thick too; at 1.5 a stall into the stop would likely crack it
const FLANGE_OVER = 3;       // outer flange radius past the tooth tips
const TOP_FLANGE_T = 1.5;
const TOP_LEDGE = 0.2;       // flat roof past the tooth tips before the cone starts
const TOP_RIM = 0.4;         // vertical rim, so the flange edge isn't a knife
const TOP_CONE_DEG = 35;     // underside angle from the flange plane
// Bore and fixing.
const BORE_D = 100;          // ball clearance (Nectar 91.4)
const HOLE_D = 4.3;          // M4 clearance
const HOLE_BC = 112;         // leaves ~3.85 mm to the bore and ~2.7 mm to the groove root
const HOLES = 6;             // 60 deg apart, first on +X
const BORE_CHAMFER = 0.4;    // fights elephant's foot on the bed side
const HOLE_CHAMFER = 0.3;
// Stop tab for the +/-135 deg hard stop, at 180 deg.
const TAB_W = 10;
const TAB_R = 82;            // fixed stop blocks start at r 76 (bearing rim r 75): 6 mm of contact
const TAB_FILLET = 2;        // root fillet to the flange, printed tabs crack at a sharp corner
const N = 360;               // segments on a full circle
const N_HOLE = 48;

const PD = (TEETH * PITCH) / Math.PI;
const OD = PD - 2 * PLD;
const R_OD = OD / 2;
const R_FLANGE = R_OD + FLANGE_OVER;
const CHANNEL = BELT_W + BELT_CLEAR;

const circle = (r, n = N, cx = 0, cy = 0) => Array.from({ length: n }, (_, i) => {
  const a = (2 * Math.PI * i) / n;
  return [cx + r * Math.cos(a), cy + r * Math.sin(a)];
});
const lerp = (a, b, k) => a + (b - a) * k;

// One side of a groove, from the root centre out to the tooth tip.
// u = along the OD from the groove centre, h = depth below the OD.
const halfGroove = () => {
  const phi1 = (ROOT_ARC_DEG * Math.PI) / 180;
  const c1h = GROOVE_DEPTH - R_ROOT;
  const rRoot = R_ROOT + GROOVE_CLEAR;
  const rFlank = R_FLANK + GROOVE_CLEAR;
  const c2u = (R_ROOT - R_FLANK) * Math.sin(phi1);
  const c2h = c1h + (R_ROOT - R_FLANK) * Math.cos(phi1);
  const reach = rFlank + R_TIP;
  const uf = c2u + Math.sqrt(reach * reach - (R_TIP - c2h) ** 2); // fillet centre, tangent to the OD
  const phi2 = Math.atan2(uf - c2u, R_TIP - c2h);
  const pts = [];
  for (let k = 0; k <= 5; k++) {
    const p = lerp(0, phi1, k / 5);
    pts.push([rRoot * Math.sin(p), c1h + rRoot * Math.cos(p)]);
  }
  for (let k = 1; k <= 4; k++) {
    const p = lerp(phi1, phi2, k / 4);
    pts.push([c2u + rFlank * Math.sin(p), c2h + rFlank * Math.cos(p)]);
  }
  for (let k = 1; k <= 3; k++) {
    const p = lerp(phi2, 0, k / 3);
    pts.push([uf - R_TIP * Math.sin(p), R_TIP - R_TIP * Math.cos(p)]);
  }
  const tipHalfWidth = Math.PI * R_OD / TEETH - uf;
  if (tipHalfWidth <= 0) throw new Error('grooves run into each other: no flat left on the tooth tip');
  return pts;
};

// Tooth outline, CCW. Grooves wrap onto the OD circle.
const teethOutline = () => {
  const half = halfGroove();
  const groove = [...half.slice(1).reverse().map(([u, h]) => [-u, h]), ...half];
  const out = [];
  for (let t = 0; t < TEETH; t++) {
    const centre = (2 * Math.PI * t) / TEETH;
    for (const [u, h] of groove) {
      const a = centre + u / R_OD;
      const r = R_OD - h;
      out.push([r * Math.cos(a), r * Math.sin(a)]);
    }
  }
  return out;
};

// Outer flange outline with the tab at 180 deg, CCW. Fillets are tangent to circle and tab side.
const flangeOutline = () => {
  const yc = TAB_W / 2 + TAB_FILLET;
  const uc = Math.sqrt((R_FLANGE + TAB_FILLET) ** 2 - yc * yc);
  const delta = Math.atan2(yc, uc);
  const out = [];
  const steps = Math.round(N * (1 - delta / Math.PI));
  for (let i = 0; i <= steps; i++) {
    const a = lerp(-Math.PI + delta, Math.PI - delta, i / steps);
    out.push([R_FLANGE * Math.cos(a), R_FLANGE * Math.sin(a)]);
  }
  for (let k = 1; k <= 6; k++) {
    const a = lerp(-delta, -Math.PI / 2, k / 6);
    out.push([-uc + TAB_FILLET * Math.cos(a), yc + TAB_FILLET * Math.sin(a)]);
  }
  const endA = Math.asin(TAB_W / 2 / TAB_R);
  for (let k = 0; k <= 6; k++) {
    const a = lerp(Math.PI - endA, Math.PI + endA, k / 6);
    out.push([TAB_R * Math.cos(a), TAB_R * Math.sin(a)]);
  }
  for (let k = 0; k < 6; k++) {
    const a = lerp(Math.PI / 2, delta, k / 6);
    out.push([-uc + TAB_FILLET * Math.cos(a), -yc + TAB_FILLET * Math.sin(a)]);
  }
  return out;
};

// Ear clipping for a CCW polygon with holes: holes get bridged in, then ears are cut off.
const area2 = (p) => p.reduce((a, q, i) => {
  const r = p[(i + 1) % p.length];
  return a + q[0] * r[1] - r[0] * q[1];
}, 0);
const turn = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
const same = (a, b) => a[0] === b[0] && a[1] === b[1];
const triangulate = (outer, holes = []) => {
  const want = area2(outer) - holes.reduce((a, h) => a + Math.abs(area2(h)), 0);
  const cw = holes.map((h) => (area2(h) > 0 ? h.slice().reverse() : h));
  let poly = outer.slice();
  cw.forEach((hole, n) => {
    const hi = hole.reduce((best, q, i) => (q[0] > hole[best][0] ? i : best), 0);
    const m = hole[hi];
    const blocked = (p) => [poly, ...cw.slice(n)].some((loop) => loop.some((u, i) => {
      const v = loop[(i + 1) % loop.length];
      if (same(u, p) || same(v, p) || same(u, m) || same(v, m)) return false;
      return turn(p, m, u) * turn(p, m, v) <= 0 && turn(u, v, p) * turn(u, v, m) <= 0;
    }));
    const order = poly.map((_, i) => i).sort((a, b) => Math.hypot(poly[a][0] - m[0], poly[a][1] - m[1]) - Math.hypot(poly[b][0] - m[0], poly[b][1] - m[1]));
    const b = order.find((i) => {
      const p = poly[i];
      const before = poly[(i + poly.length - 1) % poly.length];
      const after = poly[(i + 1) % poly.length];
      const a1 = turn(before, p, m) > 0;
      const a2 = turn(p, after, m) > 0;
      const inCone = turn(before, p, after) >= 0 ? a1 && a2 : a1 || a2;
      return inCone && !blocked(p);
    });
    if (b === undefined) throw new Error('no bridge found for a hole');
    poly = [...poly.slice(0, b + 1), ...hole.slice(hi), ...hole.slice(0, hi), m, poly[b], ...poly.slice(b + 1)];
  });
  const size = poly.length;
  const prev = poly.map((_, i) => (i + size - 1) % size);
  const next = poly.map((_, i) => (i + 1) % size);
  const out = [];
  let left = size;
  let i = 0;
  let stall = 0;
  while (left > 2) {
    const p = prev[i];
    const q = next[i];
    const [A, B, C] = [poly[p], poly[i], poly[q]];
    let ear = turn(A, B, C) > 1e-12;
    if (same(A, C)) { // leftover bridge spike, no area
      next[p] = q; prev[q] = p; left--; i = q; stall = 0; continue;
    }
    for (let j = next[q]; ear && j !== p; j = next[j]) {
      const P = poly[j];
      if (same(P, A) || same(P, B) || same(P, C)) continue;
      if (turn(A, B, P) >= -1e-12 && turn(B, C, P) >= -1e-12 && turn(C, A, P) >= -1e-12) ear = false;
    }
    if (ear) {
      out.push([A, B, C]);
      next[p] = q; prev[q] = p; left--; stall = 0;
    } else if (++stall > left) throw new Error('triangulation stuck: polygon is not simple');
    i = q;
  }
  const got = out.reduce((a, [A, B, C]) => a + turn(A, B, C), 0);
  if (Math.abs(got - want) > 1e-6 * Math.abs(want)) throw new Error(`triangulation area ${got / 2} vs ${want / 2}`);
  return out;
};

const tris = [];
const lift = (poly, z) => poly.map(([x, y]) => [x, y, z]);
// Quad a0-a1 on ring A, b0-b1 on ring B, wound so the normal follows (around) x (A->B).
const strip = (A, B) => {
  for (let i = 0; i < A.length; i++) {
    const j = (i + 1) % A.length;
    tris.push([A[i], A[j], B[j]], [A[i], B[j], B[i]]);
  }
};
const face = (outer, holes, z, up) => {
  for (const [a, b, c] of triangulate(outer, holes)) {
    const [p, q, r] = [[...a, z], [...b, z], [...c, z]];
    tris.push(up ? [p, q, r] : [p, r, q]);
  }
};

const zFlangeTop = OUTER_FLANGE_T;
const zRoof = zFlangeTop + CHANNEL;
const zRim = zRoof + TOP_FLANGE_T - TOP_RIM;
const zTop = zRoof + TOP_FLANGE_T;
const rRoof = R_OD + TOP_LEDGE;
const rTop = rRoof + (zRim - zRoof) / Math.tan((TOP_CONE_DEG * Math.PI) / 180);

const flange = flangeOutline();
const teeth = teethOutline();
const bore = circle(BORE_D / 2);
const boreBed = circle(BORE_D / 2 + BORE_CHAMFER);
const roof = circle(rRoof);
const rimTop = circle(rTop);
const holeAt = (r) => Array.from({ length: HOLES }, (_, k) => {
  const a = (2 * Math.PI * k) / HOLES;
  return circle(r, N_HOLE, (HOLE_BC / 2) * Math.cos(a), (HOLE_BC / 2) * Math.sin(a));
});
const holes = holeAt(HOLE_D / 2);
const holesBed = holeAt(HOLE_D / 2 + HOLE_CHAMFER);

// Bed face and top face, both pierced by the bore and the bolt holes.
face(flange, [boreBed, ...holesBed], 0, false);
face(rimTop, [bore, ...holes], zTop, true);
// Outside, bottom to top.
strip(lift(flange, 0), lift(flange, zFlangeTop));
face(flange, [teeth], zFlangeTop, true);
strip(lift(teeth, zFlangeTop), lift(teeth, zRoof));
face(roof, [teeth], zRoof, false);
strip(lift(roof, zRoof), lift(rimTop, zRim));
strip(lift(rimTop, zRim), lift(rimTop, zTop));
// Bore and holes, facing into the void.
strip(lift(bore, BORE_CHAMFER), lift(boreBed, 0));
strip(lift(bore, zTop), lift(bore, BORE_CHAMFER));
holes.forEach((h, k) => {
  strip(lift(h, HOLE_CHAMFER), lift(holesBed[k], 0));
  strip(lift(h, zTop), lift(h, HOLE_CHAMFER));
});

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

const buf = Buffer.alloc(84 + tris.length * 50);
buf.write('turret-ring-pulley', 0);
buf.writeUInt32LE(tris.length, 80);
let off = 84;
let volume = 0;
const min = [Infinity, Infinity, Infinity];
const max = [-Infinity, -Infinity, -Infinity];
const edges = new Map();
const key = (v) => v.map(Math.fround).join();
for (const [a, b, c] of tris) {
  const n = cross(sub(b, a), sub(c, a));
  const len = Math.hypot(...n) || 1;
  for (const v of [n.map((x) => x / len), a, b, c]) for (const x of v) { buf.writeFloatLE(x, off); off += 4; }
  off += 2;
  volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
  for (const v of [a, b, c]) v.forEach((x, i) => { min[i] = Math.min(min[i], x); max[i] = Math.max(max[i], x); });
  for (const [u, v] of [[a, b], [b, c], [c, a]]) {
    const e = `${key(u)}>${key(v)}`;
    edges.set(e, (edges.get(e) || 0) + 1);
  }
}
for (const [e, count] of edges) {
  const [u, v] = e.split('>');
  if (count !== 1 || edges.get(`${v}>${u}`) !== 1) throw new Error(`mesh not closed at edge ${e}`);
}
if (volume <= 0) throw new Error('mesh is inside out');

const out = path.join(__dirname, 'turret-ring-pulley.stl');
fs.writeFileSync(out, buf);
const halfRoot = R_OD - GROOVE_DEPTH - GROOVE_CLEAR;
console.log(`${out}\n${tris.length} triangles, volume ${volume.toFixed(0)} mm^3, closed`);
console.log(`bbox ${min.map((x) => x.toFixed(2))} to ${max.map((x) => x.toFixed(2))}`);
console.log(`PD ${PD.toFixed(2)}, tooth OD ${OD.toFixed(2)}, root dia ${(2 * halfRoot).toFixed(2)}, channel ${CHANNEL}, height ${zTop}`);
console.log(`wall: hole to root ${(halfRoot - HOLE_BC / 2 - HOLE_D / 2).toFixed(2)}, hole to bore ${(HOLE_BC / 2 - HOLE_D / 2 - BORE_D / 2).toFixed(2)}; flange r ${R_FLANGE.toFixed(2)} (tab side), ${rTop.toFixed(2)} (top)`);
