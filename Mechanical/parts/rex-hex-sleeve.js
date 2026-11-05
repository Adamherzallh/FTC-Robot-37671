// 8mm REX motor shaft -> 1/2" hex sleeve, for AndyMark compliant wheels on a
// goBILDA Yellow Jacket (24mm shaft). Writes rex-hex-sleeve.stl next to this file.
// Run: node rex-hex-sleeve.js   (no dependencies)
//
// Print flange-down, PETG or nylon, 100% infill. Tweak the fit numbers below
// after a test print: bore too tight -> raise BORE_*, wheel too loose -> raise HEX_AF.
const fs = require('fs');
const path = require('path');

// All mm.
const HEX_AF = 12.6;      // outer hex across flats (1/2" = 12.7; wheel bore is undersized, press fit)
const BORE_AF = 7.25;     // REX flats (shaft is 7.0 across flats)
const BORE_DIA = 8.25;    // REX ground tips (shaft is 8.0)
const FLANGE_DIA = 20;    // wheel stop on the motor side
const FLANGE_T = 2;
const LENGTH = 23;        // 24mm shaft minus a 1mm spacer against the gearbox face
const HEX_CHAMFER = 0.6;  // lead-in for pressing the wheel on
const BORE_CHAMFER = 0.4; // fights elephant's foot on the bed side
const N = 720;            // rays around the axis; multiple of 12 so hex corners land on a ray

const hexR = (af, th) => {
  const sector = Math.PI / 3;
  const phi = ((th + sector / 2) % sector + sector) % sector - sector / 2;
  return af / 2 / Math.cos(phi);
};
const bore = (grow) => (th) => Math.min(hexR(BORE_AF + 2 * grow, th), BORE_DIA / 2 + grow);
const hex = (shrink) => (th) => hexR(HEX_AF - 2 * shrink, th);
const circle = (d) => () => d / 2;

// Rings from bottom (z=0, flange on the bed) to top. Two rings at the same z make a flat step.
const outer = [
  [0, circle(FLANGE_DIA)],
  [FLANGE_T, circle(FLANGE_DIA)],
  [FLANGE_T, hex(0)],
  [LENGTH - HEX_CHAMFER, hex(0)],
  [LENGTH, hex(HEX_CHAMFER)],
];
const inner = [
  [0, bore(BORE_CHAMFER)],
  [BORE_CHAMFER, bore(0)],
  [LENGTH, bore(0)],
];

const ring = ([z, rFn]) => Array.from({ length: N }, (_, i) => {
  const th = (2 * Math.PI * i) / N;
  const r = rFn(th);
  return [r * Math.cos(th), r * Math.sin(th), z];
});
const O = outer.map(ring);
const I = inner.map(ring);

const tris = [];
// Quad a0-a1 on ring A, b0-b1 on ring B, wound so the normal follows (A->B) x (around).
const strip = (A, B) => {
  for (let i = 0; i < N; i++) {
    const j = (i + 1) % N;
    tris.push([A[i], A[j], B[j]], [A[i], B[j], B[i]]);
  }
};
for (let k = 0; k + 1 < O.length; k++) strip(O[k], O[k + 1]); // outside, facing out
for (let k = 0; k + 1 < I.length; k++) strip(I[k + 1], I[k]); // bore, facing the axis
strip(I[0], O[0]);                                              // bottom face, facing down
strip(O[O.length - 1], I[I.length - 1]);                        // top face, facing up

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

const buf = Buffer.alloc(84 + tris.length * 50);
buf.write('rex-hex-sleeve', 0);
buf.writeUInt32LE(tris.length, 80);
let off = 84;
let volume = 0;
for (const [a, b, c] of tris) {
  const n = cross(sub(b, a), sub(c, a));
  const len = Math.hypot(...n) || 1;
  for (const v of [n.map((x) => x / len), a, b, c]) for (const x of v) { buf.writeFloatLE(x, off); off += 4; }
  off += 2;
  volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
}
const out = path.join(__dirname, 'rex-hex-sleeve.stl');
fs.writeFileSync(out, buf);
console.log(`${out}\n${tris.length} triangles, volume ${volume.toFixed(0)} mm^3`);
