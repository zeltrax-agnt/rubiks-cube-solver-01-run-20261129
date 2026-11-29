// A Rubik's Cube solver: an original implementation of Kociemba's two-phase
// algorithm, written from scratch for the rubiks-cube-solver-01 bounty.
//
// How it works, in brief:
//  * The cube is modelled in cubie form (corner/edge permutation + orientation).
//    The six basic face turns are derived at startup from a first-principles 3D
//    model of the 54 facelets, so the move definitions come from the geometry
//    of the cube itself, not from any solver library.
//  * Phase 1 drives the cube into the subgroup G1 (all corners/edges oriented,
//    middle-slice edges in the slice) with pruning tables over the twist, flip
//    and slice coordinates. Phase 2 solves inside G1 with pruning tables over
//    the corner/edge permutation coordinates. Both phases search by iterative
//    deepening, keeping the shortest solution found inside a fixed node budget
//    (deterministic: nodes are counted, the wall clock is never read).
//  * The search is repeated for the three choices of which axis is the "free"
//    (U/D, R/L, F/B) axis, by rotating the cube and mapping the moves back.
//    The shortest solution over all axes wins.
//
// Input:  $MAKEFUN_INPUT_DIR/<id>/cube.txt (Kociemba facelet order U,R,F,D,L,B)
// Output: $MAKEFUN_OUTPUT_DIR/<id>/solution.txt, moves separated by spaces.
//
// Node 22, no dependencies, node:fs only.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ 3D model
// A facelet is a cubie position (x,y,z in {-1,0,1}) plus an outward normal.
// Faces in Kociemba order U,R,F,D,L,B; local index row-major as the face is
// seen from outside, U up for the side faces, F at the bottom of U's picture
// and F at the top of D's.

const FACES = 'URFDLB';

function localIndex(face: number, x: number, y: number, z: number): number {
  switch (face) {
    case 0: return (z + 1) * 3 + (x + 1); // U
    case 1: return (1 - y) * 3 + (1 - z); // R
    case 2: return (1 - y) * 3 + (x + 1); // F
    case 3: return (1 - z) * 3 + (x + 1); // D
    case 4: return (1 - y) * 3 + (z + 1); // L
    default: return (1 - y) * 3 + (1 - x); // B
  }
}

function faceOfNormal(n: number[]): number {
  if (n[1] === 1) return 0;
  if (n[0] === 1) return 1;
  if (n[2] === 1) return 2;
  if (n[1] === -1) return 3;
  if (n[0] === -1) return 4;
  return 5;
}

function slotOf(p: number[], n: number[]): number {
  return faceOfNormal(n) * 9 + localIndex(faceOfNormal(n), p[0], p[1], p[2]);
}

// The 54 slots as [position, normal], indexed by global slot number.
const SLOTS: [number[], number[]][] = (() => {
  const out: [number[], number[]][] = new Array(54);
  const dirs = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
  for (const x of [-1, 0, 1])
    for (const y of [-1, 0, 1])
      for (const z of [-1, 0, 1]) {
        if (Math.abs(x) + Math.abs(y) + Math.abs(z) < 1) continue;
        const p = [x, y, z];
        for (const n of dirs) {
          if ((n[0] !== 0 && n[0] === x) || (n[1] !== 0 && n[1] === y) || (n[2] !== 0 && n[2] === z)) {
            out[slotOf(p, n)] = [p, n];
          }
        }
      }
  return out;
})();

// Right-hand-rule rotations by 90 degrees.
const Rx90 = (v: number[]): number[] => [v[0], -v[2], v[1]];
const RxM90 = (v: number[]): number[] => [v[0], v[2], -v[1]];
const Ry90 = (v: number[]): number[] => [v[2], v[1], -v[0]];
const RyM90 = (v: number[]): number[] => [-v[2], v[1], v[0]];
const Rz90 = (v: number[]): number[] => [-v[1], v[0], v[2]];
const RzM90 = (v: number[]): number[] => [v[1], -v[0], v[2]];

// A face turn, clockwise as seen from outside: [rotation, layer axis, layer value].
const TURNS: [(v: number[]) => number[], number, number][] = [
  [RyM90, 1, 1], // U
  [RxM90, 0, 1], // R
  [RzM90, 2, 1], // F
  [Ry90, 1, -1], // D
  [Rx90, 0, -1], // L
  [Rz90, 2, -1], // B
];

// Facelet permutation of a turn: perm[dest] = src (the facelet that lands in dest).
function faceletPermOf(rot: (v: number[]) => number[], axis: number, val: number): Int32Array {
  const perm = new Int32Array(54);
  for (let i = 0; i < 54; i++) perm[i] = i;
  for (let i = 0; i < 54; i++) {
    const [p, n] = SLOTS[i];
    if (p[axis] === val) perm[slotOf(rot(p), rot(n))] = i;
  }
  return perm;
}

// Facelet permutation of a whole-cube rotation r: the facelet now in slot i
// came from the slot that r moves to i, i.e. slot(r^-1(p_i), r^-1(n_i)).
function rotationPerm(rot: (v: number[]) => number[], inv: (v: number[]) => number[]): Int32Array {
  const perm = new Int32Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = SLOTS[i];
    perm[i] = slotOf(inv(p), inv(n));
  }
  return perm;
}

// Apply a facelet permutation to a facelet string: out[i] = s[perm[i]].
function applyFaceletPerm(s: string, perm: Int32Array): string {
  const out = new Array<string>(54);
  for (let i = 0; i < 54; i++) out[i] = s[perm[i]];
  return out.join('');
}

// Compose facelet perms: apply A, then B. (A then B)[i] = A[B[i]].
function composePerms(a: Int32Array, b: Int32Array): Int32Array {
  const out = new Int32Array(54);
  for (let i = 0; i < 54; i++) out[i] = a[b[i]];
  return out;
}

function invertPerm(p: Int32Array): Int32Array {
  const out = new Int32Array(54);
  for (let i = 0; i < 54; i++) out[p[i]] = i;
  return out;
}

// ------------------------------------------------------------------ cubies
// Corner positions in Kociemba order, with the canonical facelet order
// (U/D facelet first, then the two side faces as the colour name reads).
const CORNERS: { p: number[]; sides: number[][] }[] = [
  { p: [1, 1, 1], sides: [[1, 0, 0], [0, 0, 1]] }, // URF
  { p: [-1, 1, 1], sides: [[0, 0, 1], [-1, 0, 0]] }, // UFL
  { p: [-1, 1, -1], sides: [[-1, 0, 0], [0, 0, -1]] }, // ULB
  { p: [1, 1, -1], sides: [[0, 0, -1], [1, 0, 0]] }, // UBR
  { p: [1, -1, 1], sides: [[0, 0, 1], [1, 0, 0]] }, // DFR
  { p: [-1, -1, 1], sides: [[-1, 0, 0], [0, 0, 1]] }, // DLF
  { p: [-1, -1, -1], sides: [[0, 0, -1], [-1, 0, 0]] }, // DBL
  { p: [1, -1, -1], sides: [[1, 0, 0], [0, 0, -1]] }, // DRB
];
// Edge positions; the first facelet is the U/D one (or the F/B one for the
// middle-slice edges), the second the side facelet.
const EDGES: { p: number[]; side: number[] }[] = [
  { p: [1, 1, 0], side: [1, 0, 0] }, // UR
  { p: [0, 1, 1], side: [0, 0, 1] }, // UF
  { p: [-1, 1, 0], side: [-1, 0, 0] }, // UL
  { p: [0, 1, -1], side: [0, 0, -1] }, // UB
  { p: [1, -1, 0], side: [1, 0, 0] }, // DR
  { p: [0, -1, 1], side: [0, 0, 1] }, // DF
  { p: [-1, -1, 0], side: [-1, 0, 0] }, // DL
  { p: [0, -1, -1], side: [0, 0, -1] }, // DB
  { p: [1, 0, 1], side: [1, 0, 0] }, // FR
  { p: [-1, 0, 1], side: [-1, 0, 0] }, // FL
  { p: [-1, 0, -1], side: [-1, 0, 0] }, // BL
  { p: [1, 0, -1], side: [1, 0, 0] }, // BR
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function cornerSlots(i: number): number[] {
  const c = CORNERS[i];
  return [slotOf(c.p, [0, c.p[1], 0]), slotOf(c.p, c.sides[0]), slotOf(c.p, c.sides[1])];
}
function edgeSlots(i: number): number[] {
  const e = EDGES[i];
  const first = e.p[1] !== 0 ? [0, e.p[1], 0] : [0, 0, e.p[2]];
  return [slotOf(e.p, first), slotOf(e.p, e.side)];
}

interface Cubie {
  cp: Int32Array; // cp[i] = corner cubie at position i
  co: Int32Array; // co[i] = twist of the corner at position i (0..2)
  ep: Int32Array; // ep[i] = edge cubie at position i
  eo: Int32Array; // eo[i] = flip of the edge at position i (0..1)
}

function solvedCubie(): Cubie {
  return {
    cp: Int32Array.from([0, 1, 2, 3, 4, 5, 6, 7]),
    co: new Int32Array(8),
    ep: Int32Array.from([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]),
    eo: new Int32Array(12),
  };
}

// Parse a facelet string whose centres may be permuted (a rotated cube):
// relabel the colours by the faces the centres sit on, then parse normally.
// The relabelled cube is the rotated cube seen in its own frame.
function parseFaceletsGeneral(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  const centers = [s[4], s[13], s[22], s[31], s[40], s[49]];
  if (new Set(centers).size !== 6) return null;
  const toFrame: Record<string, string> = {};
  for (let i = 0; i < 6; i++) toFrame[centers[i]] = FACES[i];
  return parseFacelets([...s].map((ch) => toFrame[ch]).join(''));
}

// Parse a 54-letter facelet string into cubie form; null when it names no cube.
function parseFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCubie();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    const sl = cornerSlots(i);
    let ori = 0;
    while (ori < 3 && s[sl[ori]] !== 'U' && s[sl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const cols = s[sl[ori]] + s[sl[(ori + 1) % 3]] + s[sl[(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(cols);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const sl = edgeSlots(i);
    const a = s[sl[0]];
    const b = s[sl[1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// The six basic face turns as cubie transforms, derived from the 3D model:
// BASIC[f] = the state of a solved cube after one clockwise turn of face f.
// A transform m acts as: newCp[to] = oldCp[m.cp[to]],
// newCo[to] = (oldCo[m.cp[to]] + m.co[to]) % 3 (and likewise for edges).
const BASIC: Cubie[] = (() => {
  const solved = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
  const out: Cubie[] = [];
  for (let f = 0; f < 6; f++) {
    const [rot, axis, val] = TURNS[f];
    const turned = parseFacelets(applyFaceletPerm(solved, faceletPermOf(rot, axis, val)));
    if (turned === null) throw new Error('internal: bad basic turn');
    out.push(turned);
  }
  return out;
})();

// Apply one basic turn (in place) to a cubie state.
function applyBasic(c: Cubie, face: number): void {
  const m = BASIC[face];
  const cp = new Int32Array(8);
  const co = new Int32Array(8);
  const ep = new Int32Array(12);
  const eo = new Int32Array(12);
  for (let to = 0; to < 8; to++) {
    const from = m.cp[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + m.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = m.ep[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + m.eo[to]) % 2;
  }
  c.cp = cp;
  c.co = co;
  c.ep = ep;
  c.eo = eo;
}

// Apply move m (face*3 + power: 0 quarter, 1 half, 2 counter-quarter).
function applyMove(c: Cubie, m: number): void {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyBasic(c, face);
}

function cloneCubie(c: Cubie): Cubie {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

function isSolved(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ------------------------------------------------------------------ combinatorics
const CNK: number[][] = (() => {
  const t: number[][] = [];
  for (let n = 0; n <= 12; n++) {
    t[n] = [];
    for (let k = 0; k <= 12; k++) {
      if (k === 0) t[n][k] = 1;
      else if (k > n) t[n][k] = 0;
      else t[n][k] = t[n - 1][k - 1] + t[n - 1][k];
    }
  }
  return t;
})();
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];

// Combination index of k sorted positions (combinadic): sum C(p_i, i+1).
function combIndex(pos: number[]): number {
  let s = 0;
  for (let i = 0; i < pos.length; i++) s += CNK[pos[i]][i + 1];
  return s;
}

// Decode a combination index into k sorted positions chosen from n.
function combDecode(index: number, n: number, k: number): number[] {
  const pos = new Array<number>(k);
  let rest = index;
  for (let i = k - 1; i >= 0; i--) {
    let p = i; // smallest p with C(p, i+1) > rest is p+1; find largest p with C(p, i+1) <= rest
    while (CNK[p + 1][i + 1] <= rest) p++;
    pos[i] = p;
    rest -= CNK[p][i + 1];
  }
  return pos;
}

// Lehmer code of a permutation of 0..k-1 (given in position order).
function permIndex(order: number[]): number {
  const k = order.length;
  let idx = 0;
  for (let i = 0; i < k; i++) {
    let smaller = 0;
    for (let j = i + 1; j < k; j++) if (order[j] < order[i]) smaller++;
    idx += smaller * FACT[k - 1 - i];
  }
  return idx;
}

function permDecode(index: number, k: number): number[] {
  const avail: number[] = [];
  for (let i = 0; i < k; i++) avail.push(i);
  const out = new Array<number>(k);
  let rest = index;
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const q = (rest / f) | 0;
    rest -= q * f;
    out[i] = avail[q];
    avail.splice(q, 1);
  }
  return out;
}

// ------------------------------------------------------------------ coordinates
// twist: base-3 number of co[0..6] (2187). flip: base-2 of eo[0..10] (2048).
// slice: combination index of the 4 middle-slice edge positions (495).
// frToBr: slice*24 + Lehmer code of the slice edges in position order (11880).
// urfToDlf: positions of corners 0..5 among 8 (28) * 720 + Lehmer code (20160).
// urToDf: positions of edges 0..5 among the 8 non-slice positions (28) * 720
//   + Lehmer code (20160). Only meaningful once in G1 (slice edges in slice).
// parity: inversion parity of the full corner permutation (0/1).

function twistOf(co: Int32Array): number {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + co[i];
  return v;
}
function flipOf(eo: Int32Array): number {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + eo[i];
  return v;
}
function sliceOf(ep: Int32Array): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  // 0 when the slice edges sit in the slice positions {8,9,10,11}
  return N_SLICE - 1 - combIndex(pos);
}
function frToBrOf(ep: Int32Array): number {
  const pos: number[] = [];
  const order: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { pos.push(i); order.push(ep[i] - 8); }
  return (N_SLICE - 1 - combIndex(pos)) * 24 + permIndex(order);
}
function urfToDlfOf(cp: Int32Array): number {
  const pos: number[] = [];
  const order: number[] = [];
  for (let i = 0; i < 8; i++) if (cp[i] >= 0 && cp[i] < 6) { pos.push(i); order.push(cp[i]); }
  return combIndex(pos) * 720 + permIndex(order);
}
function urToDfOf(ep: Int32Array): number {
  // positions of edges 0..5 among the 8 non-slice positions 0..7
  const pos: number[] = [];
  const order: number[] = [];
  for (let i = 0; i < 8; i++) if (ep[i] >= 0 && ep[i] < 6) { pos.push(i); order.push(ep[i]); }
  return combIndex(pos) * 720 + permIndex(order);
}
function parityOf(cp: Int32Array): number {
  let s = 0;
  for (let i = 1; i < 8; i++) for (let j = 0; j < i; j++) if (cp[j] > cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ move tables
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_FRTOBR = 11880;
const N_URFTODLF = 20160;
const N_URTODF = 20160;
// Phase-2 moves: U,U2,U', R2,F2, D,D2,D', L2,B2 (as move numbers).
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

interface Tables {
  twist: Int32Array;
  flip: Int32Array;
  slice: Int32Array;
  frToBr: Int32Array;
  urfToDlf: Int32Array; // only the 10 phase-2 moves are filled
  urToDf: Int32Array; // only the 10 phase-2 moves are filled
  sliceTwist: Uint8Array;
  sliceFlip: Uint8Array;
  p2urf: Uint8Array;
  p2ur: Uint8Array;
}

function buildMoveTables(): Omit<Tables, 'sliceTwist' | 'sliceFlip' | 'p2urf' | 'p2ur'> {
  // twist: decode -> apply corner orientation of each face turn -> encode.
  const twist = new Int32Array(N_TWIST * 18);
  {
    const co = new Int32Array(8);
    const nco = new Int32Array(8);
    for (let t = 0; t < N_TWIST; t++) {
      let rest = t;
      let sum = 0;
      for (let i = 6; i >= 0; i--) {
        co[i] = rest % 3;
        rest = (rest / 3) | 0;
        sum += co[i];
      }
      co[7] = (3 - (sum % 3)) % 3;
      for (let f = 0; f < 6; f++) {
        const m = BASIC[f];
        for (let to = 0; to < 8; to++) nco[to] = (co[m.cp[to]] + m.co[to]) % 3;
        let v = 0;
        for (let i = 0; i < 7; i++) v = 3 * v + nco[i];
        twist[t * 18 + f * 3] = v;
        // half and counter turns by applying again
        for (let to = 0; to < 8; to++) co[to] = nco[to];
        for (let to = 0; to < 8; to++) nco[to] = (co[m.cp[to]] + m.co[to]) % 3;
        v = 0;
        for (let i = 0; i < 7; i++) v = 3 * v + nco[i];
        twist[t * 18 + f * 3 + 1] = v;
        for (let to = 0; to < 8; to++) co[to] = nco[to];
        for (let to = 0; to < 8; to++) nco[to] = (co[m.cp[to]] + m.co[to]) % 3;
        v = 0;
        for (let i = 0; i < 7; i++) v = 3 * v + nco[i];
        twist[t * 18 + f * 3 + 2] = v;
        // restore co for the next face
        rest = t;
        sum = 0;
        for (let i = 6; i >= 0; i--) {
          co[i] = rest % 3;
          rest = (rest / 3) | 0;
          sum += co[i];
        }
        co[7] = (3 - (sum % 3)) % 3;
      }
    }
  }
  // flip: same pattern on edge orientations.
  const flip = new Int32Array(N_FLIP * 18);
  {
    const eo = new Int32Array(12);
    const neo = new Int32Array(12);
    for (let t = 0; t < N_FLIP; t++) {
      let rest = t;
      let sum = 0;
      for (let i = 10; i >= 0; i--) {
        eo[i] = rest % 2;
        rest = (rest / 2) | 0;
        sum += eo[i];
      }
      eo[11] = (2 - (sum % 2)) % 2;
      for (let f = 0; f < 6; f++) {
        const m = BASIC[f];
        for (let p = 0; p < 3; p++) {
          for (let to = 0; to < 12; to++) neo[to] = (eo[m.ep[to]] + m.eo[to]) % 2;
          let v = 0;
          for (let i = 0; i < 11; i++) v = 2 * v + neo[i];
          flip[t * 18 + f * 3 + p] = v;
          for (let to = 0; to < 12; to++) eo[to] = neo[to];
        }
        rest = t;
        sum = 0;
        for (let i = 10; i >= 0; i--) {
          eo[i] = rest % 2;
          rest = (rest / 2) | 0;
          sum += eo[i];
        }
        eo[11] = (2 - (sum % 2)) % 2;
      }
    }
  }
  // slice: decode positions -> apply edge permutation -> encode.
  const slice = new Int32Array(N_SLICE * 18);
  {
    const ep = new Int32Array(12);
    const nep = new Int32Array(12);
    for (let s = 0; s < N_SLICE; s++) {
      const pos = combDecode(N_SLICE - 1 - s, 12, 4);
      for (let i = 0; i < 12; i++) ep[i] = -1;
      for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + k;
      for (let f = 0; f < 6; f++) {
        const m = BASIC[f];
        for (let p = 0; p < 3; p++) {
          for (let to = 0; to < 12; to++) nep[to] = ep[m.ep[to]];
          const npos: number[] = [];
          for (let i = 0; i < 12; i++) if (nep[i] >= 8) npos.push(i);
          slice[s * 18 + f * 3 + p] = N_SLICE - 1 - combIndex(npos);
          for (let to = 0; to < 12; to++) ep[to] = nep[to];
        }
        for (let i = 0; i < 12; i++) ep[i] = -1;
        for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + k;
      }
    }
  }
  // frToBr: decode -> apply edge permutation -> encode (slice*24 + perm).
  const frToBr = new Int32Array(N_FRTOBR * 18);
  {
    const ep = new Int32Array(12);
    const nep = new Int32Array(12);
    for (let c = 0; c < N_FRTOBR; c++) {
      const s = (c / 24) | 0;
      const order = permDecode(c % 24, 4);
      const pos = combDecode(N_SLICE - 1 - s, 12, 4);
      for (let i = 0; i < 12; i++) ep[i] = -1;
      for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + order[k];
      let fill = 0;
      for (let i = 0; i < 12; i++) if (ep[i] === -1) ep[i] = fill++;
      for (let f = 0; f < 6; f++) {
        const m = BASIC[f];
        for (let p = 0; p < 3; p++) {
          for (let to = 0; to < 12; to++) nep[to] = ep[m.ep[to]];
          frToBr[c * 18 + f * 3 + p] = frToBrOf(nep);
          for (let to = 0; to < 12; to++) ep[to] = nep[to];
        }
        for (let i = 0; i < 12; i++) ep[i] = -1;
        for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + order[k];
        fill = 0;
        for (let i = 0; i < 12; i++) if (ep[i] === -1) ep[i] = fill++;
      }
    }
  }
  // urfToDlf: decode (corners 0..5 among 8 positions, others wildcards) ->
  // apply corner permutation -> encode. Only phase-2 moves are meaningful
  // (they keep corners 0..5 inside positions 0..7).
  const urfToDlf = new Int32Array(N_URFTODLF * 18);
  {
    const cp = new Int32Array(8);
    const ncp = new Int32Array(8);
    for (let c = 0; c < N_URFTODLF; c++) {
      const comb = (c / 720) | 0;
      const order = permDecode(c % 720, 6);
      const pos = combDecode(comb, 8, 6);
      for (let i = 0; i < 8; i++) cp[i] = -1;
      for (let k = 0; k < 6; k++) cp[pos[k]] = order[k];
      for (const m of MOVES2) {
        const f = (m / 3) | 0;
        const times = (m % 3) + 1;
        for (let to = 0; to < 8; to++) ncp[to] = cp[to];
        for (let k = 0; k < times; k++) {
          const mv = BASIC[f];
          const tmp = new Int32Array(8);
          for (let to = 0; to < 8; to++) tmp[to] = ncp[mv.cp[to]];
          for (let to = 0; to < 8; to++) ncp[to] = tmp[to];
        }
        urfToDlf[c * 18 + m] = urfToDlfOf(ncp);
      }
    }
  }
  // urToDf: same pattern on edges 0..5 among positions 0..7.
  const urToDf = new Int32Array(N_URTODF * 18);
  {
    const ep = new Int32Array(12);
    const nep = new Int32Array(12);
    for (let c = 0; c < N_URTODF; c++) {
      const comb = (c / 720) | 0;
      const order = permDecode(c % 720, 6);
      const pos = combDecode(comb, 8, 6);
      for (let i = 0; i < 12; i++) ep[i] = -1;
      for (let k = 0; k < 6; k++) ep[pos[k]] = order[k];
      for (const m of MOVES2) {
        const f = (m / 3) | 0;
        const times = (m % 3) + 1;
        for (let to = 0; to < 12; to++) nep[to] = ep[to];
        for (let k = 0; k < times; k++) {
          const mv = BASIC[f];
          const tmp = new Int32Array(12);
          for (let to = 0; to < 12; to++) tmp[to] = nep[mv.ep[to]];
          for (let to = 0; to < 12; to++) nep[to] = tmp[to];
        }
        urToDf[c * 18 + m] = urToDfOf(nep);
      }
    }
  }
  return { twist, flip, slice, frToBr, urfToDlf, urToDf };
}

// Breadth-first pruning table over a coordinate product. `next(state, move)`
// gives the successor state; `moves` the allowed moves. Unvisited stays 255.
function buildPruning(size: number, moves: number[], next: (state: number, m: number) => number): Uint8Array {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  let frontier: Int32Array = new Int32Array([0]);
  let depth = 0;
  while (frontier.length > 0) {
    const nextFrontier: number[] = [];
    depth++;
    for (let fi = 0; fi < frontier.length; fi++) {
      const s = frontier[fi];
      for (let mi = 0; mi < moves.length; mi++) {
        const j = next(s, moves[mi]);
        if (table[j] === 255) {
          table[j] = depth;
          nextFrontier.push(j);
        }
      }
    }
    frontier = Int32Array.from(nextFrontier);
  }
  return table;
}

function buildTables(): Tables {
  const mt = buildMoveTables();
  const allMoves = Array.from({ length: 18 }, (_, i) => i);
  const sliceTwist = buildPruning(N_TWIST * N_SLICE, allMoves, (s, m) => {
    const tw = (s / N_SLICE) | 0;
    const sl = s % N_SLICE;
    return mt.twist[tw * 18 + m] * N_SLICE + mt.slice[sl * 18 + m];
  });
  const sliceFlip = buildPruning(N_FLIP * N_SLICE, allMoves, (s, m) => {
    const fl = (s / N_SLICE) | 0;
    const sl = s % N_SLICE;
    return mt.flip[fl * 18 + m] * N_SLICE + mt.slice[sl * 18 + m];
  });
  // Phase-2 tables: state = (coord*24 + slicePerm)*2 + parity.
  const p2urf = buildPruning(N_URFTODLF * 24 * 2, MOVES2, (s, m) => {
    const parity = s % 2;
    const sper = ((s / 2) | 0) % 24;
    const urf = ((s / 48) | 0);
    const quarter = (m % 3) !== 1;
    return (mt.urfToDlf[urf * 18 + m] * 24 + mt.frToBr[sper * 18 + m]) * 2 + (parity ^ (quarter ? 1 : 0));
  });
  const p2ur = buildPruning(N_URTODF * 24 * 2, MOVES2, (s, m) => {
    const parity = s % 2;
    const sper = ((s / 2) | 0) % 24;
    const ur = ((s / 48) | 0);
    const quarter = (m % 3) !== 1;
    return (mt.urToDf[ur * 18 + m] * 24 + mt.frToBr[sper * 18 + m]) * 2 + (parity ^ (quarter ? 1 : 0));
  });
  return { ...mt, sliceTwist, sliceFlip, p2urf, p2ur };
}

// ------------------------------------------------------------------ rotations
// The three axes: identity (U/D free), rotate about z by -90 (R/L free),
// rotate about x by +90 (F/B free). Each entry: [rotation, inverse].
const AXES: [(v: number[]) => number[], (v: number[]) => number[]][] = [
  [(v) => v, (v) => v],
  [RzM90, Rz90],
  [Rx90, RxM90],
];

// The 18 move facelet perms (for mapping a rotated-frame move back).
const MOVE_PERMS: Int32Array[] = (() => {
  const out: Int32Array[] = [];
  for (let f = 0; f < 6; f++) {
    const [rot, axis, val] = TURNS[f];
    const base = faceletPermOf(rot, axis, val);
    let cur = base;
    for (let p = 0; p < 3; p++) {
      out.push(cur);
      cur = composePerms(base, cur);
    }
  }
  return out;
})();

// Map one rotated-frame move back to the original frame: the move that, on
// the original cube, does what m does on the rotated cube. X = Rot then m
// then Rot^-1, as facelet perms: X[i] = Rot[m[RotInv[i]]].
function unrotateMove(m: number, rotPerm: Int32Array, rotInv: Int32Array): number {
  const pm = MOVE_PERMS[m];
  const x = new Int32Array(54);
  for (let i = 0; i < 54; i++) x[i] = rotPerm[pm[rotInv[i]]];
  for (let k = 0; k < 18; k++) {
    const q = MOVE_PERMS[k];
    let same = true;
    for (let i = 0; i < 54; i++) if (q[i] !== x[i]) { same = false; break; }
    if (same) return k;
  }
  throw new Error('internal: unrotated move not found');
}

// ------------------------------------------------------------------ the search
// Node budget per cube per axis. The whole set must fit in 60s on 1 CPU;
// the table build takes ~2s, so the search budget below is sized from the
// measured node rate (tuned on the practice set).
const NODES_PER_CUBE = 15000000;

interface SearchState {
  t: Tables;
  path: Int8Array;
  best: number[] | null;
  bestLen: number;
  spent: number;
  budget: number;
  stop: boolean;
}

// Moves allowed after face `last` (index last+1; 6 = start): never the same
// face twice, and an opposite pair only in the order U->D, R->L, F->B.
// Precomputed once: the search calls these lists at every node.
const NEXT1: number[][] = [];
const NEXT2: number[][] = [];
for (let last = -1; last < 6; last++) {
  const l1: number[] = [];
  const l2: number[] = [];
  for (let f = 0; f < 6; f++) {
    if (f === last) continue;
    if (last >= 3 && f === last - 3) continue;
    for (let p = 0; p < 3; p++) l1.push(f * 3 + p);
  }
  for (const m of MOVES2) {
    const f = (m / 3) | 0;
    if (f === last) continue;
    if (last >= 3 && f === last - 3) continue;
    l2.push(m);
  }
  NEXT1.push(l1);
  NEXT2.push(l2);
}

// Faces allowed after face `last` (-1 = start): never the same face twice,
// and an opposite pair only in the order U->D, R->L, F->B.
function moveName(m: number): string {
  return FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
}

class Solver {
  t: Tables;
  path: Int8Array;
  best: number[] | null = null;
  bestLen = 23;
  spent = 0;
  budget: number;
  stop = false;
  // phase-1 start coordinates of the current axis
  twist0 = 0;
  flip0 = 0;
  slice0 = 0;
  // phase-2 start state (after the phase-1 path), recomputed per solution
  startCube: Cubie;

  constructor(t: Tables, budget: number, startCube: Cubie) {
    this.t = t;
    this.path = new Int8Array(48);
    this.budget = budget;
    this.startCube = startCube;
  }

  dist1(twist: number, flip: number, slice: number): number {
    const a = this.t.sliceTwist[twist * N_SLICE + slice];
    const b = this.t.sliceFlip[flip * N_SLICE + slice];
    return a > b ? a : b;
  }

  dist2(urf: number, ur: number, sper: number, parity: number): number {
    const a = this.t.p2urf[(urf * 24 + sper) * 2 + parity];
    const b = this.t.p2ur[(ur * 24 + sper) * 2 + parity];
    return a > b ? a : b;
  }

  phase2(depth: number, togo: number, urf: number, ur: number, sper: number, parity: number, last: number): boolean {
    if (++this.spent > this.budget) { this.stop = true; return false; }
    if (togo === 0) return urf === 0 && ur === 0 && sper === 0 && parity === 0;
    if (this.dist2(urf, ur, sper, parity) > togo) return false;
    const next = NEXT2[last + 1];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      this.path[depth] = m;
      if (this.phase2(depth + 1, togo - 1,
        this.t.urfToDlf[urf * 18 + m], this.t.urToDf[ur * 18 + m],
        this.t.frToBr[sper * 18 + m], parity ^ ((m % 3) !== 1 ? 1 : 0), (m / 3) | 0)) return true;
      if (this.stop) return false;
    }
    return false;
  }

  startPhase2(d1: number): void {
    // Replay the phase-1 path on the start cube to get phase-2 coordinates.
    const c = cloneCubie(this.startCube);
    for (let i = 0; i < d1; i++) applyMove(c, this.path[i]);
    const urf = urfToDlfOf(c.cp);
    const ur = urToDfOf(c.ep);
    const sper = frToBrOf(c.ep) % 24;
    const parity = parityOf(c.cp);
    const last = d1 === 0 ? -1 : (this.path[d1 - 1] / 3) | 0;
    const d2min = this.dist2(urf, ur, sper, parity);
    for (let d2 = d2min; d1 + d2 < this.bestLen; d2++) {
      if (this.phase2(d1, d2, urf, ur, sper, parity, last)) {
        this.best = Array.from(this.path.subarray(0, d1 + d2));
        this.bestLen = d1 + d2;
        return;
      }
      if (this.stop) return;
    }
  }

  phase1(depth: number, togo: number, twist: number, flip: number, slice: number, last: number): void {
    if (++this.spent > this.budget) { this.stop = true; return; }
    if (togo === 0) {
      if (twist === 0 && flip === 0 && slice === 0) {
        if (depth === 0 || !IN_MOVES2[this.path[depth - 1]]) this.startPhase2(depth);
      }
      return;
    }
    if (this.dist1(twist, flip, slice) > togo) return;
    const next = NEXT1[last + 1];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      this.path[depth] = m;
      this.phase1(depth + 1, togo - 1,
        this.t.twist[twist * 18 + m], this.t.flip[flip * 18 + m],
        this.t.slice[slice * 18 + m], (m / 3) | 0);
      if (this.stop) return;
    }
  }

  solveAxis(): void {
    this.twist0 = twistOf(this.startCube.co);
    this.flip0 = flipOf(this.startCube.eo);
    this.slice0 = sliceOf(this.startCube.ep);
    // Phase 1 never needs more than 12 moves: every cube reaches G1 within
    // 12, so deeper phase-1 paths only burn the node budget.
    for (let d1 = 0; d1 <= 12 && d1 < this.bestLen && !this.stop; d1++) {
      this.phase1(0, d1, this.twist0, this.flip0, this.slice0, -1);
    }
  }
}

// Solve one cube (in its original orientation). Returns the move list.
function solveCube(t: Tables, cube: Cubie, budget: number): number[] {
  let best: number[] | null = null;
  let bestLen = 23;
  let totalSpent = 0;
  for (let axis = 0; axis < 3; axis++) {
    if (bestLen <= 17) break; // cannot do much better; save the budget
    const [rot, inv] = AXES[axis];
    const rotPerm = rotationPerm(rot, inv);
    const rotatedFacelets = applyFaceletPerm(faceletsOf(cube), rotPerm);
    const rotated = parseFaceletsGeneral(rotatedFacelets);
    if (rotated === null) throw new Error('internal: bad rotated cube');
    const solver = new Solver(t, budget, rotated);
    solver.bestLen = bestLen;
    solver.solveAxis();
    totalSpent += solver.spent;
    if (process.env.MAKEFUN_DEBUG) {
      console.error(`axis ${axis}: spent=${solver.spent} stop=${solver.stop} axisBest=${solver.best === null ? '-' : solver.best.length}`);
    }
    if (solver.best !== null && solver.best.length < bestLen) {
      bestLen = solver.best.length;
      // map the moves back to the original orientation
      const rotInv = invertPerm(rotPerm);
      best = solver.best.map((m) => unrotateMove(m, rotPerm, rotInv));
    }
  }
  if (best === null) throw new Error('no solution found within the node budget');
  // Self-check: the mapped moves must solve the original cube.
  const check = cloneCubie(cube);
  for (const m of best) applyMove(check, m);
  if (!isSolved(check)) throw new Error('internal: mapped solution does not solve the cube');
  return best;
}

// Facelet string of a cubie state (for rotation).
function faceletsOf(c: Cubie): string {
  const out = new Array<string>(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    const sl = cornerSlots(i);
    for (let n = 0; n < 3; n++) out[sl[(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    const sl = edgeSlots(i);
    for (let n = 0; n < 2; n++) out[sl[(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

// ------------------------------------------------------------------ main
const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const tables = buildTables();
for (const id of readdirSync(INPUT).sort()) {
  const facelets = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
  const cube = parseFacelets(facelets);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const moves = solveCube(tables, cube, NODES_PER_CUBE);
  mkdirSync(join(OUTPUT, id), { recursive: true });
  writeFileSync(join(OUTPUT, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
