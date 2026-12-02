// Rubik's Cube solver v1 — two-phase solver written from scratch.
//
// Algorithm (own implementation of Kociemba's two-phase idea):
//   Phase 1: bring the cube into the subgroup G1 (all corners and edges
//   oriented, the four middle-slice edges inside the slice) with a depth-
//   first search guided by two pruning tables built at startup by BFS:
//   the exact joint (twist, flip) distance (2187*2048 states, max 9)
//   and the multi-source slice distance (11880 states, targets = the 24
//   slice states with the middle edges inside the slice in any order).
//   Phase-1 states are sampled diversely across all six first moves so
//   a solution is not missed because it sits in a late DFS subtree.
//   Phase 2: solve inside G1 using only {U, U2, U', D, D2, D', R2, L2,
//   F2, B2}, guided by the exact joint distances for (corner perm,
//   slice perm) and (UD-edge perm, slice perm) (40320*24 states each,
//   maxima 14 and 12), which cut a failing deep phase-2 search ~12x.
//   Schedule: a quick first-solution pass (D=22, then fallbacks 24/26/30
//   on tight budgets) always secures a valid answer; a deepening pass
//   then re-tries every phase-1 depth with a shorter phase-2 limit and
//   keeps the shortest solution found. Budgets are node counts, never
//   the clock.
// Determinism: every search limit is a node count, never the clock, so
// two runs produce byte-identical outputs. No environment reads affect
// the solution; only node:fs / node:path are used.
//
// Cube model: cubie form (cp/co/ep/eo) with the six face turns as the
// cube definition of the competition's own subject module (the facelet
// order U,R,F,D,L,B and the move semantics U/U2/U' ... B'). The search
// itself, the coordinate system, the pruning tables and the deepening
// schedule are all written here from scratch.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube
const FACES = 'URFDLB';

// The six clockwise face turns: permutation + orientation change.
// cp/co for the 8 corners (URF UFL ULB UBR DFR DLF DBL DRB),
// ep/eo for the 12 edges (UR UF UL UB DR DF DL DB FR FL BL BR).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet layout (Kociemba order, faces U R F D L B, 9 stickers each).
const F = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [F('U', 9), F('R', 1), F('F', 3)], [F('U', 7), F('F', 1), F('L', 3)],
  [F('U', 1), F('L', 1), F('B', 3)], [F('U', 3), F('B', 1), F('R', 3)],
  [F('D', 3), F('F', 9), F('R', 7)], [F('D', 1), F('L', 9), F('F', 7)],
  [F('D', 7), F('B', 9), F('L', 7)], [F('D', 9), F('R', 9), F('B', 7)],
];
const EDGE_FACELET = [
  [F('U', 6), F('R', 2)], [F('U', 8), F('F', 2)], [F('U', 4), F('L', 2)], [F('U', 2), F('B', 2)],
  [F('D', 6), F('R', 8)], [F('D', 2), F('F', 8)], [F('D', 4), F('L', 8)], [F('D', 8), F('B', 8)],
  [F('F', 6), F('R', 4)], [F('F', 4), F('L', 6)], [F('B', 6), F('L', 4)], [F('B', 4), F('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// A cube in cubie form.
function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// Apply move m (face*3 + power, power 0 = quarter, 1 = half, 2 = prime).
function applyMove(c, m) {
  const mv = BASIC[(m / 3) | 0];
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) {
    const ncp = new Array(8); const nco = new Array(8);
    const nep = new Array(12); const neo = new Array(12);
    for (let to = 0; to < 8; to++) { const from = mv.cp[to]; ncp[to] = c.cp[from]; nco[to] = (c.co[from] + mv.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { const from = mv.ep[to]; nep[to] = c.ep[from]; neo[to] = (c.eo[from] + mv.eo[to]) % 2; }
    c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
  }
  return c;
}
function applyMoves(c, moves) { for (const m of moves) applyMove(c, m); return c; }

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// ------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POW3 = [1, 3, 9, 27, 81, 243, 729, 2187];
const POW2 = [1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048];
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
// Lehmer code of a permutation of 0..n-1.
function permToIndex(p) {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}
function indexToPerm(idx, n) {
  const p = new Array(n);
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    p[i] = avail.splice(q, 1)[0];
  }
  return p;
}

// ---------------------------------------------------------- coordinates
// twist: co[0..6] base 3. flip: eo[0..10] base 2.
// slice: (combination of the 4 middle-edge positions) * 24 + (their order).
// cp: permutation index of cp. epUD: permutation index of ep[0..7].
// sp: permutation index of ep[8..11] shifted by -8.
function twistOf(c) {
  let t = 0;
  for (let i = 0; i < 7; i++) t += c.co[i] * POW3[6 - i];
  return t;
}
function flipOf(c) {
  let f = 0;
  for (let i = 0; i < 11; i++) f += c.eo[i] * POW2[10 - i];
  return f;
}
function sliceOf(c) {
  const pos = [];
  const ord = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) { pos.push(i); ord.push(c.ep[i] - 8); }
  let comb = 0;
  for (let k = 0; k < 4; k++) comb += binom(pos[k], k + 1);
  // Solved (slice edges at positions 8..11) has comb 494; flip it so
  // the solved state is coordinate 0, as the search and BFS assume.
  return (494 - comb) * 24 + permToIndex(ord);
}
function cpOf(c) { return permToIndex(c.cp); }
function epUDOf(c) { return permToIndex(c.ep.slice(0, 8)); }
function spOf(c) { return permToIndex(c.ep.slice(8, 12).map((x) => x - 8)); }

function twistToCo(t) {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; sum += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipToEo(f) {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f % 2; sum += eo[i]; f = (f / 2) | 0; }
  eo[11] = sum % 2;
  return eo;
}
function sliceToEp(s) {
  const perm = indexToPerm(s % 24, 4);
  let comb = 494 - ((s / 24) | 0);
  const pos = new Array(4);
  for (let k = 3; k >= 0; k--) {
    // largest p with C(p, k+1) <= comb
    let p = k;
    while (binom(p + 1, k + 1) <= comb) p++;
    pos[k] = p;
    comb -= binom(p, k + 1);
  }
  const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  const inSlice = new Set(pos);
  let ud = 0;
  for (let i = 0; i < 12; i++) if (!inSlice.has(i)) ep[i] = ud++;
  for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + perm[k];
  return ep;
}

// ------------------------------------------------------- table building
// Move tables: for each coordinate value and each of the 18 moves, the
// coordinate after the move. Built once at startup by decode-apply-encode.
function buildMoveTables() {
  const twistMove = new Int32Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const c = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: twistToCo(t), ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
    for (let m = 0; m < 18; m++) { const d = cloneCube(c); applyMove(d, m); twistMove[t * 18 + m] = twistOf(d); }
  }
  const flipMove = new Int32Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const c = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: flipToEo(f) };
    for (let m = 0; m < 18; m++) { const d = cloneCube(c); applyMove(d, m); flipMove[f * 18 + m] = flipOf(d); }
  }
  const sliceMove = new Int32Array(11880 * 18);
  for (let s = 0; s < 11880; s++) {
    const c = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: sliceToEp(s), eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
    for (let m = 0; m < 18; m++) { const d = cloneCube(c); applyMove(d, m); sliceMove[s * 18 + m] = sliceOf(d); }
  }
  // Phase-2 moves only: U U2 U' D D2 D' R2 L2 F2 B2.
  const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
  const cpMove = new Int32Array(40320 * 10);
  for (let v = 0; v < 40320; v++) {
    const c = { cp: indexToPerm(v, 8), co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
    for (let k = 0; k < 10; k++) { const d = cloneCube(c); applyMove(d, P2[k]); cpMove[v * 10 + k] = cpOf(d); }
  }
  const epMove = new Int32Array(40320 * 10);
  for (let v = 0; v < 40320; v++) {
    const p = indexToPerm(v, 8);
    const c = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: p.concat([8, 9, 10, 11]), eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
    for (let k = 0; k < 10; k++) { const d = cloneCube(c); applyMove(d, P2[k]); epMove[v * 10 + k] = epUDOf(d); }
  }
  const spMove = new Int32Array(24 * 10);
  for (let v = 0; v < 24; v++) {
    const p = indexToPerm(v, 4);
    const c = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7].concat(p.map((x) => x + 8)), eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
    for (let k = 0; k < 10; k++) { const d = cloneCube(c); applyMove(d, P2[k]); spMove[v * 10 + k] = spOf(d); }
  }
  return { twistMove, flipMove, sliceMove, cpMove, epMove, spMove, P2 };
}

// Pruning tables: exact distance-to-solved for each coordinate, by BFS.
// The slice table is multi-source: phase 1 only needs the four middle
// edges INSIDE the slice (any order there), so its targets are the 24
// slice states with comb 494, i.e. slice values 0..23, not just 0.
function buildMultiDepthTable(size, nMoves, moveTable, targets) {
  const depth = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  let head = 0; let tail = 0;
  for (const t of targets) { depth[t] = 0; queue[tail++] = t; }
  while (head < tail) {
    const v = queue[head++];
    const d = depth[v] + 1;
    for (let m = 0; m < nMoves; m++) {
      const w = moveTable[v * nMoves + m];
      if (depth[w] < 0) { depth[w] = d; queue[tail++] = w; }
    }
  }
  return depth;
}

const T = buildMoveTables();
const sliceD = buildMultiDepthTable(11880, 18, T.sliceMove, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23]);
// Combined (twist, flip) pruning table: the exact joint distance for
// corner+edge orientation. Its maximum is 9, against 7 for the best
// single coordinate, and it shrinks the phase-1 search tree ~100x.
// Built once at startup by BFS over 2187*2048 states.
const TF_SIZE = 2187 * 2048;
const tfD = new Int8Array(TF_SIZE).fill(-1);
tfD[0] = 0;
{
  const queue = new Int32Array(TF_SIZE);
  let head = 0; let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const v = queue[head++];
    const t = (v / 2048) | 0; const f = v % 2048;
    const d = tfD[v] + 1;
    for (let m = 0; m < 18; m++) {
      const w = T.twistMove[t * 18 + m] * 2048 + T.flipMove[f * 18 + m];
      if (tfD[w] < 0) { tfD[w] = d; queue[tail++] = w; }
    }
  }
}
// Combined phase-2 pruning tables: exact joint distances for
// (corner permutation, slice permutation) and (UD-edge permutation,
// slice permutation). Maxima 14 and 12, against 13/8/4 for the single
// coordinates; they cut a failing depth-13 phase-2 search ~12x.
function buildPairTable(sizeA, sizeB, nMoves, moveA, moveB) {
  const size = sizeA * sizeB;
  const depth = new Int8Array(size).fill(-1);
  depth[0] = 0;
  const queue = new Int32Array(size);
  let head = 0; let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const v = queue[head++];
    const a = (v / sizeB) | 0; const b = v % sizeB;
    const d = depth[v] + 1;
    for (let m = 0; m < nMoves; m++) {
      const w = moveA[a * nMoves + m] * sizeB + moveB[b * nMoves + m];
      if (depth[w] < 0) { depth[w] = d; queue[tail++] = w; }
    }
  }
  return depth;
}
const cpSpD = buildPairTable(40320, 24, 10, T.cpMove, T.spMove);
const epSpD = buildPairTable(40320, 24, 10, T.epMove, T.spMove);
// Phase-2 lower bound from the combined tables.
function p2h(cp, ep, sp) {
  const a = cpSpD[cp * 24 + sp];
  const b = epSpD[ep * 24 + sp];
  return a > b ? a : b;
}

// ------------------------------------------------------------ the search
// Shared, count-based budget: the only thing that can stop a search.
// Never the clock, so both graded executions agree byte for byte.
// `nodes` caps a whole cube, `p2` caps one phase-2 call so a single
// bad phase-1 state cannot eat the cube's budget.
const BUDGET = { nodes: 0, limit: 30000000, p2: 0, cap: 30000000 };
// `cap` is the effective node ceiling for the current phase-1 level:
// the overall limit, tightened so one level cannot starve the rest.

// Faces: 0=U 1=R 2=F 3=D 4=L 5=B. Opposite pairs: (0,3) (1,4) (2,5).
function opposite(a, b) { return (a < 3 && b === a + 3) || (b < 3 && a === b + 3); }

// Phase 1: enumerate move lists (up to `cap`) that reach G1 within
// maxDepth, depth-first. `firstFace` >= 0 restricts the first move to
// that face, so callers can sample solutions across all first moves
// instead of only the lexicographically first subtree. Returns true
// when enumeration must stop.
function phase1Enum(t, f, s, depth, maxDepth, prevFace, moves, out, cap, firstFace) {
  BUDGET.nodes++;
  if (BUDGET.nodes > BUDGET.cap) return true;
  // G1: corners and edges oriented, middle edges inside the slice (any
  // order there: slice < 24 means comb 494, the permutation is phase 2's).
  if (t === 0 && f === 0 && s < 24) {
    if (depth > 0) {
      out.push(moves.slice());
      if (out.length >= cap) return true;
    }
  }
  if (depth === maxDepth) return false;
  const rem = maxDepth - depth;
  const h = Math.max(tfD[t * 2048 + f], sliceD[s]);
  if (h > rem) return false;
  for (let face = 0; face < 6; face++) {
    if (depth === 0 && firstFace >= 0 && face !== firstFace) continue;
    if (face === prevFace) continue;
    if (prevFace >= 0 && opposite(face, prevFace) && face < prevFace) continue;
    for (let pw = 0; pw < 3; pw++) {
      const m = face * 3 + pw;
      moves.push(m);
      const stop = phase1Enum(T.twistMove[t * 18 + m], T.flipMove[f * 18 + m], T.sliceMove[s * 18 + m], depth + 1, maxDepth, face, moves, out, cap, firstFace);
      moves.pop();
      if (stop) return true;
    }
  }
  return false;
}

// Enumerate phase-1 solutions for one depth, spread over all six first
// faces (per-face solution cap and node budget), so the sampled G1
// states are diverse instead of clustered in the first subtree.
function enumPhase1Diverse(t, f, s, d1, perFaceCap, perFaceNodes) {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (BUDGET.nodes > BUDGET.limit) break;
    const saveCap = BUDGET.cap;
    BUDGET.cap = Math.min(BUDGET.limit, BUDGET.nodes + perFaceNodes);
    phase1Enum(t, f, s, 0, d1, -1, [], out, out.length + perFaceCap, face);
    BUDGET.cap = saveCap;
  }
  return out;
}

// Phase 2: depth-first search inside G1. Keeps the shortest solution
// found (up to maxDepth) in `best`; returns true when search must stop
// (overall budget out, this call's own node cap `p2Cap` reached, or a
// solution found when `stopAtFirst` is set).
function phase2Search(cp, ep, sp, depth, maxDepth, prevFace, moves, best, p2Cap, stopAtFirst) {
  BUDGET.nodes++;
  if (++BUDGET.p2 > p2Cap) return true;
  if (BUDGET.nodes > BUDGET.cap) return true;
  if (cp === 0 && ep === 0 && sp === 0) {
    if (best.list === null || depth < best.list.length) best.list = moves.slice();
    return stopAtFirst;
  }
  if (depth === maxDepth) return false;
  const rem = maxDepth - depth;
  const h = p2h(cp, ep, sp);
  if (h > rem) return false;
  // If even the best possible (depth + h) cannot beat the incumbent, cut.
  if (best.list !== null && depth + h >= best.list.length) return false;
  for (let k = 0; k < 10; k++) {
    const m = T.P2[k];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 0 && opposite(face, prevFace) && face < prevFace) continue;
    moves.push(m);
    const stop = phase2Search(T.cpMove[cp * 10 + k], T.epMove[ep * 10 + k], T.spMove[sp * 10 + k], depth + 1, maxDepth, face, moves, best, p2Cap, stopAtFirst);
    moves.pop();
    if (stop) return true;
  }
  return false;
}

// One two-phase pass: for total depth D, enumerate up to `phase1Cap`
// phase-1 solutions (phase-1 depth at most 12) and solve each in phase 2
// (each call capped at `p2Cap` nodes). Each phase-1 level gets at most
// `levelCap` nodes, so one level cannot starve the rest. Phase-1 states
// that reach the same G1 cube are tried once. Returns the best move list
// of length <= D found, or null. With `stopAtFirst`, the first solution.
function searchTotal(cube, D, phase1Cap, p2Cap, levelCap, stopAtFirst) {
  const t0 = twistOf(cube); const f0 = flipOf(cube); const s0 = sliceOf(cube);
  const lb1 = Math.max(tfD[t0 * 2048 + f0], sliceD[s0]);
  let best = null;
  const d1max = Math.min(12, D);
  for (let d1 = lb1; d1 <= d1max; d1++) {
    if (BUDGET.nodes > BUDGET.limit) break;
    BUDGET.cap = Math.min(BUDGET.limit, BUDGET.nodes + levelCap);
    const sols = enumPhase1Diverse(t0, f0, s0, d1, Math.ceil(phase1Cap / 6), Math.ceil(levelCap / 6));
    // Phase-2 gets its OWN budget for this level: the enumeration above
    // already spent the level cap, so re-arming it here is what lets
    // more than one state per level be tried. (Without this, a level
    // whose enumeration is expensive tries exactly one phase-2 call.)
    BUDGET.cap = Math.min(BUDGET.limit, BUDGET.nodes + levelCap);
    const seen = new Set();
    for (const m1 of sols) {
      if (BUDGET.nodes > BUDGET.cap) break;
      const d2 = D - m1.length;
      if (d2 < 0) continue;
      const mid = applyMoves(cloneCube(cube), m1);
      const cp = cpOf(mid); const ep = epUDOf(mid); const sp = spOf(mid);
      const key = cp + ',' + ep + ',' + sp;
      if (seen.has(key)) continue;
      seen.add(key);
      // A phase-2 lower bound that cannot beat the incumbent is skipped.
      if (best !== null && m1.length + p2h(cp, ep, sp) >= best.length) continue;
      const b2 = { list: null };
      BUDGET.p2 = 0;
      phase2Search(cp, ep, sp, 0, d2, m1.length ? (m1[m1.length - 1] / 3) | 0 : -1, [], b2, p2Cap, stopAtFirst);
      if (b2.list !== null) {
        const total = m1.concat(b2.list);
        if (best === null || total.length < best.length) best = total;
        if (stopAtFirst) { BUDGET.cap = BUDGET.limit; return best; }
      }
    }
    BUDGET.cap = BUDGET.limit;
    // A solution found at this D cannot be beaten by a larger phase-1
    // split at the same D unless the earlier D rounds missed it; the
    // ascending-D loop already covers shorter totals, so stop here.
    if (best !== null) return best;
  }
  BUDGET.cap = BUDGET.limit;
  return best;
}

function solveCube(cube) {
  BUDGET.nodes = 0;
  BUDGET.cap = BUDGET.limit;
  // Pass 1 — quick first solution: always an answer. D=22 is tried on
  // a tight budget (it needs a rare short phase-2); if it fails, the
  // fallbacks D=24/26/30 accept the common longer phase-2 distances,
  // so a valid solution is nearly guaranteed. Deepening then improves it.
  let best = searchTotal(cube, 22, 60, 500000, 800000, true);
  if (best === null) best = searchTotal(cube, 24, 60, 500000, 800000, true);
  if (best === null) best = searchTotal(cube, 26, 90, 1000000, 1000000, true);
  if (best === null) best = searchTotal(cube, 30, 90, 1000000, 2000000, true);
  if (best === null) throw new Error('no solution found');
  // Pass 2 — deepen in a single pass: enumerate phase-1 solutions once
  // per depth (cheap at shallow depths) and only accept phase-2
  // solutions strictly shorter than the incumbent, so the limit
  // tightens as the incumbent improves.
  best = deepen(cube, best);
  const nodes = BUDGET.nodes;
  return { moves: best, nodes };
}

// Deepening: for each phase-1 depth, try its G1 states with a phase-2
// limit that beats the incumbent. Shallow depths get many tries (their
// enumeration is cheap); deep ones few (their enumeration is dear).
function deepen(cube, best) {
  const t0 = twistOf(cube); const f0 = flipOf(cube); const s0 = sliceOf(cube);
  const lb1 = Math.max(tfD[t0 * 2048 + f0], sliceD[s0]);
  const seen = new Set();
  for (let d1 = lb1; d1 <= 12; d1++) {
    if (BUDGET.nodes > BUDGET.limit) break;
    BUDGET.cap = Math.min(BUDGET.limit, BUDGET.nodes + 3000000);
    const perFace = d1 <= 10 ? 30 : 25;
    const sols = enumPhase1Diverse(t0, f0, s0, d1, perFace, 750000);
    // Re-arm the cap for the phase-2 loop (same reason as searchTotal).
    BUDGET.cap = Math.min(BUDGET.limit, BUDGET.nodes + 3000000);
    for (const m1 of sols) {
      if (BUDGET.nodes > BUDGET.cap) break;
      const limit2 = best.length - 1 - m1.length;
      if (limit2 < 0) continue;
      const mid = applyMoves(cloneCube(cube), m1);
      const cp = cpOf(mid); const ep = epUDOf(mid); const sp = spOf(mid);
      const key = cp + ',' + ep + ',' + sp;
      if (seen.has(key)) continue;
      seen.add(key);
      if (p2h(cp, ep, sp) > limit2) continue;
      const b2 = { list: null };
      BUDGET.p2 = 0;
      phase2Search(cp, ep, sp, 0, limit2, m1.length ? (m1[m1.length - 1] / 3) | 0 : -1, [], b2, 500000, true);
      if (b2.list !== null) best = m1.concat(b2.list);
    }
  }
  return best;
}

// ---------------------------------------------------------------- driver
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const { moves, nodes } = solveCube(cube);
  const check = applyMoves(cloneCube(cube), moves);
  if (!isSolved(check)) throw new Error(`${id}: internal error, solution does not solve the cube`);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
  console.error(`${id}: ${moves.length} moves, ${nodes} nodes`);
}
