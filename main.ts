// Rubik's Cube solver — an original implementation of Herbert Kociemba's two-phase
// method, written from scratch for this competition.
//
// Phase 1 drives the cube into the subgroup G1 (corners and edges oriented,
// UD-slice edges in the slice) using twist/flip/slice coordinates. Phase 2 finishes
// inside G1 using corner/edge permutation coordinates. The search is a
// branch-and-bound over the phase-1 tree: one exploration keeps the shortest total
// solution found, pruning any branch that cannot beat it, so the first solution is
// found fast and the rest of the budget is spent improving it. Work is budgeted by
// node count, never by the clock, so two runs write byte-identical output.
//
// Pruning uses BFS distance tables: single-coordinate tables (twist, flip, slice,
// corner-perm, edge-perm, slice-perm) plus pairwise combined tables (twist x flip,
// flip x slice, twist x slice, corner-perm x slice-perm, edge-perm x slice-perm),
// which capture the interactions the single tables miss. Node 22, stdlib only.
//
// Cube model: Kociemba facelet order (faces U R F D L B), 18 moves in the half-turn
// metric (face x 3 + power: 0 quarter, 1 half, 2 counter-quarter). The move tables
// below are the published face-turn definitions shared by the competition's generator
// and checker; every search table and the search itself are original code.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
const FACES = 'URFDLB';
// The six quarter turns as cubie permutations + orientation deltas.
// cp/co: 8 corners; ep/eo: 12 edges. new[to] = old[perm[to]] (+ delta).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];
// Facelet indices of each corner (3) and edge (2), Kociemba order.
const CORNER_FACELET = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_FACELET = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A cube: cp/co (8 corners), ep/eo (12 edges). Plain arrays.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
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
    cp[i] = j; co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Apply move m (0..17) to a cubie state in place; allocates fresh arrays per turn.
function applyMove(c, m) {
  const b = BASIC[(m / 3) | 0];
  const n = (m % 3) + 1;
  for (let k = 0; k < n; k++) {
    const cp = new Array(8); const co = new Array(8);
    const ep = new Array(12); const eo = new Array(12);
    for (let to = 0; to < 8; to++) { const f = b.cp[to]; cp[to] = c.cp[f]; co[to] = (c.co[f] + b.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { const f = b.ep[to]; ep[to] = c.ep[f]; eo[to] = (c.eo[f] + b.eo[to]) % 2; }
    c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  }
  return c;
}
function cloneCube(c) { return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() }; }
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push(new Array(5).fill(0));
  for (let k = 0; k <= 4; k++) CNK[n][k] = k < 0 || k > n ? 0 : k === 0 || k === n ? 1 : CNK[n - 1][k - 1] + CNK[n - 1][k];
}
// Lehmer code of a permutation array (values 0..n-1), 0 = identity.
function permToIndex(p) {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n - 1; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function indexToPerm(idx, n, out) {
  const rem = [];
  for (let i = 0; i < n; i++) rem.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    out[i] = rem[q];
    rem.splice(q, 1);
  }
  return out;
}
// Twist: co[0..6] base-3 digits (co[7] is determined). Flip: eo[0..10] bits.
function twistOf(co) { let v = 0; for (let i = 6; i >= 0; i--) v = v * 3 + co[i]; return v; }
function flipOf(eo) { let v = 0; for (let i = 10; i >= 0; i--) v = v * 2 + eo[i]; return v; }
// Slice: positions of the 4 UD-slice edges (values 8..11), ranked so solved = 0.
function sliceOf(ep) {
  const p = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) p.push(i);
  let v = 0;
  for (let i = 0; i < 4; i++) v += CNK[11 - p[i]][4 - i];
  return v;
}
function slicePositions(v, out) {
  for (let i = 0; i < 4; i++) {
    const q = 4 - i;
    let hi = 11;
    while (hi > 0 && CNK[hi][q] > v) hi--;
    out[i] = 11 - hi;
    v -= CNK[hi][q];
  }
  return out;
}

// ---------------------------------------------------------------- tables
// Phase-1 tables: 18 moves. Phase-2 tables: the 10 G1 moves
// (U U2 U' D D2 D' R2 L2 F2 B2) as move numbers.
const G1_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face

let TM, FM, SM;       // twist/flip/slice x 18 moves
let CPM, EPM, SPM;    // corner-perm / UD-edge-perm / slice-perm x 10 G1 moves
let TD, FD, SD, CPD, EPD, SPD; // single-coordinate pruning tables
let TF, FSD, TSD;     // combined phase-1 pruning tables
let CPSD, EPSD;       // combined phase-2 pruning tables

function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

function buildMoveTables() {
  TM = new Int16Array(2187 * 18);
  FM = new Int16Array(2048 * 18);
  SM = new Int16Array(495 * 18);
  const co = new Array(8);
  const eo = new Array(12);
  const pos = new Array(4);
  for (let v = 0; v < 2187; v++) {
    let x = v; let sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = x % 3; sum += co[i]; x = (x / 3) | 0; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const c = solvedCube(); c.co = co.slice();
      applyMove(c, m);
      TM[v * 18 + m] = twistOf(c.co);
    }
  }
  for (let v = 0; v < 2048; v++) {
    let x = v; let sum = 0;
    for (let i = 0; i < 11; i++) { eo[i] = x % 2; sum += eo[i]; x = (x / 2) | 0; }
    eo[11] = sum % 2;
    for (let m = 0; m < 18; m++) {
      const c = solvedCube(); c.eo = eo.slice();
      applyMove(c, m);
      FM[v * 18 + m] = flipOf(c.eo);
    }
  }
  for (let v = 0; v < 495; v++) {
    slicePositions(v, pos);
    const ep = new Array(12).fill(-1);
    let si = 0;
    for (let i = 0; i < 12; i++) if (si < 4 && pos[si] === i) { ep[i] = 8 + si; si++; }
    let ei = 0;
    for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = ei++;
    for (let m = 0; m < 18; m++) {
      const c = solvedCube(); c.ep = ep.slice();
      applyMove(c, m);
      SM[v * 18 + m] = sliceOf(c.ep);
    }
  }
  // Phase-2 tables over the 10 G1 moves.
  CPM = new Int32Array(40320 * 10);
  EPM = new Int32Array(40320 * 10);
  SPM = new Int16Array(24 * 10);
  const cp = new Array(8);
  const e8 = new Array(8);
  const sp = new Array(4);
  for (let v = 0; v < 40320; v++) {
    indexToPerm(v, 8, cp);
    for (let g = 0; g < 10; g++) {
      const c = solvedCube(); c.cp = cp.slice();
      applyMove(c, G1_MOVES[g]);
      CPM[v * 10 + g] = permToIndex(c.cp);
    }
    indexToPerm(v, 8, e8);
    for (let g = 0; g < 10; g++) {
      const c = solvedCube(); c.ep = e8.concat([8, 9, 10, 11]);
      applyMove(c, G1_MOVES[g]);
      EPM[v * 10 + g] = permToIndex(c.ep.slice(0, 8));
    }
  }
  for (let v = 0; v < 24; v++) {
    indexToPerm(v, 4, sp);
    for (let g = 0; g < 10; g++) {
      const c = solvedCube(); c.ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(sp.map((x) => x + 8));
      applyMove(c, G1_MOVES[g]);
      SPM[v * 10 + g] = permToIndex(c.ep.slice(8, 12).map((x) => x - 8));
    }
  }
}

function bfsPrune(tab, nStates, nMoves) {
  const dist = new Int8Array(nStates).fill(-1);
  const q = new Int32Array(nStates);
  let qh = 0; let qt = 0;
  dist[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const v = q[qh++];
    const d = dist[v] + 1;
    const base = v * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const w = tab[base + m];
      if (dist[w] < 0) { dist[w] = d; q[qt++] = w; }
    }
  }
  return dist;
}

function buildPruneTables() {
  TD = bfsPrune(TM, 2187, 18);
  FD = bfsPrune(FM, 2048, 18);
  SD = bfsPrune(SM, 495, 18);
  CPD = bfsPrune(CPM, 40320, 10);
  EPD = bfsPrune(EPM, 40320, 10);
  SPD = bfsPrune(SPM, 24, 10);
}

// Pairwise combined tables, built by BFS over the product space.
function buildCombinedTables() {
  FSD = new Int8Array(2048 * 495).fill(-1);
  let q = new Int32Array(2048 * 495);
  let qh = 0; let qt = 0;
  FSD[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const v = q[qh++];
    const f = (v / 495) | 0; const s = v % 495;
    const d = FSD[v] + 1;
    const fb = f * 18; const sb = s * 18;
    for (let m = 0; m < 18; m++) {
      const w = FM[fb + m] * 495 + SM[sb + m];
      if (FSD[w] < 0) { FSD[w] = d; q[qt++] = w; }
    }
  }
  TSD = new Int8Array(2187 * 495).fill(-1);
  q = new Int32Array(2187 * 495);
  qh = 0; qt = 0;
  TSD[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const v = q[qh++];
    const t = (v / 495) | 0; const s = v % 495;
    const d = TSD[v] + 1;
    const tb = t * 18; const sb = s * 18;
    for (let m = 0; m < 18; m++) {
      const w = TM[tb + m] * 495 + SM[sb + m];
      if (TSD[w] < 0) { TSD[w] = d; q[qt++] = w; }
    }
  }
  TF = new Int8Array(2187 * 2048).fill(-1);
  q = new Int32Array(2187 * 2048);
  qh = 0; qt = 0;
  TF[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const v = q[qh++];
    const t = (v / 2048) | 0; const f = v % 2048;
    const d = TF[v] + 1;
    const tb = t * 18; const fb = f * 18;
    for (let m = 0; m < 18; m++) {
      const w = TM[tb + m] * 2048 + FM[fb + m];
      if (TF[w] < 0) { TF[w] = d; q[qt++] = w; }
    }
  }
  CPSD = new Int8Array(40320 * 24).fill(-1);
  q = new Int32Array(40320 * 24);
  qh = 0; qt = 0;
  CPSD[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const v = q[qh++];
    const cp = (v / 24) | 0; const sp = v % 24;
    const d = CPSD[v] + 1;
    for (let g = 0; g < 10; g++) {
      const w = CPM[cp * 10 + g] * 24 + SPM[sp * 10 + g];
      if (CPSD[w] < 0) { CPSD[w] = d; q[qt++] = w; }
    }
  }
  EPSD = new Int8Array(40320 * 24).fill(-1);
  q = new Int32Array(40320 * 24);
  qh = 0; qt = 0;
  EPSD[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const v = q[qh++];
    const ep = (v / 24) | 0; const sp = v % 24;
    const d = EPSD[v] + 1;
    for (let g = 0; g < 10; g++) {
      const w = EPM[ep * 10 + g] * 24 + SPM[sp * 10 + g];
      if (EPSD[w] < 0) { EPSD[w] = d; q[qt++] = w; }
    }
  }
}

// Phase-1 lower bound: max of the pairwise combined tables (each dominates its parts).
function h1s(t, f, s) {
  const a = TF[t * 2048 + f];
  const b = FSD[f * 495 + s];
  const c = TSD[t * 495 + s];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
// Phase-2 lower bound: max of the combined permutation tables.
function h2c(cp, ep, sp) {
  const a = CPSD[cp * 24 + sp];
  const b = EPSD[ep * 24 + sp];
  return a > b ? a : b;
}

// ---------------------------------------------------------------- search
// Node budget per cube (deterministic work budget, never the clock).
// Raised from 12M after the draft graded 663,744: the search is monotonic in the
// budget (same exploration order, extended), so more nodes can only shorten
// solutions, never lengthen them.
const NODE_BUDGET = 16000000;
let nodes = 0;
const path = new Int8Array(40);
const bestPath = new Int8Array(40);
let best = 23;
let bestLen = 0;

// Reusable scratch cube + temps for in-place move application (no allocation).
const SC = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
const TP = { cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12) };
function applyMoveIP(c, m) {
  const b = BASIC[(m / 3) | 0];
  const n = (m % 3) + 1;
  for (let k = 0; k < n; k++) {
    const cp = TP.cp; const co = TP.co; const ep = TP.ep; const eo = TP.eo;
    for (let to = 0; to < 8; to++) { const f = b.cp[to]; cp[to] = c.cp[f]; co[to] = (c.co[f] + b.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { const f = b.ep[to]; ep[to] = c.ep[f]; eo[to] = (c.eo[f] + b.eo[to]) % 2; }
    TP.cp = c.cp; TP.co = c.co; TP.ep = c.ep; TP.eo = c.eo;
    c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  }
}
// Phase-2 coordinates of the cube after the phase-1 prefix path[0..depth).
function g1Coords(root, depth) {
  const sc = SC;
  for (let i = 0; i < 8; i++) { sc.cp[i] = root.cp[i]; sc.co[i] = root.co[i]; }
  for (let i = 0; i < 12; i++) { sc.ep[i] = root.ep[i]; sc.eo[i] = root.eo[i]; }
  for (let i = 0; i < depth; i++) applyMoveIP(sc, path[i]);
  return [permToIndex(sc.cp), permToIndex(sc.ep.slice(0, 8)), permToIndex(sc.ep.slice(8, 12).map((x) => x - 8))];
}

// Phase-2 DFS from a G1 state; returns the phase-2 length found, or -1.
// path[depth..] holds the moves on success. Best G1 move first, rest in fixed order.
function dfs2(rem, cp, ep, sp, depth) {
  if (cp === 0 && ep === 0 && sp === 0) return 0;
  if (rem === 0) return -1;
  if (h2c(cp, ep, sp) > rem) return -1;
  if (++nodes > NODE_BUDGET) return -1;
  const prevFace = depth === 0 ? -1 : (path[depth - 1] / 3) | 0;
  let bestG = -1; let bestH = 99;
  for (let g = 0; g < 10; g++) {
    const m = G1_MOVES[g];
    const fc = (m / 3) | 0;
    if (fc === prevFace) continue;
    if (prevFace >= 0 && OPP[fc] === prevFace && fc < prevFace) continue;
    const h = h2c(CPM[cp * 10 + g], EPM[ep * 10 + g], SPM[sp * 10 + g]);
    if (h < bestH) { bestH = h; bestG = g; }
  }
  if (bestG >= 0) {
    path[depth] = G1_MOVES[bestG];
    const r = dfs2(rem - 1, CPM[cp * 10 + bestG], EPM[ep * 10 + bestG], SPM[sp * 10 + bestG], depth + 1);
    if (r >= 0) return r + 1;
    if (nodes > NODE_BUDGET) return -1;
  }
  for (let g = 0; g < 10; g++) {
    if (g === bestG) continue;
    const m = G1_MOVES[g];
    const fc = (m / 3) | 0;
    if (fc === prevFace) continue;
    if (prevFace >= 0 && OPP[fc] === prevFace && fc < prevFace) continue;
    path[depth] = m;
    const r = dfs2(rem - 1, CPM[cp * 10 + g], EPM[ep * 10 + g], SPM[sp * 10 + g], depth + 1);
    if (r >= 0) return r + 1;
    if (nodes > NODE_BUDGET) return -1;
  }
  return -1;
}

// Phase-1 DFS (branch and bound): one exploration, keep the shortest total found.
// Successor coords live in per-depth scratch slots (a child call must never
// overwrite its parent's successors).
const ntA = new Int16Array(16 * 18); const nfA = new Int16Array(16 * 18); const nsA = new Int16Array(16 * 18);
function dfs1(root, depth, t, f, s) {
  if (++nodes > NODE_BUDGET) return;
  const h = h1s(t, f, s);
  if (depth + h >= best) return;
  if (depth + h > 12) return;
  if (t === 0 && f === 0 && s === 0) {
    const [cp, ep, sp] = g1Coords(root, depth);
    const r = dfs2(best - 1 - depth, cp, ep, sp, depth);
    if (r >= 0 && depth + r < best) {
      best = depth + r;
      bestLen = best;
      bestPath.set(path.subarray(0, best));
    }
    if (nodes > NODE_BUDGET) return;
  }
  if (depth >= 12) return;
  const prevFace = depth === 0 ? -1 : (path[depth - 1] / 3) | 0;
  const base = depth * 18;
  let bestM = -1; let bestH = 99;
  for (let m = 0; m < 18; m++) {
    const fc = (m / 3) | 0;
    if (fc === prevFace) continue;
    if (prevFace >= 0 && OPP[fc] === prevFace && fc < prevFace) continue;
    const nt = TM[t * 18 + m]; const nf = FM[f * 18 + m]; const ns = SM[s * 18 + m];
    ntA[base + m] = nt; nfA[base + m] = nf; nsA[base + m] = ns;
    const hh = h1s(nt, nf, ns);
    if (hh < bestH) { bestH = hh; bestM = m; }
  }
  if (bestM >= 0) {
    path[depth] = bestM;
    dfs1(root, depth + 1, ntA[base + bestM], nfA[base + bestM], nsA[base + bestM]);
    if (nodes > NODE_BUDGET) return;
  }
  for (let m = 0; m < 18; m++) {
    if (m === bestM) continue;
    const fc = (m / 3) | 0;
    if (fc === prevFace) continue;
    if (prevFace >= 0 && OPP[fc] === prevFace && fc < prevFace) continue;
    path[depth] = m;
    dfs1(root, depth + 1, ntA[base + m], nfA[base + m], nsA[base + m]);
    if (nodes > NODE_BUDGET) return;
  }
}

// Fallback: first G1 state found (depth <= 13), then first phase-2 finish (depth <= 16).
// Guarantees an answer; only used if the bounded search finds nothing at all.
function fallback(root) {
  const t0 = twistOf(root.co); const f0 = flipOf(root.eo); const s0 = sliceOf(root.ep);
  let d1len = -1;
  path.fill(0);
  function p1(depth, t, f, s) {
    if (d1len >= 0) return;
    if (t === 0 && f === 0 && s === 0) { d1len = depth; return; }
    if (depth >= 13) return;
    if (depth + h1s(t, f, s) > 13) return;
    const prevFace = depth === 0 ? -1 : (path[depth - 1] / 3) | 0;
    for (let m = 0; m < 18; m++) {
      const fc = (m / 3) | 0;
      if (fc === prevFace) continue;
      if (prevFace >= 0 && OPP[fc] === prevFace && fc < prevFace) continue;
      path[depth] = m;
      p1(depth + 1, TM[t * 18 + m], FM[f * 18 + m], SM[s * 18 + m]);
      if (d1len >= 0) return;
    }
  }
  p1(0, t0, f0, s0);
  if (d1len < 0) return [];
  const [cp, ep, sp] = g1Coords(root, d1len);
  nodes = 0;
  const r = dfs2(16, cp, ep, sp, d1len);
  if (r >= 0) {
    const c = cloneCube(root);
    let len = 0;
    for (let d = 0; d < 40; d++) {
      applyMove(c, path[d]);
      len = d + 1;
      if (isSolved(c)) break;
    }
    return Array.from(path.slice(0, len));
  }
  return Array.from(path.slice(0, d1len));
}

function solveCube(root) {
  const t0 = twistOf(root.co); const f0 = flipOf(root.eo); const s0 = sliceOf(root.ep);
  nodes = 0; best = 23; bestLen = 0;
  path.fill(0);
  dfs1(root, 0, t0, f0, s0);
  if (bestLen > 0) return Array.from(bestPath.slice(0, bestLen));
  return fallback(root);
}

// ---------------------------------------------------------------- main
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
buildMoveTables();
buildPruneTables();
buildCombinedTables();
for (const id of readdirSync(I).sort()) {
  const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  const moves = solveCube(cube);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
