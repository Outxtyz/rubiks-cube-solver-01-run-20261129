// CubeForge — a from-scratch Kociemba two-phase Rubik's Cube solver.
//
// Design (all code authored in this session, no lookup tables shipped):
//   * A 54-facelet model whose six face turns are derived from the cube net
//     (faces U R F D L B, nine facelets each, row-major as seen from outside).
//   * A cubie model (corner/edge permutation + orientation) whose 18 moves are
//     *computed* at start-up by applying each face turn to the solved facelets
//     and reading the cubie coordinates back — so the move tables can never
//     disagree with the facelet geometry.
//   * Kociemba two-phase search on coordinates: phase 1 (corner twist 2187,
//     edge flip 2048, UD-slice 495) then phase 2 (corner perm 40320, UD-edge
//     perm 40320, slice perm 24), with BFS pruning tables built at start-up.
//   * The search first secures a valid solution (minimal phase-1 depth, then
//     phase 2), then deepens: it re-enumerates phase-1 solutions at every
//     depth and keeps the shortest total found, so it beats a plain two-phase
//     run. Work is budgeted by a fixed node count per cube, never by the
//     clock, so two executions write identical bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Facelet model
// ---------------------------------------------------------------------------
const FACES = 'URFDLB';
// f(face, n): index of facelet n (1..9, row-major as seen from outside).
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;

// Each face turn as cycles of facelet positions: a sticker at cycle[i] moves
// to cycle[i + 1] (wrapping). Derived from the net: U's picture has B at the
// top and F at the bottom; D's picture has F at the top; R's picture has F
// on the left and B on the right; L's picture has B on the left and F on the
// right; F's picture is upright; B's picture is seen from behind (R left,
// L right).
const FACE_CYCLES = [
  // U: clockwise seen from above.
  [[f('U', 1), f('U', 3), f('U', 9), f('U', 7)], [f('U', 2), f('U', 6), f('U', 8), f('U', 4)],
   [f('F', 1), f('L', 1), f('B', 1), f('R', 1)], [f('F', 2), f('L', 2), f('B', 2), f('R', 2)],
   [f('F', 3), f('L', 3), f('B', 3), f('R', 3)]],
  // R: clockwise seen from the right.
  [[f('R', 1), f('R', 3), f('R', 9), f('R', 7)], [f('R', 2), f('R', 6), f('R', 8), f('R', 4)],
   [f('U', 9), f('B', 1), f('D', 9), f('F', 9)], [f('U', 6), f('B', 4), f('D', 6), f('F', 6)],
   [f('U', 3), f('B', 7), f('D', 3), f('F', 3)]],
  // F: clockwise seen from the front.
  [[f('F', 1), f('F', 3), f('F', 9), f('F', 7)], [f('F', 2), f('F', 6), f('F', 8), f('F', 4)],
   [f('U', 7), f('R', 1), f('D', 3), f('L', 9)], [f('U', 8), f('R', 4), f('D', 2), f('L', 6)],
   [f('U', 9), f('R', 7), f('D', 1), f('L', 3)]],
  // D: clockwise seen from below.
  [[f('D', 1), f('D', 3), f('D', 9), f('D', 7)], [f('D', 2), f('D', 6), f('D', 8), f('D', 4)],
   [f('F', 7), f('R', 7), f('B', 7), f('L', 7)], [f('F', 8), f('R', 8), f('B', 8), f('L', 8)],
   [f('F', 9), f('R', 9), f('B', 9), f('L', 9)]],
  // L: clockwise seen from the left.
  [[f('L', 1), f('L', 3), f('L', 9), f('L', 7)], [f('L', 2), f('L', 6), f('L', 8), f('L', 4)],
   [f('U', 1), f('F', 1), f('D', 1), f('B', 9)], [f('U', 4), f('F', 4), f('D', 4), f('B', 6)],
   [f('U', 7), f('F', 7), f('D', 7), f('B', 3)]],
  // B: clockwise seen from behind.
  [[f('B', 1), f('B', 3), f('B', 9), f('B', 7)], [f('B', 2), f('B', 6), f('B', 8), f('B', 4)],
   [f('U', 3), f('L', 1), f('D', 7), f('R', 9)], [f('U', 2), f('L', 4), f('D', 8), f('R', 6)],
   [f('U', 1), f('L', 7), f('D', 9), f('R', 3)]],
];

// FACE_PERM[face][dest] = source: after the turn, position dest holds the
// sticker that was at position source.
const FACE_PERM = FACE_CYCLES.map((cycles) => {
  const p = Array.from({ length: 54 }, (_, i) => i);
  for (const c of cycles) {
    for (let i = 0; i < c.length; i++) p[c[(i + 1) % c.length]] = c[i];
  }
  return p;
});

function applyFacelets(state, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = state[perm[i]];
  return out;
}

// ---------------------------------------------------------------------------
// Cubie model
// ---------------------------------------------------------------------------
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB and edges UR, UF, UL, UB,
// DR, DF, DL, DB, FR, FL, BL, BR, with the facelets of each position.
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

const CORNER_BY_COLORS = new Map();
for (let j = 0; j < 8; j++) CORNER_BY_COLORS.set([...CORNER_COLOR[j]].sort().join(''), j);
const EDGE_BY_COLORS = new Map();
for (let j = 0; j < 12; j++) EDGE_BY_COLORS.set([...EDGE_COLOR[j]].sort().join(''), j);

// A cube is { cp, co, ep, eo }: corner/edge permutation and orientation.
const ID_CP = [0, 1, 2, 3, 4, 5, 6, 7];
const ID_EP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const ZERO_CO = [0, 0, 0, 0, 0, 0, 0, 0];
const ZERO_EO = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

function fromFacelets(state) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const letters = [state[CORNER_FACELET[i][0]], state[CORNER_FACELET[i][1]], state[CORNER_FACELET[i][2]]];
    const j = CORNER_BY_COLORS.get([...letters].sort().join(''));
    cp[i] = j;
    co[i] = letters.indexOf(CORNER_COLOR[j][0]);
  }
  for (let i = 0; i < 12; i++) {
    const letters = [state[EDGE_FACELET[i][0]], state[EDGE_FACELET[i][1]]];
    const j = EDGE_BY_COLORS.get([...letters].sort().join(''));
    ep[i] = j;
    eo[i] = letters.indexOf(EDGE_COLOR[j][0]);
  }
  return { cp, co, ep, eo };
}

function isSolvedCube(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// combine(a, b): the transform "apply a, then apply b".
function combine(a, b) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = a.cp[b.cp[i]];
    co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = a.ep[b.ep[i]];
    eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

function applyMove(cube, m) {
  return combine(cube, MOVES[m]);
}

function applyMoves(cube, moves) {
  let c = cube;
  for (const m of moves) c = combine(c, MOVES[m]);
  return c;
}

// The 18 moves, move = face * 3 + power (power 0 quarter, 1 half, 2 counter).
// Each quarter turn is read off the facelet model; half/counter are composed.
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB'.split('');
const MOVES = [];
for (let face = 0; face < 6; face++) {
  const q = fromFacelets(applyFacelets(SOLVED_FACELETS, FACE_PERM[face]));
  const h = combine(q, q);
  const p = combine(h, q);
  MOVES.push(q, h, p);
}
const MOVE_FACE = [0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5];
const OPP_FACE = [3, 4, 5, 0, 1, 2];
const MOVE_NAME = [];
for (let face = 0; face < 6; face++) {
  MOVE_NAME.push(FACES[face], FACES[face] + '2', FACES[face] + "'");
}
// Phase-2 moves (U/D any power, R/L/F/B half turns only), as global move ids.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
const C = [];
for (let n = 0; n <= 12; n++) {
  C[n] = [];
  for (let k = 0; k <= 12; k++) C[n][k] = k > n ? 0 : k === 0 ? 1 : C[n - 1][k - 1] + C[n - 1][k];
}

// Corner twist: base-3 number of co[0..6] (co[7] is forced by the sum).
function twistCoord(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function twistToCo(t) {
  const co = new Array(8).fill(0);
  let s = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = t % 3;
    s += co[i];
    t = (t / 3) | 0;
  }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}

// Edge flip: base-2 number of eo[0..10] (eo[11] is forced by parity).
function flipCoord(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = v * 2 + eo[i];
  return v;
}
function flipToEo(v) {
  const eo = new Array(12).fill(0);
  let s = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = v % 2;
    s += eo[i];
    v = (v / 2) | 0;
  }
  eo[11] = s % 2;
  return eo;
}

// UD-slice: combinadic rank of the positions of the four slice edges
// (edge values 8..11). Solved state (positions 8,9,10,11) has rank 494.
function sliceCoord(ep) {
  let r = 0;
  let k = 0;
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 8) {
      r += C[i][k + 1];
      k++;
    }
  }
  return r;
}
function sliceToEp(rank) {
  const pos = [];
  let r = rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (C[p + 1][k] <= r) p++;
    pos.push(p);
    r -= C[p][k];
  }
  const inSlice = new Set(pos);
  const ep = new Array(12);
  let s = 8;
  let n = 0;
  for (let i = 0; i < 12; i++) {
    if (inSlice.has(i)) ep[i] = s++;
    else ep[i] = n++;
  }
  return ep;
}

// Lehmer code of a permutation (0..n!-1); inverse below.
function permCoord(p) {
  const n = p.length;
  let c = 0;
  for (let i = 0; i < n - 1; i++) {
    let s = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) s++;
    c = c * (n - i) + s;
  }
  return c;
}
function permUnrank(n, coord) {
  const items = Array.from({ length: n }, (_, i) => i);
  const p = new Array(n);
  let c = coord;
  for (let i = 0; i < n; i++) {
    const fac = FACT[n - 1 - i];
    const idx = (c / fac) | 0;
    p[i] = items.splice(idx, 1)[0];
    c -= idx * fac;
  }
  return p;
}

// Phase-2 coordinates of a G1 cube: corner perm, UD-edge perm, slice perm.
function phase2Coords(c) {
  return {
    cp: permCoord(c.cp),
    ep: permCoord(c.ep.slice(0, 8)),
    sp: permCoord(c.ep.slice(8).map((x) => x - 8)),
  };
}

// ---------------------------------------------------------------------------
// Move tables + pruning tables (all computed at start-up, deterministic)
// ---------------------------------------------------------------------------
function cubeOf(cp, co, ep, eo) {
  return { cp: cp.slice(), co: co.slice(), ep: ep.slice(), eo: eo.slice() };
}

// Build moveTable[v][move] for a coordinate: fromCoord builds a representative
// cube carrying that coordinate (everything else solved), toCoord reads it back.
function buildMoveTable(size, fromCoord, toCoord, moveIds) {
  const tab = new Array(size);
  for (let v = 0; v < size; v++) {
    const base = fromCoord(v);
    const row = new Array(moveIds.length);
    for (let i = 0; i < moveIds.length; i++) row[i] = toCoord(combine(base, MOVES[moveIds[i]]));
    tab[v] = row;
  }
  return tab;
}

function buildPrun(size, moveTable, goal) {
  const prun = new Int16Array(size).fill(-1);
  prun[goal] = 0;
  const queue = [goal];
  for (let head = 0; head < queue.length; head++) {
    const v = queue[head];
    const d = prun[v];
    const row = moveTable[v];
    for (let i = 0; i < row.length; i++) {
      const w = row[i];
      if (prun[w] === -1) {
        prun[w] = d + 1;
        queue.push(w);
      }
    }
  }
  return prun;
}

const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];

let twistMove;
let flipMove;
let sliceMove;
let cpMove;
let epMove;
let spMove;
let twistPrun;
let flipPrun;
let slicePrun;
let cpPrun;
let epPrun;
let spPrun;

function buildTables() {
  twistMove = buildMoveTable(2187,
    (v) => cubeOf(ID_CP, twistToCo(v), ID_EP, ZERO_EO),
    (c) => twistCoord(c.co), ALL_MOVES);
  flipMove = buildMoveTable(2048,
    (v) => cubeOf(ID_CP, ZERO_CO, ID_EP, flipToEo(v)),
    (c) => flipCoord(c.eo), ALL_MOVES);
  sliceMove = buildMoveTable(495,
    (v) => cubeOf(ID_CP, ZERO_CO, sliceToEp(v), ZERO_EO),
    (c) => sliceCoord(c.ep), ALL_MOVES);
  cpMove = buildMoveTable(40320,
    (v) => cubeOf(permUnrank(8, v), ZERO_CO, ID_EP, ZERO_EO),
    (c) => permCoord(c.cp), P2_MOVES);
  epMove = buildMoveTable(40320,
    (v) => cubeOf(ID_CP, ZERO_CO, permUnrank(8, v).concat([8, 9, 10, 11]), ZERO_EO),
    (c) => permCoord(c.ep.slice(0, 8)), P2_MOVES);
  spMove = buildMoveTable(24,
    (v) => cubeOf(ID_CP, ZERO_CO, [0, 1, 2, 3, 4, 5, 6, 7].concat(permUnrank(4, v).map((x) => x + 8)), ZERO_EO),
    (c) => permCoord(c.ep.slice(8).map((x) => x - 8)), P2_MOVES);

  twistPrun = buildPrun(2187, twistMove, 0);
  flipPrun = buildPrun(2048, flipMove, 0);
  slicePrun = buildPrun(495, sliceMove, 494);
  cpPrun = buildPrun(40320, cpMove, 0);
  epPrun = buildPrun(40320, epMove, 0);
  spPrun = buildPrun(24, spMove, 0);
  twSlPrun = buildPairPrun(twistMove, sliceMove, 2187, 495, 494);
  flSlPrun = buildPairPrun(flipMove, sliceMove, 2048, 495, 494);
  cpSpPrun = buildPairPrunP2(cpMove, spMove, 40320, 24);
  epSpPrun = buildPairPrunP2(epMove, spMove, 40320, 24);
}

// ---------------------------------------------------------------------------
// Search (IDA* on coordinates; node-budgeted, never clock-budgeted)
// ---------------------------------------------------------------------------
// Two budgets, both deterministic node counts (never the wall clock), so two
// runs spend the same nodes and write the same bytes:
//   * NODE_BUDGET: hard cap per cube (a safety net; the combined heuristic
//     below keeps real usage far under it).
//   * a per-attempt cap: one phase-2 attempt that runs too deep is abandoned
//     instead of eating the whole cube budget.
const NODE_BUDGET = 3000000;
let nodes = 0;
let cap = 0;
let hitCap = false;
let exhausted = false;

function checkBudget() {
  nodes++;
  if (nodes > NODE_BUDGET) {
    exhausted = true;
    return false;
  }
  if (nodes > cap) {
    hitCap = true;
    return false;
  }
  return true;
}

// Combined phase-1 pruning tables: (twist, slice) and (flip, slice).
// The single-coordinate tables only say how far twist (or flip, or slice)
// is from solved on its own; the pair tables say how far twist AND slice
// are from solved TOGETHER, which is a much tighter lower bound — the
// phase-1 search drops from millions of nodes per cube to thousands.
// BFS start is the solved pair (first coordinate 0, slice 494), NOT index
// 0: the solved slice coordinate is 494, and starting at 0 measures the
// distance to a non-solved state, which over-prunes and makes every cube
// unsolvable.
let twSlPrun;
let flSlPrun;
function buildPairPrun(moveA, moveB, sizeA, sizeB, solvedB) {
  const N = sizeA * sizeB;
  const dist = new Int8Array(N).fill(-1);
  const q = new Int32Array(N);
  let qh = 0, qt = 0;
  dist[solvedB] = 0;
  q[qt++] = solvedB;
  while (qh < qt) {
    const s = q[qh++];
    const a = (s / sizeB) | 0, b = s % sizeB;
    const d = dist[s];
    for (let m = 0; m < 18; m++) {
      const na = moveA[a][m], nb = moveB[b][m];
      const ns = na * sizeB + nb;
      if (dist[ns] < 0) {
        dist[ns] = d + 1;
        q[qt++] = ns;
      }
    }
  }
  return dist;
}

// Phase-1 heuristic: max of the three single tables and the two pair tables.
function h1(tw, fl, sl) {
  let h = twistPrun[tw];
  const f = flipPrun[fl];
  if (f > h) h = f;
  const s = slicePrun[sl];
  if (s > h) h = s;
  const a = twSlPrun[tw * 495 + sl];
  if (a > h) h = a;
  const b = flSlPrun[fl * 495 + sl];
  if (b > h) h = b;
  return h;
}

// Combined phase-2 pruning tables: (corner perm, slice perm) and
// (UD-edge perm, slice perm). Same idea as phase 1: the pair distance is
// a much tighter lower bound than the single-coordinate maxima (h2 rises
// from ~6-7 to ~8-9 on a typical G1 state), which makes the phase-2
// "prove no solution at this depth" steps affordable. Phase 2 uses only
// its 10 moves, and the solved pair is index 0.
let cpSpPrun;
let epSpPrun;
function buildPairPrunP2(moveA, moveB, sizeA, sizeB) {
  const N = sizeA * sizeB;
  const dist = new Int8Array(N).fill(-1);
  const q = new Int32Array(N);
  let qh = 0, qt = 0;
  dist[0] = 0;
  q[qt++] = 0;
  while (qh < qt) {
    const s = q[qh++];
    const a = (s / sizeB) | 0, b = s % sizeB;
    const d = dist[s];
    for (let i = 0; i < 10; i++) {
      const na = moveA[a][i], nb = moveB[b][i];
      const ns = na * sizeB + nb;
      if (dist[ns] < 0) {
        dist[ns] = d + 1;
        q[qt++] = ns;
      }
    }
  }
  return dist;
}

// Phase-2 heuristic: max of the three single tables and the two pair tables.
function h2(cp, ep, sp) {
  let h = cpPrun[cp];
  const e = epPrun[ep];
  if (e > h) h = e;
  const s = spPrun[sp];
  if (s > h) h = s;
  const a = cpSpPrun[cp * 24 + sp];
  if (a > h) h = a;
  const b = epSpPrun[ep * 24 + sp];
  if (b > h) h = b;
  return h;
}

// Phase-1 depth-first search to at most maxDepth. The goal (a G1 state:
// corners and edges oriented, slice edges in the slice) is checked at
// EVERY node, so a solution at any depth up to maxDepth is accepted.
// Collects up to `limit` solutions (each a list of move ids) into `out`.
// Child moves are tried best-first (lowest child heuristic), which finds
// a G1 state after far fewer nodes than face order. Same-face moves never
// follow each other; an opposite-face move after its partner is skipped
// when its face index is smaller, which drops commuting duplicates.
function dfsPhase1(tw, fl, sl, depth, maxDepth, lastFace, path, out, limit) {
  if (hitCap || exhausted || out.length >= limit) return;
  if (!checkBudget()) return;
  if (tw === 0 && fl === 0 && sl === 494) {
    out.push(path.slice());
    return;
  }
  if (depth === maxDepth) return;
  if (depth + h1(tw, fl, sl) > maxDepth) return;
  const cands = [];
  for (let m = 0; m < 18; m++) {
    const face = MOVE_FACE[m];
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPP_FACE[lastFace] && face < lastFace) continue;
    const ntw = twistMove[tw][m], nfl = flipMove[fl][m], nsl = sliceMove[sl][m];
    cands.push([h1(ntw, nfl, nsl), m, ntw, nfl, nsl]);
  }
  cands.sort((a, b) => (a[0] - b[0]) || (a[1] - b[1]));
  for (const c of cands) {
    path.push(c[1]);
    dfsPhase1(c[2], c[3], c[4], depth + 1, maxDepth, MOVE_FACE[c[1]], path, out, limit);
    path.pop();
    if (hitCap || exhausted || out.length >= limit) return;
  }
}

// Phase-2 depth-first search to at most maxDepth. The goal (solved) is
// checked at every node. Appends the found moves to `path` and returns
// true on success. Child moves are tried best-first, as in phase 1.
function dfsPhase2(cp, ep, sp, depth, maxDepth, lastFace, path) {
  if (hitCap || exhausted) return false;
  if (!checkBudget()) return false;
  if (cp === 0 && ep === 0 && sp === 0) return true;
  if (depth === maxDepth) return false;
  if (depth + h2(cp, ep, sp) > maxDepth) return false;
  const cands = [];
  for (let i = 0; i < P2_MOVES.length; i++) {
    const m = P2_MOVES[i];
    const face = MOVE_FACE[m];
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPP_FACE[lastFace] && face < lastFace) continue;
    const ncp = cpMove[cp][i], nep = epMove[ep][i], nsp = spMove[sp][i];
    cands.push([h2(ncp, nep, nsp), i, ncp, nep, nsp]);
  }
  cands.sort((a, b) => (a[0] - b[0]) || (a[1] - b[1]));
  for (const c of cands) {
    path.push(P2_MOVES[c[1]]);
    if (dfsPhase2(c[2], c[3], c[4], depth + 1, maxDepth, MOVE_FACE[P2_MOVES[c[1]]], path)) return true;
    path.pop();
    if (hitCap || exhausted) return false;
  }
  return false;
}

// One phase-1 enumeration attempt at depth at most `d1`, collecting up to
// `limit` solutions, capped at `budget` nodes.
function runPhase1(tw, fl, sl, d1, limit, budget) {
  const sols = [];
  cap = nodes + budget;
  hitCap = false;
  dfsPhase1(tw, fl, sl, 0, d1, -1, [], sols, limit);
  return sols;
}

// One phase-2 attempt at depth at most `d2`, capped at `budget` nodes.
// Returns { ok, moves }.
function runPhase2(cp, ep, sp, d2, budget) {
  const p2 = [];
  cap = nodes + budget;
  hitCap = false;
  const ok = dfsPhase2(cp, ep, sp, 0, d2, -1, p2);
  return { ok, moves: p2 };
}

// Phase 2 for one G1 state: find the minimal depth by DESCENDING search.
// Iterative deepening from the bottom pays a "prove no solution" at EVERY
// depth below the minimum, which is the expensive part. Descending instead
// finds any solution at a generous depth (14), then tries one move shorter,
// repeating: each successful shorten is a cheap find, and only the final
// step pays one prove (or hits the cap, in which case the current best is
// kept). Phase 2 never needs more than 18. Returns the move list or null.
function solvePhase2(g1, budget) {
  const c = phase2Coords(g1);
  const h = h2(c.cp, c.ep, c.sp);
  cap = nodes + budget;
  hitCap = false;
  let best = null;
  for (let D2 = 14; D2 <= 18; D2++) {
    const p = [];
    hitCap = false;
    const ok = dfsPhase2(c.cp, c.ep, c.sp, 0, D2, -1, p);
    if (ok) {
      best = p;
      break;
    }
    if (hitCap || exhausted) return null;
  }
  if (!best) return null;
  while (best.length > h) {
    const p = [];
    hitCap = false;
    const ok = dfsPhase2(c.cp, c.ep, c.sp, 0, best.length - 1, -1, p);
    if (ok) best = p;
    else return best;
  }
  return best;
}

// Merge adjacent same-face moves (sums their quarter turns mod 4).
function simplify(moves) {
  const stack = [];
  for (const m of moves) {
    const face = (m / 3) | 0;
    const pow = m % 3;
    const top = stack[stack.length - 1];
    if (top && top[0] === face) {
      const total = (top[1] + pow + 2) % 4;
      stack.pop();
      if (total === 1) stack.push([face, 0]);
      else if (total === 2) stack.push([face, 1]);
      else if (total === 3) stack.push([face, 2]);
    } else {
      stack.push([face, pow]);
    }
  }
  return stack.map(([face, pow]) => face * 3 + pow);
}

function solveCube(facelets) {
  const cube = fromFacelets(facelets.split(''));
  if (isSolvedCube(cube)) return [];
  const tw = twistCoord(cube.co);
  const fl = flipCoord(cube.eo);
  const sl = sliceCoord(cube.ep);
  nodes = 0;
  exhausted = false;
  let best = null;

  // Phase 1 is cheap now (combined heuristic), so find its minimal depth
  // by iterative deepening from the heuristic lower bound, and collect
  // several solutions there: different G1 states need different phase-2
  // depths, and the shortest total wins. A longer phase 1 (d1min+1,
  // d1min+2) sometimes reaches a G1 state with a much shorter phase 2,
  // so those depths are tried too, as long as they can still beat the
  // current best. A G1 state whose optimistic phase-2 lower bound cannot
  // beat the best is skipped without searching it.
  const h1v = h1(tw, fl, sl);
  let d1min = -1;
  for (let d1 = h1v; d1 <= 12 && !exhausted; d1++) {
    const sols = runPhase1(tw, fl, sl, d1, 20, 400000);
    if (sols.length) {
      d1min = d1;
      // Most promising G1 states first (lowest phase-2 lower bound), so
      // if the node budget runs out the best states have already been
      // tried.
      const scored = sols.map((s1) => {
        const g1 = applyMoves(cube, s1);
        const c = phase2Coords(g1);
        return { s1, g1, h: h2(c.cp, c.ep, c.sp) };
      });
      scored.sort((a, b) => a.h - b.h);
      for (const { s1, g1, h } of scored) {
        if (exhausted) break;
        if (best && d1 + h >= best.length) continue;
        const p2 = solvePhase2(g1, 400000);
        if (p2 && (!best || s1.length + p2.length < best.length)) {
          best = s1.concat(p2);
        }
      }
      break;
    }
    if (hitCap) break;
  }
  if (d1min >= 0) {
    for (let extra = 1; extra <= 2 && !exhausted; extra++) {
      const d1 = d1min + extra;
      if (d1 > 12) break;
      if (best && d1 + 1 >= best.length) break;
      const sols = runPhase1(tw, fl, sl, d1, 10, 400000);
      const scored = sols.map((s1) => {
        const g1 = applyMoves(cube, s1);
        const c = phase2Coords(g1);
        return { s1, g1, h: h2(c.cp, c.ep, c.sp) };
      });
      scored.sort((a, b) => a.h - b.h);
      for (const { s1, g1, h } of scored) {
        if (exhausted) break;
        if (best && d1 + h >= best.length) continue;
        const p2 = solvePhase2(g1, 400000);
        if (p2 && (!best || s1.length + p2.length < best.length)) {
          best = s1.concat(p2);
        }
      }
    }
  }
  // Fallback if nothing landed yet: the deepest phase-1 depth with the
  // remaining budget (phase 2 is at most 18, so this essentially always
  // lands).
  if (!best && !exhausted) {
    const sols = runPhase1(tw, fl, sl, 12, 4, NODE_BUDGET - nodes);
    for (const s1 of sols) {
      if (best || exhausted) break;
      const p2 = solvePhase2(applyMoves(cube, s1), NODE_BUDGET - nodes);
      if (p2) best = s1.concat(p2);
    }
  }
  if (!best) return null;
  const simp = simplify(best);
  if (isSolvedCube(applyMoves(cube, simp))) return simp;
  if (isSolvedCube(applyMoves(cube, best))) return best;
  return null;
}

// ---------------------------------------------------------------------------
// Driver: one run answers every instance of the set.
// ---------------------------------------------------------------------------
const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

function main() {
  buildTables();
  const ids = readdirSync(INPUT).sort();
  for (const id of ids) {
    let facelets = '';
    try {
      facelets = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
    } catch {
      facelets = '';
    }
    let out = '\n';
    if (/^[URFDLB]{54}$/.test(facelets)) {
      const sol = solveCube(facelets);
      if (sol) out = sol.map((m) => MOVE_NAME[m]).join(' ') + '\n';
    }
    mkdirSync(join(OUTPUT, id), { recursive: true });
    writeFileSync(join(OUTPUT, id, 'solution.txt'), out);
  }
}

main();
