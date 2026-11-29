// Rubik's Cube solver — a two-phase solver written from scratch.
//
// Algorithm (my own implementation of Herbert Kociemba's two-phase idea, built from
// first principles, no solver library used anywhere):
//   * The cube is a cubie state: corner permutation + orientation (8 corners) and
//     edge permutation + orientation (12 edges). The six face turns are derived from
//     the 3D geometry of the cube (rotating a layer of facelets by 90 degrees about
//     the face normal), not copied from any table.
//   * Phase 1 drives the cube into the subgroup G1: all corners and edges correctly
//     oriented, and the four UD-slice edges inside the slice. Its coordinates are
//     corner twist (3^7), edge flip (2^11) and slice-edge position (C(12,4)).
//   * Phase 2 solves inside G1 with the ten moves U, U2, U', D, D2, D', R2, L2, F2,
//     B2. Its coordinates are corner permutation (8!), permutation of the eight
//     non-slice edges (8!) and permutation of the four slice edges (4!).
//   * Both phases run IDA* (iterative-deepening depth-first search) guided by
//     pruning tables computed at startup by breadth-first search from the solved
//     state: (twist, slice), (flip, slice) and (twist, flip) for phase 1;
//     (corner perm, slice perm), (edge perm, slice perm) for phase 2. The
//     (twist, flip) table is the third pair of phase-1 coordinates: it is the
//     exact distance to fix corner twist and edge flip together, so taking the
//     max of the three tables prunes the phase-1 tree far harder than any two.
//   * The cube is tried in all 24 whole-cube orientations (each a relabelling of the
//     faces obtained from a 3D rotation matrix); the shortest solution over all
//     orientations wins. A fixed node budget (never the wall clock) keeps the run
//     deterministic: two runs on the same input write byte-identical output.
//   * Final move strings are simplified (same-face neighbours merged or cancelled)
//     and every solution is verified by replay before it is written.
//
// Input:  /input/<id>/cube.txt (or $MAKEFUN_INPUT_DIR), one 54-letter facelet
//         string per instance in Kociemba order (faces U, R, F, D, L, B).
// Output: /output/<id>/solution.txt (or $MAKEFUN_OUTPUT_DIR), moves separated by
//         single spaces plus a trailing newline.
//
// This program reads nothing but its input directory, writes nothing but its
// output directory, uses no network and never reads the clock.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// 3D geometry of the cube. Axes: x = right (R+), y = up (U+), z = front (F+).
// A facelet is (face, row, col) with rows/cols read as the face is seen from
// outside, U up for the side faces, F at the bottom of U's picture and at the
// top of D's (the net of the kit's subject definition).
// ---------------------------------------------------------------------------
export const FACES = 'URFDLB';
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// 3D point of facelet (face, row, col).
function faceletPoint(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1];      // U: top row is the B side
    case 1: return [1, 1 - row, 1 - col];      // R: left column is the F side
    case 2: return [col - 1, 1 - row, 1];      // F
    case 3: return [col - 1, -1, 1 - row];     // D: top row is the F side
    case 4: return [-1, 1 - row, col - 1];     // L: left column is the B side
    default: return [1 - col, 1 - row, -1];    // B: left column is the R side
  }
}

function pointKey(p) { return (p[0] + 1) * 9 + (p[1] + 1) * 3 + (p[2] + 1); }
function normalCode(n) {
  const axis = n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2;
  return axis * 2 + (n[axis] > 0 ? 1 : 0);
}

// facelet index (face*9 + row*3 + col) of the facelet at 3D point p with normal n.
const FACELET_BY_POINT_NORMAL = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const p = faceletPoint(f, r, c);
      FACELET_BY_POINT_NORMAL.set(pointKey(p) * 6 + normalCode(FACE_NORMAL[f]), f * 9 + r * 3 + c);
    }
  }
}
export function faceletAt(p, n) {
  return FACELET_BY_POINT_NORMAL.get(pointKey(p) * 6 + normalCode(n));
}

// Rotate a 3D integer vector by -90 degrees about unit axis n (right-hand rule):
// a quarter turn clockwise as seen from outside the face whose outward normal
// is n. cos(-90)=0, sin(-90)=-1, so v' = -(n x v) + n (n.v).
function rotMinus90(v, n) {
  const cx = n[1] * v[2] - n[2] * v[1];
  const cy = n[2] * v[0] - n[0] * v[2];
  const cz = n[0] * v[1] - n[1] * v[0];
  const d = n[0] * v[0] + n[1] * v[1] + n[2] * v[2];
  return [-cx + n[0] * d, -cy + n[1] * d, -cz + n[2] * d];
}

// ---------------------------------------------------------------------------
// Cubie positions. Corners (point, all coords +-1) and edges (one coord 0),
// in the standard order URF UFL ULB UBR DFR DLF DBL DRB /
// UR UF UL UB DR DF DL DB FR FL BL BR.
// ---------------------------------------------------------------------------
export const CORNER_POINTS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
export const EDGE_POINTS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];

// The three facelets of a corner, ordered [U/D facelet, then the other two in
// clockwise order as seen from outside the corner]. Clockwise is measured by
// the angle of each face normal in a right-handed basis (e1, e2) of the plane
// perpendicular to the corner point, with e1 x e2 = the corner point: angles
// increase counter-clockwise as seen from outside, so descending angle is
// clockwise. The list is then rotated so the U/D facelet comes first.
function cornerFacelets(p) {
  const e1 = [-p[2], 0, p[0]]; // perpendicular to p, unit length
  // e2 = p x e1, so e1 x e2 = p (right-handed)
  const e2 = [
    p[1] * e1[2] - p[2] * e1[1],
    p[2] * e1[0] - p[0] * e1[2],
    p[0] * e1[1] - p[1] * e1[0],
  ];
  const items = [];
  for (let a = 0; a < 3; a++) {
    const n = [0, 0, 0];
    n[a] = p[a];
    const ang = Math.atan2(n[0] * e2[0] + n[1] * e2[1] + n[2] * e2[2],
      n[0] * e1[0] + n[1] * e1[1] + n[2] * e1[2]);
    items.push({ idx: faceletAt(p, n), primary: a === 1, ang });
  }
  items.sort((x, y) => y.ang - x.ang); // clockwise
  while (!items[0].primary) items.push(items.shift());
  return items.map((it) => it.idx);
}

// The two facelets of an edge: [primary, secondary] where primary is the U/D
// facelet for U/D-layer edges and the F/B facelet for middle-layer edges.
function edgeFacelets(p) {
  const out = [];
  for (let a = 0; a < 3; a++) {
    if (p[a] === 0) continue;
    const n = [0, 0, 0];
    n[a] = p[a];
    out.push({ idx: faceletAt(p, n), axis: a });
  }
  // primary axis: y (U/D) first, else z (F/B)
  out.sort((x, y) => {
    const px = x.axis === 1 ? 0 : x.axis === 2 ? 1 : 2;
    const py = y.axis === 1 ? 0 : y.axis === 2 ? 1 : 2;
    return px - py;
  });
  return out.map((it) => it.idx);
}

export const CORNER_FACELET = CORNER_POINTS.map(cornerFacelets);
export const EDGE_FACELET = EDGE_POINTS.map(edgeFacelets);
// A cubie's colours, in its home position's facelet order (U/D colour first).
export const CORNER_COLOR = CORNER_FACELET.map((fl) => fl.map((i) => FACES[(i / 9) | 0]).join(''));
export const EDGE_COLOR = EDGE_FACELET.map((fl) => fl.map((i) => FACES[(i / 9) | 0]).join(''));

export const SOLVED_STRING = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// ---------------------------------------------------------------------------
// Cubie state: cp/co (8 corners), ep/eo (12 edges). A move table is the state
// a quarter turn leaves the solved cube in: applying move m to a state c is
//   cp'[to] = cp[m.cp[to]], co'[to] = (co[m.cp[to]] + m.co[to]) % 3
//   ep'[to] = ep[m.ep[to]], eo'[to] = (eo[m.ep[to]] + m.eo[to]) % 2
// ---------------------------------------------------------------------------
function applyFaceletPerm(perm, s) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = s[i];
  return out.join('');
}

function faceTurnPerm(face) {
  const n = FACE_NORMAL[face];
  const axis = n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2;
  const sign = n[axis];
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const f = (i / 9) | 0;
    const r = ((i / 3) | 0) % 3;
    const c = i % 3;
    const p = faceletPoint(f, r, c);
    if (p[axis] !== sign) { perm[i] = i; continue; } // not in the turning layer
    perm[i] = faceletAt(rotMinus90(p, n), rotMinus90(FACE_NORMAL[f], n));
  }
  return perm;
}

export function fromFacelets(s) {
  if (typeof s !== 'string' || s.length !== 54) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELET[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const t = s[fl[ori]] + s[fl[(ori + 1) % 3]] + s[fl[(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(t);
    if (j < 0) return null;
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELET[i];
    const a = s[fl[0]];
    const b = s[fl[1]];
    let j = EDGE_COLOR.indexOf(a + b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.indexOf(b + a);
      o = 1;
    }
    if (j < 0) return null;
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

export function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

export function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// The six quarter turns, derived from the geometry above: a turn's table is
// the cubie state it leaves the solved cube in.
export const BASIC = [];
for (let f = 0; f < 6; f++) {
  const moved = applyFaceletPerm(faceTurnPerm(f), SOLVED_STRING);
  const st = fromFacelets(moved);
  if (st === null) throw new Error('geometry derivation failed for face ' + FACES[f]);
  BASIC.push(st);
}

// The 18 moves: move m = face*3 + power (0 quarter, 1 half, 2 counter-quarter).
export const MOVE_CP = [];
export const MOVE_CO = [];
export const MOVE_EP = [];
export const MOVE_EO = [];
export function cloneState(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
function applyBasic(c, b) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    cp[to] = c.cp[b.cp[to]];
    co[to] = (c.co[b.cp[to]] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    ep[to] = c.ep[b.ep[to]];
    eo[to] = (c.eo[b.ep[to]] + b.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}
for (let m = 0; m < 18; m++) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1; // quarter=1, half=2, counter=3 applications
  let st = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
  for (let k = 0; k < times; k++) st = applyBasic(st, BASIC[face]);
  MOVE_CP.push(st.cp);
  MOVE_CO.push(st.co);
  MOVE_EP.push(st.ep);
  MOVE_EO.push(st.eo);
}

export function applyMove(c, m) { return applyBasic(c, { cp: MOVE_CP[m], co: MOVE_CO[m], ep: MOVE_EP[m], eo: MOVE_EO[m] }); }
export function applyMoves(c, moves) {
  let st = c;
  for (const m of moves) st = applyMove(st, m);
  return st;
}

export const MOVE_NAME = [];
for (let m = 0; m < 18; m++) MOVE_NAME.push(FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]);
export function moveName(m) { return MOVE_NAME[m]; }
export function movesToString(moves) { return moves.map((m) => MOVE_NAME[m]).join(' '); }

// Simplify a move list: merge/cancel neighbours on the same face.
export function simplifyMoves(moves) {
  const stack = []; // entries [face, power] with power 1..3 quarter turns clockwise
  for (const m of moves) {
    const face = (m / 3) | 0;
    const pow = (m % 3) + 1;
    const top = stack[stack.length - 1];
    if (top && top[0] === face) {
      const p = (top[1] + pow) % 4;
      stack.pop();
      if (p !== 0) stack.push([face, p]);
    } else {
      stack.push([face, pow]);
    }
  }
  return stack.map(([face, pow]) => face * 3 + (pow - 1));
}

// The inverse of a cubie state: the inverse permutation with negated
// orientations (edge orientation is its own negation mod 2). A solution for
// the inverse cube, inverted move by move, solves the original cube.
export function invertState(c) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[c.cp[i]] = i;
    co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[c.ep[i]] = i;
    eo[c.ep[i]] = c.eo[i];
  }
  return { cp, co, ep, eo };
}
export function invertMoves(moves) {
  return moves.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (2 - (m % 3)));
}

// ---------------------------------------------------------------------------
// Coordinates. Twist: corner orientation as a base-3 number (3^7 = 2187);
// flip: edge orientation as bits (2^11 = 2048); slice: the positions of the
// four UD-slice edges among the twelve edge slots, ranked combinadically
// (C(12,4) = 495); corner permutation and the permutation of the eight
// non-slice edges as Lehmer codes (8! = 40320 each); slice-edge permutation
// (4! = 24).
// ---------------------------------------------------------------------------
const C_BINOM = [];
for (let n = 0; n <= 12; n++) {
  C_BINOM.push([]);
  for (let k = 0; k <= 4; k++) {
    if (k === 0) C_BINOM[n][k] = 1;
    else if (k > n) C_BINOM[n][k] = 0;
    else C_BINOM[n][k] = C_BINOM[n - 1][k - 1] + C_BINOM[n - 1][k];
  }
}

export function twistOf(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
export function flipOf(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
export function sliceOf(ep) {
  // Positions of the four slice edges (values 8..11), ranked combinadically
  // counted from the back, so the solved state (slice edges at 8,9,10,11)
  // has index 0: for the positions p0<p1<p2<p3, index =
  // C(11-p3,1)+C(11-p2,2)+C(11-p1,3)+C(11-p0,4).
  let idx = 0;
  let k = 0;
  for (let i = 11; i >= 0; i--) {
    if (ep[i] >= 8) {
      idx += C_BINOM[11 - i][k + 1];
      k++;
    }
  }
  return idx;
}
export function sliceUnrank(idx) {
  // positions of the four slice edges for a slice index (inverse of sliceOf)
  const r = [];
  let rem = idx;
  for (let k = 4; k >= 1; k--) {
    let n = k - 1;
    while (C_BINOM[n + 1][k] <= rem) n++;
    r.unshift(n);
    rem -= C_BINOM[n][k];
  }
  return r.map((x) => 11 - x).reverse();
}
export function permIndex(p) {
  const n = p.length;
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx = idx * (n - i) + c;
  }
  return idx;
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
export function permUnrank(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  let rem = idx;
  for (let k = 0; k < n; k++) {
    const f = FACT[n - 1 - k];
    const c = (rem / f) | 0;
    rem -= c * f;
    p[k] = avail.splice(c, 1)[0];
  }
  return p;
}
export function cornerPermOf(cp) { return permIndex(cp); }
export function edgePerm8Of(ep) { return permIndex(ep.slice(0, 8)); }
export function slicePermOf(ep) { return permIndex([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]); }

// The ten moves of the phase-2 subgroup G1: U U2 U' D D2 D' R2 L2 F2 B2.
export const G1_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Coordinate move tables, computed from the cubie move tables above.
function buildCoordMoveTables() {
  const twistMove = new Uint16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = new Array(8);
    let rem = t;
    let sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = rem % 3; sum += co[i]; rem = (rem / 3) | 0; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const nc = new Array(8);
      for (let to = 0; to < 8; to++) nc[to] = (co[MOVE_CP[m][to]] + MOVE_CO[m][to]) % 3;
      twistMove[t * 18 + m] = twistOf(nc);
    }
  }
  const flipMove = new Uint16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const eo = new Array(12);
    let sum = 0;
    for (let i = 0; i < 11; i++) { eo[i] = (f >> i) & 1; sum += eo[i]; }
    eo[11] = sum % 2; // edge orientation sums to an even number over all 12 edges
    for (let m = 0; m < 18; m++) {
      const ne = new Array(12);
      for (let to = 0; to < 12; to++) ne[to] = (eo[MOVE_EP[m][to]] + MOVE_EO[m][to]) % 2;
      flipMove[f * 18 + m] = flipOf(ne);
    }
  }
  const sliceMove = new Uint16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const pos = sliceUnrank(s);
    const inSlice = new Array(12).fill(false);
    for (const p of pos) inSlice[p] = true;
    const ep = new Array(12);
    let a = 0;
    let b = 8;
    for (let i = 0; i < 12; i++) ep[i] = inSlice[i] ? b++ : a++;
    for (let m = 0; m < 18; m++) {
      const ne = new Array(12);
      for (let to = 0; to < 12; to++) ne[to] = ep[MOVE_EP[m][to]];
      sliceMove[s * 18 + m] = sliceOf(ne);
    }
  }
  const cornerPermMove = new Uint16Array(40320 * 10);
  const edgePermMove = new Uint16Array(40320 * 10);
  for (let p = 0; p < 40320; p++) {
    const cp = permUnrank(p, 8);
    for (let g = 0; g < 10; g++) {
      const m = G1_MOVES[g];
      const nc = new Array(8);
      for (let to = 0; to < 8; to++) nc[to] = cp[MOVE_CP[m][to]];
      cornerPermMove[p * 10 + g] = permIndex(nc);
    }
  }
  for (let p = 0; p < 40320; p++) {
    const ep = permUnrank(p, 8);
    for (let g = 0; g < 10; g++) {
      const m = G1_MOVES[g];
      const ne = new Array(8);
      for (let to = 0; to < 8; to++) ne[to] = ep[MOVE_EP[m][to]];
      edgePermMove[p * 10 + g] = permIndex(ne);
    }
  }
  const slicePermMove = new Uint8Array(24 * 10);
  for (let s = 0; s < 24; s++) {
    const sp = permUnrank(s, 4).map((v) => v + 8);
    for (let g = 0; g < 10; g++) {
      const m = G1_MOVES[g];
      const ne = new Array(4);
      for (let to = 0; to < 4; to++) ne[to] = sp[MOVE_EP[m][8 + to] - 8] - 8;
      slicePermMove[s * 10 + g] = permIndex(ne);
    }
  }
  return { twistMove, flipMove, sliceMove, cornerPermMove, edgePermMove, slicePermMove };
}

// Pruning table over a product of two coordinates, by BFS from (0,0).
// dist[a*nB+b] = fewest moves to reach (a,b); -1 where unreachable.
function bfsProduct(nA, nB, nMoves, moveA, moveB) {
  const size = nA * nB;
  const dist = new Int8Array(size).fill(-1);
  const q = new Int32Array(size);
  let head = 0;
  let tail = 0;
  dist[0] = 0;
  q[tail++] = 0;
  while (head < tail) {
    const idx = q[head++];
    const a = (idx / nB) | 0;
    const b = idx % nB;
    const d = dist[idx] + 1;
    const baseA = a * nMoves;
    const baseB = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ni = moveA[baseA + m] * nB + moveB[baseB + m];
      if (dist[ni] === -1) {
        dist[ni] = d;
        q[tail++] = ni;
      }
    }
  }
  return dist;
}

export function buildTables() {
  const mt = buildCoordMoveTables();
  const twistSlicePrun = bfsProduct(2187, 495, 18, mt.twistMove, mt.sliceMove);
  const flipSlicePrun = bfsProduct(2048, 495, 18, mt.flipMove, mt.sliceMove);
  const cornerSlicePrun = bfsProduct(40320, 24, 10, mt.cornerPermMove, mt.slicePermMove);
  const edgeSlicePrun = bfsProduct(40320, 24, 10, mt.edgePermMove, mt.slicePermMove);
  const twistFlipPrun = bfsProduct(2187, 2048, 18, mt.twistMove, mt.flipMove);
  return { ...mt, twistSlicePrun, flipSlicePrun, cornerSlicePrun, edgeSlicePrun, twistFlipPrun };
}

// ---------------------------------------------------------------------------
// Whole-cube rotations: the 24 orientation-preserving signed permutation
// matrices (det +1). A rotation gives a permutation of the 54 facelets and a
// permutation of the six faces. Solving the rotated cube and mapping each
// solution move's face back through the inverse face permutation solves the
// original cube.
// ---------------------------------------------------------------------------
function allRotations() {
  const perms = [
    [0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0],
  ];
  const out = [];
  for (const sig of perms) {
    // parity of the permutation
    let inv = 0;
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) if (sig[i] > sig[j]) inv++;
    const parity = inv % 2 === 0 ? 1 : -1;
    for (let mask = 0; mask < 8; mask++) {
      const s = [0, 1, 2].map((i) => ((mask >> i) & 1) ? -1 : 1);
      if (parity * s[0] * s[1] * s[2] !== 1) continue; // det must be +1
      // (M.v)[sig[i]] = s[i] * v[i]
      const applyMat = (v) => {
        const w = [0, 0, 0];
        for (let i = 0; i < 3; i++) w[sig[i]] = s[i] * v[i];
        return w;
      };
      const perm = new Array(54);
      for (let i = 0; i < 54; i++) {
        const f = (i / 9) | 0;
        const r = ((i / 3) | 0) % 3;
        const c = i % 3;
        perm[i] = faceletAt(applyMat(faceletPoint(f, r, c)), applyMat(FACE_NORMAL[f]));
      }
      const faceMap = new Array(6);
      for (let f = 0; f < 6; f++) {
        const nn = applyMat(FACE_NORMAL[f]);
        faceMap[f] = FACE_NORMAL.findIndex((x) => x[0] === nn[0] && x[1] === nn[1] && x[2] === nn[2]);
      }
      const invFaceMap = new Array(6);
      for (let f = 0; f < 6; f++) invFaceMap[faceMap[f]] = f;
      out.push({ perm, faceMap, invFaceMap });
    }
  }
  // identity first (it is generated first), then the rest in generation order
  return out;
}
export const ROTATIONS = allRotations();

export function rotateString(s, rot) {
  // A whole-cube rotation moves every sticker to a new position AND renames
  // its colour by the face permutation (the centre that used to be U is now,
  // say, F, so the sticker's U-colour is now called F). Both are needed for
  // the rotated string to keep matching centres, i.e. to stay a valid cube.
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.perm[i]] = FACES[rot.faceMap[FACES.indexOf(s[i])]];
  return out.join('');
}


// ---------------------------------------------------------------------------
// Search. Budgets are node counts, never wall time, so the run is fully
// deterministic: the same input always produces the same output bytes.
// ---------------------------------------------------------------------------
const BUDGET_EXCEEDED = { tag: 'budget-exceeded' };
const P2_BUDGET = { tag: 'phase2-budget' };

// Tunables (node budgets). Measure and tune against the practice set.
const NODE_BUDGET_PER_CUBE = 50000000; // total search nodes allowed per cube
const MAX_PHASE1_DEPTH = 14;           // deepest phase-1 sweep
const PHASE1_SOLUTIONS_CAP = 1000;     // phase-1 solutions collected per depth
const PHASE1_ENUM_NODE_CAP = 5000000;  // enumeration nodes allowed per depth
const PHASE2_NODE_CAP = 30000;         // nodes allowed per phase-2 call

export class Solver {
  constructor(tables, nodeBudget) {
    this.twistMove = tables.twistMove;
    this.flipMove = tables.flipMove;
    this.sliceMove = tables.sliceMove;
    this.cornerPermMove = tables.cornerPermMove;
    this.edgePermMove = tables.edgePermMove;
    this.slicePermMove = tables.slicePermMove;
    this.twistSlicePrun = tables.twistSlicePrun;
    this.flipSlicePrun = tables.flipSlicePrun;
    this.cornerSlicePrun = tables.cornerSlicePrun;
    this.edgeSlicePrun = tables.edgeSlicePrun;
    this.twistFlipPrun = tables.twistFlipPrun;
    this.budget = nodeBudget;
    this.nodes = 0;
    this.stats = { cubes: 0, nodesUsed: 0, orientationsTried: 0, bestLens: [] };
    // per-depth scratch for phase-2 move ordering (depth <= 24, 10 moves)
    this.candG = new Int8Array(24 * 10);
    this.candH = new Int8Array(24 * 10);
    this.candCp = new Int32Array(24 * 10);
    this.candEp = new Int32Array(24 * 10);
    this.candSp = new Int8Array(24 * 10);
  }

  // Phase-1 DFS: enumerate sequences of exactly `limit` moves reaching G1.
  // Calls this.onP1(seq, limit) for each solution found.
  dfs1(t, f, s, depth, prevFace, limit) {
    this.nodes++;
    if (this.nodes > this.budget) throw BUDGET_EXCEEDED;
    if (depth === limit) {
      if (t === 0 && f === 0 && s === 0) this.onP1(depth);
      return;
    }
    const h = Math.max(this.twistSlicePrun[t * 495 + s], this.flipSlicePrun[f * 495 + s], this.twistFlipPrun[t * 2048 + f]);
    if (depth + h > limit) return;
    const tm = this.twistMove;
    const fm = this.flipMove;
    const sm = this.sliceMove;
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0;
      if (face === prevFace) continue;
      if (face === ((prevFace + 3) % 6) && face < prevFace) continue; // one order of opposite faces
      this.seq1[depth] = m;
      this.dfs1(tm[t * 18 + m], fm[f * 18 + m], sm[s * 18 + m], depth + 1, face, limit);
      if (this.stopEnum) return;
    }
  }

  // Phase-2 IDA*: shortest G1 solution of length <= maxLen, or -1.
  // Result moves land in this.seq2, length returned.
  phase2(cp0, ep0, sp0, maxLen) {
    const h0 = Math.max(this.cornerSlicePrun[cp0 * 24 + sp0], this.edgeSlicePrun[ep0 * 24 + sp0]);
    for (let limit = h0; limit <= maxLen; limit++) {
      this.p2Deadline = this.nodes + PHASE2_NODE_CAP;
      if (this.dfs2(cp0, ep0, sp0, 0, -1, limit)) return this.seq2Len;
    }
    return -1;
  }

  dfs2(cp, ep, sp, depth, prevFace, limit) {
    this.nodes++;
    if (this.nodes > this.budget) throw BUDGET_EXCEEDED;
    if (this.nodes > this.p2Deadline) throw P2_BUDGET;
    if (cp === 0 && ep === 0 && sp === 0) {
      this.seq2Len = depth;
      return true;
    }
    if (depth === limit) return false;
    const h = Math.max(this.cornerSlicePrun[cp * 24 + sp], this.edgeSlicePrun[ep * 24 + sp]);
    if (depth + h > limit) return false;
    // Order the moves by their successor heuristic (lowest first): the search
    // then follows the most promising branches first, which prunes the tree
    // far more effectively. Candidates are kept in per-depth scratch arrays
    // (recursion-safe), sorted by (heuristic, move index) for determinism.
    const cm = this.cornerPermMove;
    const em = this.edgePermMove;
    const sm = this.slicePermMove;
    const base = depth * 10;
    let n = 0;
    for (let g = 0; g < 10; g++) {
      const m = G1_MOVES[g];
      const face = (m / 3) | 0;
      if (face === prevFace) continue;
      if (face === ((prevFace + 3) % 6) && face < prevFace) continue;
      const ncp = cm[cp * 10 + g];
      const nep = em[ep * 10 + g];
      const nsp = sm[sp * 10 + g];
      const nh = Math.max(this.cornerSlicePrun[ncp * 24 + nsp], this.edgeSlicePrun[nep * 24 + nsp]);
      if (depth + 1 + nh > limit) continue; // cannot reach the goal in time
      this.candG[base + n] = g;
      this.candH[base + n] = nh;
      this.candCp[base + n] = ncp;
      this.candEp[base + n] = nep;
      this.candSp[base + n] = nsp;
      n++;
    }
    // insertion sort by (nh, g)
    for (let i = 1; i < n; i++) {
      const g = this.candG[base + i];
      const hh = this.candH[base + i];
      const ccp = this.candCp[base + i];
      const eep = this.candEp[base + i];
      const ssp = this.candSp[base + i];
      let j = i - 1;
      while (j >= 0 && (this.candH[base + j] > hh || (this.candH[base + j] === hh && this.candG[base + j] > g))) {
        this.candG[base + j + 1] = this.candG[base + j];
        this.candH[base + j + 1] = this.candH[base + j];
        this.candCp[base + j + 1] = this.candCp[base + j];
        this.candEp[base + j + 1] = this.candEp[base + j];
        this.candSp[base + j + 1] = this.candSp[base + j];
        j--;
      }
      this.candG[base + j + 1] = g;
      this.candH[base + j + 1] = hh;
      this.candCp[base + j + 1] = ccp;
      this.candEp[base + j + 1] = eep;
      this.candSp[base + j + 1] = ssp;
    }
    for (let i = 0; i < n; i++) {
      const g = this.candG[base + i];
      const m = G1_MOVES[g];
      this.seq2[depth] = m;
      if (this.dfs2(this.candCp[base + i], this.candEp[base + i], this.candSp[base + i], depth + 1, (m / 3) | 0, limit)) return true;
    }
    return false;
  }

  // Solve one cube (cubie state, original orientation). Returns the move list
  // in the original frame, or null when the node budget ran out before any
  // solution was found.
  solveCube(cube) {
    this.nodes = 0;
    this.best = 23; // any real solution (<= 22) improves on this
    this.bestSeq = null;
    this.bestInv = false;
    this.seq1 = new Int8Array(24);
    this.seq2 = new Int8Array(24);
    this.seq2Len = -1;
    // Rank the 24 orientations of the cube AND the 24 of its inverse by
    // their phase-1 lower bound (cheapest first). The inverse orientations
    // (NISS) find solutions the direct ones miss; a solution for the inverse
    // cube, inverted move by move, solves the original.
    const bases = [toFacelets(cube), toFacelets(invertState(cube))];
    const orientations = [];
    for (let inv = 0; inv < 2; inv++) {
      for (let r = 0; r < ROTATIONS.length; r++) {
        const rot = ROTATIONS[r];
        const rs = rotateString(bases[inv], rot);
        const rc = fromFacelets(rs);
        const t = twistOf(rc.co);
        const f = flipOf(rc.eo);
        const s = sliceOf(rc.ep);
        const h1 = Math.max(this.twistSlicePrun[t * 495 + s], this.flipSlicePrun[f * 495 + s], this.twistFlipPrun[t * 2048 + f]);
        orientations.push({ r, rc, h1, inv: inv === 1 });
      }
    }
    orientations.sort((a, b) => (a.h1 - b.h1) || ((a.inv ? 1 : 0) - (b.inv ? 1 : 0)) || (a.r - b.r));
    // Search in rounds by phase-1 depth offset: every orientation gets its
    // shallow depths first, before any orientation goes deep. This spreads
    // the node budget evenly instead of letting the first orientations spend
    // it all on deep, expensive enumerations.
    try {
      for (let k = 0; ; k++) {
        let anyWork = false;
        for (const o of orientations) {
          if (this.nodes >= this.budget) break;
          const d1 = o.h1 + k;
          if (d1 >= this.best || d1 > MAX_PHASE1_DEPTH) continue;
          anyWork = true;
          this.stats.orientationsTried++;
          this.solveOrientationAt(o, d1);
          if (this.best <= 14) break; // near par; save the remaining budget
        }
        if (!anyWork || this.nodes >= this.budget || this.best <= 14) break;
      }
    } catch (e) {
      if (e !== BUDGET_EXCEEDED) throw e;
    }
    this.stats.cubes++;
    this.stats.nodesUsed += this.nodes;
    if (this.bestSeq === null) return null;
    this.stats.bestLens.push(this.best);
    let mapped = this.bestSeq.map((m) => {
      const rot = ROTATIONS[this.bestRot];
      return rot.invFaceMap[(m / 3) | 0] * 3 + (m % 3);
    });
    if (this.bestInv) mapped = invertMoves(mapped);
    const simple = simplifyMoves(mapped);
    // Verify by replay on the original cube before trusting it.
    if (!isSolved(applyMoves(cube, simple))) return null;
    return simple;
  }

  // One phase-1 depth level of one orientation: enumerate the phase-1
  // solutions of length d1, collect them with their phase-2 lower bound,
  // then try phase 2 on the most promising states first.
  solveOrientationAt(o, d1) {
    const cube = o.rc;
    this.currentRot = o.r;
    this.currentInv = o.inv;
    const t0 = twistOf(cube.co);
    const f0 = flipOf(cube.eo);
    const s0 = sliceOf(cube.ep);
    // 1) Enumerate phase-1 solutions of length d1 and collect them with
    //    their phase-2 lower bound. Duplicate G1 states (different sequences,
    //    same state) are searched only once.
    this.collected = [];
    this.seenG1 = new Set();
    this.stopEnum = false;
    this.d1 = d1;
    this.cube = cube;
    this.enumStart = this.nodes;
    this.dfs1(t0, f0, s0, 0, -1, d1);
    if (this.collected.length === 0) return;
    // 2) Try phase 2 on the most promising states first.
    this.collected.sort((a, b) => (a.h2 - b.h2) || (a.seq < b.seq ? -1 : a.seq > b.seq ? 1 : 0));
    for (const cand of this.collected) {
      if (this.nodes >= this.budget) return;
      if (d1 + cand.h2 >= this.best) break; // sorted by h2: nothing later can improve
      const maxLen2 = this.best - 1 - d1;
      try {
        const d2 = this.phase2(cand.cp, cand.ep, cand.sp, maxLen2);
        if (d2 >= 0 && d1 + d2 < this.best) {
          this.best = d1 + d2;
          this.bestSeq = cand.seq.concat(Array.from(this.seq2.slice(0, d2)));
          this.bestRot = this.currentRot;
          this.bestInv = this.currentInv;
          if (this.best <= 14) return; // near par; save the remaining budget
        }
      } catch (e) {
        if (e !== P2_BUDGET) throw e;
        // this state was too expensive for phase 2; try the next one
      }
    }
  }

  // Called by dfs1 for every phase-1 solution of length this.d1: collect it
  // with its phase-2 coordinates and lower bound (no phase-2 search here).
  onP1() {
    if (this.collected.length >= PHASE1_SOLUTIONS_CAP) {
      this.stopEnum = true;
      return;
    }
    if (this.nodes - this.enumStart > PHASE1_ENUM_NODE_CAP) {
      this.stopEnum = true;
      return;
    }
    const d1 = this.d1;
    const seq = Array.from(this.seq1.slice(0, d1));
    const g1 = applyMoves(this.cube, seq);
    const cp = cornerPermOf(g1.cp);
    const ep = edgePerm8Of(g1.ep);
    const sp = slicePermOf(g1.ep);
    const key = (cp * 40320 + ep) * 24 + sp;
    if (this.seenG1.has(key)) return;
    this.seenG1.add(key);
    const h2 = Math.max(this.cornerSlicePrun[cp * 24 + sp], this.edgeSlicePrun[ep * 24 + sp]);
    this.collected.push({ seq, cp, ep, sp, h2 });
  }
}

// ---------------------------------------------------------------------------
// Driver: read every instance, solve it, write its solution.
// ---------------------------------------------------------------------------
function main() {
  const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const tables = buildTables();
  const solver = new Solver(tables, NODE_BUDGET_PER_CUBE);
  for (const id of readdirSync(inputDir).sort()) {
    let text = '';
    try {
      text = readFileSync(join(inputDir, id, 'cube.txt'), 'utf8').trim();
    } catch {
      text = '';
    }
    let moves = [];
    const cube = fromFacelets(text);
    if (cube !== null) {
      const found = solver.solveCube(cube);
      if (found !== null) moves = found;
    }
    mkdirSync(join(outputDir, id), { recursive: true });
    writeFileSync(join(outputDir, id, 'solution.txt'), moves.length > 0 ? movesToString(moves) + '\n' : '\n');
  }
}

import { fileURLToPath } from 'node:url';
if (process.argv[1] && fileURLToPath(import.meta.url) === process.argv[1]) main();
