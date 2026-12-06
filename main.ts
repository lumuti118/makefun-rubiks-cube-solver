// Rubik's Cube solver — two-phase (Kociemba) with iterative deepening and
// multi-orientation search.
//
// Approach
// --------
// The cube is held in cubie form (corner/edge permutation + orientation).
// Phase 1 drives the cube into the subgroup <U, D, R2, F2, L2, B2> (all
// corners/edges oriented, slice edges in the slice), guided by two pruning
// tables (slice+flip, slice+twist). Phase 2 then solves inside the subgroup
// with the ten moves U, U2, U', R2, F2, D, D2, D', L2, B2, guided by two
// more pruning tables (slice+URtoDF+parity, slice+URFtoDLF+parity).
//
// Short solutions are found by scanning phase-1 depths: for each depth d1
// (9..12) every phase-1 sequence is enumerated, and at every subgroup state
// reached the exact phase-2 distance is computed for the most promising
// states first (sorted by the pruning-table lower bound). The best total
// found is kept and tightens the bound for the rest of the search.
//
// The same scan is repeated for the other two choices of phase-1 axis
// (which opposite face pair plays the role of U/D), worst cubes first,
// because a different axis often yields a shorter split.
//
// Determinism: every budget is a node count, never a clock reading. No
// Date, no Math.random, no environment-dependent order. Two runs write
// byte-identical files.
//
// Budgets (node counts): 400,000,000 search nodes for the whole set,
// 500,000 nodes per phase-2 attempt. Table build is a one-off (~1.5 s).

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';

// ---------------------------------------------------------------------------
// Cubie model
//
// Corners: 0 URF, 1 UFL, 2 ULB, 3 UBR, 4 DFR, 5 DLF, 6 DBL, 7 DRB.
// Edges:   0 UR, 1 UF, 2 UL, 3 UB, 4 DR, 5 DF, 6 DL, 7 DB,
//          8 FR, 9 FL, 10 BL, 11 BR.
// A face turn m is {cp, co, ep, eo}. Applying it: the cubie now at position
// `to` is the one the turn brings from `m.cp[to]` / `m.ep[to]`, with its
// orientation shifted by `m.co[to]` / `m.eo[to]` (mod 3 / mod 2).
// Move numbers are face*3 + power (0 quarter, 1 half, 2 counter-quarter).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

class Cube {
  cp: number[];
  co: number[];
  ep: number[];
  eo: number[];
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  /** This cube times the face turn `m` (BASIC entry, corners and edges). */
  mul(m: { cp: number[]; co: number[]; ep: number[]; eo: number[] }): this {
    const cp = new Array(8);
    const co = new Array(8);
    const ep = new Array(12);
    const eo = new Array(12);
    for (let i = 0; i < 8; i++) {
      cp[i] = this.cp[m.cp[i]];
      co[i] = (this.co[m.cp[i]] + m.co[i]) % 3;
    }
    for (let i = 0; i < 12; i++) {
      ep[i] = this.ep[m.ep[i]];
      eo[i] = (this.eo[m.ep[i]] + m.eo[i]) % 2;
    }
    this.cp = cp;
    this.co = co;
    this.ep = ep;
    this.eo = eo;
    return this;
  }
  /** Applies move number `m` (face*3 + power). */
  turn(m: number): this {
    const f = BASIC[(m / 3) | 0];
    for (let k = 0; k <= m % 3; k++) this.mul(f);
    return this;
  }
  apply(moves: number[]): this {
    for (const m of moves) this.turn(m);
    return this;
  }
  isSolved(): boolean {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
}

// Facelet string layout (Kociemba order, faces U, R, F, D, L, B, nine
// facelets each, row by row as the face is seen from outside with U up).
const fl = (f: string, n: number): number => 9 * FACES.indexOf(f) + n - 1;
const CORNER_FACELET = [
  [fl('U', 9), fl('R', 1), fl('F', 3)], [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)], [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)], [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)], [fl('D', 9), fl('R', 9), fl('B', 7)],
];
const EDGE_FACELET = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)], [fl('U', 2), fl('B', 2)],
  [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)], [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)],
  [fl('F', 6), fl('R', 4)], [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function toFacelets(c: Cube): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

/** The cube a facelet string names, or null when it names none a cube can be in. */
function fromFacelets(s: string): Cube | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = new Cube();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const j = CORNER_COLOR.findIndex(
      (cc) =>
        cc[0] === s[CORNER_FACELET[i][ori]] &&
        cc[1] === s[CORNER_FACELET[i][(ori + 1) % 3]] &&
        cc[2] === s[CORNER_FACELET[i][(ori + 2) % 3]],
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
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
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------------------
// Coordinates
//
// twist (0..2186): corner orientations of corners 0..6, base 3.
// flip (0..2047): edge orientations of edges 0..10, base 2.
// FRtoBR (0..11879): where the four slice edges (FR, FL, BL, BR) sit and in
//   which order; slice = FRtoBR / 24 (0..494) says which positions they
//   occupy, FRtoBR % 24 (0..23) their order inside the slice.
// URFtoDLF (0..20159): permutation index of corners 0..5.
// URtoDF (0..20159): permutation index of edges 0..5.
// URtoUL (0..1319), UBtoDF (0..1319): permutation indices of edges 0..2 and
//   3..5; merged, they give URtoDF (see the merge table below).
const Cnk = (n: number, k: number): number => {
  if (n < k) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) {
    s *= i;
    s /= j;
  }
  return s;
};
const factorial = (n: number): number => {
  let r = 1;
  for (let i = 2; i <= n; i++) r *= i;
  return r;
};
const rotateLeft = (a: number[], l: number, r: number): void => {
  const t = a[l];
  for (let i = l; i < r; i++) a[i] = a[i + 1];
  a[r] = t;
};
const rotateRight = (a: number[], l: number, r: number): void => {
  const t = a[r];
  for (let i = r; i > l; i--) a[i] = a[i - 1];
  a[l] = t;
};

/**
 * The permutation index of the cubies `start..end` (corners when
 * `corners`, else edges) among all positions: a combination part (which
 * positions they occupy) times a permutation part (in which order).
 * `fromEnd` reads the positions from the end instead (used for FRtoBR).
 */
function permutationIndex(corners: boolean, start: number, end: number, fromEnd = false) {
  const nOur = end - start;
  const maxB = factorial(nOur + 1);
  const maxAll = corners ? 7 : 11;
  const name = corners ? 'cp' : 'ep';
  const our = new Array(nOur + 1).fill(0);
  return {
    set(cube: Cube, index: number): Cube {
      for (let i = 0; i <= nOur; i++) our[i] = i + start;
      let b = index % maxB;
      let a = (index / maxB) | 0;
      const perm = (cube as unknown as Record<string, number[]>)[name];
      for (let i = 0; i <= maxAll; i++) perm[i] = -1;
      for (let j = 1; j <= nOur; j++) {
        let k = b % (j + 1);
        b = (b / (j + 1)) | 0;
        while (k > 0) {
          rotateRight(our, 0, j);
          k--;
        }
      }
      let x = nOur;
      if (fromEnd) {
        for (let j = 0; j <= maxAll; j++) {
          const c = Cnk(maxAll - j, x + 1);
          if (a - c >= 0) {
            perm[j] = our[nOur - x];
            a -= c;
            x--;
          }
        }
      } else {
        for (let j = maxAll; j >= 0; j--) {
          const c = Cnk(j, x + 1);
          if (a - c >= 0) {
            perm[j] = our[x];
            a -= c;
            x--;
          }
        }
      }
      return cube;
    },
    get(cube: Cube): number {
      const perm = (cube as unknown as Record<string, number[]>)[name];
      for (let i = 0; i <= nOur; i++) our[i] = -1;
      let a = 0;
      let b = 0;
      let x = 0;
      if (fromEnd) {
        for (let j = maxAll; j >= 0; j--) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(maxAll - j, x + 1);
            our[nOur - x] = perm[j];
            x++;
          }
        }
      } else {
        for (let j = 0; j <= maxAll; j++) {
          if (start <= perm[j] && perm[j] <= end) {
            a += Cnk(j, x + 1);
            our[x] = perm[j];
            x++;
          }
        }
      }
      for (let j = nOur; j >= 0; j--) {
        let k = 0;
        while (our[j] !== start + j) {
          rotateLeft(our, 0, j);
          k++;
        }
        b = (j + 1) * b + k;
      }
      return a * maxB + b;
    },
  };
}

const COORD = {
  twist: {
    set(c: Cube, v: number): Cube {
      let p = 0;
      for (let i = 6; i >= 0; i--) {
        const o = v % 3;
        v = (v / 3) | 0;
        c.co[i] = o;
        p += o;
      }
      c.co[7] = (3 - (p % 3)) % 3;
      return c;
    },
    get(c: Cube): number {
      let v = 0;
      for (let i = 0; i <= 6; i++) v = 3 * v + c.co[i];
      return v;
    },
  },
  flip: {
    set(c: Cube, v: number): Cube {
      let p = 0;
      for (let i = 10; i >= 0; i--) {
        const o = v % 2;
        v = (v / 2) | 0;
        c.eo[i] = o;
        p += o;
      }
      c.eo[11] = (2 - (p % 2)) % 2;
      return c;
    },
    get(c: Cube): number {
      let v = 0;
      for (let i = 0; i <= 10; i++) v = 2 * v + c.eo[i];
      return v;
    },
  },
  URFtoDLF: permutationIndex(true, 0, 5),
  URtoUL: permutationIndex(false, 0, 2),
  UBtoDF: permutationIndex(false, 3, 5),
  URtoDF: permutationIndex(false, 0, 5),
  FRtoBR: permutationIndex(false, 8, 11, true),
};

const cornerParity = (c: Cube): number => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------------------
// Tables
//
// Move tables: for each coordinate value and each of the 18 moves, the
// coordinate after the move. Built by setting a cube to the coordinate,
// turning, and reading the coordinate back.
// Pruning tables: breadth-first distances to the solved coordinate, used
// as admissible lower bounds by the search:
//   sliceFlip / sliceTwist: (slice, flip/twist) -> moves to the subgroup.
//   sliceURtoDFParity / sliceURFtoDLFParity: (URtoDF/URFtoDLF, slice order,
//     corner parity) -> phase-2 moves to solved.
// The merge table turns (URtoUL, UBtoDF) into URtoDF.
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRtoBR = 11880;
const N_SLICE1 = 495;
const N_SLICE2 = 24;
const N_URFtoDLF = 20160;
const N_URtoDF = 20160;
const N_URtoUL = 1320;
const N_UBtoDF = 1320;
const N_PARITY = 2;

// How a quarter/half/counter turn of each face flips the corner parity:
// PARITY_MOVE[parity][move] is the parity after the move.
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Moves allowed after a move of face `last` (6 = none): never the same
// face twice running, and opposite faces only in the order U before D,
// R before L, F before B — that kills the duplicate sequences.
const NEXT1: number[][] = Array.from({ length: 7 }, (_, last) => {
  const out: number[] = [];
  for (let face = 0; face < 6; face++)
    if (last === 6 || (face !== last && face !== last - 3))
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
  return out;
});
const NEXT2: number[][] = Array.from({ length: 7 }, (_, last) =>
  MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)),
);

type Tables = {
  twist: Int32Array;
  flip: Int32Array;
  FRtoBR: Int32Array;
  URFtoDLF: Int32Array;
  URtoDF: Int32Array;
  URtoUL: Int32Array;
  UBtoDF: Int32Array;
  merge: Int32Array;
  sliceTwist: Uint8Array;
  sliceFlip: Uint8Array;
  sliceURFtoDLFParity: Uint8Array;
  sliceURtoDFParity: Uint8Array;
};
const T = {} as Tables;

function moveTable(corners: boolean, coord: 'twist' | 'flip' | 'FRtoBR' | 'URFtoDLF' | 'URtoDF' | 'URtoUL' | 'UBtoDF', size: number): Int32Array {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  for (let i = 0; i < size; i++) {
    COORD[coord].set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        if (corners) {
          cube.mul(BASIC[j]);
        } else {
          const ep = new Array(12);
          const eo = new Array(12);
          for (let t = 0; t < 12; t++) {
            ep[t] = cube.ep[BASIC[j].ep[t]];
            eo[t] = (cube.eo[BASIC[j].ep[t]] + BASIC[j].eo[t]) % 2;
          }
          cube.ep = ep;
          cube.eo = eo;
        }
        table[i * 18 + j * 3 + k] = COORD[coord].get(cube);
      }
      if (corners) {
        cube.mul(BASIC[j]);
      } else {
        const ep = new Array(12);
        const eo = new Array(12);
        for (let t = 0; t < 12; t++) {
          ep[t] = cube.ep[BASIC[j].ep[t]];
          eo[t] = (cube.eo[BASIC[j].ep[t]] + BASIC[j].eo[t]) % 2;
        }
        cube.ep = ep;
        cube.eo = eo;
      }
    }
  }
  return table;
}

function pruningTable(size: number, moves: number[], next: (i: number, m: number) => number): Uint8Array {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  let done = 1;
  for (let depth = 0; done < size; depth++) {
    for (let i = 0; i < size; i++) {
      if (table[i] !== depth) continue;
      for (const m of moves) {
        const j = next(i, m);
        if (table[j] === 255) {
          table[j] = depth + 1;
          done++;
        }
      }
    }
  }
  return table;
}

/** Builds every table once. */
function initTables(): void {
  T.twist = moveTable(true, 'twist', N_TWIST);
  T.flip = moveTable(false, 'flip', N_FLIP);
  T.FRtoBR = moveTable(false, 'FRtoBR', N_FRtoBR);
  T.URFtoDLF = moveTable(true, 'URFtoDLF', N_URFtoDLF);
  T.URtoDF = moveTable(false, 'URtoDF', N_URtoDF);
  T.URtoUL = moveTable(false, 'URtoUL', N_URtoUL);
  T.UBtoDF = moveTable(false, 'UBtoDF', N_UBtoDF);
  T.merge = new Int32Array(336 * 336);
  const a = new Cube();
  const b = new Cube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      COORD.URtoUL.set(a, x);
      COORD.UBtoDF.set(b, y);
      let v = 0;
      for (let i = 0; i < 8; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) {
            v = -1;
            break;
          }
          b.ep[i] = a.ep[i];
        }
      }
      T.merge[x * 336 + y] = v === -1 ? -1 : COORD.URtoDF.get(b);
    }
  }
  const all = Array.from({ length: 18 }, (_, m) => m);
  T.sliceTwist = pruningTable(N_SLICE1 * N_TWIST, all, (i, m) => {
    const slice = i % N_SLICE1;
    const twist = (i / N_SLICE1) | 0;
    return T.twist[twist * 18 + m] * N_SLICE1 + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  });
  T.sliceFlip = pruningTable(N_SLICE1 * N_FLIP, all, (i, m) => {
    const slice = i % N_SLICE1;
    const flip = (i / N_SLICE1) | 0;
    return T.flip[flip * 18 + m] * N_SLICE1 + ((T.FRtoBR[slice * 24 * 18 + m] / 24) | 0);
  });
  T.sliceURFtoDLFParity = pruningTable(N_SLICE2 * N_URFtoDLF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.URFtoDLF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURtoDFParity = pruningTable(N_SLICE2 * N_URtoDF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.URtoDF[c * 18 + m] * N_SLICE2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
}

// Lower bounds used by the search.
const dist1 = (flip: number, twist: number, slice: number): number =>
  Math.max(T.sliceFlip[N_SLICE1 * flip + slice], T.sliceTwist[N_SLICE1 * twist + slice]);
const dist2 = (urtodf: number, urftodlf: number, frtobr: number, parity: number): number =>
  Math.max(
    T.sliceURtoDFParity[(N_SLICE2 * urtodf + frtobr) * 2 + parity],
    T.sliceURFtoDLFParity[(N_SLICE2 * urftodlf + frtobr) * 2 + parity],
  );

// ---------------------------------------------------------------------------
// Whole-cube orientations
//
// The two-phase search treats one opposite face pair as U/D. The other two
// choices are reached by relabelling the cube: rotate the whole cube (a
// 3D rotation of the facelets) and rename the colours so the centres read
// U, R, F, D, L, B again. A solution found for the relabelled cube maps
// back face by face (same powers — a rotation preserves turn direction).
//
// The facelet geometry below is derived from the net in the header comment:
// each facelet's 3D position and outward normal, from which the rotation's
// facelet permutation and the old-colour -> new-colour map follow.
function faceletGeom(face: number, r: number, c: number): { p: number[]; n: number[] } {
  switch (face) {
    case 0: return { p: [c - 1, 1, r - 1], n: [0, 1, 0] }; // U
    case 1: return { p: [1, 1 - r, 1 - c], n: [1, 0, 0] }; // R
    case 2: return { p: [c - 1, 1 - r, 1], n: [0, 0, 1] }; // F
    case 3: return { p: [c - 1, -1, 1 - r], n: [0, -1, 0] }; // D
    case 4: return { p: [-1, 1 - r, c - 1], n: [-1, 0, 0] }; // L
    default: return { p: [1 - c, 1 - r, -1], n: [0, 0, -1] }; // B
  }
}
const GEOM: { p: number[]; n: number[] }[] = [];
for (let f = 0; f < 6; f++)
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) GEOM.push(faceletGeom(f, r, c));
const gkey = (v: number[]): string => v.join(',');
const GLOOKUP = new Map(GEOM.map((g, i) => [gkey(g.p) + '|' + gkey(g.n), i]));
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

type Orient = { relabel(s: string): string; unmap(moves: number[]): number[] };
function makeOrient(R: number[][]): Orient {
  const P = new Array(54);
  for (let i = 0; i < 54; i++) {
    const p2 = [0, 1, 2].map((k) => R[k][0] * GEOM[i].p[0] + R[k][1] * GEOM[i].p[1] + R[k][2] * GEOM[i].p[2]);
    const n2 = [0, 1, 2].map((k) => R[k][0] * GEOM[i].n[0] + R[k][1] * GEOM[i].n[1] + R[k][2] * GEOM[i].n[2]);
    P[i] = GLOOKUP.get(gkey(p2) + '|' + gkey(n2)) as number;
  }
  const sig = new Array(6); // sig[old colour] = new colour
  const fm = new Array(6); // fm[new face] = old face
  for (let old = 0; old < 6; old++) {
    const n2 = [0, 1, 2].map((k) => R[k][0] * NORMALS[old][0] + R[k][1] * NORMALS[old][1] + R[k][2] * NORMALS[old][2]);
    const nw = NORMALS.findIndex((n) => n[0] === n2[0] && n[1] === n2[1] && n[2] === n2[2]);
    sig[old] = nw;
    fm[nw] = old;
  }
  return {
    relabel(s: string): string {
      const o = new Array(54);
      for (let i = 0; i < 54; i++) o[P[i]] = FACES[sig[FACES.indexOf(s[i])]];
      return o.join('');
    },
    unmap(moves: number[]): number[] {
      return moves.map((m) => fm[(m / 3) | 0] * 3 + (m % 3));
    },
  };
}
// Rx: quarter turn about the R axis — old F/B become the new U/D pair.
// Rz: quarter turn about the F axis — old R/L become the new U/D pair.
const ORIENTS: (Orient | null)[] = [
  null,
  makeOrient([[1, 0, 0], [0, 0, -1], [0, 1, 0]]),
  makeOrient([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
];

// ---------------------------------------------------------------------------
// Search
//
// All search budgets are node counts in a shared counter object; a search
// stops when its counter passes its cap. Nothing here reads the clock.

type Counter = { n: number; hit: boolean };

/**
 * Exact phase-2 search: the shortest phase-2 move list (length <= bound)
 * that solves the subgroup state (urtodf, urftodlf, frtobr, parity), or
 * null. Iterative deepening from the pruning-table lower bound.
 * `counter` counts nodes and is capped at `cap` (per call).
 */
function phase2Solve(
  urtodf: number,
  urftodlf: number,
  frtobr: number,
  parity: number,
  lastFace: number,
  bound: number,
  cap: number,
  counter: Counter,
): { moves: number[] } | null {
  const path = new Int8Array(32);
  function dfs(depth: number, togo: number, a: number, b: number, c: number, p: number, last: number): boolean {
    if (++counter.n > cap) {
      counter.hit = true;
      return false;
    }
    if (togo === 0) return dist2(a, b, c, p) === 0;
    if (dist2(a, b, c, p) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (dfs(depth + 1, togo - 1, T.URtoDF[a * 18 + m], T.URFtoDLF[b * 18 + m], T.FRtoBR[c * 18 + m], PARITY_MOVE[p][m], (m / 3) | 0)) return true;
      if (counter.hit) return false;
    }
    return false;
  }
  const dmin = dist2(urtodf, urftodlf, frtobr, parity);
  for (let d = dmin; d <= bound; d++) {
    counter.hit = false;
    if (dfs(0, d, urtodf, urftodlf, frtobr, parity, lastFace)) return { moves: Array.from(path.subarray(0, d)) };
    if (counter.hit) return null;
  }
  return null;
}

/** Coordinates of the phase-2 state reached by replaying `path` (length d1). */
function phase2Coords(
  d1: number,
  path: Int8Array,
  urftodlf0: number,
  frtobr0: number,
  parity0: number,
  urtoul0: number,
  ubtodf0: number,
): { urtodf: number; urftodlf: number; frtobr: number; parity: number } {
  let urftodlf = urftodlf0;
  let frtobr = frtobr0;
  let parity = parity0;
  let urtoul = urtoul0;
  let ubtodf = ubtodf0;
  for (let i = 0; i < d1; i++) {
    const m = path[i];
    urftodlf = T.URFtoDLF[urftodlf * 18 + m];
    frtobr = T.FRtoBR[frtobr * 18 + m];
    parity = PARITY_MOVE[parity][m];
    urtoul = T.URtoUL[urtoul * 18 + m];
    ubtodf = T.UBtoDF[ubtodf * 18 + m];
  }
  return { urtodf: T.merge[urtoul * 336 + ubtodf], urftodlf, frtobr, parity };
}

/**
 * Safety net: the first solution of length <= maxLength, phase-1 depths
 * ascending, phase 2 from its lower bound up. Returns null when the node
 * cap is spent first.
 */
function firstSolution(cube: Cube, maxLength: number, cap: number): { moves: number[] | null; nodes: number } {
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);
  const path = new Int8Array(32);
  const counter: Counter = { n: 0, hit: false };
  function tryPhase2(d1: number): number[] | null {
    const s = phase2Coords(d1, path, urftodlf0, frtobr0, parity0, urtoul0, ubtodf0);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const r = phase2Solve(s.urtodf, s.urftodlf, s.frtobr, s.parity, last, maxLength - d1, cap, counter);
    if (r) return Array.from(path.subarray(0, d1)).concat(r.moves);
    return null;
  }
  function phase1(depth: number, togo: number, flip: number, twist: number, slice: number, last: number): number[] | null {
    if (++counter.n > cap) {
      counter.hit = true;
      return null;
    }
    if (togo === 0) {
      // A phase-1 ending in a phase-2 move is the same solution one depth
      // lower (the subgroup is closed under phase-2 moves), so skip it.
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) return tryPhase2(depth);
      return null;
    }
    if (dist1(flip, twist, slice) > togo) return null;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      const r = phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (r) return r;
      if (counter.hit) return null;
    }
    return null;
  }
  for (let d1 = 0; d1 <= maxLength; d1++) {
    const r = phase1(0, d1, flip0, twist0, slice0, 6);
    if (r) return { moves: r, nodes: counter.n };
    if (counter.hit) return { moves: null, nodes: counter.n };
  }
  return { moves: null, nodes: counter.n };
}

/**
 * The improvement scan: for each phase-1 depth in `d1list`, enumerate every
 * phase-1 sequence (pruned by dist1), and at each subgroup state reached
 * try the exact phase-2 search on the most promising states first
 * (ascending pruning-table lower bound). Only totals shorter than
 * `targetLen` are kept; each new best tightens the bound for the rest.
 *
 * The phase-1 walk tracks only (flip, twist, slice); the phase-2
 * coordinates of a leaf are recovered by replaying its (short) path.
 * `budget` is the shared run budget {n, limit}; the scan stops when the
 * run budget is spent. Returns the best moves found (shorter than
 * targetLen) or null.
 */
function scanImprove(cube: Cube, targetLen: number, d1list: number[], leafCap: number, budget: { n: number; limit: number }): number[] | null {
  let bestLen = targetLen;
  let bestOut: number[] | null = null;
  let spent = 0;
  const allowance = budget.limit - budget.n;
  const flip0 = COORD.flip.get(cube);
  const twist0 = COORD.twist.get(cube);
  const frtobr0 = COORD.FRtoBR.get(cube);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = COORD.URFtoDLF.get(cube);
  const urtoul0 = COORD.URtoUL.get(cube);
  const ubtodf0 = COORD.UBtoDF.get(cube);
  for (const d1 of d1list) {
    if (spent >= allowance) break;
    const maxD2 = Math.min(bestLen - 1 - d1, 9);
    if (maxD2 < 3) continue;
    const leaves: { d2: number; urtodf: number; urftodlf: number; frtobr: number; parity: number; p1: number[] }[] = [];
    const path = new Int8Array(32);
    let stop = false;
    (function dfs(depth: number, togo: number, flip: number, twist: number, slice: number, last: number): void {
      if (++spent >= allowance) {
        stop = true;
        return;
      }
      if (togo === 0) {
        if (dist1(flip, twist, slice) === 0) {
          // No "last move not in MOVES2" cut here on purpose: a split
          // whose phase-1 ends in a phase-2 move is the same solution one
          // depth lower, but only with a LONGER phase-2 bound, which the
          // maxD2 cap above may cut off; keeping both representations
          // finds solutions the other misses.
          const s = phase2Coords(d1, path, urftodlf0, frtobr0, parity0, urtoul0, ubtodf0);
          const d2 = dist2(s.urtodf, s.urftodlf, s.frtobr, s.parity);
          if (d2 <= maxD2) leaves.push({ d2, urtodf: s.urtodf, urftodlf: s.urftodlf, frtobr: s.frtobr, parity: s.parity, p1: Array.from(path.subarray(0, d1)) });
        }
        return;
      }
      if (dist1(flip, twist, slice) > togo) return;
      const next = NEXT1[last];
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        path[depth] = m;
        dfs(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
        if (stop) return;
      }
    })(0, d1, flip0, twist0, slice0, 6);
    leaves.sort((a, b) => a.d2 - b.d2);
    for (const lf of leaves) {
      if (spent >= allowance) break;
      if (d1 + lf.d2 >= bestLen) break;
      const counter: Counter = { n: 0, hit: false };
      const r = phase2Solve(lf.urtodf, lf.urftodlf, lf.frtobr, lf.parity, d1 === 0 ? 6 : (lf.p1[d1 - 1] / 3) | 0, bestLen - 1 - d1, leafCap, counter);
      spent += counter.n;
      if (r && d1 + r.moves.length < bestLen) {
        bestLen = d1 + r.moves.length;
        bestOut = lf.p1.concat(r.moves);
      }
    }
  }
  budget.n += spent;
  return bestOut;
}

// ---------------------------------------------------------------------------
// Driver
//
// Budgets for the whole run (node counts, shared across the set):
//   TOTAL_NODES: search nodes for the improvement scans.
//   LEAF_CAP: nodes per exact phase-2 attempt.
//   SAFETY_CAP: nodes for the first-solution safety net per cube.
// Order of work, fixed and deterministic:
//   1. safety net for every cube (a valid <=22-move answer, guaranteed);
//   2. improvement scan in the cube's own orientation, every cube;
//   3. improvement scans in the other two orientations, worst cubes
//      first, while the run budget lasts.
// The run budget is spent in that fixed order, so the result depends only
// on the input cubes, never on timing or machine speed.
const TOTAL_NODES = 400_000_000;
const LEAF_CAP = 500_000;
const SAFETY_CAP = 10_000_000;
const D1_LIST = [9, 10, 11, 12];

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
const budget = { n: 0, limit: TOTAL_NODES };
const ids = readdirSync(I).sort();
const facelets: Record<string, string> = {};
for (const id of ids) facelets[id] = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();

const best: Record<string, number[]> = {};
for (const id of ids) {
  const cube = fromFacelets(facelets[id]);
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  let r = firstSolution(cube, 22, SAFETY_CAP);
  if (r.moves === null) r = firstSolution(cube, 24, 30_000_000); // near-impossible fallback
  if (r.moves === null) throw new Error(`${id}: no solution found`);
  best[id] = r.moves;
}
for (const id of ids) {
  const cube = fromFacelets(facelets[id]) as Cube;
  const r = scanImprove(cube, best[id].length, D1_LIST, LEAF_CAP, budget);
  if (r !== null) best[id] = r;
}
for (let oi = 1; oi <= 2; oi++) {
  const order = [...ids].sort((a, b) => best[b].length - best[a].length || (a < b ? -1 : 1));
  for (const id of order) {
    if (budget.n >= budget.limit) break;
    const orient = ORIENTS[oi] as Orient;
    const cube = fromFacelets(orient.relabel(facelets[id])) as Cube;
    const r = scanImprove(cube, best[id].length, D1_LIST, LEAF_CAP, budget);
    if (r !== null && r.length < best[id].length) best[id] = orient.unmap(r);
  }
}
for (const id of ids) {
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), best[id].map(moveName).join(' ') + '\n');
}
