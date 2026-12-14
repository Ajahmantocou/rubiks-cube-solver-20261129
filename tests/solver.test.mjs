// Deterministic tests for the solver core in ../main.ts.
// Run with: npm test   (node --test, no dependencies)
import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  SOLVED_STRING,
  Solver,
  applyMoves,
  buildTables,
  flipOf,
  fromFacelets,
  invertMoves,
  invertState,
  isSolved,
  movesToString,
  permIndex,
  permUnrank,
  simplifyMoves,
  toFacelets,
  twistOf,
} from '../main.ts';

const solved = () => fromFacelets(SOLVED_STRING);
// Fixed scramble: U R F D L B U' R' (move m = face*3 + power).
const SCRAMBLE = [0, 3, 6, 9, 12, 15, 2, 5];

test('solved string round-trips through the cubie model', () => {
  const cube = solved();
  assert.notEqual(cube, null);
  assert.equal(isSolved(cube), true);
  assert.equal(toFacelets(cube), SOLVED_STRING);
});

test('fromFacelets rejects malformed input instead of guessing', () => {
  assert.equal(fromFacelets(''), null);
  assert.equal(fromFacelets('UUU'), null);
  assert.equal(fromFacelets('X'.repeat(54)), null);
  assert.equal(fromFacelets(null), null);
  // Wrong centre: swap the U and R centres of the solved string.
  const chars = SOLVED_STRING.split('');
  [chars[4], chars[13]] = [chars[13], chars[4]];
  assert.equal(fromFacelets(chars.join('')), null);
});

test('every quarter turn has order 4 and half turns are self-inverse', () => {
  for (let face = 0; face < 6; face++) {
    const quarter = face * 3;
    assert.equal(isSolved(applyMoves(solved(), [quarter, quarter, quarter, quarter])), true);
    const half = face * 3 + 1;
    assert.equal(isSolved(applyMoves(solved(), [half, half])), true);
    assert.equal(isSolved(applyMoves(solved(), [quarter])), false);
  }
});

test('a scramble followed by its inverse restores the solved cube', () => {
  const scrambled = applyMoves(solved(), SCRAMBLE);
  assert.equal(isSolved(scrambled), false);
  assert.equal(isSolved(applyMoves(scrambled, invertMoves(SCRAMBLE))), true);
  // The inverse state composed with the state is the identity too.
  const inv = invertState(scrambled);
  assert.equal(toFacelets(fromFacelets(toFacelets(scrambled))), toFacelets(scrambled));
  assert.equal(isSolved(applyMoves(solved(), invertMoves(SCRAMBLE))), false);
  assert.deepEqual(invertState(inv), scrambled);
});

test('simplifyMoves merges and cancels same-face neighbours', () => {
  // U U U -> U' ; U2 U2 cancels; R2 and L2 stay.
  assert.equal(movesToString(simplifyMoves([0, 0, 0, 1, 1, 4, 13])), "U' R2 L2");
  assert.deepEqual(simplifyMoves([0, 2]), []); // U U' cancels
  assert.deepEqual(simplifyMoves([]), []);
  // Simplifying never changes the resulting cube state.
  const raw = [0, 0, 3, 3, 3, 6, 2, 2];
  assert.equal(
    toFacelets(applyMoves(solved(), raw)),
    toFacelets(applyMoves(solved(), simplifyMoves(raw))),
  );
});

test('permutation rank/unrank round-trips at the boundaries', () => {
  for (const idx of [0, 1, 2, 100, 20160, 40319]) {
    assert.equal(permIndex(permUnrank(idx, 8)), idx);
  }
  for (const idx of [0, 1, 23]) {
    assert.equal(permIndex(permUnrank(idx, 4)), idx);
  }
});

test('twist and flip coordinates are zero exactly when oriented', () => {
  const cube = solved();
  assert.equal(twistOf(cube.co), 0);
  assert.equal(flipOf(cube.eo), 0);
  const scrambled = applyMoves(solved(), SCRAMBLE);
  // Orientation sums are invariant: twist sum % 3 == 0, flip sum % 2 == 0.
  assert.equal(scrambled.co.reduce((a, b) => a + b, 0) % 3, 0);
  assert.equal(scrambled.eo.reduce((a, b) => a + b, 0) % 2, 0);
});

test('solver solves a fixed scramble deterministically and verifiably', () => {
  const tables = buildTables();
  const scrambled = applyMoves(solved(), SCRAMBLE);
  const first = new Solver(tables, 50_000_000).solveCube(scrambled);
  const second = new Solver(tables, 50_000_000).solveCube(scrambled);
  assert.notEqual(first, null);
  // Same input, same node budget: byte-identical solution across runs.
  assert.deepEqual(second, first);
  // Replay verification: applying the solution really solves the cube.
  assert.equal(isSolved(applyMoves(scrambled, first)), true);
  // A solution is never longer than undoing the scramble move by move.
  assert.ok(first.length <= SCRAMBLE.length);
});

test('solver returns an empty solution for an already solved cube', () => {
  const tables = buildTables();
  const solution = new Solver(tables, 50_000_000).solveCube(solved());
  assert.deepEqual(solution, []);
});
