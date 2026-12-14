# Cube Notation

This solver uses standard Singmaster notation for a 3x3x3 cube. Each letter names a face, and a move turns that face by one quarter turn (90 degrees) clockwise, as seen looking directly at that face.

| Letter | Face  |
| ------ | ----- |
| `U`    | Up    |
| `D`    | Down  |
| `L`    | Left  |
| `R`    | Right |
| `F`    | Front |
| `B`    | Back  |

## Prime and double moves

- A prime mark (`'`) after a letter means a counter-clockwise quarter turn: `R'` turns the right face 90 degrees counter-clockwise.
- A `2` after a letter means a half turn (180 degrees): `U2` turns the up face twice. Direction does not matter for a double move.
- Moves are applied left to right, one after another.

## Example scramble

```text
R U2 F' L D2 B R' U F2 L'
```

Read it as: right clockwise, up half turn, front counter-clockwise, left clockwise, down half turn, back clockwise, right counter-clockwise, up clockwise, front half turn, left counter-clockwise. Hold the cube with a fixed front face while applying the sequence, and do not rotate the whole cube between moves unless the sequence says so.
