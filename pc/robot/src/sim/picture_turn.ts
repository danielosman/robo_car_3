// How far the robot turned between two camera pictures taken from the same spot: the
// shift that best lines up the pictures' upright edges, as an angle (f in picture pixels,
// common/mounting.json). The heading truth for the score (score.ts): two snapshots at the
// same place should differ by the turn odometry and the correction claim.
//   pictureTurn(a, b, fPx)   the turn from a to b (rad, left positive) and how well the
//                            pictures match there (0 to 1); null if they share too little
// The pictures' horizontal gradient is matched, not the brightness: the exposure differs
// from snapshot to snapshot. A turn to the left moves the scene to the right in the picture.
export interface Picture { width: number; height: number; pixels: Buffer }

const MAX_SHIFT_PX = 40;    // a quarter of the picture: about 12° at f 188
const MIN_OVERLAP_PX = 60;  // columns both pictures must share at a shift

export function pictureTurn(a: Picture, b: Picture, fPx: number): { rad: number; match: number } | null {
  if (a.width !== b.width || a.height !== b.height) throw new Error("pictureTurn: pictures of different sizes");
  const { width: w, height: h } = a;
  if (w - 2 - 2 * MAX_SHIFT_PX < MIN_OVERLAP_PX) return null;
  const grad = (p: Picture) => {
    const g = new Float64Array(w * h);
    for (let y = 0; y < h; y++) for (let x = 1; x < w - 1; x++) g[y * w + x] = p.pixels[y * w + x + 1] - p.pixels[y * w + x - 1];
    return g;
  };
  const ga = grad(a), gb = grad(b), match = (s: number) => {
    let ab = 0, aa = 0, bb = 0;
    for (let y = 0; y < h; y++)
      for (let x = Math.max(1, 1 - s); x < Math.min(w - 1, w - 1 - s); x++) {
        const p = ga[y * w + x], q = gb[y * w + x + s];
        ab += p * q; aa += p * p; bb += q * q;
      }
    return aa && bb ? ab / Math.sqrt(aa * bb) : 0;
  };
  const scores = new Map<number, number>();
  for (let s = -MAX_SHIFT_PX; s <= MAX_SHIFT_PX; s++) scores.set(s, match(s));
  const best = [...scores].reduce((x, y) => (y[1] > x[1] ? y : x));
  // A parabola through the best shift and its neighbours: the shift to a fraction of a pixel.
  const [s, m] = best, l = scores.get(s - 1), r = scores.get(s + 1);
  const part = l !== undefined && r !== undefined && l - 2 * m + r < 0 ? (l - r) / (2 * (l - 2 * m + r)) : 0;
  return { rad: Math.atan((s + part) / fPx), match: m };
}
