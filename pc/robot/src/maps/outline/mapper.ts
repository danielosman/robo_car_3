// The outline maps' one object on top (doc/OUTLINE_MAP_PLAN.md, "How it fits the code"):
// per band an outline map (outline_map.ts) and its walls (walls.ts), and the pose with how
// sure it is (pose_check.ts). It takes a frame's odometry pose and sights, checks the pose
// against the walls (pose_check.ts), places the sights by the corrected pose and feeds the
// maps and the walls (which then see the frame as in step B, from the corrected pose). The simulator (sim/play.ts) and the store's reader (index.ts) call it.
//   new Mapper({ correct })     correct: check each frame against the walls (default); false: odometry as it is
//                               (its doubt still grows, by the same model)
//   mapper.add(frame, sights)   one frame: its number, odometry pose and whether it stood still; its sights (placed by that pose)
//   mapper.outlines()           each band's outline, its wall edges on the known walls
//   mapper.walls()              each band's walls
//   mapper.sightings()          every sighting of a wall, by band (wall numbers as they are now)
//   mapper.poses()              every frame's pose: odometry's, corrected, how sure
//   mapper.removed()            the walls taken as gone (seen through while the pose was well fixed), as they were
//   mapper.correction()         the correction now: odometry's pose to the corrected one (corrected(c, pose))
//   mapper.turnScale()          the turn scale's error learnt (0.013: turns 1.3 % larger than odometry's); null without the check
//   corrected(c, pose)          an odometry pose moved by a correction
//   fixedWithout(fix, known, w) is the pose well fixed without wall w (the rule for removal)
// The pose is checked against the walls of one band, "above": a wall stands in every band,
// and counting it three times would make the pose far too sure. "above" finds the most
// walls (the simulator's numbers in the plan); things on the floor are mostly below it.
// A correction holds from then on: earlier frames stay where they were put.
import { OutlineMap, type Loop } from "./outline_map.ts";
import { BANDS, inBand, type BandName, type Sight } from "./sights.ts";
import { between, Walls, type Sighting, type Wall } from "./walls.ts";
import type { Pose, PoseDoubt } from "./pose.ts";
import { PoseCheck } from "./pose_check.ts";

// One band's outline; the bands come in sights.ts's order (BANDS): L1, L2, above.
export interface BandOutline { band: BandName; loops: Loop[] }
export interface BandWalls { band: BandName; walls: readonly Wall[] }
export interface BandSighting extends Sighting { band: BandName }
// A wall seen through until it was taken as gone (a thing moved), as it was then.
export interface RemovedWall { band: BandName; frame: number; wall: Wall }
// A frame's pose: as odometry gave it, as the map placed it (corrected), how sure after the check.
export interface FramePose { frame: number; odometry: Pose; pose: Pose; doubt: PoseDoubt }

// New walls are looked for in the outline every this many frames: outline() is too slow for every frame.
const FIND_EVERY = 10;
const POSE_BAND: BandName = "above";
// Only a still frame checks the pose (walls.ts checkPose). The still frames of one stand see
// the same thing with the same errors: together they count as about one (the robot has
// about 3, the simulator 5), not as new evidence each.
const STAND_FRAMES = 3;
// The pose is well fixed while, since its last check against two walls at FIXED_RAD or more
// to each other, odometry added at most this much doubt (pose_check.ts sinceMark(): mostly the
// turn scale's doubt times the net turn, and the way driven).
const FIXED_RAD = 45 * Math.PI / 180, FIXED_XY_M = 0.02, FIXED_YAW_RAD = 3 * Math.PI / 180;

// The last check against two walls at an angle: those walls, and the doubt odometry added since.
export interface Fix { walls: Wall[]; added: PoseDoubt }

// Is the pose well fixed without wall w: just checked (the fix is recent) against two walls
// at an angle, w not one of them, both still known (not merged away or removed). Only then
// is a wall seen through evidence that it is gone. (A wall of L1 or L2 is never one of "above"'s.)
export function fixedWithout(fix: Fix | null, known: readonly Wall[], w: Wall): boolean {
  if (!fix || fix.added.xyM > FIXED_XY_M || fix.added.yawRad > FIXED_YAW_RAD) return false;
  const by = fix.walls.filter(f => f !== w && known.includes(f));
  return by.some(a => by.some(b => between(a.angle, b.angle) >= FIXED_RAD));
}

// A correction: the odometry's pose turned by `yaw` about the origin, then moved by (x, y).
export { corrected } from "../../correction.ts";
import { corrected } from "../../correction.ts";

export class Mapper {
  // The pose and how sure it is; with `correct` the pose band's walls check it.
  private readonly check = new PoseCheck();
  private readonly correct: boolean;
  private readonly bands: { band: (typeof BANDS)[number]; map: OutlineMap; walls: Walls }[];
  // Odometry's pose to the corrected one (corrected()).
  private shift: Pose = { x: 0, y: 0, yaw: 0 };
  private readonly placed: FramePose[] = [];
  private readonly seen: BandSighting[] = [];
  private readonly gone: RemovedWall[] = [];
  private fixedBy: Wall[] | null = null;  // the last two walls at an angle that checked the pose (since check.mark())

  constructor(options: { correct?: boolean } = {}) {
    this.correct = options.correct ?? true;
    this.bands = BANDS.map(band => ({ band, map: new OutlineMap(band), walls: new Walls(band, this.correct && band.name === POSE_BAND ? this.check : null) }));
  }

  private get poseDoubt(): PoseDoubt { return this.check.doubt(); }

  add(frame: { number: number; still?: boolean } & Pose, sights: Sight[]): void {
    const odometry = { x: frame.x, y: frame.y, yaw: frame.yaw }, last = this.placed.at(-1);
    let pose = this.place(odometry), own = sights.map(s => this.placeSight(s));
    if (last) {
      // The turn scale learnt so far: the heading turned that much more, about the robot.
      const more = this.check.moved(last.pose, pose);
      if (more) { pose = { ...pose, yaw: pose.yaw + more }; this.reshift(odometry, pose); own = sights.map(s => this.placeSight(s)); }
    }
    const poseBand = this.bands.find(b => b.band.name === POSE_BAND)!;
    if (this.correct) {
      // The pose band's walls check the pose (still frames only) and take their share.
      const checked = poseBand.walls.checkPose(frame.number, pose, inBand(own, poseBand.band), { still: frame.still ?? true, stand: STAND_FRAMES });
      const by = checked.by;
      if (by.some(a => by.some(b => between(a.angle, b.angle) >= FIXED_RAD))) { this.fixedBy = by; this.check.mark(); }
      for (const s of checked.sightings) this.seen.push({ ...s, band: POSE_BAND });
      if (checked.sightings.length) {
        pose = checked.pose;
        this.reshift(odometry, pose);
        own = sights.map(s => this.placeSight(s));
      }
    }
    this.placed.push({ frame: frame.number, odometry, pose, doubt: this.poseDoubt });
    const fix = this.fixedBy && { walls: this.fixedBy, added: this.check.sinceMark() };
    const fixed = (w: Wall) => fixedWithout(fix, poseBand.walls.all(), w);
    // The other bands' walls see the frame as placed, the pose's doubt as noise.
    for (const b of this.bands) {
      if (!this.correct || b !== poseBand)
        for (const s of b.walls.see(frame.number, pose, this.poseDoubt, inBand(own, b.band))) this.seen.push({ ...s, band: b.band.name });
      b.map.add(own);
      for (const wall of b.walls.seenThrough(frame.number, inBand(own, b.band), fixed)) {
        b.map.forget(wall);
        this.gone.push({ band: b.band.name, frame: frame.number, wall: { ...wall } });
      }
    }
    // New walls: every few frames; with the pose check also whenever the robot stands still
    // (its hits are sharp then, and walls to check against are wanted early).
    const look = this.placed.length % FIND_EVERY === 0 || (this.correct && (frame.still ?? true));
    if (look)
      for (const { band, map, walls } of this.bands)
        walls.found(map.outline(walls).flatMap(l => l.edges), frame.number, pose, this.poseDoubt, inBand(own, band));
  }

  // The correction that places this odometry pose at pose.
  private reshift(odometry: Pose, pose: Pose): void {
    this.shift.yaw += pose.yaw - this.place(odometry).yaw;
    const [x, y] = this.turned(odometry);
    this.shift.x = pose.x - x; this.shift.y = pose.y - y;
  }

  private turned(p: { x: number; y: number }): [number, number] {
    const c = Math.cos(this.shift.yaw), s = Math.sin(this.shift.yaw);
    return [c * p.x - s * p.y, s * p.x + c * p.y];
  }
  private place(p: Pose): Pose { return corrected(this.shift, p); }
  private placeSight(s: Sight): Sight {
    const [x, y] = this.turned(s), at = { ...s, x: x + this.shift.x, y: y + this.shift.y, bearing: s.bearing + this.shift.yaw };
    if (s.hit) { const [hx, hy] = this.turned(s.hit); at.hit = { ...s.hit, x: hx + this.shift.x, y: hy + this.shift.y }; }
    return at;
  }

  outlines(): BandOutline[] { return this.bands.map(({ band, map, walls }) => ({ band: band.name, loops: map.outline(walls) })); }
  walls(): BandWalls[] { return this.bands.map(({ band, walls }) => ({ band: band.name, walls: walls.all() })); }
  poses(): readonly FramePose[] { return this.placed; }
  removed(): readonly RemovedWall[] { return this.gone; }
  correction(): Pose { return { ...this.shift }; }
  turnScale(): number | null { return this.correct ? this.check.turnScale() : null; }

  sightings(): BandSighting[] {
    const walls = new Map(this.bands.map(b => [b.band.name, b.walls]));
    return this.seen.map(s => ({ ...s, wall: walls.get(s.band)!.numberNow(s.wall) }));
  }
}
