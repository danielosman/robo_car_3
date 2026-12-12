// The robot's pose and how sure it is (doc/OUTLINE_MAP_PLAN.md, idea 3). How the doubt
// grows with turning and driving is pose_check.ts's (the one drift model).
//   NO_DOUBT                      at the start: the map's frame is the start pose
//   lineDoubt(doubt, ...)         what the pose's doubt does to a line seen from it
export interface Pose { x: number; y: number; yaw: number }
// One spread each (m, rad).
export interface PoseDoubt { xyM: number; yawRad: number }

export const NO_DOUBT: PoseDoubt = { xyM: 0, yawRad: 0 };

// A line seen from a pose: a shift of the pose moves it across, a turn of the pose turns
// it and moves it across by the turn times how far along the line the point is from the
// robot. Here as the spreads of the line's across offset at `along` and its direction,
// with their covariance [across², across·direction, direction²]; `along` is measured
// along the line from the robot's foot point on it.
export function lineDoubt(doubt: PoseDoubt, along: number): [number, number, number] {
  const yaw2 = doubt.yawRad ** 2;
  return [doubt.xyM ** 2 + along * along * yaw2, along * yaw2, yaw2];
}
