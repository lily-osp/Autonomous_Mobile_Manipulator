import type { Obstacle } from '../types/twin';
export const DEFAULT_ROBOT_RADIUS = 230;
export const ARENA_HALF_SIZE = 5000;
export const ARENA_WALL_HEIGHT = 400;
export const ARENA_WALL_THICKNESS = 100;
export const ARENA_WALL_COLOR = 0x3b6ea8;
const WALL_SPAN = ARENA_HALF_SIZE * 2 + ARENA_WALL_THICKNESS * 2;
export const ARENA_WALLS: readonly Obstacle[] = Object.freeze([
  { id: 'arena_north', x: 0, y: ARENA_HALF_SIZE + ARENA_WALL_THICKNESS / 2,
    width: WALL_SPAN, depth: ARENA_WALL_THICKNESS, height: ARENA_WALL_HEIGHT, type: 'box', color: ARENA_WALL_COLOR },
  { id: 'arena_south', x: 0, y: -(ARENA_HALF_SIZE + ARENA_WALL_THICKNESS / 2),
    width: WALL_SPAN, depth: ARENA_WALL_THICKNESS, height: ARENA_WALL_HEIGHT, type: 'box', color: ARENA_WALL_COLOR },
  { id: 'arena_east', x: ARENA_HALF_SIZE + ARENA_WALL_THICKNESS / 2, y: 0,
    width: ARENA_WALL_THICKNESS, depth: WALL_SPAN, height: ARENA_WALL_HEIGHT, type: 'box', color: ARENA_WALL_COLOR },
  { id: 'arena_west', x: -(ARENA_HALF_SIZE + ARENA_WALL_THICKNESS / 2), y: 0,
    width: ARENA_WALL_THICKNESS, depth: WALL_SPAN, height: ARENA_WALL_HEIGHT, type: 'box', color: ARENA_WALL_COLOR },
]);
export function distanceToObstacle(x: number, y: number, o: Obstacle): number {
  if (o.type === 'cylinder') return Math.hypot(x - o.x, y - o.y) - o.width / 2;
  return Math.hypot(Math.max(Math.abs(x - o.x) - o.width / 2, 0),
    Math.max(Math.abs(y - o.y) - o.depth / 2, 0));
}
export function collidesAt(x: number, y: number, obstacles: readonly Obstacle[], radius = DEFAULT_ROBOT_RADIUS): boolean {
  if (![x, y, radius].every(Number.isFinite) || radius < 0) return true;
  return Math.abs(x) > ARENA_HALF_SIZE - radius || Math.abs(y) > ARENA_HALF_SIZE - radius ||
    obstacles.some(o => distanceToObstacle(x, y, o) < radius ||
      (radius === 0 && o.type === 'box' && Math.abs(x-o.x) <= o.width/2 && Math.abs(y-o.y) <= o.depth/2));
}
function pointSegmentDistance(px: number, py: number, ax: number, ay: number, bx: number, by: number): number {
  const dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
  const t = len2 === 0 ? 0 : Math.max(0, Math.min(1, ((px-ax)*dx+(py-ay)*dy)/len2));
  return Math.hypot(px-ax-t*dx, py-ay-t*dy);
}
function intersectsBox(ax: number, ay: number, bx: number, by: number, o: Obstacle): boolean {
  let lo = 0, hi = 1;
  for (const [a, d, min, max] of [[ax,bx-ax,o.x-o.width/2,o.x+o.width/2], [ay,by-ay,o.y-o.depth/2,o.y+o.depth/2]]) {
    if (d === 0) { if (a < min || a > max) return false; }
    else {
      const t1 = (min-a)/d, t2 = (max-a)/d;
      lo = Math.max(lo, Math.min(t1,t2)); hi = Math.min(hi, Math.max(t1,t2));
      if (lo > hi) return false;
    }
  }
  return true;
}
export function segmentCollides(ax: number, ay: number, bx: number, by: number,
  obstacles: readonly Obstacle[], radius = DEFAULT_ROBOT_RADIUS): boolean {
  if (collidesAt(ax,ay,obstacles,radius) || collidesAt(bx,by,obstacles,radius)) return true;
  return obstacles.some(o => {
    if (o.type === 'cylinder') return pointSegmentDistance(o.x,o.y,ax,ay,bx,by) < o.width/2 + radius;
    if (intersectsBox(ax,ay,bx,by,o)) return true;
    // The Minkowski sum has rounded corners: distance to the actual box is exact.
    let distance = Math.min(distanceToObstacle(ax,ay,o),distanceToObstacle(bx,by,o));
    for (const x of [o.x-o.width/2,o.x+o.width/2])
      for (const y of [o.y-o.depth/2,o.y+o.depth/2])
        distance = Math.min(distance,pointSegmentDistance(x,y,ax,ay,bx,by));
    return distance < radius;
  });
}
