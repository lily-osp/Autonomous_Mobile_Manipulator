import type { Obstacle } from '../types/twin';
import { collidesAt, segmentCollides, ARENA_HALF_SIZE } from './collision';

export interface RRTConfig {
  maxIterations: number;     // tree expansion attempts
  stepSize: number;          // mm — max extension per step
  goalBias: number;          // 0-1 probability of sampling goal directly
  goalTolerance: number;     // mm — considered "reached" within this radius
  robotRadius: number;       // mm — inflated collision check
  nearbyRadius: number;      // mm — rewiring neighbourhood (RRT* radius)
}

const DEFAULT_CONFIG: RRTConfig = {
  maxIterations: 2000,
  stepSize: 150,
  goalBias: 0.08,
  goalTolerance: 300,
  robotRadius: 230,
  nearbyRadius: 300,
};

// ── Public types ──────────────────────────────────────────────────────────

export interface Point { x: number; y: number; }

export interface RRTNode {
  x: number;
  y: number;
  parent: number | null;
  cost: number;       // path cost from root
}

export interface RRTResult {
  path: Point[];          // collision-free waypoints (mm)
  tree: RRTNode[];        // full tree for visualisation
  reached: boolean;       // did we reach the goal?
  iterations: number;
  reason?: string;
}

export function planRRT(start: Point, goal: Point, obstacles: Obstacle[], cfg?: Partial<RRTConfig>): RRTResult {
  const c = { ...DEFAULT_CONFIG, ...cfg };
  const tree: RRTNode[] = [];
  const fail = (reason: string, iterations = 0): RRTResult => ({path: [], tree, reached: false, iterations, reason});
  if (!Object.values(c).every(Number.isFinite) || c.stepSize <= 0 || c.nearbyRadius <= 0 ||
    c.robotRadius < 0 || c.robotRadius >= ARENA_HALF_SIZE || c.maxIterations < 0 || c.goalTolerance < 0 ||
    c.goalBias < 0 || c.goalBias > 1) return fail('Invalid configuration');
  if (collidesAt(start.x,start.y,obstacles,c.robotRadius)) return fail('Occupied start');
  if (collidesAt(goal.x,goal.y,obstacles,c.robotRadius)) return fail('Occupied goal');
  tree.push({...start,parent:null,cost:0});
  const children: Set<number>[] = [new Set()];
  const dist = (a: Point,b: Point) => Math.hypot(a.x-b.x,a.y-b.y);
  const blocked = (a: Point,b: Point) => segmentCollides(a.x,a.y,b.x,b.y,obstacles,c.robotRadius);
  const append = (point: Point,parent: number) => {
    const idx = tree.length;
    tree.push({...point,parent,cost:tree[parent].cost+dist(tree[parent],point)});
    children.push(new Set()); children[parent].add(idx); return idx;
  };
  let goalIdx = -1, iterations = 0;
  if (dist(start,goal) === 0) goalIdx = append(goal,0);
  else if (dist(start,goal) <= c.goalTolerance && !blocked(start,goal)) goalIdx = append(goal,0);
  const budget = Math.min(2000,Math.floor(c.maxIterations));
  for (; iterations < budget && goalIdx < 0;) {
    iterations++;
    const bound = ARENA_HALF_SIZE-c.robotRadius;
    const sample = Math.random() < c.goalBias ? goal : {x:(Math.random()*2-1)*bound,y:(Math.random()*2-1)*bound};
    let nearest = 0, nearestDist = Infinity;
    for (let i=0;i<tree.length;i++) {
      const d = dist(tree[i],sample);
      if (d < nearestDist) { nearestDist=d; nearest=i; }
    }
    if (nearestDist === 0) continue;
    const ratio = Math.min(1,c.stepSize/nearestDist);
    const point = {x:tree[nearest].x+(sample.x-tree[nearest].x)*ratio,
      y:tree[nearest].y+(sample.y-tree[nearest].y)*ratio};
    if (blocked(tree[nearest],point)) continue;
    const nearby = tree.map((n,i)=>({i,d:dist(n,point)})).filter(n=>n.d<=c.nearbyRadius);
    let parent = nearest, cost = tree[nearest].cost+dist(tree[nearest],point);
    for (const n of nearby) {
      const candidate = tree[n.i].cost+n.d;
      if (candidate < cost && !blocked(tree[n.i],point)) { parent=n.i; cost=candidate; }
    }
    const idx = append(point,parent);
    for (const n of nearby) {
      if (n.i === 0 || cost+n.d >= tree[n.i].cost || blocked(point,tree[n.i])) continue;
      const oldParent = tree[n.i].parent;
      if (oldParent !== null) children[oldParent].delete(n.i);
      children[idx].add(n.i); tree[n.i].parent=idx;
      const delta = cost+n.d-tree[n.i].cost;
      const pending = [n.i];
      while (pending.length) {
        const child = pending.pop()!;
        tree[child].cost += delta;
        for (const descendant of children[child]) pending.push(descendant);
      }
    }
    if (dist(point,goal) <= c.goalTolerance && !blocked(point,goal)) goalIdx=append(goal,idx);
  }
  if (goalIdx < 0) return fail('Iteration budget exhausted',iterations);
  const path: Point[] = [];
  for (let idx: number | null=goalIdx;idx!==null;idx=tree[idx].parent) path.push({x:tree[idx].x,y:tree[idx].y});
  path.reverse();
  const simplified: Point[] = [path[0]];
  for (let i=0;i<path.length-1;) {
    let next = path.length-1;
    while (next>i+1 && blocked(path[i],path[next])) next--;
    simplified.push(path[next]); i=next;
  }
  return {path:simplified,tree,reached:true,iterations};
}
export function getPathLength(path: Point[]): number {
  return path.reduce((sum,p,i)=>sum+(i?Math.hypot(p.x-path[i-1].x,p.y-path[i-1].y):0),0);
}
