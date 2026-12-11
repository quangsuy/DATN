import { BOARD_NODES } from '../game/gameRules';

export const entries = [0, 3, 6, 2, 5, 8];
// Indices 9..14 represent bay_1..bay_6 in the offline planner.
const graph = BOARD_NODES.map(n => [...n.connectedNeighbors].sort((a,b) => a-b));
entries.forEach((entry, i) => {
  graph[entry].push(9+i);
  graph.push([entry]);
});
export type Phase = 'pre_yield_steps' | 'primary_path' | 'post_restore_steps';
export interface DemoMotion { phase: Phase; robot: number; route: number[] }

function search(start: number, done: (node:number)=>boolean, allowed: (node:number, from:number)=>boolean) {
  const queue = [[start]], seen = new Set([start]);
  for (const path of queue) {
    const tail = path[path.length-1];
    if (done(tail)) return path;
    for (const next of graph[tail]) {
      if (!seen.has(next) && allowed(next, tail)) {
        seen.add(next);
        queue.push([...path, next]);
      }
    }
  }
  return null;
}

export function validateMotions(motions: DemoMotion[], positions: number[], robot: number, goal: number) {
  const live = [...positions];
  let primary = false;
  for (const move of motions) {
    const id = move.robot-1;
    if (move.route.length < 2 || live[id] !== move.route[0]) throw Error('Sai vị trí xuất phát.');
    if (move.phase === 'primary_path') {
      if (primary || move.robot !== robot || move.route.at(-1) !== goal) throw Error('Sai chặng chính.');
      primary = true;
    } else if ((move.phase === 'post_restore_steps') !== primary) throw Error('Sai thứ tự nhường đường.');
    for (const next of move.route.slice(1)) {
      if (!graph[live[id]].includes(next) || live.includes(next)) throw Error('Cạnh không hợp lệ hoặc có xe chắn.');
      live[id] = next;
    }
  }
  if (!primary || positions.some((n,i) => i !== robot-1 && n < 9 && n !== live[i])) throw Error('Chưa hoàn trả thế cờ.');
}

export function planDemo(robot: number, goal: number, positions: number[]): DemoMotion[] {
  const start = positions[robot-1], live = [...positions];
  if (live.includes(goal)) throw Error('Nút đích đã có xe.');
  let route = search(start, n => n === goal, n => n < 9 && !live.includes(n));
  const moves: DemoMotion[] = [], restore: DemoMotion[] = [];
  if (!route) {
    const queue = [{cost:0, path:[start]}], visited = new Set<number>();
    while (queue.length) {
      queue.sort((a,b) => a.cost-b.cost || a.path.length-b.path.length || a.path.at(-1)!-b.path.at(-1)!);
      const {cost,path} = queue.shift()!, last = path.at(-1)!;
      if (last === goal) { route = path; break; }
      if (visited.has(last)) continue;
      visited.add(last);
      for (const n of graph[last]) if (n < 9 && !visited.has(n))
        queue.push({cost:cost+(live.includes(n)?100:1), path:[...path,n]});
    }
    if (!route) throw Error('Không có hành lang theo vạch.');
    for (let attempt=0; ; attempt++) {
      const blockers = route.slice(1).filter(n => live.includes(n));
      if (!blockers.length) break;
      if (attempt >= 24) throw Error('Không dọn được hành lang.');
      let best: number[] | null = null;
      for (const protectedNodes of [route, [start,goal]]) {
        for (const b of blockers) {
          const chain = search(b, n => !live.includes(n) && !protectedNodes.includes(n),
            (n, from) => n !== start && live.includes(from));
          if (chain && (!best || chain.length < best.length)) {
            best = chain;
            if (protectedNodes !== route) break;
          }
        }
        if (best) break;
      }
      if (!best) throw Error('Bế tắc: không có nút đệm trống.');
      for (let i=best.length-1;i>0;i--) {
        const from=best[i-1], to=best[i], id=live.indexOf(from);
        if (id < 0) continue;
        if (live.includes(to)) throw Error('Nút đệm đã có xe.');
        moves.push({phase:'pre_yield_steps',robot:id+1,route:[from,to]});
        live[id]=to;
        if (positions[id]<9) restore.push({phase:'post_restore_steps',robot:id+1,route:[to,from]});
      }
    }
  }
  moves.push({phase:'primary_path',robot,route}, ...restore.reverse());
  validateMotions(moves,positions,robot,goal);
  return moves;
}
