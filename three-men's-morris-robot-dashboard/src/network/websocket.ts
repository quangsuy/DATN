// WebSocket Manager with Authoritative Pi Backend + Offline Demo Simulation Fallback
import { WSServerEvent, WSClientAction } from './protocol';
import {
  CameraRobotPose,
  CoordinatorPacketLog,
  GameEventLog,
  SystemTelemetry,
  EventPayload,
  GameMode,
  GamePhase,
  TeamColors,
} from '../types';
import { BOARD_NODES } from '../game/gameRules';

type EventListener = (event: WSServerEvent) => void;

const WINNING_LINES: number[][] = [
  [0, 1, 2],
  [3, 4, 5],
  [6, 7, 8],
  [0, 3, 6],
  [1, 4, 7],
  [2, 5, 8],
  [0, 4, 8],
  [2, 4, 6],
];

const NODE_COORDS_MM: Record<number, { x: number; y: number }> = {
  0: { x: 0, y: 0 },
  1: { x: 100, y: 0 },
  2: { x: 200, y: 0 },
  3: { x: 0, y: 100 },
  4: { x: 100, y: 100 },
  5: { x: 200, y: 100 },
  6: { x: 0, y: 200 },
  7: { x: 100, y: 200 },
  8: { x: 200, y: 200 },
};

const BAY_COORDS_MM: Record<number, { x: number; y: number }> = {
  1: { x: -45, y: 0 },
  2: { x: -45, y: 100 },
  3: { x: -45, y: 200 },
  4: { x: 245, y: 0 },
  5: { x: 245, y: 100 },
  6: { x: 245, y: 200 },
};

const BAY_ENTRY_NODES: Record<number, number> = { 1: 0, 2: 3, 3: 6, 4: 2, 5: 5, 6: 8 };

const SYMMETRIES: number[][] = [
  [0, 1, 2, 3, 4, 5, 6, 7, 8], // 0 deg
  [6, 3, 0, 7, 4, 1, 8, 5, 2], // 90 deg CW
  [8, 7, 6, 5, 4, 3, 2, 1, 0], // 180 deg
  [2, 5, 8, 1, 4, 7, 0, 3, 6], // 270 deg CW
  [2, 1, 0, 5, 4, 3, 8, 7, 6], // Flip H
  [6, 7, 8, 3, 4, 5, 0, 1, 2], // Flip V
  [0, 3, 6, 1, 4, 7, 2, 5, 8], // Flip Main Diag
  [8, 5, 2, 7, 4, 1, 6, 3, 0], // Flip Anti Diag
];

interface HistoryStep {
  boardBefore: (number | null)[];
  player: 1 | 2;
  from: number | null;
  to: number;
}

class AiExperienceMemory {
  private static STORAGE_KEY = 'morris_ai_experience_v1';
  public moveScores: Record<string, number> = {};
  public trapTargets: Record<string, Record<string, number>> = {};
  public dangerStates: Record<string, number> = {};
  public gamesLearned: number = 0;
  public lossesLearned: number = 0;

  constructor() {
    this.load();
  }

  private boardStr(b: (number | null)[]): string {
    return b.map((c) => (c === null ? '0' : String(c))).join('');
  }

  private moveStr(from: number | null, to: number): string {
    return `${from === null ? 'd' : from}->${to}`;
  }

  private transformBoard(b: (number | null)[], perm: number[]): (number | null)[] {
    const out: (number | null)[] = Array(9).fill(null);
    for (let i = 0; i < 9; i++) {
      out[perm[i]] = b[i];
    }
    return out;
  }

  public load() {
    try {
      const raw = typeof localStorage !== 'undefined' ? localStorage.getItem(AiExperienceMemory.STORAGE_KEY) : null;
      if (!raw) return;
      const data = JSON.parse(raw);
      this.moveScores = data.moveScores || {};
      this.trapTargets = data.trapTargets || {};
      this.dangerStates = data.dangerStates || {};
      this.gamesLearned = Number(data.gamesLearned || 0);
      this.lossesLearned = Number(data.lossesLearned || 0);
    } catch {
      // Ignore storage errors
    }
  }

  public save() {
    try {
      if (typeof localStorage === 'undefined') return;
      localStorage.setItem(
        AiExperienceMemory.STORAGE_KEY,
        JSON.stringify({
          gamesLearned: this.gamesLearned,
          lossesLearned: this.lossesLearned,
          moveScores: this.moveScores,
          trapTargets: this.trapTargets,
          dangerStates: this.dangerStates,
        }),
      );
    } catch {
      // Ignore storage errors
    }
  }

  public hasDangerState(b: (number | null)[], player: 1 | 2): boolean {
    const key = `${this.boardStr(b)}:${player}`;
    return (this.dangerStates[key] ?? 0) > 0;
  }

  public getMoveBias(b: (number | null)[], player: 1 | 2, from: number | null, to: number): number {
    const stateKey = `${this.boardStr(b)}:${player}`;
    const moveKey = `${stateKey}:${this.moveStr(from, to)}`;
    let bias = this.moveScores[moveKey] ?? 0;
    const traps = this.trapTargets[stateKey];
    if (traps && traps[String(to)]) {
      bias += traps[String(to)];
    }
    return Math.max(-380, Math.min(260, bias));
  }

  public recordGame(history: HistoryStep[], winner: 1 | 2 | null, aiPlayer: 1 | 2) {
    if (!history.length || winner === null) return;
    const humanPlayer: 1 | 2 = aiPlayer === 1 ? 2 : 1;
    this.gamesLearned += 1;

    if (winner === humanPlayer) {
      this.lossesLearned += 1;
      const aiIndices: number[] = [];
      history.forEach((step, idx) => {
        if (step.player === aiPlayer) aiIndices.push(idx);
      });

      for (let rankFromEnd = 0; rankFromEnd < aiIndices.length; rankFromEnd++) {
        const idx = aiIndices[aiIndices.length - 1 - rankFromEnd];
        const step = history[idx];
        const decay = Math.pow(0.72, rankFromEnd);
        const penalty = -Math.max(35, Math.round(220 * decay));
        const trapBonus = Math.max(25, Math.round(135 * decay));

        let oppTarget: number | null = null;
        if (idx + 1 < history.length && history[idx + 1].player === humanPlayer) {
          oppTarget = history[idx + 1].to;
        }

        const piecesCount = step.boardBefore.filter((c) => c !== null).length;
        const syms = piecesCount <= 1 ? [SYMMETRIES[0]] : SYMMETRIES;

        syms.forEach((perm, symIdx) => {
          const symBoard = this.transformBoard(step.boardBefore, perm);
          const symFrom = step.from === null ? null : perm[step.from];
          const symTo = perm[step.to];
          const sKey = `${this.boardStr(symBoard)}:${aiPlayer}`;
          const mKey = `${sKey}:${this.moveStr(symFrom, symTo)}`;
          const w = symIdx === 0 ? penalty : Math.trunc((penalty * 2) / 3);
          this.moveScores[mKey] = Math.max(-380, (this.moveScores[mKey] ?? 0) + w);
          this.dangerStates[sKey] = (this.dangerStates[sKey] ?? 0) + 1;

          if (oppTarget !== null && piecesCount >= 2) {
            const symOppTarget = String(perm[oppTarget]);
            if (!this.trapTargets[sKey]) this.trapTargets[sKey] = {};
            const bw = symIdx === 0 ? trapBonus : Math.trunc((trapBonus * 2) / 3);
            this.trapTargets[sKey][symOppTarget] = Math.min(220, (this.trapTargets[sKey][symOppTarget] ?? 0) + bw);
          }
        });
      }
    } else if (winner === aiPlayer) {
      const aiIndices: number[] = [];
      history.forEach((step, idx) => {
        if (step.player === aiPlayer) aiIndices.push(idx);
      });
      for (let rankFromEnd = 0; rankFromEnd < aiIndices.length; rankFromEnd++) {
        const idx = aiIndices[aiIndices.length - 1 - rankFromEnd];
        const step = history[idx];
        const reward = Math.max(10, Math.round(45 * Math.pow(0.7, rankFromEnd)));
        const sKey = `${this.boardStr(step.boardBefore)}:${aiPlayer}`;
        const mKey = `${sKey}:${this.moveStr(step.from, step.to)}`;
        this.moveScores[mKey] = Math.min(220, (this.moveScores[mKey] ?? 0) + reward);
      }
    }

    this.save();
  }
}

class LocalSimulationEngine {
  public mode: GameMode = 'pva';
  public playerTeam: 1 | 2 = 1;
  public firstPlayer: 1 | 2 = 1;
  public currentPlayer: 1 | 2 = 1;
  public phase: GamePhase = 'drop';
  public board: (number | null)[] = Array(9).fill(null);
  public turnCount: number = 1;
  public placedCount: Record<1 | 2, number> = { 1: 0, 2: 0 };
  public winner: 1 | 2 | null = null;
  public winningLine: number[] | null = null;
  public isDraw: boolean = false;
  public drawReason: string | null = null;
  public movePhaseCount: number = 0;
  private stateCounts: Map<string, number> = new Map();
  private matchHistory: HistoryStep[] = [];
  public experience: AiExperienceMemory = new AiExperienceMemory();
  public robotNodes: Record<number, number | null> = { 1: null, 2: null, 3: null, 4: null, 5: null, 6: null };
  private busy: boolean = false;
  private timers: any[] = [];

  constructor(private emit: (event: WSServerEvent) => void) {}

  private canonicalStateKey(b: (number | null)[], turn: 1 | 2): string {
    return `${b.map((c) => (c === null ? '0' : String(c))).join('')}:${turn}`;
  }

  public clearTimers() {
    this.timers.forEach((t) => clearTimeout(t));
    this.timers = [];
    this.busy = false;
  }

  private schedule(fn: () => void, ms: number) {
    const t = setTimeout(fn, ms);
    this.timers.push(t);
  }

  public reset(mode?: GameMode, playerTeam?: 1 | 2, firstPlayer?: 1 | 2) {
    this.clearTimers();
    if (mode) this.mode = mode;
    if (playerTeam) this.playerTeam = playerTeam;
    if (firstPlayer) this.firstPlayer = firstPlayer;
    this.currentPlayer = this.firstPlayer;
    this.phase = 'drop';
    this.board = Array(9).fill(null);
    this.turnCount = 1;
    this.placedCount = { 1: 0, 2: 0 };
    this.winner = null;
    this.winningLine = null;
    this.isDraw = false;
    this.drawReason = null;
    this.movePhaseCount = 0;
    this.stateCounts.clear();
    this.matchHistory = [];
    this.robotNodes = { 1: null, 2: null, 3: null, 4: null, 5: null, 6: null };
    this.emit({ type: 'reset_game' });
    for (let id = 1; id <= 6; id++) {
      this.emit({ type: 'robot_status', robot_id: id, status: 'idle', position: 'BAY' });
    }
    this.snapshot();
    if (this.mode === 'pva' && this.currentPlayer !== this.playerTeam) {
      this.schedule(() => this.runAiTurn(), 450);
    }
  }

  public snapshot() {
    this.emit({
      type: 'game_state',
      mode: this.mode,
      phase: this.phase,
      current_player: this.currentPlayer,
      board: [...this.board],
      turn_count: this.turnCount,
      winner: this.winner,
      winning_line: this.winningLine,
      is_draw: this.isDraw,
      draw_reason: this.drawReason,
    });
  }

  private checkWin(b: (number | null)[]): { winner: 1 | 2 | null; line: number[] | null } {
    for (const line of WINNING_LINES) {
      const [a, c, d] = line;
      if (b[a] !== null && b[a] === b[c] && b[a] === b[d]) {
        return { winner: b[a] as 1 | 2, line };
      }
    }
    return { winner: null, line: null };
  }

  private bfsRoute(start: number, goal: number, blocked: Set<number>): number[] | null {
    if (start === goal) return [start];
    const queue: number[][] = [[start]];
    const visited = new Set<number>([start]);
    while (queue.length > 0) {
      const path = queue.shift()!;
      const curr = path[path.length - 1];
      for (const nxt of BOARD_NODES[curr].connectedNeighbors) {
        if (nxt === goal) return [...path, nxt];
        if (!visited.has(nxt) && !blocked.has(nxt)) {
          visited.add(nxt);
          queue.push([...path, nxt]);
        }
      }
    }
    return null;
  }

  private findEvasionChain(entryNode: number, targetNode: number): { robotId: number; from: number; to: number }[] {
    const occupiedMap = new Map<number, number>();
    for (let rid = 1; rid <= 6; rid++) {
      const n = this.robotNodes[rid];
      if (n !== null) occupiedMap.set(n, rid);
    }
    if (!occupiedMap.has(entryNode)) return [];

    const queue: number[][] = [[entryNode]];
    const visited = new Set<number>([entryNode]);
    let slidingPath: number[] | null = null;
    while (queue.length > 0) {
      const path = queue.shift()!;
      const curr = path[path.length - 1];
      if (!occupiedMap.has(curr) && curr !== targetNode) {
        slidingPath = path;
        break;
      }
      for (const nb of BOARD_NODES[curr].connectedNeighbors) {
        if (!visited.has(nb)) {
          visited.add(nb);
          queue.push([...path, nb]);
        }
      }
    }
    if (!slidingPath) return [];
    const steps: { robotId: number; from: number; to: number }[] = [];
    for (let i = slidingPath.length - 1; i > 0; i--) {
      const from = slidingPath[i - 1];
      const to = slidingPath[i];
      const rid = occupiedMap.get(from)!;
      steps.push({ robotId: rid, from, to });
      occupiedMap.set(to, rid);
      occupiedMap.delete(from);
    }
    return steps;
  }

  public executeMove(player: 1 | 2, robotId: number, fromNode: number | null, toNode: number) {
    if (this.busy || this.winner !== null || this.isDraw) return;
    if (player !== this.currentPlayer) {
      this.emit({ type: 'fault', robot_id: robotId, message: 'Chưa tới lượt của đội này' });
      return;
    }
    if (this.board[toNode] !== null) {
      this.emit({ type: 'fault', robot_id: robotId, message: 'Ô đích đã có xe khác' });
      return;
    }
    if (this.phase === 'drop') {
      if (fromNode !== null || this.robotNodes[robotId] !== null) {
        this.emit({ type: 'fault', robot_id: robotId, message: 'Giai đoạn đặt quân: hãy chọn xe trong bãi đỗ' });
        return;
      }
    } else {
      if (fromNode === null || this.robotNodes[robotId] !== fromNode) {
        this.emit({ type: 'fault', robot_id: robotId, message: 'Xe không nằm ở ô xuất phát' });
        return;
      }
      if (!BOARD_NODES[fromNode].connectedNeighbors.includes(toNode)) {
        this.emit({ type: 'fault', robot_id: robotId, message: 'Nước đi phải theo cạnh nối trực tiếp' });
        return;
      }
    }

    this.busy = true;
    let delayMs = 0;
    const evasionSteps = this.phase === 'drop' ? this.findEvasionChain(BAY_ENTRY_NODES[robotId], toNode) : [];

    // 1. Push blocking robots aside (BFS Stack Evasion)
    evasionSteps.forEach((step) => {
      this.schedule(() => {
        this.emit({
          type: 'evasion_step',
          action: 'clear_bay_entrance',
          robot_id: step.robotId,
          from_node: step.from,
          to_node: step.to,
        });
        this.emitMotion(step.robotId, step.from, step.to, [step.from, step.to], 500, true);
      }, delayMs);
      delayMs += 550;
    });

    // 2. Main robot motion
    this.schedule(() => {
      let nodePath: number[] = [];
      let waypoints: { x: number; y: number; label?: string }[] = [];
      if (fromNode === null) {
        const entry = BAY_ENTRY_NODES[robotId];
        const blocked = new Set<number>();
        for (let r = 1; r <= 6; r++) {
          if (r !== robotId && this.robotNodes[r] !== null) blocked.add(this.robotNodes[r]!);
        }
        evasionSteps.forEach((s) => {
          blocked.delete(s.from);
          blocked.add(s.to);
        });
        nodePath = this.bfsRoute(entry, toNode, blocked) || [entry, toNode];
        const bay = BAY_COORDS_MM[robotId];
        waypoints = [
          { x: bay.x, y: bay.y, label: `BAY-${robotId}` },
          ...nodePath.map((n) => ({ x: NODE_COORDS_MM[n].x, y: NODE_COORDS_MM[n].y, label: BOARD_NODES[n].label })),
        ];
      } else {
        nodePath = [fromNode, toNode];
        waypoints = nodePath.map((n) => ({
          x: NODE_COORDS_MM[n].x,
          y: NODE_COORDS_MM[n].y,
          label: BOARD_NODES[n].label,
        }));
      }

      const durationMs = Math.max(650, (waypoints.length - 1) * 420);
      this.emit({
        type: 'astar_result',
        planner: nodePath.length <= 2 ? 'direct_edge' : 'astar',
        start: fromNode ?? entryNodeFor(robotId),
        goal: toNode,
        path: nodePath,
        cost: (nodePath.length - 1) * 100,
        explored_count: nodePath.length,
        calc_ms: 1,
      });
      this.emit({
        type: 'move_start',
        robot_id: robotId,
        start: fromNode ?? `BAY-${robotId}`,
        goal: toNode,
        path: nodePath,
        waypoints,
        duration_ms: durationMs,
      });
      this.emit({ type: 'robot_status', robot_id: robotId, status: 'moving', position: 'MOVING' });
    }, delayMs);

    const mainMoveDuration = 750;
    delayMs += mainMoveDuration;

    // 3. Restore displaced robots in LIFO order
    [...evasionSteps].reverse().forEach((step) => {
      this.schedule(() => {
        this.emit({
          type: 'evasion_step',
          action: 'restore_blocking_robot',
          robot_id: step.robotId,
          from_node: step.to,
          to_node: step.from,
        });
        this.emitMotion(step.robotId, step.to, step.from, [step.to, step.from], 500, true);
      }, delayMs);
      delayMs += 550;
    });

    // 4. Commit logical board state
    this.schedule(() => {
      const boardBefore = [...this.board];
      const wasMovePhase = fromNode !== null;
      if (fromNode !== null) {
        this.board[fromNode] = null;
      } else {
        this.placedCount[player] += 1;
      }
      this.board[toNode] = player;
      this.robotNodes[robotId] = toNode;
      this.matchHistory.push({ boardBefore, player, from: fromNode, to: toNode });
      this.turnCount += 1;
      if (this.placedCount[1] >= 3 && this.placedCount[2] >= 3) {
        this.phase = 'move';
      }
      if (wasMovePhase) {
        this.movePhaseCount += 1;
      }

      const winCheck = this.checkWin(this.board);
      this.winner = winCheck.winner;
      this.winningLine = winCheck.line;
      if (!this.winner) {
        this.currentPlayer = this.currentPlayer === 1 ? 2 : 1;
        if (this.phase === 'move') {
          const stateKey = this.canonicalStateKey(this.board, this.currentPlayer);
          const repCount = (this.stateCounts.get(stateKey) ?? 0) + 1;
          this.stateCounts.set(stateKey, repCount);
          if (repCount >= 5) {
            this.isDraw = true;
            this.drawReason = 'fivefold_repetition';
            this.phase = 'game_over';
          } else if (this.movePhaseCount >= 50) {
            this.isDraw = true;
            this.drawReason = 'fifty_move_rule';
            this.phase = 'game_over';
          }
        }
      } else {
        this.phase = 'game_over';
      }

      this.emit({ type: 'robot_status', robot_id: robotId, status: 'arrived', position: String(toNode) });
      this.emit({
        type: 'move_complete',
        robot_id: robotId,
        goal: toNode,
        board: [...this.board],
      });

      if (this.winner || this.isDraw) {
        const aiPlayer: 1 | 2 = this.playerTeam === 1 ? 2 : 1;
        let aiLearned = false;
        if (this.mode === 'pva' && this.winner !== null) {
          this.experience.recordGame(this.matchHistory, this.winner, aiPlayer);
          aiLearned = this.winner !== aiPlayer;
        }
        this.emit({
          type: 'game_over',
          winner: this.winner,
          is_draw: this.isDraw,
          draw_reason: this.drawReason,
          winning_line: this.winningLine || [],
          board: [...this.board],
          ai_learned: aiLearned,
          losses_learned: this.experience.lossesLearned,
        });
      }
      this.snapshot();
      this.busy = false;

      if (!this.winner && !this.isDraw && this.mode === 'pva' && this.currentPlayer !== this.playerTeam) {
        this.schedule(() => this.runAiTurn(), 400);
      }
    }, delayMs);
  }

  private emitMotion(robotId: number, from: number, to: number, nodePath: number[], durationMs: number, aux: boolean) {
    this.emit({
      type: 'move_start',
      robot_id: robotId,
      start: from,
      goal: to,
      path: nodePath,
      waypoints: nodePath.map((n) => ({ x: NODE_COORDS_MM[n].x, y: NODE_COORDS_MM[n].y, label: BOARD_NODES[n].label })),
      duration_ms: durationMs,
    });
    this.schedule(() => {
      this.emit({ type: 'robot_status', robot_id: robotId, status: 'arrived', position: String(to) });
      this.emit({
        type: 'move_complete',
        robot_id: robotId,
        goal: to,
        board: [...this.board],
        auxiliary: aux,
      });
    }, durationMs - 40);
  }

  private runAiTurn() {
    if (this.winner !== null || this.isDraw || this.busy) return;
    const aiPlayer: 1 | 2 = this.playerTeam === 1 ? 2 : 1;
    if (this.currentPlayer !== aiPlayer) return;

    const isKnownTrap = this.experience.hasDangerState(this.board, aiPlayer);
    const searchDepth = isKnownTrap ? 10 : 8;
    this.emit({ type: 'ai_thinking', player: aiPlayer, depth: searchDepth });
    const t0 = performance.now();

    this.schedule(() => {
      const decision = this.chooseMinimaxMove(aiPlayer, searchDepth);
      if (!decision) return;
      const calcMs = Math.max(2, Math.round(performance.now() - t0));
      this.emit({
        type: 'ai_decision',
        robot_id: decision.robotId,
        from: decision.from,
        to: decision.to,
        depth: decision.depth,
        eval_score: decision.score,
        nodes_searched: decision.nodes,
        calc_ms: calcMs,
        used_experience: decision.usedExperience,
        losses_learned: this.experience.lossesLearned,
      });
      this.executeMove(aiPlayer, decision.robotId, decision.from, decision.to);
    }, 350);
  }

  private chooseMinimaxMove(
    aiPlayer: 1 | 2,
    maxDepth: number = 8,
  ): {
    robotId: number;
    from: number | null;
    to: number;
    score: number;
    nodes: number;
    depth: number;
    usedExperience: boolean;
  } | null {
    const humanPlayer: 1 | 2 = aiPlayer === 1 ? 2 : 1;
    let nodesSearched = 0;
    let usedExperience = this.experience.hasDangerState(this.board, aiPlayer);
    const effectiveDepth = usedExperience ? Math.max(maxDepth, 10) : maxDepth;

    // Transposition Table: key -> { score, depth, flag (0=EXACT, 1=LOWER, 2=UPPER) }
    const tt = new Map<string, { score: number; depth: number; flag: 0 | 1 | 2 }>();

    const boardKey = (b: (number | null)[], p: 1 | 2, placed: Record<1 | 2, number>): string => {
      let s = '';
      for (let i = 0; i < 9; i++) {
        s += b[i] === null ? '0' : String(b[i]);
      }
      return `${s}:${p}:${placed[1]}${placed[2]}`;
    };

    const genMoves = (b: (number | null)[], p: 1 | 2, placed: Record<1 | 2, number>) => {
      const moves: { from: number | null; to: number }[] = [];
      if (placed[p] < 3) {
        for (let i = 0; i < 9; i++) {
          if (b[i] === null) moves.push({ from: null, to: i });
        }
      } else {
        for (let i = 0; i < 9; i++) {
          if (b[i] === p) {
            for (const nb of BOARD_NODES[i].connectedNeighbors) {
              if (b[nb] === null) moves.push({ from: i, to: nb });
            }
          }
        }
      }
      return moves;
    };

    const evaluate = (b: (number | null)[]): number => {
      const w = this.checkWin(b).winner;
      if (w === aiPlayer) return 1000;
      if (w === humanPlayer) return -1000;

      let score = 0;
      // 1. Center node control (node 4 connects all 8 neighbors & 4 winning lines)
      if (b[4] === aiPlayer) score += 30;
      else if (b[4] === humanPlayer) score -= 30;

      // 2. Corner node control (0, 2, 6, 8 each have 3 connections & 3 winning lines)
      for (const corner of [0, 2, 6, 8]) {
        if (b[corner] === aiPlayer) score += 8;
        else if (b[corner] === humanPlayer) score -= 8;
      }

      // 3. Mobility (Độ cơ động) & Trapped-piece penalty (Phạt kẹt góc)
      let aiCount = 0;
      let huCount = 0;
      for (let i = 0; i < 9; i++) {
        const cell = b[i];
        if (cell === null) continue;
        let freeEdges = 0;
        const neighbors = BOARD_NODES[i].connectedNeighbors;
        for (let k = 0; k < neighbors.length; k++) {
          if (b[neighbors[k]] === null) freeEdges++;
        }
        if (cell === aiPlayer) {
          aiCount++;
          score += freeEdges * 5;
          if (freeEdges === 0) score -= 12;
        } else {
          huCount++;
          score -= freeEdges * 5;
          if (freeEdges === 0) score += 12;
        }
      }

      // 4. Two-in-a-row threats & Double-threat Fork (Thế gọng kìm)
      let aiThreats = 0;
      let huThreats = 0;
      for (const [a, c, d] of WINNING_LINES) {
        const ca = b[a];
        const cc = b[c];
        const cd = b[d];
        const aiCnt = (ca === aiPlayer ? 1 : 0) + (cc === aiPlayer ? 1 : 0) + (cd === aiPlayer ? 1 : 0);
        const huCnt = (ca === humanPlayer ? 1 : 0) + (cc === humanPlayer ? 1 : 0) + (cd === humanPlayer ? 1 : 0);
        if (aiCnt === 2 && huCnt === 0) {
          score += 60;
          aiThreats++;
        }
        if (huCnt === 2 && aiCnt === 0) {
          score -= 90;
          huThreats++;
        }
      }

      if (aiThreats >= 2) score += 80;
      if (huThreats >= 2) score -= 110;

      score += (aiCount - huCount) * 4;
      return score;
    };

    const orderMoves = (
      b: (number | null)[],
      p: 1 | 2,
      placed: Record<1 | 2, number>,
      candidates: { from: number | null; to: number }[],
    ) => {
      const entries = candidates.map((m) => {
        const nb = [...b];
        const np = { ...placed };
        if (m.from !== null) nb[m.from] = null;
        else np[p]++;
        nb[m.to] = p;
        const w = this.checkWin(nb).winner;
        const expBias = p === aiPlayer ? this.experience.getMoveBias(b, p, m.from, m.to) : 0;
        let priority: number;
        if (w === aiPlayer) priority = -20000;
        else if (w === humanPlayer) priority = 20000;
        else priority = -(evaluate(nb) + expBias);
        return { priority, move: m, nb, np, winner: w };
      });
      entries.sort((a, bEntry) => (p === aiPlayer ? a.priority - bEntry.priority : bEntry.priority - a.priority));
      return entries;
    };

    const minimax = (
      b: (number | null)[],
      p: 1 | 2,
      placed: Record<1 | 2, number>,
      depth: number,
      alpha: number,
      beta: number,
    ): number => {
      nodesSearched++;
      const w = this.checkWin(b).winner;
      if (w === aiPlayer) return 1000 + depth * 500;
      if (w === humanPlayer) return -1000 - depth * 500;
      if (depth === 0) return evaluate(b);

      const key = boardKey(b, p, placed);
      const cached = tt.get(key);
      if (cached && cached.depth >= depth) {
        if (cached.flag === 0) return cached.score;
        if (cached.flag === 1 && cached.score > alpha) alpha = cached.score;
        if (cached.flag === 2 && cached.score < beta) beta = cached.score;
        if (alpha >= beta) return cached.score;
      }

      const moves = genMoves(b, p, placed);
      if (moves.length === 0) {
        const leaf = evaluate(b);
        tt.set(key, { score: leaf, depth, flag: 0 });
        return leaf;
      }

      const alphaOrig = alpha;
      const betaOrig = beta;
      const ordered = orderMoves(b, p, placed, moves);

      let best: number;
      if (p === aiPlayer) {
        best = -999999;
        for (const entry of ordered) {
          const val = minimax(entry.nb, humanPlayer, entry.np, depth - 1, alpha, beta);
          if (val > best) best = val;
          if (best > alpha) alpha = best;
          if (beta <= alpha) break;
        }
      } else {
        best = 999999;
        for (const entry of ordered) {
          const val = minimax(entry.nb, aiPlayer, entry.np, depth - 1, alpha, beta);
          if (val < best) best = val;
          if (best < beta) beta = best;
          if (beta <= alpha) break;
        }
      }

      const flag: 0 | 1 | 2 = best <= alphaOrig ? 2 : best >= betaOrig ? 1 : 0;
      tt.set(key, { score: best, depth, flag });
      return best;
    };

    const rootMoves = genMoves(this.board, aiPlayer, this.placedCount);
    if (rootMoves.length === 0) return null;

    const orderedRoot = orderMoves(this.board, aiPlayer, this.placedCount, rootMoves);
    let bestMove = orderedRoot[0].move;
    let bestScore = -999999;

    for (const entry of orderedRoot) {
      const nextKey = this.canonicalStateKey(entry.nb, humanPlayer);
      const nextRep = (this.stateCounts.get(nextKey) ?? 0) + 1;
      const baseScore =
        entry.np[1] >= 3 && entry.np[2] >= 3 && nextRep >= 5
          ? 0
          : minimax(entry.nb, humanPlayer, entry.np, effectiveDepth - 1, -999999, 999999);
      const expBias = this.experience.getMoveBias(this.board, aiPlayer, entry.move.from, entry.move.to);
      if (expBias !== 0) usedExperience = true;
      const tieBreak = Math.abs(baseScore) >= 1000 ? Math.trunc(evaluate(entry.nb) / 4) : 0;
      const sc = baseScore + expBias + tieBreak;
      if (sc > bestScore) {
        bestScore = sc;
        bestMove = entry.move;
      }
    }

    // Match robot ID
    const teamRobots = aiPlayer === 1 ? [1, 2, 3] : [4, 5, 6];
    let chosenRobot = teamRobots[0];
    if (bestMove.from === null) {
      chosenRobot = teamRobots.find((rid) => this.robotNodes[rid] === null) ?? teamRobots[0];
    } else {
      chosenRobot = teamRobots.find((rid) => this.robotNodes[rid] === bestMove.from) ?? teamRobots[0];
    }

    return {
      robotId: chosenRobot,
      from: bestMove.from,
      to: bestMove.to,
      score: bestScore,
      nodes: nodesSearched,
      depth: effectiveDepth,
      usedExperience,
    };
  }
}

function entryNodeFor(robotId: number): number {
  return BAY_ENTRY_NODES[robotId] ?? 0;
}

class WebSocketService {
  private socket: WebSocket | null = null;
  private listeners: Set<EventListener> = new Set();
  public url: string = `ws://${window.location.hostname || '127.0.0.1'}:8765`;
  public isConnected: boolean = false;
  // Mặc định bật Chế độ Mô phỏng Demo để mở web lên là chơi & trình chiếu được ngay
  public isSimulated: boolean = true;
  private pendingActions: WSClientAction[] = [];
  private localSim: LocalSimulationEngine;

  // Telemetry state
  public telemetry: SystemTelemetry = {
    esp32Status: 'simulated',
    wifiStatus: 'connected',
    wifiSsid: 'PI3_ROBOT_ARENA',
    ipAddress: window.location.hostname || '192.168.66.107',
    rssi: -42,
    webSocketStatus: 'disconnected',
    cameraStatus: 'online',
    cameraFps: 18.4,
    espNowStatus: 'active',
    freeRtosState: 'running',
    freeHeapKb: 284,
    minHeapKb: 198,
    cpu0Usage: 28,
    cpu1Usage: 45,
    simulationMode: true,
  };

  public eventLogs: GameEventLog[] = [];
  public coordinatorPackets: CoordinatorPacketLog[] = [];
  public cameraBoard: (number | null)[] = Array(9).fill(null);
  public cameraRobotPoses: Record<string, CameraRobotPose> = {};
  public teamColors: TeamColors = { team1: '#00ffff', team2: '#f97316' };
  private simCoordSeq: number = 1;

  constructor() {
    this.localSim = new LocalSimulationEngine((ev) => this.broadcast(ev));
    this.addLog('info', "Khởi tạo hệ thống điều khiển Three Men's Morris (Raspberry Pi 3 & ESP32 Coordinator)");
    this.startTelemetryHeartbeat();
  }

  public addCoordinatorPacket(
    direction: 'TX' | 'RX',
    raw: string,
    packet: Record<string, unknown>,
    timestamp?: string,
  ) {
    const ts =
      timestamp ||
      new Date().toLocaleTimeString('vi-VN', { hour12: false, fractionalSecondDigits: 2 } as any);
    const entry: CoordinatorPacketLog = {
      id: Math.random().toString(36).substring(2, 9),
      direction,
      timestamp: ts,
      raw,
      packet,
    };
    this.coordinatorPackets.unshift(entry);
    if (this.coordinatorPackets.length > 120) {
      this.coordinatorPackets.pop();
    }
    this.addLog('espnow', `[UART0 ${direction}] ${raw}`, packet as EventPayload);
  }

  public addLog(
    type: GameEventLog['type'],
    message: string,
    payload?: EventPayload,
    verifyBadge?: GameEventLog['verifyBadge'],
  ) {
    const log: GameEventLog = {
      id: Math.random().toString(36).substring(2, 9),
      timestamp: new Date().toLocaleTimeString('vi-VN', { hour12: false, fractionalSecondDigits: 2 } as any),
      type,
      message,
      verifyBadge,
      payload,
    };
    this.eventLogs.unshift(log);
    if (this.eventLogs.length > 100) {
      this.eventLogs.pop();
    }
  }

  public subscribe(listener: EventListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  public broadcast(event: WSServerEvent) {
    this.listeners.forEach((listener) => {
      try {
        listener(event);
      } catch (err) {
        console.error('Error in WS subscriber listener:', err);
      }
    });
  }

  public connect(customUrl?: string) {
    if (customUrl) this.url = customUrl;

    if (this.socket && (this.socket.readyState === WebSocket.OPEN || this.socket.readyState === WebSocket.CONNECTING)) {
      return;
    }
    this.socket?.close();
    this.socket = null;

    try {
      this.telemetry.webSocketStatus = 'connecting';
      this.socket = new WebSocket(this.url);

      this.socket.onopen = () => {
        this.isConnected = true;
        this.telemetry.webSocketStatus = 'connected';
        this.telemetry.esp32Status = this.isSimulated ? 'simulated' : 'online';
        this.addLog(
          'info',
          `Đã kết nối WebSocket tới Pi backend (${this.isSimulated ? 'Chế độ Mô phỏng Demo' : 'Phần cứng Thực tế'}): ${this.url}`,
        );
        // Đồng bộ chế độ mô phỏng/thực tế xuống Pi ngay khi kết nối
        this.socket?.send(JSON.stringify({ type: 'set_simulation_mode', enabled: this.isSimulated }));
        const pendingActions = this.pendingActions.splice(0);
        pendingActions.forEach((action) => this.socket?.send(JSON.stringify(action)));
      };

      this.socket.onmessage = (event) => {
        try {
          const data: WSServerEvent = JSON.parse(event.data);
          if (data.type === 'coordinator_packet') {
            this.addCoordinatorPacket(data.direction, data.raw, data.packet, data.timestamp);
            this.broadcast(data);
            return;
          }
          if (data.type === 'camera_roi_state') {
            if (Array.isArray(data.camera_board) && data.camera_board.length === 9) {
              this.cameraBoard = [...data.camera_board];
            }
            if (data.robot_poses) {
              this.cameraRobotPoses = { ...data.robot_poses };
            }
            this.broadcast(data);
            return;
          }
          if (
            data.type === 'game_state' ||
            data.type === 'board_synced_from_camera' ||
            data.type === 'hardware_check_result' ||
            data.type === 'system_telemetry'
          ) {
            if (Array.isArray(data.camera_board) && data.camera_board.length === 9) {
              this.cameraBoard = [...data.camera_board];
            }
            if ('robot_poses' in data && data.robot_poses) {
              this.cameraRobotPoses = { ...data.robot_poses };
            }
            if (data.type === 'hardware_check_result') {
              if (typeof data.active_peers === 'number') this.telemetry.activePeers = data.active_peers;
              if (Array.isArray(data.online_ids)) this.telemetry.onlineIds = [...data.online_ids];
              if (Array.isArray(data.missing_ids)) this.telemetry.missingIds = [...data.missing_ids];
            }
            if (data.type === 'system_telemetry') {
              if (typeof data.camera_fps === 'number' && data.camera_fps > 0) this.telemetry.cameraFps = data.camera_fps;
              if (typeof data.espnow_active_peers === 'number') this.telemetry.activePeers = data.espnow_active_peers;
            }
          }
          if (data.type === 'system_info') {
            if (typeof data.free_heap === 'number' && data.free_heap > 0) {
              this.telemetry.freeHeapKb = Math.round(data.free_heap / 1024);
            }
            if (typeof data.active_peers === 'number') {
              this.telemetry.activePeers = data.active_peers;
            }
            if (Array.isArray(data.online_ids)) {
              this.telemetry.onlineIds = [...data.online_ids];
            }
            if (Array.isArray(data.missing_ids)) {
              this.telemetry.missingIds = [...data.missing_ids];
            }
          }
          if (data.type === 'team_color_applied') {
            const hex =
              data.hex ||
              `#${data.r.toString(16).padStart(2, '0')}${data.g.toString(16).padStart(2, '0')}${data.b
                .toString(16)
                .padStart(2, '0')}`;
            if (data.team === 1) this.teamColors.team1 = hex;
            else if (data.team === 2) this.teamColors.team2 = hex;
          }
          // Khi đang ở chế độ Mô phỏng Demo, bỏ qua các sự kiện bàn cờ từ backend thực
          // để tránh xung đột với LocalSimulationEngine (trừ kết quả hardware_check, team_color_applied, pong).
          if (
            this.isSimulated &&
            data.type !== 'hardware_check_result' &&
            data.type !== 'board_synced_from_camera' &&
            data.type !== 'team_color_applied' &&
            data.type !== 'led_applied' &&
            data.type !== 'pong'
          ) {
            return;
          }
          this.broadcast(data);
          if (data.type === 'waypoint_verified') {
            const camInfo =
              typeof data.cam_error_mm === 'number' ? ` | Δcam=${data.cam_error_mm.toFixed(1)}mm` : '';
            const odomInfo =
              typeof data.odom_error_mm === 'number' ? ` | Δodom=${data.odom_error_mm.toFixed(1)}mm` : '';
            const corrTag = data.corrected ? ' [sau vi hiệu chỉnh]' : '';
            this.addLog(
              data.status === 'VERIFY FAILED' ? 'warn' : 'verify',
              `[${data.status}] Xe #${data.robot_id} WP ${data.wp_index}/${data.wp_count - 1} đích=(${data.target_x_mm},${data.target_y_mm})mm${camInfo}${odomInfo}${corrTag}`,
              data as unknown as EventPayload,
              data.status,
            );
          } else if (data.type === 'transit_warning') {
            this.addLog(
              'warn',
              `[GIÁM SÁT DI CHUYỂN] Xe #${data.robot_id}: ${data.message}`,
              data as unknown as EventPayload,
            );
          } else if (data.type === 'robot_status' && data.status === 'moving' && typeof data.x_mm === 'number') {
            const yawStr = typeof data.yaw_rad === 'number' ? `, yaw=${data.yaw_rad.toFixed(2)}rad` : '';
            this.addLog(
              'move',
              `[MOVING] Xe #${data.robot_id} wp=${data.wp_index ?? '-'} pose=(${Math.round(data.x_mm)},${Math.round(data.y_mm ?? 0)})mm${yawStr}`,
              data as unknown as EventPayload,
            );
          } else {
            this.addLog('info', `WS RECV: [${data.type}]`, data as unknown as EventPayload);
          }
        } catch {
          this.addLog('warn', `WS RECV non-JSON: ${event.data}`);
        }
      };

      this.socket.onerror = () => {
        this.telemetry.webSocketStatus = 'disconnected';
        if (this.isSimulated) {
          this.addLog('info', 'Pi WebSocket chưa bật — sử dụng Engine Mô phỏng Demo trực tiếp trên trình duyệt.');
        } else {
          this.addLog('warn', `Lỗi kết nối WebSocket tới ${this.url}. Kiểm tra backend Pi 3.`);
        }
      };

      this.socket.onclose = () => {
        this.isConnected = false;
        this.telemetry.webSocketStatus = 'disconnected';
      };
    } catch {
      this.isConnected = false;
      this.telemetry.webSocketStatus = 'disconnected';
    }
  }

  public disconnect() {
    this.localSim.clearTimers();
    this.socket?.close();
    this.socket = null;
    this.pendingActions = [];
    this.isConnected = false;
    this.telemetry.webSocketStatus = 'disconnected';
  }

  public setSimulationMode(enabled: boolean) {
    this.isSimulated = enabled;
    this.telemetry.simulationMode = enabled;
    this.telemetry.esp32Status = enabled ? 'simulated' : (this.isConnected ? 'online' : 'offline');
    this.addLog('info', `Chế độ hoạt động: ${enabled ? 'MÔ PHỎNG DEMO (Web & AI Minimax)' : 'PHẦN CỨNG THỰC TẾ (Pi 3 + Coordinator + 6 Xe)'}`);
    if (this.socket && this.socket.readyState === WebSocket.OPEN) {
      this.socket.send(JSON.stringify({ type: 'set_simulation_mode', enabled }));
    }
  }

  private handleLocalSimulatedAction(action: WSClientAction) {
    if (action.type === 'join_game') {
      this.localSim.reset(action.mode, action.player_team, action.first_player);
    } else if (action.type === 'reset_game') {
      this.localSim.reset();
    } else if (action.type === 'select_move') {
      this.localSim.executeMove(action.player, action.robot_id, action.from_node, action.to_node);
    } else if (action.type === 'set_team_color') {
      const hex =
        action.hex ||
        `#${action.r.toString(16).padStart(2, '0')}${action.g.toString(16).padStart(2, '0')}${action.b
          .toString(16)
          .padStart(2, '0')}`;
      if (action.team === 1) this.teamColors.team1 = hex;
      else this.teamColors.team2 = hex;
      const robotIds = action.team === 1 ? [1, 2, 3] : [4, 5, 6];
      if (!this.isConnected) {
        robotIds.forEach((rid) => {
          const seq = this.simCoordSeq++;
          const txPkt = {
            payload: { robot_id: rid, r: action.r, g: action.g, b: action.b, brightness: action.brightness },
            seq,
            type: 'set_led',
            version: 1,
          };
          const rxPkt = { payload: { status: 'completed' }, seq, type: 'ack', version: 1 };
          this.addCoordinatorPacket('TX', JSON.stringify(txPkt), txPkt);
          this.addCoordinatorPacket('RX', JSON.stringify(rxPkt), rxPkt);
        });
      }
      this.broadcast({
        type: 'team_color_applied',
        team: action.team,
        r: action.r,
        g: action.g,
        b: action.b,
        brightness: action.brightness,
        hex,
        applied_robots: robotIds,
      });
    } else if (action.type === 'ping') {
      this.broadcast({ type: 'pong' });
    }
  }

  public send(action: WSClientAction) {
    this.addLog('info', `WS SEND: [${action.type}]`, action as unknown as EventPayload);

    // Luôn cập nhật màu LED đội tức thì và bắn lệnh xuống Pi 3 (nếu có kết nối hoặc mở kết nối)
    // để đổi màu LED thật trên 3 xe của đội ngay khi người dùng bấm chọn màu trên Web!
    if (action.type === 'set_team_color' || action.type === 'set_team_colors' || action.type === 'set_led') {
      if (action.type === 'set_team_color') {
        const hex =
          action.hex ||
          `#${action.r.toString(16).padStart(2, '0')}${action.g.toString(16).padStart(2, '0')}${action.b
            .toString(16)
            .padStart(2, '0')}`;
        if (action.team === 1) this.teamColors.team1 = hex;
        else this.teamColors.team2 = hex;
      }
      if (!this.socket || this.socket.readyState === WebSocket.CLOSED) {
        this.connect();
      }
      if (this.socket && this.socket.readyState === WebSocket.OPEN) {
        this.socket.send(JSON.stringify(action));
      } else if (this.socket && this.socket.readyState === WebSocket.CONNECTING) {
        this.pendingActions.push(action);
      }
      if (this.isSimulated) {
        this.handleLocalSimulatedAction(action);
      }
      return;
    }

    // Các lệnh đồng bộ Camera / kiểm tra phần cứng luôn ưu tiên đẩy xuống Pi 3
    if (
      action.type === 'hardware_check' ||
      action.type === 'get_camera_roi' ||
      action.type === 'sync_board_from_camera'
    ) {
      if (!this.socket || this.socket.readyState === WebSocket.CLOSED) {
        this.connect();
      }
      if (this.socket && this.socket.readyState === WebSocket.OPEN) {
        this.socket.send(JSON.stringify(action));
      } else if (this.socket && this.socket.readyState === WebSocket.CONNECTING) {
        this.pendingActions.push(action);
      } else {
        this.addLog('warn', `Không thể gửi [${action.type}]: WebSocket chưa kết nối tới Raspberry Pi 3.`);
      }
      return;
    }

    // Chế độ MÔ PHỎNG DEMO: chạy hoàn toàn độc lập trên LocalSimulationEngine
    if (this.isSimulated) {
      this.handleLocalSimulatedAction(action);
      return;
    }

    if (!this.socket || this.socket.readyState === WebSocket.CLOSED) {
      this.connect();
    }
    if (this.socket && this.socket.readyState === WebSocket.OPEN) {
      this.socket.send(JSON.stringify(action));
    } else if (this.socket && this.socket.readyState === WebSocket.CONNECTING) {
      this.pendingActions.push(action);
    } else {
      this.addLog('warn', `Không thể gửi [${action.type}]: WebSocket chưa kết nối tới Raspberry Pi 3.`);
    }
  }

  private startTelemetryHeartbeat() {
    setInterval(() => {
      if (this.isSimulated) {
        this.telemetry.cpu0Usage = Math.min(85, Math.max(15, this.telemetry.cpu0Usage + (Math.random() * 8 - 4)));
        this.telemetry.cpu1Usage = Math.min(95, Math.max(20, this.telemetry.cpu1Usage + (Math.random() * 10 - 5)));
        this.telemetry.freeHeapKb = Math.round(284 + Math.sin(Date.now() / 5000) * 12);
        this.telemetry.cameraFps = +(18.0 + Math.random() * 1.5).toFixed(1);
      }
    }, 2000);
  }
}

export const wsService = new WebSocketService();
