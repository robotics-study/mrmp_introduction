import {Cell} from "../trace/types";
import {cellEq, cellKey, freeNeighbors} from "./cells";

// Push and Swap과 Push and Rotate가 함께 쓰는 상태와 기본 동작.

export type Move = [number, Cell, Cell];

export interface PushSim {
    // free 셀 판정. 맵 밖은 free 셀이 아니다.
    free: (c: Cell) => boolean;
    // 현재 assignment(agent index → 셀)과 목표 assignment.
    A: Cell[];
    T: Cell[];
    // 실행 기록. 이동마다 새 assignment가 붙고, 실패한 swap 시도를 되돌릴 때 잘린다.
    Pi: Cell[][];
    // 모든 BFS의 dequeue 총합. 이 알고리즘들은 탐색 frontier가 따로 없어 이 값을
    // expanded_nodes로 보고한다.
    expandedNodes: number;
}

export const neighborsOf = (sim: PushSim, c: Cell): Cell[] => freeNeighbors(sim.free, c);

// 셀을 점유한 agent의 index. 없으면 null.
export const occupant = (sim: PushSim, c: Cell): number | null => {
    for (let i = 0; i < sim.A.length; i++) if (cellEq(sim.A[i], c)) return i;
    return null;
};

// agent를 비어 있는 free 셀로 옮긴다. segment를 주면 되돌릴 수 있도록 거기에도 기록한다.
// 불변식이 깨졌으면 호출자의 버그이므로 던진다.
export const move = (sim: PushSim, segment: Move[] | null, agent: number, to: Cell): void => {
    const frm = sim.A[agent];
    if (cellEq(frm, to) || !sim.free(to) || occupant(sim, to) !== null) {
        throw new Error("push planner: move invariant violated");
    }
    sim.A[agent] = to;
    sim.Pi.push([...sim.A]);
    if (segment !== null) segment.push([agent, frm, to]);
};

interface BfsResult {
    // BFS가 방문한 순서. python은 dict의 삽입 순서로 대신한다.
    order: Cell[];
    parent: Map<string, Cell | null>;
}

// blocked를 피해 고정된 이웃 순서로 도는 BFS.
export const bfsParent = (sim: PushSim, start: Cell, blocked: Set<string>): BfsResult => {
    const res: BfsResult = {order: [], parent: new Map()};
    if (blocked.has(cellKey(start))) return res;
    res.order.push(start);
    res.parent.set(cellKey(start), null);
    let head = 0;
    while (head < res.order.length) {
        const c = res.order[head++];
        for (const n of neighborsOf(sim, c)) {
            if (res.parent.has(cellKey(n)) || blocked.has(cellKey(n))) continue;
            res.parent.set(cellKey(n), c);
            res.order.push(n);
        }
    }
    sim.expandedNodes += res.order.length;
    return res;
};

// blocked를 피하는 BFS 최단 경로. 도달할 수 없으면 null.
export const pathTo = (
    sim: PushSim, start: Cell, goal: Cell, blocked: Set<string> = new Set(),
): Cell[] | null => {
    const res = bfsParent(sim, start, blocked);
    if (!res.parent.has(cellKey(goal))) return null;
    const out: Cell[] = [];
    let cur: Cell | null = goal;
    while (cur !== null) {
        out.push(cur);
        cur = res.parent.get(cellKey(cur))!;
    }
    return out.reverse();
};
