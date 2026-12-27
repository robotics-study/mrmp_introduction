import {Cell} from "../trace/types";

// 격자 MAPF 엔진들이 함께 쓰는 셀 연산.

export const cellEq = (a: Cell, b: Cell): boolean => a[0] === b[0] && a[1] === b[1];

// row-major 순서. python 튜플 비교와 같다.
export const cellLt = (a: Cell, b: Cell): boolean => a[0] !== b[0] ? a[0] < b[0] : a[1] < b[1];

export const cellKey = (c: Cell): string => `${c[0]},${c[1]}`;

export const manhattan = (a: Cell, b: Cell): number => Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]);

export const jointKey = (state: Cell[]): string => state.map(cellKey).join(";");

export const jointEq = (a: Cell[], b: Cell[]): boolean => a.every((c, i) => cellEq(c, b[i]));

// 경로가 끝난 agent는 마지막 셀에 머문다.
export const occupiedAt = (path: Cell[], t: number): Cell =>
    t < path.length ? path[t] : path[path.length - 1];

// 4-connected 자유 이웃. 순서는 python 구현과 같아야 tie-break가 일치한다.
export const freeNeighbors = (free: (c: Cell) => boolean, c: Cell): Cell[] => {
    const out: Cell[] = [];
    for (const [dr, dc] of [[-1, 0], [1, 0], [0, -1], [0, 1]]) {
        const n: Cell = [c[0] + dr, c[1] + dc];
        if (free(n)) out.push(n);
    }
    return out;
};

// goal에서 모든 free 셀까지의 정적 BFS 거리. 도달할 수 없는 셀은 key가 없다.
export const distancesTo = (free: (c: Cell) => boolean, goal: Cell): Map<string, number> => {
    const dist = new Map<string, number>([[cellKey(goal), 0]]);
    const queue: Cell[] = [goal];
    let head = 0;
    while (head < queue.length) {
        const c = queue[head++];
        for (const n of freeNeighbors(free, c)) {
            if (!dist.has(cellKey(n))) {
                dist.set(cellKey(n), dist.get(cellKey(c))! + 1);
                queue.push(n);
            }
        }
    }
    return dist;
};
