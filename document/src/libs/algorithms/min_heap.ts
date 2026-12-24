// 비교 함수를 받는 이진 최소 힙. python heapq와 pop 순서가 같으려면 less가 seq까지 비교해
// 동률을 남기지 않아야 한다.
export class MinHeap<T> {
    private readonly a: T[] = [];

    constructor(private readonly less: (x: T, y: T) => boolean) {}

    get size(): number { return this.a.length }

    push(n: T): void {
        const a = this.a;
        a.push(n);
        let i = a.length - 1;
        while (i > 0) {
            const p = (i - 1) >> 1;
            if (!this.less(a[i], a[p])) break;
            [a[i], a[p]] = [a[p], a[i]];
            i = p;
        }
    }

    pop(): T {
        const a = this.a;
        const top = a[0];
        const last = a.pop()!;
        if (a.length === 0) return top;
        a[0] = last;
        let i = 0;
        for (;;) {
            const l = 2 * i + 1, r = l + 1;
            let m = i;
            if (l < a.length && this.less(a[l], a[m])) m = l;
            if (r < a.length && this.less(a[r], a[m])) m = r;
            if (m === i) return top;
            [a[i], a[m]] = [a[m], a[i]];
            i = m;
        }
    }
}

// best-first 탐색 frontier의 순서: f가 작은 것, 같으면 먼저 넣은 것.
export const byFThenSeq = <T extends {f: number; seq: number}>(x: T, y: T): boolean =>
    x.f !== y.f ? x.f < y.f : x.seq < y.seq;

// constraint tree의 순서: cost가 작은 것, 같으면 먼저 넣은 것.
export const byCostThenSeq = <T extends {cost: number; seq: number}>(x: T, y: T): boolean =>
    x.cost !== y.cost ? x.cost < y.cost : x.seq < y.seq;
