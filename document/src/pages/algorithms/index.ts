import {lazy} from "react";
import {IAlgoData} from "../../../types/global";

// 알고리즘 메타데이터는 여기서만 관리한다. 콘텐츠 모듈은 lazy import로 분리해
// 홈/목록 화면에서는 불러오지 않는다 (초기 번들 축소).
// sections의 en/ko 문자열은 각 언어로 렌더된 본문 h2 헤딩과 정확히 일치해야
// 사이드바/TOC/검색 앵커(slug)가 맞는다.
// 배열 순서가 사이드바·pager의 진행 순서다 — 섹션별로 계보순: search 섹션은
// decoupled/priority 계열(Prioritized A* → Push and Swap → Push and Rotate — prioritized
// planning을 local primitive로 완성) → coupled(Joint-space A*, 모든 것의 baseline) → CBS,
// sampling 섹션은 coupled(joint 상태 motion tree) → subdimensional → implicit roadmap 순서,
// 세 번째 섹션 decentralized는 계획이라는 매개체를 버린 자리에서 시작하고,
// 네 번째 섹션 kinodynamic은 계획에 시간을 실어 되돌린다(MAPF-POST).
// 집필된 페이지만 멀티라인 리터럴로 올린다 (멀티라인 리터럴 규약 — prerender/sitemap이
// contents 있는 블록만 파싱한다). 콘텐츠 모듈은 pages/algorithms/<section>/<slug>.tsx.
const data: IAlgoData[] = [
    {
        slug: "prioritized_astar",
        title: {en: "Prioritized A*", ko: "Prioritized A*"},
        section: "search",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./search/prioritized_astar")),
        sections: [
            {en: "Prioritized Planning with Space-Time A*", ko: "Space-time A*를 이용한 prioritized planning"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // priority 계열의 완성 — 예약을 동결하지 않고 push/swap primitive로 끝난 agent를 치운다.
    // 파라미터 무의존 plan-and-repair이고, component당 빈 셀 ≥2이면 complete하다는 주장이
    // 격자에서 어떻게 무너지는지(폭 1 통로)가 후속 Push and Rotate의 출발점이다.
    {
        slug: "push_and_swap",
        title: {en: "Push and Swap", ko: "Push and Swap"},
        section: "search",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./search/push_and_swap")),
        sections: [
            {en: "The Push and Swap Operations", ko: "Push와 swap 연산"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // priority 계열이 판정 절차로 완성되는 지점 — free graph를 biconnected subgraph와
    // plank로 분해하고, swap은 degree ≥ 3 vertex에서 한다. 풀 수 없는 instance는 실패로 판정한다.
    {
        slug: "push_and_rotate",
        title: {en: "Push and Rotate", ko: "Push and Rotate"},
        section: "search",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./search/push_and_rotate")),
        sections: [
            {en: "Subgraph Decomposition and the Rotate Operation", ko: "Subgraph 분해와 rotate 연산"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {
        slug: "joint_astar",
        title: {en: "Joint-Space A*", ko: "Joint-Space A*"},
        section: "search",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./search/joint_astar")),
        sections: [
            {en: "The Joint State Space", ko: "Joint 상태 공간"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    {
        slug: "cbs",
        title: {en: "Conflict-Based Search", ko: "Conflict-Based Search"},
        section: "search",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./search/cbs")),
        sections: [
            {en: "The Constraint Tree", ko: "Constraint tree"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // window 달린 CBS를 매 갱신 주기 실제 위치에서 다시
    // 굴린다(Li et al., AAAI-21). w = ∞가 바로 위의 CBS이고, window를 좁히면 그 뒤의 충돌을 고려하지 않는다.
    {
        slug: "rhcr",
        title: {en: "Rolling-Horizon Collision Resolution", ko: "Rolling-Horizon Collision Resolution"},
        section: "search",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./search/rhcr")),
        sections: [
            {en: "Windowed MAPF and the Rolling Horizon", ko: "Windowed MAPF와 rolling horizon"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // --- sampling 섹션 — 집필 순서도 결합 축을 따른다: coupled → subdimensional →
    // implicit roadmap. 첫 회원 MA-RRT*는 논문 자체의 이산화(G-RRT*)로 DiscreteSpace
    // 위에서 구현됐다 — search 섹션과 같은 맵, 같은 비용 척도로 비교 가능하다.
    {
        slug: "ma_rrt_star",
        title: {en: "MA-RRT*", ko: "MA-RRT*"},
        section: "sampling",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./sampling/ma_rrt_star")),
        sections: [
            {en: "RRT* on the Joint State Space", ko: "Joint 상태 공간의 RRT*"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // joint 공간을 통째로 탐색하는 대신 individual policy를 먼저 세우고 충돌이 나는 곳에서만
    // 차원을 올린다. 격자에서는 BFS tree가 optimal individual policy가 된다.
    {
        slug: "subdimensional_rrt",
        title: {en: "sRRT", ko: "sRRT"},
        section: "sampling",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./sampling/subdimensional_rrt")),
        sections: [
            {en: "Individual Policies and Collision Sets", ko: "Individual policy와 collision set"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // 개별 PRM의 tensor product를 명시적으로 만들지 않고 탐색한다. 논문의 continuous 설정을
    // 따른다(저장소의 raster 위에 disc robot).
    {
        slug: "drrt",
        title: {en: "dRRT", ko: "dRRT"},
        section: "sampling",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./sampling/drrt")),
        sections: [
            {en: "The Implicit Composite Roadmap", ko: "Implicit composite roadmap"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // 같은 implicit roadmap 위의 informed asymptotically-optimal 후속 (Shome, Solovey,
    // Dobson, Halperin & Bekris 2020) — 계보상 dRRT의 다음 장. 개별 roadmap이 k-nearest에서
    // PRM* connection radius로 바뀌고, tree 탐색이 oracle growth + decoupled connector에서
    // cost-to-come rewiring + branch-and-bound + heuristic guidance로 바뀐다.
    {
        slug: "drrt_star",
        title: {en: "dRRT*", ko: "dRRT*"},
        section: "sampling",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./sampling/drrt_star")),
        sections: [
            {en: "Asymptotic Optimality on the Implicit Roadmap", ko: "Implicit roadmap에서의 asymptotic optimality"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // --- decentralized 섹션의 첫 회원 — 계획이라는 매개체 자체를 버린다. search 섹션이
    // 완성한 우선순위를 실행 중에 적용한다: 경로가 아니라 다음 칸을 정하고,
    // 점유자가 우선순위를 상속받는다 (Okumura, Machida, Défago & Tamura).
    {
        slug: "pibt",
        title: {en: "PIBT", ko: "PIBT"},
        section: "decentralized",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./decentralized/pibt")),
        sections: [
            {en: "Priority Inheritance and Backtracking", ko: "Priority inheritance와 backtracking"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // 같은 섹션의 두 번째 회원 — 스텝별 priority inheritance를 time window로 일반화한다. 각 agent가 provisional
    // space-time 경로를 w스텝씩 연장하고 우선순위 순서로 스텝을 하나씩 확보한다; w=1이면
    // PIBT와 비슷하고 window가 커지면 prioritized planning으로 가까워진다 (Okumura, Tamura & Défago).
    {
        slug: "winpibt",
        title: {en: "winPIBT", ko: "winPIBT"},
        section: "decentralized",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./decentralized/winpibt")),
        sections: [
            {en: "Priority Inheritance over a Time Window", ko: "Time window로 확장한 priority inheritance"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // --- kinodynamic 섹션. CBS의 이산 계획을 TPG → STN으로 바꿔 도착 시각이 있는 스케줄을
    // 만든다.
    {
        slug: "mapf_post",
        title: {en: "MAPF-POST", ko: "MAPF-POST"},
        section: "kinodynamic",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./kinodynamic/mapf_post")),
        sections: [
            {en: "Converting a MAPF Plan into an Execution Schedule", ko: "MAPF 계획을 실행 스케줄로 변환"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
    // CBS의 low-level이 (cell, velocity) 상태를 탐색하고 discontinuity bound를 줄여 가며 반복한다
    // (Moldagalieva, Ortiz-Haro, Toussaint & Hönig). 정수 스텝에서만 충돌을 검사하므로 swap은
    // 충돌이 아니고, 폭 1 통로도 풀린다.
    {
        slug: "db_cbs",
        title: {en: "db-CBS", ko: "db-CBS"},
        section: "kinodynamic",
        supportedExample: {python: true, "c++": true},
        contents: lazy(() => import("./kinodynamic/db_cbs")),
        sections: [
            {en: "Velocity in the Search State", ko: "속도를 포함한 탐색 상태"},
            {en: "Properties and Complexity", ko: "성질과 복잡도"},
            {en: "The Algorithm", ko: "알고리즘"},
            {en: "Worked Example", ko: "계산 예제"},
            {en: "Guarantees and Limitations", ko: "보장과 한계"},
            {en: "Demo", ko: "Demo"},
            {en: "Implementation", ko: "Implementation"},
            {en: "References", ko: "References"},
        ],
    },
];

export default data;
