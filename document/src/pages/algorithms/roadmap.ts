import {AlgoSection, Localized} from "../../../types/global";

// 홈 카드가 쓰는 알고리즘 한 줄 소개. 페이지를 집필하면 여기에 함께 적는다
// (집필 전 planned 항목은 blurb 없이 제목만).
export interface AlgoBlurb {
    slug: string;
    blurb: Localized<string>;
}

export const ALGO_BLURBS: AlgoBlurb[] = [
    {
        slug: "prioritized_astar",
        blurb: {
            en: "Agents plan one at a time with space-time A*, treating the paths of earlier agents as moving obstacles. " +
                "Fast, but a bad order can leave later agents without a path.",
            ko: "agent를 한 대씩 space-time A*로 계획하고, 앞선 agent의 경로는 움직이는 장애물로 본다. " +
                "빠르지만 순서가 나쁘면 뒤의 agent가 경로를 찾지 못할 수 있다.",
        },
    },
    {
        slug: "push_and_swap",
        blurb: {
            en: "Each agent follows its shortest path and pushes blocking agents into empty cells. If pushing fails, the two " +
                "agents swap places. Nothing is reserved, and there are no parameters.",
            ko: "각 agent가 최단 경로를 따라가면서 길을 막는 agent를 빈 셀로 밀어낸다. 밀 수 없으면 두 agent의 자리를 " +
                "맞바꾼다. 경로를 예약하지 않고, 파라미터도 없다.",
        },
    },
    {
        slug: "push_and_rotate",
        blurb: {
            en: "Fixes the cases Push and Swap misses. It splits the map into subgraphs, derives a priority order and adds a " +
                "rotate operation. With at least two empty cells it finds a solution or reports that none exists.",
            ko: "Push and Swap이 풀지 못하는 경우를 보완한다. 맵을 subgraph로 나눠 처리 순서를 정하고 rotate 연산을 더한다. " +
                "빈 셀이 둘 이상이면 해를 찾거나, 해가 없다고 보고한다.",
        },
    },
    {
        slug: "joint_astar",
        blurb: {
            en: "Treats the positions of all k agents as one state and runs a single A* over that space. The result is " +
                "optimal, but the state space grows as |V|^k. A baseline for the other methods.",
            ko: "agent k대의 위치를 한 상태로 묶고 그 공간에서 A*를 한 번 돌린다. 최적해를 구하지만 상태 공간이 |V|^k로 " +
                "커진다. 다른 방법과 비교하는 baseline이다.",
        },
    },
    {
        slug: "cbs",
        blurb: {
            en: "Plans each agent separately and branches on a constraint whenever two paths conflict. The result is optimal, " +
                "and the cost depends mainly on how many conflicts there are.",
            ko: "agent를 따로 계획하고, 두 경로가 충돌할 때마다 constraint를 추가해 분기한다. 최적해를 구하며, 계산량은 주로 " +
                "conflict가 얼마나 많은지에 달려 있다.",
        },
    },
    {
        slug: "rhcr",
        blurb: {
            en: "Resolves only the collisions within the next w steps, executes h steps and replans from there. A small window " +
                "is cheaper per episode but can lead to worse solutions or deadlock.",
            ko: "앞으로 w스텝 안의 충돌만 해소하고, h스텝을 실행한 뒤 그 위치에서 다시 계획한다. window가 작으면 한 번의 계획은 " +
                "가벼워지지만 해가 나빠지거나 deadlock에 빠질 수 있다.",
        },
    },
    {
        slug: "ma_rrt_star",
        blurb: {
            en: "Grows a single RRT* over the joint states of all agents on a motion graph. Each sample is a " +
                "whole joint state, and rewiring lowers the path cost. Probabilistically complete and " +
                "asymptotically optimal, but the cost grows quickly with the number of agents.",
            ko: "motion graph 위에서 모든 agent의 joint 상태를 대상으로 RRT* 하나를 키운다. sample 하나가 joint 상태 " +
                "전체이고, rewiring으로 경로 비용을 줄인다. probabilistically complete하고 asymptotically optimal이지만 agent가 " +
                "늘면 비용이 빠르게 커진다.",
        },
    },
    {
        slug: "subdimensional_rrt",
        blurb: {
            en: "Each robot follows its own shortest-path policy until a collision occurs. The robots involved " +
                "then join a collision set and are steered by samples, so the search dimension grows only where " +
                "robots meet. Optimality is not guaranteed.",
            ko: "robot마다 자기 최단 경로 policy를 따르다가 충돌이 나면 관련된 robot들을 collision set에 넣고 " +
                "sample을 향해 움직인다. 탐색 차원은 robot들이 만나는 곳에서만 늘어난다. 최적성은 보장하지 않는다.",
        },
    },
    {
        slug: "drrt",
        blurb: {
            en: "Builds one PRM per robot and searches their tensor product with an RRT. The composite roadmap " +
                "is never built explicitly. A direction oracle picks the next neighbor instead. " +
                "Probabilistically complete, with no optimality guarantee.",
            ko: "robot마다 PRM을 하나씩 만들고 그 tensor product를 RRT로 탐색한다. composite roadmap은 명시적으로 " +
                "만들지 않고, direction oracle로 다음 이웃을 고른다. probabilistically complete하고 최적성은 보장하지 않는다.",
        },
    },
    {
        slug: "drrt_star",
        blurb: {
            en: "Searches the same implicit roadmap as dRRT and improves the path as it runs. It uses a " +
                "PRM*-style connection radius, shortest-path heuristics for guidance, rewiring and " +
                "branch-and-bound. Probabilistically complete and asymptotically optimal.",
            ko: "dRRT와 같은 implicit roadmap을 탐색하면서 경로를 계속 개선한다. PRM* 방식의 연결 반지름, 최단 경로 " +
                "heuristic, rewiring, branch-and-bound를 쓴다. probabilistically complete하고 asymptotically optimal이다.",
        },
    },
    {
        slug: "pibt",
        blurb: {
            en: "Agents choose only their next cell, in priority order. An agent in the way inherits the priority and has to " +
                "move, and if it cannot, the choice is undone. Fast even with many agents.",
            ko: "우선순위가 높은 agent부터 다음 셀만 정한다. 길을 막은 agent는 우선순위를 상속받아 비켜야 하고, 비킬 수 없으면 " +
                "선택을 취소한다. agent가 많아도 빠르다.",
        },
    },
    {
        slug: "winpibt",
        blurb: {
            en: "PIBT with a time window. Each agent reserves its path up to w steps ahead. w = 1 is similar to PIBT, and a " +
                "larger window becomes closer to prioritized planning.",
            ko: "PIBT에 time window를 더한 알고리즘이다. 각 agent가 최대 w스텝 앞까지 경로를 예약한다. w = 1이면 PIBT와 비슷하고, " +
                "window가 커질수록 prioritized planning에 가까워진다.",
        },
    },
    {
        slug: "mapf_post",
        blurb: {
            en: "Turns a collision-free discrete plan into an execution schedule. The order in which agents pass " +
                "shared cells becomes precedence constraints between safety markers, and solving a Simple Temporal " +
                "Network gives the earliest arrival times under each agent's velocity limit.",
            ko: "충돌 없는 이산 계획을 실행 스케줄로 바꾼다. 공유 셀을 지나는 순서를 safety marker 사이의 precedence " +
                "제약으로 옮기고, Simple Temporal Network를 풀어 agent별 속도 한계에 맞는 가장 이른 도착 시각을 구한다.",
        },
    },
    {
        slug: "db_cbs",
        blurb: {
            en: "CBS whose low level searches (cell, velocity) states with bounded acceleration. A discontinuity " +
                "bound sets how far consecutive motions may be discontinuous, and the planner repeats with a smaller " +
                "bound. Conflicts are checked only at whole steps, so swapping cells is allowed.",
            ko: "low level이 (cell, velocity) 상태를 탐색하는 CBS로, 가속에 한계가 있다. 이어지는 운동 사이에 " +
                "허용하는 discontinuity의 크기를 bound로 정하고, 이 bound를 줄여 가며 반복한다. 충돌은 정수 스텝에서만 " +
                "검사하므로 셀을 맞바꾸는 것은 허용된다.",
        },
    },
];

// 대분류 — 홈의 큰 섹션이자 사이드바 disclosure 단위. 첫 둘은 survey(Bui 2023)가
// planner 타입으로 나누는 그대로다: search-based(그래프 위 열거 탐색)와
// sampling-based(연속 configuration space의 sample 채취). 세 번째 섹션 decentralized는
// 분류 축이 한 칸 더 내려간다 — 오프라인 계획이라는 매개체 자체를 버리고 실행 시간의
// 스텝별 결정만 한다. 네 번째 섹션 kinodynamic은 속도 한계를 다룬다. MAPF-POST는
// 완성된 계획에 시각을 붙이고, db-CBS는 (cell, velocity) 상태를 탐색한다. 각 섹션 안의 알고리즘 배치는 항상 계보순 — search는 결합 축을
// 따라 decoupled → coupled → hybrid(CBS) → 그 hybrid가 시간축 자체로 접힌 자리(RHCR) 순서로 읽는다.
// 소스 코드 트리(python/mrmp/<section>/)와 configs(<section>/<slug>.yaml)도 이 구분을 따른다.
export const SECTIONS: Array<{
    key: AlgoSection;
    title: Localized<string>;
    desc: Localized<string>;
}> = [
    {
        key: "search",
        title: {en: "Search-Based Planning", ko: "Search-Based Planning"},
        desc: {
            en: "Agents share one graph and move in discrete steps (Multi-Agent Path Finding). The pages go from prioritized " +
                "planning and push-based rules to joint-space search, then to CBS and RHCR, which runs CBS on Windowed MAPF instances.",
            ko: "agent들이 그래프 하나를 공유하며 스텝 단위로 움직인다(Multi-Agent Path Finding). prioritized planning과 push 기반 " +
                "규칙에서 시작해 joint 공간 탐색을 거쳐 CBS와, 여기에 time window를 적용한 RHCR로 이어진다.",
        },
    },
    {
        key: "sampling",
        title: {en: "Sampling-Based Planning", ko: "Sampling-Based Planning"},
        desc: {
            en: "Plans by drawing samples instead of enumerating states. MA-RRT* grows one tree over the joint " +
                "state, sRRT raises the dimension only where robots collide, and dRRT and dRRT* search the product " +
                "of per-robot roadmaps without building it.",
            ko: "상태를 열거하는 대신 sample을 뽑아 계획한다. MA-RRT*는 joint 상태 위에 트리 하나를 키우고, sRRT는 " +
                "robot들이 충돌하는 곳에서만 차원을 올린다. dRRT와 dRRT*는 robot별 roadmap의 tensor product를 명시적으로 만들지 " +
                "않고 탐색한다.",
        },
    },
    {
        key: "decentralized",
        title: {en: "Decentralized Planning", ko: "Decentralized Planning"},
        desc: {
            en: "Agents decide their next moves during execution instead of computing complete paths first. PIBT decides one " +
                "step at a time using priority inheritance, and winPIBT extends it to a window of several steps.",
            ko: "전체 경로를 미리 계산하지 않고 실행 중에 다음 이동을 정한다. PIBT는 priority inheritance로 한 스텝씩 정하고, " +
                "winPIBT는 이를 여러 스텝의 window로 확장한다.",
        },
    },
    {
        key: "kinodynamic",
        title: {en: "Kinodynamic Planning", ko: "Kinodynamic Planning"},
        desc: {
            en: "Takes velocity and acceleration limits into account. MAPF-POST converts a discrete plan into a " +
                "schedule of arrival times, and db-CBS searches states that include velocity.",
            ko: "속도와 가속도 한계를 다룬다. MAPF-POST는 이산 계획을 도착 시각이 있는 스케줄로 바꾸고, db-CBS는 속도를 " +
                "포함한 상태를 탐색한다.",
        },
    },
];
