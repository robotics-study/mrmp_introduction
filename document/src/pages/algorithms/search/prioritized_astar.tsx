import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runPrioritizedAStar} from "../../../libs/algorithms/prioritized_astar";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/search/prioritized_astar.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/search/prioritized_astar.hpp?raw";
import cppImpl from "../../../../../cpp/src/search/prioritized_astar.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 이 planner는 파라미터가 없다.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runPrioritizedAStar(map, tasks, {})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다.
const PRESETS: ScenarioPreset[] = [
    {name: "maze01_two", map: "maze01", agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]]},
    {name: "open01_cross", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
]

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const PrioritizedAStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A single-robot planner plans one robot on one map. With several robots, paths that are
                    optimal one by one collide with each other. The simplest way to keep using the
                    single-robot planner is to impose an <strong>order</strong>. The first agent plans as if it
                    were alone, and every later agent treats the finished paths as moving obstacles and routes
                    around them. Erdmann and Lozano-Pérez formulated this in 1987 as{" "}
                    <em>prioritized planning</em>. It is the starting point of the search-based planners on this
                    site and the representative decoupled method.
                </p>}
                ko={<p>
                    단일 로봇 planner는 로봇 한 대의 경로만 계획한다. 로봇이 여러 대면 각자에게 최적인 경로끼리
                    부딪힌다. 단일 로봇 planner를 그대로 쓰는 가장 간단한 방법은 <strong>순서</strong>를 정하는
                    것이다. 첫 agent는 혼자 있는 것처럼 계획하고, 뒤의 agent는 이미 완성된 경로를 움직이는
                    장애물로 보고 피해 간다. Erdmann과 Lozano-Pérez가 1987년에 이 방법을 정식화했고, 이를{" "}
                    <em>prioritized planning</em>이라 부른다. 이 사이트의 search 기반 planner 가운데
                    출발점이며, decoupled 방식의 대표다.
                </p>}
            />

            <h2>{t("Prioritized Planning with Space-Time A*", "Space-time A*를 이용한 prioritized planning")}</h2>
            <T
                en={<>
                    <p>
                        Once agent <InlineMath math="j"/> has finished planning, its path becomes a{" "}
                        <em>time-parameterized obstacle</em>. At every step <InlineMath math="t"/> it occupies
                        one cell, and after arriving it stands on its goal forever (stay-at-target):
                    </p>
                    <BlockMath math="O_j(t) \;=\; p_j\bigl[\min(t,\; T_j)\bigr], \qquad T_j = \operatorname{len}(p_j) - 1"/>
                    <Terms items={[
                        ["p_j", <>Finished space-time path of agent <InlineMath math="j"/>. <InlineMath math="p_j[t]"/> is the cell it occupies at time <InlineMath math="t"/></>],
                        ["T_j", <>Arrival time, i.e. the number of steps in the path. The agent stays on its goal after this step, so the occupancy continues past the end of the path</>],
                        ["O_j(t)", <>Cell occupied by agent <InlineMath math="j"/> at time <InlineMath math="t"/>. Later agents must avoid it</>],
                    ]}/>
                    <p>
                        With these reservations the multi-agent problem reduces to{" "}
                        <em>one single-robot search per agent</em>. The state is a space-time pair{" "}
                        <InlineMath math="(c, t)"/> of cell and timestep. Every action (four moves plus
                        wait) costs one step, so <InlineMath math="g = t"/>, and the heuristic is Manhattan
                        distance. The search is ordinary A* on a grid × time lattice, known as{" "}
                        <em>space-time A*</em> (Silver, 2005). The occupied pairs{" "}
                        <InlineMath math="(O_j(t), t)"/> form the <em>reservation table</em>. A successor is legal
                        for agent <InlineMath math="i"/> if it conflicts with no earlier agent:
                    </p>
                    <BlockMath math="\begin{aligned} (c, t) \to (c', t+1) \iff {}& c' \in N(c) \cup \{c\} \\ {}\wedge\;{}& \forall j < i:\; O_j(t+1) \ne c' \;\wedge\; \neg\bigl(O_j(t) = c' \wedge O_j(t+1) = c\bigr) \end{aligned}"/>
                    <Terms items={[
                        ["(c, t)", <>new term: search state, cell <InlineMath math="c"/> at time step <InlineMath math="t"/></>],
                        ["c'", <>new term: cell after the step</>],
                        ["N(c)", <>new term: free cells adjacent to <InlineMath math="c"/>. Adding <InlineMath math="c"/> itself allows waiting</>],
                        ["i,\\; j", <>agent being planned, and an agent planned before it</>],
                        ["O_j(t)", <>cell occupied by agent <InlineMath math="j"/> at time <InlineMath math="t"/>. The second condition excludes vertex conflicts, the third edge conflicts</>],
                    ]}/>
                    <p>
                        Waiting is what makes time necessary in the state. In a static map a shortest path never visits a
                        cell twice, so the cell alone is enough. Here the same cell can be blocked at step 3 and free at
                        step 4, and an agent may have to stand still or return to a cell. Reaching the goal is not enough
                        either. The agent must be able to <em>stay</em> there, so <InlineMath math="(g_i, t)"/> is
                        accepted only if <InlineMath math="O_j(t') \ne g_i"/> for all <InlineMath math="t' \ge t"/>.
                    </p>
                    <p>
                        In this implementation the priority is the agent index. Agent 0 plans against the static
                        map only, agent 1 reserves agent 0's finished path, and so on. The order is fixed before
                        planning starts, so the same input always gives the same result.
                    </p>
                </>}
                ko={<>
                    <p>
                        agent <InlineMath math="j"/>가 계획을 마치면 그 경로는 뒤의 agent에게{" "}
                        <em>시간에 따라 움직이는 장애물</em>이 된다. 매 스텝 <InlineMath math="t"/>에 셀 하나를
                        차지하고, 도착한 뒤에는 goal에 계속 서 있다 (stay-at-target):
                    </p>
                    <BlockMath math="O_j(t) \;=\; p_j\bigl[\min(t,\; T_j)\bigr], \qquad T_j = \operatorname{len}(p_j) - 1"/>
                    <Terms items={[
                        ["p_j", <>agent <InlineMath math="j"/>의 완성된 space-time 경로. <InlineMath math="p_j[t]"/>는 시각 <InlineMath math="t"/>에 차지하는 셀</>],
                        ["T_j", <>도착 시각, 즉 경로의 스텝 수. 그 뒤에도 agent는 goal에 서 있으므로 경로가 끝난 다음에도 점유는 계속된다</>],
                        ["O_j(t)", <>시각 <InlineMath math="t"/>에 agent <InlineMath math="j"/>가 점유하는 셀. 뒤의 agent는 이 셀을 피해야 한다</>],
                    ]}/>
                    <p>
                        이렇게 예약을 두면 multi-agent 문제는 <em>agent마다 한 번씩 하는 단일 로봇 탐색</em>으로
                        줄어든다. 상태는 셀과 시각의 쌍 <InlineMath math="(c, t)"/>이다. 모든 행동(4방향 이동과
                        대기)의 비용이 한 스텝이므로 항상 <InlineMath math="g = t"/>이고, heuristic은 Manhattan
                        거리다. 탐색 자체는 격자 × 시간 위에서 도는 보통의 A*이며 <em>space-time A*</em>라 부른다(Silver,
                        2005). 점유된 쌍 <InlineMath math="(O_j(t), t)"/>를 모은 것이 <em>reservation table</em>이다. agent{" "}
                        <InlineMath math="i"/>의 successor는 앞선 어떤 agent와도 충돌하지 않을 때만 허용된다.
                    </p>
                    <BlockMath math="\begin{aligned} (c, t) \to (c', t+1) \iff {}& c' \in N(c) \cup \{c\} \\ {}\wedge\;{}& \forall j < i:\; O_j(t+1) \ne c' \;\wedge\; \neg\bigl(O_j(t) = c' \wedge O_j(t+1) = c\bigr) \end{aligned}"/>
                    <Terms items={[
                        ["(c, t)", <>새로 추가된 항. 탐색 상태. time step <InlineMath math="t"/>에 셀 <InlineMath math="c"/>에 있다는 뜻이다</>],
                        ["c'", <>새로 추가된 항. 스텝이 끝난 뒤의 셀</>],
                        ["N(c)", <>새로 추가된 항. <InlineMath math="c"/>에 인접한 free 셀의 집합. <InlineMath math="c"/> 자신을 더하면 대기가 허용된다</>],
                        ["i,\\; j", <>지금 계획하는 agent와 그보다 먼저 계획한 agent</>],
                        ["O_j(t)", <>시각 <InlineMath math="t"/>에 agent <InlineMath math="j"/>가 점유하는 셀. 두 번째 조건이 vertex conflict를, 세 번째 조건이 edge conflict를 막는다</>],
                    ]}/>
                    <p>
                        상태에 시각이 필요한 이유는 대기 때문이다. 정적 지도의 최단 경로는 같은 셀을 두 번 지나지 않으므로 셀만으로
                        충분하다. 여기서는 같은 셀이 스텝 3에는 막혀 있고 스텝 4에는 비어 있을 수 있어서, agent가 멈춰 서거나 지나온
                        셀로 돌아가야 할 때가 있다. goal에 닿는 것만으로는 부족하고 그곳에 계속 <em>머물</em> 수 있어야 한다. 그래서{" "}
                        <InlineMath math="(g_i, t)"/>는 모든 <InlineMath math="t' \ge t"/>에서{" "}
                        <InlineMath math="O_j(t') \ne g_i"/>일 때만 받아들인다.
                    </p>
                    <p>
                        여기서는 agent index를 우선순위로 쓴다. agent 0은 정적 지도만 보고 계획하고, agent 1은
                        agent 0의 경로를 예약으로 두고 계획하며, 그 뒤도 같은 식이다. 순서는 계획을 시작하기 전에
                        고정되므로 같은 입력에는 항상 같은 결과가 나온다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Individually optimal.</strong> Each agent's path is a{" "}
                            <em>shortest</em> feasible space-time path against the fixed reservations
                            of its predecessors. The sub-search is plain, unweighted A*.
                        </li>
                        <li>
                            <strong>Not jointly optimal.</strong> The joint plan can cost more than the
                            optimum because an earlier agent never detours to help a later one.
                        </li>
                        <li>
                            <strong>Not complete.</strong> A fixed order can leave a later agent without a path even
                            when a joint plan exists, for example when an earlier path blocks the only
                            pocket. The planner then returns{" "}
                            <InlineMath math="\text{success} = \text{false}"/>.
                        </li>
                        <li>
                            <strong>Cost:</strong> one A* per agent over at most{" "}
                            <InlineMath math="|V| \times T"/> space-time states, with{" "}
                            <InlineMath math="T"/> bounded by the finite-horizon argument below. The number of
                            searches is linear in the number of agents, so the exponential{" "}
                            <InlineMath math="|V|^k"/> joint space never appears. Joint optimality and
                            completeness are given up in return.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>Individually optimal.</strong> 각 agent의 경로는 앞선 agent들의
                            예약이 고정되어 있을 때 가능한 <em>최단</em> space-time 경로다. 하위 탐색은 unweighted
                            보통의 A*다.
                        </li>
                        <li>
                            <strong>joint 최적은 아님.</strong> 앞선 agent는 뒤의 agent를 위해 돌아가지 않으므로
                            전체 비용이 최적보다 클 수 있다.
                        </li>
                        <li>
                            <strong>incomplete (not complete).</strong> joint 계획이 존재해도 고정된 순서 때문에 뒤의
                            agent가 경로를 찾지 못할 수 있다. 앞선 경로가 하나뿐인 pocket을 막는 경우가 그렇다. 이때 planner는{" "}
                            <InlineMath math="\text{success} = \text{false}"/>를 반환한다.
                        </li>
                        <li>
                            <strong>비용:</strong> agent마다 A*를 한 번 돌린다. space-time 상태는 최대{" "}
                            <InlineMath math="|V| \times T"/>개이고, <InlineMath math="T"/>의 상한은 아래의 유한
                            horizon 보조정리에서 나온다. 탐색 횟수가 agent 수에 선형이므로 지수적으로 커지는
                            joint 공간 <InlineMath math="|V|^k"/>는 나타나지 않는다. 그 대신 joint 최적성과 completeness를
                            포기한다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The procedure is one loop over agents, with an ordinary A* on the space-time lattice inside
                    each iteration. The other agents affect only which successors <em>exist</em>. The search
                    itself is unchanged.
                </p>}
                ko={<p>
                    절차는 agent를 차례로 도는 루프 하나이고, 각 반복에서 space-time 격자 위의 A*를 돌린다. 다른
                    agent는 어떤 successor가 <em>존재하는지</em>에만 영향을 준다. 탐색 방법은 단일 로봇일 때와
                    같다.
                </p>}
            />
            <Pseudocode code={`for each agent i in index order (priority = index):                     # 1
    if some reserved path occupies start_i at t = 0: return failure   # 2
    R ← flood_fill(free cells reachable from start_i)                 # 3
    if goal_i ∉ R: return failure                                     # 4
    horizon ← max_j (len(p_j) − 1) + |R|                              # 5
    OPEN ← min-heap keyed by (f, push-seq); push (h(start), seq₀)     # 6
    while OPEN not empty:                                             # 7
        (cell, t) ← pop_min; expanded += 1
        if cell = goal and no reservation visits goal at any step ≥ t:
            return reconstruct(parent)                                # 8
        if t = horizon: skip expansion
        for succ in fixed order up/down/left/right/wait:              # 9
            blocked if O_j(t+1) = succ  or  (O_j(t) = succ ∧ O_j(t+1) = cell)
            push (t+1 + h(succ), next seq) — each state exactly once  # 10`}
            />
            <T
                en={<ol>
                    <li>Agents are planned in index order. Earlier paths become reservations, and the
                        priority is never changed during the run.</li>
                    <li>If an earlier path stands on this agent's start at{" "}
                        <InlineMath math="t=0"/>, the conflict cannot be avoided by any move, so the planner
                        returns failure.</li>
                    <li>A flood fill over free cells detects static unreachability up front. Its size is used
                        for the horizon bound in step 5.</li>
                    <li>If the goal isn't statically reachable there is nothing to search.</li>
                    <li>The time axis has to be made finite. Once every earlier agent has reached its goal
                        (after <InlineMath math="\max_j T_j"/>), simple static paths suffice, so no
                        minimal feasible plan needs states beyond{" "}
                        <InlineMath math="\max_j T_j + |R|"/>.</li>
                    <li>The frontier is a min-heap on <InlineMath math="(f, \text{seq})"/> with{" "}
                        <InlineMath math="f = t + h"/>. Ties are broken by push order.</li>
                    <li>Every pop is an expansion. Since <InlineMath math="g = t"/>, the cost of a discovered
                        state never improves, so each state is pushed once and neither relaxation nor lazy
                        deletion is needed.</li>
                    <li>Popping the goal isn't enough. Under stay-at-target semantics the finished agent
                        occupies its goal forever, so the pop counts only when no earlier path visits the
                        goal at any step ≥ <InlineMath math="t"/>.</li>
                    <li>Successors are generated in a fixed order (up/down/left/right, then wait), which
                        keeps the result deterministic.</li>
                    <li>A move into <InlineMath math="c'"/> at step <InlineMath math="t+1"/> is legal only
                        if no reservation occupies <InlineMath math="c'"/> at{" "}
                        <InlineMath math="t+1"/> (vertex conflict) and none swaps it with the current cell across
                        that step (edge conflict). Each surviving state is pushed once.</li>
                </ol>}
                ko={<ol>
                    <li>agent는 index 순서로 계획한다. 앞선 경로는 예약이 되고, 우선순위는 실행 도중에 바뀌지
                        않는다.</li>
                    <li><InlineMath math="t=0"/>에 앞선 경로가 이 agent의 시작 셀 위에 있으면 어떤 이동으로도
                        충돌을 피할 수 없으므로 실패를 반환한다.</li>
                    <li>free 셀에 flood fill을 돌려 정적으로 도달할 수 없는 경우를 먼저 걸러낸다. 이때 얻은 크기는
                        5단계의 horizon 상한에 쓴다.</li>
                    <li>goal에 정적으로 도달할 수 없으면 탐색하지 않는다.</li>
                    <li>시간축을 유한하게 만들어야 한다. 앞선 agent가 모두 도착한 뒤(<InlineMath math="\max_j T_j"/> 이후)에는
                        단순한 정적 경로만 고려해도 충분하므로, 최소 길이의 feasible 계획은{" "}
                        <InlineMath math="\max_j T_j + |R|"/>를 넘는 상태를 쓰지 않는다.</li>
                    <li>frontier는 <InlineMath math="(f, \text{seq})"/> 기준 min-heap이고{" "}
                        <InlineMath math="f = t + h"/>다. 동률은 push 순서로 깬다.</li>
                    <li>pop이 곧 확장이다. <InlineMath math="g = t"/>이므로 한번 발견한 상태의 비용은 더 나아지지
                        않는다. 그래서 상태마다 한 번만 push하며 relaxation도 lazy deletion도 필요 없다.</li>
                    <li>goal을 pop했다고 바로 끝나지 않는다. stay-at-target이므로 도착한 agent는 goal을 계속
                        점유한다. 따라서 앞선 경로가 시각 ≥ <InlineMath math="t"/>에 goal을 방문하지 않을 때만 그
                        pop을 받아들인다.</li>
                    <li>successor는 고정 순서(up/down/left/right, 마지막에 wait)로 생성한다. 결과를 결정론적으로
                        만들기 위해서다.</li>
                    <li><InlineMath math="t+1"/>에 <InlineMath math="c'"/>로 가는 이동은 어떤 예약도{" "}
                        <InlineMath math="c'"/>를 <InlineMath math="t+1"/>에 점유하지 않고(vertex conflict), 현재
                        셀과 맞바꾸지도 않을 때(edge conflict)만 허용된다. 남은 상태는 한 번씩 push한다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <h3>The order decides whether a solution is found</h3>
                    <p>
                        Take a corridor of three cells, L = (0,0), C = (0,1), R = (0,2), and one cell B = (1,1) below C. One
                        agent goes from B to C, the other from L to R. The second agent has to pass through C, which is the
                        goal of the first.
                    </p>
                    <table>
                        <thead><tr><th>Planned first</th><th>Path of the first</th><th>Search of the second</th><th>Result</th></tr></thead>
                        <tbody>
                        <tr><td>B → C</td><td>B, C (<InlineMath math="T=1"/>)</td><td>C is reserved at every <InlineMath math="t \ge 1"/>, so L is the only cell it can occupy. The states (L, 0) … (L, 5) are expanded up to the horizon <InlineMath math="1 + 4 = 5"/></td><td>failure</td></tr>
                        <tr><td>L → R</td><td>L, C, R (<InlineMath math="T=2"/>)</td><td>C is reserved only at <InlineMath math="t = 1"/>. The agent waits at B and enters C at <InlineMath math="t = 2"/>, when the other leaves it</td><td>cost 2 + 2 = 4</td></tr>
                        </tbody>
                    </table>
                    <p>
                        This instance has the minimum size. An exhaustive check of all two-agent instances on connected grids with
                        at most three free cells found none in which one order fails and the other succeeds. The four-cell
                        graph also contains an instance on which <em>every</em> order fails. If the agents at L and R want to
                        exchange places, the first one reserves C at step 1 and its goal from step 2 on. The other agent is
                        confined to its start cell, which the first agent enters at step 2. By symmetry the opposite order fails
                        too. A solution of cost 7 exists: one agent steps aside into B, and that is a detour that an agent
                        planned first never makes.
                    </p>
                    <h3>The order also decides the cost</h3>
                    <p>
                        On an open 3×3 grid let agent 0 go from (2,2) to (1,0), agent 1 from (1,2) to (0,0), and agent 2 from
                        (0,2) to (2,0). The shortest paths have lengths 3, 3 and 4. Running the planner with all six orders gives:
                    </p>
                    <table>
                        <thead><tr><th>Order</th><th>(0,1,2)</th><th>(0,2,1)</th><th>(1,0,2)</th><th>(1,2,0)</th><th>(2,0,1)</th><th>(2,1,0)</th></tr></thead>
                        <tbody>
                        <tr><td>Sum of costs</td><td>failure</td><td>11</td><td>failure</td><td>10</td><td>10</td><td>10</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The optimum is 10, the sum of the shortest lengths. The order (0,1,2) fails as follows. Agent 0 takes (2,2),
                        (1,2), (1,1), (1,0) and agent 1 follows (1,2), (0,2), (0,1), (0,0). Both choices are shortest paths, and
                        the planner has no reason to prefer others. Agent 2 is then driven out of its corner:
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="t"/></th><th>Agent 0</th><th>Agent 1</th><th>Cells agent 2 can occupy</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>(2,2)</td><td>(1,2)</td><td>(0,2)</td></tr>
                        <tr><td>1</td><td>(1,2)</td><td>(0,2)</td><td>(0,1). The other neighbor (1,2) and its own cell are taken</td></tr>
                        <tr><td>2</td><td>(1,1)</td><td>(0,1)</td><td>(0,0). Going back to (0,2) would swap with agent 1</td></tr>
                        <tr><td>3</td><td>(1,0)</td><td>(0,0)</td><td>none. (1,0) is taken, and (0,1) would again be a swap</td></tr>
                        </tbody>
                    </table>
                </>}
                ko={<>
                    <h3>순서에 따라 풀리기도 하고 실패하기도 한다</h3>
                    <p>
                        세 셀 L = (0,0), C = (0,1), R = (0,2)로 된 통로가 있고 C 아래에 셀 B = (1,1)이 하나 있다. 한 agent는 B에서
                        C로, 다른 agent는 L에서 R로 간다. 두 번째 agent는 첫 번째 agent의 goal인 C를 지나야 한다.
                    </p>
                    <table>
                        <thead><tr><th>먼저 계획</th><th>첫 agent의 경로</th><th>둘째 agent의 탐색</th><th>결과</th></tr></thead>
                        <tbody>
                        <tr><td>B → C</td><td>B, C (<InlineMath math="T=1"/>)</td><td>모든 <InlineMath math="t \ge 1"/>에서 C가 예약되어 있으므로 L에만 있을 수 있다. horizon <InlineMath math="1 + 4 = 5"/>까지 (L, 0) … (L, 5)를 확장한다</td><td>실패</td></tr>
                        <tr><td>L → R</td><td>L, C, R (<InlineMath math="T=2"/>)</td><td>C는 <InlineMath math="t = 1"/>에만 예약되어 있다. B에서 기다렸다가 상대가 C를 떠나는 <InlineMath math="t = 2"/>에 들어간다</td><td>비용 2 + 2 = 4</td></tr>
                        </tbody>
                    </table>
                    <p>
                        이보다 작은 예는 없다. free 셀이 셋 이하인 연결된 격자에서 agent 두 대의 instance를 모두 확인한 결과, 한 순서는
                        실패하고 다른 순서는 성공하는 경우가 없었다. 같은 네 셀 그래프에는 <em>모든</em> 순서가 실패하는 instance도
                        있다. L과 R의 agent가 자리를 바꾸려 하면, 먼저 계획한 쪽이 스텝 1에 C를, 스텝 2부터는 goal을 예약한다. 다른
                        agent는 자기 start를 벗어날 수 없는데 스텝 2에 상대가 그 셀로 들어온다. 대칭이므로 순서를 바꿔도 실패한다.
                        한쪽이 B로 비켜 주는 비용 7의 해가 있지만, 먼저 계획하는 agent는 이런 우회를 하지 않는다.
                    </p>
                    <h3>비용도 순서에 따라 달라진다</h3>
                    <p>
                        3×3 빈 격자에서 agent 0은 (2,2)에서 (1,0)으로, agent 1은 (1,2)에서 (0,0)으로, agent 2는 (0,2)에서 (2,0)으로
                        간다. 최단 경로의 길이는 각각 3, 3, 4다. 여섯 가지 순서로 planner를 실행한 결과는 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>순서</th><th>(0,1,2)</th><th>(0,2,1)</th><th>(1,0,2)</th><th>(1,2,0)</th><th>(2,0,1)</th><th>(2,1,0)</th></tr></thead>
                        <tbody>
                        <tr><td>Sum of costs</td><td>실패</td><td>11</td><td>실패</td><td>10</td><td>10</td><td>10</td></tr>
                        </tbody>
                    </table>
                    <p>
                        최적 비용은 최단 경로 길이의 합인 10이다. 순서 (0,1,2)가 실패하는 과정은 이렇다. agent 0은 (2,2), (1,2), (1,1),
                        (1,0)으로 가고 agent 1은 (1,2), (0,2), (0,1), (0,0)으로 간다. 둘 다 최단 경로이므로 planner가 다른 경로를 고를
                        이유가 없다. 그 결과 agent 2는 구석에서 밀려난다.
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="t"/></th><th>Agent 0</th><th>Agent 1</th><th>Agent 2가 있을 수 있는 셀</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>(2,2)</td><td>(1,2)</td><td>(0,2)</td></tr>
                        <tr><td>1</td><td>(1,2)</td><td>(0,2)</td><td>(0,1). 다른 이웃 (1,2)와 제자리는 모두 점유된다</td></tr>
                        <tr><td>2</td><td>(1,1)</td><td>(0,1)</td><td>(0,0). (0,2)로 돌아가면 agent 1과 swap이 된다</td></tr>
                        <tr><td>3</td><td>(1,0)</td><td>(0,0)</td><td>없음. (1,0)은 점유되어 있고 (0,1)로 가면 다시 swap이다</td></tr>
                        </tbody>
                    </table>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    The planner guarantees per-agent optimality and that the returned paths are jointly
                    conflict-free. It does not guarantee joint optimality, and it can fail where another order
                    would have succeeded. The proofs below give the formal statements and show why the finite
                    horizon loses no solutions.
                </p>}
                ko={<p>
                    보장하는 것은 agent별 최적성과, 반환된 경로들이 서로 충돌하지 않는다는 점이다. joint 최적성은
                    보장하지 않으며, 다른 순서라면 성공했을 문제에서 실패할 수도 있다. 아래 증명에서 엄밀한 서술과
                    함께, 유한 horizon이 해를 잃지 않는 이유를 다룬다.
                </p>}
            />
            <Proof title={t("Theorem (individual optimality, joint validity)", "정리 (individual optimality, joint 타당성)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> For each agent <InlineMath math="i"/> in order, the
                            returned path is a shortest space-time path from{" "}
                            <InlineMath math="\text{start}_i"/> to <InlineMath math="\text{goal}_i"/> among
                            the paths legal against the fixed reservations{" "}
                            <InlineMath math="O_0, \dots, O_{i-1}"/>, and the returned set is pairwise
                            conflict-free.
                        </p>
                        <p>
                            <strong>Optimality.</strong> Fix <InlineMath math="i"/> and fix all earlier
                            paths. What remains is an ordinary static graph with states{" "}
                            <InlineMath math="(c, t)"/> and edges to legal successors at{" "}
                            <InlineMath math="t+1"/>. The Manhattan heuristic is admissible on this graph,
                            because every real step costs 1 and Manhattan distance never overestimates the
                            remaining steps. The goal test accepts a pop of{" "}
                            <InlineMath math="(goal, t)"/> only if the path stays legal after arrival. Suppose
                            a cheaper legal path of cost <InlineMath math="C^*"/> existed. At pop time some state
                            on that path would be in OPEN with{" "}
                            <InlineMath math="f \le C^* < t"/>, and A* would have popped it first, a
                            contradiction. So the returned path is a shortest feasible path.
                        </p>
                        <p>
                            <strong>Validity.</strong> A move into a reserved cell (vertex) or a swap across an
                            edge is pruned at expansion, and the goal test rules out conflicts after arrival.
                            So no pair of returned paths shares a cell at any step or swaps cells across one.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 각 agent <InlineMath math="i"/>에 대해, 반환되는 경로는 고정된 예약{" "}
                            <InlineMath math="O_0, \dots, O_{i-1}"/>과 충돌하지 않는 경로 중{" "}
                            <InlineMath math="\text{start}_i"/>에서 <InlineMath math="\text{goal}_i"/>까지의 최단
                            space-time 경로다. 또한 반환된 경로들은 어느 두 개를 골라도 서로 충돌하지 않는다.
                        </p>
                        <p>
                            <strong>최적성.</strong> <InlineMath math="i"/>를 고정하고 앞선 경로를 모두 고정한다.
                            남는 것은 상태가 <InlineMath math="(c, t)"/>이고 edge가{" "}
                            <InlineMath math="t+1"/>의 허용되는 successor로 이어지는 정적 그래프다. 실제 스텝의 비용은
                            항상 1이고 Manhattan 거리는 남은 스텝 수를 과대평가하지 않으므로 heuristic은
                            admissible하다. goal test는 도착한 뒤에도 충돌이 없을 때만{" "}
                            <InlineMath math="(goal, t)"/>의 pop을 받아들인다. 비용이 <InlineMath math="C^*"/>인 더 싼
                            허용되는 경로가 있다고 하자. 그러면 pop 시점에 그 경로 위의 어떤 상태가{" "}
                            <InlineMath math="f \le C^* < t"/>로 OPEN에 있고, A*는 그 상태를 먼저 pop했어야 하므로
                            모순이다. 따라서 반환된 경로는 가능한 최단 경로다.
                        </p>
                        <p>
                            <strong>타당성.</strong> 예약된 셀로 들어가는 이동(vertex)과 edge를 가로질러 맞바꾸는
                            이동(edge)은 확장할 때 제외된다. 도착 이후의 충돌은 goal test가 막는다. 따라서 반환된
                            어떤 두 경로도 같은 시각에 셀을 공유하거나 한 스텝에 셀을 맞바꾸지 않는다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Lemma (why the horizon is sound)", "보조정리 (horizon이 타당한 이유)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let <InlineMath math="T_f = \max_j T_j"/> over the fixed
                            reservations and let{" "}
                            <InlineMath math="R"/> be the static reachable set from the start. If a feasible
                            path to the goal exists, one exists of length{" "}
                            <InlineMath math="\le T_f + |R|"/>. Not expanding states past that horizon therefore
                            loses no solutions.
                        </p>
                        <p>
                            <strong>Proof.</strong> After step <InlineMath math="T_f"/> every earlier agent is
                            standing on its goal, so the constraints no longer change with time. Each cell
                            is either permanently blocked or permanently free. Any feasible suffix can then be
                            simplified by deleting its waits and loops, which leaves a simple path through
                            permanently free cells. A simple path visits at
                            most <InlineMath math="|R|"/> cells. Attaching that suffix after step{" "}
                            <InlineMath math="T_f"/> yields a feasible plan of length at most{" "}
                            <InlineMath math="T_f + |R|"/>, so no minimal feasible plan has a state beyond the
                            horizon. A* pops in order of increasing{" "}
                            <InlineMath math="f = g + h \ge g"/>, so when a plan exists the search finishes before
                            it would need any state past the horizon. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 고정된 예약들에 대해{" "}
                            <InlineMath math="T_f = \max_j T_j"/>라 하고, <InlineMath math="R"/>을 시작 셀에서 정적으로
                            도달 가능한 셀의 집합이라 하자. goal까지 가는 feasible 경로가 있다면 길이가{" "}
                            <InlineMath math="\le T_f + |R|"/>인 경로도 있다. 따라서 이 horizon 너머의 상태를
                            확장하지 않아도 해를 잃지 않는다.
                        </p>
                        <p>
                            <strong>증명.</strong> 스텝 <InlineMath math="T_f"/> 이후에는 앞선 agent가 모두 goal에 서
                            있으므로 제약이 더 이상 시간에 따라 변하지 않는다. 각 셀은 계속 막혀 있거나 계속 비어
                            있다. 그러면 그 뒤의 경로에서 대기와 루프를 지워 계속 비어 있는 셀만 지나는 단순 경로로
                            바꿀 수 있다. 단순 경로가 방문하는 셀은 최대 <InlineMath math="|R|"/>개다. 이 경로를 스텝{" "}
                            <InlineMath math="T_f"/> 뒤에 이어 붙이면 길이{" "}
                            <InlineMath math="\le T_f + |R|"/>의 feasible 계획이 된다. 따라서 길이가 최소인 feasible
                            계획에는 horizon 너머의 상태가 없다. A*는 <InlineMath math="f = g + h \ge g"/>가 커지는
                            순서로 pop하므로, 계획이 존재하면 horizon 너머의 상태가 필요해지기 전에 탐색이 끝난다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <T
                en={<>
                    <h3>Well-formed infrastructures</h3>
                    <p>
                        The last failure is not caused by a lack of space. It occurs because agent 1 drives over the start cell
                        of an agent that has not been planned yet. Čáp et al. (2015) propose <em>revised prioritized
                        planning</em>, which also forbids the start positions of all lower-priority robots. They give a
                        condition under which it always succeeds. The statement below is their result written for the discrete
                        model of this page. The condition asks for one path per agent that avoids the starts of later agents and the goals of
                        earlier ones:
                    </p>
                    <BlockMath math="\Gamma_i:\; s_i \rightsquigarrow g_i \;\text{ in }\; G \setminus \bigl(\{s_j : j > i\} \cup \{g_j : j < i\}\bigr), \qquad i = 0, \dots, k-1"/>
                    <Terms items={[
                        ["\\Gamma_i", <>new term: a path in the static map from the start to the goal of agent <InlineMath math="i"/></>],
                        ["s_i,\\; g_i", <>start and goal cell of agent <InlineMath math="i"/></>],
                        ["G \\setminus (\\cdot)", <>new term: the map graph with the listed cells removed</>],
                        ["j > i,\\; j < i", <>agents planned after and before agent <InlineMath math="i"/></>],
                    ]}/>
                    <p>
                        In a <em>well-formed infrastructure</em> any two endpoints (possible starts and goals) are joined by a path
                        that passes through no other endpoint. The condition then holds for every order. Warehouses with parking positions
                        beside the aisles have this property. A corridor in which agents stop does not.
                    </p>
                </>}
                ko={<>
                    <h3>Well-formed infrastructure</h3>
                    <p>
                        마지막 실패는 공간이 부족해서 생긴 것이 아니다. 아직 계획하지 않은 agent의 start 셀을 agent 1이 지나가기 때문에
                        생긴다. Čáp et al.(2015)은 우선순위가 낮은 모든 로봇의 start 위치도 피하게 하는 <em>revised prioritized
                        planning</em>을 제안하고, 이 방법이 항상 성공하는 조건을 제시했다. 아래는 그 결과를 이 페이지의 이산 모델로
                        옮겨 적은 것이다. 조건은 각 agent에게 뒤 agent들의 start와 앞 agent들의 goal을 피하는 경로가 하나씩 있다는 것이다.
                    </p>
                    <BlockMath math="\Gamma_i:\; s_i \rightsquigarrow g_i \;\text{ in }\; G \setminus \bigl(\{s_j : j > i\} \cup \{g_j : j < i\}\bigr), \qquad i = 0, \dots, k-1"/>
                    <Terms items={[
                        ["\\Gamma_i", <>새로 추가된 항. 정적 지도에서 agent <InlineMath math="i"/>의 start와 goal을 잇는 경로</>],
                        ["s_i,\\; g_i", <>agent <InlineMath math="i"/>의 start와 goal 셀</>],
                        ["G \\setminus (\\cdot)", <>새로 추가된 항. 지도 그래프에서 괄호 안의 셀을 제거한 그래프</>],
                        ["j > i,\\; j < i", <>agent <InlineMath math="i"/>보다 나중에 계획하는 agent와 먼저 계획한 agent</>],
                    ]}/>
                    <p>
                        <em>Well-formed infrastructure</em>에서는 endpoint(start나 goal이 될 수 있는 위치) 어느 둘을 골라도 다른
                        endpoint를 지나지 않는 경로로 이어진다. 그러면 어떤 순서에서도 위 조건이 성립한다. 통로 옆에 정차 위치를 따로 둔
                        창고가 이 성질을 가진다. agent가 통로 안에 멈춰 서는 환경은 그렇지 않다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (completeness of revised prioritized planning)", "정리 (revised prioritized planning의 completeness)")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumption.</strong> The paths <InlineMath math="\Gamma_i"/> exist, and each{" "}
                            <InlineMath math="p_i"/> is planned to avoid <InlineMath math="O_j"/> for{" "}
                            <InlineMath math="j<i"/> and the cells <InlineMath math="s_j"/> for <InlineMath math="j>i"/>.
                        </p>
                        <p>
                            <strong>Claim.</strong> Every agent finds a path, and the arrival times are bounded.
                        </p>
                        <p>
                            <strong>Proof.</strong> By induction, let <InlineMath math="p_0, \dots, p_{i-1}"/> exist and let{" "}
                            <InlineMath math="T_f = \max_{j<i} T_j"/>, with <InlineMath math="T_f = 0"/> for{" "}
                            <InlineMath math="i=0"/>. Consider the candidate that waits and then follows{" "}
                            <InlineMath math="\Gamma_i"/>:
                        </p>
                        <BlockMath math="q_i[t] = \begin{cases} s_i & t \le T_f \\ \Gamma_i[\,t - T_f\,] & T_f < t \le T_f + |\Gamma_i| \end{cases}"/>
                        <Terms items={[
                            ["q_i[t]", <>new term: candidate path of agent <InlineMath math="i"/></>],
                            ["s_i", <>start cell of agent <InlineMath math="i"/></>],
                            ["T_f", <>step at which the last earlier agent has arrived</>],
                            ["\\Gamma_i[m]", <><InlineMath math="m"/>-th cell of <InlineMath math="\Gamma_i"/>, with <InlineMath math="\Gamma_i[0] = s_i"/></>],
                            ["|\\Gamma_i|", <>number of moves in <InlineMath math="\Gamma_i"/></>],
                        ]}/>
                        <p>For <InlineMath math="t \le T_f"/>, every earlier path avoids <InlineMath math="s_i"/> because agent <InlineMath math="i"/> comes later in the order:</p>
                        <BlockMath math="j < i \;\Rightarrow\; O_j(t) \ne s_i = q_i[t]"/>
                        <Terms items={[
                            ["O_j(t)", <>cell occupied by agent <InlineMath math="j"/> at time <InlineMath math="t"/></>],
                            ["s_i,\\; q_i[t]", <>start of agent <InlineMath math="i"/>, and its candidate position, which equals the start while it waits</>],
                        ]}/>
                        <p>For <InlineMath math="t \ge T_f"/>, every earlier agent stands on its goal, and <InlineMath math="\Gamma_i"/> avoids those goals:</p>
                        <BlockMath math="j < i \;\Rightarrow\; O_j(t) = O_j(t+1) = g_j \notin \Gamma_i"/>
                        <Terms items={[
                            ["O_j(t)", <>cell occupied by agent <InlineMath math="j"/> at time <InlineMath math="t"/></>],
                            ["g_j", <>goal of agent <InlineMath math="j"/></>],
                            ["\\Gamma_i", <>static path of agent <InlineMath math="i"/></>],
                        ]}/>
                        <p>
                            This excludes vertex conflicts, and also swaps, since the other agent does not move. The candidate also
                            avoids the starts of later agents, because <InlineMath math="\Gamma_i"/> does. So a feasible path
                            exists, and space-time A* returns one that is no longer. With <InlineMath math="|\Gamma_i| \le |V|-1"/>{" "}
                            for a simple path, induction gives
                        </p>
                        <BlockMath math="T_i \;\le\; \max_{j<i} T_j + |V| - 1 \;\;\Longrightarrow\;\; \max_i T_i \;\le\; k\,(|V|-1) \qquad \blacksquare"/>
                        <Terms items={[
                            ["T_i", <>arrival time of agent <InlineMath math="i"/></>],
                            ["|V|", <>number of free cells</>],
                            ["k", <>number of agents</>],
                        ]}/>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 경로 <InlineMath math="\Gamma_i"/>들이 존재한다. 각{" "}
                            <InlineMath math="p_i"/>는 <InlineMath math="j<i"/>인 <InlineMath math="O_j"/>와{" "}
                            <InlineMath math="j>i"/>인 셀 <InlineMath math="s_j"/>를 피하도록 계획한다.
                        </p>
                        <p>
                            <strong>주장.</strong> 모든 agent가 경로를 찾으며 도착 시각에 상한이 있다.
                        </p>
                        <p>
                            <strong>증명.</strong> 귀납법을 쓴다. <InlineMath math="p_0, \dots, p_{i-1}"/>이 존재한다고 하고{" "}
                            <InlineMath math="T_f = \max_{j<i} T_j"/>라 하자(<InlineMath math="i=0"/>이면{" "}
                            <InlineMath math="T_f = 0"/>). start에서 기다렸다가 <InlineMath math="\Gamma_i"/>를 따라가는 경로를
                            생각한다.
                        </p>
                        <BlockMath math="q_i[t] = \begin{cases} s_i & t \le T_f \\ \Gamma_i[\,t - T_f\,] & T_f < t \le T_f + |\Gamma_i| \end{cases}"/>
                        <Terms items={[
                            ["q_i[t]", <>새로 추가된 항. agent <InlineMath math="i"/>의 후보 경로</>],
                            ["s_i", <>agent <InlineMath math="i"/>의 start 셀</>],
                            ["T_f", <>앞선 agent가 모두 도착하는 스텝</>],
                            ["\\Gamma_i[m]", <><InlineMath math="\Gamma_i"/>의 <InlineMath math="m"/>번째 셀. <InlineMath math="\Gamma_i[0] = s_i"/>다</>],
                            ["|\\Gamma_i|", <><InlineMath math="\Gamma_i"/>의 이동 횟수</>],
                        ]}/>
                        <p><InlineMath math="t \le T_f"/>일 때. agent <InlineMath math="i"/>는 순서가 뒤이므로 앞선 경로는 모두 <InlineMath math="s_i"/>를 피한다.</p>
                        <BlockMath math="j < i \;\Rightarrow\; O_j(t) \ne s_i = q_i[t]"/>
                        <Terms items={[
                            ["O_j(t)", <>시각 <InlineMath math="t"/>에 agent <InlineMath math="j"/>가 점유하는 셀</>],
                            ["s_i,\\; q_i[t]", <>agent <InlineMath math="i"/>의 start와 후보 경로의 위치. 기다리는 동안 둘은 같다</>],
                        ]}/>
                        <p><InlineMath math="t \ge T_f"/>일 때. 앞선 agent는 모두 goal에 서 있고 <InlineMath math="\Gamma_i"/>는 그 goal들을 피한다.</p>
                        <BlockMath math="j < i \;\Rightarrow\; O_j(t) = O_j(t+1) = g_j \notin \Gamma_i"/>
                        <Terms items={[
                            ["O_j(t)", <>시각 <InlineMath math="t"/>에 agent <InlineMath math="j"/>가 점유하는 셀</>],
                            ["g_j", <>agent <InlineMath math="j"/>의 goal</>],
                            ["\\Gamma_i", <>agent <InlineMath math="i"/>의 정적 경로</>],
                        ]}/>
                        <p>
                            따라서 vertex conflict가 없고, 상대가 움직이지 않으므로 swap도 없다. <InlineMath math="\Gamma_i"/>가 뒤
                            agent들의 start를 피하므로 후보 경로도 피한다. feasible 경로가 있으므로 space-time A*는 이보다 길지 않은
                            경로를 반환한다. 단순 경로에서는 <InlineMath math="|\Gamma_i| \le |V|-1"/>이므로 귀납적으로 다음을 얻는다.
                        </p>
                        <BlockMath math="T_i \;\le\; \max_{j<i} T_j + |V| - 1 \;\;\Longrightarrow\;\; \max_i T_i \;\le\; k\,(|V|-1) \qquad \blacksquare"/>
                        <Terms items={[
                            ["T_i", <>agent <InlineMath math="i"/>의 도착 시각</>],
                            ["|V|", <>free 셀의 수</>],
                            ["k", <>agent 수</>],
                        ]}/>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <em>This repository implements the classical version, which does not avoid the starts of later agents.</em>{" "}
                        The 3×3 instance above is well-formed, and the classical planner fails on it with the order (0,1,2). With the
                        start cells excluded, agent 0 has to take (2,1) and agent 1 has to leave through (1,1), agent 2 then gets
                        its shortest path, and the cost is the optimal 10. Such failures are rare. Out of 20,000 random well-formed
                        instances with 2 to 4 agents on grids up to 4×4 and 3×5, the repository's planner failed on 4, and the
                        revised rule failed on none. Without the condition neither version dominates the other, because avoiding all
                        starts can also remove the only path.
                    </p>
                    <h3>Choosing the order</h3>
                    <p>
                        There are <InlineMath math="k!"/> orders, so trying all of them is possible only for a few agents. Common
                        practice is to use a rule for the initial order and to restart with another order after a failure. Van den Berg
                        and Overmars (2005) study how the assignment of priorities affects the result. No rule can remove the
                        limitation completely. Ma et al. (2019) show that prioritized planning is incomplete for every fixed order,
                        and that some solvable instances cannot be solved by any order, like the exchange of L and R above. Their
                        Priority-Based Search (PBS) keeps a partial order, starts without any priorities and adds a pair{" "}
                        <InlineMath math="i \prec j"/> only when agents <InlineMath math="i"/> and <InlineMath math="j"/> collide.
                        It branches on the two directions in the way CBS branches on constraints. PBS is not implemented here.
                    </p>
                </>}
                ko={<>
                    <p>
                        <em>이 저장소는 뒤 agent의 start를 피하지 않는 원래 방식을 구현한다.</em> 위의 3×3 instance는
                        well-formed이지만 순서 (0,1,2)에서 원래 방식은 실패한다. start 셀을 피하게 하면 agent 0은 (2,1)로, agent 1은
                        (1,1)로 나가야 하고, agent 2도 최단 경로로 갈 수 있어 비용은 최적값 10이 된다. 이런 실패는 드물다. 최대 4×4와
                        3×5 격자에서 agent 2~4대로 만든 무작위 well-formed instance 20,000개 가운데 저장소의 planner가 실패한 것은
                        4개였고, start를 피하는 규칙은 한 번도 실패하지 않았다. 조건이 성립하지 않으면 어느 쪽이 항상 낫다고 할 수 없다.
                        모든 start를 피하느라 하나뿐인 경로를 잃을 수도 있기 때문이다.
                    </p>
                    <h3>순서 정하기</h3>
                    <p>
                        순서는 <InlineMath math="k!"/>가지이므로 agent가 몇 대일 때만 모두 시도해 볼 수 있다. 보통은 규칙으로 첫 순서를
                        정하고, 실패하면 다른 순서로 다시 계획한다. van den Berg와 Overmars(2005)는 우선순위 할당이 결과에 미치는
                        영향을 다룬다. 어떤 규칙을 쓰더라도 한계는 남는다. Ma et al.(2019)은 어떤 순서를 고정하더라도 prioritized
                        planning이 complete하지 않으며, 위의 L과 R 교환처럼 풀 수 있는 instance인데도 어떤 순서로도 풀 수 없는 경우가
                        있음을 보였다. 이들이 제안한 Priority-Based Search(PBS)는 부분 순서를 쓴다. 우선순위 없이 시작해서 agent{" "}
                        <InlineMath math="i"/>와 <InlineMath math="j"/>가 충돌할 때만 <InlineMath math="i \prec j"/>를 추가하고, CBS가
                        제약으로 분기하듯 두 방향으로 분기한다. PBS는 이 저장소에 구현되어 있지 않다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. Draw walls, drag a numbered dot or its
                    ring to move an agent's start or goal, or add agents. Every edit re-plans and replays from
                    step 0. Each agent's expansions appear in its own color (the space-time search projected back
                    onto the grid), and then the finished paths are played back step by step. In{" "}
                    <code>maze01_two</code> both agents pass the same one-cell gap at different times, so neither
                    detours and each keeps its unconstrained shortest cost. In <code>open01_cross</code> agent 0
                    reaches the crossing one step before agent 1, so both take their shortest paths without
                    waiting. In <code>open01_swap</code> agent 1 must get around agent 0, which comes straight at it.
                    Leaving the row and returning takes two extra moves, so its cost is 16 instead of 14. Then try
                    your own edits: close the gap, drag an endpoint into a dead end, or add a third agent, and see
                    when a fixed priority fails.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. 벽을 그리거나, 번호가 적힌 점이나 링을 끌어
                    agent의 start/goal을 옮기거나, agent를 추가할 수 있다. 편집할 때마다 다시 계획하고 스텝 0부터
                    재생한다. 먼저 각 agent의 확장이 자기 색으로 표시되고(space-time 탐색을 격자에 투영한 것), 이어서
                    완성된 경로가 스텝별로 재생된다. <code>maze01_two</code>에서는 두 agent가 한 칸짜리 틈을 서로
                    다른 시각에 지나므로 둘 다 우회하지 않고 제약이 없을 때의 최단 비용을 유지한다.{" "}
                    <code>open01_cross</code>에서는 agent 0이 교차점을 한 스텝 먼저 지나가므로 둘 다 기다리지 않고
                    최단 경로로 간다. <code>open01_swap</code>에서는 agent 1이 정면에서 오는 agent 0을 피해야 한다.
                    옆 행으로 나갔다 돌아오는 데 두 번 더 움직이므로 비용은 14가 아니라 16이다. 틈을 막거나,
                    endpoint를 막다른 곳에 두거나, 세 번째 agent를 추가해 보면 고정된 우선순위가 언제 실패하는지 볼
                    수 있다.
                </p>}
            />
            <Sandbox label={t(
                "Live prioritized_astar sandbox. Draw walls, drag endpoints or add agents to re-plan and replay",
                "라이브 prioritized_astar sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 재생한다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version.
                    All three use the same neighbor order, the same <InlineMath math="(f, \text{seq})"/> tie-break
                    and the same horizon, so they produce the same trace on the same scenario. The code below is
                    the repository source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 이웃 순서,{" "}
                    <InlineMath math="(f, \text{seq})"/> tie-break, horizon이 같아서 같은 시나리오에서 같은 trace를
                    낸다. 아래 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/search/prioritized_astar.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/search/prioritized_astar.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/search/prioritized_astar.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/search/prioritized_astar.hpp`,
                            },
                            {
                                name: "cpp/src/search/prioritized_astar.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/search/prioritized_astar.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Python planner and its C++ counterpart, from the repository sources",
                    "저장소의 Python planner와 C++ 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. Erdmann, T. Lozano-Pérez,{" "}
                    <a href="https://doi.org/10.1007/BF01840371" target="_blank" rel="noopener noreferrer">
                        <em>On Multiple Moving Objects</em>
                    </a>,
                    Algorithmica, 1987.
                </li>
                <li>
                    D. Silver,{" "}
                    <a href="https://doi.org/10.1609/aiide.v1i1.18726" target="_blank" rel="noopener noreferrer">
                        <em>Cooperative Pathfinding</em>
                    </a>,
                    AIIDE, 2005.
                </li>
                <li>
                    J. P. van den Berg, M. H. Overmars,{" "}
                    <a href="https://doi.org/10.1109/IROS.2005.1545306" target="_blank" rel="noopener noreferrer">
                        <em>Prioritized Motion Planning for Multiple Robots</em>
                    </a>,
                    IROS, 2005.
                </li>
                <li>
                    M. Čáp, P. Novák, A. Kleiner, M. Selecký,{" "}
                    <a href="https://doi.org/10.1109/TASE.2015.2445780" target="_blank" rel="noopener noreferrer">
                        <em>Prioritized Planning Algorithms for Trajectory Coordination of Multiple Mobile Robots</em>
                    </a>,
                    IEEE Transactions on Automation Science and Engineering, 2015.
                </li>
                <li>
                    H. Ma, D. Harabor, P. J. Stuckey, J. Li, S. Koenig,{" "}
                    <a href="https://doi.org/10.1609/aaai.v33i01.33017643" target="_blank" rel="noopener noreferrer">
                        <em>Searching with Consistent Prioritization for Multi-Agent Path Finding</em>
                    </a>,
                    AAAI, 2019.
                </li>
            </ol>
        </>
    )
}

export default PrioritizedAStar
