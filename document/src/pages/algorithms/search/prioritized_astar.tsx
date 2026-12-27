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
                        distance. The search is ordinary A* on a grid × time lattice. A successor{" "}
                        <InlineMath math="(c', t+1)"/> does not exist if some earlier agent has{" "}
                        <InlineMath math="O_j(t+1) = c'"/>, or if the two agents would swap cells across the
                        step.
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
                        거리다. 탐색 자체는 격자 × 시간 위에서 도는 보통의 A*다. 앞선 agent가{" "}
                        <InlineMath math="O_j(t+1) = c'"/>로 점유한 셀이라면 successor{" "}
                        <InlineMath math="(c', t{+}1)"/>는 존재하지 않는다. 두 agent가 한 스텝에 셀을 맞바꾸는
                        이동도 마찬가지로 제외된다.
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
                            예약이 고정되어 있을 때 가능한 <em>최단</em> space-time 경로다. 하위 탐색은 가중치 없는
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
                        <InlineMath math="T_{\text{frozen}} + |R|"/>.</li>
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
                        <InlineMath math="T_{\text{frozen}} + |R|"/>를 넘는 상태를 쓰지 않는다.</li>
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
            </ol>
        </>
    )
}

export default PrioritizedAStar
