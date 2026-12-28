import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runJointAStar} from "../../../libs/algorithms/joint_astar";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/search/joint_astar.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/search/joint_astar.hpp?raw";
import cppImpl from "../../../../../cpp/src/search/joint_astar.cpp?raw";

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 이 planner는 파라미터가 없다.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runJointAStar(map, tasks, {})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다. agent 수는 2로
// 고정이다: 상태 공간이 |V|^k로 폭발하는 planner를 브라우저에서 실시간으로 돌리는
// 상한이 바로 그 지수다 (3번째 agent를 못 고르는 게 아니라, 그게 페이지의 논지).
const PRESETS: ScenarioPreset[] = [
    {name: "maze01_two", map: "maze01", agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]]},
    {name: "open01_cross", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
]

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const JointAStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Prioritized planning takes a single-robot planner and adds an <em>order</em>. However,
                    a fixed priority is neither optimal nor complete. This page gives up planning
                    agents one at a time. It treats <InlineMath math="k"/> positions as <em>one</em> state,
                    runs the same A* once over that product space, and lets the search decide who waits and
                    who moves. This is <em>joint-space A*</em>. It returns sum-of-costs optimal plans, but its
                    state space is <InlineMath math="|V|^k"/>. No single paper introduced it. It is A* (Hart,
                    Nilsson & Raphael, 1968) applied directly to the product graph, and it serves as the
                    coupled baseline for the decoupled methods and CBS.
                </p>}
                ko={<p>
                    Prioritized planning은 단일 로봇 planner에 <strong>순서</strong>를 더해 여러 대를 계획한다. 대신
                    우선순위가 고정되므로 최적도 아니고 complete하지도 않다. 이 페이지에서는 agent를 한 대씩 계획하지
                    않는다. <InlineMath math="k"/>개의 위치를 <em>하나</em>의 상태로 묶고, 그 product space에서
                    A*를 한 번 돌린다. 누가 기다리고 누가 움직일지는 탐색이 정한다. 이것이{" "}
                    <strong>joint-space A*</strong>다. sum-of-costs 최적해를 주지만 상태 공간의 크기가{" "}
                    <InlineMath math="|V|^k"/>다. 이 방법을 처음 제안한 논문이 따로 있지는 않다. A*(Hart, Nilsson
                    & Raphael, 1968)를 product graph에 그대로 적용한 것이며, decoupled 방법과 CBS를 비교할 때
                    기준이 되는 coupled baseline이다.
                </p>}
            />

            <h2>{t("The Joint State Space", "Joint 상태 공간")}</h2>
            <T
                en={<>
                    <p>
                        The search state is now a tuple of cells. Write{" "}
                        <InlineMath math="s = (c_0, \dots, c_{k-1}) \in V^k"/> for the positions of all{" "}
                        <InlineMath math="k"/> agents at one instant. A joint action moves every agent
                        simultaneously, and each unarrived agent takes one move or wait. A transition is
                        legal only if no two agents land on the same cell (vertex conflict) and no pair
                        swaps cells across the step (edge conflict):
                    </p>
                    <BlockMath math="s \to s' \iff \bigl(\forall i:\; c_i' \in \mathcal{A}_i(c_i)\bigr) \;\wedge\; \bigl(\forall i \ne j:\; c_i' \ne c_j'\bigr) \;\wedge\; \neg\bigl(\exists i \ne j:\; c_i' = c_j \wedge c_j' = c_i\bigr)"/>
                    <Terms items={[
                        ["s,\\; s'", <>new term: joint state before and after the step. Tuples that differ in any
                            coordinate are different states</>],
                        ["c_i,\\; c_i'", <>new term: cell of agent <InlineMath math="i"/> in <InlineMath math="s"/> and
                            in <InlineMath math="s'"/></>],
                        ["\\mathcal{A}_i(c_i)", <>new term: cells agent <InlineMath math="i"/> can occupy next. Before
                            arrival these are the free neighbors of <InlineMath math="c_i"/> and <InlineMath math="c_i"/>{" "}
                            itself (wait). At its goal <InlineMath math="g_i"/> the only element is <InlineMath math="g_i"/>{" "}
                            (stay-at-target)</>],
                        ["i,\\; j", <>agent indices, <InlineMath math="0 \le i, j \le k-1"/></>],
                    ]}/>
                    <p>
                        The cost definition fixes what “optimal” means. At every step each unarrived agent
                        pays 1, and an arrived agent pays nothing. One joint step therefore costs the number
                        of unarrived agents, and summing over the steps gives the sum of individual arrival
                        times <InlineMath math="\sum_k T_k"/>, the same objective the prioritized page used.
                    </p>
                    <p>
                        This formulation also fixes an agent at its goal the first time it gets there. An
                        agent cannot pass through its goal, or step off it to let another agent by.
                        Optimality and completeness below are statements about this model.
                    </p>
                    <h3>Number of states and successors</h3>
                    <p>
                        Vertex conflicts remove the tuples with a repeated cell, so the reachable states are at most the
                        placements of <InlineMath math="k"/> labeled agents on distinct cells. For the successors, let
                        agent <InlineMath math="i"/> have <InlineMath math="a_i"/> possible next cells. The search
                        enumerates all combinations and discards those with a conflict:
                    </p>
                    <BlockMath math="\#\text{states} \le \prod_{i=0}^{k-1} (|V| - i) \le |V|^k, \qquad b = \Bigl|\bigl\{s' : s \to s'\bigr\}\Bigr| \le \prod_{i=0}^{k-1} a_i \le 5^k"/>
                    <Terms items={[
                        ["|V|", <>number of free cells</>],
                        ["k", <>number of agents</>],
                        ["a_i", <>new term: number of next cells of agent <InlineMath math="i"/>, <InlineMath math="|\mathcal{A}_i(c_i)|"/>. At most 5 on a 4-connected grid, and 1 after arrival</>],
                        ["b", <>new term: branching factor, the number of legal successors of <InlineMath math="s"/></>],
                        ["s \\to s'", <>legal transition defined above</>],
                    ]}/>
                    <p>
                        Both bounds are close to the truth when there are few agents. The map open01 has 267 free cells, so two
                        agents have <InlineMath math="267 \cdot 266 = 71{,}022"/> states. On an open 5×5 grid, four agents at
                        (1,1), (1,3), (3,1) and (3,3) have 527 legal successors out of 625 combinations. Conflicts remove only
                        a small part, so checking them does not remove the exponent.
                    </p>
                    <h3>Heuristic</h3>
                    <p>
                        The heuristic adds up single-agent distances. Let <InlineMath math="d_G(c, g)"/> be the length of a
                        shortest path in the map when all other agents are ignored. In any plan that starts from{" "}
                        <InlineMath math="s"/>, the path of agent <InlineMath math="i"/> alone is a walk from{" "}
                        <InlineMath math="c_i"/> to <InlineMath math="g_i"/>, so it needs at least that many steps:
                    </p>
                    <BlockMath math="h(s) = \sum_{i} \lVert c_i - g_i \rVert_1 \;\le\; h_{\text{SIC}}(s) = \sum_{i} d_G(c_i, g_i) \;\le\; \sum_{i} T_i^{*}(s) = h^{*}(s)"/>
                    <Terms items={[
                        ["h(s)", <>new term: heuristic used in this repository, the sum of Manhattan distances</>],
                        ["h_{\\text{SIC}}(s)", <>new term: sum of individual costs heuristic (Sharon et al., 2015), which uses true map distances</>],
                        ["d_G(c_i, g_i)", <>new term: shortest-path length from the cell <InlineMath math="c_i"/> of agent <InlineMath math="i"/> to its goal <InlineMath math="g_i"/> on the map graph</>],
                        ["T_i^{*}(s)", <>new term: remaining steps of agent <InlineMath math="i"/> in an optimal joint plan from <InlineMath math="s"/></>],
                        ["h^{*}(s)", <>new term: optimal remaining sum of costs from <InlineMath math="s"/></>],
                        ["\\lVert\\cdot\\rVert_1", <>Manhattan norm. A move changes it by at most 1, which gives the first inequality</>],
                    ]}/>
                    <p>
                        Both sums are therefore admissible, and the closer one is to <InlineMath math="h^{*}"/>, the fewer
                        states A* expands, because every state with <InlineMath math="f = g + h"/> below the optimal cost must
                        be expanded. The effect is large in <code>maze01_two</code>. The Manhattan distances are 27 + 27 = 54,
                        the true distances 33 + 33 = 66, and the optimal cost is also 66. With the Manhattan heuristic the search
                        expands 10,344 states. Replacing it by <InlineMath math="h_{\text{SIC}}"/>, computed by one BFS from
                        each goal, reduces this to 367 with the same cost. The repository keeps the Manhattan heuristic because
                        its map interface provides only that.
                    </p>
                </>}
                ko={<>
                    <p>
                        탐색 상태는 셀 하나에서 셀의 tuple로 바뀐다. 한 순간의 agent <InlineMath math="k"/>대의
                        위치를 <InlineMath math="s = (c_0, \dots, c_{k-1}) \in V^k"/>로 쓴다. joint action은 모든
                        agent를 동시에 움직이고, 아직 도착하지 않은 agent는 각자 이동이나 대기를 하나씩 고른다.
                        두 agent가 같은 셀에 들어가거나(vertex conflict) 한 쌍이 한 스텝에 셀을 맞바꾸면(edge
                        conflict) 그 전이는 허용되지 않는다:
                    </p>
                    <BlockMath math="s \to s' \iff \bigl(\forall i:\; c_i' \in \mathcal{A}_i(c_i)\bigr) \;\wedge\; \bigl(\forall i \ne j:\; c_i' \ne c_j'\bigr) \;\wedge\; \neg\bigl(\exists i \ne j:\; c_i' = c_j \wedge c_j' = c_i\bigr)"/>
                    <Terms items={[
                        ["s,\\; s'", <>새로 추가된 항. 스텝 전과 후의 joint 상태. 좌표가 하나라도 다르면 다른 상태다</>],
                        ["c_i,\\; c_i'", <>새로 추가된 항. <InlineMath math="s"/>와 <InlineMath math="s'"/>에서 agent{" "}
                            <InlineMath math="i"/>가 있는 셀</>],
                        ["\\mathcal{A}_i(c_i)", <>새로 추가된 항. agent <InlineMath math="i"/>가 다음에 있을 수 있는 셀. 도착
                            전에는 <InlineMath math="c_i"/>의 free 이웃과 <InlineMath math="c_i"/> 자신(wait)이다. goal{" "}
                            <InlineMath math="g_i"/>에 도착한 뒤에는 <InlineMath math="g_i"/> 하나뿐이다(stay-at-target)</>],
                        ["i,\\; j", <>agent 번호. <InlineMath math="0 \le i, j \le k-1"/></>],
                    ]}/>
                    <p>
                        무엇을 최적이라 부를지는 비용 정의에 달려 있다. 매 스텝 아직 도착하지 않은 agent는 비용
                        1을 내고, 도착한 agent는 내지 않는다. 따라서 joint 스텝 하나의 비용은 아직 도착하지 않은
                        agent의 수다. 이를 전체 스텝에 대해 더하면 개별 도착 시간의 합{" "}
                        <InlineMath math="\sum_k T_k"/>가 되고, 이는 prioritized planning 페이지에서 쓴 목적함수와 같다.
                    </p>
                    <p>
                        이 정식화에서 agent는 goal에 처음 닿는 순간 고정된다. goal을 거쳐 지나가거나, 다른 agent를
                        위해 goal에서 잠시 비켜 주는 계획은 표현할 수 없다. 아래의 최적성과 completeness는 이 모델
                        안에서 성립한다.
                    </p>
                    <h3>상태와 successor의 수</h3>
                    <p>
                        vertex conflict가 있는 tuple, 즉 같은 셀이 두 번 나오는 tuple은 제외된다. 따라서 상태의 수는 서로 구별되는
                        agent <InlineMath math="k"/>대를 서로 다른 셀에 놓는 경우의 수를 넘지 않는다. successor를 구할 때는 agent{" "}
                        <InlineMath math="i"/>의 다음 셀 후보가 <InlineMath math="a_i"/>개라 하면 모든 조합을 열거하고 conflict가
                        있는 조합을 버린다.
                    </p>
                    <BlockMath math="\#\text{states} \le \prod_{i=0}^{k-1} (|V| - i) \le |V|^k, \qquad b = \Bigl|\bigl\{s' : s \to s'\bigr\}\Bigr| \le \prod_{i=0}^{k-1} a_i \le 5^k"/>
                    <Terms items={[
                        ["|V|", <>free 셀의 수</>],
                        ["k", <>agent 수</>],
                        ["a_i", <>새로 추가된 항. agent <InlineMath math="i"/>의 다음 셀 후보 수 <InlineMath math="|\mathcal{A}_i(c_i)|"/>. 4-connected 격자에서 최대 5이고 도착한 뒤에는 1이다</>],
                        ["b", <>새로 추가된 항. branching factor. <InlineMath math="s"/>에서 허용되는 successor의 수다</>],
                        ["s \\to s'", <>위에서 정의한 허용되는 전이</>],
                    ]}/>
                    <p>
                        agent가 적을 때는 두 상한이 실제 값에 가깝다. open01 맵의 free 셀은 267개이므로 agent 두 대의 상태는{" "}
                        <InlineMath math="267 \cdot 266 = 71{,}022"/>개다. 빈 5×5 격자에서 agent 네 대가 (1,1), (1,3), (3,1), (3,3)에
                        있으면 625개 조합 가운데 527개가 허용된다. conflict로 빠지는 조합은 일부에 지나지 않으므로 conflict 검사가
                        지수적 증가를 막아 주지는 않는다.
                    </p>
                    <h3>Heuristic</h3>
                    <p>
                        heuristic은 agent별 거리를 더한 값이다. 다른 agent를 모두 무시했을 때 지도에서의 최단 경로 길이를{" "}
                        <InlineMath math="d_G(c, g)"/>라 하자. <InlineMath math="s"/>에서 출발하는 어떤 계획에서든 agent{" "}
                        <InlineMath math="i"/>의 경로만 떼어 보면 <InlineMath math="c_i"/>에서 <InlineMath math="g_i"/>까지 가는
                        경로이므로 적어도 그만큼의 스텝이 필요하다.
                    </p>
                    <BlockMath math="h(s) = \sum_{i} \lVert c_i - g_i \rVert_1 \;\le\; h_{\text{SIC}}(s) = \sum_{i} d_G(c_i, g_i) \;\le\; \sum_{i} T_i^{*}(s) = h^{*}(s)"/>
                    <Terms items={[
                        ["h(s)", <>새로 추가된 항. 이 저장소가 쓰는 heuristic. Manhattan 거리의 합이다</>],
                        ["h_{\\text{SIC}}(s)", <>새로 추가된 항. sum of individual costs heuristic(Sharon et al., 2015). 지도 위의 실제 거리를 쓴다</>],
                        ["d_G(c_i, g_i)", <>새로 추가된 항. agent <InlineMath math="i"/>의 셀 <InlineMath math="c_i"/>에서 goal <InlineMath math="g_i"/>까지 지도 그래프에서의 최단 경로 길이</>],
                        ["T_i^{*}(s)", <>새로 추가된 항. <InlineMath math="s"/>에서 출발하는 최적 joint 계획에서 agent <InlineMath math="i"/>에게 남은 스텝 수</>],
                        ["h^{*}(s)", <>새로 추가된 항. <InlineMath math="s"/>에서 남은 최적 sum of costs</>],
                        ["\\lVert\\cdot\\rVert_1", <>Manhattan norm. 이동 한 번에 최대 1만 변하므로 첫 부등식이 성립한다</>],
                    ]}/>
                    <p>
                        따라서 두 합은 모두 admissible하다. A*는 <InlineMath math="f = g + h"/>가 최적 비용보다 작은 상태를 전부
                        확장해야 하므로, heuristic이 <InlineMath math="h^{*}"/>에 가까울수록 확장이 줄어든다.{" "}
                        <code>maze01_two</code>에서 그 차이가 크다. Manhattan 거리의 합은 27 + 27 = 54이고 실제 거리의 합은 33 + 33 =
                        66이며, 최적 비용도 66이다. Manhattan heuristic으로는 10,344개를 확장한다. goal마다 BFS를 한 번씩 돌려 얻은{" "}
                        <InlineMath math="h_{\text{SIC}}"/>로 바꾸면 같은 비용을 367개 확장으로 구한다. 저장소의 맵 인터페이스가
                        Manhattan heuristic만 제공하므로 구현은 이를 그대로 쓴다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Complete within the model.</strong> The product graph is finite and the
                            search explores all of it if necessary. If a conflict-free joint plan exists in
                            which every agent stays at its goal after first reaching it, the search finds one.
                            If the frontier empties, no such plan exists, regardless of agent order. An instance
                            that can only be solved by an agent leaving its goal is reported as a failure.
                        </li>
                        <li>
                            <strong>Sum-of-costs optimal.</strong> A* with an admissible heuristic returns a
                            shortest legal path on the product graph. By the cost identity above, its cost is
                            the minimum of <InlineMath math="\sum_k T_k"/>. On the three demo scenarios the
                            costs equal those of prioritized planning, so prioritized planning was already
                            optimal there.
                        </li>
                        <li>
                            <strong>Exponential in the number of agents.</strong> The state space is{" "}
                            <InlineMath math="|V|^k"/>. Two agents on this site's 20×20 map already mean a
                            few hundred free cells squared. On <code>open01_cross</code>, where the Manhattan
                            heuristic is exact, the coupled search expands fewer nodes than two sequential
                            searches (18 vs 35). In the maze it needs <em>10,344</em> joint expansions against
                            prioritized planning's 1,375, for the same cost of 66. As shown above, most of these
                            come from the Manhattan heuristic underestimating the distances in the maze.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>모델 안에서 완전 (complete).</strong> product graph는 유한하고, 탐색은 필요하면
                            그 전체를 훑는다. 각 agent가 goal에 처음 닿은 뒤 계속 머무는 conflict-free joint 계획이
                            있으면 반드시 찾는다. frontier가 비면 agent 순서와 관계없이 그런 계획이 없다는 뜻이다.
                            agent가 goal을 떠나야만 풀리는 instance는 실패로 보고한다.
                        </li>
                        <li>
                            <strong>Sum-of-costs 최적.</strong> admissible heuristic을 쓰는 A*는 product graph에서
                            가장 짧은 허용되는 경로를 반환한다. 위에서 본 비용 관계에 따라 그 비용은{" "}
                            <InlineMath math="\sum_k T_k"/>의 최솟값이다. 데모의 세 시나리오에서는 prioritized planning과
                            비용이 같다. 그 세 경우에는 prioritized planning의 해도 이미 최적이었다는 뜻이다.
                        </li>
                        <li>
                            <strong>agent 수에 지수적.</strong> 상태 공간의 크기는 <InlineMath math="|V|^k"/>다. 이
                            사이트의 20×20 맵에서는 agent가 두 대만 되어도 free 셀 수백 개의 제곱이다. Manhattan
                            heuristic이 실제 거리와 일치하는 <code>open01_cross</code>에서는 coupled 탐색이 두 번의
                            순차 탐색보다 적게 확장한다(18 vs 35). 반면 미로에서는 같은 비용 66을 얻는 데 joint
                            상태를 <em>10,344</em>개 확장한다. prioritized planning은 1,375개였다. 위에서 보았듯이 이 확장의
                            대부분은 Manhattan heuristic이 미로의 거리를 작게 추정하기 때문에 생긴다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The procedure is one A* loop over joint states. Only the definitions of a state and a legal
                    transition differ from the single-agent case. Time is not part of the state. Arrival times
                    appear only in the reconstructed paths, so expansion events in the trace have no timestep
                    field.
                </p>}
                ko={<p>
                    절차는 joint 상태 위에서 도는 A* 루프 하나다. 단일 agent 탐색과 다른 점은 상태와 허용되는 전이의
                    정의뿐이다. 시간은 상태에 들어가지 않는다. 도착 시간은 재구성한 경로에서만 나타나므로, trace의
                    확장 이벤트에도 시각 필드가 없다.
                </p>}
            />
            <Pseudocode code={`if start_i = start_j for some i ≠ j: return failure                      # 1
s ← (start_0, …, start_{k−1});  g[s] ← 0;  OPEN ← {(h(s), seq₁)}   # 2
while OPEN not empty:
    s ← pop_min(OPEN); if s ∈ CLOSED skip, else CLOSED += {s}       # 3
    emit node_expanded(flatten(s), g[s])                             # 4
    if s = (goal_0, …, goal_{k−1}): reconstruct chain, return paths  # 5
    actions_i ← {c_i}          if c_i = goal_i   (arrived: stay)      # 6
              ← neighbors(c_i) otherwise         (up/down/left/right/wait)
    for δ ∈ actions_0 × ⋯ × actions_{k−1} in product order           # 7
        skip δ on vertex or edge conflict                            # 8
        g₂ ← g[s] + #{i : c_i ≠ goal_i}                              # 9
        push (g₂ + h(succ), next seq) iff g₂ < g[succ]               # 10`}
    />
            <T
                en={<ol>
                    <li>If two agents share a cell at <InlineMath math="t=0"/> the instance is unsolvable,
                        because no joint state can separate them. The search reports failure without
                        expanding anything.</li>
                    <li>The start state is the tuple of starts, and{" "}
                        <InlineMath math="h(s) = \sum_k d(c_k, g_k)"/> (Manhattan per agent). The frontier
                        is a min-heap on <InlineMath math="(f, \text{seq})"/> with ties broken by push order.</li>
                    <li>Lazy deletion: a state is expanded the first time it is popped and never again.
                        The heuristic is consistent, so the first pop already carries the optimal{" "}
                        <InlineMath math="g"/> (proof below).</li>
                    <li>Each expansion emits one trace event with the flattened joint state. It has no agent
                        field and no timestep field, since a joint state has neither.</li>
                    <li>Popping the goal tuple ends the search. The reversed parent chain is the joint
                        path, and agent <InlineMath math="k"/>’s space-time path is its coordinate sequence up
                        to its first arrival.</li>
                    <li>An arrived agent's action list contains only the self-loop on its goal cell. This is
                        how stay-at-target is enforced, so no separate check is needed.</li>
                    <li>Successors are the cartesian product of the per-agent action lists, enumerated in
                        a fixed order with the last agent varying fastest.</li>
                    <li>A combination that repeats a cell (vertex) or swaps a pair across the step (edge)
                        is not an edge of the product graph, so it is skipped.</li>
                    <li>The step cost is the number of still-unarrived agents. Summed over steps, it gives
                        the sum-of-costs.</li>
                    <li>A successor is pushed only if it improves on the best known{" "}
                        <InlineMath math="g"/>. Older entries for the same state may remain in the frontier with
                        a worse <InlineMath math="g"/>. They are skipped at pop, as in step 3.</li>
                </ol>}
                ko={<ol>
                    <li><InlineMath math="t=0"/>에 두 agent가 한 셀에 있으면 어떤 joint 상태로도 둘을 분리할 수
                        없으므로 풀 수 없는 instance다. 아무것도 확장하지 않고 실패를 보고한다.</li>
                    <li>시작 상태는 start들의 tuple이고{" "}
                        <InlineMath math="h(s) = \sum_k d(c_k, g_k)"/>(agent별 Manhattan 거리의 합)이다. frontier는{" "}
                        <InlineMath math="(f, \text{seq})"/> 기준 min-heap이며 동률은 push 순서로 깬다.</li>
                    <li>lazy deletion을 쓴다. 상태는 처음 pop될 때 한 번만 확장한다. heuristic이 consistent하므로
                        첫 pop의 <InlineMath math="g"/>가 이미 최적이다 (증명은 아래).</li>
                    <li>확장할 때마다 flatten한 joint 상태를 담은 trace 이벤트를 하나 낸다. joint 상태에는 agent
                        번호도 시각도 없으므로 이벤트에도 그 필드가 없다.</li>
                    <li>goal tuple을 pop하면 탐색이 끝난다. parent chain을 뒤집으면 joint 경로가 되고, agent{" "}
                        <InlineMath math="k"/>의 space-time 경로는 첫 도착까지의 좌표 수열이다.</li>
                    <li>도착한 agent의 행동 목록에는 goal 셀 위의 self-loop만 있다. stay-at-target이 이렇게
                        보장되므로 따로 검사할 필요가 없다.</li>
                    <li>successor는 agent별 행동 목록의 cartesian product이고, 마지막 agent가 가장 빨리 바뀌는
                        고정 순서로 열거한다.</li>
                    <li>두 agent가 같은 셀에 들어가는 조합(vertex)이나 한 스텝에 셀을 맞바꾸는 조합(edge)은 product
                        graph의 edge가 아니므로 건너뛴다.</li>
                    <li>스텝 비용은 아직 도착하지 않은 agent의 수다. 이를 스텝마다 더한 값이 sum-of-costs다.</li>
                    <li>지금까지 알려진 <InlineMath math="g"/>보다 나아질 때만 successor를 push한다. 같은 상태의 더
                        나쁜 <InlineMath math="g"/>를 가진 이전 항목이 frontier에 남아 있을 수 있는데, 3단계처럼
                        pop할 때 건너뛴다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        Take the 3×3 open grid with agent 0 from (1,0) to (1,2) and agent 1 from (0,1) to (2,1). The start
                        state has <InlineMath math="g = 0"/> and <InlineMath math="h = 2 + 2 = 4"/>. Each agent has four next
                        cells (three neighbors and wait), which gives 16 combinations. Two of them put both agents on the same
                        cell, (1,1) or (0,0), so 14 successors remain. The table lists every state that the repository's
                        planner expands, in order.
                    </p>
                    <table>
                        <thead><tr><th>#</th><th>Agent 0</th><th>Agent 1</th><th><InlineMath math="g"/></th><th><InlineMath math="h"/></th><th><InlineMath math="f"/></th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>(1,0)</td><td>(0,1)</td><td>0</td><td>2 + 2</td><td>4</td></tr>
                        <tr><td>2</td><td>(1,1)</td><td>(0,1)</td><td>2</td><td>1 + 2</td><td>5</td></tr>
                        <tr><td>3</td><td>(1,0)</td><td>(1,1)</td><td>2</td><td>2 + 1</td><td>5</td></tr>
                        <tr><td>4</td><td>(1,2) goal</td><td>(1,1)</td><td>4</td><td>0 + 1</td><td>5</td></tr>
                        <tr><td>5</td><td>(1,1)</td><td>(2,1) goal</td><td>4</td><td>1 + 0</td><td>5</td></tr>
                        <tr><td>6</td><td>(1,2) goal</td><td>(2,1) goal</td><td>5</td><td>0</td><td>5</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The only successor with <InlineMath math="f = 4"/> would be the one with both agents at the center,
                        which is a vertex conflict. The best legal value is therefore 5, reached by letting either agent wait. In
                        row 2 the first joint step costs 2, since both agents are still on their way, although agent 1 only
                        waited. In row 4 agent 0 has arrived, so the last step costs 1. The total is{" "}
                        <InlineMath math="2 + 2 + 1 = 5"/>, which equals the arrival times <InlineMath math="T_0 + T_1 = 2 + 3"/>.
                    </p>
                    <h3>Operator decomposition and independence detection</h3>
                    <p>
                        Standley (2010) proposed two improvements to this search. They are described here because later solvers
                        build on them. <em>This repository implements neither.</em>
                    </p>
                    <p>
                        <strong>Operator decomposition (OD)</strong> assigns the actions one agent at a time. States in which only
                        some agents have received an action are called <em>intermediate states</em>, and the others{" "}
                        <em>standard states</em>. One time step becomes <InlineMath math="k"/> levels of the search with at most 5
                        children each, in place of one level with <InlineMath math="5^k"/>. In the example, the start generates
                        only the four actions of agent 0. Their <InlineMath math="f"/> values are 4 for moving to the center, 5 for
                        waiting and 6 for the two moves away. Expanding the first one generates the three actions of agent 1 that
                        do not enter the center. That makes 7 generated nodes instead of 14 before the first standard state with{" "}
                        <InlineMath math="f = 5"/> is available. If the heuristic is perfect and the optimal plan has{" "}
                        <InlineMath math="\tau"/> steps, the numbers of generated nodes compare as follows:
                    </p>
                    <BlockMath math="N_{\text{joint}} \approx 5^{k}\, \tau, \qquad N_{\text{OD}} \le 5\, k\, \tau"/>
                    <Terms items={[
                        ["N_{\\text{joint}},\\; N_{\\text{OD}}", <>new term: nodes generated by the standard joint search and by OD</>],
                        ["k", <>number of agents</>],
                        ["\\tau", <>new term: number of time steps of the optimal plan</>],
                        ["5", <>actions per agent on a 4-connected grid. Standley's paper uses 8-connected grids, where this number is 9</>],
                    ]}/>
                    <p>
                        With an imperfect heuristic both numbers still grow exponentially with <InlineMath math="k"/>.
                    </p>
                    <p>
                        <strong>Independence detection (ID)</strong> first plans every agent alone. If the paths of two groups
                        conflict, it looks for another optimal path that avoids the conflict, and if there is none it merges the two groups and plans
                        them jointly. The result is optimal because of the following bound. Restricting an optimal joint plan to
                        one group gives a feasible plan for that group:
                    </p>
                    <BlockMath math="C^{*} = \sum_{m} \sum_{i \in G_m} T_i^{*} \;\ge\; \sum_{m} C^{*}(G_m)"/>
                    <Terms items={[
                        ["C^{*}", <>new term: optimal sum of costs of the whole instance</>],
                        ["G_m", <>new term: the <InlineMath math="m"/>-th group of agents. The groups are disjoint and cover all agents</>],
                        ["T_i^{*}", <>arrival time of agent <InlineMath math="i"/> in an optimal plan of the whole instance</>],
                        ["C^{*}(G_m)", <>new term: optimal sum of costs when only the agents in <InlineMath math="G_m"/> exist</>],
                    ]}/>
                    <p>
                        If the group plans have no conflict with each other, together they form a plan whose cost is the right
                        side, so the inequality is an equality. The running time is then dominated by the largest group, and the
                        exponent drops from the number of agents to the size of that group.
                    </p>
                </>}
                ko={<>
                    <p>
                        3×3 빈 격자에서 agent 0은 (1,0)에서 (1,2)로, agent 1은 (0,1)에서 (2,1)로 간다. 시작 상태는{" "}
                        <InlineMath math="g = 0"/>, <InlineMath math="h = 2 + 2 = 4"/>다. 각 agent의 다음 셀 후보는 이웃 셋과 wait로 네
                        개씩이므로 조합은 16개다. 이 가운데 두 agent가 (1,1)이나 (0,0)에 함께 들어가는 조합 둘을 빼면 successor는
                        14개다. 저장소의 planner가 확장하는 상태를 순서대로 모두 적으면 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>#</th><th>Agent 0</th><th>Agent 1</th><th><InlineMath math="g"/></th><th><InlineMath math="h"/></th><th><InlineMath math="f"/></th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>(1,0)</td><td>(0,1)</td><td>0</td><td>2 + 2</td><td>4</td></tr>
                        <tr><td>2</td><td>(1,1)</td><td>(0,1)</td><td>2</td><td>1 + 2</td><td>5</td></tr>
                        <tr><td>3</td><td>(1,0)</td><td>(1,1)</td><td>2</td><td>2 + 1</td><td>5</td></tr>
                        <tr><td>4</td><td>(1,2) goal</td><td>(1,1)</td><td>4</td><td>0 + 1</td><td>5</td></tr>
                        <tr><td>5</td><td>(1,1)</td><td>(2,1) goal</td><td>4</td><td>1 + 0</td><td>5</td></tr>
                        <tr><td>6</td><td>(1,2) goal</td><td>(2,1) goal</td><td>5</td><td>0</td><td>5</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <InlineMath math="f = 4"/>가 되는 successor는 두 agent가 모두 가운데로 가는 경우뿐인데, 이는 vertex conflict다.
                        허용되는 successor의 최솟값은 한쪽이 기다릴 때의 5다. 2행에서 첫 joint 스텝의 비용은 2다. agent 1은 기다리기만
                        했지만 아직 도착하지 않았으므로 비용을 낸다. 4행에서는 agent 0이 도착했으므로 마지막 스텝의 비용은 1이다. 합은{" "}
                        <InlineMath math="2 + 2 + 1 = 5"/>이고, 도착 시각의 합 <InlineMath math="T_0 + T_1 = 2 + 3"/>과 같다.
                    </p>
                    <h3>Operator decomposition과 independence detection</h3>
                    <p>
                        Standley(2010)는 이 탐색을 개선하는 방법 두 가지를 제안했다. 이후의 solver들이 이를 바탕으로 하므로 여기서
                        설명한다. <em>이 저장소에는 둘 다 구현되어 있지 않다.</em>
                    </p>
                    <p>
                        <strong>Operator decomposition(OD)</strong>은 agent 하나씩 차례로 행동을 정한다. 일부 agent만 행동이 정해진
                        상태를 <em>intermediate state</em>, 나머지를 <em>standard state</em>라 한다. 자식이{" "}
                        <InlineMath math="5^k"/>개인 층 하나가 자식이 최대 5개인 층 <InlineMath math="k"/>개로 바뀐다. 위 예제에서는
                        시작 상태에서 agent 0의 행동 네 가지만 생성한다. <InlineMath math="f"/>는 가운데로 가면 4, 기다리면 5, 멀어지는
                        두 이동은 6이다. 첫 번째 것을 확장하면 가운데로 들어가지 않는 agent 1의 행동 세 가지가 생긴다.{" "}
                        <InlineMath math="f = 5"/>인 standard state를 처음 얻을 때까지 생성한 노드는 14개가 아니라 7개다. heuristic이
                        완벽하고 최적 계획이 <InlineMath math="\tau"/> 스텝이면 생성 노드 수는 다음과 같이 비교된다.
                    </p>
                    <BlockMath math="N_{\text{joint}} \approx 5^{k}\, \tau, \qquad N_{\text{OD}} \le 5\, k\, \tau"/>
                    <Terms items={[
                        ["N_{\\text{joint}},\\; N_{\\text{OD}}", <>새로 추가된 항. 기본 joint 탐색과 OD가 생성하는 노드 수</>],
                        ["k", <>agent 수</>],
                        ["\\tau", <>새로 추가된 항. 최적 계획의 time step 수</>],
                        ["5", <>4-connected 격자에서 agent당 행동 수. Standley의 논문은 8-connected 격자를 쓰므로 9다</>],
                    ]}/>
                    <p>
                        heuristic이 완벽하지 않으면 두 값 모두 여전히 <InlineMath math="k"/>에 대해 지수적으로 증가한다.
                    </p>
                    <p>
                        <strong>Independence detection(ID)</strong>은 먼저 모든 agent를 따로 계획한다. 두 그룹의 경로가 충돌하면 충돌을
                        피하는 다른 최적 경로를 찾고, 없으면 두 그룹을 합쳐 함께 계획한다. 결과가 최적인 이유는 다음 부등식에 있다. 전체
                        최적 계획에서 한 그룹의 경로만 남겨도 그 그룹의 올바른 계획이 되기 때문이다.
                    </p>
                    <BlockMath math="C^{*} = \sum_{m} \sum_{i \in G_m} T_i^{*} \;\ge\; \sum_{m} C^{*}(G_m)"/>
                    <Terms items={[
                        ["C^{*}", <>새로 추가된 항. 전체 instance의 최적 sum of costs</>],
                        ["G_m", <>새로 추가된 항. <InlineMath math="m"/>번째 agent 그룹. 그룹들은 겹치지 않고 모든 agent를 포함한다</>],
                        ["T_i^{*}", <>전체 instance의 최적 계획에서 agent <InlineMath math="i"/>의 도착 시각</>],
                        ["C^{*}(G_m)", <>새로 추가된 항. <InlineMath math="G_m"/>의 agent만 있을 때의 최적 sum of costs</>],
                    ]}/>
                    <p>
                        그룹별 계획이 서로 충돌하지 않으면 이들을 합친 계획의 비용이 우변과 같으므로 등호가 성립한다. 이때 실행 시간은
                        가장 큰 그룹이 좌우하며, 지수는 전체 agent 수에서 그 그룹의 크기로 줄어든다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    The guarantees are those of A* on a finite graph, and the limitation is scalability. The
                    proof below shows why the lazy-deletion search never needs to re-open a state, and why
                    counting unarrived agents at each step adds up to the sum of arrival times.
                </p>}
                ko={<p>
                    보장은 유한 그래프 위의 A*가 주는 보장과 같고, 한계는 확장성이다. 아래 증명에서는 lazy
                    deletion 탐색이 왜 상태를 다시 열 필요가 없는지, 스텝마다 도착하지 않은 agent 수를 더하면 왜
                    도착 시간의 합이 되는지 보인다.
                </p>}
            />
            <Proof title={t("Theorem (optimality and completeness)", "정리 (최적성과 completeness)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Among conflict-free joint plans in which every agent stays
                            at its goal after first reaching it, the search returns one minimizing{" "}
                            <InlineMath math="\sum_k T_k"/>. It reports failure only when no such plan exists.
                        </p>
                        <p>
                            <strong>Proof.</strong> The legal transitions define an implicit graph on{" "}
                            <InlineMath math="V^k"/> whose edges carry the step costs above. Joint plans of the
                            kind in the claim correspond to paths from the start tuple to the goal tuple. Each agent
                            contributes 1 per step until it arrives and 0 after, so such a path costs{" "}
                            <InlineMath math="\sum_k T_k"/>.
                        </p>
                        <p>
                            On that graph <InlineMath math="h(s) = \sum_k d(c_k, g_k)"/> is admissible, because
                            each unarrived agent needs at least its Manhattan distance in further steps and pays
                            1 for each. It is also consistent: one joint step reduces the distance of each
                            unarrived agent by at most 1, and that agent pays 1 for the step. A* with a
                            consistent heuristic pops every state for the first time at its optimal{" "}
                            <InlineMath math="g"/>. A later discovery can never undercut that value, so lazy
                            deletion needs no re-opening. Popping the goal tuple therefore yields an optimal joint
                            path, and following the parent chain converts it into per-agent space-time paths of
                            the same cost.
                        </p>
                        <p>
                            If the frontier empties instead, every reachable joint state has been expanded. A plan
                            would be a path to the goal tuple, so the goal tuple would have been reachable and
                            popped, a contradiction. An empty frontier therefore proves that no plan exists.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 각 agent가 goal에 처음 닿은 뒤 계속 머무는 conflict-free joint 계획
                            가운데 <InlineMath math="\sum_k T_k"/>가 최소인 것을 반환한다. 그런 계획이 없을 때에만
                            실패를 보고한다.
                        </p>
                        <p>
                            <strong>증명.</strong> 허용되는 전이는 <InlineMath math="V^k"/> 위에 위의 스텝 비용을 가진
                            그래프를 정의한다. 주장에서 말한 joint 계획은 시작 tuple에서 goal tuple까지 가는 경로에
                            대응한다. 각 agent는 도착할 때까지 스텝당 1을, 그 뒤로는 0을 내므로 이런 경로의 비용은{" "}
                            <InlineMath math="\sum_k T_k"/>다.
                        </p>
                        <p>
                            이 그래프에서 <InlineMath math="h(s) = \sum_k d(c_k, g_k)"/>는 admissible하다. 도착하지
                            않은 agent는 적어도 Manhattan 거리만큼 스텝이 더 필요하고 스텝마다 1을 내기 때문이다.
                            또한 consistent하다. joint 스텝 하나에서 도착하지 않은 각 agent의 거리는 최대 1
                            줄어들고, 그 agent는 그 스텝에 비용 1을 낸다. heuristic이 consistent하면 A*는 모든 상태를
                            처음 pop할 때 최적 <InlineMath math="g"/>를 갖는다. 나중에 더 작은 값이 발견될 수 없으므로
                            재확장이 필요 없다. 따라서 goal tuple을 pop하면 최적 joint 경로를 얻고, parent chain을
                            따라가면 비용이 같은 agent별 space-time 경로가 나온다.
                        </p>
                        <p>
                            반대로 frontier가 비었다면 도달 가능한 모든 joint 상태를 확장한 것이다. 계획이
                            있었다면 goal tuple이 도달 가능했을 것이고 이미 pop되었을 것이므로 모순이다. 따라서 빈
                            frontier는 계획이 없음을 증명한다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <T
                en={<>
                    <h3>An instance outside the model</h3>
                    <p>
                        The restriction to plans that never leave a goal matters. Consider a corridor of three cells (0,0),
                        (0,1), (0,2) with one more cell (1,1) below the middle. Agent 0 starts at its goal (0,1), and agent 1
                        goes from (0,0) to (0,2). The planner expands one state and reports failure, because agent 0 is fixed at
                        (0,1) and the corridor is blocked. A valid MAPF plan does exist: agent 0 moves to (1,1) at step 1 and
                        returns at step 2, while agent 1 passes through. Its sum of costs is 4, and CBS finds it. To cover such
                        plans, the state would need one more bit per agent that says whether the agent has finally arrived. This
                        multiplies the number of states by up to <InlineMath math="2^k"/>.
                    </p>
                </>}
                ko={<>
                    <h3>모델 밖의 instance</h3>
                    <p>
                        goal을 떠나지 않는 계획만 다룬다는 제한 때문에 풀지 못하는 instance가 있다. 세 셀 (0,0), (0,1), (0,2)로 된
                        통로가 있고 가운데 셀 아래에 (1,1)이 하나 더 있다고 하자. agent 0은 처음부터 goal (0,1)에 있고, agent 1은
                        (0,0)에서 (0,2)로 간다. agent 0이 (0,1)에 고정되어 통로가 막히므로 planner는 상태 하나를 확장하고 실패를
                        보고한다. 그러나 올바른 MAPF 계획은 있다. agent 0이 스텝 1에 (1,1)로 비켰다가 스텝 2에 돌아오고, 그 사이에
                        agent 1이 지나가면 된다. sum of costs는 4이며 CBS는 이 해를 찾는다. 이런 계획까지 다루려면 최종 도착
                        여부를 나타내는 비트를 agent마다 상태에 넣어야 하고, 상태 수는 최대 <InlineMath math="2^k"/>배가 된다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    These are the same three scenarios as on the prioritized page. The sandbox is limited to two
                    agents because the state space grows as <InlineMath math="|V|^k"/>. Each expansion covers both
                    agents at once, since a joint state is being expanded. The costs match the prioritized page
                    (66 / 33 / 30), so on these scenarios the fixed priority order happened to be optimal already.
                    The number of expansions differs. <code>maze01_two</code> takes 10,344 joint expansions
                    where prioritized planning took 1,375. On <code>open01_cross</code> the Manhattan heuristic is
                    exact along both straight paths, and the coupled search is cheaper (18 vs 35).
                </p>}
                ko={<p>
                    prioritized planning 페이지와 같은 세 시나리오다. 상태 공간이 <InlineMath math="|V|^k"/>로 커지므로 이
                    sandbox는 agent를 두 대로 제한했다. 확장되는 것이 joint 상태이므로 확장 표시는 두 agent에
                    동시에 나타난다. 비용은 prioritized planning 페이지와 같다(66 / 33 / 30). 이 시나리오들에서는 고정된
                    우선순위 순서로도 이미 최적이었다는 뜻이다. 차이는 확장 수에 있다. <code>maze01_two</code>는
                    joint 확장이 10,344개이고 prioritized planning은 1,375개였다. <code>open01_cross</code>에서는 두 직선
                    경로 모두 Manhattan heuristic이 실제 거리와 같아서 coupled 탐색의 확장이 더 적다(18 vs 35).
                </p>}
            />
            <Sandbox maxAgents={2} label={t(
                "Live joint_astar sandbox, limited to two agents. Draw walls or drag endpoints to re-plan and replay",
                "라이브 joint_astar sandbox. agent는 두 대까지다. 벽을 그리거나 endpoint를 끌면 다시 계획하고 재생한다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version.
                    All three use the same heap tie-break and the same product enumeration order (agent order, last
                    agent fastest), so they produce the same trace on the same scenario. The code below is the
                    repository source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 heap tie-break와
                    product 열거 순서(agent 순서, 마지막 agent가 가장 빨리 바뀜)가 같아서 같은 시나리오에서 같은
                    trace를 낸다. 아래 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/search/joint_astar.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/search/joint_astar.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/search/joint_astar.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/search/joint_astar.hpp`,
                            },
                            {
                                name: "cpp/src/search/joint_astar.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/search/joint_astar.cpp`,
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
            <T en={<p>
                Joint-space search has no paper of its own, since it is A* applied to the product of the
                per-agent graphs. The references are the original A* paper, the paper that standardized the
                MAPF definitions of conflicts and cost used here, the paper on operator decomposition and
                independence detection, and the CBS paper, which names the sum of individual costs heuristic.
            </p>} ko={<p>
                joint-space 탐색은 agent별 그래프의 product에 A*를 적용한 것이라 따로 인용할 원논문이 없다. 대신
                A* 원논문, 여기서 쓴 MAPF의 conflict와 비용 정의를 정리한 논문, operator decomposition과 independence
                detection을 제안한 논문, sum of individual costs heuristic을 정의한 CBS 논문을 싣는다.
            </p>} />
            <ol>
                <li>
                    P. E. Hart, N. J. Nilsson, B. Raphael,{" "}
                    <a href="https://doi.org/10.1109/TSSC.1968.300136" target="_blank" rel="noopener noreferrer">
                        <em>A Formal Basis for the Heuristic Determination of Minimum Cost Paths</em>
                    </a>,
                    IEEE Transactions on Systems Science and Cybernetics, 1968.
                </li>
                <li>
                    R. Stern et al.,{" "}
                    <a href="https://doi.org/10.1609/socs.v10i1.18510" target="_blank" rel="noopener noreferrer">
                        <em>Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks</em>
                    </a>,
                    SoCS, 2019.
                </li>
                <li>
                    T. Standley,{" "}
                    <a href="https://doi.org/10.1609/aaai.v24i1.7564" target="_blank" rel="noopener noreferrer">
                        <em>Finding Optimal Solutions to Cooperative Pathfinding Problems</em>
                    </a>,
                    AAAI, 2010.
                </li>
                <li>
                    G. Sharon, R. Stern, A. Felner, N. R. Sturtevant,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2014.11.006" target="_blank" rel="noopener noreferrer">
                        <em>Conflict-Based Search for Optimal Multi-Agent Pathfinding</em>
                    </a>,
                    Artificial Intelligence, 2015.
                </li>
            </ol>
        </>
    )
}

export default JointAStar
