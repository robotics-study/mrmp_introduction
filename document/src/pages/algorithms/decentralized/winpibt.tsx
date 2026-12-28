import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runWinpibt} from "../../../libs/algorithms/winpibt";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/decentralized/winpibt.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/decentralized/winpibt.hpp?raw";
import cppImpl from "../../../../../cpp/src/decentralized/winpibt.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이 map/agents/window
// 변경에만 재실행한다. 파라미터는 window w(칩으로 1→2→3 순환)과 budget max_steps 둘.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>, _vmax: number[], win: number): TraceEvent[] =>
    runWinpibt(map, tasks, {window: win, max_steps: 500})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다. window 칩 기본값은 2 (저장소 config의
// 기본값과 동일): pocket01_swap에서 이 값이 칼날이다 (w ≤ 2 성공, w ≥ 3 교착).
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross", map: "open01", window: 2, agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", window: 2, agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
    {name: "pocket01_swap", map: "pocket01", window: 2, agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "tee01_head_on", map: "tee01", window: 2, agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "corridor01_head_on", map: "corridor01", window: 2, agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "maze01_two", map: "maze01", window: 2, agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]]},
]

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Winpibt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    PIBT looks one step ahead. An agent reacts only when another agent already wants its cell, so it may wait or
                    detour that planning a few steps ahead would have avoided. winPIBT (Okumura, Tamura and Défago, IJCAI-20 MAPF
                    workshop) extends PIBT with a time window. Each agent keeps a provisional path{" "}
                    <InlineMath math="\Pi_i"/> and extends it up to{" "}
                    <InlineMath math="w"/> steps ahead. The new steps are secured one by one in priority order, and an agent may
                    not reserve further ahead than agents of higher priority have. With <InlineMath math="w = 1"/> the
                    algorithm is similar to PIBT. As the window grows, agents fix more of their paths in advance, and the behavior becomes
                    closer to prioritized planning. A larger window is not always better: the swap on <code>pocket01</code>{" "}
                    succeeds for <InlineMath math="w \le 2"/> and fails for <InlineMath math="w \ge 3"/>.
                </p>}
                ko={<p>
                    PIBT는 한 스텝 앞만 본다. 다른 agent가 자기 셀을 요구할 때에야 반응하므로, 조금만 미리 알았다면 피할 수 있었던
                    대기나 우회가 생긴다. winPIBT(Okumura, Tamura, Défago, IJCAI-20 MAPF workshop)는 PIBT에 time window를 더한
                    알고리즘이다. 각 agent는 provisional path <InlineMath math="\Pi_i"/>를 두고 최대{" "}
                    <InlineMath math="w"/>스텝 앞까지 연장한다. 새 스텝은 우선순위 순서로 하나씩 확보하며, 우선순위가 높은
                    agent보다 더 먼 시각까지 예약할 수는 없다. <InlineMath math="w = 1"/>이면 PIBT와 비슷하다. window가 커질수록
                    경로를 더 멀리까지 미리 고정하므로 prioritized planning에 가까워진다. window가 크다고 항상 좋은 것은 아니다.{" "}
                    <code>pocket01</code>의 맞교환은 <InlineMath math="w \le 2"/>에서 성공하고{" "}
                    <InlineMath math="w \ge 3"/>에서 실패한다.
                </p>}
            />

            <h2>{t("Priority Inheritance over a Time Window", "Time window로 확장한 priority inheritance")}</h2>
            <T
                en={<>
                    <p>
                        In PIBT a choice is valid for one step only. In winPIBT each agent plans a path from its last secured cell
                        toward its goal and registers up to{" "}
                        <InlineMath math="w"/> new steps of it. The registered steps are then <em>secured</em> one at a time. Only
                        the secured part, up to step <InlineMath math="\ell_i"/>, restricts the other agents. Before securing step{" "}
                        <InlineMath math="t"/>, the agent makes whoever stands on that cell move on. As in PIBT, this is done by
                        priority inheritance. If the path of the occupant ends at an earlier step, it is first extended step by
                        step. A move into cell <InlineMath math="v"/> at step{" "}
                        <InlineMath math="\tau"/> is invalid if the secured path of another agent{" "}
                        <InlineMath math="j"/> occupies <InlineMath math="v"/> at any step in{" "}
                        <InlineMath math="[\tau, \min(\beta, \ell_j)]"/>, or if the two agents would swap cells.
                    </p>
                    <p>
                        The agent with the highest priority extends its path to{" "}
                        <InlineMath math="t + w"/>. Every other agent may extend only up to{" "}
                        <InlineMath math="\kappa"/>, the smallest secured length among the agents of higher priority. This keeps a
                        low-priority agent from blocking future cells of a high-priority one. With a large window the
                        highest-priority agent fixes much of its route before the others plan, as in prioritized planning. The
                        others then have to work around it, and the failures of prioritized planning can appear again.
                    </p>
                </>}
                ko={<>
                    <p>
                        PIBT의 선택은 한 스텝만 유효하다. winPIBT에서 각 agent는 마지막으로 확보한 셀에서 goal까지 경로를 세우고, 그중
                        새 스텝을 최대 <InlineMath math="w"/>개 등록한다. 등록한 스텝은 하나씩 <em>확보(secure)</em>한다. 다른 agent를 제약하는
                        것은 스텝 <InlineMath math="\ell_i"/>까지의 확보된 부분뿐이다. 스텝{" "}
                        <InlineMath math="t"/>를 확보하기 전에는 그 셀에 있는 agent를 먼저 비키게 한다. 방법은 PIBT와 같은
                        priority inheritance다. 점유자의 경로가 더 이른 스텝에서 끝나 있으면 먼저 한 스텝씩 연장시킨다. 스텝{" "}
                        <InlineMath math="\tau"/>에 셀 <InlineMath math="v"/>로 들어가는 이동은, 다른 agent{" "}
                        <InlineMath math="j"/>의 확보된 경로가 <InlineMath math="[\tau, \min(\beta, \ell_j)]"/> 중 어느 스텝에서든{" "}
                        <InlineMath math="v"/>를 점유하거나 두 agent가 셀을 맞바꾸게 되면 허용되지 않는다.
                    </p>
                    <p>
                        우선순위가 가장 높은 agent는 경로를 <InlineMath math="t + w"/>까지 연장한다. 나머지는{" "}
                        <InlineMath math="\kappa"/>까지만 연장할 수 있다. <InlineMath math="\kappa"/>는 우선순위가 더 높은 agent들이
                        확보한 길이 중 최솟값이다. 이 제한 덕분에 우선순위가 낮은 agent가 높은 agent의 미래 셀을 미리 막지 못한다.
                        window가 크면 우선순위가 가장 높은 agent가 다른 agent보다 먼저 경로의 상당 부분을 고정하므로 prioritized
                        planning과 비슷해진다. 나머지 agent는 그 경로를 피해야 하고, prioritized planning에서 보던 실패가 다시
                        나타날 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Effect of the window.</strong> <code>open01_cross</code> has no conflict and costs 33 at every
                            window. On <code>open01_swap</code> the cost is 30 for <InlineMath math="w = 1, 2, 3"/>, but the
                            makespan drops from 17 to 16 at <InlineMath math="w = 2"/>. Agent 1 sees the oncoming agent one step
                            earlier and sidesteps without waiting. On <code>pocket01_swap</code> the cost is 10 for{" "}
                            <InlineMath math="w \le 2"/>, and larger windows deadlock. On <code>maze01_two</code> the cost is 66 for{" "}
                            <InlineMath math="w \le 2"/> and rises to 70 at <InlineMath math="w = 3"/>.
                        </li>
                        <li>
                            <strong>Fewer calls, but heavier ones.</strong> One call can extend a path by several steps. On{" "}
                            <code>pocket01_swap</code> with <InlineMath math="w = 2"/> there are 9 calls, where PIBT makes 14
                            decisions. A single call does more work, because it may run a space-time A*. That search is not included
                            in <code>expanded_nodes</code>, which counts calls only.
                        </li>
                        <li>
                            <strong>Reachability, not completeness.</strong> By Theorem 4.3 of the paper, if every pair of adjacent
                            free cells lies on a simple cycle of length at least 3 and the window stays finite, every agent reaches
                            its goal in finite time. As with PIBT, this does not mean that all agents are on their goals together.{" "}
                            <code>tee01</code> and <code>corridor01</code> violate the condition, and the head-on swaps there fail at
                            every window we tried. Running out of budget does not prove that an instance is unsolvable.
                        </li>
                        <li>
                            <strong>Parameters.</strong> The window <InlineMath math="w"/> and the step budget. The{" "}
                            <InlineMath math="\varepsilon_i"/> values and the way the ideal path is computed, which the paper leaves
                            open, are fixed in the code.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>window 크기의 영향.</strong> <code>open01_cross</code>는 conflict가 없어 어떤 window에서도 비용이 33이다.{" "}
                            <code>open01_swap</code>의 비용은 <InlineMath math="w = 1, 2, 3"/>에서 모두 30이지만 makespan은{" "}
                            <InlineMath math="w = 2"/>에서 17에서 16으로 줄어든다. agent 1이 마주 오는 agent를 한 스텝 일찍 알아채고
                            기다리지 않고 비키기 때문이다. <code>pocket01_swap</code>은 <InlineMath math="w \le 2"/>에서 비용 10으로
                            풀리고, 그보다 큰 window에서는 deadlock에 빠진다. <code>maze01_two</code>의 비용은{" "}
                            <InlineMath math="w \le 2"/>에서 66이고 <InlineMath math="w = 3"/>에서 70으로 늘어난다.
                        </li>
                        <li>
                            <strong>호출 수는 줄지만 호출 하나가 무거워진다.</strong> 한 번의 호출로 경로를 여러 스텝 연장할 수 있다.{" "}
                            <InlineMath math="w = 2"/>일 때 <code>pocket01_swap</code>에서 호출은 9번이고, PIBT의 결정은 14번이다.
                            대신 호출 안에서 space-time A*를 돌릴 수 있어 한 번에 하는 일이 더 많다. <code>expanded_nodes</code>는 호출
                            횟수만 세고 이 탐색은 포함하지 않는다.
                        </li>
                        <li>
                            <strong>completeness가 아니라 reachability를 보장한다.</strong> 논문의 정리 4.3에 따르면, 인접한 빈 셀의 모든
                            쌍이 길이 3 이상의 simple cycle에 속하고 window가 유한하면 모든 agent가 유한한 시간 안에 goal에 도달한다.
                            PIBT와 마찬가지로 모두가 동시에 goal에 있게 된다는 뜻은 아니다. <code>tee01</code>과{" "}
                            <code>corridor01</code>은 이 조건을 만족하지 않으며, 시험한 모든 window에서 정면 맞교환에 실패한다. budget
                            소진이 해가 없다는 증명은 아니다.
                        </li>
                        <li>
                            <strong>파라미터.</strong> window <InlineMath math="w"/>와 step budget 두 개다. 논문이 정하지 않은{" "}
                            <InlineMath math="\varepsilon_i"/> 값과 이상 경로(ideal path)의 계산 방법은 코드에서 고정했다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<>
                    <p>
                        The procedure follows Algorithms 1 and 2 of the paper. Priorities are updated as in PIBT. In each round the
                        agents extend their provisional paths in decreasing priority order.
                    </p>
                    <BlockMath math="\varepsilon_i = \frac{k - 1 - i}{k}, \qquad p_i[t] = \begin{cases} \varepsilon_i & \pi_i[t] = g_i \\ p_i[t-1] + 1 & \text{otherwise} \end{cases}"/>
                    <Terms items={[
                        ["\\varepsilon_i,\\ k", <>Base priority of agent i, and the number of agents</>],
                        ["p_i[t],\\ \\pi_i[t],\\ g_i", <>Priority of agent i at step t, its cell at step t, and its goal</>],
                        ["\\Pi_i,\\ \\ell_i", <>Provisional path of agent i, and the last step secured on it. Nothing is decided for agent i after step <InlineMath math="\ell_i"/></>],
                        ["\\alpha = \\min(t + w, \\kappa)", <>Step up to which the path is extended in this round. κ is the smallest secured length among agents of higher priority. The highest-priority agent uses α = t + w</>],
                        ["\\beta", <>Last step considered when planning the path: the maximum of α and the last registered step of every agent. It is fixed when the call starts</>],
                    ]}/>
                    <p>
                        The ideal path is the BFS shortest route to the goal, followed by waits on the goal. If it conflicts with a
                        secured path, a space-time A* over (cell, step) states finds another one.
                    </p>
                </>}
                ko={<>
                    <p>
                        절차는 논문의 알고리즘 1과 2를 따른다. 우선순위는 PIBT와 같은 방식으로 갱신한다. 각 라운드에서 agent들은
                        우선순위가 높은 순서로 provisional path를 연장한다.
                    </p>
                    <BlockMath math="\varepsilon_i = \frac{k - 1 - i}{k}, \qquad p_i[t] = \begin{cases} \varepsilon_i & \pi_i[t] = g_i \\ p_i[t-1] + 1 & \text{그 외} \end{cases}"/>
                    <Terms items={[
                        ["\\varepsilon_i,\\ k", <>agent i의 기본 우선순위와 agent 수</>],
                        ["p_i[t],\\ \\pi_i[t],\\ g_i", <>스텝 t에서 agent i의 우선순위와 셀, 그리고 그 goal</>],
                        ["\\Pi_i,\\ \\ell_i", <>agent i의 provisional path와, 그중 마지막으로 확보한 스텝. <InlineMath math="\ell_i"/> 이후의 스텝은 아직 정해지지 않았다</>],
                        ["\\alpha = \\min(t + w, \\kappa)", <>이번 라운드에 경로를 연장할 목표 스텝. κ는 우선순위가 더 높은 agent들이 확보한 길이 중 최솟값이다. 우선순위가 가장 높은 agent는 α = t + w를 쓴다</>],
                        ["\\beta", <>경로를 세울 때 고려하는 마지막 스텝. α와 모든 agent의 마지막 등록 스텝 중 최댓값이며, 호출이 시작될 때 고정한다</>],
                    ]}/>
                    <p>
                        ideal path는 goal까지의 BFS 최단 경로에 goal에서의 대기를 이어 붙인 것이다. 이 경로가 다른 agent의 확보된
                        경로와 충돌하면 (셀, 스텝) 상태 위의 space-time A*로 다른 경로를 찾는다.
                    </p>
                </>}
            />
            <Pseudocode code={`# ── per instance, once ───────────────────────────────────────────────
DIST[g]: BFS distance table from each goal over free cells
ε_i ← (k−1−i)/k                                                # distinct base priorities, agent 0 highest
# ── every round t (Algorithm 2) ──────────────────────────────────────
while some agent is not on its goal and the budget holds:
    p_i ← ε_i if π_i[t] = g_i else p_i + 1                     # 1. same rule as PIBT
    for i in agents sorted by decreasing p:
        if ℓ_i ≤ t:                                            # nothing secured beyond step t yet
            α ← t + w            (highest priority)
            α ← min(t + w, κ)    (everyone else)
            winpibt(i, α)
        κ ← ℓ_i (highest priority) else min(κ, ℓ_i)
    t ← t + 1
# winpibt(i, α) (Algorithm 1)
    if ℓ_i ≥ α: return valid
    β ← max(α, last registered step of every agent)            # 2. fixed for this call
    Π ← ideal path of i from step ℓ_i that respects all secured paths up to β
    if none exists: wait in place until α, return invalid
    register steps ℓ_i+1 .. α of Π                             # 3. not yet visible to others
    for t from ℓ_i + 1 up to α:                                # 4. secure one step at a time
        ℓ_i ← t
        while some agent j has its path end on π_i[t] with ℓ_j < t−1:
            winpibt(j, ℓ_j + 1)                                # extend j by one step
        if some agent j has its path end on π_i[t] with ℓ_j = t−1:
            if not winpibt(j, t): drop steps t .. α, replan from step t−1, retry step t
                                  (if no path exists: wait until α, return invalid)
        if π_i[t] = g_i and t < α: re-plan the rest from the goal      # 5.
    return valid`}
            />
            <T
                en={<ol>
                    <li>Priorities are updated, and agents without a secured step beyond t extend their paths in decreasing
                        order. The highest-priority agent may use the whole window. The others are limited by κ.</li>
                    <li>A call plans the ideal path up to step β. The BFS route is tried first, and the space-time search is used
                        only when that route conflicts with a secured path.</li>
                    <li>All new steps are registered at once, but other agents only take the secured steps into account. A cell
                        that a secured path will use later is also forbidden, so nobody stops in front of an agent that is about
                        to pass.</li>
                    <li>Before step t counts as done, the cell must be free. An agent whose path ends there earlier than t − 1 is
                        extended step by step until it has caught up or left. An agent there at t − 1 inherits the priority and
                        must leave by step t. If it cannot, the unsecured steps are dropped and a new path is planned from step
                        t − 1.</li>
                    <li>Goals are fixed. An agent pushed off its goal has to return to it. Once an agent secures its goal, the
                        rest of its path is planned again from there, so that it stays if possible.</li>
                </ol>}
                ko={<ol>
                    <li>우선순위를 갱신하고, 스텝 t 이후를 아직 확보하지 않은 agent들이 높은 순서로 경로를 연장한다. 우선순위가
                        가장 높은 agent는 window 전체를 쓸 수 있고, 나머지는 κ로 제한된다.</li>
                    <li>호출은 스텝 β까지의 ideal path를 세운다. BFS 경로를 먼저 시도하고, 그 경로가 확보된 경로와 충돌할 때만
                        space-time 탐색을 쓴다.</li>
                    <li>새 스텝은 한꺼번에 등록하지만, 다른 agent는 확보된 스텝만 고려한다. 확보된 경로가 나중에 지나갈 셀에도
                        들어갈 수 없다. 곧 지나갈 agent의 앞을 막고 서는 일을 피하기 위해서다.</li>
                    <li>스텝 t를 확정하려면 그 셀이 비어야 한다. t − 1보다 일찍 그 셀에서 경로가 끝난 agent는 시각을 따라잡거나 셀을
                        떠날 때까지 한 스텝씩 연장한다. t − 1에 그 셀에 있는 agent는 우선순위를 상속받아 스텝 t까지 비켜야 한다.
                        비킬 수 없으면 확보하지 않은 스텝을 버리고 스텝 t − 1에서 경로를 다시 세운다.</li>
                    <li>goal은 고정이다. goal에서 밀려난 agent는 다시 돌아와야 한다. goal을 확보하면 그 뒤의 경로를 goal에서 다시
                        세워, 가능하면 그 자리에 머물게 한다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        The exchange on an open 2×3 grid from the PIBT page, with <InlineMath math="w = 2"/>. Agent 0 goes from (0,0) to
                        (0,2), agent 1 from (0,2) to (0,0), and agent 0 has the higher base priority. These are all five calls made by the
                        Python implementation. The last column gives the secured lengths after the call.
                    </p>
                    <table>
                        <thead><tr><th>Round</th><th>Call</th><th>What it does</th><th><InlineMath math="(\ell_0, \ell_1)"/></th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>winpibt(0, 2)</td><td>registers (0,1) for step 1 and (0,2) for step 2, and secures step 1. The path of agent 1 ends on (0,2) at step 0, so agent 1 has to be extended before step 2 can be secured</td><td></td></tr>
                        <tr><td></td><td>&nbsp;&nbsp;winpibt(1, 1)</td><td>(0,1) at step 1 and (0,2) at step 2 belong to agent 0. Agent 1 leaves to (1,2)</td><td>(2, 1)</td></tr>
                        <tr><td>0</td><td>winpibt(1, 2)</td><td><InlineMath math="\kappa = 2"/>, so agent 1 may extend up to step 2. It adds (1,1)</td><td>(2, 2)</td></tr>
                        <tr><td>2</td><td>winpibt(1, 4)</td><td>agent 0 is on its goal, so agent 1 has the highest priority. It adds (0,1) and (0,0)</td><td>(2, 4)</td></tr>
                        <tr><td>2</td><td>winpibt(0, 4)</td><td>agent 0 adds two waits on its goal</td><td>(4, 4)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        In round 1 both agents still have a secured step, so no call is made. The result has 6 moves and makespan 4, which
                        is optimal. PIBT needs makespan 5 for the same instance. The step gained is the one in which agent 1 waits
                        at (0,2) under PIBT. Here agent 0 secures (0,2) two steps in advance, and agent 1 learns in round 0 that it has to
                        leave.
                    </p>
                    <p>
                        <strong>Window 1.</strong> With <InlineMath math="w = 1"/> the same instance takes 10 moves and makespan 6, more
                        than PIBT, although the two methods are similar. After agent 1 has been pushed to (1,2), both (0,2) and (1,1)
                        are at distance 2 from its goal. PIBT prefers the unoccupied cell. The ideal path of winPIBT is the BFS
                        route of this implementation, which goes back through (0,2) and pushes agent 0 off its goal. The difference
                        comes from a tie-break and not from the window.
                    </p>
                    <p>
                        <strong>A longer window against livelock.</strong> On the ring of ten cells on which PIBT oscillates forever, winPIBT
                        fails for <InlineMath math="w = 1, 2, 3"/> and finds a plan with 10 moves for{" "}
                        <InlineMath math="w = 4, \dots, 8"/>. When the window is long enough, agent 0 secures its goal together with the following waits.
                        The secured cells block the short way, and agent 1 plans around the other side of the ring.
                    </p>
                </>}
                ko={<>
                    <p>
                        PIBT 페이지에서 본 빈 2×3 격자의 맞교환을 <InlineMath math="w = 2"/>로 푼다. agent 0은 (0,0)에서 (0,2)로, agent 1은
                        (0,2)에서 (0,0)으로 가며, 기본 우선순위는 agent 0이 더 높다. Python 구현이 실행한 호출 다섯 번을 모두 적었다. 마지막
                        열은 호출이 끝난 뒤의 확보 길이다.
                    </p>
                    <table>
                        <thead><tr><th>라운드</th><th>호출</th><th>처리</th><th><InlineMath math="(\ell_0, \ell_1)"/></th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>winpibt(0, 2)</td><td>스텝 1에 (0,1), 스텝 2에 (0,2)를 등록하고 스텝 1을 확보한다. agent 1의 경로가 스텝 0에 (0,2)에서 끝나 있으므로, 스텝 2를 확보하려면 먼저 agent 1을 연장해야 한다</td><td></td></tr>
                        <tr><td></td><td>&nbsp;&nbsp;winpibt(1, 1)</td><td>스텝 1의 (0,1)과 스텝 2의 (0,2)는 agent 0의 것이다. agent 1은 (1,2)로 비킨다</td><td>(2, 1)</td></tr>
                        <tr><td>0</td><td>winpibt(1, 2)</td><td><InlineMath math="\kappa = 2"/>이므로 스텝 2까지 연장할 수 있다. (1,1)을 더한다</td><td>(2, 2)</td></tr>
                        <tr><td>2</td><td>winpibt(1, 4)</td><td>agent 0이 goal에 있어 agent 1의 우선순위가 가장 높다. (0,1)과 (0,0)을 더한다</td><td>(2, 4)</td></tr>
                        <tr><td>2</td><td>winpibt(0, 4)</td><td>agent 0이 goal에서의 대기 두 스텝을 더한다</td><td>(4, 4)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        라운드 1에는 두 agent 모두 확보한 스텝이 남아 있어 호출이 없다. 결과는 이동 6번에 makespan 4로 최적이다. 같은
                        instance에서 PIBT의 makespan은 5다. 줄어든 한 스텝은 PIBT에서 agent 1이 (0,2)에서 기다린 스텝이다. 여기서는 agent
                        0이 (0,2)를 두 스텝 앞서 확보하므로, agent 1은 라운드 0에 이미 비켜야 한다는 것을 안다.
                    </p>
                    <p>
                        <strong>Window 1.</strong> <InlineMath math="w = 1"/>이면 PIBT와 비슷한 방법인데도 이동 10번에 makespan 6으로 PIBT보다
                        나쁘다. agent 1이 (1,2)로 밀려난 뒤 (0,2)와 (1,1)은 모두 goal까지의 거리가 2다. PIBT는 비어 있는 셀을 먼저 고른다.
                        winPIBT의 ideal path는 이 구현의 BFS 경로인데, 그 경로가 (0,2)로 돌아가면서 agent 0을 goal에서 밀어낸다. window가
                        아니라 tie-break에서 생긴 차이다.
                    </p>
                    <p>
                        <strong>긴 window와 livelock.</strong> PIBT가 끝없이 왕복하던 셀 10개짜리 고리에서 winPIBT는{" "}
                        <InlineMath math="w = 1, 2, 3"/>이면 실패하고 <InlineMath math="w = 4, \dots, 8"/>이면 이동 10번의 계획을 찾는다.
                        window가 충분히 길면 agent 0이 goal과 그 뒤의 대기까지 함께 확보한다. 확보된 셀이 짧은 쪽을 막으므로 agent 1은 고리의
                        반대편으로 돌아가는 경로를 세운다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    The guarantee has the same form as for PIBT. If every pair of adjacent free cells lies on a simple cycle of
                    length at least 3 (the paper calls such a graph <em>dodgeable</em>) and the window is finite, every agent
                    reaches its goal at some point. Being on the goals at the same time is not guaranteed, so this implementation
                    also stops at a step budget. Outside this condition the window size matters. On <code>pocket01_swap</code> with{" "}
                    <InlineMath math="w \ge 3"/>, agent 0 reserves the corridor past the pocket entrance before agent 1 gets
                    there, and the two agents deadlock.
                </p>}
                ko={<p>
                    보장의 형태는 PIBT와 같다. 인접한 빈 셀의 모든 쌍이 길이 3 이상의 simple cycle에 속하고(논문은 이런 그래프를{" "}
                    <em>dodgeable</em>이라 부른다) window가 유한하면, 모든 agent가 언젠가 한 번은 goal에 도달한다. 모두가 동시에
                    goal에 있는 것은 보장하지 않으므로, 이 구현은 step budget에서도 멈춘다. 이 조건을 벗어나면 window 크기에 따라
                    결과가 달라진다. <code>pocket01_swap</code>에서 <InlineMath math="w \ge 3"/>이면 agent 1이 pocket 입구에 닿기
                    전에 agent 0이 입구를 지나는 통로까지 예약해 버려 두 agent가 deadlock에 빠진다.
                </p>}
            />
            <Proof title={t("Theorem 4.3 (reachability with a finite window), outline", "정리 4.3 (유한한 window에서의 reachability) 개요")}>
                <T
                    en={<ol>
                        <li>An agent that has not reached its goal yet has a higher priority than every agent that has already
                            been on its goal. One such agent therefore has the highest priority overall.</li>
                        <li>From then on, the other agents cannot extend their paths beyond what this agent has secured, because of{" "}
                            <InlineMath math="\kappa"/>. Reservations made earlier are finite, since every window is finite, so
                            after finitely many steps they no longer restrict it.</li>
                        <li>On a dodgeable graph the agent can then move along any path it chooses (Lemma 4.2 of the paper). The
                            reason is the same as in Lemma 1 for PIBT: an occupant can always make room along the cycle. The agent
                            follows its shortest path and arrives in finite time.</li>
                        <li>Its priority is reset, and the next agent that has not arrived takes over. After finitely many such
                            phases every agent has been on its goal. <InlineMath math="\blacksquare"/></li>
                    </ol>}
                    ko={<ol>
                        <li>아직 goal에 도달한 적이 없는 agent는 이미 도달한 적이 있는 모든 agent보다 우선순위가 높다. 따라서 그런
                            agent 중 하나가 전체에서 가장 높은 우선순위를 갖는다.</li>
                        <li>그때부터 다른 agent는 <InlineMath math="\kappa"/> 때문에 이 agent가 확보한 시각보다 더 멀리 경로를 연장할
                            수 없다. 그전에 이루어진 예약은 window가 유한하므로 유한하고, 유한한 스텝 뒤에는 이 agent를 제약하지
                            않는다.</li>
                        <li>그러면 dodgeable 그래프에서 이 agent는 원하는 경로로 이동할 수 있다(논문의 보조정리 4.2). 이유는 PIBT의
                            보조정리 1과 같다. 점유자가 cycle을 따라 항상 자리를 비켜 줄 수 있기 때문이다. 이 agent는 최단 경로를
                            따라가 유한한 시간 안에 도착한다.</li>
                        <li>도착하면 우선순위가 초기화되고, 아직 도달하지 못한 다음 agent가 이어받는다. 이런 단계가 유한 번 지나면
                            모든 agent가 한 번은 goal에 도달한다. <InlineMath math="\blacksquare"/></li>
                    </ol>}
                />
            </Proof>

            <T
                en={<>
                    <h3>Choosing the window</h3>
                    <p>
                        The examples pull in opposite directions. A longer window removes the wait on the 2×3 grid and the livelock on the
                        ring, and it causes the deadlock on <code>pocket01</code>. On 1,999 random connected grids of up to 4×5
                        cells, on which every edge lies on a cycle and 2 to 4 agents move, the planner put all agents on their goals within
                        200 steps in 1,852, 1,881 and 1,894 cases for <InlineMath math="w = 1, 2, 3"/>. PIBT succeeded in 1,839. Where
                        agents can always step aside, a longer window helps slightly. In narrow parts without cycles it
                        should stay shorter than the distance at which an agent would reserve past the only place to yield. For{" "}
                        <code>pocket01_swap</code> that limit is 2.
                    </p>
                    <p>
                        The authors make the same observation in their experiments: the longer lookahead mitigates the livelocks of
                        PIBT, while PIBT gives lower cost on benchmark maps without explicit detours.
                    </p>
                    <p>
                        <em>Not implemented:</em> for iterative use the paper stops the reservation at the step at which the agent reaches its
                        goal, because it receives a new goal there. This repository treats one-shot MAPF, so agents reserve waits on
                        their goals up to step <InlineMath math="\alpha"/>, as in Algorithm 1 of the paper.
                    </p>
                </>}
                ko={<>
                    <h3>Window 크기 정하기</h3>
                    <p>
                        위 예제들이 가리키는 방향은 서로 다르다. 긴 window는 2×3 격자의 대기와 고리의 livelock을 없애지만{" "}
                        <code>pocket01</code>에서는 deadlock을 일으킨다. 모든 edge가 cycle에 속하는 최대 4×5 크기의 연결된 무작위 격자
                        1,999개에서 agent 2~4대로 실행했을 때, 200스텝 안에 모두가 goal에 있게 된 경우는{" "}
                        <InlineMath math="w = 1, 2, 3"/>에서 각각 1,852개, 1,881개, 1,894개였다. PIBT는 1,839개였다. 항상 비켜 줄 수 있는
                        곳에서는 window가 길수록 조금 낫다. cycle이 없는 좁은 구간에서는, 하나뿐인 비킬 자리를 지나쳐 예약하게 되는 길이보다
                        window가 짧아야 한다. <code>pocket01_swap</code>에서는 그 한계가 2다.
                    </p>
                    <p>
                        저자들의 실험 결과도 같다. 더 멀리 내다보면 PIBT의 livelock이 줄어들지만, 뚜렷한 우회로가 없는 benchmark 맵에서는
                        PIBT의 비용이 더 낮았다.
                    </p>
                    <p>
                        <em>구현하지 않은 부분.</em> iterative하게 쓸 때 논문은 agent가 goal에 도달하는 스텝까지만 예약한다. 그 시점에 새
                        goal을 받기 때문이다. 이 저장소는 one-shot MAPF를 다루므로 논문의 Algorithm 1처럼 스텝{" "}
                        <InlineMath math="\alpha"/>까지 goal에서의 대기를 예약한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. The chip changes the window through{" "}
                    <InlineMath math="w = 1 \to 2 \to 3"/>. On <code>pocket01_swap</code> with <InlineMath math="w = 2"/>, agent 1
                    steps into (0,4), lets agent 0 pass and returns to the corridor. The exchange takes 4 + 6 = 10 moves, as with
                    PIBT. With <InlineMath math="w = 3"/> agent 0 secures (1,2), (1,3) and (1,4) at once. Agent 1 can no longer
                    enter (1,4), which is the way to the pocket, and the run deadlocks. On <code>open01_swap</code> the cost is 30
                    at all three windows, and the makespan is 17 at <InlineMath math="w = 1"/> and 16 at{" "}
                    <InlineMath math="w = 2"/>. <code>open01_cross</code> is the same at every window.{" "}
                    <code>tee01_head_on</code> and <code>corridor01_head_on</code> deadlock at every window.{" "}
                    <code>maze01_two</code> costs 66 with 35 calls at <InlineMath math="w = 2"/>, where PIBT makes 66 decisions,
                    and 70 at <InlineMath math="w = 3"/>.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. 칩을 누르면 window가{" "}
                    <InlineMath math="w = 1 \to 2 \to 3"/>으로 바뀐다. <code>pocket01_swap</code>에서{" "}
                    <InlineMath math="w = 2"/>이면 agent 1이 (0,4)로 비켜 agent 0을 보낸 뒤 통로로 돌아온다. 이동은 PIBT와 같은 4 +
                    6 = 10번이다. <InlineMath math="w = 3"/>이면 agent 0이 (1,2), (1,3), (1,4)를 한꺼번에 확보한다. pocket으로 가는
                    길목인 (1,4)에 agent 1이 들어갈 수 없게 되어 deadlock에 빠진다. <code>open01_swap</code>의 비용은 세 window에서 모두 30이고,
                    makespan은 <InlineMath math="w = 1"/>에서 17, <InlineMath math="w = 2"/>에서 16이다.{" "}
                    <code>open01_cross</code>는 어떤 window에서도 같다. <code>tee01_head_on</code>과 <code>corridor01_head_on</code>은
                    어떤 window에서도 deadlock에 빠진다. <code>maze01_two</code>는 <InlineMath math="w = 2"/>에서 호출 35번으로 비용 66이고(PIBT의
                    결정은 66번이다), <InlineMath math="w = 3"/>에서는 비용이 70으로 늘어난다.
                </p>}
            />
            <Sandbox label={t(
                "Live winpibt sandbox. Draw walls, drag endpoints or add agents to re-plan and replay. The chip changes the window w",
                "라이브 winpibt sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 재생한다. 칩으로 window w를 바꾼다",
            )} windowHint={{
                en: "Time window w. Each agent reserves up to w steps ahead (w = 1 is similar to PIBT)",
                ko: "Time window w. 각 agent가 최대 w스텝 앞까지 예약한다 (w = 1이면 PIBT와 비슷하다)",
            }} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version. All three use
                    the same base priorities, BFS routes and space-time search tie-breaks, so they produce the same trace on the
                    same scenario. A path lists the agent's cell at every step up to the makespan, with waits as repeated cells.{" "}
                    <code>sum_of_costs</code> counts moves without waits, as on the PIBT page, and <code>expanded_nodes</code>{" "}
                    counts calls of <code>winpibt</code>. The code below is the repository source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 기본 우선순위, BFS 경로, space-time 탐색의
                    tie-break가 같아서 같은 시나리오에서 같은 trace를 낸다. 경로에는 makespan까지 모든 스텝의 셀을 기록하고, 대기는
                    같은 셀을 반복해 나타낸다. <code>sum_of_costs</code>는 PIBT 페이지처럼 대기를 뺀 이동만 세고,{" "}
                    <code>expanded_nodes</code>는 <code>winpibt</code> 호출 횟수를 센다. 아래 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/decentralized/winpibt.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/decentralized/winpibt.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/decentralized/winpibt.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/decentralized/winpibt.hpp`,
                            },
                            {
                                name: "cpp/src/decentralized/winpibt.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/decentralized/winpibt.cpp`,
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
                    K. Okumura, Y. Tamura, F. Défago,{" "}
                    <a href="https://arxiv.org/abs/1905.10149" target="_blank" rel="noopener noreferrer">
                        <em>winPIBT: Extended Prioritized Algorithm for Iterative Multi-agent Path Finding</em>
                    </a>,
                    IJCAI-20 MAPF workshop, 2020 (arXiv:1905.10149).
                </li>
                <li>
                    K. Okumura, M. Machida, F. Défago, Y. Tamura,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2022.103752" target="_blank" rel="noopener noreferrer">
                        <em>Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding</em>
                    </a>,
                    Artificial Intelligence 310, 103752, 2022 (arXiv:1901.11282).
                </li>
            </ol>
        </>
    )
}

export default Winpibt
