import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runPibt} from "../../../libs/algorithms/pibt";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/decentralized/pibt.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/decentralized/pibt.hpp?raw";
import cppImpl from "../../../../../cpp/src/decentralized/pibt.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이 map/agents 변경에만
// 재실행한다. 파라미터는 budget 하나뿐이다 (max_steps).
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runPibt(map, tasks, {max_steps: 500})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다.
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
    {name: "pocket01_swap", map: "pocket01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "tee01_head_on", map: "tee01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "corridor01_head_on", map: "corridor01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "maze01_two", map: "maze01", agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]]},
]

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Pibt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The planners so far compute complete paths before anyone moves. PIBT (Priority Inheritance with
                    Backtracking, Okumura et al., IJCAI 2019 / Artificial Intelligence 310, 2022) decides only the next step.
                    At every timestep the agents choose their next cell in decreasing priority order, preferring cells closer
                    to their own goal. If the chosen cell is occupied by an agent that has not decided yet, that agent{" "}
                    <strong>inherits the priority</strong> and has to decide where to move first. If it cannot make room, the
                    choice is undone and the next candidate is tried. This rules out vertex conflicts and swaps at every step.
                    Whether all agents reach their goals depends on the shape of the graph. Where an edge lies on no cycle, as
                    in a width-1 corridor, a pushed agent can be left with nowhere to go and the run stops making progress.
                </p>}
                ko={<p>
                    지금까지의 planner는 누구도 움직이기 전에 전체 경로를 계산했다. PIBT(Priority Inheritance with
                    Backtracking, Okumura et al., IJCAI 2019 / Artificial Intelligence 310, 2022)는 다음 한 스텝만 정한다. 매
                    스텝 우선순위가 높은 agent부터 다음 셀을 고르고, 자기 goal에 가까운 셀을 먼저 고려한다. 고른 셀에 아직
                    결정하지 않은 agent가 있으면 그 agent가 <strong>우선순위를 상속</strong>받아 어디로 비킬지 먼저 정한다. 비킬
                    수 없으면 선택을 취소하고 다음 후보를 시도한다. 이 방식으로 매 스텝 vertex conflict와 swap을 막는다. 모든
                    agent가 goal에 도달하는지는 그래프의 모양에 달려 있다. 폭 1 통로처럼 어떤 cycle에도 속하지 않는 edge가
                    있으면, 밀려난 agent가 갈 곳을 잃고 실행이 더 나아가지 못할 수 있다.
                </p>}
            />

            <h2>{t("Priority Inheritance and Backtracking", "Priority inheritance와 backtracking")}</h2>
            <T
                en={<>
                    <p>
                        Prioritized planning also uses priorities, but it plans one agent at a time and keeps each finished
                        path as a fixed reservation. A bad order can then leave a later agent without any path. PIBT keeps the
                        priorities and changes the rest. The priority <InlineMath math="p_i"/> is updated at every step. It is
                        reset to a base value <InlineMath math="\varepsilon_i \in [0, 1)"/> when the agent is on its goal and
                        increases by one otherwise. An agent that is still travelling therefore always outranks one that has
                        arrived. Instead of a path, each agent uses a table of BFS distances to its goal, computed once at the
                        start. A choice is valid for one step only, and nothing is reserved beyond it.
                    </p>
                    <p>
                        Compared with Push and Swap, priority inheritance plays the role of push: the agent in the way has to
                        move. There is no swap operation. The agent that inherits may not move into the current cell of the
                        agent pushing it. An agent further down the chain may move into the cell the first agent leaves, so
                        several agents can rotate around a cycle in one step. The paper describes PIBT as a combination of safe
                        push operations and says Push and Swap partly influenced it. On <code>tee01</code>, which Push and
                        Rotate solves, PIBT fails, because agent 1 is pushed back into the dead end and cannot return to the
                        junction. On <code>pocket01</code> agent 1 can step into the pocket, and the exchange takes 10 moves.
                    </p>
                </>}
                ko={<>
                    <p>
                        prioritized planning도 우선순위를 쓰지만, agent를 한 대씩 계획하고 완성된 경로를 고정된 예약으로 남긴다. 그래서
                        순서가 나쁘면 뒤의 agent가 경로를 찾지 못할 수 있다. PIBT는 우선순위만 남기고 나머지를 바꾼다. 우선순위{" "}
                        <InlineMath math="p_i"/>는 스텝마다 갱신한다. goal 위에 있으면 기본값{" "}
                        <InlineMath math="\varepsilon_i \in [0, 1)"/>로 되돌리고, 그렇지 않으면 1을 더한다. 따라서 이동 중인
                        agent의 우선순위는 도착한 agent보다 항상 높다. 경로 대신 각 agent는 goal까지의 BFS 거리 표를 쓴다. 이
                        표는 시작할 때 한 번만 계산한다. 한 번의 선택은 그 스텝에만 유효하고, 그 뒤의 셀은 예약하지 않는다.
                    </p>
                    <p>
                        Push and Swap과 비교하면 priority inheritance가 push의 역할을 한다. 길을 막은 agent가 비켜야 하기 때문이다.
                        swap에 해당하는 연산은 없다. 상속받은 agent는 자신을 미는 agent의 현재 셀로 들어갈 수 없다. 다만 체인의
                        더 뒤에 있는 agent는 첫 agent가 떠나는 셀로 들어갈 수 있으므로, 여러 agent가 한 스텝에 cycle을 따라 돌
                        수 있다. 논문은 PIBT를 안전한 push 연산의 조합으로 볼 수 있다고 설명하며, Push and Swap에서 일부 영향을
                        받았다고 밝힌다. Push and Rotate가 푼 <code>tee01</code>에서 PIBT는 실패한다. agent 1이 막다른 끝까지
                        밀려나 갈림길로 돌아올 수 없기 때문이다. <code>pocket01</code>에서는 agent 1이 pocket으로 비킬 수 있어 10번의
                        이동으로 자리를 바꾼다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Not optimal.</strong> Each agent looks one step ahead and nobody compares joint
                            alternatives. The result can still be close to the optimum. On <code>open01_swap</code> the agents
                            make 14 + 16 = 30 moves, against 36 for Push and Rotate. The cost here counts moves only. Agent 1
                            also waits once and arrives at step 17, so by arrival times the total is 31, one more than the CBS
                            optimum of 30.
                        </li>
                        <li>
                            <strong>Reachability, not completeness.</strong> By Theorem 1 of the paper, if every pair of
                            adjacent free cells lies on a simple cycle, every agent reaches its goal within{" "}
                            <InlineMath math="\mathrm{diam}(G) \cdot |A|"/> steps. The theorem does not say that all agents are on
                            their goals <em>at the same time</em>, which one-shot MAPF requires. This implementation runs until
                            they are, or until the step budget is used up. Running out of budget does not prove that the instance
                            is unsolvable.
                        </li>
                        <li>
                            <strong>Cost per step.</strong> Each agent decides exactly once per step and sorts at most{" "}
                            <InlineMath math="\Delta + 1"/> candidates, where <InlineMath math="\Delta"/> is the maximum degree.
                            With the distance tables computed beforehand (one BFS per goal,{" "}
                            <InlineMath math="O(|A| \cdot |E|)"/> in total) the sorting takes{" "}
                            <InlineMath math="O(\Delta \log \Delta)"/> per agent. <code>expanded_nodes</code> counts these
                            decisions. With two agents it is twice the makespan, for example 34 = 2 × 17 on{" "}
                            <code>open01_cross</code>.
                        </li>
                        <li>
                            <strong>Parameters.</strong> The only one is the step budget <code>max_steps</code>. The{" "}
                            <InlineMath math="\varepsilon_i"/> values and the tie-breaks between candidates, which the paper
                            leaves open, are fixed in the code: agent 0 has the highest base priority, unoccupied cells come
                            before occupied ones, and remaining ties follow row-major order.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>최적이 아니다.</strong> 각 agent는 한 스텝 앞만 보고, 여러 agent의 조합을 비교하지 않는다.
                            그래도 최적에 가까운 결과가 나올 수 있다. <code>open01_swap</code>에서는 14 + 16 = 30번 이동하며, Push
                            and Rotate는 36번이다. 여기서 비용은 이동만 센다. agent 1은 한 번 기다리고 스텝 17에 도착하므로 도착
                            시각으로 계산하면 합이 31이고, CBS의 최적값 30보다 1 크다.
                        </li>
                        <li>
                            <strong>completeness가 아니라 reachability를 보장한다.</strong> 논문의 정리 1에 따르면, 인접한 빈 셀의 모든
                            쌍이 어떤 simple cycle에 속할 때 모든 agent가{" "}
                            <InlineMath math="\mathrm{diam}(G) \cdot |A|"/>스텝 안에 goal에 도달한다. 그러나 one-shot MAPF가
                            요구하는 것처럼 모두가 <em>동시에</em> goal에 있게 된다는 뜻은 아니다. 이 구현은 모두가 동시에 goal에
                            있을 때까지, 또는 step budget을 다 쓸 때까지 실행한다. budget 소진이 해가 없다는 증명은 아니다.
                        </li>
                        <li>
                            <strong>스텝당 비용.</strong> 각 agent는 스텝마다 한 번만 결정하고, 최대{" "}
                            <InlineMath math="\Delta + 1"/>개의 후보를 정렬한다. <InlineMath math="\Delta"/>는 최대 degree다. 거리
                            표를 미리 계산해 두면(goal마다 BFS 한 번, 합쳐서 <InlineMath math="O(|A| \cdot |E|)"/>) 정렬은 agent당{" "}
                            <InlineMath math="O(\Delta \log \Delta)"/>이다. <code>expanded_nodes</code>는 이 결정 횟수를 센다. agent가
                            둘이면 makespan의 두 배이고, 예를 들어 <code>open01_cross</code>에서 34 = 2 × 17이다.
                        </li>
                        <li>
                            <strong>파라미터.</strong> step budget인 <code>max_steps</code> 하나뿐이다. 논문이 정하지 않은{" "}
                            <InlineMath math="\varepsilon_i"/> 값과 후보 사이의 tie-break는 코드에서 고정했다. agent 0의 기본
                            우선순위가 가장 높고, 빈 셀이 점유된 셀보다 먼저이며, 남은 동률은 row-major 순서를 따른다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<>
                    <p>
                        One round of decisions runs per timestep, and priority inheritance is a recursive call within the round.
                        The base values <InlineMath math="\varepsilon_i"/> are distinct, so no two priorities are ever equal.
                    </p>
                    <BlockMath math="\varepsilon_i = \frac{k - 1 - i}{k}, \qquad p_i[t] = \begin{cases} \varepsilon_i & \pi_i[t] = g_i \\ p_i[t-1] + 1 & \text{otherwise} \end{cases}"/>
                    <Terms items={[
                        ["\\varepsilon_i,\\ k", <>Base priority of agent i, and the number of agents</>],
                        ["p_i[t]", <>Priority of agent i at step t. It is at least 1 while the agent is travelling and below 1 on the goal</>],
                        ["\\pi_i[t],\\ g_i", <>Cell of agent i at step t, and its goal</>],
                        ["C_i", <>Candidates of agent i: <InlineMath math="\pi_i[t]"/> and its free neighbors, sorted by distance to the goal, then unoccupied before occupied, then row-major order. Used in the pseudocode below</>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        스텝마다 결정 라운드를 한 번 돌고, priority inheritance는 그 라운드 안의 재귀 호출이다. 기본값{" "}
                        <InlineMath math="\varepsilon_i"/>가 서로 다르므로 두 agent의 우선순위가 같아지는 일은 없다.
                    </p>
                    <BlockMath math="\varepsilon_i = \frac{k - 1 - i}{k}, \qquad p_i[t] = \begin{cases} \varepsilon_i & \pi_i[t] = g_i \\ p_i[t-1] + 1 & \text{그 외} \end{cases}"/>
                    <Terms items={[
                        ["\\varepsilon_i,\\ k", <>agent i의 기본 우선순위와 agent 수</>],
                        ["p_i[t]", <>스텝 t에서 agent i의 우선순위. 이동 중이면 1 이상이고 goal 위에서는 1보다 작다</>],
                        ["\\pi_i[t],\\ g_i", <>스텝 t에서 agent i의 셀과 그 goal</>],
                        ["C_i", <>agent i의 후보. <InlineMath math="\pi_i[t]"/>와 빈 이웃을 goal까지의 거리 순으로 정렬한다. 동률이면 점유되지 않은 셀이 먼저이고, 그다음은 row-major 순서다. 아래 pseudocode에서 쓴다</>],
                    ]}/>
                </>}
            />
            <Pseudocode code={`# ── per instance, once ───────────────────────────────────────────────
DIST[g]: BFS distance table from each goal over free cells
ε_i ← (k−1−i)/k                                                  # distinct base priorities, agent 0 highest
# ── every timestep t: one round ──────────────────────────────────────
while some agent is not on its goal and the budget holds:
    p_i ← ε_i if π_i[t] = g_i else p_i + 1                       # 1. priority update
    for i in agents sorted by decreasing p:
        if i still undecided: DECIDE(i, from = none)
    all agents move to π[t+1] together                           # 5. commit
# DECIDE(i, from)
    C_i ← {π_i[t]} ∪ Neigh(π_i[t]) sorted by (DIST[g_i], unoccupied first, row-major)   # 2.
    for v in C_i:
        if v already reserved this round: continue                # no vertex conflicts
        if from ≠ none and v = π_from[t]: continue               # no swaps
        reserve v for i                                          # 3. before the recursive call
        if v unoccupied, or its occupant already decided: return valid
        if DECIDE(occupant(v), from = i): return valid           # priority inheritance
        undo reservation                                           # 4. backtracking, try the next v
    π_i[t+1] ← π_i[t]; return invalid                            # nowhere to go`}
            />
            <T
                en={<ol>
                    <li>Priorities are updated, and agents decide in decreasing order. An agent that was already decided
                        through inheritance is skipped.</li>
                    <li>The candidates are the current cell and its free neighbors, sorted by distance to the agent's own
                        goal. Among equal distances an unoccupied cell comes first, which avoids unnecessary inheritance.</li>
                    <li>The cell is reserved before the recursive call, so the occupant cannot choose to stay there. If the
                        occupant has not decided yet, it decides now, and it may not choose the calling agent's current cell.</li>
                    <li>If the occupant has nowhere to go, the reservation is undone and the next candidate is tried. An agent that
                        runs out of candidates stays where it is and returns invalid. A call from the main loop never returns
                        invalid. If another agent had reserved the caller's cell, the caller would already have been decided
                        through inheritance, so its own cell is still available.</li>
                    <li>After every agent has decided, all of them move at the same time.</li>
                </ol>}
                ko={<ol>
                    <li>우선순위를 갱신하고, 높은 agent부터 결정한다. 상속을 통해 이미 결정된 agent는 건너뛴다.</li>
                    <li>후보는 현재 셀과 빈 이웃이고, 자기 goal까지의 거리 순으로 정렬한다. 거리가 같으면 점유되지 않은 셀을 먼저
                        본다. 불필요한 상속을 줄이기 위해서다.</li>
                    <li>재귀 호출을 하기 전에 셀을 예약한다. 그래야 점유자가 그 자리에 머무는 선택을 할 수 없다. 점유자가 아직
                        결정하지 않았다면 바로 결정하게 한다. 이때 호출한 agent의 현재 셀은 고를 수 없다.</li>
                    <li>점유자가 갈 곳이 없으면 예약을 취소하고 다음 후보를 시도한다. 후보를 모두 소진한 agent는 제자리에 남고
                        invalid를 반환한다. 메인 루프에서 부른 호출은 invalid로 끝나지 않는다. 다른 agent가 그 셀을 먼저
                        예약했다면 이 agent도 상속으로 이미 결정되었을 것이므로, 적어도 자기 셀은 남아 있다.</li>
                    <li>모든 agent가 결정을 마치면 동시에 이동한다.</li>
                </ol>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    If every pair of adjacent free cells lies on a simple cycle, the agent with the highest priority moves
                    closer to its goal at every step. The agents therefore reach their goals one after another. Without that
                    condition agents can block each other permanently. The paper illustrates this with an agent whose goal is
                    the cell of another agent that has no way out. In our maps this happens on <code>corridor01</code> and{" "}
                    <code>tee01</code>.
                </p>}
                ko={<p>
                    인접한 빈 셀의 모든 쌍이 어떤 simple cycle에 속하면, 우선순위가 가장 높은 agent는 스텝마다 goal에 한 칸씩
                    가까워진다. 그래서 agent들이 차례로 goal에 도달한다. 이 조건이 없으면 서로를 영원히 막을 수 있다. 논문은 한
                    agent의 goal이, 빠져나갈 곳 없는 다른 agent의 셀인 경우를 예로 든다. 이 사이트의 맵에서는{" "}
                    <code>corridor01</code>과 <code>tee01</code>에서 이런 일이 생긴다.
                </p>}
            />
            <Proof title={t("Lemma 1 (the highest-priority agent gets its preferred cell)", "보조정리 1 (우선순위가 가장 높은 agent는 원하는 셀을 얻는다)")}>
                <T
                    en={<>
                        <p>
                            Let <InlineMath math="a_1"/> be the agent with the highest priority at step{" "}
                            <InlineMath math="t"/> and <InlineMath math="v^{*}"/> the neighbor nearest to its goal. Assume a simple
                            cycle <InlineMath math="C = (\pi_1[t], v^{*}, \ldots)"/> of length at least 3 exists. The claim is
                            that <InlineMath math="a_1"/> moves to <InlineMath math="v^{*}"/>.
                        </p>
                        <ol>
                            <li><InlineMath math="a_1"/> decides first, so no cell is reserved yet. If{" "}
                                <InlineMath math="v^{*}"/> is unoccupied, <InlineMath math="a_1"/> gets it.</li>
                            <li>Otherwise let <InlineMath math="a_2"/> be the occupant, and suppose its call returns invalid. Then
                                it could not move to the next cell of <InlineMath math="C"/> either, so that cell is occupied by
                                an agent whose call also returned invalid.</li>
                            <li>Repeating the argument along <InlineMath math="C"/>, every cell of the cycle is occupied, and
                                every call returned invalid. The agent on the last cell, however, is adjacent to{" "}
                                <InlineMath math="\pi_1[t]"/>, which <InlineMath math="a_1"/> is leaving and nobody has reserved.
                                That agent can move there, so its call returns valid. This is a contradiction.{" "}
                                <InlineMath math="\blacksquare"/></li>
                        </ol>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="a_1"/>을 스텝 <InlineMath math="t"/>에서 우선순위가 가장 높은 agent,{" "}
                            <InlineMath math="v^{*}"/>를 그 goal에 가장 가까운 이웃이라 하자. 길이 3 이상의 simple cycle{" "}
                            <InlineMath math="C = (\pi_1[t], v^{*}, \ldots)"/>가 있다고 가정한다. 이때{" "}
                            <InlineMath math="a_1"/>이 <InlineMath math="v^{*}"/>로 이동함을 보인다.
                        </p>
                        <ol>
                            <li><InlineMath math="a_1"/>이 가장 먼저 결정하므로 아직 예약된 셀이 없다.{" "}
                                <InlineMath math="v^{*}"/>가 비어 있으면 <InlineMath math="a_1"/>이 차지한다.</li>
                            <li>그렇지 않으면 점유자를 <InlineMath math="a_2"/>라 하고, 그 호출이 invalid를 반환했다고 가정하자.
                                그러면 <InlineMath math="C"/>의 다음 셀로도 갈 수 없었다는 뜻이다. 따라서 그 셀에도 agent가 있고, 그
                                호출 역시 invalid를 반환했다.</li>
                            <li>같은 논리를 <InlineMath math="C"/>를 따라 반복하면 cycle의 모든 셀에 agent가 있고 모든 호출이
                                invalid다. 그런데 마지막 셀의 agent는 <InlineMath math="\pi_1[t]"/>와 인접해 있다. 이 셀은{" "}
                                <InlineMath math="a_1"/>이 떠나는 자리이고 아무도 예약하지 않았다. 그 agent는 여기로 이동할 수
                                있으므로 호출이 valid여야 한다. 모순이다. <InlineMath math="\blacksquare"/></li>
                        </ol>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem 1 (every agent reaches its goal within diam(G)·|A| steps)", "정리 1 (모든 agent가 diam(G)·|A|스텝 안에 goal에 도달한다)")}>
                <T
                    en={<ol>
                        <li>An agent that has not reached its goal yet has never been reset. Its priority is higher than that of
                            every agent that has already reached its goal at some point.</li>
                        <li>As long as such agents remain, one of them has the highest priority overall. By Lemma 1 it moves one
                            cell closer to its goal at every step and arrives within{" "}
                            <InlineMath math="\mathrm{diam}(G)"/> steps.</li>
                        <li>Its priority is then reset, and another agent that has not arrived yet takes its place. This happens at
                            most <InlineMath math="|A|"/> times, so every agent has been on its goal within{" "}
                            <InlineMath math="\mathrm{diam}(G) \cdot |A|"/> steps. <InlineMath math="\blacksquare"/></li>
                    </ol>}
                    ko={<ol>
                        <li>아직 goal에 도달한 적이 없는 agent는 우선순위가 초기화된 적도 없다. 따라서 한 번이라도 goal에 도달했던
                            모든 agent보다 우선순위가 높다.</li>
                        <li>그런 agent가 남아 있는 한, 전체에서 우선순위가 가장 높은 agent는 그중 하나다. 보조정리 1에 따라 스텝마다
                            goal에 한 칸씩 가까워지므로 <InlineMath math="\mathrm{diam}(G)"/>스텝 안에 도착한다.</li>
                        <li>도착하면 우선순위가 초기화되고, 아직 도달하지 못한 다른 agent가 그 자리를 이어받는다. 이런 일은 많아야{" "}
                            <InlineMath math="|A|"/>번 일어나므로 모든 agent가{" "}
                            <InlineMath math="\mathrm{diam}(G) \cdot |A|"/>스텝 안에 한 번은 goal에 도달한다.{" "}
                            <InlineMath math="\blacksquare"/></li>
                    </ol>}
                />
            </Proof>
            <T
                en={<p>
                    The theorem says that every agent <em>visits</em> its goal. An agent that has arrived can be pushed away again,
                    so all agents need not be on their goals at the same time. The paper therefore calls PIBT incomplete for
                    one-shot MAPF. On the tree-shaped maps <code>tee01</code> and <code>corridor01</code> the condition of the
                    theorem fails as well. Agent 0 pushes agent 1 back to the dead end. Agent 1 returns invalid, agent 0 stays in
                    place, and the same decision repeats until the budget runs out.
                </p>}
                ko={<p>
                    정리가 말하는 것은 모든 agent가 goal을 한 번은 <em>방문</em>한다는 것이다. 도착한 agent도 다시 밀려날 수 있으므로
                    모두가 동시에 goal에 있게 된다는 보장은 없다. 그래서 논문도 PIBT가 one-shot MAPF에 대해서는 complete하지 않다고
                    밝힌다. 트리 모양인 <code>tee01</code>과 <code>corridor01</code>에서는 정리의 조건도 성립하지 않는다. agent 0이
                    agent 1을 막다른 끝까지 민 뒤로는 agent 1이 invalid를 반환하고 agent 0은 제자리에 남는다. 이 결정이 budget이
                    끝날 때까지 되풀이된다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. Draw walls, drag a numbered dot or its ring to move an
                    agent's start or goal, or add agents. Every edit re-plans and replays from step 0. In{" "}
                    <code>open01_cross</code> the agents do not interfere, and both follow their shortest paths (16 + 17 = 33). In{" "}
                    <code>open01_swap</code> agent 0 goes straight, while agent 1 waits once and detours through row 9, for 30
                    moves in total. In <code>pocket01_swap</code> agent 1 steps into cell (0,4), lets agent 0 pass and continues.
                    That takes 4 + 6 = 10 moves, against 14 for Push and Swap and 12 for Push and Rotate.{" "}
                    <code>tee01_head_on</code> and <code>corridor01_head_on</code> deadlock at the dead end and stop at the budget
                    of 500 steps. <code>maze01_two</code> passes the single gap with cost 66, which equals the joint optimum.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. 벽을 그리거나, 번호가 적힌 점이나 링을 끌어 agent의
                    start/goal을 옮기거나, agent를 추가할 수 있다. 편집할 때마다 다시 계획하고 스텝 0부터 재생한다.{" "}
                    <code>open01_cross</code>에서는 간섭이 없어 둘 다 최단 경로로 간다(16 + 17 = 33). <code>open01_swap</code>에서는
                    agent 0이 직진하고, agent 1이 한 번 기다린 뒤 row 9로 우회한다. 이동은 모두 30번이다.{" "}
                    <code>pocket01_swap</code>에서는 agent 1이 셀 (0,4)로 비켜 agent 0을 보낸 뒤 이어서 간다. 4 + 6 = 10번
                    이동하며, Push and Swap은 14번, Push and Rotate는 12번이다. <code>tee01_head_on</code>과{" "}
                    <code>corridor01_head_on</code>은 막다른 끝에서 deadlock에 빠져 500스텝의 budget을 다 쓰고 끝난다.{" "}
                    <code>maze01_two</code>는 하나뿐인 gap을 지나 비용 66으로 끝나며, joint 최적값과 같다.
                </p>}
            />
            <Sandbox label={t(
                "Live pibt sandbox. Draw walls, drag endpoints or add agents to re-plan and replay",
                "라이브 pibt sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 재생한다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version. All three use
                    the same base priorities, neighbor order and candidate ranking, so they produce the same trace on the same
                    scenario. A path lists the agent's cell at every step up to the makespan, because an agent that has arrived
                    can still be pushed off its goal. <code>sum_of_costs</code> counts actual moves and does not include waits, so
                    it is not directly comparable with the arrival-time cost of CBS. The code below is the repository source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 기본 우선순위, 이웃 순서, 후보 정렬
                    기준이 같아서 같은 시나리오에서 같은 trace를 낸다. 도착한 agent도 goal에서 밀려날 수 있으므로, 경로에는
                    makespan까지 모든 스텝의 셀을 기록한다. <code>sum_of_costs</code>는 실제 이동만 세고 대기는 포함하지 않는다.
                    그래서 도착 시각으로 계산하는 CBS의 비용과 바로 비교할 수는 없다. 아래 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/decentralized/pibt.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/decentralized/pibt.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/decentralized/pibt.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/decentralized/pibt.hpp`,
                            },
                            {
                                name: "cpp/src/decentralized/pibt.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/decentralized/pibt.cpp`,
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
                    K. Okumura, M. Machida, F. Défago, Y. Tamura,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2022.103752" target="_blank" rel="noopener noreferrer">
                        <em>Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding</em>
                    </a>,
                    Artificial Intelligence 310, 103752, 2022 (arXiv:1901.11282). Conference version: IJCAI 2019.
                </li>
            </ol>
        </>
    )
}

export default Pibt
