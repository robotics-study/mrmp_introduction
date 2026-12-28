import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runRhcr} from "../../../libs/algorithms/rhcr";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/search/rhcr.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/search/rhcr.hpp?raw";
import cppImpl from "../../../../../cpp/src/search/rhcr.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이 map/agents/window
// 변경에만 재실행한다. 파라미터는 저장소의 configs/search/rhcr.yaml과 같은 값: window w(칩으로
// 1→2→3 순환)와 h = 1 고정, 그리고 budget max_steps = 64 스텝.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>, _vmax: number[], win: number): TraceEvent[] =>
    runRhcr(map, tasks, {window: win, replanning_period: 1, max_steps: 64})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다. corridor01_head_on은 목록에
// 없다: 어떤 window에서도 실패하지만(테스트로 고정), 스텝마다 전체 replanning이라 라이브
// 실행의 트레이스가 터진다 — 부정이 고정되는 곳은 테스트다. agent 상한 4는 CBS 페이지와
// 같은 선이다: 매 스텝 통째로 window 달린 CBS가 다시 도니 라이브 실행을 실시간에 남게 막는다.
const PRESETS: ScenarioPreset[] = [
    {name: "open01_swap", map: "open01", window: 2, agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
    {name: "open01_cross", map: "open01", window: 2, agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "pocket01_swap", map: "pocket01", window: 2, agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "tee01_head_on", map: "tee01", window: 2, agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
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

const Rhcr = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    CBS resolves the collisions of the whole horizon before anyone moves. That is wasteful when the horizon
                    is long, or when agents keep receiving new goals. RHCR (Rolling-Horizon Collision Resolution, Li et al.,
                    AAAI-21) resolves collisions only within a <em>time horizon</em> (window) of the next{" "}
                    <InlineMath math="w"/> steps, executes the first{" "}
                    <InlineMath math="h \le w"/> steps, and replans from the positions reached. Collisions beyond the window
                    are ignored for now. The paper addresses lifelong MAPF, where agents are given goal after goal. This
                    repository applies the method to one-shot MAPF: each agent has a single goal, and after reaching it the
                    agent's goal is the cell it stands on. If <InlineMath math="w"/> covers the whole horizon, each episode is
                    an ordinary CBS run. The smaller the window, the less of the future each episode sees.
                </p>}
                ko={<p>
                    CBS는 아무도 움직이기 전에 horizon 전체의 충돌을 해소한다. horizon이 길거나 agent가 새 goal을 계속 받는
                    상황에서는 낭비가 크다. RHCR(Rolling-Horizon Collision Resolution, Li et al., AAAI-21)은 앞으로{" "}
                    <InlineMath math="w"/>스텝, 즉 <em>time horizon</em>(window) 안의 충돌만 해소하고, 첫{" "}
                    <InlineMath math="h \le w"/>스텝을 실행한 뒤 도착한 위치에서 다시 계획한다. window 너머의 충돌은 일단
                    무시한다. 논문은 agent가 goal을 계속해서 받는 lifelong MAPF를 다룬다. 이 저장소는 같은 방법을 one-shot
                    MAPF에 적용했다. agent마다 goal이 하나이고, 도착한 뒤에는 서 있는 셀이 그대로 goal이 된다.{" "}
                    <InlineMath math="w"/>가 horizon 전체를 덮으면 각 에피소드는 평범한 CBS 실행과 같다. window가 작을수록 각
                    에피소드가 내다보는 범위가 줄어든다.
                </p>}
            />

            <h2>{t("Windowed MAPF and the Rolling Horizon", "Windowed MAPF와 rolling horizon")}</h2>
            <T
                en={<>
                    <p>
                        RHCR splits the instance into a sequence of <em>Windowed MAPF</em> instances. The episode starting at
                        step <InlineMath math="T"/> runs CBS from the current positions, but only checks conflicts whose
                        arrival step lies in{" "}
                        <InlineMath math="(T,\; T + w]"/>. The positions after{" "}
                        <InlineMath math="h"/> executed steps become the starts of the next episode. Everything else is the same
                        as on the CBS page: the space-time A* low level, the vertex and edge constraints, and the best-first
                        constraint tree with its tie-breaks.
                    </p>
                    <p>
                        Nothing is carried over between episodes except the current positions. No part of an old path stays
                        reserved, so an agent that has already reached its goal can be asked to step aside and come back. The
                        paper compares this with methods that replan only the agents that have just reached a goal, while
                        holding or reserving cells for the others. Those methods produce unnecessarily long paths, and RHCR had
                        the higher throughput. The drawback is that a collision beyond{" "}
                        <InlineMath math="w"/> cannot influence the current decision. RHCR is therefore neither optimal nor
                        complete, even when the solver inside the window is CBS.
                    </p>
                    <h3>The windowed instance</h3>
                    <p>
                        Let <InlineMath math="x_i"/> be the cell of agent <InlineMath math="i"/> at step{" "}
                        <InlineMath math="T"/>. The episode looks for paths <InlineMath math="\pi_i"/> that start there, end at the
                        goals and minimize the sum of the arrival times, subject to conflict constraints on{" "}
                        <InlineMath math="w"/> steps only:
                    </p>
                    <BlockMath math="\begin{aligned} \min_{\pi_0, \dots, \pi_{k-1}} \;& \sum_i T_i \quad \text{s.t.} \quad \pi_i[T] = x_i, \;\; \pi_i[t] = g_i \;\text{ for } t \ge T_i, \\ & \forall i \ne j,\; \forall t \in (T,\, T+w]: \;\; \pi_i[t] \ne \pi_j[t], \;\; \neg\bigl(\pi_i[t] = \pi_j[t-1] \wedge \pi_j[t] = \pi_i[t-1]\bigr) \end{aligned}"/>
                    <Terms items={[
                        ["T", <>new term: step at which the episode starts</>],
                        ["x_i", <>new term: cell of agent <InlineMath math="i"/> at step <InlineMath math="T"/></>],
                        ["\\pi_i[t]", <>new term: planned cell of agent <InlineMath math="i"/> at step <InlineMath math="t"/>. Every step is a move to a free neighbor or a wait</>],
                        ["g_i,\\; T_i", <>goal of agent <InlineMath math="i"/> and the step from which it stays there</>],
                        ["w", <>new term: time horizon (window). Without the restriction <InlineMath math="t \le T+w"/> this is the MAPF problem itself</>],
                        ["k", <>number of agents</>],
                    ]}/>
                    <p>
                        The paths still reach the goals. Only the conflict constraints are cut off, so the part beyond the
                        window is a relaxation in which agents pass through each other. The sum of costs of the windowed optimum
                        is therefore a lower bound on that of the remaining MAPF problem, and it does not decrease as{" "}
                        <InlineMath math="w"/> grows, because a larger window only adds constraints.
                    </p>
                    <h3>Horizon and replanning period</h3>
                    <p>
                        The episode checks the steps <InlineMath math="T+1, \dots, T+w"/> and the robots execute{" "}
                        <InlineMath math="T+1, \dots, T+h"/>. Execution is safe for every instance exactly when the second set is
                        contained in the first:
                    </p>
                    <BlockMath math="\{T+1, \dots, T+h\} \subseteq \{T+1, \dots, T+w\} \iff h \le w"/>
                    <Terms items={[
                        ["T", <>step at which the episode starts</>],
                        ["h", <>new term: replanning period, the number of steps executed before the next episode</>],
                        ["w", <>time horizon</>],
                    ]}/>
                    <p>
                        If <InlineMath math="h > w"/>, step <InlineMath math="T+w+1"/> is executed without a check. The worked example
                        below contains a plan whose first unchecked step is a head-on swap. Within{" "}
                        <InlineMath math="h \le w"/> the difference <InlineMath math="w - h"/> is the number of steps that were already
                        considered when the next episode begins. A small <InlineMath math="h"/> reacts sooner to new information, and
                        the number of episodes grows like <InlineMath math="1/h"/>.
                    </p>
                    <h3>Lifelong MAPF and throughput</h3>
                    <p>
                        In the paper each agent has a <em>sequence</em> of goals, and a task assigner outside the planner appends new
                        ones. The objective is the <em>throughput</em>, the average number of goals visited per step. An agent
                        must not run out of goals before the next episode, so before planning goals are added until the distance
                        bound covers the replanning period:
                    </p>
                    <BlockMath math="d_i = \operatorname{dist}(x_i, g_i[0]) + \sum_{j=1}^{m_i - 1} \operatorname{dist}\bigl(g_i[j-1], g_i[j]\bigr) \;\ge\; h"/>
                    <Terms items={[
                        ["d_i", <>new term: lower bound on the steps agent <InlineMath math="i"/> needs to visit all its assigned goals</>],
                        ["g_i[j]", <>new term: <InlineMath math="j"/>-th goal in the sequence of agent <InlineMath math="i"/></>],
                        ["m_i", <>new term: number of goals in that sequence</>],
                        ["\\operatorname{dist}", <>new term: shortest-path length on the map</>],
                        ["x_i", <>current cell of agent <InlineMath math="i"/></>],
                        ["h", <>replanning period</>],
                    ]}/>
                    <p>
                        The same distances limit what any planner can achieve. If consecutive goals are{" "}
                        <InlineMath math="\bar d"/> steps apart on average, an agent visits at most one goal per{" "}
                        <InlineMath math="\bar d"/> steps, so the throughput of <InlineMath math="k"/> agents cannot exceed{" "}
                        <InlineMath math="k / \bar d"/>. With 50 agents and <InlineMath math="\bar d = 25"/> the limit is 2 goals per
                        step. Waiting and detours caused by congestion lower the actual value, and this loss is what the
                        choice of <InlineMath math="w"/> affects.
                    </p>
                    <p>
                        <em>This repository implements the windowed solver and the rolling loop for one goal per agent.</em> It does
                        not include the goal sequences and the Multi-Label A* that plans through them, the solvers ECBS, CA* and PBS
                        that the paper also adapts to the window, or the potential function against deadlock described
                        below.
                    </p>
                </>}
                ko={<>
                    <p>
                        RHCR은 instance를 <em>Windowed MAPF</em> instance의 연속으로 나눈다. 스텝{" "}
                        <InlineMath math="T"/>에서 시작하는 에피소드는 현재 위치에서 CBS를 돌리되, 도착 스텝이{" "}
                        <InlineMath math="(T,\; T + w]"/>에 드는 conflict만 검사한다.{" "}
                        <InlineMath math="h"/>스텝을 실행한 뒤의 위치가 다음 에피소드의 start가 된다. 나머지는 CBS 페이지와
                        같다. low level은 space-time A*이고, vertex/edge constraint를 쓰며, constraint tree는 같은 tie-break로
                        best-first 탐색한다.
                    </p>
                    <p>
                        에피소드 사이에 이어지는 것은 현재 위치뿐이다. 이전 경로의 어떤 구간도 예약으로 남지 않으므로, 이미
                        goal에 도착한 agent도 잠시 비켜났다가 돌아올 수 있다. 논문은 이를 막 goal에 도착한 agent만 다시
                        계획하고 나머지 agent의 셀은 점유하거나 예약해 두는 방법들과 비교했다. 그런 방법은 경로가 불필요하게
                        길어졌고, throughput은 RHCR이 더 높았다. 단점은{" "}
                        <InlineMath math="w"/> 너머의 충돌이 지금의 결정에 반영되지 않는다는 것이다. 그래서 window 안에서 CBS를
                        쓰더라도 RHCR은 최적도 아니고 complete하지도 않다.
                    </p>
                    <h3>Windowed instance</h3>
                    <p>
                        스텝 <InlineMath math="T"/>에 agent <InlineMath math="i"/>가 있는 셀을 <InlineMath math="x_i"/>라 하자. 에피소드는
                        그 셀에서 출발해 goal에서 끝나는 경로 <InlineMath math="\pi_i"/> 중 도착 시각의 합이 가장 작은 것을 찾는다. 다만
                        conflict 조건은 <InlineMath math="w"/>스텝에만 건다.
                    </p>
                    <BlockMath math="\begin{aligned} \min_{\pi_0, \dots, \pi_{k-1}} \;& \sum_i T_i \quad \text{s.t.} \quad \pi_i[T] = x_i, \;\; \pi_i[t] = g_i \;\text{ for } t \ge T_i, \\ & \forall i \ne j,\; \forall t \in (T,\, T+w]: \;\; \pi_i[t] \ne \pi_j[t], \;\; \neg\bigl(\pi_i[t] = \pi_j[t-1] \wedge \pi_j[t] = \pi_i[t-1]\bigr) \end{aligned}"/>
                    <Terms items={[
                        ["T", <>새로 추가된 항. 에피소드가 시작하는 스텝</>],
                        ["x_i", <>새로 추가된 항. 스텝 <InlineMath math="T"/>에 agent <InlineMath math="i"/>가 있는 셀</>],
                        ["\\pi_i[t]", <>새로 추가된 항. 스텝 <InlineMath math="t"/>에 agent <InlineMath math="i"/>가 있도록 계획한 셀. 매 스텝은 free 이웃으로의 이동이거나 대기다</>],
                        ["g_i,\\; T_i", <>agent <InlineMath math="i"/>의 goal과, 그곳에 계속 머물기 시작하는 스텝</>],
                        ["w", <>새로 추가된 항. time horizon(window). <InlineMath math="t \le T+w"/> 제한이 없으면 MAPF 문제 그대로다</>],
                        ["k", <>agent 수</>],
                    ]}/>
                    <p>
                        경로 자체는 goal까지 이어진다. 잘라 내는 것은 conflict 조건뿐이므로, window 너머는 agent끼리 서로 통과해도 되는
                        relaxation이다. 따라서 windowed 문제의 최적 비용은 남은 MAPF 문제의 최적 비용에 대한 하한이다. window가 커지면
                        조건이 늘기만 하므로 이 하한은 <InlineMath math="w"/>가 커져도 줄지 않는다.
                    </p>
                    <h3>Horizon과 replanning period</h3>
                    <p>
                        에피소드가 검사하는 스텝은 <InlineMath math="T+1, \dots, T+w"/>이고 로봇이 실행하는 스텝은{" "}
                        <InlineMath math="T+1, \dots, T+h"/>다. 어떤 instance에서든 실행이 안전하려면 실행하는 스텝이 모두 검사한 스텝에
                        들어 있어야 한다.
                    </p>
                    <BlockMath math="\{T+1, \dots, T+h\} \subseteq \{T+1, \dots, T+w\} \iff h \le w"/>
                    <Terms items={[
                        ["T", <>에피소드가 시작하는 스텝</>],
                        ["h", <>새로 추가된 항. replanning period. 다음 에피소드 전까지 실행하는 스텝 수</>],
                        ["w", <>time horizon</>],
                    ]}/>
                    <p>
                        <InlineMath math="h > w"/>이면 스텝 <InlineMath math="T+w+1"/>을 검사 없이 실행하게 된다. 아래 계산 예제에 검사하지
                        않은 첫 스텝에서 두 agent가 정면으로 자리를 바꾸는 계획이 나온다. <InlineMath math="h \le w"/>일 때{" "}
                        <InlineMath math="w - h"/>는 다음 에피소드가 시작할 때 이미 한 번 검토한 스텝의 수다. <InlineMath math="h"/>가
                        작으면 새 정보에 빨리 반응하지만, 에피소드 수는 <InlineMath math="1/h"/>에 비례해 늘어난다.
                    </p>
                    <h3>Lifelong MAPF와 throughput</h3>
                    <p>
                        논문에서는 agent마다 goal의 <em>수열</em>이 있고, planner 밖의 task assigner가 새 goal을 덧붙인다. 목적함수는
                        스텝당 방문한 goal 수의 평균인 <em>throughput</em>이다. 다음 에피소드 전에 agent의 goal이 떨어지면 안 되므로,
                        계획하기 전에 거리의 하한이 replanning period 이상이 될 때까지 goal을 추가한다.
                    </p>
                    <BlockMath math="d_i = \operatorname{dist}(x_i, g_i[0]) + \sum_{j=1}^{m_i - 1} \operatorname{dist}\bigl(g_i[j-1], g_i[j]\bigr) \;\ge\; h"/>
                    <Terms items={[
                        ["d_i", <>새로 추가된 항. agent <InlineMath math="i"/>가 할당된 goal을 모두 방문하는 데 필요한 스텝 수의 하한</>],
                        ["g_i[j]", <>새로 추가된 항. agent <InlineMath math="i"/>의 수열에서 <InlineMath math="j"/>번째 goal</>],
                        ["m_i", <>새로 추가된 항. 그 수열에 있는 goal의 수</>],
                        ["\\operatorname{dist}", <>새로 추가된 항. 지도에서의 최단 경로 길이</>],
                        ["x_i", <>agent <InlineMath math="i"/>의 현재 셀</>],
                        ["h", <>replanning period</>],
                    ]}/>
                    <p>
                        어떤 planner를 쓰더라도 throughput에는 거리로 정해지는 한계가 있다. 이어지는 goal 사이의 거리가 평균{" "}
                        <InlineMath math="\bar d"/>스텝이면 agent 하나는 <InlineMath math="\bar d"/>스텝에 goal을 많아야 하나 방문하므로,
                        agent <InlineMath math="k"/>대의 throughput은 <InlineMath math="k / \bar d"/>를 넘지 못한다. agent 50대에{" "}
                        <InlineMath math="\bar d = 25"/>라면 한계는 스텝당 goal 2개다. 혼잡 때문에 생기는 대기와 우회가 실제 값을
                        낮추며, <InlineMath math="w"/>의 선택은 이 손실에 영향을 준다.
                    </p>
                    <p>
                        <em>이 저장소는 agent마다 goal이 하나인 경우의 windowed solver와 rolling loop를 구현한다.</em> goal 수열과 이를
                        따라 계획하는 Multi-Label A*, 논문이 window에 맞게 함께 바꾼 ECBS, CA*, PBS, 그리고 아래에서 설명할 deadlock 대응용
                        potential function은 구현되어 있지 않다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Effect of the window.</strong> On <code>open01_swap</code>,{" "}
                            <InlineMath math="w = 2"/> gives the same optimum as CBS: arrivals at 16 and 14, cost 30, makespan
                            16. At <InlineMath math="w = 1"/> the conflict is noticed one step later. One agent has to wait
                            before it can sidestep, and the cost becomes 31 with makespan 17. On <code>pocket01_swap</code> and{" "}
                            <code>tee01_head_on</code>, <InlineMath math="w = 2"/> solves the swap with costs 10 and 11, while{" "}
                            <InlineMath math="w = 1"/> deadlocks until the step budget runs out. On{" "}
                            <code>open01_cross</code> the two agents pass the crossing at different times. There is no conflict,
                            and every window gives the same run.
                        </li>
                        <li>
                            <strong>Replanning cost.</strong> CBS solves <code>open01_swap</code> with 574 low-level
                            expansions. With a window covering the whole horizon and <InlineMath math="h = 1"/>, RHCR returns the
                            same path but expands 3112 nodes, because it runs CBS again at every step. On{" "}
                            <code>maze01_two</code> every window gives cost 66 and makespan 33. The default{" "}
                            <InlineMath math="w = 2"/> expands 13,958 nodes there, and CBS 2753.
                        </li>
                        <li>
                            <strong>Failure is not a proof.</strong> Waiting in place for the whole window is always
                            collision-free, so each Windowed MAPF instance has a solution as long as every goal is reachable. An
                            episode therefore cannot detect that the full problem is unsolvable. In a width-1 corridor the agents
                            stay blocked until the step budget runs out. A budget failure only says that no solution was found
                            within that many steps.
                        </li>
                        <li>
                            <strong>Parameters.</strong> There are three: the window{" "}
                            <InlineMath math="w"/>, the replanning period{" "}
                            <InlineMath math="h"/> and a step budget. <InlineMath math="h > w"/> is rejected with an error,
                            because some executed steps would never have been checked for collisions. Choices the paper leaves
                            open, such as neighbor order, tie-breaks and conflict selection, are fixed in the code.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>window 크기의 영향.</strong> <code>open01_swap</code>은 <InlineMath math="w = 2"/>에서 CBS와 같은
                            최적해를 낸다. 도착 시각은 16과 14, 비용 30, makespan 16이다.{" "}
                            <InlineMath math="w = 1"/>이면 conflict를 한 스텝 늦게 알아챈다. 한 agent가 옆으로 비키기 전에 한 번
                            기다려야 해서 비용 31, makespan 17이 된다. <code>pocket01_swap</code>과 <code>tee01_head_on</code>은{" "}
                            <InlineMath math="w = 2"/>에서 각각 비용 10과 11로 풀리지만, <InlineMath math="w = 1"/>에서는
                            deadlock에 빠져 step budget을 다 쓴다. <code>open01_cross</code>에서는 두 agent가 교차점을 서로 다른 시각에
                            지난다. conflict가 없으므로 window 크기와 관계없이 실행이 같다.
                        </li>
                        <li>
                            <strong>replanning 비용.</strong> CBS는 <code>open01_swap</code>을 low-level 확장 574번으로 푼다. window가
                            horizon 전체를 덮고 <InlineMath math="h = 1"/>이면 RHCR도 같은 경로를 내지만, 스텝마다 CBS를 다시
                            돌리므로 확장이 3112번으로 늘어난다. <code>maze01_two</code>는 어떤 window에서도 비용 66, makespan
                            33이다. 기본값 <InlineMath math="w = 2"/>의 확장은 13,958번이고 CBS는 2753번이다.
                        </li>
                        <li>
                            <strong>실패가 해가 없다는 증명은 아니다.</strong> window 길이만큼 제자리에서 기다리면 충돌이 없으므로,
                            모든 goal이 도달 가능하기만 하면 Windowed MAPF instance에는 항상 해가 있다. 따라서 에피소드 하나로는 전체
                            문제를 풀 수 없다는 사실을 알아낼 수 없다. 폭 1 통로에서는 agent들이 막힌 채 step budget을 다 쓴다.
                            budget 소진은 그 스텝 수 안에 해를 찾지 못했다는 뜻일 뿐이다.
                        </li>
                        <li>
                            <strong>파라미터.</strong> window <InlineMath math="w"/>, replanning period <InlineMath math="h"/>, step budget
                            세 개다. <InlineMath math="h > w"/>이면 collision checking을 거치지 않은 스텝을 실행하게 되므로 에러를 낸다.
                            이웃 순서, tie-break, conflict 선택처럼 논문이 정하지 않은 부분은 코드에서 고정했다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<>
                    <p>
                        The outer loop runs one Windowed MAPF episode per replanning period, and each episode is CBS with its clock
                        starting at the current step. The input is checked first: starts must be distinct, goals must be
                        distinct, and all of them must be free cells.
                    </p>
                    <Terms items={[
                        ["w", <>Window. An episode at step T resolves collisions whose arrival step lies in (T, T + w] and ignores later ones</>],
                        ["h", <>Replanning period. The first h steps are executed before replanning. h ≤ w is required so that every executed step has been checked for collisions</>],
                        ["\\text{flowtime}", <>Reported cost, the sum of each agent's first arrival at its goal. The makespan is the first step at which all agents are on their goals together. Paths are the executed trajectories up to that step</>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        바깥 루프는 replanning period마다 Windowed MAPF 에피소드를 하나씩 돌린다. 각 에피소드는 시계가 현재 스텝에서
                        시작하는 CBS다. 입력은 미리 검사한다. start끼리, goal끼리 서로 달라야 하고 모두 빈 셀이어야 한다.
                    </p>
                    <Terms items={[
                        ["w", <>window. 스텝 T의 에피소드는 도착 스텝이 (T, T + w]에 드는 충돌만 해소하고 그 뒤의 충돌은 무시한다</>],
                        ["h", <>replanning period. 첫 h스텝을 실행하고 다시 계획한다. 실행하는 모든 스텝이 collision checking을 거치려면 h ≤ w여야 한다</>],
                        ["\\text{flowtime}", <>보고되는 비용. 각 agent가 goal에 처음 도착한 시각의 합이다. makespan은 모든 agent가 처음으로 동시에 goal에 있는 스텝이고, 경로는 그 스텝까지 실행된 trajectory다</>],
                    ]}/>
                </>}
            />
            <Pseudocode code={`# ── per instance, once ───────────────────────────────────────────────
w (window), h ≤ w (replanning period), step budget; distinct starts, distinct goals, all on free cells
executed[i] ← [start_i];  t_now ← 0
# ── rolling loop: one Windowed MAPF episode per replanning period ────────
loop:
    if every agent is on its goal at step t_now: finish (cost = sum of first arrivals)
    if t_now ≥ budget: fail                                # not a proof of unsolvability
    episode(t_now):                                        # CBS with the clock starting at t_now
        root: for i in agent-index order, space-time A* from executed[i][t_now] to g_i over steps ≥ t_now
              (arrival counts only if no vertex constraint on g_i binds at that step or later)
        CT queue keyed by (Σ absolute arrivals, creation order), best-first:
            conflict = earliest collision with arrival step in (t_now, t_now + w]    # later ones are ignored
            branch on both agents; each child re-plans that agent from its position at t_now
        queue empty → fail (a goal is unreachable)
    commit h steps: append to executed[i] the cells the resolved paths occupy at those steps
    if all agents are on their goals together at one of these steps: finish there
    t_now ← t_now + h                                      # only the current positions carry over`}
    />
            <T
                en={<ol>
                    <li>Each episode is CBS on absolute time steps, started from the current positions. The conflict check
                        stops at{" "}
                        <InlineMath math="t_{now} + w"/>. All constraints therefore lie at or before that step, so the number of
                        possible constraints is finite and the tree search always terminates.</li>
                    <li>Committing a step appends the cell each path occupies at that step. Execution ends at the first step
                        where all agents are on their goals together.</li>
                    <li>The CT queue is ordered by the sum of arrival steps, as in CBS. The reported cost counts first
                        arrivals only. If an agent reaches its goal, steps aside and returns, the reported cost can
                        therefore be lower than the CBS cost for the same instance.</li>
                    <li>Constraints do not carry over between episodes. A collision that is still inside the window is found
                        and resolved again in the next episode.</li>
                </ol>}
                ko={<ol>
                    <li>각 에피소드는 현재 위치에서 시작해 절대 시각 위에서 도는 CBS다. conflict 검사는{" "}
                        <InlineMath math="t_{now} + w"/>에서 멈춘다. 모든 constraint가 그 스텝 이전에 놓이므로 가능한 constraint의
                        수가 유한하고, 트리 탐색은 항상 끝난다.</li>
                    <li>스텝을 확정할 때는 각 경로가 그 스텝에 점유하는 셀을 실행 기록에 덧붙인다. 모든 agent가 처음으로 동시에
                        goal에 있는 스텝에서 실행이 끝난다.</li>
                    <li>CT 큐는 CBS처럼 도착 스텝의 합으로 정렬한다. 보고되는 비용은 첫 도착만 센다. 그래서 goal에 도착한
                        agent가 비켜났다가 돌아오는 경우에는 같은 instance의 CBS 비용보다 작게 나올 수 있다.</li>
                    <li>constraint는 다음 에피소드로 이어지지 않는다. 아직 window 안에 있는 충돌은 다음 에피소드에서 다시 발견하고
                        다시 해소한다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        Two agents exchange the ends of the corridor L–C–R, which has one more cell B below C. The optimal plan
                        costs 7: one agent steps into B, lets the other pass, and continues. The tables list what the repository's
                        planner computes, with <InlineMath math="h = 1"/>. The planned paths start at the current step.
                    </p>
                    <p><strong>Window <InlineMath math="w = 1"/></strong></p>
                    <table>
                        <thead><tr><th><InlineMath math="T"/></th><th>Agent 0 plan</th><th>Agent 1 plan</th><th>Cost of the plan</th><th>Executed step</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>L L C R</td><td>R C L</td><td>3 + 2 = 5</td><td>agent 0 waits, agent 1 moves to C</td></tr>
                        <tr><td>1</td><td>L L C R</td><td>C C L</td><td>3 + 2 = 5</td><td>both wait</td></tr>
                        <tr><td>2, 3, …</td><td>L L C R</td><td>C C L</td><td>5</td><td>both wait, in every later episode</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The plan at <InlineMath math="T=0"/> has a swap between L and C at step 2, which is outside the window (0, 1]
                        and therefore ignored. With <InlineMath math="h = 2"/> it would be executed, which illustrates the
                        condition <InlineMath math="h \le w"/>. From <InlineMath math="T=1"/> on the agents are in a{" "}
                        <em>deadlock</em>. Both direct paths together would cost 3 but swap at once. Delaying both by a step
                        moves that swap out of the window, and it costs 5. The useful plan, in which agent 1 enters B, also costs 5
                        (2 for agent 0 and 3 for agent 1). Inside the window the two are equally good, and the creation order of the
                        nodes selects waiting. Since nothing but the positions carries over, the next episode is identical.
                    </p>
                    <p><strong>Window <InlineMath math="w = 2"/></strong></p>
                    <table>
                        <thead><tr><th><InlineMath math="T"/></th><th>Agent 0 plan</th><th>Agent 1 plan</th><th>Cost of the plan</th><th>Executed step</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>L L L C R</td><td>R C C L</td><td>4 + 3 = 7</td><td>agent 0 waits, agent 1 moves to C</td></tr>
                        <tr><td>1</td><td>L C R</td><td>C B C L</td><td>2 + 3 = 5</td><td>agent 1 moves to B, agent 0 to C</td></tr>
                        <tr><td>2</td><td>C R</td><td>B C L</td><td>1 + 2 = 3</td><td>agent 0 moves to R, agent 1 to C</td></tr>
                        <tr><td>3</td><td>R</td><td>C L</td><td>0 + 1 = 1</td><td>agent 1 moves to L</td></tr>
                        </tbody>
                    </table>
                    <p>
                        At <InlineMath math="T=1"/> postponing the swap past two steps needs two waits for each agent and costs 7, so
                        the plan through B, with cost 5, is strictly better. The executed run costs 3 + 4 = 7 with makespan 4,
                        which is optimal. The plan at <InlineMath math="T=0"/> still contained an unseen swap, but replanning after
                        one step repaired it. With <InlineMath math="w = 2,\; h = 2"/> that plan is executed for two steps, both
                        agents lose one more step, and the result is cost 9 with makespan 5. Counted as throughput, the two goals are
                        reached in 4 steps (0.5 goals per step) and in 5 steps (0.4).
                    </p>
                </>}
                ko={<>
                    <p>
                        통로 L–C–R이 있고 C 아래에 셀 B가 하나 있다. 두 agent가 통로의 양 끝을 맞바꾼다. 최적 비용은 7이다. 한 agent가
                        B로 비켜 상대를 보낸 뒤 나아가면 된다. 아래 표는 저장소의 planner가 <InlineMath math="h = 1"/>로 계산한 결과이고,
                        계획된 경로는 현재 스텝부터 적었다.
                    </p>
                    <p><strong>Window <InlineMath math="w = 1"/></strong></p>
                    <table>
                        <thead><tr><th><InlineMath math="T"/></th><th>Agent 0의 계획</th><th>Agent 1의 계획</th><th>계획의 비용</th><th>실행한 스텝</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>L L C R</td><td>R C L</td><td>3 + 2 = 5</td><td>agent 0 대기, agent 1은 C로</td></tr>
                        <tr><td>1</td><td>L L C R</td><td>C C L</td><td>3 + 2 = 5</td><td>둘 다 대기</td></tr>
                        <tr><td>2, 3, …</td><td>L L C R</td><td>C C L</td><td>5</td><td>이후 모든 에피소드에서 둘 다 대기</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <InlineMath math="T=0"/>의 계획에는 스텝 2에 L과 C를 맞바꾸는 swap이 있지만 window (0, 1] 밖이므로 무시된다.{" "}
                        <InlineMath math="h = 2"/>였다면 이 스텝이 그대로 실행된다. <InlineMath math="h \le w"/>가 필요한 이유다.{" "}
                        <InlineMath math="T=1"/>부터는 <em>deadlock</em>이다. 둘 다 곧장 가면 비용은 3이지만 바로 swap이 된다. 둘 다 한
                        스텝씩 늦추면 swap이 window 밖으로 밀려나고 비용은 5다. agent 1이 B로 비키는 올바른 계획도 agent 0이 2, agent 1이
                        3으로 비용이 5다. window 안에서는 둘의 가치가 같고, 노드의 생성 순서에 따라 대기하는 쪽이 선택된다. 다음
                        에피소드로 이어지는 것은 위치뿐이므로 같은 일이 되풀이된다.
                    </p>
                    <p><strong>Window <InlineMath math="w = 2"/></strong></p>
                    <table>
                        <thead><tr><th><InlineMath math="T"/></th><th>Agent 0의 계획</th><th>Agent 1의 계획</th><th>계획의 비용</th><th>실행한 스텝</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>L L L C R</td><td>R C C L</td><td>4 + 3 = 7</td><td>agent 0 대기, agent 1은 C로</td></tr>
                        <tr><td>1</td><td>L C R</td><td>C B C L</td><td>2 + 3 = 5</td><td>agent 1은 B로, agent 0은 C로</td></tr>
                        <tr><td>2</td><td>C R</td><td>B C L</td><td>1 + 2 = 3</td><td>agent 0은 R로, agent 1은 C로</td></tr>
                        <tr><td>3</td><td>R</td><td>C L</td><td>0 + 1 = 1</td><td>agent 1은 L로</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <InlineMath math="T=1"/>에서 swap을 두 스텝 너머로 미루려면 agent마다 두 번씩 기다려야 하므로 비용이 7이 된다.
                        B를 거치는 비용 5의 계획이 확실히 낫다. 실행 결과는 비용 3 + 4 = 7, makespan 4로 최적이다.{" "}
                        <InlineMath math="T=0"/>의 계획에도 window 밖의 swap이 남아 있었지만 한 스텝 뒤에 다시 계획하면서 해소되었다.{" "}
                        <InlineMath math="w = 2,\; h = 2"/>이면 그 계획을 두 스텝 실행하므로 두 agent가 한 스텝씩 더 잃어 비용 9, makespan
                        5가 된다. throughput으로 보면 goal 두 개를 각각 4스텝(스텝당 0.5개)과 5스텝(0.4개)에 방문한 셈이다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    RHCR guarantees that executed motion is collision-free. Every executed step lies inside a window whose
                    conflicts were resolved, because <InlineMath math="h \le w"/>. It does not guarantee optimality: on{" "}
                    <code>open01_swap</code> the window <InlineMath math="w = 1"/> costs 31 where the optimum is 30. It does not
                    guarantee completeness either: at <InlineMath math="w = 1"/> the solvable instances{" "}
                    <code>pocket01_swap</code> and <code>tee01_head_on</code> deadlock. The paper shows the same effect with a
                    small example and proposes enlarging the window when agents make too little progress. It also notes that
                    this does not make the method complete. This implementation keeps the window fixed.
                </p>}
                ko={<p>
                    RHCR이 보장하는 것은 실행된 이동에 충돌이 없다는 것이다. <InlineMath math="h \le w"/>이므로 실행된 모든 스텝은
                    충돌을 해소한 window 안에 있다. 최적성은 보장하지 않는다. <code>open01_swap</code>에서{" "}
                    <InlineMath math="w = 1"/>의 비용은 31이고 최적은 30이다. completeness도 보장하지 않는다.{" "}
                    <InlineMath math="w = 1"/>이면 해가 있는 <code>pocket01_swap</code>과 <code>tee01_head_on</code>에서
                    deadlock에 빠진다. 논문도 작은 예제로 같은 현상을 보이고, agent들의 진전이 부족하면 window를 키우는 방법을 제안한다. 다만
                    그렇게 해도 complete해지지는 않는다고 밝힌다. 이 구현은 window 크기를 고정한다.
                </p>}
            />
            <Proof title={t("Why every Windowed MAPF instance has a solution, and why execution is safe", "Windowed MAPF instance에 항상 해가 있는 이유와 실행이 안전한 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>A solution exists.</strong> Assume every goal is reachable from the agent's current cell.
                            Let all agents wait in place until step <InlineMath math="t_{now} + w"/> and then follow their
                            shortest paths. The current cells are distinct, so there is no collision inside the window, and later
                            collisions are not checked. This is a valid solution of the Windowed MAPF instance. Each episode therefore
                            returns a plan, even in a corridor where the full problem has no solution. Replanning from the new
                            positions then repeats the same situation until the budget runs out.
                        </p>
                        <p>
                            <strong>Execution is safe.</strong> An executed step <InlineMath math="s"/> satisfies{" "}
                            <InlineMath math="t_{now} < s \le t_{now} + h \le t_{now} + w"/>. The episode at{" "}
                            <InlineMath math="t_{now}"/> returned paths without vertex or edge conflicts in that range, so step{" "}
                            <InlineMath math="s"/> is collision-free. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>해가 존재한다.</strong> 모든 goal이 agent의 현재 셀에서 도달 가능하다고 하자. 모든 agent가 스텝{" "}
                            <InlineMath math="t_{now} + w"/>까지 제자리에서 기다린 뒤 각자의 최단 경로를 따라간다. 현재 셀은 서로
                            다르므로 window 안에는 충돌이 없고, 그 뒤의 충돌은 검사하지 않는다. 따라서 이것은 Windowed MAPF instance의
                            유효한 해다. 전체 문제에 해가 없는 통로에서도 각 에피소드는 계획을 반환한다. 새 위치에서 다시 계획해도
                            같은 상황이 budget이 끝날 때까지 되풀이된다.
                        </p>
                        <p>
                            <strong>실행은 안전하다.</strong> 실행된 스텝 <InlineMath math="s"/>는{" "}
                            <InlineMath math="t_{now} < s \le t_{now} + h \le t_{now} + w"/>를 만족한다.{" "}
                            <InlineMath math="t_{now}"/>의 에피소드가 반환한 경로에는 이 범위에서 vertex conflict도 edge conflict도
                            없으므로 스텝 <InlineMath math="s"/>에는 충돌이 없다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <T
                en={<>
                    <h3>Detecting a deadlock</h3>
                    <p>
                        Li et al. propose to measure after each episode how many agents have made progress, and to enlarge the
                        window if there are too few. For one goal per agent their potential function becomes
                    </p>
                    <BlockMath math="P(w) = \Bigl|\bigl\{\, i : d_G\bigl(\pi_i[T+w],\, g_i\bigr) < d_G\bigl(x_i,\, g_i\bigr) \,\bigr\}\Bigr| \;\ge\; p"/>
                    <Terms items={[
                        ["P(w)", <>new term: number of agents that are closer to their goals at the end of the window than at its start</>],
                        ["p", <>new term: threshold chosen by the user, between 0 and <InlineMath math="k"/></>],
                        ["d_G", <>shortest-path length on the map</>],
                        ["\\pi_i[T+w]", <>cell of agent <InlineMath math="i"/> at the end of the window</>],
                        ["x_i,\\; g_i", <>current cell and goal of agent <InlineMath math="i"/></>],
                    ]}/>
                    <p>
                        In the example above at <InlineMath math="T=1"/>, the plan for <InlineMath math="w=1"/> leaves both agents in
                        place, so <InlineMath math="P(1) = 0"/>. With <InlineMath math="w = 2"/> agent 0 ends at its goal and{" "}
                        <InlineMath math="P(2) = 1"/>. The threshold <InlineMath math="p = 1"/> therefore detects the deadlock and
                        resolves it. The method remains incomplete. The paper describes an intersection at which a stream of agents keeps
                        moving horizontally and a single vertical agent waits forever. <InlineMath math="P"/> stays above the
                        threshold, and the throughput is even maximal.
                    </p>
                    <h3>Choosing the window</h3>
                    <p>
                        A larger window costs more, because each episode resolves more collisions. It does not always give
                        better results in lifelong MAPF: Example 1 of the paper needs one wait with{" "}
                        <InlineMath math="w = 4"/> and two with <InlineMath math="w = 8"/>, since the longer window reacts to a
                        collision that later goal changes remove. A practical lower limit follows from the example above. To see
                        the benefit of a detour, the window has to be long enough that waiting it out is more expensive than the
                        detour. If a yielding maneuver takes <InlineMath math="m"/> extra steps, waiting costs both agents{" "}
                        <InlineMath math="w"/> steps each, so the comparison favors yielding once{" "}
                        <InlineMath math="2w > m"/>. In the example <InlineMath math="m = 2"/>, which gives a tie at{" "}
                        <InlineMath math="w = 1"/> and the right decision at <InlineMath math="w = 2"/>. Maps with long
                        single-lane corridors need correspondingly longer windows.
                    </p>
                </>}
                ko={<>
                    <h3>Deadlock 탐지</h3>
                    <p>
                        Li et al.은 에피소드마다 진전이 있는 agent의 수를 세고, 그 수가 적으면 window를 키우는 방법을 제안한다. agent마다
                        goal이 하나일 때 이 potential function은 다음과 같다.
                    </p>
                    <BlockMath math="P(w) = \Bigl|\bigl\{\, i : d_G\bigl(\pi_i[T+w],\, g_i\bigr) < d_G\bigl(x_i,\, g_i\bigr) \,\bigr\}\Bigr| \;\ge\; p"/>
                    <Terms items={[
                        ["P(w)", <>새로 추가된 항. window가 끝날 때 시작할 때보다 goal에 가까워진 agent의 수</>],
                        ["p", <>새로 추가된 항. 사용자가 0과 <InlineMath math="k"/> 사이에서 정하는 threshold</>],
                        ["d_G", <>지도에서의 최단 경로 길이</>],
                        ["\\pi_i[T+w]", <>window가 끝날 때 agent <InlineMath math="i"/>가 있는 셀</>],
                        ["x_i,\\; g_i", <>agent <InlineMath math="i"/>의 현재 셀과 goal</>],
                    ]}/>
                    <p>
                        위 예제의 <InlineMath math="T=1"/>에서 <InlineMath math="w=1"/>의 계획은 두 agent를 제자리에 두므로{" "}
                        <InlineMath math="P(1) = 0"/>이다. <InlineMath math="w = 2"/>이면 agent 0이 goal에 도착해{" "}
                        <InlineMath math="P(2) = 1"/>이 된다. 따라서 threshold <InlineMath math="p = 1"/>로 deadlock을 찾아내고 벗어날 수
                        있다. 그래도 complete해지지는 않는다. 논문은 많은 agent가 가로로 계속 지나가고 세로로 가려는 agent 하나가 끝없이
                        기다리는 교차로를 예로 든다. 이때 <InlineMath math="P"/>는 threshold를 계속 넘고 throughput은 오히려 최대다.
                    </p>
                    <h3>Window 크기 정하기</h3>
                    <p>
                        window가 크면 에피소드마다 해소할 충돌이 늘어 계산이 오래 걸린다. lifelong MAPF에서는 결과가 항상 나아지는 것도
                        아니다. 논문의 Example 1에서 <InlineMath math="w = 4"/>는 한 번, <InlineMath math="w = 8"/>은 두 번 기다린다. 긴
                        window가 나중에 goal이 바뀌면서 사라질 충돌에까지 대응하기 때문이다. 실용적인 하한은 위 예제에서 얻을 수 있다.
                        우회가 이득임을 알려면, window가 끝날 때까지 기다리는 비용이 우회 비용보다 커야 한다. 비켜 주는 데{" "}
                        <InlineMath math="m"/>스텝이 더 든다면, 기다리는 쪽은 두 agent가 각각 <InlineMath math="w"/>스텝을 쓰므로{" "}
                        <InlineMath math="2w > m"/>일 때부터 비켜 주는 계획이 선택된다. 예제에서는 <InlineMath math="m = 2"/>라서{" "}
                        <InlineMath math="w = 1"/>에서 동률이고 <InlineMath math="w = 2"/>에서 올바른 결정을 내린다. 긴 외길이 있는
                        지도에서는 window도 그만큼 길어야 한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. The chip changes the window through{" "}
                    <InlineMath math="w = 1 \to 2 \to 3"/>, while the replanning period stays at 1 and the budget at 64 steps. On{" "}
                    <code>open01_swap</code>, <InlineMath math="w = 2"/> gives the optimum 30 and{" "}
                    <InlineMath math="w = 1"/> gives 31. <code>pocket01_swap</code> and <code>tee01_head_on</code> are solved at{" "}
                    <InlineMath math="w = 2"/> and fail at <InlineMath math="w = 1"/>. <code>open01_cross</code> has no conflict
                    and costs 16 + 17 = 33 at every window, but replanning at every step takes 323 expansions where CBS needs
                    35. <code>maze01_two</code> costs 66 at every window. In the replay the same collision can appear in several
                    consecutive episodes, because each episode finds it again. The head-on corridor is not among the presets.
                    It fails at every window, and rerunning CBS at every step makes the trace very long.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. 칩을 누르면 window가{" "}
                    <InlineMath math="w = 1 \to 2 \to 3"/>으로 바뀐다. replanning period는 1, budget은 64스텝으로 고정이다.{" "}
                    <code>open01_swap</code>은 <InlineMath math="w = 2"/>에서 최적인 30, <InlineMath math="w = 1"/>에서 31이다.{" "}
                    <code>pocket01_swap</code>과 <code>tee01_head_on</code>은 <InlineMath math="w = 2"/>에서 풀리고{" "}
                    <InlineMath math="w = 1"/>에서 실패한다. <code>open01_cross</code>는 conflict가 없어 어떤 window에서도 16 + 17 =
                    33이다. 다만 스텝마다 다시 계획하므로, CBS가 35번 확장하는 문제에 323번을 쓴다. <code>maze01_two</code>는 어떤
                    window에서도 66이다. 재생을 보면 같은 충돌이 여러 에피소드에 걸쳐 반복해서 나타나기도 한다. 에피소드마다 그
                    충돌을 새로 발견하기 때문이다. 통로의 정면 맞교환은 preset에 넣지 않았다. 어떤 window에서도 실패하고, 스텝마다
                    CBS를 다시 돌려 trace가 매우 길어진다.
                </p>}
            />
            <Sandbox maxAgents={4} label={t(
                "Live rhcr sandbox. Draw walls, drag endpoints or add agents to re-plan and replay. The chip changes the window w",
                "라이브 rhcr sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 재생한다. 칩으로 window w를 바꾼다",
            )} windowHint={{
                en: "Time horizon w. Collisions within the next w steps are resolved (replanning period h = 1, budget 64 steps)",
                ko: "Time horizon w. 앞으로 w스텝 안의 충돌만 해소한다 (replanning period h = 1, budget 64스텝)",
            }} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version. All three
                    use the same neighbor order, tie-breaks and conflict order, so they produce the same trace on the same
                    scenario. Trace events carry absolute steps, so a collision found again in a later episode appears as a new{" "}
                    <code>conflict_found</code> event with the same step. <code>expanded_nodes</code> is the total number of
                    low-level expansions over all episodes. The code below is the repository source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 이웃 순서, tie-break, conflict
                    선택 순서가 같아서 같은 시나리오에서 같은 trace를 낸다. trace 이벤트에는 절대 스텝이 기록된다. 그래서 다음
                    에피소드에서 다시 발견된 충돌은 같은 스텝을 가진 새 <code>conflict_found</code> 이벤트로 나타난다.{" "}
                    <code>expanded_nodes</code>는 모든 에피소드의 low-level 확장을 합친 값이다. 아래 코드는 저장소의 실제
                    소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/search/rhcr.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/search/rhcr.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/search/rhcr.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/search/rhcr.hpp`,
                            },
                            {
                                name: "cpp/src/search/rhcr.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/search/rhcr.cpp`,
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
                The first paper introduces RHCR for lifelong MAPF in warehouses. The second is CBS, the solver used inside each
                window here.
            </p>} ko={<p>
                첫 번째는 창고 환경의 lifelong MAPF를 위해 RHCR을 제안한 논문이다. 두 번째는 이 페이지가 window 안에서 쓰는 CBS의
                논문이다.
            </p>} />
            <ol>
                <li>
                    J. Li, A. Tinka, S. Kiesel, J. W. Durham, T. K. S. Kumar, S. Koenig,{" "}
                    <a href="https://arxiv.org/abs/2005.07371" target="_blank" rel="noopener noreferrer">
                        <em>Lifelong Multi-Agent Path Finding in Large-Scale Warehouses</em>
                    </a>,
                    AAAI-21 (arXiv:2005.07371).
                </li>
                <li>
                    G. Sharon, R. Stern, A. Felner, N. R. Sturtevant,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2014.11.006" target="_blank" rel="noopener noreferrer">
                        <em>Conflict-based search for optimal multi-agent pathfinding</em>
                    </a>,
                    Artificial Intelligence, 2015.
                </li>
            </ol>
        </>
    )
}

export default Rhcr
