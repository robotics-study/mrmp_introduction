import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runDbCbs} from "../../../libs/algorithms/db_cbs";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/kinodynamic/db_cbs.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/kinodynamic/db_cbs.hpp?raw";
import cppImpl from "../../../../../cpp/src/kinodynamic/db_cbs.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이 map/agents/vmax/δ에
// 반응해 다시 돈다. 칩으로 고른 δ 하나로만 실행해야 δ의 영향이 보이므로 기본 순서
// [1.5, 0.5]를 쓰지 않는다. preset에서는 두 방식의 답이 모두 δ = 0.5의 해다.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>, vmax: number[], _win: number,
                 delta: number): TraceEvent[] =>
    runDbCbs(map, tasks, vmax, {delta_start: delta, delta_end: delta, max_ct_expansions: 256})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계. 다섯 전부 timed이고 vmax가 정수인
// 것만 쓴다(maze01_two_timed의 0.25는 planner가 거부한다). cross만 agent 1의 vmax가 2이고 나머지는
// 모두 1이다.
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross_timed", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]], vmax: [1, 2], delta: 0.5},
    {name: "open01_swap_timed", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]], vmax: [1, 1], delta: 0.5},
    {name: "pocket01_swap_timed", map: "pocket01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]], vmax: [1, 1], delta: 0.5},
    {name: "tee01_head_on_timed", map: "tee01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]], vmax: [1, 1], delta: 0.5},
    {name: "corridor01_head_on_timed", map: "corridor01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]], vmax: [1, 1], delta: 0.5},
]

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const DbCbs = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    MAPF-POST adds time to a plan that already exists. db-CBS (Discontinuity-Bounded Conflict-Based Search,
                    Moldagalieva et al., ICRA 2024) puts the robot's dynamics into the search itself. The high level is CBS: a
                    best-first search over a constraint tree that resolves the earliest conflict by constraining each of the two
                    agents in turn. The low level changes. A state is a pair <InlineMath math="(x, v)"/> of position and velocity
                    instead of a cell, and acceleration is limited to one cell per step squared on each axis. The discontinuity
                    bound <InlineMath math="\delta"/> sets how closely consecutive motions must match. On the grid used here, motion
                    with <InlineMath math="\delta < 1"/> follows a discrete double integrator exactly, and a larger{" "}
                    <InlineMath math="\delta"/> allows a bounded discontinuity in position and velocity. As in the paper, the planner
                    runs repeatedly with a decreasing bound and starts a new constraint tree each time.
                </p>}
                ko={<p>
                    MAPF-POST는 이미 있는 계획에 시간을 붙인다. db-CBS(Discontinuity-Bounded Conflict-Based Search, Moldagalieva et
                    al., ICRA 2024)는 robot의 dynamics를 탐색 안에 넣는다. high level은 CBS다. constraint tree를 best-first로 탐색하고,
                    가장 이른 충돌을 골라 두 agent에 각각 제약을 건 자식으로 분기한다. 달라지는 것은 low level이다. 상태가 셀이 아니라
                    위치와 속도의 쌍 <InlineMath math="(x, v)"/>이고, 가속은 축마다 스텝²당 한 칸으로 제한된다. discontinuity bound{" "}
                    <InlineMath math="\delta"/>는 이어지는 두 운동이 얼마나 잘 맞아야 하는지를 정한다. 이 페이지의 격자에서{" "}
                    <InlineMath math="\delta < 1"/>이면 운동이 이산 double integrator를 그대로 따르고, 더 크면 위치와 속도의 discontinuity를
                    허용한다. 논문처럼 bound를 줄여 가며 여러 번 실행하고, 매번 constraint tree를 새로 만든다.
                </p>}
            />

            <h2>{t("Velocity in the Search State", "속도를 포함한 탐색 상태")}</h2>
            <T
                en={<>
                    <p>
                        A state <InlineMath math="(x, v)"/> consists of a passable cell and an integer velocity, bounded on each axis
                        by the agent's <InlineMath math="v_{\max}"/>. MAPF-POST accepts any positive limit, but here it must be an
                        integer because velocities lie on an integer lattice. A transition from{" "}
                        <InlineMath math="(x, v)"/> is legal if there is an action <InlineMath math="u"/> with{" "}
                        <InlineMath math="|u - v| \le 1"/> and <InlineMath math="|u| \le v_{\max}"/> on each axis such that the
                        next cell is within Manhattan distance <InlineMath math="\lfloor \delta \rfloor"/> of{" "}
                        <InlineMath math="x + u"/> and the new velocity is within <InlineMath math="\lfloor \delta \rfloor"/> of{" "}
                        <InlineMath math="u"/> on each axis. At <InlineMath math="\delta = 0.5"/> both tolerances are zero and the
                        model is the exact double integrator (proof below): the agent moves to{" "}
                        <InlineMath math="x + v'"/>. With <InlineMath math="v_{\max} = 1"/> an agent at rest can move to any of its 8
                        neighbors or wait. A moving agent cannot reverse at once, because going from velocity 1 to −1 takes a step at
                        0 in between.
                    </p>
                    <p>
                        The bound also widens the constraints. A constraint <InlineMath math="\langle c, t \rangle"/> requires the
                        agent to be farther than <InlineMath math="\lfloor \delta \rfloor"/> from cell <InlineMath math="c"/> in
                        Manhattan distance at step <InlineMath math="t"/>. For <InlineMath math="\delta < 1"/> this is CBS's vertex
                        constraint, and for larger values it covers the surrounding cells as well. A conflict means that two agents are
                        in the same cell at the same step. The paper checks collisions between robot shapes at closely spaced time
                        steps. Here the robots are points and are compared only at whole steps, so two agents that swap cells within one
                        step are not detected as a collision. This is why the width-1 corridor, where CBS finds no plan, can be solved
                        here. The result says something about this simplified model, not that two real robots could pass each other in
                        the corridor.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태 <InlineMath math="(x, v)"/>는 통과 가능한 셀과 정수 속도로 이루어지고, 속도는 축마다 agent의{" "}
                        <InlineMath math="v_{\max}"/>로 제한된다. MAPF-POST에서는 속도 한계가 양수이기만 하면 되지만, 여기서는 속도가 정수
                        격자 위에 있으므로 정수여야 한다. <InlineMath math="(x, v)"/>에서 전이가 허용되려면 축마다{" "}
                        <InlineMath math="|u - v| \le 1"/>과 <InlineMath math="|u| \le v_{\max}"/>을 만족하는 action{" "}
                        <InlineMath math="u"/>가 있어야 한다. 그리고 다음 셀은 <InlineMath math="x + u"/>에서 Manhattan 거리{" "}
                        <InlineMath math="\lfloor \delta \rfloor"/> 이내, 새 속도는 축마다 <InlineMath math="u"/>에서{" "}
                        <InlineMath math="\lfloor \delta \rfloor"/> 이내여야 한다. <InlineMath math="\delta = 0.5"/>이면 두 허용치가 모두
                        0이라 정확한 double integrator가 되고(증명은 아래), agent는 <InlineMath math="x + v'"/>로 이동한다.{" "}
                        <InlineMath math="v_{\max} = 1"/>일 때 정지한 agent는 이웃 8칸 어디로든 가거나 기다릴 수 있다. 움직이던 agent는 바로
                        방향을 뒤집지 못한다. 속도를 1에서 −1로 바꾸려면 중간에 0인 스텝을 거쳐야 하기 때문이다.
                    </p>
                    <p>
                        이 bound는 제약의 범위도 넓힌다. 제약 <InlineMath math="\langle c, t \rangle"/>은 스텝 <InlineMath math="t"/>에 셀{" "}
                        <InlineMath math="c"/>에서 Manhattan 거리로 <InlineMath math="\lfloor \delta \rfloor"/>보다 멀리 있으라는 뜻이다.{" "}
                        <InlineMath math="\delta < 1"/>이면 CBS의 vertex constraint와 같고, 더 크면 주변 셀까지 막는다. 충돌은 두 agent가 같은
                        스텝에 같은 셀에 있는 경우다. 논문은 촘촘한 시간 간격으로 robot 형상끼리의 충돌을 검사한다. 여기서는 robot이 점이고
                        정수 스텝에서만 비교하므로, 한 스텝 안에 서로 셀을 맞바꾸는 것은 충돌로 잡히지 않는다. CBS가 계획을 찾지 못하는 폭 1
                        통로가 여기서 풀리는 이유다. 단순화한 모델에서 나온 결과이며, 실제 robot 두 대가 통로에서 서로 지나갈 수 있다는
                        뜻은 아니다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>The motion model differs from the search pages.</strong> With{" "}
                            <InlineMath math="v_{\max} = 1"/> and <InlineMath math="\delta < 1"/> agents move on an 8-connected grid with
                            waits and limited acceleration, while the search pages use a 4-connected grid. Swaps are allowed. Costs are
                            therefore not directly comparable: on <code>open01_swap</code> CBS costs 30 and db-CBS 28, and{" "}
                            <code>corridor01_head_on</code> has a solution only here.
                        </li>
                        <li>
                            <strong>Acceleration takes time.</strong> Velocity changes by at most one per axis and step. With{" "}
                            <InlineMath math="v_{\max} = 2"/> the first step from rest covers one cell on an axis, and two cells are
                            possible only from the second step. This happens on <code>open01_cross_timed</code>.
                        </li>
                        <li>
                            <strong>A looser bound is not always easier.</strong> A larger <InlineMath math="\delta"/> allows more motions but
                            also blocks more cells per constraint. The runs are therefore independent. Each starts from a root without
                            constraints, and the answer is the solution of the last run that succeeded. If every run fails, the planner
                            reports failure with cost and makespan 0. <code>expanded_nodes</code> is the total over all runs.
                        </li>
                        <li>
                            <strong>Complete and optimal only on the discretized model with <InlineMath math="\delta < 1"/>.</strong> There
                            the constraint tree works as in CBS. For <InlineMath math="\delta \ge 1"/> the two children of a conflict both
                            exclude a neighborhood of the cell, so a solution with both agents near it, in different cells, can be lost.
                        </li>
                        <li>
                            <strong>The paper's third level is not implemented.</strong> The paper passes the search result to a trajectory
                            optimization in the joint space and repeats with a smaller bound. It is probabilistically complete and
                            asymptotically optimal. Here the grid stays the same when <InlineMath math="\delta"/> shrinks, so asymptotic
                            optimality does not carry over.
                        </li>
                        <li>
                            <strong>Only the goal position matters.</strong> In the paper the goal is a full state{" "}
                            <InlineMath math="x_f"/>. Here an agent has arrived when it is on its goal cell, whatever its velocity, and no
                            constraint blocks that cell from step <InlineMath math="t"/> on. It then occupies the cell permanently.
                        </li>
                        <li>
                            <strong>Two kinds of failure.</strong> With <InlineMath math="\delta < 1"/> an empty queue means the instance has
                            no solution in this model. Running out of budget only means “no solution found within budget”.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>search 섹션과 motion model이 다르다.</strong> <InlineMath math="v_{\max} = 1"/>,{" "}
                            <InlineMath math="\delta < 1"/>이면 agent는 대기가 있고 가속이 제한된 8-connected 격자에서 움직인다. search
                            페이지들은 4-connected 격자를 쓴다. 셀을 맞바꾸는 것도 허용된다. 그래서 비용을 그대로 비교할 수는 없다.{" "}
                            <code>open01_swap</code>에서 CBS의 비용은 30, db-CBS는 28이고, <code>corridor01_head_on</code>은 여기서만 해가
                            있다.
                        </li>
                        <li>
                            <strong>가속에 시간이 걸린다.</strong> 속도는 스텝마다 축당 최대 1만큼 변한다.{" "}
                            <InlineMath math="v_{\max} = 2"/>여도 정지 상태에서 첫 스텝에는 한 축으로 한 칸만 가고, 두 칸은 두 번째
                            스텝부터 갈 수 있다. <code>open01_cross_timed</code>에서 볼 수 있다.
                        </li>
                        <li>
                            <strong>느슨한 bound가 항상 쉬운 것은 아니다.</strong> <InlineMath math="\delta"/>가 크면 가능한 운동이 늘지만
                            제약 하나가 막는 셀도 늘어난다. 그래서 각 실행은 서로 독립이다. 매번 제약이 없는 root에서 시작하고, 마지막으로
                            성공한 실행의 해를 답으로 쓴다. 모든 실행이 실패하면 비용과 makespan을 0으로 두고 실패를 보고한다.{" "}
                            <code>expanded_nodes</code>는 모든 실행의 합이다.
                        </li>
                        <li>
                            <strong>completeness와 최적성은 <InlineMath math="\delta < 1"/>인 이산화 모델에서만 성립한다.</strong> 이때 constraint
                            tree는 CBS와 똑같이 동작한다. <InlineMath math="\delta \ge 1"/>이면 충돌에서 갈라진 두 자식이 모두 그 셀의 주변까지
                            막는다. 그래서 두 agent가 그 근처의 서로 다른 셀에 있는 해를 놓칠 수 있다.
                        </li>
                        <li>
                            <strong>논문의 세 번째 단계는 구현하지 않았다.</strong> 논문은 탐색 결과를 joint 공간의 trajectory optimization에 초기값으로
                            넘기고, bound를 줄여 반복한다. 논문의 방법은 probabilistically complete하고 asymptotically optimal이다. 여기서는{" "}
                            <InlineMath math="\delta"/>를 줄여도 격자가 그대로이므로 asymptotic optimality는 성립하지 않는다.
                        </li>
                        <li>
                            <strong>goal은 위치만 본다.</strong> 논문에서는 goal이 상태 <InlineMath math="x_f"/> 전체다. 여기서는 agent가 goal
                            셀에 있고 스텝 <InlineMath math="t"/>부터 그 셀을 막는 제약이 없으면 속도와 상관없이 도착으로 본다. 도착한
                            agent는 계속 그 셀을 점유한다.
                        </li>
                        <li>
                            <strong>실패에는 두 가지가 있다.</strong> <InlineMath math="\delta < 1"/>에서 큐가 비면 이 모델에 해가 없다는
                            뜻이다. budget이 끝난 경우는 “budget 안에서 해를 찾지 못했다”는 뜻일 뿐이다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<>
                    <p>
                        For each value of <InlineMath math="\delta"/> in{" "}
                        <InlineMath math="[\delta_{\mathrm{start}}, \delta_{\mathrm{end}}]"/> the planner builds a new constraint tree. It
                        plans every agent without constraints, finds the earliest conflict (ties by cell row, column, then pair{" "}
                        <InlineMath math="i < j"/>), adds a constraint to one of the two agents in each child, and repeats until a node
                        has no conflict. The low level is A* over states <InlineMath math="(x, v, t)"/> with absolute time. The cost is{" "}
                        <InlineMath math="g = t"/>, so a state never gets a better cost later and is pushed at most once. The priority is{" "}
                        <InlineMath math="f = t + \lceil \mathrm{Chebyshev}(x, \mathrm{goal}) / (v_{\max} + \lfloor \delta \rfloor) \rceil"/>.
                        The heuristic is admissible and consistent because no legal move changes either axis by more than{" "}
                        <InlineMath math="v_{\max} + \lfloor \delta \rfloor"/>. A horizon keeps the search finite without losing solutions
                        (proof below).
                    </p>
                    <BlockMath math="\begin{gathered} (x, v) \;\to\; (x', v') \iff \exists u:\ |u - v|_\infty \le 1 \;\wedge\; |u|_\infty \le v_{\max} \\[6pt] {}\wedge\; \max\big(\mathrm{Manhattan}(x', x + u),\ \|v' - u\|_\infty\big) \le \lfloor \delta \rfloor \end{gathered}"/>
                    <Terms items={[
                        ["(x, v)", <>the state, a passable cell and an integer velocity pair. The output contains only the cells, one per step</>],
                        ["u", <>the action, a commanded velocity. It may differ from the current velocity by at most 1 per axis and must stay within ±v_max per axis. At floor(δ) = 0 the next cell is x + u and the new velocity v' is u</>],
                        ["\\delta", <>the discontinuity bound. Only its floor matters here. 0.5 and 1.5 have floors 0 and 1, and at floor 1 the discontinuity may be one cell in position and one per axis in velocity</>],
                        ["\\langle c, t \\rangle", <>a constraint: at step t stay farther than floor(δ) from cell c in Manhattan distance. At floor(δ) = 0 it is CBS's vertex constraint</>],
                        ["h = \\lceil \\mathrm{Chebyshev} / (v_{\\max} + f) \\rceil", <>the heuristic, a lower bound on the steps to the goal cell. Here f = floor(δ). No legal move changes either axis by more than v_max + f</>],
                        ["\\mathrm{reachable}", <>the cells found by a flood fill that links passable cells whose distance on each axis is at most v_max + floor(δ). At floor 0 and v_max 1 these are the 8 neighbors. With larger values a move can jump over a wall, because only the cells at whole steps are checked</>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="[\delta_{\mathrm{start}}, \delta_{\mathrm{end}}]"/>의 각 <InlineMath math="\delta"/>마다 새 constraint
                        tree를 만든다. 모든 agent를 제약 없이 계획하고, 가장 이른 충돌을 찾는다(동률은 셀 row, col, 쌍{" "}
                        <InlineMath math="i < j"/> 순). 자식마다 두 agent 중 한쪽에 제약을 추가하고, 충돌이 없는 node가 나올 때까지 반복한다.
                        low level은 절대 시간을 포함한 상태 <InlineMath math="(x, v, t)"/> 위의 A*다. 비용이{" "}
                        <InlineMath math="g = t"/>라서 같은 상태의 비용이 나중에 더 좋아지는 일이 없고, 상태마다 많아야 한 번 push한다.
                        우선순위는{" "}
                        <InlineMath math="f = t + \lceil \mathrm{Chebyshev}(x, \mathrm{goal}) / (v_{\max} + \lfloor \delta \rfloor) \rceil"/>이다.
                        허용되는 이동은 어느 축으로도 <InlineMath math="v_{\max} + \lfloor \delta \rfloor"/>보다 많이 움직이지 못하므로
                        heuristic은 admissible하고 consistent하다. horizon을 두면 해를 놓치지 않고 탐색을 유한하게 만들 수 있다(증명은 아래).
                    </p>
                    <BlockMath math="\begin{gathered} (x, v) \;\to\; (x', v') \iff \exists u:\ |u - v|_\infty \le 1 \;\wedge\; |u|_\infty \le v_{\max} \\[6pt] {}\wedge\; \max\big(\mathrm{Manhattan}(x', x + u),\ \|v' - u\|_\infty\big) \le \lfloor \delta \rfloor \end{gathered}"/>
                    <Terms items={[
                        ["(x, v)", <>상태. 통과 가능한 셀과 정수 속도 쌍이다. 출력에는 스텝마다 셀만 남는다</>],
                        ["u", <>action, 즉 commanded velocity. 현재 속도와 축마다 최대 1까지 다를 수 있고 축마다 ±v_max 안에 있어야 한다. floor(δ) = 0이면 다음 셀은 x + u이고 새 속도 v'는 u다</>],
                        ["\\delta", <>discontinuity bound. 여기서는 floor 값만 의미가 있다. 0.5와 1.5의 floor는 각각 0과 1이고, floor가 1이면 위치는 한 칸, 속도는 축마다 1까지 discontinuity가 허용된다</>],
                        ["\\langle c, t \\rangle", <>제약. 스텝 t에 셀 c에서 Manhattan 거리로 floor(δ)보다 멀리 있어야 한다. floor(δ) = 0이면 CBS의 vertex constraint와 같다</>],
                        ["h = \\lceil \\mathrm{Chebyshev} / (v_{\\max} + f) \\rceil", <>heuristic. goal 셀까지 필요한 스텝 수의 하한이다. 여기서 f = floor(δ)이다. 허용되는 이동은 어느 축으로도 v_max + f보다 많이 움직이지 못한다</>],
                        ["\\mathrm{reachable}", <>축마다 거리가 v_max + floor(δ) 이하인 통과 가능한 셀끼리 이어 flood fill로 찾은 셀들. floor가 0이고 v_max가 1이면 이웃 8칸이다. 값이 더 크면 정수 스텝의 셀만 검사하므로 이동이 벽을 뛰어넘을 수 있다</>],
                    ]}/>
                </>}
            />
            <Pseudocode code={`# ── one new CBS run per delta, loose to tight ─────────────────────────────
1  for delta in [delta_start, delta_end]:   # the bound only decreases
2    f = floor(delta)                       # tolerance in cells: 0 below delta 1
3    new CT; root plans every agent with _plan_one at this f
4    best-first: pop lowest (sum-of-arrival-steps, creation order); no conflict -> solved
5    conflict = earliest step with two agents in one cell (ties: cell row, col, pair i < j)
6    branch on both agents; a child whose agent has no path never enters the queue
7  answer = solution of the LAST run that succeeded; if none did, report failure
# ── _plan_one: A* over (cell, velocity) in absolute time ───────────────────
8  a step-0 constraint covers the start cell? -> no path, the child is dropped
9  horizon = constrained_until + |reachable| x (2*vmax+1)^2
10 frontier heap keyed (f_value, seq); f_value = t + ceil(Chebyshev(cell, goal) / (vmax + f))
11 pop: expanded += 1; goal iff cell == goal AND no constraint covers goal at ANY step >= t
12 successors: every state reachable in one legal transition, in sorted order,
   without duplicates, each pushed at most once (g == t never improves)
13 a successor is blocked when any constraint covers its cell at its step`}
            />
            <T
                en={<ol>
                    <li>The planner runs once for each bound, 1.5 and then 0.5 by default. The bound may not increase.</li>
                    <li>Only floor(δ) enters the calculation. Below 1 it is 0 and no discontinuity is allowed.</li>
                    <li>The root plans every agent alone. No constraint is carried over from the previous bound.</li>
                    <li>The node with the lowest sum of arrival steps is popped first, and ties go to the older node. For δ &lt; 1 the
                        first node without a conflict is jointly optimal, because each path is optimal under its constraints and every
                        solution remains in one of the children.</li>
                    <li>A conflict is two agents in the same cell at the same step. An agent that has arrived stays in its cell and is
                        still checked. There is no edge conflict, so agents may swap cells within a step.</li>
                    <li>Each child constrains one of the two agents and replans only that agent. If it has no path, the child is
                        discarded.</li>
                    <li>A later run replaces the answer of an earlier one if it succeeds. The metrics record the δ of the answer.</li>
                    <li>If a constraint covers the start cell at step 0, no move can avoid it, so the agent has no path.</li>
                    <li>The search does not go past the horizon. Proposition 2 shows that longer paths are not needed.</li>
                    <li>The heap is ordered by t plus the heuristic. Ties go to the entry created first.</li>
                    <li>The goal test looks at position only. It also requires that no constraint covers the goal cell at any step ≥ t,
                        because the agent stays there after arriving.</li>
                    <li>Successors are listed in the fixed order (row, col, v_row, v_col), so the result is the same in every
                        language.</li>
                    <li>A constraint applies only at its own step, and at floor(δ) ≥ 1 it also covers cells near its cell.</li>
                </ol>}
                ko={<ol>
                    <li>bound마다 한 번씩 실행한다. 기본값은 1.5, 0.5 순이다. bound를 늘리는 설정은 허용하지 않는다.</li>
                    <li>계산에는 floor(δ)만 쓰인다. δ가 1보다 작으면 0이고, discontinuity를 전혀 허용하지 않는다.</li>
                    <li>root에서는 모든 agent를 따로 계획한다. 이전 bound에서 만든 제약은 가져오지 않는다.</li>
                    <li>도착 스텝의 합이 가장 작은 node를 먼저 꺼내고, 동률이면 먼저 만든 것을 고른다. δ &lt; 1이면 처음 나온 충돌 없는
                        node가 전체 최적이다. 각 경로가 자기 제약 아래에서 최적이고, 모든 해가 두 자식 중 하나에 남기 때문이다.</li>
                    <li>충돌은 두 agent가 같은 스텝에 같은 셀에 있는 것이다. 도착한 agent도 셀에 머물러 있으므로 계속 검사한다. edge
                        conflict는 없으므로 한 스텝 안에 셀을 맞바꿀 수 있다.</li>
                    <li>자식마다 두 agent 중 하나에 제약을 추가하고 그 agent만 다시 계획한다. 경로가 없으면 그 자식은 버린다.</li>
                    <li>나중 실행이 성공하면 이전 답을 바꾼다. 답을 얻은 δ는 metric에 기록한다.</li>
                    <li>스텝 0의 제약이 start 셀을 덮으면 어떤 이동으로도 피할 수 없으므로 그 agent의 경로는 없다.</li>
                    <li>horizon을 넘어서는 탐색하지 않는다. 더 긴 경로가 필요 없다는 것은 명제 2에서 보인다.</li>
                    <li>heap은 t에 heuristic을 더한 값으로 정렬한다. 동률이면 먼저 만든 항목이 앞선다.</li>
                    <li>goal 검사는 위치만 본다. agent는 도착한 뒤 그 셀에 머물므로, 스텝 t 이후로 goal 셀을 덮는 제약이 없어야
                        한다.</li>
                    <li>successor는 고정된 순서(row, col, v_row, v_col)로 나열한다. 그래서 언어와 상관없이 결과가 같다.</li>
                    <li>제약은 자기 스텝에만 적용된다. floor(δ) ≥ 1이면 해당 셀의 주변까지 막는다.</li>
                </ol>}
            />
            <Proof title={t("Proposition 1 (at floor(δ) = 0 the transition is the exact double integrator)", "명제 1 (floor(δ) = 0에서 전이는 정확한 double integrator다)")}>
                <T
                    en={<p>
                        At <InlineMath math="\lfloor \delta \rfloor = 0"/> the condition for a legal transition is{" "}
                        <InlineMath math="\max(\mathrm{Manhattan}(x', x + u), |v' - u|_\infty) \le 0"/>. Both terms are non-negative, so both
                        must be 0. The first gives <InlineMath math="x' = x + u"/> and the second gives{" "}
                        <InlineMath math="v' = u"/>. A transition is therefore legal if and only if{" "}
                        <InlineMath math="|v' - v|_\infty \le 1"/>, <InlineMath math="|v'|_\infty \le v_{\max}"/> and{" "}
                        <InlineMath math="x' = x + v'"/>. Position adds up velocity, and velocity changes by at most one per axis and
                        step. This is the discrete double integrator. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="\lfloor \delta \rfloor = 0"/>이면 전이가 허용되는 조건은{" "}
                        <InlineMath math="\max(\mathrm{Manhattan}(x', x + u), |v' - u|_\infty) \le 0"/>이다. 두 항 모두 음수가 아니므로 둘 다
                        0이어야 한다. 첫 항에서 <InlineMath math="x' = x + u"/>, 둘째 항에서 <InlineMath math="v' = u"/>를 얻는다. 따라서
                        전이가 허용될 필요충분조건은 <InlineMath math="|v' - v|_\infty \le 1"/>,{" "}
                        <InlineMath math="|v'|_\infty \le v_{\max}"/>, <InlineMath math="x' = x + v'"/>이다. 위치에는 속도가 더해지고, 속도는
                        스텝마다 축당 최대 1만큼 변한다. 이것이 이산 double integrator다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <Proof title={t("Proposition 2 (the horizon does not exclude any solvable case)", "명제 2 (horizon 때문에 해를 놓치지 않는다)")}>
                <T
                en={<p>
                    Fix <InlineMath math="\delta"/> and one agent's constraints. Let <InlineMath math="T"/> be the latest constrained step
                    and <InlineMath math="S"/> the set of states over the flood-filled cells, with{" "}
                    <InlineMath math="(2v_{\max}+1)^2"/> velocities per cell. A move reaches a passable cell at most{" "}
                    <InlineMath math="v_{\max} + f"/> away on each axis, with <InlineMath math="f = \lfloor \delta \rfloor"/>, so by
                    induction every visited cell is in the flood fill. If the goal is not, it cannot be reached. Now take a feasible path
                    that arrives at step <InlineMath math="\tau > T + |S|"/>. The steps{" "}
                    <InlineMath math="T + 1, \dots, \tau"/> contain more than <InlineMath math="|S|"/> states, so some state occurs at two
                    steps <InlineMath math="t_1 < t_2"/> with <InlineMath math="t_1 > T"/>. Remove the part between them. The remaining
                    path is legal because both ends are the same state. It satisfies the constraints, since everything up to step{" "}
                    <InlineMath math="T"/> is unchanged and no constraint applies later. It still ends at the goal, at a step after{" "}
                    <InlineMath math="T"/>, so the goal test accepts it. Repeating this gives a feasible path of length at most{" "}
                    <InlineMath math="T + |S|"/>, which is within the horizon. The low-level search is therefore complete on the discretized
                    model. <InlineMath math="\blacksquare"/>
                </p>}
                ko={<p>
                    <InlineMath math="\delta"/>와 agent 하나의 제약들을 고정한다. <InlineMath math="T"/>를 제약이 걸린 가장 늦은 스텝,{" "}
                    <InlineMath math="S"/>를 flood fill로 찾은 셀들 위의 상태 집합이라 하자. 셀마다 속도가{" "}
                    <InlineMath math="(2v_{\max}+1)^2"/>가지다. <InlineMath math="f = \lfloor \delta \rfloor"/>라 하면 이동은 축마다 최대{" "}
                    <InlineMath math="v_{\max} + f"/> 떨어진 통과 가능한 셀에 도달한다. 귀납법으로 방문하는 셀은 모두 flood fill 안에 있고,
                    goal이 그 밖에 있으면 도달할 수 없다. 이제 스텝 <InlineMath math="\tau > T + |S|"/>에 도착하는 유효한 경로를 생각한다. 스텝{" "}
                    <InlineMath math="T + 1, \dots, \tau"/>에는 상태가 <InlineMath math="|S|"/>개보다 많으므로, 어떤 상태가 두 스텝{" "}
                    <InlineMath math="t_1 < t_2"/>에 반복해서 나오고 <InlineMath math="t_1 > T"/>이다. 그 사이를 잘라낸다. 양 끝의 상태가
                    같으므로 남은 경로도 허용되는 전이로 이어진다. 스텝 <InlineMath math="T"/>까지는 그대로이고 그 뒤에는 제약이 없으므로
                    제약도 모두 만족한다. 경로는 여전히 <InlineMath math="T"/>보다 늦은 스텝에 goal에서 끝나므로 goal 검사를 통과한다. 이를
                    반복하면 길이가 <InlineMath math="T + |S|"/> 이하인 유효한 경로를 얻고, 이 경로는 horizon 안에 있다. 따라서 low-level
                    탐색은 이산화 모델에서 complete하다. <InlineMath math="\blacksquare"/>
                </p>}
                />
            </Proof>

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Transitions.</strong> Take <InlineMath math="v_{\max} = 1"/> and <InlineMath math="\delta = 0.5"/>. An agent at rest
                        may choose <InlineMath math="u \in \{-1,0,1\}^2"/> and has 9 successors. With velocity (0,1) the
                        column component can only be 0 or 1, and 6 successors remain. With velocity (1,1) there are 4. At{" "}
                        <InlineMath math="\delta = 1.5"/> the numbers for rest and (0,1) are 133 and 107 in open space, because the cell and the
                        velocity may each deviate by one. The looser bound therefore makes a single expansion more than ten times as expensive.
                    </p>
                    <p>
                        <strong>Acceleration.</strong> With <InlineMath math="v_{\max} = 2"/> an agent starts from rest and has to cover{" "}
                        <InlineMath math="D"/> cells in a straight line. The first step covers one cell and every later step at most two, so the
                        minimum number of steps is <InlineMath math="1 + \lceil (D-1)/2 \rceil"/>.
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="D"/></th><th>1</th><th>2</th><th>3</th><th>4</th><th>5</th><th>6</th></tr></thead>
                        <tbody>
                        <tr><td>heuristic <InlineMath math="\lceil D/2 \rceil"/></td><td>1</td><td>1</td><td>2</td><td>2</td><td>3</td><td>3</td></tr>
                        <tr><td>steps, goal position only (this implementation)</td><td>1</td><td>2</td><td>2</td><td>3</td><td>3</td><td>4</td></tr>
                        <tr><td>steps, goal state with velocity 0</td><td>2</td><td>3</td><td>4</td><td>4</td><td>5</td><td>5</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The heuristic ignores the initial acceleration and is one step too low for even <InlineMath math="D"/>. The last row
                        shows what the position-only goal test leaves out. For <InlineMath math="D = 4"/> the returned path has the
                        velocities 1, 1, 2 and ends on the goal cell at velocity 2. A robot with the same limits that must stop there needs 1, 2, 1, 0. The
                        output is therefore not a complete trajectory for a robot that has to come to rest.
                    </p>
                    <p>
                        <strong>A conflict.</strong> On <code>tee01_head_on_timed</code> the two unconstrained paths follow the corridor and meet in (1,3)
                        at step 2. The two children receive the constraint{" "}
                        <InlineMath math="\langle (1,3), 2 \rangle"/> for one agent each. The solution, with cost 5 + 4 = 9, constrains agent 0:
                    </p>
                    <table>
                        <thead><tr><th>Step</th><th>0</th><th>1</th><th>2</th><th>3</th><th>4</th><th>5</th></tr></thead>
                        <tbody>
                        <tr><td>Agent 0, cell</td><td>(1,1)</td><td>(1,2)</td><td>(0,3)</td><td>(0,3)</td><td>(1,4)</td><td>(1,5)</td></tr>
                        <tr><td>Agent 0, velocity</td><td>(0,0)</td><td>(0,1)</td><td>(−1,1)</td><td>(0,0)</td><td>(1,1)</td><td>(0,1)</td></tr>
                        <tr><td>Agent 1, cell</td><td>(1,5)</td><td>(1,4)</td><td>(1,3)</td><td>(1,2)</td><td>(1,1)</td><td>(1,1)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Agent 0 enters the side cell with row velocity −1. Leaving at the next step would require row velocity 1, a change of 2, so it
                        spends step 3 at rest. This wait comes from the acceleration limit and not from a conflict. The diagonal
                        moves (1,2) → (0,3) and (0,3) → (1,4) pass the corners of walls, which the model does not check. On a real map they would need a collision
                        check of the swept shape.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>전이.</strong> <InlineMath math="v_{\max} = 1"/>, <InlineMath math="\delta = 0.5"/>라고 하자. 정지한 agent는{" "}
                        <InlineMath math="u \in \{-1,0,1\}^2"/>를 고를 수 있어 successor가 9개다. 속도가 (0,1)이면 열 성분이 0이나 1만 될 수
                        있으므로 6개가 남는다. 속도가 (1,1)이면 4개다. <InlineMath math="\delta = 1.5"/>이면 셀과 속도가 각각 1까지 어긋날 수
                        있어, 빈 공간에서 정지 상태와 (0,1)의 successor가 133개와 107개로 늘어난다. bound를 느슨하게 하면 확장 한 번의 계산이 열
                        배 넘게 비싸진다.
                    </p>
                    <p>
                        <strong>가속.</strong> <InlineMath math="v_{\max} = 2"/>인 agent가 정지 상태에서 출발해 직선으로{" "}
                        <InlineMath math="D"/>칸을 간다고 하자. 첫 스텝에는 한 칸, 그 뒤로는 스텝마다 많아야 두 칸을 가므로 최소 스텝 수는{" "}
                        <InlineMath math="1 + \lceil (D-1)/2 \rceil"/>이다.
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="D"/></th><th>1</th><th>2</th><th>3</th><th>4</th><th>5</th><th>6</th></tr></thead>
                        <tbody>
                        <tr><td>heuristic <InlineMath math="\lceil D/2 \rceil"/></td><td>1</td><td>1</td><td>2</td><td>2</td><td>3</td><td>3</td></tr>
                        <tr><td>goal 위치만 볼 때의 스텝(이 구현)</td><td>1</td><td>2</td><td>2</td><td>3</td><td>3</td><td>4</td></tr>
                        <tr><td>goal에서 속도가 0이어야 할 때의 스텝</td><td>2</td><td>3</td><td>4</td><td>4</td><td>5</td><td>5</td></tr>
                        </tbody>
                    </table>
                    <p>
                        heuristic은 초기 가속을 무시하므로 <InlineMath math="D"/>가 짝수일 때 한 스텝 작다. 마지막 행은 위치만 보는 goal 검사가
                        빠뜨리는 것을 보여 준다. <InlineMath math="D = 4"/>일 때 반환되는 경로의 속도는 1, 1, 2이고 goal 셀에 속도 2로 도착한다.
                        같은 한계를 가진 robot이 거기서 멈추려면 1, 2, 1, 0이 필요하다. 따라서 정지해야 하는 robot에게 이 출력은 완전한
                        trajectory가 아니다.
                    </p>
                    <p>
                        <strong>충돌.</strong> <code>tee01_head_on_timed</code>에서 제약 없이 구한 두 경로는 통로를 따라가다 스텝 2에 (1,3)에서
                        만난다. 두 자식은 각각 한 agent에 제약 <InlineMath math="\langle (1,3), 2 \rangle"/>을 준다. 비용이 5 + 4 = 9인 해는
                        agent 0에 제약을 준 쪽에서 나온다.
                    </p>
                    <table>
                        <thead><tr><th>스텝</th><th>0</th><th>1</th><th>2</th><th>3</th><th>4</th><th>5</th></tr></thead>
                        <tbody>
                        <tr><td>Agent 0, 셀</td><td>(1,1)</td><td>(1,2)</td><td>(0,3)</td><td>(0,3)</td><td>(1,4)</td><td>(1,5)</td></tr>
                        <tr><td>Agent 0, 속도</td><td>(0,0)</td><td>(0,1)</td><td>(−1,1)</td><td>(0,0)</td><td>(1,1)</td><td>(0,1)</td></tr>
                        <tr><td>Agent 1, 셀</td><td>(1,5)</td><td>(1,4)</td><td>(1,3)</td><td>(1,2)</td><td>(1,1)</td><td>(1,1)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        agent 0은 행 방향 속도 −1로 옆 셀에 들어간다. 다음 스텝에 바로 나오려면 행 방향 속도가 1이어야 하는데 변화량이 2이므로,
                        스텝 3에는 정지해 있어야 한다. 이 대기는 충돌이 아니라 가속 한계 때문에 생긴다. 대각선 이동 (1,2) → (0,3)과 (0,3) →
                        (1,4)는 벽의 모서리를 지나지만 모델은 이를 검사하지 않는다. 실제 맵에서는 robot 형상이 쓸고 지나가는 영역의 충돌
                        검사가 필요하다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    For δ &lt; 1 the motion follows the discrete double integrator, and the solution found is optimal under that model. On{" "}
                    <code>open01_swap_timed</code> the cost is 28, compared with 30 for CBS on the 4-connected grid, because diagonal moves let
                    both agents pass without extra steps. On <code>tee01_head_on_timed</code> the cost is 9. One agent enters the stem and has
                    to spend a step there, since it cannot reverse its vertical velocity at once. The planner does not smooth trajectories,
                    because the paper's optimization stage is missing. It does not refine the grid when δ decreases. It accepts only integer
                    velocity limits, and the sandbox shows an error card for a limit such as 0.25. A run with a looser bound may succeed while
                    the tighter one fails, or the other way around, so the result always states the δ at which it was found.
                </p>}
                ko={<p>
                    δ &lt; 1이면 운동이 이산 double integrator를 따르고, 찾은 해는 그 모델에서 최적이다. <code>open01_swap_timed</code>의 비용은
                    28이다. 4-connected 격자의 CBS는 30인데, 여기서는 대각선으로 움직일 수 있어 두 agent가 추가 스텝 없이 지나간다.{" "}
                    <code>tee01_head_on_timed</code>의 비용은 9다. 한 agent가 줄기로 들어가는데, 세로 속도를 바로 뒤집을 수 없어 그곳에서 한
                    스텝을 더 쓴다. 논문의 최적화 단계가 없으므로 trajectory를 매끄럽게 다듬지는 않는다. δ를 줄여도 격자는 세밀해지지 않는다. 속도
                    한계는 정수만 받고, 0.25 같은 값을 넣으면 sandbox에 error 카드가 나온다. 느슨한 bound에서는 풀리고 엄격한 bound에서는 실패할
                    수도, 그 반대일 수도 있으므로 결과에는 해를 찾은 δ를 함께 적는다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the planner in your browser. Draw walls, drag endpoints or add agents, and it re-plans and
                        replays from step 0. It starts with δ = 0.5, where motion is the exact double integrator, and the δ chip changes it.
                        Non-integer velocity limits are rejected with an error message. The numbers below are for δ = 0.5.
                    </p>
                    <ul>
                        <li><code>open01_cross_timed</code>: agent 1 has vmax 2 and starts with one cell per step before moving two. The two
                            individually optimal paths do not conflict. The sum is 25 and the makespan 16.</li>
                        <li><code>open01_swap_timed</code>: both agents shift diagonally and pass each other without waiting, at cost
                            28 = 14 + 14.</li>
                        <li><code>pocket01_swap_timed</code>: agent 1 passes through the pocket cells without waiting. The cost is 8.</li>
                        <li><code>tee01_head_on_timed</code>: agent 0 waits one step in the stem. The cost is 9.</li>
                        <li><code>corridor01_head_on_timed</code>: swapping cells is allowed here, but the two agents would meet in the middle
                            cell at the same step, so one waits a step. The cost is 9 and the makespan 5.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 planner를 브라우저에서 직접 실행한다. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 스텝
                        0부터 재생한다. 처음에는 δ = 0.5로 실행하고 이때 운동은 정확한 double integrator를 따른다. δ는 칩으로 바꾼다. 정수가 아닌 속도
                        한계는 거부되고 오류 메시지가 나온다. 아래 수치는 δ = 0.5일 때의 값이다.
                    </p>
                    <ul>
                        <li><code>open01_cross_timed</code>: agent 1은 vmax가 2이고, 첫 스텝에 한 칸을 간 뒤 두 칸씩 움직인다. 각자의 최적
                            경로끼리 충돌이 없다. 합은 25, makespan은 16이다.</li>
                        <li><code>open01_swap_timed</code>: 두 agent가 대각선으로 비켜 기다리지 않고 지나간다. 비용은 28 = 14 + 14다.</li>
                        <li><code>pocket01_swap_timed</code>: agent 1이 pocket 셀을 거쳐 기다리지 않고 지나간다. 비용은 8이다.</li>
                        <li><code>tee01_head_on_timed</code>: agent 0이 줄기에서 한 스텝을 기다린다. 비용은 9다.</li>
                        <li><code>corridor01_head_on_timed</code>: 셀을 맞바꾸는 것은 허용되지만 두 agent가 가운데 셀에 같은 스텝에 도착하게
                            되므로 한쪽이 한 스텝 기다린다. 비용은 9, makespan은 5다.</li>
                    </ul>
                </>}
            />
            <Sandbox label={t(
                "Live db-CBS sandbox. Draw walls, drag endpoints, add agents or change vmax or δ, and the planner re-runs and replays the result",
                "라이브 db-CBS sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하거나 vmax나 δ를 바꾸면 다시 계획하고 재생한다",
            )} presets={PRESETS} run={runLive} deltaHint={{
                en: "The δ chip cycles through 0.5, 1 and 1.5. Only floor(δ) matters: at 0.5 motion is the exact double integrator, while 1 and 1.5 both allow a discontinuity of one cell in position and one per axis in velocity.",
                ko: "δ 칩을 누르면 0.5, 1, 1.5 순으로 바뀐다. floor(δ)만 의미가 있다. 0.5에서는 정확한 double integrator이고, 1과 1.5에서는 똑같이 위치 한 칸, 축마다 속도 1까지의 discontinuity를 허용한다.",
            }}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The Python and C++ implementations have the same structure, and the sandbox above runs a TypeScript port of them. All
                    three use the same successor order, heap tie-breaking and conflict order. Velocities and steps are integers, so costs and
                    heap keys are exact in every language. The Python and C++ demos use the default sequence [1.5, 0.5], while the sandbox runs
                    once with the δ on the chip.
                </p>}
                ko={<p>
                    Python과 C++ 구현은 구조가 같고, 위 sandbox는 이를 TypeScript로 옮긴 엔진을 실행한다. 셋 모두 successor 순서, heap의 동률
                    처리, 충돌을 고르는 순서가 같다. 속도와 스텝이 정수라 비용과 heap key는 어느 언어에서나 오차가 없다. Python과 C++ 데모는
                    기본 순서 [1.5, 0.5]로 실행하고, sandbox는 칩에 표시된 δ로 한 번만 실행한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/kinodynamic/db_cbs.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/kinodynamic/db_cbs.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/kinodynamic/db_cbs.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/kinodynamic/db_cbs.hpp`,
                            },
                            {
                                name: "cpp/src/kinodynamic/db_cbs.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/kinodynamic/db_cbs.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Python and C++ sources of the planner",
                    "planner의 Python과 C++ 소스",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    A. Moldagalieva, J. Ortiz-Haro, M. Toussaint & W. Hönig,{" "}
                    <a href="https://doi.org/10.1109/ICRA57147.2024.10610999" target="_blank" rel="noopener noreferrer">
                        <em>db-CBS: Discontinuity-Bounded Conflict-Based Search for Multi-Robot Kinodynamic Motion Planning</em>
                    </a>,
                    ICRA 2024, 14569–14575. DOI 10.1109/ICRA57147.2024.10610999, arXiv:2309.16445.
                </li>
            </ol>
        </>
    )
}

export default DbCbs
