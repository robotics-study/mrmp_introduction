import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {InlineMath} from "../../../components/math/Tex";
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
