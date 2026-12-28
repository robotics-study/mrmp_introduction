import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";

// kinodynamic 섹션 소개 페이지. 이산 계획을 속도 한계에 맞는 스케줄로 바꾸는 MAPF-POST와
// 속도를 상태에 넣어 탐색하는 db-CBS를 소개한다.
const KinodynamicPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Search-based planners produce paths indexed by discrete steps, assuming that every robot moves one cell per step.
                    Real robots have different velocity limits and need time to accelerate. This section takes those limits into
                    account in two ways. MAPF-POST takes a finished discrete plan as <em>input</em> and computes when each robot
                    should enter and leave each location. db-CBS includes velocity in the search state and plans the motion directly.
                    Most of this page explains the first approach, and the last section compares the two.
                </p>}
                ko={<p>
                    search 기반 planner는 모든 로봇이 한 스텝에 한 칸씩 움직인다고 가정하고, 이산 스텝으로 표시한 경로를 만든다. 실제
                    로봇은 속도 한계가 저마다 다르고 가속하는 데도 시간이 걸린다. 이 섹션은 이런 한계를 두 가지 방법으로 다룬다.
                    MAPF-POST는 완성된 이산 계획을 <em>입력</em>으로 받아 각 로봇이 위치마다 언제 들어가고 떠날지 계산한다. db-CBS는
                    속도를 탐색 상태에 넣어 운동을 직접 계획한다. 이 페이지는 주로 첫 번째 방법을 설명하고, 마지막 절에서 둘을
                    비교한다.
                </p>}
            />

            <h2>{t("The Problem in Continuous Time", "연속 시간에서의 문제 정의")}</h2>
            <T
                en={<>
                    <p>
                        A robot cannot change its velocity instantaneously. In the simplest model with this property, the double integrator,
                        the acceleration is the input:
                    </p>
                    <BlockMath math="\dot{p}_i = v_i, \quad \dot{v}_i = a_i, \qquad \lVert v_i \rVert \le v_i^{\max}, \quad \lVert a_i \rVert \le a_i^{\max}, \qquad \lVert p_i(t) - p_j(t) \rVert \ge r_i + r_j \;\; \forall t,\; i \ne j"/>
                    <Terms items={[
                        ["p_i,\\ v_i", <>new term: position and velocity of robot <InlineMath math="i"/> in the plane</>],
                        ["a_i", <>new term: acceleration, the control input</>],
                        ["v_i^{\\max},\\ a_i^{\\max}", <>new term: limits on speed and acceleration</>],
                        ["r_i", <>new term: radius of robot <InlineMath math="i"/></>],
                    ]}/>
                    <p>
                        The task is to find inputs <InlineMath math="a_i(t)"/> that bring every robot from its start state to its goal state
                        in the least time. Donald, Xavier, Canny and Reif (1993) introduced the name <em>kinodynamic planning</em> for problems with such kinematic
                        and dynamic constraints and gave a polynomial-time approximation algorithm for one point robot. The state of one robot has 4 dimensions,
                        and the joint state of <InlineMath math="k"/> robots has{" "}
                        <InlineMath math="4k"/>: 8 for two robots and 16 for four, twice as many as with positions alone.
                    </p>
                    <p>
                        A discrete plan violates this model at every start, stop and turn. A robot that brakes with{" "}
                        <InlineMath math="a^{\max}"/> from speed <InlineMath math="v"/> needs the distance{" "}
                        <InlineMath math="v^2/(2a^{\max})"/>. At 1 m/s and 0.5 m/s² this is 1 m, two cells of the 0.5 m maps used here. Both
                        algorithms of this section solve a simplified version of the problem. MAPF-POST keeps the speed limit and drops the
                        acceleration limit. db-CBS keeps both but discretizes positions, velocities and time.
                    </p>
                    <p>
                        <strong>The version of MAPF-POST.</strong> The setting is still a graph <InlineMath math="G = (V, E)"/> with <InlineMath math="k"/> point agents and fixed
                        goals. Agent <InlineMath math="i"/> now has a velocity limit <InlineMath math="v_i^{\max}"/>, and a solution gives each
                        agent a route with arrival times. A move takes at least{" "}
                        <InlineMath math="1/v_i^{\max}"/>, and an agent that has to wait crosses part of the edge more slowly. Since agents are between
                        cells most of the time, checking that no two of them share a cell at the same step is not enough. MAPF-POST
                        instead places a protected cloud around each location and makes sure that one agent has left it before the
                        next one enters.
                    </p>
                    <p>
                        MAPF-POST does not search for routes. Given a collision-free discrete plan it always produces a schedule, because the
                        constraint network is consistent. If the underlying solver finds no plan, MAPF-POST fails too. It therefore answers
                        how an existing plan should be timed for real velocities, not whether the agents can reach their goals.
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇은 속도를 순간적으로 바꿀 수 없다. 이 성질을 가진 가장 간단한 모델이 double integrator이고, 가속도가 입력이다.
                    </p>
                    <BlockMath math="\dot{p}_i = v_i, \quad \dot{v}_i = a_i, \qquad \lVert v_i \rVert \le v_i^{\max}, \quad \lVert a_i \rVert \le a_i^{\max}, \qquad \lVert p_i(t) - p_j(t) \rVert \ge r_i + r_j \;\; \forall t,\; i \ne j"/>
                    <Terms items={[
                        ["p_i,\\ v_i", <>새로 추가된 항. 평면에서 로봇 <InlineMath math="i"/>의 위치와 속도</>],
                        ["a_i", <>새로 추가된 항. 가속도, 즉 제어 입력</>],
                        ["v_i^{\\max},\\ a_i^{\\max}", <>새로 추가된 항. 속력과 가속도의 한계</>],
                        ["r_i", <>새로 추가된 항. 로봇 <InlineMath math="i"/>의 반지름</>],
                    ]}/>
                    <p>
                        모든 로봇을 시작 상태에서 목표 상태까지 가장 짧은 시간에 옮기는 입력 <InlineMath math="a_i(t)"/>를 찾는 것이 문제다.
                        Donald, Xavier, Canny, Reif(1993)는 이처럼 kinematic 제약과 dynamic 제약이 함께 있는 문제에 <em>kinodynamic
                        planning</em>이라는 이름을 붙이고, 점 로봇 한 대에 대한 다항 시간 근사 알고리즘을 제시했다. 로봇 한 대의 상태는 4차원이고{" "}
                        <InlineMath math="k"/>대의 joint 상태는 <InlineMath math="4k"/>차원이다. 두 대면 8차원, 네 대면 16차원으로 위치만 다룰
                        때의 두 배다.
                    </p>
                    <p>
                        이산 계획은 출발하고 멈추고 방향을 바꿀 때마다 이 모델을 어긴다. 속력 <InlineMath math="v"/>에서{" "}
                        <InlineMath math="a^{\max}"/>로 제동하는 로봇에는 거리 <InlineMath math="v^2/(2a^{\max})"/>가 필요하다. 1 m/s와 0.5
                        m/s²이면 1 m이고, 여기서 쓰는 0.5 m 맵에서 두 칸이다. 이 섹션의 두 알고리즘은 모두 단순화한 문제를 푼다. MAPF-POST는 속력
                        한계를 유지하고 가속도 한계를 뺀다. db-CBS는 둘 다 유지하지만 위치, 속도, 시간을 이산화한다.
                    </p>
                    <p>
                        <strong>MAPF-POST가 푸는 문제.</strong> 그래프 <InlineMath math="G = (V, E)"/> 위에 점 agent <InlineMath math="k"/>대와 고정된 goal이 있는 설정은 그대로다.
                        여기에 agent <InlineMath math="i"/>마다 속도 한계 <InlineMath math="v_i^{\max}"/>가 생기고, 해는 agent별 route와 도착
                        시각이 된다. 이동 한 번에 적어도 <InlineMath math="1/v_i^{\max}"/>가 걸리고, 기다려야 하는 agent는 edge의 일부를 천천히
                        지난다. agent가 셀과 셀 사이에 있는 시간이 길어지므로, 같은 스텝에 같은 셀을 쓰지
                        않는지만 확인해서는 부족하다. MAPF-POST는 위치마다 protected cloud를 두고, 한 agent가 그 영역을 떠난 뒤에 다음 agent가
                        들어가게 한다.
                    </p>
                    <p>
                        MAPF-POST는 경로를 탐색하지 않는다. 충돌 없는 이산 계획이 있으면 제약 네트워크가 일관되므로 항상 스케줄이 나온다.
                        바탕이 되는 solver가 계획을 찾지 못하면 MAPF-POST도 실패한다. 즉 agent들이 goal에 갈 수 있는지가 아니라, 이미 있는
                        계획을 실제 속도에 맞춰 언제 실행할지를 정하는 방법이다.
                    </p>
                </>}
            />

            <h2>{t("Why Post-Process", "왜 후처리인가")}</h2>
            <T
                en={<p>
                    Planning directly with continuous motion makes the search space much larger. Post-processing keeps the discrete planner
                    and its guarantees, such as CBS's optimal sum of costs on the grid, and handles time in a separate step. Steps become
                    arrival times, and the order in which agents use a shared location becomes a precedence constraint. The result is a
                    Simple Temporal Network, whose earliest schedule can be computed in polynomial time with Bellman-Ford. The drawback is
                    that the routes and the passing order are fixed before velocities are considered. The schedule is the best one for that
                    plan, but another plan might be faster for the same robots.
                </p>}
                ko={<p>
                    연속적인 운동을 처음부터 함께 계획하면 탐색 공간이 훨씬 커진다. 후처리는 이산 planner와 그 보장(예를 들어 격자에서
                    sum-of-costs가 최적인 CBS)을 그대로 두고 시간을 별도 단계에서 다룬다. 스텝은 도착 시각이 되고, 공유 위치를 쓰는 순서는
                    precedence 제약이 된다. 이렇게 만든 Simple Temporal Network에서 가장 이른 스케줄은 Bellman-Ford로 다항 시간에 구할 수
                    있다. 단점은 속도를 고려하기 전에 route와 통과 순서가 정해진다는 것이다. 스케줄은 그 계획에 대해서는 최선이지만, 같은
                    로봇들에게 더 빠른 다른 계획이 있을 수 있다.
                </p>}
            />

            <h2>{t("Input from the Search-Based Planner", "Search 기반 planner에서 받는 입력")}</h2>
            <T
                en={<p>
                    The implementation of MAPF-POST calls the CBS of the search section and uses its plan. The guarantees and limits of CBS
                    come with it: the plan is optimal on the grid, but CBS may exhaust its budget, as it does in the width-1 corridor, and
                    then there is nothing to schedule. The scenarios use the same maps as the search pages with a velocity limit added to
                    each agent. Shared cells play a different role here. In the search section two agents may use the same cell at different
                    steps without any further condition. In the schedule each such pair becomes an ordering constraint, and how early the
                    second agent may arrive depends on both velocities.
                </p>}
                ko={<p>
                    MAPF-POST 구현은 search 섹션의 CBS를 호출해 그 계획을 쓴다. CBS의 보장과 한계도 함께 따라온다. 계획은 격자에서
                    최적이지만, 폭 1 통로처럼 CBS가 budget을 다 쓰면 스케줄을 만들 계획이 없다. 시나리오는 search 페이지와 같은 맵에 agent별
                    속도 한계를 더한 것이다. 공유 셀의 의미는 달라진다. search 섹션에서는 두 agent가 같은 셀을 다른 스텝에 쓰면 더 따질
                    것이 없다. 스케줄에서는 이런 쌍마다 순서 제약이 생기고, 나중에 오는 agent가 얼마나 일찍 도착할 수 있는지는 두 agent의
                    속도에 달려 있다.
                </p>}
            />

            <h2>{t("The Two Algorithms", "두 알고리즘")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>MAPF-POST</strong> (Hönig et al., ICAPS 2016) converts a discrete plan into a Temporal Plan Graph and
                            then into a Simple Temporal Network. It handles velocity limits but not acceleration. It is easiest to read after
                            CBS, because it uses the same maps and plans. The paper's extension to robots that turn in place is not
                            implemented.</li>
                        <li><strong>db-CBS</strong> (Moldagalieva et al., ICRA 2024) keeps the constraint tree of CBS and changes the
                            low-level search. States contain a cell and a velocity, and velocity changes by at most one cell per step on each
                            axis. Conflicts are checked only at whole steps, so its results are not directly comparable with those of the
                            search section. The paper's trajectory optimization is not implemented.</li>
                    </ul>
                    <table>
                        <thead><tr><th></th><th>MAPF-POST</th><th>db-CBS</th></tr></thead>
                        <tbody>
                        <tr><td>Input</td><td>a discrete plan</td><td>the instance itself</td></tr>
                        <tr><td>Speed limit</td><td>any positive number</td><td>positive integer, per axis</td></tr>
                        <tr><td>Acceleration limit</td><td>none</td><td>1 cell/step² per axis</td></tr>
                        <tr><td>Time</td><td>continuous</td><td>discrete steps</td></tr>
                        <tr><td>Collision check</td><td>order of passage through each cell, minimum distance guaranteed</td><td>same cell at the same step</td></tr>
                        <tr><td>Optimal in</td><td>the arrival times for the given routes and order</td><td>the sum of arrival steps in the discretized model, for δ &lt; 1</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The results of the Python implementations with default parameters, as sum of arrival times / makespan:
                    </p>
                    <table>
                        <thead><tr><th>Scenario</th><th>Velocity limits</th><th>CBS (steps)</th><th>MAPF-POST</th><th>db-CBS</th></tr></thead>
                        <tbody>
                        <tr><td><code>open01_cross_timed</code></td><td>1, 2</td><td>33 / 17</td><td>28.375 / 16</td><td>25 / 16</td></tr>
                        <tr><td><code>open01_swap_timed</code></td><td>1, 1</td><td>30 / 16</td><td>30 / 16</td><td>28 / 14</td></tr>
                        <tr><td><code>tee01_head_on_timed</code></td><td>1, 1</td><td>11 / 6</td><td>10.5 / 6</td><td>9 / 5</td></tr>
                        <tr><td><code>corridor01_head_on_timed</code></td><td>1, 1</td><td>fails</td><td>fails</td><td>9 / 5</td></tr>
                        <tr><td><code>maze01_two_timed</code></td><td>1, 1/4</td><td>66 / 33</td><td>231.25 / 132</td><td>rejects the limit 1/4</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The smaller values of db-CBS come from its model: diagonal moves take one step, and swaps within a step are allowed. In the
                        corridor this produces a plan that two real robots could not execute. The table shows how much a result depends on the motion and
                        collision model. It does not show that one method is faster.
                    </p>
                </>}
                ko={<>
                    <ul>
                        <li><strong>MAPF-POST</strong>(Hönig et al., ICAPS 2016)는 이산 계획을 Temporal Plan Graph로, 다시 Simple Temporal
                            Network로 바꾼다. 속도 한계는 다루지만 가속도는 다루지 않는다. CBS와 같은 맵과 계획을 쓰므로 CBS 다음에 읽으면
                            이해하기 쉽다. 제자리에서 회전하는 로봇을 위한 논문의 확장은 구현하지 않았다.</li>
                        <li><strong>db-CBS</strong>(Moldagalieva et al., ICRA 2024)는 CBS의 constraint tree를 유지하고 low-level 탐색을 바꾼다.
                            상태는 셀과 속도로 이루어지고, 속도는 스텝마다 축당 최대 1만큼 변한다. 충돌을 정수 스텝에서만 검사하므로 결과를
                            search 섹션과 그대로 비교할 수는 없다. 논문의 trajectory optimization은 구현하지 않았다.</li>
                    </ul>
                    <table>
                        <thead><tr><th></th><th>MAPF-POST</th><th>db-CBS</th></tr></thead>
                        <tbody>
                        <tr><td>입력</td><td>이산 계획</td><td>instance 자체</td></tr>
                        <tr><td>속도 한계</td><td>임의의 양수</td><td>축마다 양의 정수</td></tr>
                        <tr><td>가속도 한계</td><td>없음</td><td>축마다 1칸/스텝²</td></tr>
                        <tr><td>시간</td><td>연속</td><td>이산 스텝</td></tr>
                        <tr><td>충돌 검사</td><td>셀마다 지나는 순서. 최소 거리를 보장한다</td><td>같은 스텝에 같은 셀에 있는지</td></tr>
                        <tr><td>최적인 것</td><td>주어진 route와 순서에서의 도착 시각</td><td>δ &lt; 1일 때, 이산화 모델에서의 도착 스텝의 합</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Python 구현을 기본 파라미터로 실행한 결과를 도착 시각의 합 / makespan으로 적었다.
                    </p>
                    <table>
                        <thead><tr><th>시나리오</th><th>속도 한계</th><th>CBS (스텝)</th><th>MAPF-POST</th><th>db-CBS</th></tr></thead>
                        <tbody>
                        <tr><td><code>open01_cross_timed</code></td><td>1, 2</td><td>33 / 17</td><td>28.375 / 16</td><td>25 / 16</td></tr>
                        <tr><td><code>open01_swap_timed</code></td><td>1, 1</td><td>30 / 16</td><td>30 / 16</td><td>28 / 14</td></tr>
                        <tr><td><code>tee01_head_on_timed</code></td><td>1, 1</td><td>11 / 6</td><td>10.5 / 6</td><td>9 / 5</td></tr>
                        <tr><td><code>corridor01_head_on_timed</code></td><td>1, 1</td><td>실패</td><td>실패</td><td>9 / 5</td></tr>
                        <tr><td><code>maze01_two_timed</code></td><td>1, 1/4</td><td>66 / 33</td><td>231.25 / 132</td><td>한계 1/4을 거부</td></tr>
                        </tbody>
                    </table>
                    <p>
                        db-CBS의 값이 작은 것은 모델 때문이다. 대각선 이동에 한 스텝이 걸리고, 한 스텝 안에 셀을 맞바꾸는 것도 허용된다. 통로에서는
                        그 결과 실제 로봇 두 대가 실행할 수 없는 계획이 나온다. 이 표는 결과가 운동 모델과 충돌 모델에 얼마나 좌우되는지를
                        보여 줄 뿐, 어느 방법이 더 빠르다는 뜻은 아니다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    B. Donald, P. Xavier, J. Canny, J. Reif,{" "}
                    <a href="https://doi.org/10.1145/174147.174150" target="_blank" rel="noopener noreferrer">
                        <em>Kinodynamic Motion Planning</em>
                    </a>,
                    Journal of the ACM 40(5), 1048–1066, 1993.
                </li>
                <li>
                    W. Hönig, T. K. S. Kumar, L. Cohen, H. Ma, H. Xu, N. Ayanian, S. Koenig,{" "}
                    <a href="https://doi.org/10.1609/icaps.v26i1.13796" target="_blank" rel="noopener noreferrer">
                        <em>Multi-Agent Path Finding with Kinematic Constraints</em>
                    </a>,
                    ICAPS 26, 477–485, 2016.
                </li>
                <li>
                    A. Moldagalieva, J. Ortiz-Haro, M. Toussaint, W. Hönig,{" "}
                    <a href="https://doi.org/10.1109/ICRA57147.2024.10610999" target="_blank" rel="noopener noreferrer">
                        <em>db-CBS: Discontinuity-Bounded Conflict-Based Search for Multi-Robot Kinodynamic Motion Planning</em>
                    </a>,
                    ICRA, 14569–14575, 2024 (arXiv:2309.16445).
                </li>
            </ol>
        </>
    )
}

export default KinodynamicPlanning
