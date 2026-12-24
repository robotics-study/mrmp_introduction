import {T, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";

// kinodynamic 갈래 소개 페이지. 이산 계획을 속도 한계에 맞는 스케줄로 바꾸는 MAPF-POST와
// 속도를 상태에 넣어 탐색하는 db-CBS를 소개한다.
const KinodynamicPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Search-based planners produce paths indexed by discrete steps, assuming that every robot moves one cell per step.
                    Real robots have different velocity limits and need time to accelerate. This branch takes those limits into
                    account in two ways. MAPF-POST takes a finished discrete plan as <em>input</em> and computes when each robot
                    should enter and leave each location. db-CBS includes velocity in the search state and plans the motion directly.
                    Most of this page explains the first approach, and the last section compares the two.
                </p>}
                ko={<p>
                    search 기반 planner는 모든 로봇이 한 스텝에 한 칸씩 움직인다고 가정하고, 이산 스텝으로 표시한 경로를 만든다. 실제
                    로봇은 속도 한계가 저마다 다르고 가속하는 데도 시간이 걸린다. 이 갈래는 이런 한계를 두 가지 방법으로 다룬다.
                    MAPF-POST는 완성된 이산 계획을 <em>입력</em>으로 받아 각 로봇이 위치마다 언제 들어가고 떠날지 계산한다. db-CBS는
                    속도를 탐색 상태에 넣어 운동을 직접 계획한다. 이 페이지는 주로 첫 번째 방법을 설명하고, 마지막 절에서 둘을
                    비교한다.
                </p>}
            />

            <h2>{t("The Problem, With a Clock", "시간이 들어간 문제")}</h2>
            <T
                en={<>
                    <p>
                        The setting is still a graph <InlineMath math="G = (V, E)"/> with <InlineMath math="k"/> point agents and fixed
                        goals. Agent <InlineMath math="i"/> now has a velocity limit <InlineMath math="v_i"/>, and a solution gives each
                        agent a route with arrival times. The agent stays on cell <InlineMath math="c_j"/> until{" "}
                        <InlineMath math="D_j = t(c_{j+1}) - 1/v_i"/> and then moves at <InlineMath math="v_i"/>. Since agents are between
                        cells most of the time, checking that no two of them share a cell at the same step is not enough. MAPF-POST
                        instead places a protected neighborhood around each location and makes sure that one agent has left it before the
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
                        그래프 <InlineMath math="G = (V, E)"/> 위에 점 agent <InlineMath math="k"/>대와 고정된 goal이 있는 설정은 그대로다.
                        여기에 agent <InlineMath math="i"/>마다 속도 한계 <InlineMath math="v_i"/>가 생기고, 해는 agent별 route와 도착
                        시각이 된다. agent는 셀 <InlineMath math="c_j"/>에 <InlineMath math="D_j = t(c_{j+1}) - 1/v_i"/>까지 머문 뒤{" "}
                        <InlineMath math="v_i"/>로 이동한다. agent가 셀과 셀 사이에 있는 시간이 길어지므로, 같은 스텝에 같은 셀을 쓰지
                        않는지만 확인해서는 부족하다. MAPF-POST는 위치마다 보호 영역을 두고, 한 agent가 그 영역을 떠난 뒤에 다음 agent가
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

            <h2>{t("What the Search Branch Hands Over", "search 갈래가 넘겨주는 것")}</h2>
            <T
                en={<p>
                    The implementation of MAPF-POST calls the CBS of the search branch and uses its plan. The guarantees and limits of CBS
                    come with it: the plan is optimal on the grid, but CBS may exhaust its budget, as it does in the width-1 corridor, and
                    then there is nothing to schedule. The scenarios use the same maps as the search pages with a velocity limit added to
                    each agent. Shared cells play a different role here. In the search branch two agents may use the same cell at different
                    steps without any further condition. In the schedule each such pair becomes an ordering constraint, and how early the
                    second agent may arrive depends on both velocities.
                </p>}
                ko={<p>
                    MAPF-POST 구현은 search 갈래의 CBS를 호출해 그 계획을 쓴다. CBS의 보장과 한계도 함께 따라온다. 계획은 격자에서
                    최적이지만, 폭 1 통로처럼 CBS가 예산을 다 쓰면 스케줄을 만들 계획이 없다. 시나리오는 search 페이지와 같은 맵에 agent별
                    속도 한계를 더한 것이다. 공유 셀의 의미는 달라진다. search 갈래에서는 두 agent가 같은 셀을 다른 스텝에 쓰면 더 따질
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
                            search branch. The paper's trajectory optimization is not implemented.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>MAPF-POST</strong>(Hönig et al., ICAPS 2016)는 이산 계획을 Temporal Plan Graph로, 다시 Simple Temporal
                            Network로 바꾼다. 속도 한계는 다루지만 가속도는 다루지 않는다. CBS와 같은 맵과 계획을 쓰므로 CBS 다음에 읽으면
                            이해하기 쉽다. 제자리에서 회전하는 로봇을 위한 논문의 확장은 구현하지 않았다.</li>
                        <li><strong>db-CBS</strong>(Moldagalieva et al., ICRA 2024)는 CBS의 constraint tree를 유지하고 low-level 탐색을 바꾼다.
                            상태는 셀과 속도로 이루어지고, 속도는 스텝마다 축당 최대 1만큼 변한다. 충돌을 정수 스텝에서만 검사하므로 결과를
                            search 갈래와 그대로 비교할 수는 없다. 논문의 궤적 최적화는 구현하지 않았다.</li>
                    </ul>
                </>}
            />
        </>
    )
}

export default KinodynamicPlanning
