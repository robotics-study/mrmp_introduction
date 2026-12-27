import {T, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";
import SpaceTimeConflict from "../../components/panels/intro/SpaceTimeConflict";
import MultiCorridorPriority from "../../components/panels/intro/MultiCorridorPriority";
import MultiConstraintTree from "../../components/panels/intro/MultiConstraintTree";

// search 섹션 소개 페이지 — 첫 섹션(그래프 위 열거 탐색)과 그 안의 결합 축을 소개한다.
const SearchPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Finding a path for one robot on a known map is a well-understood problem. With hundreds of robots in the
                    same warehouse aisles it becomes much harder, because paths that are each optimal can collide with one
                    another. Multi-agent planning looks for a set of paths that can be executed together without collisions.
                </p>}
                ko={<p>
                    알려진 지도에서 로봇 한 대의 경로를 찾는 문제는 잘 연구되어 있다. 하지만 창고에서 로봇 수백 대가 같은
                    통로를 쓰면 훨씬 어려워진다. 각자에게 최적인 경로라도 서로 충돌할 수 있기 때문이다. Multi-agent
                    planning은 함께 실행해도 충돌하지 않는 경로들을 찾는다.
                </p>}
            />

            <T
                en={<>
                    <p>
                        A 2023 survey by Bui groups multi-robot planners into search-based, sampling-based and learning-based
                        methods. This site starts from the same grouping. This section covers <em>search-based</em> methods,
                        which enumerate discrete states on a graph. The <em>sampling-based</em> section covers methods that draw
                        random samples in configuration space.
                    </p>
                    <p>
                        Within each section the algorithms differ in how strongly they couple the agents, that is, how far they
                        plan the agents together instead of separately. The pages in this section cover decoupled methods, then the coupled
                        method, then CBS.
                    </p>
                </>}
                ko={<>
                    <p>
                        Bui의 2023년 survey는 multi-robot planner를 search 기반, sampling 기반, 학습 기반으로 나눈다. 이 사이트도 그
                        분류에서 출발한다. 이 섹션은 그래프 위의 이산 상태를 열거하는 <em>search 기반</em> 방법을 다룬다.
                        configuration space에서 무작위로 sample을 뽑는 방법은 <em>sampling 기반</em> 섹션에서 다룬다.
                    </p>
                    <p>
                        같은 섹션 안에서도 agent들을 얼마나 결합하는지, 즉 따로 계획하는지 함께 계획하는지가 알고리즘마다 다르다.
                        이 섹션은 decoupled 방법, coupled 방법, CBS의 순서로 다룬다.
                    </p>
                </>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<p>
                    Multi-Agent Path Finding (MAPF) is defined on a shared map
                    with <InlineMath math="k"/> agents, each with its own start and goal. The task is to find one path per agent
                    such that no two agents occupy the same cell at the same time (vertex conflict) and no two agents swap cells
                    across an edge (edge conflict). Solution quality is measured by the <strong>sum of costs</strong> (the sum of
                    all arrival times) or the <strong>makespan</strong> (the time the last agent arrives).
                </p>}
                ko={<p>
                    Multi-Agent Path Finding(MAPF)에서는 공유 지도 하나와 각자 start와 goal을 가진{" "}
                    <InlineMath math="k"/>대의 agent가 주어진다. 두 agent가 같은 시각에 같은 셀을 차지하거나(vertex conflict)
                    edge를 사이에 두고 자리를 맞바꾸는 일(edge conflict)이 없도록 agent마다 경로를 하나씩 찾아야 한다. 해의 품질은{" "}
                    <strong>sum of costs</strong>(모든 agent의 도착 시각의 합) 또는{" "}
                    <strong>makespan</strong>(마지막 agent의 도착 시각)으로 잰다.
                </p>}
            />

            <SpaceTimeConflict/>

            <h2>{t("Why It Is Hard", "왜 어려운가")}</h2>
            <T
                en={<p>
                    The most direct approach searches the <em>joint</em> space, where one state holds the positions of all
                    agents. Its size is about <InlineMath math="|V|^k"/>. A 20×20 grid is a small problem for A* with a single
                    agent, but with ten agents it has about <InlineMath math="10^{26}"/> joint states. Finding an optimal MAPF
                    solution is NP-hard. Practical algorithms avoid searching the whole joint space, and they differ in how much
                    solution quality and completeness they give up for that.
                </p>}
                ko={<p>
                    가장 직접적인 방법은 모든 agent의 위치를 한 상태로 묶은 <em>joint</em> 공간을 탐색하는 것이다. 이 공간의
                    크기는 대략 <InlineMath math="|V|^k"/>다. agent 한 대라면 20×20 격자는 A*에 작은 문제지만, 열 대가 되면 joint
                    상태가 약 <InlineMath math="10^{26}"/>개로 늘어난다. MAPF의 최적해를 구하는 문제는 NP-hard다. 실용적인
                    알고리즘은 joint 공간 전체를 탐색하지 않으며, 그 대신 해의 품질과 completeness를 얼마나 포기하는지가 서로 다르다.
                </p>}
            />

            <T
                en={<p>
                    Consider two robots whose shortest paths run toward each other through a one-wide corridor. They cannot both
                    follow their shortest path, so one has to give way. A simple solution is to fix an <strong>order</strong>. The
                    robot with lower priority treats the other as a moving obstacle and plans around it.
                </p>}
                ko={<p>
                    폭 1 통로에서 두 로봇의 최단 경로가 마주 보고 있다고 하자. 둘 다 최단 경로로 갈 수는 없으므로 한쪽이 비켜야
                    한다. 간단한 해법은 <strong>순서</strong>를 정하는 것이다. 우선순위가 낮은 로봇이 높은 로봇을 움직이는
                    장애물로 보고 피해 가는 경로를 계획한다.
                </p>}
            />
            <MultiCorridorPriority/>

            <h2>{t("Decoupled Methods, Coupled Methods, and CBS", "Decoupled 방법, coupled 방법, CBS")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Decoupled: Prioritized A*.</strong> The agents are ordered, and each one plans with A* in
                            space-time, treating the paths of earlier agents as moving obstacles. This is fast but incomplete. With a
                            bad order a later agent may find no path. <strong>Push and Swap</strong> also handles agents one at a time,
                            but does not reserve their paths. It pushes blocking agents out of the way or swaps places with them. It
                            was published as complete when at least two cells are free, but later work found instances where it fails.{" "}
                            <strong>Push and Rotate</strong> corrects these cases.
                        </li>
                        <li>
                            <strong>Coupled: Joint-space A*.</strong> It searches the joint space directly. The solution is optimal,
                            but the search becomes infeasible beyond a few agents. It serves here as a baseline for the other methods.
                        </li>
                        <li>
                            <strong>CBS.</strong> Like a coupled method it returns optimal solutions, but each of its
                            pathfinding searches is for a single agent, as in a decoupled method. Conflict-Based Search plans each agent separately (low level). When it
                            finds a conflict, it branches on constraints of the form "agent <InlineMath math="i"/> may not be at{" "}
                            <InlineMath math="v"/> at time <InlineMath math="t"/>" (high level). It considers
                            interactions only between agents that conflict. <strong>RHCR</strong> applies a solver such as CBS to a
                            limited time window and replans repeatedly.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>Decoupled (Prioritized A*).</strong> agent에 순서를 매기고, 각자 앞선 agent들의 경로를 움직이는
                            장애물로 보고 space-time A*로 계획한다. 빠르지만 complete하지 않다. 순서가 나쁘면 뒤의 agent가 경로를 찾지 못할
                            수 있다. <strong>Push and Swap</strong>도 agent를 한 대씩 처리하지만 경로를 예약하지 않는다. 길을 막는
                            agent를 밀어내거나 자리를 맞바꾼다. 빈 셀이 둘 이상이면 complete하다고 발표되었지만, 이후 실패하는 instance가
                            발견되었다. <strong>Push and Rotate</strong>는 이런 경우를 보완한다.
                        </li>
                        <li>
                            <strong>Coupled (Joint-space A*).</strong> joint 공간을 직접 탐색한다. 최적해를 구하지만 agent가 몇 대만
                            넘어도 탐색이 불가능해진다. 여기서는 다른 방법과 비교하는 baseline으로 쓴다.
                        </li>
                        <li>
                            <strong>CBS.</strong> coupled 방법처럼 최적해를 구하지만, 경로 탐색은 decoupled 방법처럼 agent 하나씩
                            한다. Conflict-Based Search는 agent를 따로 계획하고(low level), conflict를
                            발견하면 "agent <InlineMath math="i"/>는 시각 <InlineMath math="t"/>에 <InlineMath math="v"/>에 있을 수
                            없다"와 같은 제약으로 분기한다(high level). 실제로 충돌한 agent 사이의 상호작용만
                            고려한다. <strong>RHCR</strong>은 CBS 같은 solver를 제한된 time window에 적용하고 다시 계획하기를 반복한다.
                        </li>
                    </ul>
                </>}
            />

            <T
                en={<p>
                    The high-level search of CBS is a binary tree of constraints. The root plans every agent independently. When
                    two agents collide at some cell and time, the node gets two children. One forbids the first agent from being
                    there at that time, the other forbids the second. Each child replans only the agent that received the new
                    constraint. A node without conflicts is not split any further.
                </p>}
                ko={<p>
                    CBS의 high-level 탐색은 제약의 이진 트리다. root에서는 모든 agent를 따로 계획한다. 두 agent가 어떤 셀과
                    시각에서 충돌하면 노드는 두 자식으로 나뉜다. 한쪽은 첫 번째 agent가, 다른 쪽은 두 번째 agent가 그 시각에 그
                    셀에 있지 못하게 한다. 각 자식은 새 제약이 걸린 agent만 다시 계획한다. 충돌이 없는 노드는 더 나누지 않는다.
                </p>}
            />
            <MultiConstraintTree/>

            <h2>{t("Reading Order", "읽는 순서")}</h2>
            <T
                en={<p>
                    Start with <strong>Prioritized A*</strong>, then read <strong>Push and Swap</strong> and{" "}
                    <strong>Push and Rotate</strong>, which replace fixed reservations with local moves. Next comes{" "}
                    <strong>Joint-Space A*</strong>, the coupled baseline. <strong>CBS</strong> follows, and{" "}
                    <strong>RHCR</strong> extends it to a rolling time window. Every page has a derivation, proofs and an
                    interactive sandbox. The other sections continue from here. Sampling-based planning grows trees and roadmaps in
                    configuration space, decentralized planning decides only the next few steps during execution, and
                    kinodynamic planning adds velocity and acceleration limits.
                </p>}
                ko={<p>
                    먼저 <strong>Prioritized A*</strong>를 읽고, 고정된 예약 대신 국소적인 이동으로 문제를 푸는{" "}
                    <strong>Push and Swap</strong>과 <strong>Push and Rotate</strong>로 넘어간다. 다음은 coupled baseline인{" "}
                    <strong>Joint-Space A*</strong>다. 이어서 <strong>CBS</strong>를 읽고, 이를 이동하는 time window로 확장한{" "}
                    <strong>RHCR</strong>을 읽는다. 각 페이지에는 유도와 증명, 직접 조작할 수 있는 sandbox가 있다. 이후 내용은
                    다른 섹션으로 이어진다. sampling 기반 섹션은 configuration space에서 tree와 roadmap을 만들고, decentralized
                    섹션은 실행 중에 다음 몇 스텝만 정하며, kinodynamic 섹션은 속도와 가속도 한계를 더한다.
                </p>}
            />
        </>
    )
}

export default SearchPlanning
