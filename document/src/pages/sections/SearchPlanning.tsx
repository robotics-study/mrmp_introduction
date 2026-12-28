import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";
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
                        A{" "}
                        <a href="https://arxiv.org/abs/2310.08599" target="_blank" rel="noopener noreferrer">2023 survey by Bui</a>{" "}
                        groups multi-robot planners into search-based, sampling-based and learning-based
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
                        <a href="https://arxiv.org/abs/2310.08599" target="_blank" rel="noopener noreferrer">Bui의 2023년 survey</a>는 multi-robot planner를 search 기반, sampling 기반, 학습 기반으로 나눈다. 이 사이트도 그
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
                en={<>
                    <p>
                        Multi-Agent Path Finding (MAPF) takes an undirected graph <InlineMath math="G=(V,E)"/> and{" "}
                        <InlineMath math="k"/> agents. Agent <InlineMath math="i"/> has a start{" "}
                        <InlineMath math="s_i \in V"/> and a goal <InlineMath math="g_i \in V"/>. Starts are pairwise
                        distinct, and so are goals. Time is discrete. In each time step every agent performs one action, either{" "}
                        <em>move</em> to an adjacent vertex or <em>wait</em> at its current vertex. This site uses
                        4-connected grids, so <InlineMath math="V"/> is the set of free cells and an agent has at most five
                        actions. A path is the sequence of vertices that an agent occupies:
                    </p>
                    <BlockMath math="\pi_i[0] = s_i, \qquad \pi_i[t+1] = \pi_i[t] \;\text{ or }\; \bigl(\pi_i[t],\, \pi_i[t+1]\bigr) \in E, \qquad \pi_i[t] = g_i \;\text{ for all } t \ge T_i"/>
                    <Terms items={[
                        ["\\pi_i[t]", <>new term: vertex occupied by agent <InlineMath math="i"/> at time step <InlineMath math="t"/></>],
                        ["s_i,\\; g_i", <>new term: start and goal vertex of agent <InlineMath math="i"/></>],
                        ["E", <>new term: edge set of the graph. On a grid it joins free cells that share a side</>],
                        ["T_i", <>new term: arrival time, the first step after which agent <InlineMath math="i"/> never leaves its goal again</>],
                    ]}/>
                    <p>
                        The last condition is the <em>stay-at-target</em> assumption: an agent that has arrived keeps occupying
                        its goal and blocks it for the others. A set of paths is a solution if it contains no conflict. Stern et
                        al. (2019) define the following types for a pair of agents <InlineMath math="i \ne j"/>:
                    </p>
                    <table>
                        <thead><tr><th>Conflict</th><th>Condition</th><th>On this site</th></tr></thead>
                        <tbody>
                        <tr><td>vertex</td><td><InlineMath math="\pi_i[t] = \pi_j[t]"/></td><td>forbidden</td></tr>
                        <tr><td>swapping</td><td><InlineMath math="\pi_i[t+1] = \pi_j[t],\; \pi_j[t+1] = \pi_i[t]"/></td><td>forbidden, called <em>edge conflict</em> here</td></tr>
                        <tr><td>following</td><td><InlineMath math="\pi_i[t+1] = \pi_j[t]"/></td><td>allowed</td></tr>
                        <tr><td>cycle</td><td>three or more agents each move to the vertex the next one leaves</td><td>allowed</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The names need care. In Stern et al. an <em>edge conflict</em> means that two agents traverse the same
                        edge in the same direction, which already implies a vertex conflict, and they note that much of the
                        literature uses the name for the swapping conflict. The CBS paper and the pages here follow the second
                        usage. Following is allowed because the leading agent leaves the cell in the same step. Forbidding it
                        would also forbid cycles and swaps, since both consist of followings, and it leads to the pebble motion
                        model in which an agent only enters a vertex that is already empty. Push and Swap and Push and Rotate
                        use that stricter model.
                    </p>
                    <p>Two objectives are standard:</p>
                    <BlockMath math="\text{sum of costs} = \sum_{i} T_i, \qquad \text{makespan} = \max_i T_i"/>
                    <Terms items={[
                        ["T_i", <>arrival time of agent <InlineMath math="i"/>. Waiting before the final arrival counts, waiting at the goal after it does not</>],
                    ]}/>
                    <p>
                        The two can disagree, because a plan may delay one agent to save time for several others. The search-based
                        solvers here minimize the sum of costs. As an example, take a 3×3 open grid, cells written as (row,
                        column). Agent 0 goes from (1,0) to (1,2), and agent 1 from (0,1) to (2,1). Each shortest path has length
                        2 and is unique, and both contain the center (1,1) at step 1. The two paths therefore have a vertex
                        conflict, and the lower bound <InlineMath math="2 + 2 = 4"/> cannot be reached. If one agent waits one step
                        at its start, it enters the center at step 2 while the other agent leaves it. That is a following, so it is
                        allowed. The sum of costs is <InlineMath math="2 + 3 = 5"/>, which is optimal, and the makespan is 3.
                    </p>
                </>}
                ko={<>
                    <p>
                        Multi-Agent Path Finding(MAPF)은 무방향 그래프 <InlineMath math="G=(V,E)"/>와 agent{" "}
                        <InlineMath math="k"/>대를 입력으로 받는다. agent <InlineMath math="i"/>는 start{" "}
                        <InlineMath math="s_i \in V"/>와 goal <InlineMath math="g_i \in V"/>를 가지며, start끼리도 goal끼리도 서로
                        다르다. 시간은 이산적이다. 매 time step에 모든 agent가 행동을 하나씩 한다. 인접한 vertex로 가는{" "}
                        <em>move</em>이거나 제자리에 머무는 <em>wait</em>이다. 이 사이트는 4-connected 격자를 쓰므로{" "}
                        <InlineMath math="V"/>는 free 셀의 집합이고 agent 하나의 행동은 많아야 다섯 가지다. 경로는 agent가 차지하는
                        vertex의 수열이다.
                    </p>
                    <BlockMath math="\pi_i[0] = s_i, \qquad \pi_i[t+1] = \pi_i[t] \;\text{ or }\; \bigl(\pi_i[t],\, \pi_i[t+1]\bigr) \in E, \qquad \pi_i[t] = g_i \;\text{ for all } t \ge T_i"/>
                    <Terms items={[
                        ["\\pi_i[t]", <>새로 추가된 항. time step <InlineMath math="t"/>에 agent <InlineMath math="i"/>가 있는 vertex</>],
                        ["s_i,\\; g_i", <>새로 추가된 항. agent <InlineMath math="i"/>의 start와 goal vertex</>],
                        ["E", <>새로 추가된 항. 그래프의 edge 집합. 격자에서는 변을 공유하는 free 셀끼리 잇는다</>],
                        ["T_i", <>새로 추가된 항. 도착 시각. 이 스텝부터 agent <InlineMath math="i"/>는 goal을 다시 떠나지 않는다</>],
                    ]}/>
                    <p>
                        마지막 조건은 <em>stay-at-target</em> 가정이다. 도착한 agent는 goal을 계속 차지하므로 다른 agent가 그 셀을
                        지나갈 수 없다. conflict가 하나도 없는 경로 집합이 해다. Stern et al.(2019)은 두 agent{" "}
                        <InlineMath math="i \ne j"/> 사이의 conflict를 다음과 같이 나눈다.
                    </p>
                    <table>
                        <thead><tr><th>Conflict</th><th>조건</th><th>이 사이트</th></tr></thead>
                        <tbody>
                        <tr><td>vertex</td><td><InlineMath math="\pi_i[t] = \pi_j[t]"/></td><td>금지</td></tr>
                        <tr><td>swapping</td><td><InlineMath math="\pi_i[t+1] = \pi_j[t],\; \pi_j[t+1] = \pi_i[t]"/></td><td>금지. 여기서는 <em>edge conflict</em>라고 부른다</td></tr>
                        <tr><td>following</td><td><InlineMath math="\pi_i[t+1] = \pi_j[t]"/></td><td>허용</td></tr>
                        <tr><td>cycle</td><td>셋 이상의 agent가 각자 다음 agent가 떠나는 vertex로 이동</td><td>허용</td></tr>
                        </tbody>
                    </table>
                    <p>
                        이름은 주의해서 읽어야 한다. Stern et al.에서 <em>edge conflict</em>는 두 agent가 같은 edge를 같은 방향으로
                        지나는 경우이고, 이때는 vertex conflict도 함께 일어난다. 이들은 많은 문헌이 swapping conflict를 edge
                        conflict라고 부른다는 점도 밝힌다. CBS 논문과 이 사이트는 두 번째 용법을 따른다. following을 허용하는 이유는
                        앞선 agent가 같은 스텝에 셀을 비우기 때문이다. cycle과 swap은 모두 following으로 이루어지므로 following을
                        금지하면 둘 다 금지된다. 이렇게 하면 이미 비어 있는 vertex로만 들어갈 수 있는 pebble motion 모델이 된다. Push
                        and Swap과 Push and Rotate는 이 더 엄격한 모델을 쓴다.
                    </p>
                    <p>목적함수로는 다음 두 가지를 주로 쓴다.</p>
                    <BlockMath math="\text{sum of costs} = \sum_{i} T_i, \qquad \text{makespan} = \max_i T_i"/>
                    <Terms items={[
                        ["T_i", <>agent <InlineMath math="i"/>의 도착 시각. 마지막으로 도착하기 전의 대기는 비용에 들어가고, 도착한 뒤 goal에서 머무는 시간은 들어가지 않는다</>],
                    ]}/>
                    <p>
                        한 agent를 늦추고 여러 agent의 시간을 줄이는 계획이 있을 수 있으므로 두 목적함수의 최적해는 다를 수 있다. 이
                        섹션의 search 기반 solver는 sum of costs를 최소화한다. 3×3 빈 격자를 예로 들자. 셀은 (행, 열)로 쓴다. agent
                        0은 (1,0)에서 (1,2)로, agent 1은 (0,1)에서 (2,1)로 간다. 두 최단 경로는 길이가 2이고 각각 하나뿐이며, 둘 다
                        스텝 1에 가운데 (1,1)에 있다. 따라서 vertex conflict가 생기고 하한 <InlineMath math="2 + 2 = 4"/>는 달성할 수
                        없다. 한 agent가 start에서 한 스텝 기다리면 스텝 2에 가운데로 들어가고, 그 스텝에 다른 agent는 가운데를
                        떠난다. 이는 following이므로 허용된다. 이때 sum of costs는 <InlineMath math="2 + 3 = 5"/>로 최적이고 makespan은
                        3이다.
                    </p>
                </>}
            />

            <SpaceTimeConflict/>

            <h2>{t("Why It Is Hard", "왜 어려운가")}</h2>
            <T
                en={<>
                    <p>
                        The most direct approach searches the <em>joint</em> space, where one state holds the positions of all
                        agents. Two agents cannot share a vertex, so the first agent has <InlineMath math="|V|"/> choices, the second{" "}
                        <InlineMath math="|V|-1"/>, and so on. Each agent then has up to five actions per step:
                    </p>
                    <BlockMath math="N_{\text{state}} = |V|\,(|V|-1)\cdots(|V|-k+1) \le |V|^k, \qquad b \le 5^k"/>
                    <Terms items={[
                        ["N_{\\text{state}}", <>new term: number of joint states, that is, of placements of <InlineMath math="k"/> labeled agents on distinct vertices</>],
                        ["|V|", <>number of vertices (free cells)</>],
                        ["k", <>number of agents</>],
                        ["b", <>new term: branching factor of the joint search, at most five actions per agent</>],
                    ]}/>
                    <table>
                        <thead><tr><th><InlineMath math="k"/></th><th><InlineMath math="N_{\text{state}}"/>, open 20×20 grid</th><th><InlineMath math="5^k"/></th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>400</td><td>5</td></tr>
                        <tr><td>2</td><td>159,600</td><td>25</td></tr>
                        <tr><td>3</td><td>63,520,800</td><td>125</td></tr>
                        <tr><td>10</td><td>9.4 × 10²⁵</td><td>9,765,625</td></tr>
                        </tbody>
                    </table>
                    <p>
                        For one agent this is a small A* problem. For ten agents neither the states nor even the successors of a
                        single state can be enumerated in practice.
                    </p>
                    <p>
                        The size of one particular search space does not prove that the problem is hard, but complexity results do.
                        Yu and LaValle (2013) show by reduction from 3-satisfiability that it is NP-hard to minimize the makespan,
                        the total arrival time (sum of costs) or the total distance. Finding <em>some</em> solution is easier. For
                        the pebble motion model, Kornhauser, Miller and Spirakis (1984) give a polynomial-time decision procedure,
                        and <InlineMath math="O(|V|^3)"/> moves are enough whenever a solution exists. A pebble motion plan is also
                        a MAPF plan in which one agent moves per step, so the feasibility part carries over. The difficulty lies in
                        optimality. This explains the two groups of methods in this section: solvers that pay an exponential worst
                        case for an optimal solution, and solvers that run in polynomial time and give up optimality.
                    </p>
                </>}
                ko={<>
                    <p>
                        가장 직접적인 방법은 모든 agent의 위치를 한 상태로 묶은 <em>joint</em> 공간을 탐색하는 것이다. 두 agent가 같은
                        vertex에 있을 수 없으므로 첫 agent의 선택은 <InlineMath math="|V|"/>가지, 둘째는{" "}
                        <InlineMath math="|V|-1"/>가지로 하나씩 줄어든다. 각 agent는 스텝마다 최대 다섯 가지 행동을 할 수 있다.
                    </p>
                    <BlockMath math="N_{\text{state}} = |V|\,(|V|-1)\cdots(|V|-k+1) \le |V|^k, \qquad b \le 5^k"/>
                    <Terms items={[
                        ["N_{\\text{state}}", <>새로 추가된 항. joint 상태의 수. 서로 구별되는 agent <InlineMath math="k"/>대를 서로 다른 vertex에 놓는 경우의 수다</>],
                        ["|V|", <>vertex(free 셀)의 수</>],
                        ["k", <>agent 수</>],
                        ["b", <>새로 추가된 항. joint 탐색의 branching factor. agent당 행동이 최대 다섯 가지다</>],
                    ]}/>
                    <table>
                        <thead><tr><th><InlineMath math="k"/></th><th>빈 20×20 격자의 <InlineMath math="N_{\text{state}}"/></th><th><InlineMath math="5^k"/></th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>400</td><td>5</td></tr>
                        <tr><td>2</td><td>159,600</td><td>25</td></tr>
                        <tr><td>3</td><td>63,520,800</td><td>125</td></tr>
                        <tr><td>10</td><td>9.4 × 10²⁵</td><td>9,765,625</td></tr>
                        </tbody>
                    </table>
                    <p>
                        agent가 한 대면 A*로 금방 푸는 크기다. 열 대가 되면 상태 전체는 물론이고 상태 하나의 successor조차 모두 열거하기
                        어렵다.
                    </p>
                    <p>
                        특정한 탐색 공간이 크다는 사실만으로 문제 자체가 어렵다고 할 수는 없다. 그 근거는 계산 복잡도 결과에 있다. Yu와
                        LaValle(2013)은 3-satisfiability에서 환원하여 makespan, 도착 시각의 합(sum of costs), 총 이동 거리 중 어느 것을
                        최소화하더라도 NP-hard임을 보였다. 아무 해나 하나 찾는 일은 더 쉽다. pebble motion 모델에 대해 Kornhauser,
                        Miller, Spirakis(1984)는 풀 수 있는지를 다항 시간에 판정하는 절차를 제시했고, 해가 있으면{" "}
                        <InlineMath math="O(|V|^3)"/>번의 이동으로 충분하다. pebble motion 계획은 스텝마다 agent 하나만 움직이는 MAPF
                        계획이기도 하므로, 거기서 풀리는 instance는 MAPF에서도 풀린다. 어려운 것은 최적성이다. 이 섹션의 방법이 두
                        부류로 나뉘는 이유도 여기에 있다. 한쪽은 최악의 경우 지수 시간을 감수하고 최적해를 구하며, 다른 쪽은 최적성을
                        포기하고 다항 시간에 푼다.
                    </p>
                </>}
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

            <h2>{t("Comparison on Small Instances", "작은 instance에서의 비교")}</h2>
            <T
                en={<>
                    <p>
                        Three two-agent instances show how the methods differ. The first two use a four-cell graph: a corridor
                        L–C–R of three cells and one cell B below C. In <strong>A</strong> the agents at L and R exchange places. In{" "}
                        <strong>B</strong> agent 0 starts at its goal C, and agent 1 has to travel from L to R through it. Instance{" "}
                        <strong>C</strong> is the exchange of (0,0) and (0,2) on an open 2×3 grid. The entries are{" "}
                        <InlineMath math="\sum_i T_i"/> / <InlineMath math="\max_i T_i"/>, measured by running this repository's Python
                        planners with their default parameters.
                    </p>
                    <table>
                        <thead><tr><th>Planner</th><th>A</th><th>B</th><th>C</th><th>Guarantee</th></tr></thead>
                        <tbody>
                        <tr><td>Prioritized A*</td><td>fails</td><td>fails</td><td>6 / 4</td><td>incomplete, not optimal</td></tr>
                        <tr><td>Push and Swap</td><td>fails</td><td>fails</td><td>27 / 14</td><td>incomplete (this repository swaps only in a 2×2 block)</td></tr>
                        <tr><td>Push and Rotate</td><td>14 / 8</td><td>15 / 8</td><td>31 / 16</td><td>complete with at least two empty vertices, not optimal</td></tr>
                        <tr><td>Joint-space A*</td><td>7 / 4</td><td>fails</td><td>6 / 4</td><td>optimal and complete if agents never leave their goals</td></tr>
                        <tr><td>CBS</td><td>7 / 4</td><td>4 / 2</td><td>6 / 4</td><td>optimal; finds a solution if one exists</td></tr>
                        <tr><td>RHCR (<InlineMath math="w=2,\, h=1"/>)</td><td>7 / 4</td><td>4 / 2</td><td>6 / 4</td><td>neither complete nor optimal</td></tr>
                        </tbody>
                    </table>
                    <p>
                        A fails under every priority order, because the agent planned first drives straight at the other one.
                        B requires an agent to step off its goal. The joint-space A* of this repository fixes an agent at its first
                        arrival, so it reports failure there, while the low-level search of CBS allows leaving. The two
                        push-based planners move one agent at a time, which makes their plans several times longer. The rest of the
                        section explains each of these entries.
                    </p>
                </>}
                ko={<>
                    <p>
                        agent가 두 대인 instance 셋으로 방법들의 차이를 비교한다. 처음 둘은 셀이 네 개인 그래프를 쓴다. 세 셀짜리 통로
                        L–C–R이 있고 C 아래에 셀 B가 하나 붙어 있다. <strong>A</strong>에서는 L과 R의 두 agent가 자리를 바꾼다.{" "}
                        <strong>B</strong>에서는 agent 0이 처음부터 goal C에 있고, agent 1은 그 셀을 지나 L에서 R로 가야 한다.{" "}
                        <strong>C</strong>는 빈 2×3 격자에서 (0,0)과 (0,2)의 agent가 자리를 바꾸는 문제다. 표의 값은{" "}
                        <InlineMath math="\sum_i T_i"/> / <InlineMath math="\max_i T_i"/>이며, 이 저장소의 Python planner를 기본
                        파라미터로 실행해 얻었다.
                    </p>
                    <table>
                        <thead><tr><th>Planner</th><th>A</th><th>B</th><th>C</th><th>보장</th></tr></thead>
                        <tbody>
                        <tr><td>Prioritized A*</td><td>실패</td><td>실패</td><td>6 / 4</td><td>complete하지 않고 최적도 아님</td></tr>
                        <tr><td>Push and Swap</td><td>실패</td><td>실패</td><td>27 / 14</td><td>complete하지 않음(이 저장소는 2×2 block에서만 swap)</td></tr>
                        <tr><td>Push and Rotate</td><td>14 / 8</td><td>15 / 8</td><td>31 / 16</td><td>빈 vertex가 둘 이상이면 complete, 최적은 아님</td></tr>
                        <tr><td>Joint-space A*</td><td>7 / 4</td><td>실패</td><td>6 / 4</td><td>agent가 goal을 떠나지 않는 모델에서 최적이고 complete</td></tr>
                        <tr><td>CBS</td><td>7 / 4</td><td>4 / 2</td><td>6 / 4</td><td>최적. 해가 있으면 찾음</td></tr>
                        <tr><td>RHCR (<InlineMath math="w=2,\, h=1"/>)</td><td>7 / 4</td><td>4 / 2</td><td>6 / 4</td><td>complete하지 않고 최적도 아님</td></tr>
                        </tbody>
                    </table>
                    <p>
                        A는 어떤 우선순위 순서로도 풀리지 않는다. 먼저 계획한 agent가 상대가 있는 쪽으로 곧장 가기 때문이다. B를 풀려면
                        agent 하나가 goal에서 비켜야 한다. 이 저장소의 joint-space A*는 agent를 첫 도착 시점에 고정하므로 실패를
                        보고하고, CBS의 low-level 탐색은 goal을 떠나는 것을 허용하므로 푼다. push 계열의 두 planner는 한 번에 agent
                        하나만 움직이므로 계획이 몇 배 길어진다. 각 결과의 이유는 이어지는 페이지에서 설명한다.
                    </p>
                </>}
            />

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

            <h2>References</h2>
            <ol>
                <li>
                    R. Stern et al.,{" "}
                    <a href="https://doi.org/10.1609/socs.v10i1.18510" target="_blank" rel="noopener noreferrer">
                        <em>Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks</em>
                    </a>,
                    SoCS, 2019.
                </li>
                <li>
                    J. Yu, S. M. LaValle,{" "}
                    <a href="https://doi.org/10.1609/aaai.v27i1.8541" target="_blank" rel="noopener noreferrer">
                        <em>Structure and Intractability of Optimal Multi-Robot Path Planning on Graphs</em>
                    </a>,
                    AAAI, 2013.
                </li>
                <li>
                    D. Kornhauser, G. Miller, P. Spirakis,{" "}
                    <a href="https://doi.org/10.1109/SFCS.1984.715921" target="_blank" rel="noopener noreferrer">
                        <em>Coordinating Pebble Motion on Graphs, the Diameter of Permutation Groups, and Applications</em>
                    </a>,
                    FOCS, 1984.
                </li>
                <li>
                    H.-D. Bui,{" "}
                    <a href="https://arxiv.org/abs/2310.08599" target="_blank" rel="noopener noreferrer">
                        <em>A Survey of Multi-Robot Motion Planning</em>
                    </a>,
                    arXiv:2310.08599, 2023.
                </li>
            </ol>
        </>
    )
}

export default SearchPlanning
