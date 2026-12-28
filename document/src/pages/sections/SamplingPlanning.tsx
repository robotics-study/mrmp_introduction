import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";

// sampling 섹션 소개 페이지. 연속 configuration space에서 sample로 계획하는 방법들과
// 결합 정도에 따른 분류를 소개한다.
const SamplingPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The search section assumes a discrete state space of cells and time steps, so its algorithms can enumerate
                    states. In this section robots have a shape, for example disks of radius <InlineMath math="r"/>, and move in
                    a continuous workspace where positions are real numbers. The task is the same: <InlineMath math="k"/> robots
                    need collision-free paths from their starts to their goals. But the states can no longer be listed, so the
                    search has to work differently.
                </p>}
                ko={<p>
                    search 섹션은 상태 공간이 셀과 시간 스텝으로 이루어진 이산 공간이라고 가정하므로 상태를 열거할 수 있다. 이
                    섹션의 로봇은 반지름이 <InlineMath math="r"/>인 disc처럼 형상이 있고, 연속적인 workspace를 움직이며 위치가
                    실수다. 풀 문제는 같다. <InlineMath math="k"/>대의 로봇이 각자의 시작에서 목표까지 서로 충돌하지 않고 가야
                    한다. 하지만 상태를 하나씩 열거할 수 없으므로 탐색 방법이 달라져야 한다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<>
                <p>
                    The problem is Multi-Robot Motion Planning in continuous configuration spaces. The workspace{" "}
                    <InlineMath math="\mathcal{W} \subseteq \mathbb{R}^2"/> and its obstacles, inflated by the robot's radius,
                    define a configuration space <InlineMath math="\mathcal{C}_i"/> for each robot. The state of a robot is a
                    point <InlineMath math="x_i \in \mathcal{C}_i"/>, and the joint state lies in the product{" "}
                    <InlineMath math="\mathcal{C}_1 \times \cdots \times \mathcal{C}_k"/>. The goal is one collision-free path
                    per robot from start to goal. Discretizing both space and time turns this into the MAPF problem of the
                    search section. In continuous space a collision means that two robot shapes overlap, and it can happen
                    anywhere along a path, not only at cells.
                </p>
                <p>
                    For disk robots in the plane the set of valid joint states is
                </p>
                    <BlockMath math="\mathcal{C}_{\mathrm{free}} = \bigl\{(x_1, \dots, x_k) : x_i \in \mathcal{F}_i \;\; \forall i, \quad \lVert x_i - x_j \rVert \ge r_i + r_j \;\; \forall i \ne j\bigr\}, \qquad \dim \mathcal{C}_{\mathrm{free}} = 2k"/>
                    <Terms items={[
                        ["x_i", <>new term: position of the center of robot <InlineMath math="i"/></>],
                        ["\\mathcal{F}_i", <>new term: free positions of robot <InlineMath math="i"/> alone, that is, all points at distance at least <InlineMath math="r_i"/> from every obstacle. Part of <InlineMath math="\mathcal{C}_i"/></>],
                        ["r_i", <>new term: radius of robot <InlineMath math="i"/></>],
                        ["k", <>number of robots</>],
                    ]}/>
                    <p>
                        The first condition concerns each robot separately. The second couples them: each pair removes a cylinder{" "}
                        <InlineMath math="\lVert x_i - x_j \rVert < r_i + r_j"/> from the joint space. A solution consists of
                        paths on a common time parameter:
                    </p>
                    <BlockMath math="\sigma_i : [0,1] \to \mathcal{F}_i, \quad \sigma_i(0) = s_i, \;\; \sigma_i(1) = g_i, \qquad (\sigma_1(\tau), \dots, \sigma_k(\tau)) \in \mathcal{C}_{\mathrm{free}} \;\; \forall \tau \in [0,1]"/>
                    <Terms items={[
                        ["\\sigma_i", <>new term: path of robot <InlineMath math="i"/></>],
                        ["s_i,\\ g_i", <>new term: start and goal position of robot <InlineMath math="i"/></>],
                        ["\\tau", <>new term: common parameter. All robots are at <InlineMath math="\sigma_i(\tau)"/> at the same moment</>],
                    ]}/>
                    <p>
                        The common parameter is essential. Two paths may cross in the workspace if the robots pass the crossing at different
                        values of <InlineMath math="\tau"/>. The usual cost is the sum of the path lengths. The <em>clearance</em>{" "}
                        of a solution is the largest <InlineMath math="\delta"/> for which every joint state within distance{" "}
                        <InlineMath math="\delta"/> of it is also in <InlineMath math="\mathcal{C}_{\mathrm{free}}"/>. Sampled paths only approximate a
                        given path, so the convergence results of this section need a solution with positive clearance. A robot that must pass a gap of exactly
                        its own width has clearance 0 and is found with probability 0.
                    </p>
                    <p>
                        The problem is hard in general. For rectangles that translate in a rectangular box, deciding whether a given
                        arrangement can be reached is PSPACE-hard (Hopcroft, Schwartz & Sharir, 1984).
                    </p>
                </>}
                ko={<>
                <p>
                    연속적인 configuration space에서의 Multi-Robot Motion Planning 문제다. workspace{" "}
                    <InlineMath math="\mathcal{W} \subseteq \mathbb{R}^2"/>와 로봇 반지름만큼 부풀린 장애물이 로봇마다
                    configuration space <InlineMath math="\mathcal{C}_i"/>를 정한다. 로봇의 상태는 점{" "}
                    <InlineMath math="x_i \in \mathcal{C}_i"/>이고, joint 상태는 product space{" "}
                    <InlineMath math="\mathcal{C}_1 \times \cdots \times \mathcal{C}_k"/>에 있다. 로봇마다 시작에서 목표까지 충돌
                    없는 경로를 하나씩 찾는 것이 목표다. 공간과 시간을 모두 이산화하면 search 섹션의 MAPF 문제가 된다. 연속
                    공간에서 충돌은 두 로봇의 형상이 겹치는 것이고, 셀이 아니라 경로 위 어디에서든 일어날 수 있다.
                </p>
                <p>
                    평면 위의 disc 로봇이라면 유효한 joint 상태의 집합은 다음과 같다.
                </p>
                    <BlockMath math="\mathcal{C}_{\mathrm{free}} = \bigl\{(x_1, \dots, x_k) : x_i \in \mathcal{F}_i \;\; \forall i, \quad \lVert x_i - x_j \rVert \ge r_i + r_j \;\; \forall i \ne j\bigr\}, \qquad \dim \mathcal{C}_{\mathrm{free}} = 2k"/>
                    <Terms items={[
                        ["x_i", <>새로 추가된 항. 로봇 <InlineMath math="i"/>의 중심 위치</>],
                        ["\\mathcal{F}_i", <>새로 추가된 항. 로봇 <InlineMath math="i"/>만 고려한 free 위치. 모든 장애물에서 <InlineMath math="r_i"/> 이상 떨어진 점의 집합이고 <InlineMath math="\mathcal{C}_i"/>의 일부다</>],
                        ["r_i", <>새로 추가된 항. 로봇 <InlineMath math="i"/>의 반지름</>],
                        ["k", <>로봇의 수</>],
                    ]}/>
                    <p>
                        첫 조건은 로봇마다 따로 성립하면 된다. 로봇들을 결합하는 것은 둘째 조건이다. 두 로봇의 쌍마다 joint 공간에서 원기둥{" "}
                        <InlineMath math="\lVert x_i - x_j \rVert < r_i + r_j"/>가 빠진다. 해는 공통의 시간 parameter 위에 놓인 경로들이다.
                    </p>
                    <BlockMath math="\sigma_i : [0,1] \to \mathcal{F}_i, \quad \sigma_i(0) = s_i, \;\; \sigma_i(1) = g_i, \qquad (\sigma_1(\tau), \dots, \sigma_k(\tau)) \in \mathcal{C}_{\mathrm{free}} \;\; \forall \tau \in [0,1]"/>
                    <Terms items={[
                        ["\\sigma_i", <>새로 추가된 항. 로봇 <InlineMath math="i"/>의 경로</>],
                        ["s_i,\\ g_i", <>새로 추가된 항. 로봇 <InlineMath math="i"/>의 시작 위치와 목표 위치</>],
                        ["\\tau", <>새로 추가된 항. 공통 parameter. 모든 로봇이 같은 순간에 <InlineMath math="\sigma_i(\tau)"/>에 있다</>],
                    ]}/>
                    <p>
                        parameter가 공통이라는 점이 핵심이다. 교차점을 지나는 <InlineMath math="\tau"/>가 서로 다르면 두 경로는 workspace에서
                        교차해도 된다. 비용으로는 보통 경로 길이의 합을 쓴다. 해의 <em>clearance</em>는 해에서 거리{" "}
                        <InlineMath math="\delta"/> 이내인 joint 상태가 모두 <InlineMath math="\mathcal{C}_{\mathrm{free}}"/>에 속하는 가장 큰{" "}
                        <InlineMath math="\delta"/>다. sample로 만든 경로는 주어진 경로를 근사할 뿐이므로, 이 섹션의 수렴 결과에는 clearance가
                        양수인 해가 필요하다. 자기 폭과 정확히 같은 틈을 지나야 하는 해는 clearance가 0이고, 이를 찾을 확률은 0이다.
                    </p>
                    <p>
                        이 문제는 일반적으로 어렵다. 직사각형 상자 안에서 평행이동하는 직사각형들이 주어진 배치에 도달할 수 있는지 판정하는
                        문제는 PSPACE-hard다(Hopcroft, Schwartz & Sharir, 1984).
                    </p>
                </>}
            />

            <h2>{t("Why Sample", "왜 sampling인가")}</h2>
            <T
                en={<>
                <p>
                    A grid over a continuous space depends on its resolution. If it is fine, the number of states becomes too
                    large to enumerate. If it is coarse, narrow passages disappear. Each additional planar robot also adds two
                    dimensions to the joint state. Sampling avoids the enumeration. It draws random points in the space and
                    connects those joined by a collision-free segment, as RRT and PRM do for a single robot (covered in the sister
                    repository). The algorithms here extend this to several robots. Some grow one tree over the joint state.
                    Others compute a policy or a roadmap for each robot first and use it to guide the joint search. The
                    guarantees are weaker than those of exhaustive search: completeness is <em>probabilistic</em> and optimality
                    is <em>asymptotic</em>, and not every algorithm has both.
                </p>
                <p>
                    A map of 10 m × 10 m with cells of 0.5 m has 400 positions per robot. The joint grid has up to{" "}
                    <InlineMath math="400^k"/> states: 160,000 for two robots, <InlineMath math="2.6 \times 10^{10}"/> for four and{" "}
                    <InlineMath math="6.6 \times 10^{20}"/> for eight. Halving the cell size multiplies the count by{" "}
                    <InlineMath math="4^k"/>, that is by 256 for four robots.
                </p>
                <p>
                    Sampling does not remove the dependence on dimension. If each robot must be sampled in a region that contains a fraction{" "}
                    <InlineMath math="p"/> of its space, a uniform joint sample does this for all robots at once with probability{" "}
                    <InlineMath math="p^k"/>. For <InlineMath math="p = 0.05"/> one sample in 20 is enough for one robot, and one in
                    160,000 for four. This is why three of the four algorithms do not rely on joint samples alone. They first solve
                    or approximate the problem of each robot and restrict the joint search with the result.
                </p>
                </>}
                ko={<>
                <p>
                    연속 공간을 격자로 나누면 결과가 해상도에 좌우된다. 촘촘하면 상태가 너무 많아 열거할 수 없고, 성기면 좁은
                    통로가 사라진다. 평면 로봇이 한 대 늘 때마다 joint 상태의 차원도 2씩 커진다. sampling은 상태를 열거하지
                    않는다. 단일 로봇의 RRT, PRM처럼 공간에서 점을 무작위로 뽑고 충돌 없는 선분으로 이어지는 점끼리 연결한다(자매 저장소에서
                    다룬다). 이 섹션의 알고리즘은 이를 여러 로봇으로 확장한다. joint 상태 위에 트리 하나를 키우는 방법이 있고,
                    로봇마다 policy나 roadmap을 먼저 구해 joint 탐색을 이끄는 방법이 있다. 보장은 전수 탐색보다 약하다. completeness는{" "}
                    <em>probabilistic</em>이고 최적성은 <em>asymptotic</em>이며, 모든 알고리즘이 둘 다 갖춘 것은 아니다.
                </p>
                <p>
                    10 m × 10 m 맵을 0.5 m 셀로 나누면 로봇 하나의 위치가 400개다. joint 격자의 상태는 최대 <InlineMath math="400^k"/>개로,
                    두 대면 160,000개, 네 대면 <InlineMath math="2.6 \times 10^{10}"/>개, 여덟 대면{" "}
                    <InlineMath math="6.6 \times 10^{20}"/>개다. 셀 크기를 반으로 줄이면 상태 수가 <InlineMath math="4^k"/>배가 되고, 네 대일
                    때는 256배다.
                </p>
                <p>
                    sampling을 써도 차원의 영향이 사라지지는 않는다. 로봇마다 자기 공간의 비율 <InlineMath math="p"/>인 영역에서 sample이
                    뽑혀야 한다면, 균일한 joint sample 하나가 모든 로봇에서 동시에 그렇게 될 확률은 <InlineMath math="p^k"/>다.{" "}
                    <InlineMath math="p = 0.05"/>일 때 한 대면 평균 20번에 한 번, 네 대면 160,000번에 한 번이다. 네 알고리즘 중 셋은 그래서
                    joint sample에만 의존하지 않는다. 로봇별 문제를 먼저 풀거나 근사하고, 그 결과로 joint 탐색의 범위를 좁힌다.
                </p>
                </>}
            />

            <h2>{t("Degree of Coupling", "Coupling 정도")}</h2>
            <T
                en={<>
                    <p>
                        As in the search section, the algorithms differ in how strongly they couple the robots.
                    </p>
                    <ul>
                        <li>
                            <strong>Coupled.</strong> MA-RRT* grows one tree over the joint state space. A sample is a whole joint
                            state, and all agents are steered toward it at the same time. It keeps improving its solution by rewiring but
                            slows down quickly as the dimension grows. It corresponds to joint-space A*.
                        </li>
                        <li>
                            <strong>Dynamically coupled.</strong> <a href="https://www.ri.cmu.edu/pub_files/2015/12/g_wagner_robotics_2015.pdf" target="_blank" rel="noopener noreferrer">Wagner (2015)</a>{" "}
                            uses this term for planners that start with a small search space and enlarge it only where
                            necessary. sRRT also grows a joint tree, but each robot follows its own policy until a collision occurs. Only the robots involved are then planned together from that part of the tree, which is
                            similar to how CBS handles conflicts.
                        </li>
                        <li>
                            <strong>Implicit roadmap.</strong> dRRT and dRRT* build one roadmap per robot and search the tensor
                            product of these roadmaps <em>implicitly</em>. dRRT uses random samples to choose the direction, and dRRT*
                            adds heuristic guidance and rewiring to become asymptotically optimal.
                        </li>
                    </ul>
                    <p>
                        A decoupled method would plan one robot at a time around the finished paths, as prioritized planning does in the
                        search section. Sánchez and Latombe (2002) compared the two approaches with PRM planners and discuss how
                        decoupling loses completeness. This section has no separate page for it. dRRT uses the idea as a local connector.
                    </p>
                </>}
                ko={<>
                    <p>
                        search 섹션과 마찬가지로, 알고리즘마다 로봇들을 얼마나 강하게 결합하는지가 다르다.
                    </p>
                    <ul>
                        <li>
                            <strong>Coupled.</strong> MA-RRT*는 joint 상태 공간 위에 트리 하나를 키운다. sample 하나가 joint 상태
                            전체이고, 모든 agent를 동시에 그쪽으로 움직인다. rewiring으로 해를 계속 개선하지만 차원이 커지면 급격히 느려진다.
                            joint-space A*에 대응한다.
                        </li>
                        <li>
                            <strong>Dynamically coupled.</strong> <a href="https://www.ri.cmu.edu/pub_files/2015/12/g_wagner_robotics_2015.pdf" target="_blank" rel="noopener noreferrer">Wagner(2015)</a>가 작은 탐색 공간에서 시작해 필요한 곳에서만 공간을
                            넓히는 planner를 부르는 이름이다. sRRT도 joint 트리를 키우지만, 충돌이 나기 전까지는 로봇마다 자기 policy를
                            따른다. 충돌이 나면 트리의 그 부분부터 관련된 로봇만 함께 계획한다. CBS가 충돌을 다루는 방식과 비슷하다.
                        </li>
                        <li>
                            <strong>Implicit roadmap.</strong>
                            dRRT와 dRRT*는 로봇마다 roadmap을 만들고, 그 tensor product를 명시적으로 만들지 않은 채(<em>implicit</em>)
                            탐색한다. dRRT는 무작위 sample로 나아갈 방향을 고르고, dRRT*는 heuristic과 rewiring을 더해 asymptotically
                            optimal이 된다.
                        </li>
                    </ul>
                    <p>
                        decoupled 방식이라면 search 섹션의 prioritized planning처럼 이미 완성된 경로를 피해 한 대씩 계획하게 된다.
                        Sánchez와 Latombe(2002)는 PRM planner로 두 접근을 비교하고, decoupled 방식에서 completeness가 사라지는 문제를 다룬다. 이
                        섹션에는 따로 페이지를 두지 않았고, dRRT가 이 방법을 local connector로 쓴다.
                    </p>
                </>}
            />

            <h2>{t("Comparison of the Four Planners", "네 planner 비교")}</h2>
            <T
                en={<>
                    <table>
                        <thead><tr><th></th><th>MA-RRT*</th><th>sRRT</th><th>dRRT</th><th>dRRT*</th></tr></thead>
                        <tbody>
                        <tr><td>Space on this site</td><td>grid, point agents</td><td>grid, point agents</td><td>continuous, disks</td><td>continuous, disks</td></tr>
                        <tr><td>Computed first</td><td>nothing</td><td>a policy per robot</td><td>a roadmap per robot</td><td>a roadmap and distances to the goal per robot</td></tr>
                        <tr><td>Tree edge</td><td>greedy joint walk</td><td>policy step or greedy walk</td><td>one roadmap edge for every robot</td><td>one roadmap edge or a wait per robot</td></tr>
                        <tr><td>Improves a solution</td><td>yes</td><td>no</td><td>no</td><td>yes</td></tr>
                        <tr><td>Completeness</td><td>probabilistic, under a condition</td><td>not proven</td><td>probabilistic</td><td>probabilistic</td></tr>
                        <tr><td>Optimality</td><td>not guaranteed on a grid</td><td>none</td><td>none</td><td>asymptotic</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The next table gives results of the Python implementations with default parameters and seed 42. The upper part is the sum of
                        arrival times on the grid, with the optimum from CBS. The lower part is the sum of path lengths in meters for disks of radius
                        0.2 m on the same map. The two units cannot be compared with each other.
                    </p>
                    <table>
                        <thead><tr><th>Scenario</th><th>Reference</th><th>Without rewiring</th><th>With rewiring</th></tr></thead>
                        <tbody>
                        <tr><td><code>open01_cross</code></td><td>33 (optimal)</td><td>33 (sRRT)</td><td>33 (MA-RRT*)</td></tr>
                        <tr><td><code>pocket01_swap</code></td><td>10 (optimal)</td><td>12 (sRRT)</td><td>10 (MA-RRT*)</td></tr>
                        <tr><td><code>open01_swap</code></td><td>30 (optimal)</td><td>44 (sRRT)</td><td>52 (MA-RRT*)</td></tr>
                        <tr><td><code>maze01_two</code></td><td>66 (optimal)</td><td>66 (sRRT)</td><td>118 (MA-RRT*)</td></tr>
                        <tr><td><code>open01_cross_discs</code></td><td>16.5 (lower bound)</td><td>26.9 (dRRT)</td><td>20.7 (dRRT*)</td></tr>
                        <tr><td><code>open01_swap_discs</code></td><td>14.0 (lower bound)</td><td>29.8 (dRRT)</td><td>19.0 (dRRT*)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The lower bound is the sum of the straight-line distances. On <code>maze01_two</code> sRRT is optimal because the
                        individual shortest paths do not collide, while MA-RRT* has to find the way through the maze with joint
                        samples. These are single runs on small instances and do not rank the methods in general.
                    </p>
                </>}
                ko={<>
                    <table>
                        <thead><tr><th></th><th>MA-RRT*</th><th>sRRT</th><th>dRRT</th><th>dRRT*</th></tr></thead>
                        <tbody>
                        <tr><td>이 사이트의 공간</td><td>격자, 점 agent</td><td>격자, 점 agent</td><td>연속 공간, disc</td><td>연속 공간, disc</td></tr>
                        <tr><td>먼저 계산하는 것</td><td>없음</td><td>로봇별 policy</td><td>로봇별 roadmap</td><td>로봇별 roadmap과 goal까지의 거리</td></tr>
                        <tr><td>트리 edge</td><td>greedy joint walk</td><td>policy 한 스텝 또는 greedy walk</td><td>모든 로봇이 roadmap edge 하나씩</td><td>로봇마다 roadmap edge 하나 또는 대기</td></tr>
                        <tr><td>해의 개선</td><td>한다</td><td>하지 않는다</td><td>하지 않는다</td><td>한다</td></tr>
                        <tr><td>Completeness</td><td>조건부 probabilistic</td><td>증명되지 않음</td><td>probabilistic</td><td>probabilistic</td></tr>
                        <tr><td>최적성</td><td>격자에서는 보장 없음</td><td>없음</td><td>없음</td><td>asymptotic</td></tr>
                        </tbody>
                    </table>
                    <p>
                        다음 표는 Python 구현을 기본 파라미터와 seed 42로 실행한 결과다. 위쪽 네 행은 격자에서의 도착 시각의 합이고 최적값은 CBS로
                        구했다. 아래쪽 두 행은 같은 맵에서 반지름 0.2 m인 disc로 얻은 경로 길이의 합(m)이다. 두 단위는 서로 비교할 수 없다.
                    </p>
                    <table>
                        <thead><tr><th>시나리오</th><th>기준값</th><th>Rewiring 없음</th><th>Rewiring 있음</th></tr></thead>
                        <tbody>
                        <tr><td><code>open01_cross</code></td><td>33 (최적)</td><td>33 (sRRT)</td><td>33 (MA-RRT*)</td></tr>
                        <tr><td><code>pocket01_swap</code></td><td>10 (최적)</td><td>12 (sRRT)</td><td>10 (MA-RRT*)</td></tr>
                        <tr><td><code>open01_swap</code></td><td>30 (최적)</td><td>44 (sRRT)</td><td>52 (MA-RRT*)</td></tr>
                        <tr><td><code>maze01_two</code></td><td>66 (최적)</td><td>66 (sRRT)</td><td>118 (MA-RRT*)</td></tr>
                        <tr><td><code>open01_cross_discs</code></td><td>16.5 (하한)</td><td>26.9 (dRRT)</td><td>20.7 (dRRT*)</td></tr>
                        <tr><td><code>open01_swap_discs</code></td><td>14.0 (하한)</td><td>29.8 (dRRT)</td><td>19.0 (dRRT*)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        하한은 직선거리의 합이다. <code>maze01_two</code>에서 sRRT가 최적인 것은 개별 최단 경로끼리 충돌하지 않기 때문이다.
                        MA-RRT*는 미로를 지나는 길을 joint sample로 찾아야 한다. 작은 instance에서 한 번씩 실행한 결과이므로 방법들의 일반적인
                        순위를 뜻하지는 않는다.
                    </p>
                </>}
            />

            <h2>{t("Reading Order", "읽는 순서")}</h2>
            <T
                en={<>
                    <ol>
                        <li><strong>MA-RRT*</strong> (Čáp et al., 2013) runs one RRT* on the joint state space. The paper itself works
                            on a grid graph, so the page uses the same maps and cost as the search section.</li>
                        <li><strong>sRRT</strong> (Wagner, Kang & Choset, 2012) applies subdimensional expansion to an RRT. It also runs
                            on the grid, where a BFS tree from the goal gives the optimal individual policy.</li>
                        <li><strong>dRRT</strong> (Solovey, Salzman & Halperin, 2016) moves to continuous space with disk robots. It
                            builds a roadmap per robot and searches their tensor product without building it.</li>
                        <li><strong>dRRT*</strong> (Shome et al., 2020) searches the same product and is asymptotically optimal.</li>
                    </ol>
                    <p>
                        The next sections go in other directions. PIBT and winPIBT decide moves step by step during execution, and
                        MAPF-POST and db-CBS take velocity and acceleration limits into account.
                    </p>
                </>}
                ko={<>
                    <ol>
                        <li><strong>MA-RRT*</strong>(Čáp et al., 2013)는 joint 상태 공간에서 RRT* 하나를 돌린다. 논문부터 격자 그래프를
                            쓰므로 이 페이지도 search 섹션과 같은 맵과 비용을 쓴다.</li>
                        <li><strong>sRRT</strong>(Wagner, Kang & Choset, 2012)는 subdimensional expansion을 RRT에 적용한다. 역시 격자에서
                            돌리며, goal에서 시작한 BFS 트리가 최적 individual policy가 된다.</li>
                        <li><strong>dRRT</strong>(Solovey, Salzman & Halperin, 2016)부터는 disc 로봇이 연속 공간을 움직인다. 로봇마다
                            roadmap을 만들고, 그 tensor product를 명시적으로 만들지 않고 탐색한다.</li>
                        <li><strong>dRRT*</strong>(Shome et al., 2020)는 같은 product를 탐색하면서 asymptotically optimal이다.</li>
                    </ol>
                    <p>
                        다음 섹션들은 다른 문제를 다룬다. PIBT와 winPIBT는 실행 중 스텝마다 다음 이동을 정하고, MAPF-POST와 db-CBS는 속도와
                        가속도 한계를 다룬다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. E. Hopcroft, J. T. Schwartz, M. Sharir,{" "}
                    <a href="https://doi.org/10.1177/027836498400300405" target="_blank" rel="noopener noreferrer">
                        <em>On the Complexity of Motion Planning for Multiple Independent Objects; PSPACE-Hardness of the “Warehouseman's Problem”</em>
                    </a>,
                    International Journal of Robotics Research 3(4), 1984.
                </li>
                <li>
                    G. Sánchez, J.-C. Latombe,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2002.1014852" target="_blank" rel="noopener noreferrer">
                        <em>Using a PRM planner to compare centralized and decoupled planning for multi-robot systems</em>
                    </a>,
                    ICRA, 2002.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank" rel="noopener noreferrer">
                        <em>Sampling-based algorithms for optimal motion planning</em>
                    </a>,
                    International Journal of Robotics Research 30(7), 846–894, 2011.
                </li>
                <li>
                    R. Shome, K. Solovey, A. Dobson, D. Halperin, K. Bekris,{" "}
                    <a href="https://doi.org/10.1007/s10514-019-09832-9" target="_blank" rel="noopener noreferrer">
                        <em>dRRT*: Scalable and informed asymptotically-optimal multi-robot motion planning</em>
                    </a>,
                    Autonomous Robots 44(3–4), 443–467, 2020.
                </li>
            </ol>
        </>
    )
}

export default SamplingPlanning
