import {T, useTr} from "../../libs/i18n";
import {InlineMath} from "../../components/math/Tex";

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
                en={<p>
                    The problem is Multi-Robot Motion Planning in continuous configuration spaces. The workspace{" "}
                    <InlineMath math="\mathcal{W} \subseteq \mathbb{R}^2"/> and its obstacles, inflated by the robot's radius,
                    define a configuration space <InlineMath math="\mathcal{C}_i"/> for each robot. The state of a robot is a
                    point <InlineMath math="x_i \in \mathcal{C}_i"/>, and the joint state lies in the product{" "}
                    <InlineMath math="\mathcal{C}_1 \times \cdots \times \mathcal{C}_k"/>. The goal is one collision-free path
                    per robot from start to goal. Discretizing both space and time turns this into the MAPF problem of the
                    search section. In continuous space a collision means that two robot shapes overlap, and it can happen
                    anywhere along a path, not only at cells.
                </p>}
                ko={<p>
                    연속적인 configuration space에서의 Multi-Robot Motion Planning 문제다. workspace{" "}
                    <InlineMath math="\mathcal{W} \subseteq \mathbb{R}^2"/>와 로봇 반지름만큼 부풀린 장애물이 로봇마다
                    configuration space <InlineMath math="\mathcal{C}_i"/>를 정한다. 로봇의 상태는 점{" "}
                    <InlineMath math="x_i \in \mathcal{C}_i"/>이고, joint 상태는 product space{" "}
                    <InlineMath math="\mathcal{C}_1 \times \cdots \times \mathcal{C}_k"/>에 있다. 로봇마다 시작에서 목표까지 충돌
                    없는 경로를 하나씩 찾는 것이 목표다. 공간과 시간을 모두 이산화하면 search 섹션의 MAPF 문제가 된다. 연속
                    공간에서 충돌은 두 로봇의 형상이 겹치는 것이고, 셀이 아니라 경로 위 어디에서든 일어날 수 있다.
                </p>}
            />

            <h2>{t("Why Sample", "왜 sampling인가")}</h2>
            <T
                en={<p>
                    A grid over a continuous space depends on its resolution. If it is fine, the number of states becomes too
                    large to enumerate. If it is coarse, narrow passages disappear. Each additional planar robot also adds two
                    dimensions to the joint state. Sampling avoids the enumeration. It draws random points in the space and
                    connects those joined by a collision-free segment, as RRT and PRM do for a single robot (covered in the sister
                    repository). The algorithms here extend this to several robots. Some grow one tree over the joint state.
                    Others compute a policy or a roadmap for each robot first and use it to guide the joint search. The
                    guarantees are weaker than those of exhaustive search: completeness is <em>probabilistic</em> and optimality
                    is <em>asymptotic</em>, and not every algorithm has both.
                </p>}
                ko={<p>
                    연속 공간을 격자로 나누면 결과가 해상도에 좌우된다. 촘촘하면 상태가 너무 많아 열거할 수 없고, 성기면 좁은
                    통로가 사라진다. 평면 로봇이 한 대 늘 때마다 joint 상태의 차원도 2씩 커진다. sampling은 상태를 열거하지
                    않는다. 단일 로봇의 RRT, PRM처럼 공간에서 점을 무작위로 뽑고 충돌 없는 선분으로 이어지는 점끼리 연결한다(자매 저장소에서
                    다룬다). 이 섹션의 알고리즘은 이를 여러 로봇으로 확장한다. joint 상태 위에 트리 하나를 키우는 방법이 있고,
                    로봇마다 policy나 roadmap을 먼저 구해 joint 탐색을 이끄는 방법이 있다. 보장은 전수 탐색보다 약하다. completeness는{" "}
                    <em>probabilistic</em>이고 최적성은 <em>asymptotic</em>이며, 모든 알고리즘이 둘 다 갖춘 것은 아니다.
                </p>}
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
                            state, and all agents are steered toward it at the same time. It is asymptotically optimal but slows down
                            quickly as the dimension grows. It corresponds to joint-space A*.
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
                        search section. This section has no separate page for it. dRRT uses the idea as a local connector.
                    </p>
                </>}
                ko={<>
                    <p>
                        search 섹션과 마찬가지로, 알고리즘마다 로봇들을 얼마나 강하게 결합하는지가 다르다.
                    </p>
                    <ul>
                        <li>
                            <strong>Coupled.</strong> MA-RRT*는 joint 상태 공간 위에 트리 하나를 키운다. sample 하나가 joint 상태
                            전체이고, 모든 agent를 동시에 그쪽으로 움직인다. asymptotically optimal이지만 차원이 커지면 급격히 느려진다.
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
                        decoupled 방식이라면 search 섹션의 prioritized planning처럼 이미 완성된 경로를 피해 한 대씩 계획하게 된다. 이
                        섹션에는 따로 페이지를 두지 않았고, dRRT가 이 방법을 local connector로 쓴다.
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
        </>
    )
}

export default SamplingPlanning
