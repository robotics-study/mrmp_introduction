import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runDrrt} from "../../../libs/algorithms/drrt";
import {cellToWorld, GridMap} from "../../../libs/grid";
import {Cell, Point, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/sampling/drrt.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/sampling/drrt.hpp?raw";
import cppImpl from "../../../../../cpp/src/sampling/drrt.cpp?raw";

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 파라미터는 저장소의 configs/sampling/drrt.yaml
// 기본값과 동일: seed 42, robot당 40 rejection sample, fanout k = 6, round budget 9.
// disc 반지름도 시나리오와 같은 0.2 (핸들 드래그의 셀 스냅은 그대로고, runLive가
// cellToWorld로 세계 좌표로 바꾼다 — 데모/parity와 동일한 좌표계).
const RADIUS = 0.2

const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runDrrt(
        map,
        tasks.map(([s, g]) => [cellToWorld(map, s), cellToWorld(map, g)] as [Point, Point]),
        tasks.map(() => RADIUS),
        {seed: 42, samples_per_robot: 40, roadmap_k: 6, max_rounds: 9},
    )

// 시나리오 preset — 셀 좌표는 데모/parity의 world 좌표와 같은 지점의 셀 중심이다
// (open01은 resolution 0.5, origin [0,0]이라 cell (10,1)의 중심이 정확히 (0.75, 4.75)).
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross_discs", map: "open01", radius: RADIUS, agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap_discs", map: "open01", radius: RADIUS, agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
]

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Drrt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    MA-RRT* searches the joint space directly, and sRRT lowers the dimension with individual
                    policies. Solovey, Salzman and Halperin do not search the continuous configuration space
                    directly at all. They build one PRM per robot and take the <em>tensor product</em> of those
                    PRMs as the composite roadmap. This graph is exponentially large, so it is never built
                    explicitly; it stays <em>implicit</em>. A vertex is a collision-free placement tuple, and an
                    edge is a move in which every robot moves simultaneously. An RRT finds a path on that graph,
                    hence the name discrete RRT. Samples are still points in joint space and NEAREST finds the
                    closest tree vertex. A direction oracle then answers which neighbor of that vertex heads
                    toward the sample. Of the sampling methods covered so far, MA-RRT* samples the joint state on
                    a grid and sRRT raises the dimension only where needed. dRRT approximates continuous space
                    with a graph and explores that graph with samples.
                </p>}
                ko={<p>
                    MA-RRT*는 joint 공간을 직접 탐색하고, sRRT는 individual policy로 차원을 낮춘다. Solovey, Salzman,
                    Halperin은 continuous configuration space를 직접 탐색하지 않는다. robot마다 PRM을 하나씩 만들고
                    그 <em>tensor product</em>를 composite roadmap으로 삼는다. 이 graph는 크기가 지수적이라 명시적으로
                    구성하지 않고 <em>implicit</em>하게 둔다. vertex는 collision-free placement tuple이고, edge는 모든
                    robot이 동시에 움직이는 이동이다. 이 graph 위에서 RRT로 경로를 찾기 때문에 이름이 discrete RRT다.
                    sample은 여전히 joint 공간의 점이고, NEAREST는 트리에서 가장 가까운 vertex를 찾는다. 그러면 direction
                    oracle이 그 vertex의 이웃 중 sample 방향에 가장 가까운 것을 알려준다. 앞서 본 sampling 기법 중
                    MA-RRT*는 격자 위에서 joint 상태를 sampling하고, sRRT는 필요한 곳에서만 차원을 올린다. dRRT는 연속
                    공간을 graph로 근사한 뒤 그 graph를 sample로 탐색한다.
                </p>}
            />

            <h2>{t("The Implicit Composite Roadmap", "Implicit composite roadmap")}</h2>
            <T
                en={<>
                    <p>
                        The construction has two parts. The first is the <em>individual roadmap</em>{" "}
                        <InlineMath math="G_i = (V_i, E_i)"/>, an ordinary PRM for robot <InlineMath math="i"/> alone
                        on the continuous free space of the raster map. Its vertices are collision-free placements,
                        where a disc of radius <InlineMath math="r_i"/> overlaps no obstacle cell. Start and goal are
                        the first two vertices, so <InlineMath math="s_i, t_i \in V_i"/> always holds. Edges are
                        straight segments whose swept disc stays clear, drawn to each vertex's{" "}
                        <InlineMath math="k"/> nearest neighbors. The second part is how the roadmaps combine. The
                        vertices of the composite roadmap <InlineMath math="G = (V, E)"/> are all pairwise
                        collision-free placement tuples <InlineMath math="C = (v_1, \dots, v_m)"/>. Its edges follow
                        the tensor product, not the Cartesian product: <InlineMath math="C"/> and{" "}
                        <InlineMath math="C'"/> are connected when <em>every</em> robot moves along its own roadmap
                        edge at the same time and no discs overlap. No robot can wait on a tensor edge. Waiting
                        appears only in the local connector.
                    </p>
                    <BlockMath math="(C, C') \in E \iff \forall i: (v_i, v'_i) \in E_i \;\wedge\; \forall i \neq j:\ \mathrm{dist}\big((v_i \to v'_i), (v_j \to v'_j)\big) \ge r_i + r_j"/>
                    <Terms items={[
                        ["G_i = (V_i, E_i)", <>the individual PRM of robot <InlineMath math="i"/>. A vertex is a placement whose disc does not strictly overlap an obstacle cell; start and goal are always the first two vertices</>],
                        ["k", <>number of nearest neighbors in the individual roadmap. Each vertex is tried against its k nearest vertices (ties go to the lower insertion index)</>],
                        ["C = (v_1, \\dots, v_m)", <>a vertex of the composite roadmap, that is, a pairwise collision-free placement tuple. The root <InlineMath math="S=(s_1,\dots,s_m)"/> and the goal <InlineMath math="T=(t_1,\dots,t_m)"/> are vertices too</>],
                        ["\\mathrm{dist}((v_i \\to v'_i), (v_j \\to v'_j))", <>minimum center-to-center distance while robot <InlineMath math="i"/> moves from <InlineMath math="v_i"/> to <InlineMath math="v'_i"/> and robot <InlineMath math="j"/> simultaneously moves from <InlineMath math="v_j"/> to <InlineMath math="v'_j"/>. The relative motion is itself a segment, so the distance is computed without discretizing time</>],
                    ]}/>
                    <p>
                        This graph exists only as a construction rule, so its neighbors cannot be enumerated and an
                        ordinary graph search does not apply. The <em>direction oracle</em>{" "}
                        <InlineMath math="O_D"/> takes the place of enumeration. Given a joint vertex{" "}
                        <InlineMath math="C = (c_1, \dots, c_m)"/> and a sample <InlineMath math="q"/>, it picks for
                        each robot the neighbor of <InlineMath math="c_i"/> that points most toward{" "}
                        <InlineMath math="q_i"/>. The paper defines this as the neighbor with the smallest angle. The
                        implementation picks the largest cosine, which is equivalent. It scans the adjacency list in
                        ascending order with a strict comparison, so ties go to the lower insertion index.
                    </p>
                    <BlockMath math="\begin{gathered} O_D(C, q) = \big(O_D(c_1, q_1),\ \dots,\ O_D(c_m, q_m)\big), \\[6pt] O_D(c_i, q_i) = \arg\max_{v \in N(c_i)} \cos\angle\big(\rho(c_i, q_i),\ \rho(c_i, v)\big) \end{gathered}"/>
                    <Terms items={[
                        ["\\rho(v, v')", <>the ray starting at <InlineMath math="v"/> that goes through <InlineMath math="v'"/>. The oracle ranks neighbors by the angle between two rays</>],
                        ["N(c_i)", <>the neighbor list of vertex <InlineMath math="c_i"/> in the individual roadmap (ascending order). If any robot has no neighbors, <InlineMath math="O_D = \varnothing"/> and the sample is ignored</>],
                    ]}/>
                    <p>
                        The candidate tuple joins the tree only if the tensor edge is valid. For every pair, the
                        distance between the two simultaneous motions must not drop below{" "}
                        <InlineMath math="r_i + r_j"/>. The oracle alone rarely reaches the goal tuple itself, so a
                        separate <em>local connector</em> handles the last part. It uses the prioritized scheme of van
                        den Berg et al. Each robot gets a fewest-edge path on its own roadmap from its current vertex
                        to its goal. Priorities follow from which path crosses the disc of a robot that is standing still. If the priority graph
                        is acyclic, the robots move one at a time in that order. The paper also tried M* with a bounded
                        degree of coupling as the connector and reported that this ordering scheme was considerably
                        more efficient.
                    </p>
                </>}
                ko={<>
                    <p>
                        구성 요소는 둘이다. 첫 번째는 <em>개별 roadmap</em>{" "}
                        <InlineMath math="G_i = (V_i, E_i)"/>이다. raster 맵의 continuous free space 위에서 robot{" "}
                        <InlineMath math="i"/> 하나만 고려해 만든 평범한 PRM이다. vertex는 collision-free placement, 즉 반지름{" "}
                        <InlineMath math="r_i"/>인 disc가 obstacle 셀과 겹치지 않는 위치다. start와 goal을 처음 두 vertex로
                        넣으므로 <InlineMath math="s_i, t_i \in V_i"/>는 항상 성립한다. edge는 disc가 쓸고 지나가는 영역이
                        비어 있는 직선 구간이고, 각 vertex에서 가장 가까운 이웃 <InlineMath math="k"/>개에 대해 긋는다. 두
                        번째는 개별 roadmap을 결합하는 방식이다. composite roadmap <InlineMath math="G = (V, E)"/>의 vertex는
                        pairwise collision-free인 모든 placement tuple <InlineMath math="C = (v_1, \dots, v_m)"/>이다. edge는
                        Cartesian product가 아닌 tensor product를 따른다. <em>모든</em> robot이 동시에 자기 roadmap의 edge를
                        따라 겹침 없이 움직일 수 있을 때만 <InlineMath math="C"/>와 <InlineMath math="C'"/>이 연결된다.
                        tensor edge 위에서는 어떤 robot도 대기할 수 없다. 대기는 local connector에서만 나온다.
                    </p>
                    <BlockMath math="(C, C') \in E \iff \forall i: (v_i, v'_i) \in E_i \;\wedge\; \forall i \neq j:\ \mathrm{dist}\big((v_i \to v'_i), (v_j \to v'_j)\big) \ge r_i + r_j"/>
                    <Terms items={[
                        ["G_i = (V_i, E_i)", <>robot <InlineMath math="i"/>의 개별 PRM. vertex는 disc가 obstacle 셀과 겹치지 않는(strict overlap 기준) placement이고 start와 goal이 항상 처음 두 vertex다</>],
                        ["k", <>개별 roadmap에서 쓰는 nearest neighbor의 수. 각 vertex에서 가장 가까운 vertex k개까지 연결을 시도한다(동률은 낮은 삽입 index)</>],
                        ["C = (v_1, \\dots, v_m)", <>composite roadmap의 vertex, 즉 pairwise collision-free placement tuple. root <InlineMath math="S=(s_1,\dots,s_m)"/>와 goal <InlineMath math="T=(t_1,\dots,t_m)"/>도 vertex다</>],
                        ["\\mathrm{dist}((v_i \\to v'_i), (v_j \\to v'_j))", <>robot <InlineMath math="i"/>가 <InlineMath math="v_i"/>에서 <InlineMath math="v'_i"/>으로, 동시에 robot <InlineMath math="j"/>가 <InlineMath math="v_j"/>에서 <InlineMath math="v'_j"/>으로 움직일 때 중심 간 최소 거리. 상대 운동도 선분이므로 시간을 이산화하지 않고 계산한다</>],
                    ]}/>
                    <p>
                        이 graph는 구성 규칙으로만 존재하므로 이웃을 열거할 수 없고, 일반적인 graph 탐색도 쓸 수 없다. 열거를
                        대신하는 것이 <em>direction oracle</em> <InlineMath math="O_D"/>다. joint vertex{" "}
                        <InlineMath math="C = (c_1, \dots, c_m)"/>과 sample <InlineMath math="q"/>를 받으면, robot마다{" "}
                        <InlineMath math="c_i"/>의 이웃 중 <InlineMath math="q_i"/> 방향에 가장 가까운 것을 고른다. 논문은
                        이를 각도가 가장 작은 이웃으로 정의한다. 구현에서는 동치인 cosine 최댓값으로 고른다. 인접 목록을
                        오름차순으로 훑으며 strict 비교를 하므로 동률이면 삽입 index가 낮은 쪽이 남는다.
                    </p>
                    <BlockMath math="\begin{gathered} O_D(C, q) = \big(O_D(c_1, q_1),\ \dots,\ O_D(c_m, q_m)\big), \\[6pt] O_D(c_i, q_i) = \arg\max_{v \in N(c_i)} \cos\angle\big(\rho(c_i, q_i),\ \rho(c_i, v)\big) \end{gathered}"/>
                    <Terms items={[
                        ["\\rho(v, v')", <><InlineMath math="v"/>에서 시작해 <InlineMath math="v'"/>을 지나는 ray. oracle은 두 ray 사이의 각도로 이웃의 순위를 매긴다</>],
                        ["N(c_i)", <>개별 roadmap에서 vertex <InlineMath math="c_i"/>의 이웃 목록(오름차순). 이웃이 없는 robot이 하나라도 있으면 <InlineMath math="O_D = \varnothing"/>이고 sample은 무시된다</>],
                    ]}/>
                    <p>
                        후보 tuple은 tensor edge가 유효할 때만 트리에 들어간다. 모든 pair에 대해 동시에 움직이는 두 robot의
                        거리가 <InlineMath math="r_i + r_j"/> 아래로 내려가지 않아야 한다. oracle만으로 goal tuple 자체에
                        도달하는 일은 드물어서, 마지막 구간은 별도의 <em>local connector</em>가 맡는다. 여기에는 van den Berg
                        등의 우선순위 기법을 쓴다. 각 robot은 자기 roadmap에서 현재 vertex부터 goal까지의 edge 수가 가장 적은 경로를
                        구한다. 누구의 경로가 멈춰 있는 누구의 disc를 지나는지에 따라 우선순위를 정한다. priority graph가
                        acyclic하면 그 순서대로 한 대씩 움직인다. 논문은 coupling 정도를 제한한 M*도 connector로 실험했는데, 이
                        순서 결정 방식이 훨씬 효율적이었다고 보고한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Probabilistically complete, with no optimality guarantee.</strong> The paper's
                            theorem says that if the composite roadmap <InlineMath math="G"/> is connected and its
                            vertices are in general position, then with high probability every vertex of{" "}
                            <InlineMath math="G"/> is revealed given enough time. So an instance whose composite
                            roadmap is connected is eventually solved. Asymptotic optimality comes with the successor
                            dRRT* (Shome et al.), covered on the next page. Running out of budget here means “no
                            solution found within budget”, not “unsolvable”. Two cases are reported as unsolvable
                            before planning starts. One is a start or goal disc that overlaps an obstacle cell. The
                            other is two start discs or two goal discs that overlap each other, because then no valid
                            initial or final configuration exists. A start that overlaps another robot's goal is
                            allowed, since the first robot can leave before the other arrives.
                        </li>
                        <li>
                            <strong>Tree edges are fully coupled.</strong> A tensor edge moves every robot at once, so
                            nobody waits during the tree phase. A sample extends the tree only when all{" "}
                            <InlineMath math="m"/> robots can move simultaneously without overlapping. Sequential
                            motion exists only inside the connector, which orders the robots with a priority DAG. If
                            the priorities form a cycle, the candidate fails and the next of the{" "}
                            <InlineMath math="K"/> nearest candidates is tried. sRRT adapts the degree of coupling
                            through its collision sets. In dRRT the coupling is fixed, and only the revealed part of
                            the roadmap grows.
                        </li>
                        <li>
                            <strong>The iteration schedule has no parameters.</strong> As in the paper, round{" "}
                            <InlineMath math="i"/> runs <InlineMath math="N = 2^i"/> expand iterations and then one
                            connect attempt with <InlineMath math="K = i"/> candidates. Doubling removes the need to
                            choose an iteration count. The individual roadmaps do have parameters. Each one takes{" "}
                            <InlineMath math="n"/> samples over the map extent by rejection sampling, which discards
                            any sample whose disc overlaps an obstacle, and connects each vertex to its <InlineMath math="k"/> nearest neighbors. All
                            ties go to the lower insertion index, so the same seed always gives the same tree.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>Probabilistically complete이고 최적성 보장은 없다.</strong> 논문의 정리에 따르면
                            composite roadmap <InlineMath math="G"/>가 connected이고 vertex들이 general position에 있으면,
                            시간이 충분할 때 높은 확률로 <InlineMath math="G"/>의 모든 vertex가 드러난다. 따라서 composite
                            roadmap이 연결된 instance는 결국 풀린다. asymptotic optimality는 다음 페이지에서 다루는 후속
                            연구 dRRT*(Shome et al.)에서 얻는다. 여기서 budget 소진은 “budget 안에서 해를 찾지 못했다”는
                            뜻이지 “unsolvable”이라는 뜻이 아니다. 계획을 시작하기 전에 불가능으로 판정하는 경우는 둘이다.
                            하나는 start나 goal의 disc가 obstacle 셀과 겹치는 경우다. 다른 하나는 start끼리 또는 goal끼리
                            disc가 겹치는 경우로, 유효한 초기 또는 최종 configuration이 존재하지 않는다. 한 robot의 start가
                            다른 robot의 goal과 겹치는 것은 허용한다. 먼저 있던 robot이 상대가 도착하기 전에 떠날 수 있기
                            때문이다.
                        </li>
                        <li>
                            <strong>Tree edge에서는 모든 robot이 결합된다.</strong> tensor edge는 모든 robot을 동시에
                            움직이므로 tree 단계에는 대기가 없다. robot <InlineMath math="m"/>대가 모두 겹침 없이 동시에
                            움직일 수 있을 때만 sample이 트리를 확장한다. 순차 이동은 connector 안에만 있고, connector는
                            priority DAG로 robot의 순서를 정한다. 우선순위에 cycle이 생기면 그 후보는 실패하고{" "}
                            <InlineMath math="K"/>개 후보 중 다음 것을 시도한다. sRRT는 collision set으로 coupling 정도를
                            조절하지만, dRRT에서는 coupling이 고정되어 있고 roadmap에서 드러난 부분만 늘어난다.
                        </li>
                        <li>
                            <strong>반복 스케줄에는 파라미터가 없다.</strong> 논문과 같이 round{" "}
                            <InlineMath math="i"/>에서 expand를 <InlineMath math="N = 2^i"/>번 반복한 뒤{" "}
                            <InlineMath math="K = i"/>개 후보로 connect를 한 번 시도한다. 반복 횟수를 두 배씩 늘리므로 횟수를
                            따로 정하지 않아도 된다. 개별 roadmap에는 파라미터가 있다. 맵 전체 범위에서 rejection sampling으로
                            sample <InlineMath math="n"/>개를 뽑고(disc가 obstacle과 겹치는 sample은 버린다) 각 vertex를{" "}
                            <InlineMath math="k"/>-nearest neighbors에 연결한다. 모든 동률은 낮은 삽입 index로 정하므로 seed가 같으면 트리도 같다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm is a single loop with two data structures for the multi-agent part. The per-robot
                    roadmaps are built once before the tree, and each connect attempt builds a priority DAG. The rest
                    is an RRT that extends its nearest vertex through the oracle. The paper leaves several details
                    open, such as how to build <InlineMath math="G_i"/>, how to break ties, and which path on{" "}
                    <InlineMath math="G_i"/> the connector uses. The steps below fix each of them. All random numbers
                    come from one stream set by the seed. Roadmap samples are drawn first (agent 0's points, then agent
                    1's), followed by the tree's joint samples.
                </p>}
                ko={<p>
                    알고리즘은 루프 하나이고, multi-agent를 위한 자료구조는 둘이다. robot별 roadmap은 트리를 만들기 전에 한
                    번 만들고, priority DAG는 connect를 시도할 때마다 만든다. 나머지는 가장 가까운 vertex를 oracle로 확장하는
                    RRT다. 논문은 <InlineMath math="G_i"/>를 만드는 방법, 동률 처리, connector가{" "}
                    <InlineMath math="G_i"/>에서 쓸 경로 같은 몇 가지 세부 사항을 정해 두지 않았다. 아래 단계에서는 이를 모두
                    정했다. 난수는 seed로 정해지는 하나의 stream에서 나온다. roadmap sample을 먼저 뽑고(agent 0의 점들, 그다음
                    agent 1의 점들) 이어서 트리의 joint sample을 뽑는다.
                </p>}
            />
            <Pseudocode code={`# G_i: V_i = [s_i, t_i] then n rejection samples over the extent; edges to the k      # 1
#        nearest vertices (ties → lower insertion index); an edge exists iff the    #
#        swept disc stays clear, evaluated once per pair from the earlier vertex.   #
T ← root S = (s_1, ..., s_m)                                                        # 2
for round i = 1 .. max_rounds:
    repeat N = 2^i times:                                                           # 3
        q ← joint sample (per-robot x,y draws from the one shared stream)
        c ← NEAREST tree node by Euclidean distance over concatenated coords        # 4
            (ties → earliest insertion)
        c' ← O_D(c, q): per robot argmax cosine over ascending adjacency;           # 5
             ∅ if any robot has no neighbors. accept iff new and VALID: for every   #
             pair i<j the moving-pair distance of both motions ≥ r_i + r_j           #
    for each of K = i tree nodes nearest to T (distance, then insertion index):     # 6
        π_j ← fewest-edge BFS on G_j from the node's vertex to t_j                 #
        priority DAG: π_i hits j at rest at v_j → i after j; π_i hits j at rest       #
             at its goal t_j → i before j; a cycle fails this candidate              #
    execute in Kahn order (lowest index first among ready): mover walks π one       # 7
        roadmap edge per tick, everyone else waits in place
success → RETRIEVE PATH: tree chain root→q concatenated per agent, connector        # 8
          ticks spliced on, trimmed after each robot's last move`}
    />
            <T
                en={<ol>
                    <li>Build the individual roadmaps once, before the tree. Vertices are inserted in the order start,
                        goal, then <InlineMath math="n"/> rejection samples, which are uniform draws over the map
                        extent kept only where the disc is free. Each vertex is connected to its{" "}
                        <InlineMath math="k"/> nearest vertices by Euclidean distance (ties go to the lower insertion
                        index). The segment is always checked from the earlier-inserted endpoint, so a pair gives the
                        same result from either side.</li>
                    <li>The root of the tree is the start tuple, with every robot at its own vertex 0. Connect ranks
                        nodes by distance to the joint point of all goals, so a node sitting on that point comes first
                        with distance 0.</li>
                    <li>EXPAND: round <InlineMath math="i"/> draws <InlineMath math="2^i"/> joint samples. Each one is
                        a list of per-robot coordinate pairs from the same random stream the roadmaps used.</li>
                    <li>NEAREST scans the whole tree by Euclidean distance over the concatenated coordinates, the
                        nearest neighbor in <InlineMath math="\mathbb{R}^d"/> of the paper. Ties go to the earliest
                        insertion.</li>
                    <li>The oracle takes the argmax cosine over the ascending adjacency list for each robot. The
                        comparison is strict <InlineMath math=">"/>, so ties keep the lower index. A ray of zero length
                        has no direction and gets cosine 0. A candidate joint vertex is accepted only if it is new and
                        every pair stays at distance <InlineMath math="r_i + r_j"/> or more during the motion. The
                        relative-motion segment includes both endpoints, so this check also keeps accepted vertices
                        pairwise collision-free.</li>
                    <li>CONNECT TO TARGET takes the <InlineMath math="K = i"/> tree nodes nearest to the goal tuple
                        (by distance, then insertion index) and tries the local connector on each until one succeeds.
                        A robot's path <InlineMath math="\pi_j"/> is a fewest-edge BFS path on its own roadmap.
                        Neighbors are visited in ascending order and the first discovery becomes the parent. The
                        priority rule comes from the paper. If moving along <InlineMath math="\pi_i"/> would hit robot{" "}
                        <InlineMath math="j"/> standing at its connector-start vertex, i moves after j. If it would hit j
                        standing at its goal, i moves before j. A cycle fails the candidate and the next one is
                        tried.</li>
                    <li>The robots execute in Kahn topological order, lowest index first among those that are ready.
                        One robot walks one roadmap edge per tick while the others wait.</li>
                    <li>Retrieval concatenates the tree chain root → q for each agent, appends the connector's
                        sequential ticks, and trims each path after that robot's last move. A step costs 1 unless it is
                        a wait at the robot's own goal.</li>
                </ol>}
                ko={<ol>
                    <li>개별 roadmap은 트리를 만들기 전에 한 번 만든다. vertex는 start, goal, rejection sample{" "}
                        <InlineMath math="n"/>개 순으로 넣는다. sample은 맵 전체 범위에서 균일하게 뽑고 disc가 free인 것만
                        남긴다. 각 vertex는 Euclidean 거리로 가장 가까운 vertex <InlineMath math="k"/>개와 연결한다(동률은 낮은
                        삽입 index). 선분은 항상 먼저 삽입된 끝점에서 시작해 검사하므로 어느 쪽에서 보든 결과가 같다.</li>
                    <li>트리의 root는 start tuple이고 모든 robot이 자기 vertex 0에 있다. connect는 모든 goal을 모은 joint
                        점까지의 거리로 node의 순위를 매긴다. 이 점에 놓인 node가 있으면 거리 0으로 가장 앞선다.</li>
                    <li>EXPAND: round <InlineMath math="i"/>에서 joint sample <InlineMath math="2^i"/>개를 뽑는다. sample 하나는
                        robot별 좌표쌍의 목록이고, roadmap에 쓴 것과 같은 난수 stream에서 이어서 뽑는다.</li>
                    <li>NEAREST는 좌표를 이어 붙인 벡터의 Euclidean 거리로 트리 전체를 훑는다. 논문에서 말하는{" "}
                        <InlineMath math="\mathbb{R}^d"/>의 nearest neighbor다. 동률이면 먼저 삽입된 node를 고른다.</li>
                    <li>Oracle은 robot마다 오름차순 인접 목록에서 cosine이 최대인 이웃을 고른다. strict{" "}
                        <InlineMath math=">"/>로 비교하므로 동률이면 낮은 index가 남는다. 길이가 0인 ray는 방향이 없으므로
                        cosine을 0으로 둔다. 후보 joint vertex는 트리에 없던 것이고, 이동하는 동안 모든 pair의 거리가{" "}
                        <InlineMath math="r_i + r_j"/> 이상일 때만 받아들인다. 상대 운동 선분은 두 끝점을 포함하므로, 이 검사로
                        받아들인 vertex도 pairwise collision-free가 된다.</li>
                    <li>CONNECT TO TARGET은 goal tuple에 가까운 tree node <InlineMath math="K = i"/>개를 거리, 삽입 index 순으로
                        놓고 성공할 때까지 local connector를 시도한다. robot의 경로 <InlineMath math="\pi_j"/>는 자기 roadmap
                        위의 edge 수가 가장 적은 BFS 경로다. 이웃은 오름차순으로 방문하고 처음 발견한 쪽이 parent가 된다. 우선순위 규칙은
                        논문을 따른다. <InlineMath math="\pi_i"/>를 따라 움직일 때 connector 시작 vertex에 멈춰 있는 robot{" "}
                        <InlineMath math="j"/>와 충돌하면 i는 j보다 나중에 움직인다. goal에 멈춰 있는 j와 충돌하면 i가 j보다 먼저
                        움직인다. cycle이 생기면 그 후보는 실패하고 다음 후보를 시도한다.</li>
                    <li>실행은 Kahn topological order를 따르고, 준비된 robot 중 index가 낮은 것부터 움직인다. 한 robot이 tick마다
                        roadmap edge를 하나씩 지나는 동안 나머지는 제자리에서 기다린다.</li>
                    <li>Retrieval은 트리의 root → q 경로를 agent별로 이어 붙이고 connector의 순차 tick을 덧붙인 뒤, 각 robot의
                        마지막 이동 이후를 잘라낸다. 비용은 스텝당 1이고 자기 goal에서 기다리는 스텝만 0이다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        <strong>One expansion.</strong> Two discs of radius 0.3 are at <InlineMath math="c_1 = (1,1)"/> and{" "}
                        <InlineMath math="c_2 = (3,1)"/>. The neighbors of <InlineMath math="c_1"/> on its roadmap are (2,1), (1,2) and (0,1),
                        those of <InlineMath math="c_2"/> are (2,1), (3,2) and (4,1). The sample is <InlineMath math="q_1 = (3,2)"/>,{" "}
                        <InlineMath math="q_2 = (1,2)"/>. For robot 1 the direction to the sample is{" "}
                        <InlineMath math="q_1 - c_1 = (2,1)"/>, and the cosines are
                    </p>
                    <BlockMath math="\frac{(2,1)\cdot(1,0)}{\sqrt5} = 0.894, \qquad \frac{(2,1)\cdot(0,1)}{\sqrt5} = 0.447, \qquad \frac{(2,1)\cdot(-1,0)}{\sqrt5} = -0.894"/>
                    <Terms items={[
                        ["(2,1)", <>the direction <InlineMath math="q_1 - c_1"/>, with length <InlineMath math="\sqrt5"/></>],
                        ["(1,0),\\ (0,1),\\ (-1,0)", <>the directions from <InlineMath math="c_1"/> to its neighbors (2,1), (1,2) and (0,1), each with length 1</>],
                    ]}/>
                    <p>
                        The angles are 26.6°, 63.4° and 153.4°, so robot 1 takes (2,1). By symmetry robot 2 also takes (2,1). The motions
                        end at the same point, the smallest distance is 0, below <InlineMath math="r_1 + r_2 = 0.6"/>, and the sample is discarded.
                        The oracle considers each robot alone and proposes one tuple per sample. It does not try the second-best
                        neighbor.
                    </p>
                    <p>
                        A sample with <InlineMath math="q_2 = (2.5, 3)"/> changes the choice of robot 2. The cosines are 0.243, 0.970 and
                        −0.243, and it takes (3,2). The relative position of the discs moves from (−2,0) to (−1,−1), and its
                        smallest length is <InlineMath math="\sqrt2 \approx 1.41 \ge 0.6"/>. The tensor edge is valid and ((2,1), (3,2)) joins the tree.
                    </p>
                    <p>
                        <strong>The connector.</strong> Let the robots now be at A and B on one straight corridor, with goals B and A. The path of
                        robot 1 crosses the disc of robot 2 at its current position, so robot 1 must move after robot 2. The path of robot
                        2 crosses robot 1 in the same way, so robot 2 must move after robot 1. The priority graph has the cycle 1 → 2 → 1 and the candidate
                        fails. The connector succeeds only from a tree node at which one of the robots has already left the common line. The
                        expansion phase has to find such a node.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>확장 한 번.</strong> 반지름 0.3인 disc 둘이 <InlineMath math="c_1 = (1,1)"/>과{" "}
                        <InlineMath math="c_2 = (3,1)"/>에 있다. roadmap에서 <InlineMath math="c_1"/>의 이웃은 (2,1), (1,2), (0,1)이고{" "}
                        <InlineMath math="c_2"/>의 이웃은 (2,1), (3,2), (4,1)이다. sample은 <InlineMath math="q_1 = (3,2)"/>,{" "}
                        <InlineMath math="q_2 = (1,2)"/>다. robot 1에서 sample로 향하는 방향은 <InlineMath math="q_1 - c_1 = (2,1)"/>이고
                        cosine은 다음과 같다.
                    </p>
                    <BlockMath math="\frac{(2,1)\cdot(1,0)}{\sqrt5} = 0.894, \qquad \frac{(2,1)\cdot(0,1)}{\sqrt5} = 0.447, \qquad \frac{(2,1)\cdot(-1,0)}{\sqrt5} = -0.894"/>
                    <Terms items={[
                        ["(2,1)", <>방향 <InlineMath math="q_1 - c_1"/>. 길이는 <InlineMath math="\sqrt5"/>다</>],
                        ["(1,0),\\ (0,1),\\ (-1,0)", <><InlineMath math="c_1"/>에서 이웃 (2,1), (1,2), (0,1)로 향하는 방향. 길이는 모두 1이다</>],
                    ]}/>
                    <p>
                        각도는 26.6°, 63.4°, 153.4°이므로 robot 1은 (2,1)을 고른다. 대칭이므로 robot 2도 (2,1)을 고른다. 두 운동이 같은 점에서
                        끝나 최소 거리가 0이고, <InlineMath math="r_1 + r_2 = 0.6"/>보다 작으므로 sample을 버린다. oracle은 robot을 따로 보고
                        sample마다 tuple을 하나만 제안한다. 두 번째로 좋은 이웃을 시도하지는 않는다.
                    </p>
                    <p>
                        sample이 <InlineMath math="q_2 = (2.5, 3)"/>이면 robot 2의 선택이 달라진다. cosine은 0.243, 0.970, −0.243이고 (3,2)를
                        고른다. 두 disc의 상대 위치는 (−2,0)에서 (−1,−1)로 움직이고, 그 길이의 최솟값은{" "}
                        <InlineMath math="\sqrt2 \approx 1.41 \ge 0.6"/>이다. tensor edge가 유효하므로 ((2,1), (3,2))가 트리에 들어간다.
                    </p>
                    <p>
                        <strong>Connector.</strong> 이번에는 두 robot이 곧은 통로 위의 A와 B에 있고 goal이 각각 B와 A라고 하자. robot 1의
                        경로는 현재 위치에 있는 robot 2의 disc를 지나므로 robot 1은 robot 2보다 나중에 움직여야 한다. robot 2의 경로도 robot 1을
                        지나므로 robot 2는 robot 1보다 나중에 움직여야 한다. priority graph에 1 → 2 → 1 cycle이 생겨 이 후보는 실패한다. 한쪽이
                        이미 공통 직선을 벗어난 tree node에서 시작할 때만 connector가 성공하며, 그런 node는 확장 단계가 찾아야 한다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<>
                    <p>
                        The paper proves probabilistic completeness with a Voronoi argument. It assumes that the
                        vertices of <InlineMath math="G"/> are in general position: no two are embedded at the same
                        point and no three are collinear. This implementation caps the number of rounds, so what it
                        guarantees is narrower. Every returned plan is valid, meaning no disc ever overlaps another
                        disc or an obstacle. When the budget runs out, it reports only that no solution was found. The
                        roadmap built from <InlineMath math="n"/> samples decides which configurations are reachable at
                        all. The number of expand iterations affects only how long it takes to find them.
                    </p>
                </>}
                ko={<>
                    <p>
                        논문은 Voronoi 논증으로 probabilistic completeness를 증명한다. 이때 <InlineMath math="G"/>의 vertex가
                        general position에 있다고 가정한다. 두 vertex가 같은 점에 놓이지 않고 세 vertex가 한 직선 위에 있지
                        않다는 뜻이다. 이 구현은 round 수에 상한을 두므로 보장하는 범위가 더 좁다. 반환하는 계획은 모두 유효해서
                        disc가 다른 disc나 obstacle과 겹치는 순간이 없다. budget이 소진되면 해를 찾지 못했다고만 보고한다. 어떤
                        configuration에 도달할 수 있는지는 sample <InlineMath math="n"/>개로 만든 roadmap의 연결성이 결정한다.
                        expand 반복 횟수는 그것을 찾는 데 걸리는 시간에만 영향을 준다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (every returned plan is valid)", "정리 (반환하는 모든 계획은 유효하다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> In every path tuple the planner returns, no disc overlaps an
                            obstacle or another disc at any time.
                        </p>
                        <p>
                            <strong>Proof.</strong> Obstacle clearance holds by construction. A vertex enters{" "}
                            <InlineMath math="V_i"/> only when its disc overlaps no obstacle cell, an edge enters{" "}
                            <InlineMath math="E_i"/> only when the swept segment stays clear, and every motion in the
                            output follows these vertices and edges. Clearance between robots is shown per phase. On a
                            tree edge, all robots move simultaneously along their segments, and acceptance required{" "}
                            <InlineMath math="\mathrm{dist} \ge r_i + r_j"/> over the whole relative-motion segment.
                            That segment includes both endpoints, so consecutive edges also join without overlap. In
                            the connector phase only one robot moves per tick. Suppose i moves along{" "}
                            <InlineMath math="\pi_i"/>. If the disc of some j at its start vertex touches{" "}
                            <InlineMath math="\pi_i"/>, the rule “i after j” applies, so j has already left. If j has
                            already moved, its disc at the goal does not touch <InlineMath math="\pi_i"/>; otherwise
                            the rule “i before j” would have made i move first. An order satisfying both rules exists
                            when the priority graph is acyclic, and a candidate with a cycle is discarded. The tree
                            path and the connector path join at the same joint state, so there is no overlap there
                            either. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> planner가 반환하는 모든 경로 tuple에서 disc는 어느 순간에도 obstacle이나 다른
                            disc와 겹치지 않는다.
                        </p>
                        <p>
                            <strong>증명.</strong> obstacle 회피는 구성에서 바로 나온다. vertex는 disc가 obstacle 셀과 겹치지 않을
                            때만 <InlineMath math="V_i"/>에 들어가고, edge는 disc가 쓸고 지나가는 영역이 비어 있을 때만{" "}
                            <InlineMath math="E_i"/>에 들어간다. 출력의 모든 이동은 이 vertex와 edge를 따른다. robot 간 회피는
                            단계별로 보인다. tree edge에서는 모든 robot이 동시에 자기 선분을 따라 움직이고, 상대 운동 선분 전체에서{" "}
                            <InlineMath math="\mathrm{dist} \ge r_i + r_j"/>일 때만 edge를 받아들였다. 이 선분은 두 끝점을
                            포함하므로 연속한 edge의 이음매에서도 겹치지 않는다. connector 단계에서는 tick마다 robot 하나만 움직인다.
                            i가 <InlineMath math="\pi_i"/>를 따라 움직인다고 하자. 시작 vertex에 있는 j의 disc가{" "}
                            <InlineMath math="\pi_i"/>에 닿는다면 “i는 j보다 나중” 규칙이 적용되므로 j는 이미 떠났다. j가 이미
                            움직였다면 goal에 있는 j의 disc는 <InlineMath math="\pi_i"/>에 닿지 않는다. 닿았다면 “i는 j보다 먼저”
                            규칙에 따라 i가 먼저 움직였을 것이기 때문이다. 두 규칙을 모두 만족하는 순서는 priority graph가
                            acyclic일 때 존재하고, cycle이 있는 후보는 버린다. 트리 경로와 connector 경로는 같은 joint 상태에서
                            이어지므로 그 지점에서도 겹침이 없다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem (probabilistic completeness, paper's Theorem 1)", "정리 (probabilistic completeness, 논문의 Theorem 1)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> If <InlineMath math="G"/> is connected and its vertices are in general
                            position, then with probability tending to one every vertex of{" "}
                            <InlineMath math="G"/> is eventually revealed. Such an instance is therefore solved given
                            enough rounds.
                        </p>
                        <p>
                            <strong>Proof sketch.</strong> Take an unrevealed vertex <InlineMath math="v^*"/> adjacent to a
                            revealed vertex <InlineMath math="v"/>, and assume for simplicity that{" "}
                            <InlineMath math="v"/> is its only revealed neighbor. For the tree to grow across that edge,
                            a joint sample must land in{" "}
                            <InlineMath math="\mathrm{Vor}(v) \cap \mathrm{Vor}'(v, v^*)"/>. The first set is the Voronoi
                            cell of <InlineMath math="v"/> among the revealed vertices, where NEAREST picks{" "}
                            <InlineMath math="v"/>. The second is the cell of the ray{" "}
                            <InlineMath math="\rho(v, v^*)"/> in the Voronoi diagram of the rays from{" "}
                            <InlineMath math="v"/> toward its neighbors, where the oracle picks{" "}
                            <InlineMath math="v^*"/>. By general position, the first contains a ball of radius{" "}
                            <InlineMath math="r > 0"/> centered at <InlineMath math="v"/>, and the second contains a cone
                            of solid angle <InlineMath math="\alpha > 0"/> with apex at <InlineMath math="v"/>. A ball
                            centered at the apex of a cone meets it in a set of positive measure, so the intersection has
                            positive measure. Under uniform sampling, each round's <InlineMath math="2^i"/> draws hit this
                            region with probability bounded away from zero. The probability of never crossing the edge
                            therefore decays geometrically with the number of rounds. The local connector is not needed
                            for this argument. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="G"/>가 connected이고 vertex들이 general position에 있으면{" "}
                            <InlineMath math="G"/>의 모든 vertex가 결국 드러날 확률이 1로 수렴한다. 따라서 이런 instance는 round가
                            충분하면 풀린다.
                        </p>
                        <p>
                            <strong>증명 스케치.</strong> 이미 드러난 vertex <InlineMath math="v"/>와 인접하지만 아직 드러나지 않은
                            vertex <InlineMath math="v^*"/>를 잡는다. 단순화를 위해 <InlineMath math="v^*"/>의 이웃 중 드러난 것은{" "}
                            <InlineMath math="v"/>뿐이라고 하자. 트리가 그 edge를 건너려면 joint sample이{" "}
                            <InlineMath math="\mathrm{Vor}(v) \cap \mathrm{Vor}'(v, v^*)"/>에 떨어져야 한다. 앞의 집합은 드러난
                            vertex들 사이에서 <InlineMath math="v"/>의 Voronoi cell이고, 여기서 NEAREST가{" "}
                            <InlineMath math="v"/>를 고른다. 뒤의 집합은 <InlineMath math="v"/>에서 이웃들로 향하는 ray의 Voronoi
                            diagram에서 <InlineMath math="\rho(v, v^*)"/>의 cell이고, 여기서 oracle이{" "}
                            <InlineMath math="v^*"/>를 고른다. general position에 의해 앞의 집합은 <InlineMath math="v"/>를 중심으로
                            하는 반지름 <InlineMath math="r > 0"/>인 공을 포함하고, 뒤의 집합은 <InlineMath math="v"/>를 꼭짓점으로
                            하는 입체각 <InlineMath math="\alpha > 0"/>인 cone을 포함한다. cone의 꼭짓점을 중심으로 하는 공은 cone과
                            양의 measure로 만나므로 교집합의 measure도 양수다. 균일하게 sampling하면 각 round의{" "}
                            <InlineMath math="2^i"/>개 sample이 이 영역에 떨어질 확률에는 0보다 큰 하한이 있다. 따라서 그 edge를 끝내
                            건너지 못할 확률은 round 수에 따라 기하급수적으로 줄어든다. 이 논증에 local connector는 필요하지 않다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs the planner in your browser. Both scenarios place two disc robots of radius
                    0.2 in an open room. In <code>open01_cross_discs</code> their straight-line routes cross at a right
                    angle, and in <code>open01_swap_discs</code> they exchange places head-on along one line. Faint
                    lines are the individual roadmaps, with every sampled vertex and every edge that passed the swept
                    check. Bright dots are the joint vertices the tree has revealed. Playback shows the discs at their
                    true radius and interpolates linearly between waypoints. In the cross scenario, a tensor edge whose
                    two motions would overlap is rejected, and in the connector phase the priority DAG decides who
                    crosses first. In the swap scenario, moving straight toward each other always collides, so the
                    roadmap must contain a detour. You can drag the endpoints, which snap to cells. If a start or goal
                    disc overlaps a wall, planning fails at once with zero expansions.
                </p>}
                ko={<p>
                    아래 sandbox는 planner를 브라우저에서 직접 실행한다. 두 시나리오 모두 열린 방에 반지름 0.2인 disc robot
                    두 대를 놓는다. <code>open01_cross_discs</code>에서는 두 직선 경로가 직각으로 교차하고,{" "}
                    <code>open01_swap_discs</code>에서는 한 직선 위에서 마주 보고 자리를 바꾼다. 옅은 선은 개별 roadmap으로,
                    sampling한 모든 vertex와 collision checking을 통과한 모든 edge를 보여준다. 밝은 점은 트리가 드러낸 joint vertex다.
                    재생할 때 disc는 실제 반지름으로 그려지고 waypoint 사이는 선형으로 보간된다. 교차 시나리오에서는 두 움직임이
                    겹치는 tensor edge가 거부되고, connector 단계에서는 priority DAG가 누가 먼저 지나갈지 정한다. swap
                    시나리오에서는 서로를 향해 똑바로 움직이면 반드시 충돌하므로 roadmap에 우회로가 있어야 한다. endpoint는
                    끌어서 옮길 수 있고 셀에 스냅된다. start나 goal의 disc가 벽과 겹치면 확장 0회로 즉시 실패한다.
                </p>}
            />
            <Sandbox maxAgents={4} label={t(
                "Live dRRT sandbox. Draw walls or drag endpoints and the planner re-runs. Faint lines are each robot's individual roadmap and bright dots are the joint vertices revealed by the tree. The discs move simultaneously on tensor edges and one at a time in the connector phase",
                "라이브 dRRT sandbox. 벽을 그리거나 endpoint를 끌면 다시 계획하고 재생한다. 옅은 선은 각 robot의 개별 roadmap이고 밝은 점은 트리가 드러낸 joint vertex다. disc들은 tensor edge에서 동시에 움직이고 connector 단계에서는 한 대씩 움직인다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The Python and C++ implementations have the same structure, and the sandbox above runs a TypeScript
                    port of them. Every decision in this planner is floating-point: cosine similarities, Euclidean
                    distances over concatenated coordinates, and segment-to-segment distances for swept discs. To get
                    the same result in every language, all sums of squares, <InlineMath math="\sqrt{\cdot}"/> calls and
                    clamps are evaluated in one fixed order on IEEE-754 doubles. The random number generator is the
                    MINSTD Lehmer generator (
                    <InlineMath math="s \leftarrow 16807\, s \bmod (2^{31}-1)"/>, <InlineMath math="u = s/(2^{31}-1)"/>),
                    whose state update is exact both in 64-bit integers and in JavaScript doubles.
                </p>}
                ko={<p>
                    Python과 C++ 구현은 구조가 같고, 위 sandbox는 이를 TypeScript로 옮긴 엔진을 실행한다. 이 planner의 모든
                    판단은 floating-point 계산이다. cosine similarity, 이어 붙인 좌표의 Euclidean 거리, 움직이는 disc를 판정하는
                    segment-to-segment 거리가 그렇다. 언어가 달라도 같은 결과가 나오도록 제곱합,{" "}
                    <InlineMath math="\sqrt{\cdot}"/>, clamp를 모두 IEEE-754 double에서 정해진 순서로 계산한다. 난수
                    생성기는 MINSTD Lehmer(<InlineMath math="s \leftarrow 16807\, s \bmod (2^{31}-1)"/>,{" "}
                    <InlineMath math="u = s/(2^{31}-1)"/>)이고, 상태 갱신은 64-bit 정수와 JavaScript double 모두에서 오차가
                    없다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/sampling/drrt.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/sampling/drrt.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/sampling/drrt.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/sampling/drrt.hpp`,
                            },
                            {
                                name: "cpp/src/sampling/drrt.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/sampling/drrt.cpp`,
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
            <T en={<p>
                dRRT was published by Solovey, Salzman and Halperin in IJRR in 2016, and an arXiv preprint with the same
                title appeared in 2013. The local connector follows the decoupling method of van den Berg, Snoeyink, Lin
                and Manocha (RSS 2009). The asymptotically optimal successor on the same implicit roadmap is dRRT* by
                Shome, Solovey, Dobson, Halperin and Bekris. The paper's experiments use polyhedral robots that translate
                and rotate among polyhedral obstacles. Here the same algorithm runs with disc robots on a raster map.
            </p>} ko={<p>
                dRRT는 Solovey, Salzman, Halperin이 2016년 IJRR에 발표한 논문이고, 같은 제목의 arXiv preprint가 2013년에
                나왔다. local connector는 van den Berg, Snoeyink, Lin, Manocha의 decoupling 기법(RSS 2009)을 따른다. 같은
                implicit roadmap 위에서 asymptotic optimality를 얻는 후속 연구는 Shome, Solovey, Dobson, Halperin, Bekris의
                dRRT*다. 논문의 실험은 polyhedral obstacle 사이에서 병진과 회전을 하는 polyhedral robot을 다룬다. 여기서는 같은
                알고리즘을 raster 맵 위의 disc robot에 적용한다.
            </p>} />
            <ol>
                <li>
                    K. Solovey, O. Salzman, D. Halperin,{" "}
                    <a href="https://doi.org/10.1177/0278364915615688" target="_blank" rel="noopener noreferrer">
                        <em>Finding a needle in an exponential haystack: discrete RRT for exploration of implicit
                        roadmaps in multi-robot motion planning</em>
                    </a>,
                    IJRR 35(5):501–513, 2016. arXiv:1305.2889.
                </li>
                <li>
                    J. van den Berg, J. Snoeyink, M. Lin, D. Manocha,{" "}
                    <a href="https://doi.org/10.15607/RSS.2009.V.018" target="_blank" rel="noopener noreferrer">
                        <em>Centralized path planning for multiple robots: optimal decoupling into sequential plans</em>
                    </a>,
                    RSS V, 2009.
                </li>
                <li>
                    R. Shome, K. Solovey, A. Dobson, D. Halperin, K. Bekris,{" "}
                    <a href="https://doi.org/10.1007/s10514-019-09832-9" target="_blank" rel="noopener noreferrer">
                        <em>dRRT*: Scalable and informed asymptotically-optimal multi-robot motion planning</em>
                    </a>,
                    Autonomous Robots 44(3–4):443–467, 2020.
                </li>
            </ol>
        </>
    )
}

export default Drrt
