import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runMaRrtStar} from "../../../libs/algorithms/ma_rrt_star";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/sampling/ma_rrt_star.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/sampling/ma_rrt_star.hpp?raw";
import cppImpl from "../../../../../cpp/src/sampling/ma_rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 파라미터는 저장소의 configs/sampling/ma_rrt_star.yaml
// 기본값과 동일: seed 42, γ=5, goal biasing 0.5, greedy budget 1000, 반복 budget 2500.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runMaRrtStar(map, tasks, {
        seed: 42, gamma: 5, goal_sampling_probability: 0.5,
        c_max: 1000, max_iterations: 2500,
    })

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다. agent 상한은 4:
// sample이 여전히 통째로 joint 상태라는 사실(curse of dimensionality)은 페이지의 논지이고,
// 반복당 비용은 트리에만 선형이라 라이브 실행은 실시간으로 남는다.
const PRESETS: ScenarioPreset[] = [
    {name: "maze01_two", map: "maze01", agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]]},
    {name: "open01_cross", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
]

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const MaRrtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    CBS avoids the joint space where it can, but it still enumerates states one by one. The usual
                    single-robot alternative is to draw random samples from the space and connect those that can see
                    each other. Karaman and Frazzoli added <em>rewiring</em> to this idea, and the resulting RRT* is
                    asymptotically optimal as well as probabilistically complete. MA-RRT* by Čáp, Novák, Vokřínek and
                    Pěchouček extends RRT* to k agents by growing one tree over the joint state space. It is the coupled
                    method of the sampling section and the counterpart of joint-space A*. The paper runs RRT* on a grid
                    graph instead of continuous space (the graph version is called G-RRT*), so this page uses the same
                    motion graph as the search pages. Only the way of exploring it differs. States are not enumerated
                    but added by <em>sampling</em>, and the path cost is improved by <em>rewiring</em>.
                </p>}
                ko={<p>
                    CBS는 가능한 한 joint 공간을 피하지만 여전히 상태를 하나씩 열거한다. 단일 robot 계획에서 흔히 쓰는
                    대안은 공간에서 sample을 무작위로 뽑고 충돌 없는 선분으로 이어지는 것끼리 연결하는 방법이다. Karaman과 Frazzoli는 여기에{" "}
                    <em>rewiring</em>을 더했고, 그 결과인 RRT*는 probabilistically complete할 뿐 아니라 asymptotically optimal이다. Čáp, Novák,
                    Vokřínek, Pěchouček의 MA-RRT*는 joint 상태 공간 위에 트리 하나를 키워 RRT*를 k대의 agent로 확장한다.
                    sampling 섹션의 coupled 방식이며 joint-space A*에 대응한다. 논문은 연속 공간 대신 격자 그래프 위에서
                    RRT*를 돌린다(그래프 버전을 G-RRT*라고 부른다). 그래서 이 페이지도 search 섹션과 같은 motion graph를 쓴다.
                    다른 점은 탐색 방법이다. 상태를 열거하지 않고 <em>sample</em>로 추가하며, 경로 비용은{" "}
                    <em>rewiring</em>으로 줄여 나간다.
                </p>}
            />

            <h2>{t("RRT* on the Joint State Space", "Joint 상태 공간의 RRT*")}</h2>
            <T
                en={<>
                    <p>
                        The state is the same tuple as on the joint-space page,{" "}
                        <InlineMath math="x = (x_0, \dots, x_{k-1}) \in V^k"/>, with one waypoint per agent. The motion
                        graph <InlineMath math="G_M = (V, E)"/> has free cells as vertices, and its primitives are unit
                        moves plus a wait self-loop. A primitive costs 0 when an agent waits at its own goal and 1
                        otherwise, so the cost of a path is the total time the agents spend outside their goals. If no
                        agent leaves its goal after arriving, this equals the sum of arrival times. Joint-space A*
                        enumerates these states, and MA-RRT* samples them.
                    </p>
                    <p>
                        Plain RRT connects each sample to its nearest tree vertex and never revises that choice. It is
                        probabilistically complete, but its path cost does not converge to the optimum. RRT* considers all
                        tree vertices within a <em>shrinking</em> radius of the new vertex. It picks the parent that reaches
                        the new vertex at the lowest cost, and it reroutes any nearby vertex that becomes cheaper to reach
                        through the new one. The radius is
                    </p>
                    <BlockMath math="r_n = \max\left\{\gamma \left(\frac{\log n}{n}\right)^{1/d},\; m\right\}"/>
                    <Terms items={[
                        ["x", <>the joint state, the same tuple as on the joint-space page. Every coordinate is a
                            free cell of the motion graph <InlineMath math="G_M"/></>],
                        ["r_n", <>the shrinking radius that selects rewiring candidates when the tree has n nodes. It
                            shrinks as n grows but never below m</>],
                        ["\\gamma", <>the constant that scales the radius. It is a free parameter, set to 5.0 here. A
                            larger value rewires more vertices</>],
                        ["d", <>dimension of the joint state space, <InlineMath math="2k"/>. Each agent's planar waypoint
                            adds two dimensions. As d grows, the exponent <InlineMath math="1/d"/> makes the radius shrink
                            more slowly with n</>],
                        ["m", <>the lower bound on the radius: the length of the longest primitive (one cell per unit
                            time). With a radius below one edge length there would be no vertices left to rewire</>],
                    ]}/>
                    <p>
                        MA-RRT* applies each of these steps to joint states. A sample is a whole tuple. With probability{" "}
                        <InlineMath math="p_{\text{goal}}"/> it is the goal tuple (goal biasing). Otherwise each agent's
                        waypoint is drawn uniformly from <InlineMath math="V"/>, in agent order. Steering uses the paper's
                        GREEDY procedure. All agents step simultaneously toward their own coordinates of the sample, and the
                        segment ends before any step that would collide. NEAREST and NEAR use the joint distance{" "}
                        <InlineMath math="\sum_i \lVert x_i - y_i \rVert"/>, which is a lower bound on the cost of moving
                        from one joint state to the other. Tree vertices are joint states and tree edges are conflict-free
                        segments. Once the goal tuple becomes a vertex, the path from the root to it is a solution. It is
                        concatenated per agent and trimmed after each agent's last move.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태는 joint-space 페이지와 같은 tuple <InlineMath math="x = (x_0, \dots, x_{k-1}) \in V^k"/>이고,
                        agent마다 waypoint를 하나씩 갖는다. motion graph <InlineMath math="G_M = (V, E)"/>의 vertex는 자유
                        셀이고 primitive는 단위 이동과 wait self-loop이다. 자기 goal에서 기다리는 primitive의 비용은 0, 나머지는
                        1이다. 따라서 경로의 비용은 agent들이 goal 밖에서 보낸 시간의 합이다. goal에 도착한 agent가 다시 떠나지
                        않는다면 이 값은 도착 시각의 합과 같다. joint-space A*는 이 상태들을 열거하고 MA-RRT*는 sampling한다.
                    </p>
                    <p>
                        plain RRT는 각 sample을 가장 가까운 트리 vertex에 연결하고 그 선택을 다시 고치지 않는다. probabilistically
                        complete하지만 경로 비용이 최적으로 수렴하지는 않는다. RRT*는 새 vertex에서 <em>점점 줄어드는</em> 반지름
                        안에 있는 트리 vertex를 모두 살핀다. 그중 새 vertex에 가장 적은 비용으로 도달하는 것을 parent로 고르고,
                        새 vertex를 거치는 편이 더 싼 주변 vertex는 그쪽으로 경로를 바꾼다. 반지름은 다음과 같다.
                    </p>
                    <BlockMath math="r_n = \max\left\{\gamma \left(\frac{\log n}{n}\right)^{1/d},\; m\right\}"/>
                    <Terms items={[
                        ["x", <>joint 상태. joint-space 페이지와 같은 tuple이고 각 좌표는 motion graph{" "}
                            <InlineMath math="G_M"/>의 free 셀이다</>],
                        ["r_n", <>트리 node가 n개일 때 rewiring 후보를 고르는 반지름. n이 커지면 줄어들지만 m 아래로는
                            내려가지 않는다</>],
                        ["\\gamma", <>반지름의 크기를 정하는 상수. 조정 파라미터이고 여기서는 5.0을 쓴다. 크게 잡으면 더 많은
                            vertex를 rewire한다</>],
                        ["d", <>joint 상태 공간의 차원 <InlineMath math="2k"/>. agent 하나의 평면 waypoint가 두 차원을 더한다.
                            d가 커지면 지수 <InlineMath math="1/d"/> 때문에 n이 늘어도 반지름이 더 천천히 줄어든다</>],
                        ["m", <>반지름의 하한이고, 가장 긴 primitive의 길이(단위 시간당 셀 한 칸)와 같다. 반지름이 edge 하나보다
                            짧아지면 rewire할 vertex가 남지 않는다</>],
                    ]}/>
                    <p>
                        MA-RRT*는 이 단계들을 모두 joint 상태에 적용한다. sample은 tuple 전체다. 확률{" "}
                        <InlineMath math="p_{\text{goal}}"/>로 goal tuple을 뽑고(goal biasing), 아니면 agent 순서대로 각
                        waypoint를 <InlineMath math="V"/>에서 균일하게 뽑는다. steering에는 논문의 GREEDY를 쓴다. 모든 agent가
                        sample의 자기 좌표를 향해 동시에 한 칸씩 움직이고, 충돌이 생기는 스텝 직전에서 구간을 끝낸다. NEAREST와
                        NEAR은 joint 거리 <InlineMath math="\sum_i \lVert x_i - y_i \rVert"/>를 쓴다. 이 거리는 한 joint
                        상태에서 다른 joint 상태로 가는 비용의 하한이다. 트리의 vertex는 joint 상태이고 edge는 conflict-free한
                        구간이다. goal tuple이 vertex가 되면 root에서 그곳까지의 경로가 해가 된다. 이를 agent별로 이어 붙이고 각
                        agent의 마지막 이동 이후를 잘라낸다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>The guarantees of RRT* do not carry over completely.</strong> In a continuous space RRT* is
                            probabilistically complete and asymptotically optimal, because new samples keep arriving near an optimal
                            path. A grid has only finitely many joint states. A first solution is still found with probability tending
                            to 1 under a mild condition (theorem below), but the cost need not converge to the optimum. An
                            example follows in the section on guarantees. If the budget ends without a solution, the result is “no
                            solution found within budget”, not a proof that none exists. On <code>open01_cross</code> the
                            planner finds cost 33, the same as the optimum of joint-space A*. On <code>maze01_two</code> it
                            returns 118 where the optimum is 66.
                        </li>
                        <li>
                            <strong>Its costs are comparable with the search pages.</strong> Each step costs 1 except waiting
                            at one's own goal, so when agents stay at their goals the cost is the sum of arrival times{" "}
                            <InlineMath math="\sum_k T_k"/> reported on the search pages. The numbers 118 and 66 above are in
                            the same unit.
                        </li>
                        <li>
                            <strong>The cost depends on dimension.</strong> Each iteration works only with the tree grown so
                            far and never touches all of <InlineMath math="|V|^k"/>. On <code>maze01_two</code> the tree holds
                            700 joint states at the end of the budget, while joint-space A* expands 10,344. Dimension still
                            matters. Each added agent raises d by 2 in{" "}
                            <InlineMath math="(\log n/n)^{1/2k}"/>, so far more samples are needed to cover the joint space at
                            the same density. In the paper's experiments, sampling scales better than forward search on large
                            and sparse maps, with slightly worse solutions.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>RRT*의 보장이 그대로 이어지지는 않는다.</strong> 연속 공간에서 RRT*는 probabilistically complete하고
                            asymptotically optimal이다. 최적 경로 근처에 새 sample이 계속 들어오기 때문이다. 격자에는 joint 상태가 유한
                            개뿐이다. 약한 조건 아래에서 첫 해를 찾을 확률은 여전히 1로 수렴하지만(아래 정리), 비용은 최적으로 수렴하지
                            않을 수 있다. 예는 보장과 한계 절에 있다. 해 없이 budget이 끝나면 “budget 안에서 해를 찾지
                            못했다”는 뜻이고, 해가 없다는 증명은 아니다. <code>open01_cross</code>에서는 비용 33을 찾는데, 이는
                            joint-space A*의 최적값과 같다. <code>maze01_two</code>에서는 최적값이 66인데 118을 반환한다.
                        </li>
                        <li>
                            <strong>비용을 search 섹션과 비교할 수 있다.</strong> 자기 goal에서 기다리는 스텝을 빼면 스텝당 비용이
                            1이다. 따라서 agent가 goal에 머무는 한 비용은 search 페이지들이 보고하는 도착 시각의 합{" "}
                            <InlineMath math="\sum_k T_k"/>와 같다. 위의 118과 66도 같은 단위의 값이다.
                        </li>
                        <li>
                            <strong>비용은 차원에 좌우된다.</strong> 각 반복은 지금까지 자란 트리만 다루고{" "}
                            <InlineMath math="|V|^k"/> 전체를 건드리지 않는다. <code>maze01_two</code>에서 budget이 끝났을 때 트리의
                            joint 상태는 700개이고, joint-space A*는 10,344개를 확장한다. 그래도 차원의 영향은 남는다. agent가 하나
                            늘 때마다 <InlineMath math="(\log n/n)^{1/2k}"/>에서 d가 2씩 커지고, joint 공간을 같은 밀도로 덮는 데
                            필요한 sample이 훨씬 많아진다. 논문의 실험에서 sampling은 크고 sparse한 맵에서 forward search보다 잘
                            확장되며, 대신 해의 품질이 조금 떨어진다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm is a single loop, and two of its steps are specific to multiple agents. SAMPLE draws a
                    whole joint state, and GREEDY steers all agents at once. The rest is RRT* on joint states with joint
                    distances: nearest vertex, neighbors within the shrinking radius, parent selection and rewiring. The steps below also fix three
                    details the paper leaves unclear: where GREEDY starts during rewiring, what to do with a duplicate
                    sample, and how GREEDY breaks ties.
                </p>}
                ko={<p>
                    알고리즘은 루프 하나이고, multi-agent에 특화된 단계는 둘이다. SAMPLE은 joint 상태 전체를 뽑고, GREEDY는
                    모든 agent를 동시에 움직인다. 나머지는 joint 상태와 joint 거리 위에서 도는 RRT*로, nearest vertex, 반지름 안의 이웃,
                    parent 선택, rewiring으로 이루어진다. 논문에 분명히 나와 있지 않은 세 가지도 아래 단계에서 정했다.
                    rewiring에서 GREEDY가 어디서 시작하는지, 중복 sample을 어떻게 처리하는지, GREEDY의 동률을 어떻게 정하는지다.
                </p>}
            />
            <Pseudocode code={`# T = (V, E): V = joint states in insertion order, root = start tuple            # 1
repeat max_iterations times:                                                     # 2
    u ← uniform(); x ← goal w.p. p_goal else k independent uniform waypoints     # 3
    x_near ← argmin_{v ∈ V} d_joint(v, x)          (ties → lowest insertion index)   # 4
    σ ← GREEDY(x_near, x): every agent steps toward its own coordinate of x;      # 5
        a step that collides (or waits everywhere) ends the segment; cost ≤ c_max # 6
    if σ empty or endpoint already in V: continue                                 # 7
    X_near = {v ∈ V : d_joint(v, x_new) ≤ r_n},  r_n = max{γ(log n/n)^{1/d}, m}   # 8
    parent: default x_near; strict cost improvement scan over X_near              # 9
    skip if chain(x_new) + d_joint(x_new, goal) > incumbent (informed pruning)    # 10
    insert x_new; rewire every v ∈ X_near through it on strict improvement;       # 11
    incumbent := exact cost of the goal chain (recomputed after every rewiring)   # 12`}
            />
            <T
                en={<ol>
                    <li>Tree vertices are joint states indexed by insertion order. That order breaks NEAREST ties and
                        fixes the order of the NEAR scan. The root is the start tuple with cost 0.</li>
                    <li>The loop runs for a fixed number of iterations instead of “until interrupted”. The cost of a found
                        solution never increases (see step 12), so more iterations cannot make it worse.</li>
                    <li>SAMPLE: one random draw decides the bias. With probability p_goal the sample is the goal tuple.
                        Otherwise each agent's waypoint is drawn separately and uniformly from V, in agent order.</li>
                    <li>NEAREST scans the whole tree with the joint distance. Ties go to the lowest insertion index.</li>
                    <li>GREEDY: every agent simultaneously moves to the neighbor with the smallest Euclidean distance to
                        its own coordinate of the target. Ties follow the map's fixed neighbor order (up, down, left,
                        right, then wait).</li>
                    <li>If a step puts two agents on one cell (vertex conflict) or makes a pair swap cells (edge conflict),
                        the segment ends just before that step. It also ends when every agent's best choice is to wait,
                        since the state would never change again. The accumulated cost is capped at c_max.</li>
                    <li>An empty segment means the sample is already a vertex. A segment that ends on an existing vertex is
                        treated the same way. Neither adds anything, which keeps T a tree.</li>
                    <li>NEAR returns every vertex within r_n of x_new, in insertion order. Here n is |V| before the
                        insertion. The radius is rounded down to a multiple of 1/64 so that small differences in log and
                        pow between languages do not change the result.</li>
                    <li>The default parent is x_near, the vertex GREEDY extended from. Another near vertex x′ replaces it
                        only if chain(x′) + cost(GREEDY(x′, x_new)) <InlineMath math="\lt"/> the current cost, and only if
                        GREEDY from x′ actually reaches x_new.</li>
                    <li>Pruning: if the cost of the new vertex plus the distance lower bound to the goal tuple exceeds the
                        best solution so far (the incumbent), the vertex is not added. Before the first solution the
                        incumbent is infinite and nothing is pruned.</li>
                    <li>Rewiring: a near vertex takes the new vertex as its parent only if that strictly lowers its cost.
                        The paper's pseudocode passes x, the sample, to GREEDY in this step. This implementation reads it as
                        x_new, because rewiring is about reaching x_near through the new vertex.</li>
                    <li>Once the goal tuple is a vertex, the incumbent cost is recomputed after every iteration by summing
                        the segment costs along its path. The answer is the path root → goal, concatenated per agent without
                        the duplicated segment heads and trimmed after each agent's last move. The trimmed steps are waits
                        at the goal with cost 0, so trimming does not change the cost.</li>
                </ol>}
                ko={<ol>
                    <li>트리의 vertex는 joint 상태이고 삽입 순서로 index를 매긴다. 이 순서로 NEAREST의 동률을 정하고 NEAR의 탐색
                        순서도 정한다. root는 start tuple이고 비용은 0이다.</li>
                    <li>루프는 “중단될 때까지” 대신 정해진 횟수만큼 반복한다. 찾은 해의 비용은 늘어나지 않으므로(12단계) 반복을
                        늘려도 해가 나빠지지 않는다.</li>
                    <li>SAMPLE: 난수 하나로 bias를 정한다. 확률 p_goal로 goal tuple을 sample로 쓰고, 아니면 agent 순서대로 각
                        waypoint를 V에서 따로 균일하게 뽑는다.</li>
                    <li>NEAREST는 joint 거리로 트리 전체를 훑는다. 동률이면 삽입 index가 가장 낮은 것을 고른다.</li>
                    <li>GREEDY: 모든 agent가 target의 자기 좌표와 Euclidean 거리가 가장 가까운 이웃으로 동시에 움직인다. 동률은
                        맵의 고정된 이웃 순서(up, down, left, right, wait)를 따른다.</li>
                    <li>두 agent가 같은 셀에 들어가거나(vertex conflict) 서로 셀을 맞바꾸는(edge conflict) 스텝이 나오면 그 직전에서
                        구간을 끝낸다. 모든 agent가 wait을 고른 경우에도 상태가 더는 바뀌지 않으므로 끝낸다. 누적 비용의 상한은
                        c_max다.</li>
                    <li>빈 구간은 sample이 이미 vertex라는 뜻이다. 구간이 기존 vertex에서 끝나는 경우도 똑같이 처리한다. 두 경우 모두
                        아무것도 추가하지 않으며, 그래야 T가 트리로 유지된다.</li>
                    <li>NEAR은 x_new에서 r_n 이내인 vertex를 삽입 순서로 모두 반환한다. n은 삽입하기 전의 |V|다. 언어마다 log와
                        pow의 결과가 미세하게 달라도 영향을 받지 않도록 반지름을 1/64의 배수로 내림한다.</li>
                    <li>parent의 기본값은 GREEDY가 출발한 vertex인 x_near다. 다른 주변 vertex x′에서 GREEDY가 실제로 x_new에
                        도달하고, chain(x′) + cost(GREEDY(x′, x_new))가 현재 비용보다 strict하게 작을 때만 parent를 x′로
                        바꾼다.</li>
                    <li>Pruning: 새 vertex의 비용에 goal tuple까지의 거리 하한을 더한 값이 지금까지 찾은 최선의 해(incumbent)를
                        넘으면 그 vertex를 추가하지 않는다. 첫 해를 찾기 전에는 incumbent가 무한대이므로 아무것도 버리지 않는다.</li>
                    <li>Rewiring: 주변 vertex는 비용이 strict하게 줄어들 때만 새 vertex를 parent로 삼는다. 논문의 pseudocode는 이
                        단계에서 GREEDY에 sample x를 넘긴다. rewiring은 새 vertex를 거쳐 x_near에 도달하는 것이므로 이 구현에서는
                        x_new로 읽는다.</li>
                    <li>goal tuple이 vertex가 된 뒤에는 매 반복이 끝날 때 경로의 구간 비용을 더해 incumbent를 다시 계산한다. 답은
                        root → goal 경로다. 구간마다 중복되는 첫 상태를 빼고 agent별로 이어 붙인 뒤 각 agent의 마지막 이동 이후를
                        잘라낸다. 잘라낸 스텝은 goal에서의 대기라 비용이 0이므로 전체 비용은 그대로다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        <strong>The radius.</strong> Two agents give <InlineMath math="d = 4"/>. With{" "}
                        <InlineMath math="\gamma = 5"/>, <InlineMath math="r_n = 5 (\log n / n)^{1/4}"/> is 3.46 at{" "}
                        <InlineMath math="n = 10"/>, 2.32 at <InlineMath math="n = 100"/> and 1.56 at{" "}
                        <InlineMath math="n = 700"/>. The value matters because the joint distance is a sum over agents. If both agents move
                        one cell, the two joint states are 2 apart. From <InlineMath math="n = 216"/> on the radius is below 2, and
                        rewiring no longer connects states that differ by a simultaneous move of both agents in straight lines.
                    </p>
                    <p>
                        <strong>Iterations.</strong> On an open 2×3 grid agent 0 goes from (0,0) to (0,2) and agent 1 from (0,2) to (0,0).
                        The optimal sum of costs is 6. The rows are the iterations of the Python implementation (seed 42, default parameters) that lead to the
                        solution.
                    </p>
                    <table>
                        <thead><tr><th>Iteration</th><th>Sample</th><th>GREEDY</th><th>Result</th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>goal tuple</td><td>both agents choose (0,1) in the first step</td><td>vertex conflict, empty segment, nothing is added</td></tr>
                        <tr><td>2</td><td>(1,1), (0,1)</td><td>agent 0: (1,0), (1,1). Agent 1: (0,1), then a wait</td><td><InlineMath math="v_1"/> is added with cost 2 + 2 = 4. The wait costs 1 because (0,1) is not the goal</td></tr>
                        <tr><td>3</td><td>goal tuple</td><td>from <InlineMath math="v_1"/>, agent 0: (0,1), (0,2). Agent 1: (0,0), then a wait at its goal</td><td>the goal tuple <InlineMath math="v_2"/> is added with cost 4 + 2 + 1 = 7. First solution</td></tr>
                        <tr><td>34</td><td>(0,2), (1,1)</td><td>from the root, agent 0: (0,1), (0,2). Agent 1: (1,2), (1,1)</td><td><InlineMath math="v_6"/> is added with cost 4 under the root</td></tr>
                        </tbody>
                    </table>
                    <p>
                        In iteration 34 the tree has 6 vertices, so <InlineMath math="r_6 = 3.69"/> after rounding. The goal tuple is at joint distance{" "}
                        <InlineMath math="\sqrt{2} \approx 1.41"/> from <InlineMath math="v_6"/> and is a rewiring candidate. From{" "}
                        <InlineMath math="v_6"/> agent 1 needs two moves and agent 0 waits at its goal for free. The cost through{" "}
                        <InlineMath math="v_6"/> is 4 + 2 = 6, less than 7, so the goal tuple changes its parent from{" "}
                        <InlineMath math="v_1"/> to <InlineMath math="v_6"/>. The incumbent is now optimal. The solution improved without any new
                        path being searched from the start.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>반지름.</strong> agent가 두 대이면 <InlineMath math="d = 4"/>다. <InlineMath math="\gamma = 5"/>일 때{" "}
                        <InlineMath math="r_n = 5 (\log n / n)^{1/4}"/>은 <InlineMath math="n = 10"/>에서 3.46,{" "}
                        <InlineMath math="n = 100"/>에서 2.32, <InlineMath math="n = 700"/>에서 1.56이다. joint 거리는 agent별 거리의 합이므로
                        이 값이 중요하다. 두 agent가 한 칸씩 움직이면 두 joint 상태의 거리는 2다. <InlineMath math="n = 216"/>부터는 반지름이
                        2보다 작아서, 두 agent가 동시에 직선으로 한 칸씩 움직여야 닿는 상태끼리는 rewiring으로 연결되지 않는다.
                    </p>
                    <p>
                        <strong>반복 과정.</strong> 빈 2×3 격자에서 agent 0은 (0,0)에서 (0,2)로, agent 1은 (0,2)에서 (0,0)으로 간다. 최적
                        sum of costs는 6이다. Python 구현(seed 42, 기본 파라미터)의 반복 중 해를 만드는 것만 적었다.
                    </p>
                    <table>
                        <thead><tr><th>반복</th><th>Sample</th><th>GREEDY</th><th>결과</th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>goal tuple</td><td>첫 스텝에 두 agent가 모두 (0,1)을 고른다</td><td>vertex conflict가 나서 구간이 비고, 아무것도 추가하지 않는다</td></tr>
                        <tr><td>2</td><td>(1,1), (0,1)</td><td>agent 0: (1,0), (1,1). agent 1: (0,1), 이어서 대기</td><td><InlineMath math="v_1"/>을 비용 2 + 2 = 4로 추가한다. (0,1)은 goal이 아니므로 대기에도 비용 1이 든다</td></tr>
                        <tr><td>3</td><td>goal tuple</td><td><InlineMath math="v_1"/>에서 agent 0: (0,1), (0,2). agent 1: (0,0), 이어서 goal에서 대기</td><td>goal tuple <InlineMath math="v_2"/>를 비용 4 + 2 + 1 = 7로 추가한다. 첫 해다</td></tr>
                        <tr><td>34</td><td>(0,2), (1,1)</td><td>root에서 agent 0: (0,1), (0,2). agent 1: (1,2), (1,1)</td><td><InlineMath math="v_6"/>을 root 아래에 비용 4로 추가한다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        반복 34에서 트리의 vertex는 6개이고 내림한 반지름은 <InlineMath math="r_6 = 3.69"/>다. goal tuple은{" "}
                        <InlineMath math="v_6"/>에서 joint 거리 <InlineMath math="\sqrt{2} \approx 1.41"/>에 있으므로 rewiring 후보가 된다.{" "}
                        <InlineMath math="v_6"/>에서 agent 1은 두 번 움직이면 되고 agent 0은 goal에서 비용 없이 기다린다.{" "}
                        <InlineMath math="v_6"/>을 거치는 비용은 4 + 2 = 6으로 7보다 작다. 그래서 goal tuple의 parent가{" "}
                        <InlineMath math="v_1"/>에서 <InlineMath math="v_6"/>으로 바뀌고 incumbent가 최적값이 된다. start부터 경로를 다시 찾지
                        않고도 해가 좋아졌다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<>
                    <p>
                        If the budget ends before the goal tuple becomes a vertex, the result is “no solution found within budget”, not
                        “unsolvable”. Two properties hold for every run. Every returned plan is valid, and pruning never discards a
                        better solution. A third concerns long runs: a first solution is found with probability tending to 1 if the
                        instance can be solved by moving one agent at a time. The proofs are below.
                    </p>
                    <p>
                        <strong>The cost can stop above the optimum.</strong> A joint state enters the tree at most once, and a sample
                        that leads to an existing vertex changes nothing. Parents are therefore revised only when a vertex is
                        inserted, which happens at most <InlineMath math="|V|^k"/> times. After the last insertion the cost is fixed. On a
                        5×5 grid with walls at (1,1), (1,3), (3,1) and (3,3), two agents exchange (0,0) → (4,4) and (0,4) → (4,0) at an
                        optimal cost of 16. With the default <InlineMath math="\gamma = 5"/> and seeds 1 to 10, two runs had reached 16
                        after 2,000 iterations and four after 20,000. The other six remained at 17 or 18. On the 2×3 grid of the example,{" "}
                        <InlineMath math="\gamma = 5"/> gave the optimum for all of 20 seeds, while with <InlineMath math="\gamma = 2"/> the radius
                        never reaches 2 and only 4 of 20 seeds did, with the same costs after 2,000 and 20,000 iterations.
                    </p>
                    <p>
                        A larger <InlineMath math="\gamma"/> gives more rewiring per insertion at a higher cost per iteration, since every
                        candidate requires a GREEDY call. The exponent of the radius is also under discussion in the continuous case. Solovey
                        et al. (2020) found a gap in the original optimality proof of RRT* and gave a corrected proof with{" "}
                        <InlineMath math="1/(d+1)"/> in place of <InlineMath math="1/d"/>, that is, with a larger radius.
                    </p>
                </>}
                ko={<>
                    <p>
                        goal tuple이 vertex가 되기 전에 budget이 끝나면 “budget 안에서 해를 찾지 못했다”는 뜻이지 “unsolvable”이라는
                        뜻이 아니다. 모든 실행에서 성립하는 성질이 둘 있다. 반환하는 계획은 항상 유효하고, pruning은 더 나은 해를 버리지
                        않는다. 세 번째 성질은 오래 실행할 때의 것이다. agent를 한 번에 한 대씩 움직여 풀 수 있는 instance라면 첫 해를
                        찾을 확률이 1로 수렴한다. 증명은 아래에 있다.
                    </p>
                    <p>
                        <strong>비용이 최적값보다 큰 곳에서 멈출 수 있다.</strong> joint 상태는 트리에 많아야 한 번 들어가고, 기존 vertex로
                        이어지는 sample은 아무것도 바꾸지 않는다. parent는 vertex를 넣을 때만 바뀌는데, 삽입은 많아야{" "}
                        <InlineMath math="|V|^k"/>번이다. 마지막 삽입 뒤에는 비용이 고정된다. (1,1), (1,3), (3,1), (3,3)이 벽인 5×5 격자에서
                        두 agent가 (0,0) → (4,4), (0,4) → (4,0)으로 갈 때 최적 비용은 16이다. 기본값 <InlineMath math="\gamma = 5"/>와 seed
                        1~10으로 실행하면 16에 도달한 것이 2,000번 반복 뒤에는 2개, 20,000번 뒤에는 4개였다. 나머지 6개는 17이나 18에
                        머물렀다. 예제의 2×3 격자에서는 <InlineMath math="\gamma = 5"/>일 때 seed 20개가 모두 최적값을 얻었다.{" "}
                        <InlineMath math="\gamma = 2"/>이면 반지름이 2에 이르지 못해 20개 중 4개만 최적값을 얻었고, 2,000번과 20,000번의
                        비용이 같았다.
                    </p>
                    <p>
                        <InlineMath math="\gamma"/>를 키우면 삽입할 때마다 rewiring을 더 많이 하지만, 후보마다 GREEDY를 호출하므로 반복당
                        계산도 늘어난다. 연속 공간에서도 반지름의 지수는 다시 검토되었다. Solovey et al. (2020)은 RRT*의 원래 최적성 증명에
                        빈틈이 있음을 보이고, <InlineMath math="1/d"/> 대신 <InlineMath math="1/(d+1)"/>을 쓰는, 즉 반지름이 더 큰 형태로
                        고친 증명을 제시했다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (when a first solution is found with probability tending to 1)", "정리 (첫 해를 찾을 확률이 1로 수렴하는 조건)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Suppose the instance has a solution in which only one agent moves per step, into a
                            cell that is empty at that moment. If <InlineMath math="p_{\text{goal}} < 1"/> and{" "}
                            <InlineMath math="c_{\max} \ge k"/>, the probability that the planner has found a solution
                            tends to 1 as the number of iterations grows.
                        </p>
                        <p>
                            <strong>Proof.</strong> Let <InlineMath math="s_0, s_1, \dots, s_m"/> be the joint states of such a solution, and
                            let <InlineMath math="s_j"/> be the first one that is not in the tree. Its predecessor{" "}
                            <InlineMath math="s_{j-1}"/> is in the tree at joint distance 1. With probability at least{" "}
                            <InlineMath math="(1 - p_{\text{goal}})/|V|^k"/> the next sample is <InlineMath math="s_j"/>. NEAREST then returns
                            a vertex <InlineMath math="x"/> at distance 1, since distinct joint states are never closer. A
                            distance of 1 means that <InlineMath math="x"/> and <InlineMath math="s_j"/> differ in one agent by one cell.
                            GREEDY moves this agent to its coordinate and lets the others wait. This step is collision-free, because{" "}
                            <InlineMath math="s_j"/> has no two agents in one cell and a single moving agent cannot swap. Before the first
                            solution nothing is pruned, so <InlineMath math="s_j"/> is added. Each of the at most{" "}
                            <InlineMath math="m"/> missing states is therefore added after a finite number of iterations with probability
                            1, and the last one is the goal tuple. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            The argument does not cover instances that require several agents to move at once, such as a rotation on a
                            fully occupied cycle.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 스텝마다 agent 한 대만, 그 순간 비어 있는 셀로 움직이는 해가 있다고 하자.{" "}
                            <InlineMath math="p_{\text{goal}} < 1"/>이고 <InlineMath math="c_{\max} \ge k"/>이면, 반복 횟수가 커질 때 해를
                            찾았을 확률이 1로 수렴한다.
                        </p>
                        <p>
                            <strong>증명.</strong> 그런 해의 joint 상태를 <InlineMath math="s_0, s_1, \dots, s_m"/>이라 하고, 아직 트리에
                            없는 첫 상태를 <InlineMath math="s_j"/>라 하자. 바로 앞의 <InlineMath math="s_{j-1}"/>은 joint 거리 1만큼 떨어져
                            트리에 있다. 다음 sample이 <InlineMath math="s_j"/>일 확률은 적어도{" "}
                            <InlineMath math="(1 - p_{\text{goal}})/|V|^k"/>다. 서로 다른 joint 상태의 거리는 1보다 작을 수 없으므로 이때
                            NEAREST는 거리 1인 vertex <InlineMath math="x"/>를 반환한다. 거리가 1이면 <InlineMath math="x"/>와{" "}
                            <InlineMath math="s_j"/>는 agent 하나의 위치가 한 칸 다를 뿐이다. GREEDY는 그 agent를 자기 좌표로 옮기고 나머지는
                            기다리게 한다. <InlineMath math="s_j"/>에서 두 agent가 한 셀에 있지 않고, 한 대만 움직이면 swap도 생기지
                            않으므로 이 스텝에는 충돌이 없다. 첫 해를 찾기 전에는 pruning이 없으므로 <InlineMath math="s_j"/>가 추가된다.
                            따라서 많아야 <InlineMath math="m"/>개인 빠진 상태가 확률 1로 유한 번의 반복 안에 하나씩 추가되고, 마지막
                            상태가 goal tuple이다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            모든 셀이 찬 cycle 위의 회전처럼 여러 agent가 동시에 움직여야만 풀리는 instance에는 이 논증이 적용되지 않는다.
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem (every returned plan is valid)", "정리 (반환하는 모든 계획은 유효하다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> The paths the planner returns are collision-free, and their cost is the
                            total number of steps the agents spend other than waiting at their own goals.
                        </p>
                        <p>
                            <strong>Proof.</strong> Every tree edge is a segment produced by GREEDY, which checks each step
                            before accepting it: no two agents enter one cell (vertex conflict) and no pair swaps cells (edge
                            conflict). Consecutive segments along a parent chain share a joint state, so their concatenation
                            is also a conflict-free joint path. Trimming removes the steps after an agent's last move. Those
                            are waits at its own goal with cost 0, so neither the cost nor the motion of the other agents
                            changes. The cost of the chain is the sum of its segment costs, and each segment charges 1 for
                            every step that is not a wait at the agent's own goal. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> planner가 반환하는 경로들은 충돌하지 않고, 그 비용은 agent들이 자기 goal에서
                            기다리는 스텝을 제외한 스텝 수의 합이다.
                        </p>
                        <p>
                            <strong>증명.</strong> 트리의 모든 edge는 GREEDY가 만든 구간이다. GREEDY는 스텝마다 두 agent가 한 셀에
                            들어가지 않는지(vertex conflict), 서로 셀을 맞바꾸지 않는지(edge conflict) 검사한 뒤 받아들인다. parent
                            chain에서 연속한 구간은 joint 상태 하나를 공유하므로, 이어 붙인 결과도 conflict-free한 joint 경로다. 각
                            agent의 마지막 이동 이후를 잘라내도 잘린 스텝은 자기 goal에서의 대기이고 비용이 0이다. 따라서 비용도 다른
                            agent의 움직임도 변하지 않는다. chain의 비용은 구간 비용의 합이고, 각 구간은 자기 goal에서의 대기가 아닌
                            스텝마다 1을 매긴다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem (pruning never discards a better solution)", "정리 (pruning은 더 나은 해를 버리지 않는다)")}>
                <T
                en={<>
                    <p>
                        <strong>Claim.</strong> Suppose the cost of a candidate vertex plus the distance lower bound exceeds the
                        incumbent. Then no solution that extends this candidate's path is as good as the incumbent.
                    </p>
                    <p>
                        <strong>Proof.</strong> Take any joint path from <InlineMath math="x_{\text{new}}"/> to the goal tuple.
                        Each step that changes the cell of agent <InlineMath math="i"/> costs 1 and moves it by one cell, so the
                        rest of the path costs at least{" "}
                        <InlineMath math="\sum_i \lVert x_{{\text{new}},i} - g_i \rVert"/>. Every solution that extends the path
                        to <InlineMath math="x_{\text{new}}"/> therefore costs at least{" "}
                        <InlineMath math="\mathrm{cost}(x_{\text{new}}) + d_{\text{joint}}(x_{\text{new}}, g)"/>. If this is
                        strictly greater than the incumbent, no such solution can match or beat it. If a cheaper path to the
                        same state is found later, the state is evaluated again with its lower cost. Before the first solution
                        the incumbent is infinite and nothing is pruned, so pruning cannot prevent a first solution either.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주장.</strong> 후보 vertex의 비용에 거리 하한을 더한 값이 incumbent를 넘으면, 그 후보의 경로를 연장해서
                        얻는 해 중에는 incumbent만큼 좋은 것이 없다.
                    </p>
                    <p>
                        <strong>증명.</strong> <InlineMath math="x_{\text{new}}"/>에서 goal tuple까지 가는 임의의 joint 경로를 생각한다.
                        agent <InlineMath math="i"/>의 셀을 바꾸는 스텝은 비용이 1이고 한 칸을 움직인다. 따라서 남은 경로의
                        비용은 최소 <InlineMath math="\sum_i \lVert x_{{\text{new}},i} - g_i \rVert"/>이다.{" "}
                        <InlineMath math="x_{\text{new}}"/>까지의 경로를 연장한 모든 해의 비용은 최소{" "}
                        <InlineMath math="\mathrm{cost}(x_{\text{new}}) + d_{\text{joint}}(x_{\text{new}}, g)"/>가 된다. 이 값이
                        incumbent보다 strict하게 크면 그런 해는 incumbent와 같거나 더 나을 수 없다. 나중에 같은 상태로 가는 더 싼 경로가
                        나오면 줄어든 비용으로 다시 평가한다. 첫 해를 찾기 전에는 incumbent가 무한대라 아무것도 버리지 않으므로, pruning
                        때문에 첫 해를 놓치는 일도 없다. <InlineMath math="\blacksquare"/>
                    </p>
                </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs the planner in your browser. The presets are the scenarios the search pages
                    solves optimally, so the solution quality can be compared directly. On <code>open01_cross</code> the
                    first iteration samples the goal tuple and GREEDY reaches it without a conflict. The run ends with two
                    tree nodes and cost 33, the same as the optimum of joint-space A*. On <code>maze01_two</code> the tree
                    grows to 700 joint states and the cost is 118, while the optimum is 66 (joint-space A* expands 10,344
                    states). Drag endpoints or add agents to see other cases. Each expansion marks one cell per agent at the
                    same time, because a joint state is being added. After the first solution, rewiring continues until the
                    budget ends.
                </p>}
                ko={<p>
                    아래 sandbox는 planner를 브라우저에서 직접 실행한다. preset은 search 섹션이 최적으로 푸는 시나리오들이라 해의
                    품질을 바로 비교할 수 있다. <code>open01_cross</code>에서는 첫 반복에서 goal tuple이 sample로 뽑히고 GREEDY가
                    충돌 없이 거기에 도달한다. 트리 node 2개, 비용 33으로 끝나며 joint-space A*의 최적값과 같다.{" "}
                    <code>maze01_two</code>에서는 트리가 joint 상태 700개까지 자라고 비용은 118이다. 최적값은 66이고 joint-space
                    A*는 상태 10,344개를 확장한다. endpoint를 끌거나 agent를 추가해 다른 경우도 볼 수 있다. 확장할 때마다 joint
                    상태 하나가 추가되므로 agent마다 셀이 하나씩 동시에 표시된다. 첫 해를 찾은 뒤에도 rewiring은 budget이 끝날 때까지
                    계속된다.
                </p>}
            />
            <Sandbox maxAgents={4} label={t(
                "Live MA-RRT* sandbox. Draw walls or drag endpoints and the planner re-runs. Each expansion marks one cell per agent at the same time, and rewiring keeps refining the path after the goal tuple is reached",
                "라이브 MA-RRT* sandbox. 벽을 그리거나 endpoint를 끌면 다시 계획하고 재생한다. 확장할 때마다 agent별 셀이 동시에 표시되고, goal tuple에 도달한 뒤에는 rewiring이 경로를 계속 다듬는다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The Python and C++ implementations have the same structure, and the sandbox above runs a TypeScript port
                    of them. Three things make the same seed produce the same tree in every language. The random number
                    generator is MINSTD Lehmer (<InlineMath math="s \leftarrow 16807 s \bmod (2^{31}-1)"/>), whose state
                    update is exact both in 64-bit integers and in JavaScript doubles. Distances are sums of correctly rounded
                    square roots of integers, which agree bit for bit. And <InlineMath math="r_n"/> is rounded down to a
                    multiple of 1/64, because log and pow may differ in the last bit between math libraries. Ties are always
                    broken by the fixed neighbor order or by the lowest insertion index.
                </p>}
                ko={<p>
                    Python과 C++ 구현은 구조가 같고, 위 sandbox는 이를 TypeScript로 옮긴 엔진을 실행한다. 같은 seed에서 언어와
                    상관없이 같은 트리가 나오도록 세 가지를 맞췄다. 난수 생성기는 MINSTD Lehmer(<InlineMath math="s \leftarrow 16807 s \bmod (2^{31}-1)"/>)이고,
                    상태 갱신은 64-bit 정수와 JavaScript double 모두에서 오차가 없다. 거리는 정수의 제곱근을 올바르게 반올림해 더한
                    값이라 비트 단위로 일치한다. log와 pow는 수학 라이브러리마다 마지막 비트가 다를 수 있으므로{" "}
                    <InlineMath math="r_n"/>은 1/64의 배수로 내림한다. 동률은 항상 고정된 이웃 순서나 가장 낮은 삽입 index로 정한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/sampling/ma_rrt_star.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/sampling/ma_rrt_star.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/sampling/ma_rrt_star.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/sampling/ma_rrt_star.hpp`,
                            },
                            {
                                name: "cpp/src/sampling/ma_rrt_star.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/sampling/ma_rrt_star.cpp`,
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
                MA-RRT* was presented by Čáp, Novák, Vokřínek and Pěchouček as an extended abstract at AAMAS 2013. The
                shrinking neighbor radius, rewiring and the proof of asymptotic optimality come from Karaman and Frazzoli's RRT*.
            </p>} ko={<p>
                MA-RRT*는 Čáp, Novák, Vokřínek, Pěchouček이 AAMAS 2013에서 extended abstract로 발표했다. 점점 줄어드는 이웃 반지름,
                rewiring, asymptotic optimality 증명은 Karaman과 Frazzoli의 RRT*에서 왔다.
            </p>} />
            <ol>
                <li>
                    M. Čáp, P. Novák, J. Vokřínek, M. Pěchouček,{" "}
                    <a href="https://doi.org/10.5555/2484920.2485174" target="_blank" rel="noopener noreferrer">
                        <em>Multi-agent RRT*: sampling-based cooperative pathfinding</em>
                    </a>,
                    AAMAS, 2013. arXiv:1302.2828.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank" rel="noopener noreferrer">
                        <em>Sampling-based algorithms for optimal motion planning</em>
                    </a>,
                    International Journal of Robotics Research, 2011.
                </li>
                <li>
                    K. Solovey, L. Janson, E. Schmerling, E. Frazzoli, M. Pavone,{" "}
                    <a href="https://arxiv.org/abs/1909.09688" target="_blank" rel="noopener noreferrer">
                        <em>Revisiting the Asymptotic Optimality of RRT*</em>
                    </a>,
                    ICRA, 2020. arXiv:1909.09688.
                </li>
            </ol>
        </>
    )
}

export default MaRrtStar
