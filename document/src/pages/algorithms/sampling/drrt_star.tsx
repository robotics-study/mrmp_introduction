import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runDrrtStar} from "../../../libs/algorithms/drrt_star";
import {cellToWorld, GridMap} from "../../../libs/grid";
import {Cell, Point, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/sampling/drrt_star.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/sampling/drrt_star.hpp?raw";
import cppImpl from "../../../../../cpp/src/sampling/drrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 파라미터는 저장소의 configs/sampling/drrt_star.yaml
// 기본값과 동일: seed 42, robot당 120 rejection sample, radius bound의 eta 2.0,
// goal bias 0.1, expansion budget 2500. disc 반지름도 시나리오와 같은 0.2 (핸들 드래그의
// 셀 스냅은 그대로고, runLive가 cellToWorld로 세계 좌표로 바꾼다 — 데모/parity와 동일한 좌표계).
const RADIUS = 0.2

const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runDrrtStar(
        map,
        tasks.map(([s, g]) => [cellToWorld(map, s), cellToWorld(map, g)] as [Point, Point]),
        tasks.map(() => RADIUS),
        {seed: 42, samples_per_robot: 120, eta: 2.0, goal_sample_rate: 0.1, max_iterations: 2500},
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

const DrrtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    dRRT is probabilistically complete but gives no guarantee on path quality. Its authors left
                    asymptotic optimality as future work, and dRRT* by Shome, Solovey, Dobson, Halperin and Bekris
                    fills that gap. There are two changes. First, the individual roadmaps switch from{" "}
                    <em>k</em>-nearest neighbors to a connection radius <InlineMath math="r(n)"/> set by the sample count,
                    so that the optimality theorem applies. Second, the tree search switches from oracle growth plus a
                    local connector to RRT*-style rewiring. Every joint vertex carries a cost-to-come and changes its
                    parent when a lower-cost one appears, and branch-and-bound rejects any expansion that cannot beat the
                    best solution so far (the incumbent). Adjacency lists now include self-loops, so a tensor edge may
                    move only some of the robots while the others wait. The priority-DAG connector of dRRT is no longer
                    needed, and the goal tuple is reached by tree search alone. The oracle is replaced by{" "}
                    <InlineMath math="I_d"/>. For a goal-biased sample, every robot picks the neighbor with the smallest
                    shortest-path length to its own goal. For any other sample, each robot picks a uniformly random
                    neighbor.
                </p>}
                ko={<p>
                    dRRT는 probabilistically complete이지만 경로 품질은 보장하지 않는다. 저자들은 asymptotic optimality를
                    future work로 남겼고, Shome, Solovey, Dobson, Halperin, Bekris의 dRRT*가 이를 해결한다. 바뀐 점은 둘이다.
                    첫째, 개별 roadmap을 <InlineMath math="k"/>-nearest neighbors 대신 sample 수로 정해지는 connection radius{" "}
                    <InlineMath math="r(n)"/>으로 연결한다. 그래야 최적성 정리를 적용할 수 있다. 둘째, tree 탐색이 oracle
                    확장과 local connector에서 RRT*식 rewiring으로 바뀐다. 모든 joint vertex는 cost-to-come을 갖고, 더 싼
                    parent가 나타나면 parent를 바꾼다. branch-and-bound는 지금까지 찾은 최선의 해(incumbent)보다 나을 수 없는
                    확장을 거부한다. 인접 목록에 self-loop이 들어가므로 tensor edge에서 일부 robot만 움직이고 나머지는 기다릴
                    수 있다. 그래서 dRRT의 priority-DAG connector가 필요 없고, goal tuple에는 tree 탐색만으로 도달한다.
                    oracle은 <InlineMath math="I_d"/>로 바뀐다. goal-biased sample이면 모든 robot이 자기 goal까지의 최단경로
                    길이가 가장 짧은 이웃을 고르고, 아니면 각자 이웃 중 하나를 균일하게 무작위로 고른다.
                </p>}
            />

            <h2>{t("Asymptotic Optimality on the Implicit Roadmap", "Implicit roadmap에서의 asymptotic optimality")}</h2>
            <T
                en={<>
                    <p>
                        dRRT falls short of optimality for two reasons. Its tree never revises a path once it is found,
                        and a roadmap with a fixed <InlineMath math="k"/>-nearest neighbor connection does not converge to optimal
                        paths however many samples are added. The roadmap is fixed with the PRM* radius. Robot{" "}
                        <InlineMath math="i"/>'s roadmap <InlineMath math="G_i = (V_i, E_i)"/> now connects every pair of
                        vertices closer than <InlineMath math="r(n)"/>, where <InlineMath math="n"/> is the number of
                        rejection samples per robot. Theorem 1 of the paper gives the lower bound on this radius.
                    </p>
                    <BlockMath math="r(n) \ge r^*(n) = \gamma \left(\frac{\log n}{n}\right)^{1/d}, \qquad \gamma = 2(1+\eta) \left(\frac{1}{d}\right)^{1/d} \left(\frac{\mu(C_f)}{\zeta_d}\right)^{1/d}"/>
                    <p>
                        Here <InlineMath math="\eta > 0"/> is any constant, <InlineMath math="\mu(C_f)"/> is the measure of
                        the free space (the area of the free cells on the raster map), and <InlineMath math="\zeta_d"/> is
                        the volume of the unit ball. In the plane <InlineMath math="d = 2"/> and{" "}
                        <InlineMath math="\zeta_2 = \pi"/>, so{" "}
                        <InlineMath math="\gamma = 2(1+\eta) \sqrt{\mu(C_f)/(2\pi)}"/>. The implementation uses this lower bound
                        as its radius, with <InlineMath math="\eta = 2"/> by default. An edge exists if the two vertices are strictly closer than the radius and the swept disc stays clear.
                    </p>
                    <p>
                        The second change is in the search. Every joint vertex carries a cost-to-come{" "}
                        <InlineMath math="c(v)"/>, the sum of per-robot arc lengths along the tree path,{" "}
                        <InlineMath math="\sum_i \|\sigma_i\|"/>. This is one of the three cost functions considered in the
                        paper. The others are the maximum <InlineMath math="\max_i \|\sigma_i\|"/> and the Euclidean arc
                        length of the composite path. A vertex is re-parented when that lowers its cost, and expansions that
                        cannot beat the incumbent are rejected. The tensor structure also supplies a heuristic for the
                        search:
                    </p>
                    <BlockMath math="H_i(v) = \text{shortest-path length on } G_i \text{ from } v \text{ to } t_i"/>
                    <p>
                        <InlineMath math="H_i"/> is computed once per robot by running Dijkstra from the goal vertex. (The
                        paper suggests Johnson's algorithm for all pairs, but only distances to the goal are used here.)
                        For a goal-biased sample, every robot moves to the neighbor that minimizes{" "}
                        <InlineMath math="H_i"/>. Otherwise each robot moves to a uniformly random neighbor. The neighbor
                        set <InlineMath math="\mathrm{Adj}(v_i, G_i)"/> includes <InlineMath math="v_i"/> itself, which the
                        paper explains with “this ensures that it is possible for a robot to stay static during an edge
                        expansion”. Waiting is therefore an ordinary graph edge, and dRRT's local connector and priority
                        DAG are not needed. When a newly generated node has a smaller <InlineMath math="H"/> than its
                        parent, the next expansion continues from that node toward the goal. The paper calls this greedy
                        child propagation.
                    </p>
                    <Terms items={[
                        ["r(n)", <>the connection radius used in the implementation, <InlineMath math="2(1+\eta) \sqrt{\mu(C_f) \log n / (2\pi n)}"/> at <InlineMath math="d=2,\ \zeta_2=\pi"/>. An edge exists if the pair is strictly closer than this and the swept disc stays clear</>],
                        ["c(v)", <>cost-to-come: the sum of per-robot arc lengths along the tree path root → v. Edge weight is <InlineMath math="w(u,v) = \sum_i \|v_i - u_i\|"/>. Re-parenting requires strict improvement and recomputes the costs of the moved subtree</>],
                        ["H_i(v)", <>the heuristic: shortest-path length on robot i's own roadmap from v to that robot's goal vertex, precomputed by Dijkstra. It is <InlineMath math="+\infty"/> when the goal is unreachable</>],
                        ["I_d", <>the informed oracle. If the sample coordinate equals the robot's goal, it picks the neighbor with the smallest H (ties → lowest index). Otherwise it picks a neighbor uniformly at random, and waiting is one of the choices</>],
                        ["\\mathrm{Adj}(v_i, G_i)", <>the neighbor list <em>including <InlineMath math="v_i"/> itself</em>. Because of this self-loop a tensor edge may move only some of the robots</>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        dRRT가 최적이 되지 못하는 이유는 둘이다. 트리가 한번 찾은 경로를 고치지 않고, <InlineMath math="k"/>를
                        고정한 <InlineMath math="k"/>-nearest roadmap은 sample을 아무리 늘려도 최적 경로로 수렴하지 않는다.
                        roadmap 쪽은 PRM* radius로 해결한다. robot <InlineMath math="i"/>의 roadmap{" "}
                        <InlineMath math="G_i = (V_i, E_i)"/>는 이제 거리가 <InlineMath math="r(n)"/>보다 가까운 모든 vertex 쌍을
                        연결한다. <InlineMath math="n"/>은 robot당 rejection sample 수다. 이 radius의 하한은 논문의 Theorem 1이
                        준다.
                    </p>
                    <BlockMath math="r(n) \ge r^*(n) = \gamma \left(\frac{\log n}{n}\right)^{1/d}, \qquad \gamma = 2(1+\eta) \left(\frac{1}{d}\right)^{1/d} \left(\frac{\mu(C_f)}{\zeta_d}\right)^{1/d}"/>
                    <p>
                        <InlineMath math="\eta > 0"/>는 임의의 상수이고, <InlineMath math="\mu(C_f)"/>는 free space의
                        measure(raster 맵에서는 free 셀의 넓이), <InlineMath math="\zeta_d"/>는 단위 공의 부피다. 평면에서는{" "}
                        <InlineMath math="d = 2"/>, <InlineMath math="\zeta_2 = \pi"/>이므로{" "}
                        <InlineMath math="\gamma = 2(1+\eta) \sqrt{\mu(C_f)/(2\pi)}"/>가 된다. 구현은 이 하한을 그대로 radius로
                        쓰고, 기본값은 <InlineMath math="\eta = 2"/>다. edge는 두 vertex의
                        거리가 radius보다 strict하게 작고 disc가 쓸고 지나가는 영역이 비어 있을 때 존재한다.
                    </p>
                    <p>
                        두 번째 변화는 탐색에 있다. 모든 joint vertex는 cost-to-come <InlineMath math="c(v)"/>를 갖는다. 이 값은
                        트리 경로를 따라 잰 robot별 arc length의 합 <InlineMath math="\sum_i \|\sigma_i\|"/>이고, 논문이 다루는 세
                        비용 함수 중 하나다. 나머지 둘은 최댓값 <InlineMath math="\max_i \|\sigma_i\|"/>와 composite 경로의
                        Euclidean arc length다. vertex는 비용이 줄어들면 parent를 바꾸고, incumbent보다 나을 수 없는 확장은
                        거부된다. 탐색에 쓸 heuristic도 tensor 구조에서 얻을 수 있다.
                    </p>
                    <BlockMath math="H_i(v) = \text{shortest-path length on } G_i \text{ from } v \text{ to } t_i"/>
                    <p>
                        <InlineMath math="H_i"/>는 robot마다 goal vertex에서 Dijkstra를 한 번 돌려 미리 계산한다. (논문은 모든
                        쌍에 대해 Johnson 알고리즘을 제안하지만 여기서는 goal까지의 거리만 쓴다.) goal-biased sample이면 모든
                        robot이 <InlineMath math="H_i"/>가 가장 작은 이웃으로 이동하고, 아니면 각 robot이 이웃 중 하나를 균일하게
                        무작위로 고른다. 이웃 집합 <InlineMath math="\mathrm{Adj}(v_i, G_i)"/>에는 <InlineMath math="v_i"/> 자신도
                        들어간다. 논문은 그 이유를 “this ensures that it is possible for a robot to stay static during an edge
                        expansion”이라고 설명한다. 따라서 대기도 평범한 graph edge이고, dRRT의 local connector와 priority DAG는
                        필요하지 않다. 새로 생성된 node의 <InlineMath math="H"/>가 parent보다 작으면 다음 확장은 그 node에서
                        goal 쪽으로 이어진다. 논문은 이를 greedy child propagation이라고 부른다.
                    </p>
                    <Terms items={[
                        ["r(n)", <>구현에서 쓰는 connection radius. <InlineMath math="d=2,\ \zeta_2=\pi"/>에서 <InlineMath math="2(1+\eta) \sqrt{\mu(C_f) \log n / (2\pi n)}"/>이다. 두 vertex의 거리가 이보다 strict하게 작고 disc가 쓸고 지나가는 영역이 비어 있으면 edge가 존재한다</>],
                        ["c(v)", <>cost-to-come. 트리 경로 root → v를 따라 잰 robot별 arc length의 합이다. edge weight은 <InlineMath math="w(u,v) = \sum_i \|v_i - u_i\|"/>이다. 비용이 strict하게 줄어들 때만 parent를 바꾸고, 옮겨진 subtree의 비용을 다시 계산한다</>],
                        ["H_i(v)", <>heuristic. robot i의 roadmap에서 v부터 그 robot의 goal vertex까지의 최단경로 길이로, Dijkstra로 미리 계산한다. goal에 도달할 수 없으면 <InlineMath math="+\infty"/>다</>],
                        ["I_d", <>informed oracle. sample 좌표가 그 robot의 goal과 같으면 H가 가장 작은 이웃을 고른다(동률은 낮은 index). 아니면 이웃 중 하나를 균일하게 무작위로 고르고, 대기도 선택지에 들어간다</>],
                        ["\\mathrm{Adj}(v_i, G_i)", <><InlineMath math="v_i"/> <em>자신을 포함한</em> 이웃 목록. 이 self-loop 덕분에 tensor edge에서 일부 robot만 움직일 수 있다</>],
                    ]}/>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Probabilistically complete and asymptotically optimal.</strong> The paper proves this in
                            two parts. Theorem 1 says that if the connection radius satisfies{" "}
                            <InlineMath math="r(n) \ge r^*(n)"/>, the implicit tensor roadmap{" "}
                            <InlineMath math="\hat{G}"/> contains, with probability tending to one, paths whose cost
                            approaches the robust optimum. Theorem 2 says that the online tree search eventually finds the
                            shortest path on that graph. The proof uses an absorbing Markov chain, since each step along the
                            optimal path has a positive probability of being sampled. Together, with{" "}
                            <InlineMath math="n"/> samples and <InlineMath math="m"/> iterations,{" "}
                            <InlineMath math="\lim_{n,m \to \infty} \Pr[\mathrm{cost}(\Sigma(n,m)) \le (1+\epsilon) c^*] = 1"/>.
                            Running out of budget means “no solution found within budget”, not “unsolvable”. As in dRRT, two
                            cases are reported as unsolvable before planning starts: a start or goal disc that overlaps an
                            obstacle cell, and two start discs or two goal discs that overlap each other. A start that
                            overlaps another robot's goal is allowed, since the first robot can leave before the other
                            arrives.
                        </li>
                        <li>
                            <strong>Anytime.</strong> The loop does not stop at the first solution. Every iteration grows and
                            rewires the tree, and branch-and-bound rejects candidates whose cost exceeds the incumbent. The
                            solution at iteration 20 is therefore never worse than the one at iteration 10. The returned path
                            is the best one found within the budget, and it converges to the optimum of{" "}
                            <InlineMath math="\hat{G}"/>. The paper checks for a solution once every{" "}
                            <InlineMath math="n_{it}"/> expansions; here <InlineMath math="n_{it} = 1"/>.
                        </li>
                        <li>
                            <strong>Cost is measured by arc length.</strong> A composite trajectory{" "}
                            <InlineMath math="\Sigma = (\sigma_1, \dots, \sigma_m)"/> for <InlineMath math="m"/> robots is
                            scored by the sum of arc lengths <InlineMath math="\sum_i \|\sigma_i\|"/> and by the maximum arc
                            length <InlineMath math="\max_i \|\sigma_i\|"/>. Neither depends on how fast the robots move along
                            their paths, so the ticks in the replay carry no cost. The optimum in the theorems is the{" "}
                            <em>robust</em> optimum <InlineMath math="c^*"/>, the infimum of the costs of collision-free paths
                            that keep some fixed clearance <InlineMath math="\delta > 0"/>. The clearance is needed because
                            sampled paths only approximate the optimal one and must stay collision-free under that deviation.
                        </li>
                        <li>
                            <strong>Implementation choices.</strong> The sample count <InlineMath math="n"/>,{" "}
                            <InlineMath math="\eta"/>, the goal-bias rate and the iteration budget are parameters. Every tie
                            goes to the lower insertion index, so the same seed always gives the same tree. The paper also
                            uses focused random sampling (Gammell et al., 2015) once a solution is found. This implementation
                            leaves it out and uses only uniform samples with branch-and-bound.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>Probabilistically complete이고 asymptotically optimal이다.</strong> 논문은 이를 두 부분으로
                            증명한다. Theorem 1에 따르면 connection radius가 <InlineMath math="r(n) \ge r^*(n)"/>을 만족할 때,
                            implicit tensor roadmap <InlineMath math="\hat{G}"/>는 비용이 robust optimum에 접근하는 경로를 1로
                            수렴하는 확률로 포함한다. Theorem 2에 따르면 online tree 탐색은 그 graph의 최단 경로를 결국 찾는다.
                            최적 경로의 각 단계가 sample로 뽑힐 확률이 양수이므로 absorbing Markov chain으로 증명한다. sample 수를{" "}
                            <InlineMath math="n"/>, 반복 횟수를 <InlineMath math="m"/>이라 하면 둘을 합쳐{" "}
                            <InlineMath math="\lim_{n,m \to \infty} \Pr[\mathrm{cost}(\Sigma(n,m)) \le (1+\epsilon) c^*] = 1"/>을
                            얻는다. budget 소진은 “budget 안에서 해를 찾지 못했다”는 뜻이지 “unsolvable”이라는 뜻이 아니다. 계획을
                            시작하기 전에 불가능으로 판정하는 경우는 dRRT와 같이 둘이다. start나 goal의 disc가 obstacle 셀과 겹치는
                            경우, 그리고 start끼리 또는 goal끼리 disc가 겹치는 경우다. 한 robot의 start가 다른 robot의 goal과 겹치는
                            것은 허용한다. 먼저 있던 robot이 상대가 도착하기 전에 떠날 수 있기 때문이다.
                        </li>
                        <li>
                            <strong>Anytime이다.</strong> 루프는 첫 해를 찾아도 멈추지 않는다. 반복마다 트리를 키우고 rewire하며,
                            branch-and-bound는 비용이 incumbent를 넘는 candidate를 거부한다. 따라서 20번째 반복의 해는 10번째 반복의
                            해보다 나쁘지 않다. 반환하는 경로는 budget 안에서 찾은 최선이고 <InlineMath math="\hat{G}"/>의 optimum으로
                            수렴한다. 논문은 확장 <InlineMath math="n_{it}"/>번마다 해가 있는지 확인하는데, 여기서는{" "}
                            <InlineMath math="n_{it} = 1"/>이다.
                        </li>
                        <li>
                            <strong>비용은 arc length로 잰다.</strong> robot <InlineMath math="m"/>대의 composite trajectory{" "}
                            <InlineMath math="\Sigma = (\sigma_1, \dots, \sigma_m)"/>은 arc length의 합{" "}
                            <InlineMath math="\sum_i \|\sigma_i\|"/>과 최대 arc length <InlineMath math="\max_i \|\sigma_i\|"/>로
                            평가한다. 둘 다 경로를 따라 움직이는 속도와 무관하므로 재생 화면의 tick은 비용과 관계가 없다. 정리에서
                            말하는 optimum은 <em>robust</em> optimum <InlineMath math="c^*"/>다. 어떤 고정된 clearance{" "}
                            <InlineMath math="\delta > 0"/>를 유지하는 collision-free 경로들의 비용의 infimum이다. sample로 만든 경로는
                            최적 경로를 근사할 뿐이므로, 그만큼 벗어나도 충돌하지 않으려면 이런 여유가 있어야 한다.
                        </li>
                        <li>
                            <strong>구현에서 정한 것들.</strong> sample 수 <InlineMath math="n"/>, <InlineMath math="\eta"/>, goal
                            bias 비율, 반복 budget은 파라미터다. 모든 동률은 낮은 삽입 index로 정하므로 seed가 같으면 트리도 같다.
                            논문은 해를 찾은 뒤 focused random sampling(Gammell et al., 2015)도 사용한다. 이 구현에서는 이를 빼고 균일
                            sample과 branch-and-bound만 쓴다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm is a single loop with two precomputed structures per robot: a roadmap connected by the
                    radius above, and a table of heuristic values. The rest is RRT* on the implicit tensor graph, with
                    rewiring, branch-and-bound and goal biasing. The steps below also fix details the paper leaves open,
                    such as how ties break. All random numbers come from one stream set by the seed. Roadmap samples are
                    drawn first (agent 0's points, then agent 1's), followed by the tree's joint samples. A greedy iteration
                    draws no random numbers.
                </p>}
                ko={<p>
                    알고리즘은 루프 하나이고, robot마다 두 가지를 미리 계산해 둔다. 위의 radius로 연결한 roadmap과 heuristic 값의
                    표다. 나머지는 implicit tensor graph 위의 RRT*이고 rewiring, branch-and-bound, goal biasing을 쓴다. 동률 처리처럼
                    논문이 정해 두지 않은 세부 사항도 아래 단계에서 정했다. 난수는 seed로 정해지는 하나의 stream에서 나온다. roadmap
                    sample을 먼저 뽑고(agent 0의 점들, 그다음 agent 1의 점들) 이어서 트리의 joint sample을 뽑는다. greedy 반복에서는
                    난수를 뽑지 않는다.
                </p>}
            />
            <Pseudocode code={`# G_i: V_i = [s_i, t_i] then n rejection samples over the extent; an edge iff    # 1
#        dist < r(n) (strict) and the swept disc stays clear from the             #
#        earlier-inserted endpoint. Adjacency ascending INCLUDING self-loop.       #
H_i ← shortest-path lengths on G_i to t_i by Dijkstra (+inf unreachable);         # 2
T ← root S = (0, ..., 0), c(root) = 0; incumbent ← ∞; V_last ← S
for iteration = 1 .. max_iterations:                                              # 3
    V_last = ∅ → exploration: one bias draw decides. Unbiased sample draws         # 4
        per-agent coords x-then-y, then each robot picks a uniform neighbor of
        its current vertex; V_near ← NEAREST tree node by concatenated Euclidean
        (strict <, earliest insertion wins ties). V_last ≠ ∅ → greedy: q_rand IS
        the goal tuple, V_near ← V_last itself, and NOTHING is drawn that iteration.
    I_d per robot ascending: exact goal equality switches to argmin H over Adj     # 5
        (strict < keeps lowest index; an all-inf neighbourhood resolves lowest too);
        otherwise a uniform random neighbor pick int(u · |Adj_i|).
    N ← Adj(V_new, G_hat) ∩ T scanned in ascending insertion order. A candidate    # 6
        edge is valid iff every pair's moving-pair distance ≥ r_i + r_j (a
        motionless robot contributes its point against the mover's segment).
    V_best ← argmin over VALID candidates of c(U) + w(U, V_new), strict < so       # 7
        earliest-inserted wins exact ties. No valid candidate → refuse.
        best_cost > incumbent (strict) → refuse (branch-and-bound).
    V_new ∉ T: append under V_best. V_new ∈ T: re-parent iff STRICTLY cheaper,     # 8
        moved subtree's costs recomputed top-down; then every U ∈ N is re-parented
        under V_new when that strictly improves c(U).
    promotion: inserted AND H(V_new) < H(parent) → next V_last ← V_new;            # 9
        anything else resets V_last ← ∅. Re-expanding an existing state never
        promotes, so greedy mode ends once the goal tuple is in T.
    Connect to Target every iteration: the goal tuple is a tree node or the        # 10
        solution does not exist yet; chain root → goal concatenated per agent,
        trimmed after each robot's last move.`}
    />
            <T
                en={<ol>
                    <li>Build the individual roadmaps once, before the tree. Vertices are inserted in the order start, goal,
                        then <InlineMath math="n"/> rejection samples, which are uniform draws over the map extent kept only
                        where the disc is free. An edge connects a pair when their distance is strictly below{" "}
                        <InlineMath math="r(n)"/> and the swept-disc check passes. Adjacency lists are in ascending index
                        order and include the self-loop, so a robot can wait at any vertex.</li>
                    <li>Run Dijkstra once per robot from its goal vertex to get <InlineMath math="H_i"/>. The tree starts
                        from the root tuple (every robot at its own vertex 0) with cost 0, and the incumbent cost is
                        infinite. Since <InlineMath math="V_{last} \leftarrow S"/>, the first expansion is already
                        greedy.</li>
                    <li>The loop runs for a fixed number of iterations and does not stop when a solution is found.</li>
                    <li>When <InlineMath math="V_{last}"/> is empty, the iteration explores. One random draw decides the goal
                        bias. Below the goal-sample rate, the joint sample is the goal tuple itself. Otherwise the
                        coordinates of each agent are drawn, and later each robot draws its random neighbor.{" "}
                        <InlineMath math="V_{near}"/> is the tree node nearest to the sample by Euclidean distance over the
                        concatenated coordinates, with ties going to the earliest insertion. When{" "}
                        <InlineMath math="V_{last}"/> is not empty, the iteration is greedy: the sample is the goal tuple and{" "}
                        <InlineMath math="V_{near}"/> is <InlineMath math="V_{last}"/>.</li>
                    <li>The oracle picks one neighbor per robot. If the robot's sample coordinate equals its goal, it takes
                        the neighbor with the smallest <InlineMath math="H_i"/>, with ties going to the lowest index. If all
                        neighbors have infinite <InlineMath math="H_i"/>, that is also a tie. Otherwise it takes a uniformly
                        random neighbor. The picks together form the candidate joint state{" "}
                        <InlineMath math="V_{new}"/>.</li>
                    <li>The candidate parents are the tree nodes adjacent to <InlineMath math="V_{new}"/> on the implicit
                        graph. A candidate edge must be collision-free, so every pair must stay at distance{" "}
                        <InlineMath math="r_i + r_j"/> or more during the motion. A robot that does not move is treated as a
                        fixed point.</li>
                    <li><InlineMath math="V_{best}"/> is the valid candidate with the smallest{" "}
                        <InlineMath math="c(U) + w(U, V_{new})"/>, with ties going to the earliest insertion. The expansion is
                        rejected if there is no valid candidate, or if this cost is strictly above the incumbent
                        (branch-and-bound).</li>
                    <li>A new state is added under <InlineMath math="V_{best}"/>. A state already in the tree changes its
                        parent only if the cost strictly decreases, and then the costs of its subtree are recomputed. The
                        rewiring pass visits every tree neighbor of <InlineMath math="V_{new}"/> and moves it under{" "}
                        <InlineMath math="V_{new}"/> when that strictly lowers its cost, as in RRT*. No cycle can form. By the
                        triangle inequality, going through a descendant never makes an ancestor cheaper.</li>
                    <li>A node becomes the next <InlineMath math="V_{last}"/> only if it was added in this iteration and its{" "}
                        <InlineMath math="H"/> is smaller than its parent's. In every other case{" "}
                        <InlineMath math="V_{last} \leftarrow \varnothing"/>. Once the goal tuple is in the tree, greedy steps
                        only reach existing states, so the search returns to exploration and keeps improving the
                        solution.</li>
                    <li>At the end of each iteration, the loop checks whether the goal tuple is in the tree with a cost below
                        the incumbent. If so, the tree path root → goal becomes the new solution. Each agent's waypoint list
                        is trimmed after its last move, which does not change the arc length. The reported metrics are the sum
                        and the maximum of the per-agent arc lengths.</li>
                </ol>}
                ko={<ol>
                    <li>개별 roadmap은 트리를 만들기 전에 한 번 만든다. vertex는 start, goal, rejection sample{" "}
                        <InlineMath math="n"/>개 순으로 넣는다. sample은 맵 전체 범위에서 균일하게 뽑고 disc가 free인 것만 남긴다.
                        두 vertex의 거리가 <InlineMath math="r(n)"/>보다 strict하게 작고 disc가 쓸고 지나가는 영역이 비어 있으면 edge로
                        연결한다. 인접 목록은 index 오름차순이고 self-loop을 포함하므로 어느 vertex에서든 기다릴 수 있다.</li>
                    <li>robot마다 goal vertex에서 Dijkstra를 한 번 돌려 <InlineMath math="H_i"/>를 구한다. 트리는 root tuple(모든
                        robot이 자기 vertex 0)에서 비용 0으로 시작하고 incumbent 비용은 무한대다.{" "}
                        <InlineMath math="V_{last} \leftarrow S"/>이므로 첫 확장부터 greedy다.</li>
                    <li>루프는 정해진 횟수만큼 반복하고, 해를 찾아도 멈추지 않는다.</li>
                    <li><InlineMath math="V_{last}"/>가 비어 있으면 exploration이다. 먼저 난수 하나로 goal bias를 정한다. 값이
                        goal-sample rate보다 작으면 goal tuple을 joint sample로 쓴다. 아니면 agent별 좌표를 뽑고, 이후 각 robot이
                        무작위 이웃을 뽑는다. <InlineMath math="V_{near}"/>는 좌표를 이어 붙인 벡터의 Euclidean 거리로 sample에 가장
                        가까운 tree node이고, 동률이면 먼저 삽입된 것을 고른다. <InlineMath math="V_{last}"/>가 비어 있지 않으면
                        greedy다. sample은 goal tuple이고 <InlineMath math="V_{near}"/>는 <InlineMath math="V_{last}"/>다.</li>
                    <li>Oracle은 robot마다 이웃을 하나 고른다. sample 좌표가 그 robot의 goal과 같으면 <InlineMath math="H_i"/>가 가장
                        작은 이웃을 고르고, 동률이면 index가 낮은 쪽을 고른다. 모든 이웃의 <InlineMath math="H_i"/>가 무한대인 경우도
                        동률로 처리한다. 좌표가 goal과 다르면 이웃 중 하나를 균일하게 무작위로 고른다. 이렇게 고른 vertex를 모은 것이
                        candidate joint state <InlineMath math="V_{new}"/>다.</li>
                    <li>parent 후보는 implicit graph에서 <InlineMath math="V_{new}"/>와 인접한 tree node들이다. 후보 edge는
                        collision-free여야 하므로, 이동하는 동안 모든 pair의 거리가 <InlineMath math="r_i + r_j"/> 이상이어야 한다.
                        움직이지 않는 robot은 고정된 점으로 다룬다.</li>
                    <li><InlineMath math="V_{best}"/>는 유효한 후보 중 <InlineMath math="c(U) + w(U, V_{new})"/>가 가장 작은 것이고,
                        동률이면 먼저 삽입된 것을 고른다. 유효한 후보가 없거나 이 비용이 incumbent보다 strict하게 크면 확장을
                        거부한다. 뒤의 경우가 branch-and-bound다.</li>
                    <li>새로운 state는 <InlineMath math="V_{best}"/> 아래에 추가한다. 이미 트리에 있는 state는 비용이 strict하게 줄어들
                        때만 parent를 바꾸고, 그때 subtree의 비용을 다시 계산한다. 이어지는 rewiring은 RRT*와 같다.{" "}
                        <InlineMath math="V_{new}"/>의 tree 이웃을 모두 확인하면서, <InlineMath math="V_{new}"/> 아래로 옮겼을 때 비용이
                        strict하게 줄어드는 이웃을 옮긴다. 삼각부등식에 의해 자손을 거친다고 조상의 비용이 줄어들 수는 없으므로
                        cycle은 생기지 않는다.</li>
                    <li>이번 반복에서 새로 추가되었고 <InlineMath math="H"/>가 parent보다 작은 node만 다음{" "}
                        <InlineMath math="V_{last}"/>가 된다. 그 밖의 경우에는{" "}
                        <InlineMath math="V_{last} \leftarrow \varnothing"/>이다. goal tuple이 트리에 들어온 뒤에는 greedy 단계가 이미
                        있는 state에 도달하므로, 탐색은 exploration으로 돌아가 해를 계속 개선한다.</li>
                    <li>반복이 끝날 때마다 goal tuple이 incumbent보다 작은 비용으로 트리에 있는지 확인한다. 그렇다면 트리 경로 root
                        → goal이 새로운 해가 된다. agent별 waypoint 목록은 마지막 이동 이후를 잘라내며, 이때 arc length는 변하지
                        않는다. 보고하는 metric은 agent별 arc length의 합과 최댓값이다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        <strong>What the radius means for the roadmap.</strong> In open space the expected number of samples within{" "}
                        <InlineMath math="r(n)"/> of a vertex is <InlineMath math="n"/> times the area of the disc divided by the free area:
                    </p>
                    <BlockMath math="n \cdot \frac{\pi\, r(n)^2}{\mu(C_f)} = \frac{n\pi}{\mu(C_f)} \cdot \frac{4(1+\eta)^2 \mu(C_f) \log n}{2\pi n} = 2(1+\eta)^2 \log n"/>
                    <Terms items={[
                        ["r(n)", <>connection radius for <InlineMath math="d = 2"/></>],
                        ["n", <>number of samples per robot</>],
                        ["\\mu(C_f)", <>area of the free space. It cancels</>],
                        ["\\eta", <>the constant that enlarges the radius beyond the limit case <InlineMath math="\eta = 0"/></>],
                    ]}/>
                    <p>
                        The map <code>open01</code> has a free area of 66.75 m² in a 10 m × 10 m world. The values are
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="n"/></th><th><InlineMath math="r(n)"/>, <InlineMath math="\eta \to 0"/></th><th>expected neighbors</th><th><InlineMath math="r(n)"/>, <InlineMath math="\eta = 2"/></th><th>expected neighbors</th></tr></thead>
                        <tbody>
                        <tr><td>120</td><td>1.30 m</td><td>9.6</td><td>3.91 m</td><td>86.2</td></tr>
                        <tr><td>1,000</td><td>0.54 m</td><td>13.8</td><td>1.63 m</td><td>124.3</td></tr>
                        <tr><td>10,000</td><td>0.20 m</td><td>18.4</td><td>0.59 m</td><td>165.8</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The radius shrinks while the number of neighbors grows like <InlineMath math="\log n"/>. With a fixed{" "}
                        <InlineMath math="k"/> it would not grow, which is why the roadmap of dRRT has no such guarantee. Walls
                        and the map boundary remove many edges. On <code>open01_cross_discs</code> with seed 42 the two roadmaps have 2,474 and 2,242 edges on
                        122 vertices, about 41 and 37 neighbors per vertex. With the self-loops, a composite vertex has on average about{" "}
                        <InlineMath math="41.6 \cdot 37.8 \approx 1{,}570"/> tensor neighbors before the collision check. The oracle{" "}
                        <InlineMath math="I_d"/> looks at 41.6 + 37.8 ≈ 79 individual neighbors instead.
                    </p>
                    <p>
                        <strong>Three cost functions on one edge.</strong> Robot 1 moves 3 m and robot 2 moves 4 m. The sum is 7, the maximum is
                        4, and the Euclidean arc length of the composite segment is <InlineMath math="\sqrt{3^2 + 4^2} = 5"/>. If robot 1 waits
                        first and moves afterwards, the sum stays 7 and the sum of the per-edge Euclidean lengths becomes 3 + 4 = 7. The Euclidean cost rewards
                        simultaneous motion. The sum used here does not, so among solutions with the same paths the planner has no
                        preference for the faster one.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>반지름이 roadmap에 뜻하는 것.</strong> 장애물이 없는 곳에서 한 vertex의 <InlineMath math="r(n)"/> 안에 들어오는
                        sample 수의 기댓값은 <InlineMath math="n"/>에 원의 넓이를 곱하고 free space의 넓이로 나눈 값이다.
                    </p>
                    <BlockMath math="n \cdot \frac{\pi\, r(n)^2}{\mu(C_f)} = \frac{n\pi}{\mu(C_f)} \cdot \frac{4(1+\eta)^2 \mu(C_f) \log n}{2\pi n} = 2(1+\eta)^2 \log n"/>
                    <Terms items={[
                        ["r(n)", <><InlineMath math="d = 2"/>일 때의 connection radius</>],
                        ["n", <>robot당 sample 수</>],
                        ["\\mu(C_f)", <>free space의 넓이. 계산에서 소거된다</>],
                        ["\\eta", <>극한인 <InlineMath math="\eta = 0"/>보다 반지름을 크게 잡는 상수</>],
                    ]}/>
                    <p>
                        <code>open01</code> 맵은 10 m × 10 m이고 free space의 넓이는 66.75 m²다. 값은 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th><InlineMath math="n"/></th><th><InlineMath math="r(n)"/>, <InlineMath math="\eta \to 0"/></th><th>이웃 수 기댓값</th><th><InlineMath math="r(n)"/>, <InlineMath math="\eta = 2"/></th><th>이웃 수 기댓값</th></tr></thead>
                        <tbody>
                        <tr><td>120</td><td>1.30 m</td><td>9.6</td><td>3.91 m</td><td>86.2</td></tr>
                        <tr><td>1,000</td><td>0.54 m</td><td>13.8</td><td>1.63 m</td><td>124.3</td></tr>
                        <tr><td>10,000</td><td>0.20 m</td><td>18.4</td><td>0.59 m</td><td>165.8</td></tr>
                        </tbody>
                    </table>
                    <p>
                        반지름은 줄어들지만 이웃 수는 <InlineMath math="\log n"/>에 비례해 늘어난다. <InlineMath math="k"/>를 고정하면 이웃 수가
                        늘지 않으며, dRRT의 roadmap에 이런 보장이 없는 이유가 여기에 있다. 실제로는 벽과 맵 경계 때문에 많은 edge가 빠진다.{" "}
                        <code>open01_cross_discs</code>를 seed 42로 실행하면 vertex 122개인 두 roadmap의 edge는 2,474개와 2,242개이고, vertex당
                        이웃은 약 41개와 37개다. self-loop까지 세면 composite vertex 하나의 tensor 이웃은 충돌 검사 전에 평균 약{" "}
                        <InlineMath math="41.6 \cdot 37.8 \approx 1{,}570"/>개다. oracle <InlineMath math="I_d"/>는 그 대신 개별 이웃 41.6 + 37.8 ≈
                        79개만 본다.
                    </p>
                    <p>
                        <strong>edge 하나에서 본 세 비용 함수.</strong> robot 1이 3 m, robot 2가 4 m를 움직인다고 하자. 합은 7, 최댓값은 4,
                        composite 선분의 Euclidean arc length는 <InlineMath math="\sqrt{3^2 + 4^2} = 5"/>다. robot 1이 먼저 기다렸다가 나중에
                        움직이면 합은 그대로 7이고, edge별 Euclidean 길이의 합은 3 + 4 = 7로 늘어난다. Euclidean 비용은 동시에 움직이는 쪽을
                        선호한다. 여기서 쓰는 합은 그렇지 않으므로, 경로가 같은 해들 사이에서 더 빨리 끝나는 것을 고르지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<>
                    <p>
                        The paper's guarantee consists of two theorems. The sampled tensor roadmap converges to the robust
                        optimum (Theorem 1), and the online tree search eventually finds the shortest path on the given graph
                        (Theorem 2). With a finite number of samples and iterations, the implementation guarantees less. Every
                        returned plan is valid, meaning no disc ever overlaps another disc or an obstacle. When the budget runs
                        out, it reports only that no solution was found. The roadmap built from <InlineMath math="n"/> samples
                        decides which configurations are reachable at all. <InlineMath math="\eta"/> makes the radius larger
                        than the asymptotic bound requires, which gives denser roadmaps.
                    </p>
                </>}
                ko={<>
                    <p>
                        논문의 보장은 두 정리로 이루어진다. sampling한 tensor roadmap이 robust optimum에 수렴하고(Theorem 1), online tree
                        탐색이 주어진 graph의 최단 경로를 결국 찾는다(Theorem 2). sample과 반복이 유한한 구현에서는 보장이 더 약하다.
                        반환하는 계획은 모두 유효해서 disc가 다른 disc나 obstacle과 겹치는 순간이 없다. budget이 소진되면 해를 찾지
                        못했다고만 보고한다. 어떤 configuration에 도달할 수 있는지는 sample <InlineMath math="n"/>개로 만든 roadmap의
                        연결성이 결정한다. <InlineMath math="\eta"/>는 asymptotic 하한보다 radius를 크게 잡아 roadmap을 더 촘촘하게
                        만든다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem 1 (the sampled roadmap converges to the robust optimum)", "정리 1 (sampling된 roadmap이 robust optimum에 수렴한다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Suppose the connection radius satisfies{" "}
                            <InlineMath math="r(n) \ge r^*(n) = \gamma (\log n / n)^{1/d}"/> with{" "}
                            <InlineMath math="\gamma = 2(1+\eta) (1/d)^{1/d} (\mu(C_f)/\zeta_d)^{1/d}"/> for some fixed{" "}
                            <InlineMath math="\eta > 0"/>. Then for every fixed <InlineMath math="\epsilon > 0"/>, the sampled
                            tensor roadmap <InlineMath math="\hat{G}"/> asymptotically almost surely (a.a.s.) contains a composite
                            path of cost at most <InlineMath math="(1+\epsilon) c^*"/>. Here <InlineMath math="c^*"/> is the robust
                            optimum, the infimum of the costs of paths that keep some fixed clearance{" "}
                            <InlineMath math="\delta > 0"/>.
                        </p>
                        <p>
                            <strong>Proof sketch.</strong> Fix <InlineMath math="\epsilon"/> and take a robust path{" "}
                            <InlineMath math="\Sigma = (\sigma_1, \dots, \sigma_m)"/> with clearance <InlineMath math="\delta"/> and
                            cost at most <InlineMath math="(1+\epsilon) c^*"/>. It suffices to show{" "}
                            <InlineMath math="\mathrm{cost}(\Sigma(n)) \le (1+o(1))\,\mathrm{cost}(\Sigma)"/> a.a.s.
                        </p>
                        <p>
                            First, robustness of the composite path carries over to each robot. Fix a robot{" "}
                            <InlineMath math="i"/> and a time <InlineMath math="\tau"/>, and take any{" "}
                            <InlineMath math="q_i"/> in the forbidden space{" "}
                            <InlineMath math="C_i^o(\tau) = C_i^o \cup \bigcup_{j \neq i} I_i^j(\sigma_j(\tau))"/>. This is the set
                            of configurations where robot i collides with an obstacle or with another robot at its position at time{" "}
                            <InlineMath math="\tau"/>. Replace only coordinate <InlineMath math="i"/> of{" "}
                            <InlineMath math="\Sigma(\tau)"/> with <InlineMath math="q_i"/>. The result is in collision, so by
                            robustness its distance from <InlineMath math="\Sigma(\tau)"/> is at least{" "}
                            <InlineMath math="\delta"/>. The two differ only in coordinate <InlineMath math="i"/>, so{" "}
                            <InlineMath math="\|\sigma_i(\tau) - q_i\| \ge \delta"/>.
                        </p>
                        <p>
                            Next, apply the single-robot result (Theorem 4.1 of the FMT* paper by Janson, Schmerling, Clark and
                            Pavone). Each <InlineMath math="G_i"/> built with this radius a.a.s. contains a path{" "}
                            <InlineMath math="\sigma_i^{(n)}"/> from <InlineMath math="s_i"/> to <InlineMath math="t_i"/> with length{" "}
                            <InlineMath math="\|\sigma_i^{(n)}\| \le (1+o(1))\|\sigma_i\|"/> that stays within{" "}
                            <InlineMath math="r^*(n)"/> of <InlineMath math="\sigma_i"/>. Summing over the robots gives{" "}
                            <InlineMath math="\sum_i \|\sigma_i^{(n)}\| \le (1+o(1)) \sum_i \|\sigma_i\|"/>.
                        </p>
                        <p>
                            It remains to rule out collisions between robots, which is done by reparameterizing time. Let{" "}
                            <InlineMath math="V_i"/> be the vertex chain traversed by <InlineMath math="\sigma_i^{(n)}"/>. Give each
                            vertex the time at which the original curve passes closest to it,{" "}
                            <InlineMath math="\tau^j_i = \arg\min_\tau \|v^j_i - \sigma_i(\tau)\|"/>. Merge all of these times into one
                            ordered list and move the robots along their chains at those times. Each robot then stays within{" "}
                            <InlineMath math="r^*(n) \to 0"/> of its own curve. Since the clearance <InlineMath math="\delta"/> is
                            fixed, no two robots collide once <InlineMath math="n"/> is large enough. The resulting composite path is
                            collision-free and has the required cost. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> 어떤 고정된 <InlineMath math="\eta > 0"/>에 대해{" "}
                            <InlineMath math="\gamma = 2(1+\eta) (1/d)^{1/d} (\mu(C_f)/\zeta_d)^{1/d}"/>이고 connection radius가{" "}
                            <InlineMath math="r(n) \ge r^*(n) = \gamma (\log n / n)^{1/d}"/>을 만족한다고 하자. 그러면 모든 고정된{" "}
                            <InlineMath math="\epsilon > 0"/>에 대해, sampling한 tensor roadmap <InlineMath math="\hat{G}"/>는 비용이{" "}
                            <InlineMath math="(1+\epsilon) c^*"/> 이하인 composite 경로를 a.a.s.(asymptotically almost surely) 포함한다.
                            여기서 <InlineMath math="c^*"/>는 robust optimum, 즉 어떤 고정된 clearance{" "}
                            <InlineMath math="\delta > 0"/>를 유지하는 경로들의 비용의 infimum이다.
                        </p>
                        <p>
                            <strong>증명 스케치.</strong> <InlineMath math="\epsilon"/>을 고정하고, clearance가{" "}
                            <InlineMath math="\delta"/>이고 비용이 <InlineMath math="(1+\epsilon) c^*"/> 이하인 robust 경로{" "}
                            <InlineMath math="\Sigma = (\sigma_1, \dots, \sigma_m)"/>을 잡는다.{" "}
                            <InlineMath math="\mathrm{cost}(\Sigma(n)) \le (1+o(1))\,\mathrm{cost}(\Sigma)"/>가 a.a.s. 성립함을 보이면
                            충분하다.
                        </p>
                        <p>
                            먼저 composite 경로의 robustness는 robot별 경로에도 성립한다. robot <InlineMath math="i"/>와 시각{" "}
                            <InlineMath math="\tau"/>를 고정하고, forbidden space{" "}
                            <InlineMath math="C_i^o(\tau) = C_i^o \cup \bigcup_{j \neq i} I_i^j(\sigma_j(\tau))"/>에서 임의의{" "}
                            <InlineMath math="q_i"/>를 잡는다. 이 집합은 robot i가 obstacle과 충돌하거나, 시각{" "}
                            <InlineMath math="\tau"/>의 위치에 있는 다른 robot과 충돌하는 configuration의 집합이다.{" "}
                            <InlineMath math="\Sigma(\tau)"/>에서 좌표 <InlineMath math="i"/>만 <InlineMath math="q_i"/>로 바꾸면 충돌
                            상태가 되므로, robustness에 의해 <InlineMath math="\Sigma(\tau)"/>와의 거리가{" "}
                            <InlineMath math="\delta"/> 이상이다. 둘은 좌표 <InlineMath math="i"/>에서만 다르므로{" "}
                            <InlineMath math="\|\sigma_i(\tau) - q_i\| \ge \delta"/>다.
                        </p>
                        <p>
                            다음으로 single-robot 결과(Janson, Schmerling, Clark, Pavone의 FMT* 논문 Theorem 4.1)를 적용한다. 이 radius로
                            만든 각 <InlineMath math="G_i"/>는 <InlineMath math="s_i"/>에서 <InlineMath math="t_i"/>까지의 경로{" "}
                            <InlineMath math="\sigma_i^{(n)}"/>을 a.a.s. 포함한다. 이 경로의 길이는{" "}
                            <InlineMath math="\|\sigma_i^{(n)}\| \le (1+o(1))\|\sigma_i\|"/>이고, 경로는{" "}
                            <InlineMath math="\sigma_i"/>에서 <InlineMath math="r^*(n)"/> 이내에 머문다. robot에 대해 더하면{" "}
                            <InlineMath math="\sum_i \|\sigma_i^{(n)}\| \le (1+o(1)) \sum_i \|\sigma_i\|"/>를 얻는다.
                        </p>
                        <p>
                            남은 것은 robot 간 충돌이고, 시간을 reparameterize해서 해결한다. <InlineMath math="\sigma_i^{(n)}"/>이 지나는
                            vertex chain을 <InlineMath math="V_i"/>라 하자. 각 vertex에 원래 곡선이 가장 가까이 지나가는 시각{" "}
                            <InlineMath math="\tau^j_i = \arg\min_\tau \|v^j_i - \sigma_i(\tau)\|"/>를 부여한다. 이 시각들을 하나의 정렬된
                            목록으로 합치고, 그 시각에 맞춰 각 robot을 자기 chain을 따라 움직인다. 그러면 각 robot은 자기 곡선에서{" "}
                            <InlineMath math="r^*(n) \to 0"/> 이내에 머문다. clearance <InlineMath math="\delta"/>는 고정되어 있으므로{" "}
                            <InlineMath math="n"/>이 충분히 크면 robot끼리 충돌하지 않는다. 이렇게 얻은 composite 경로는 collision-free이고
                            필요한 비용 조건을 만족한다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem 2 (the online search finds the graph's shortest path)", "정리 2 (online 탐색이 graph의 최단 경로를 찾는다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> If <InlineMath math="r(n) > r^*(n)"/>, then for every fixed{" "}
                            <InlineMath math="\epsilon > 0"/>,{" "}
                            <InlineMath math="\lim_{n,m \to \infty} \Pr[\mathrm{cost}(\Sigma(n,m)) \le (1+\epsilon) c^*] = 1"/>, where{" "}
                            <InlineMath math="m"/> is the number of iterations. By Theorem 1 the graph is already asymptotically
                            optimal. It therefore suffices to show that for fixed <InlineMath math="n"/> and a fixed instance of{" "}
                            <InlineMath math="\hat{G}"/>, the tree eventually contains the shortest path on it.
                        </p>
                        <p>
                            <strong>Proof sketch.</strong> Let <InlineMath math="v_1, \dots, v_t"/> be the vertices of{" "}
                            <InlineMath math="\hat{G}"/> along its optimal path, and let <InlineMath math="v_t"/> be absorbing. The
                            search is modeled as an absorbing Markov chain in which each state either stays put (the search expands
                            somewhere else) or moves to the next vertex. In an exploration step, the transition{" "}
                            <InlineMath math="v_i \to v_{i+1}"/> happens when the sample lands in the Voronoi cell of{" "}
                            <InlineMath math="v_i"/>, so that <InlineMath math="v_i"/> is the nearest node, and the random neighbor
                            picks form <InlineMath math="v_{i+1}"/>. The cell has positive measure, and each robot picks any given
                            neighbor with positive probability, so the transition probability is positive. In an absorbing Markov
                            chain, the process is absorbed with probability 1 (Theorem 11.3 in Grinstead &amp; Snell), so the optimal
                            path eventually enters the tree. Rewiring accepts only strict improvements, so the cost of the incumbent
                            never increases. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> <InlineMath math="r(n) > r^*(n)"/>이면 모든 고정된{" "}
                            <InlineMath math="\epsilon > 0"/>에 대해{" "}
                            <InlineMath math="\lim_{n,m \to \infty} \Pr[\mathrm{cost}(\Sigma(n,m)) \le (1+\epsilon) c^*] = 1"/>이다. 여기서{" "}
                            <InlineMath math="m"/>은 반복 횟수다. 정리 1에 의해 graph는 이미 asymptotically optimal이다. 따라서{" "}
                            <InlineMath math="n"/>과 <InlineMath math="\hat{G}"/>의 인스턴스를 고정했을 때, 트리가 그 위의 최단 경로를 결국
                            포함함을 보이면 충분하다.
                        </p>
                        <p>
                            <strong>증명 스케치.</strong> <InlineMath math="\hat{G}"/>의 최적 경로를 이루는 vertex들을{" "}
                            <InlineMath math="v_1, \dots, v_t"/>라 하고 <InlineMath math="v_t"/>를 absorbing state로 둔다. 탐색을 absorbing
                            Markov chain으로 모델링하면, 각 state는 제자리에 머물거나(탐색이 다른 곳을 확장한 경우) 다음 vertex로
                            넘어간다. exploration 단계에서 전이 <InlineMath math="v_i \to v_{i+1}"/>은 sample이{" "}
                            <InlineMath math="v_i"/>의 Voronoi cell에 떨어져 <InlineMath math="v_i"/>가 nearest node가 되고, 무작위로 고른
                            이웃들이 <InlineMath math="v_{i+1}"/>을 이룰 때 일어난다. 이 cell의 measure는 양수이고 각 robot이 특정 이웃을
                            고를 확률도 양수이므로 전이 확률은 양수다. absorbing Markov chain은 확률 1로 흡수되므로(Grinstead &amp; Snell의
                            Theorem 11.3) 최적 경로는 결국 트리에 들어온다. rewiring은 strict한 개선만 받아들이므로 incumbent의 비용은
                            늘어나지 않는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs the planner in your browser. Both scenarios place two disc robots of radius 0.2 in an
                    open room. In <code>open01_cross_discs</code> their straight-line routes cross at a right angle, and in{" "}
                    <code>open01_swap_discs</code> they exchange places head-on along one line. At the default settings the sums of
                    arc lengths are 20.66 and 19.00, while the paths dRRT returns on the same scenarios have arc lengths of 26.89
                    and 29.78. Faint lines are the individual roadmaps, with every sampled vertex and every edge shorter than{" "}
                    <InlineMath math="r(n)"/> that passed the swept check. Bright dots are the joint vertices the tree has
                    revealed. Playback shows the discs at their true radius and interpolates linearly between waypoints. A tensor
                    edge may move one robot while the other waits, so no priority DAG is needed to order them. More iterations never
                    make the solution worse. A sparser roadmap (<InlineMath math="n = 40"/>,{" "}
                    <InlineMath math="\eta = 0.5"/>) at the same seed gives longer paths, 23.22 and 27.73. You can drag the
                    endpoints, which snap to cells. If a start or goal disc overlaps a wall, planning fails at once with zero
                    expansions.
                </p>}
                ko={<p>
                    아래 sandbox는 planner를 브라우저에서 직접 실행한다. 두 시나리오 모두 열린 방에 반지름 0.2인 disc robot 두 대를
                    놓는다. <code>open01_cross_discs</code>에서는 두 직선 경로가 직각으로 교차하고, <code>open01_swap_discs</code>에서는
                    한 직선 위에서 마주 보고 자리를 바꾼다. 기본 설정에서 arc length의 합은 각각 20.66과 19.00이다. 같은
                    시나리오에서 dRRT가 반환하는 경로의 arc length 합은 26.89와 29.78이다. 옅은 선은 개별 roadmap으로, sampling한 모든
                    vertex와 길이가 <InlineMath math="r(n)"/>보다 짧고 collision checking을 통과한 모든 edge를 보여준다. 밝은 점은 트리가
                    드러낸 joint vertex다. 재생할 때 disc는 실제 반지름으로 그려지고 waypoint 사이는 선형으로 보간된다. tensor edge에서
                    한 robot만 움직이고 다른 robot은 기다릴 수 있으므로 순서를 정하는 priority DAG가 필요 없다. 반복을 늘려도 해는
                    나빠지지 않는다. 같은 seed에서 roadmap을 성기게 만들면(<InlineMath math="n = 40"/>,{" "}
                    <InlineMath math="\eta = 0.5"/>) 합이 23.22와 27.73으로 길어진다. endpoint는 끌어서 옮길 수 있고 셀에
                    스냅된다. start나 goal의 disc가 벽과 겹치면 확장 0회로 즉시 실패한다.
                </p>}
            />
            <Sandbox maxAgents={4} label={t(
                "Live dRRT* sandbox. Draw walls or drag endpoints and the planner re-runs. Faint lines are each robot's individual PRM* roadmap and bright dots are the joint vertices revealed by the tree. The discs move simultaneously on tensor edges, and a robot on a self-loop waits in place",
                "라이브 dRRT* sandbox. 벽을 그리거나 endpoint를 끌면 다시 계획하고 재생한다. 옅은 선은 각 robot의 개별 PRM* roadmap이고 밝은 점은 트리가 드러낸 joint vertex다. disc들은 tensor edge에서 동시에 움직이고, self-loop을 고른 robot은 제자리에서 기다린다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The Python and C++ implementations have the same structure, and the sandbox above runs a TypeScript port of
                    them. As in dRRT, every decision is floating-point. To get the same result in every language, sums of squares
                    and <InlineMath math="\sqrt{\cdot}"/> calls are evaluated in one fixed order on IEEE-754 doubles. The C++ build
                    uses <code>-ffp-contract=off</code> so that fused multiply-add does not change a comparison. The per-robot
                    Dijkstra pops its heap in lexicographic <InlineMath math="(distance, index)"/> order, which fixes the order of
                    vertices at equal distance. The random number generator is the MINSTD Lehmer generator (
                    <InlineMath math="s \leftarrow 16807\, s \bmod (2^{31}-1)"/>, <InlineMath math="u = s/(2^{31}-1)"/>), whose state
                    update is exact both in 64-bit integers and in JavaScript doubles.
                </p>}
                ko={<p>
                    Python과 C++ 구현은 구조가 같고, 위 sandbox는 이를 TypeScript로 옮긴 엔진을 실행한다. dRRT와 마찬가지로 모든
                    판단이 floating-point 계산이다. 언어가 달라도 같은 결과가 나오도록 제곱합과 <InlineMath math="\sqrt{\cdot}"/>를
                    IEEE-754 double에서 정해진 순서로 계산한다. C++ 빌드는 fused multiply-add가 비교 결과를 바꾸지 않도록{" "}
                    <code>-ffp-contract=off</code>로 컴파일한다. robot별 Dijkstra는 heap에서{" "}
                    <InlineMath math="(distance, index)"/>의 lexicographic 순서로 꺼내므로 거리가 같은 vertex의 처리 순서도 정해져 있다. 난수
                    생성기는 MINSTD Lehmer(<InlineMath math="s \leftarrow 16807\, s \bmod (2^{31}-1)"/>,{" "}
                    <InlineMath math="u = s/(2^{31}-1)"/>)이고, 상태 갱신은 64-bit 정수와 JavaScript double 모두에서 오차가 없다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/sampling/drrt_star.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/sampling/drrt_star.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/sampling/drrt_star.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/sampling/drrt_star.hpp`,
                            },
                            {
                                name: "cpp/src/sampling/drrt_star.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/sampling/drrt_star.cpp`,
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
                dRRT* was published by Shome, Solovey, Dobson, Halperin and Bekris in Autonomous Robots in 2020, extending the MRS
                2017 conference paper by Dobson, Solovey, Shome, Halperin and Bekris. The implicit roadmap comes from dRRT (Solovey,
                Salzman and Halperin, IJRR 2016). The PRM* and RRT* theory is due to Karaman and Frazzoli. The radius in Theorem 1 and
                the single-robot result in Lemma 1 come from Theorem 4.1 of the FMT* paper by Janson, Schmerling, Clark and Pavone.
                Theorem 2 uses the absorbing Markov chain theorem from Grinstead &amp; Snell. This implementation differs from the
                paper in two ways: it computes H with single-source Dijkstra instead of all-pairs Johnson, and it omits focused sampling
                after the first solution. The paper's experiments
                also cover manipulators. Here the algorithm runs with disc robots on a raster map.
            </p>} ko={<p>
                dRRT*는 Shome, Solovey, Dobson, Halperin, Bekris가 2020년 Autonomous Robots에 발표한 논문이고, Dobson, Solovey, Shome,
                Halperin, Bekris의 MRS 2017 학회 논문을 확장한 것이다. implicit roadmap은 dRRT(Solovey, Salzman, Halperin, IJRR
                2016)에서 왔다. PRM*와 RRT*의 이론은 Karaman과 Frazzoli의 것이다. Theorem 1의 radius와 Lemma 1의 single-robot 결과는
                Janson, Schmerling, Clark, Pavone의 FMT* 논문 Theorem 4.1에서 가져왔다. Theorem 2는 Grinstead &amp; Snell의 absorbing
                Markov chain 정리를 쓴다. 이 구현은 논문과 두 가지가 다르다. H를 all-pairs Johnson 대신 single-source Dijkstra로
                계산하고, 첫 해를 찾은 뒤의 focused sampling을 뺐다. 논문의
                실험은 manipulator도 다룬다. 여기서는 알고리즘을 raster 맵 위의 disc robot에 적용한다.
            </p>} />
            <ol>
                <li>
                    R. Shome, K. Solovey, A. Dobson, D. Halperin, K. Bekris,{" "}
                    <a href="https://doi.org/10.1007/s10514-019-09832-9" target="_blank" rel="noopener noreferrer">
                        <em>dRRT*: Scalable and informed asymptotically-optimal multi-robot motion planning</em>
                    </a>,
                    Autonomous Robots 44(3–4):443–467, 2020. Conference version: Dobson, Solovey, Shome, Halperin &amp; Bekris,{" "}
                    <em>Scalable asymptotically-optimal multi-robot motion planning</em>, IEEE International Symposium on Multi-Robot
                    and Multi-Agent Systems (MRS), 2017. arXiv:1706.09932.
                </li>
                <li>
                    K. Solovey, O. Salzman, D. Halperin,{" "}
                    <a href="https://doi.org/10.1177/0278364915615688" target="_blank" rel="noopener noreferrer">
                        <em>Finding a needle in an exponential haystack: discrete RRT for exploration of implicit
                        roadmaps in multi-robot motion planning</em>
                    </a>,
                    IJRR 35(5):501–513, 2016. arXiv:1305.2889. The implicit tensor roadmap used on this page.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank" rel="noopener noreferrer">
                        <em>Sampling-based algorithms for optimal motion planning</em>
                    </a>,
                    IJRR 30(7):846–894, 2011. arXiv:1105.1186. The original PRM* and RRT* paper.
                </li>
                <li>
                    L. Janson, E. Schmerling, A. Clark, M. Pavone,{" "}
                    <a href="https://doi.org/10.1177/0278364915577958" target="_blank" rel="noopener noreferrer">
                        <em>Fast marching tree: a fast marching sampling-based method for optimal motion planning in many dimensions</em>
                    </a>,
                    IJRR 34(7):883–921, 2015. arXiv:1306.3532. Source of the connection radius and the single-robot result (Theorem 4.1).
                </li>
                <li>
                    C. M. Grinstead, J. L. Snell, <em>Introduction to Probability</em>, American Mathematical Society,
                    Providence, RI, 2012. Source of the absorbing Markov chain theorem used in Theorem 2.
                </li>
            </ol>
        </>
    )
}

export default DrrtStar
