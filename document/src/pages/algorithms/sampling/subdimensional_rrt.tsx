import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runSrrt} from "../../../libs/algorithms/srrt";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/sampling/srrt.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/sampling/srrt.hpp?raw";
import cppImpl from "../../../../../cpp/src/sampling/srrt.cpp?raw";

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 파라미터는 저장소의 configs/sampling/srrt.yaml
// 기본값과 동일: seed 42, goal biasing 0.5, 반복 budget 2500. gamma와 c_max는 없다 —
// sRRT에는 수축 반지름도 greedy budget도 없다.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runSrrt(map, tasks, {seed: 42, goal_sampling_probability: 0.5, max_iterations: 2500})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다. agent 상한은 4.
// cross와 maze는 policy 경로가 시간차로 어긋나 결합이 일어나지 않는 경우, swap은
// 정면 충돌로 결합이 반드시 일어나는 경우다.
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

const SubdimensionalRrt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    MA-RRT* searches the joint space as a whole. Wagner, Kang and Choset start from the observation that
                    most robots have nothing to coordinate most of the time. Their framework is called{" "}
                    <em>subdimensional expansion</em>. It first plans for each robot separately. The result is an{" "}
                    <em>individual policy</em>, which gives the optimal action at every point of that robot's own space while
                    ignoring all other robots. Combining these policies gives a one-dimensional search space embedded in the
                    full configuration space, and the dimension is raised locally only where robots actually collide. sRRT
                    applies this framework to an RRT. The joint tree still grows forward from <InlineMath math="q_I"/>, but
                    every node carries a <em>collision set</em>, the robots whose policy has turned out to be insufficient.
                    Robots outside the set always follow their policy. Like CBS, it handles interactions only where conflicts
                    occur.
                </p>}
                ko={<p>
                    MA-RRT*는 joint 공간 전체를 탐색한다. Wagner, Kang, Choset는 robot 대부분이 거의 모든 시간 동안 서로 조율할
                    일이 없다는 점에서 출발한다. 이들의 프레임워크를 <em>subdimensional expansion</em>이라고 한다. 먼저 robot마다
                    따로 계획해 <em>individual policy</em>를 구한다. 다른 robot을 모두 무시했을 때 자기 공간의 각 점에서 최적
                    action을 알려주는 함수다. 이 policy들을 합치면 전체 configuration space 안에 1차원 탐색 공간이 생기고,
                    robot들이 실제로 충돌하는 곳에서만 국소적으로 차원을 올린다. sRRT는 이 프레임워크를 RRT에 적용한 것이다.
                    joint 트리는 여전히 <InlineMath math="q_I"/>에서 앞으로 자라지만, 모든 node가{" "}
                    <em>collision set</em>을 갖는다. policy만으로는 부족하다고 드러난 robot들의 집합이다. 이 집합 밖의 robot은
                    항상 policy를 따른다. 충돌이 생긴 곳에서만 상호작용을 다룬다는 점은 CBS와 비슷하다.
                </p>}
            />

            <h2>{t("Individual Policies and Collision Sets", "Individual policy와 collision set")}</h2>
            <T
                en={<>
                    <p>
                        The framework has two components. The first is the <em>individual policy</em>{" "}
                        <InlineMath math="\varphi_i"/>. It maps every point of robot <InlineMath math="i"/>'s own
                        configuration space to the optimal action toward its goal, ignoring all other robots. In the paper's
                        high-dimensional settings the policy can only be approximated, by an RRT grown backward from the goal.
                        The authors write “we prefer to use optimal individual policies” and use RRTs only because optimal
                        policies are infeasible to construct in high dimension. On a grid the optimal policy can be computed
                        directly as a BFS tree from the goal. The parent pointer <InlineMath math="p"/> of a cell is the next
                        step, and the goal points to itself, so a robot at its goal waits.
                    </p>
                    <p>
                        The second is the <em>collision set</em>. A node of the joint tree <InlineMath math="T_f"/> consists of
                        a configuration, a pointer to its predecessor, and a set <InlineMath math="C_k"/>. The set contains the
                        robots for which the planner has found a path through that node that leads to a collision. Robots outside{" "}
                        <InlineMath math="C_k"/> follow their policy, and robots inside it may move in any direction. The
                        dimension of the search space therefore changes from place to place. From a node{" "}
                        <InlineMath math="q_r"/> with <InlineMath math="C_r = \varnothing"/>, only the single joint path given by
                        the policies is reachable. Where a collision has been found, the robots involved regain their full
                        freedom. A sample is mapped into this local search space by projection:
                    </p>
                    <BlockMath math="q'_s = \prod_i \begin{cases} \varphi_i(q^i_r) & r_i \notin C_r \\ q^i_s & r_i \in C_r \end{cases}"/>
                    <Terms items={[
                        ["\\varphi_i", <>robot <InlineMath math="i"/>'s individual policy. On this grid it is the BFS tree grown backward from the goal.{" "}
                            <InlineMath math="\varphi_i(q^i_r)"/> is one policy step from where robot <InlineMath math="i"/> stands in <InlineMath math="q_r"/></>],
                        ["C_r", <>the collision set of node <InlineMath math="q_r"/>: robots whose policy led to a collision somewhere at or below this node. Robots outside the set follow their policy, robots inside move toward the sample</>],
                        ["q'_s", <>the projected sample. Coordinates of robots outside the set are replaced by one policy step, and the others keep their sampled values</>],
                    ]}/>
                    <p>
                        The rest follows RRT. NEAREST picks the tree node closest to the sample, and the sample is projected at
                        that node. A local planner then moves all robots in lockstep from the node to the projected point.
                        Robots outside the set take their one policy step and wait, while robots inside the set
                        step greedily toward their sampled cell. If this walk is collision-free, its endpoint joins the tree and
                        inherits <InlineMath math="C_r"/>. If a collision between robots occurs, all robots involved are added to{" "}
                        <InlineMath math="C_r"/>. The addition is propagated up the predecessor chain until it reaches an
                        ancestor that already contains them. Later expansions from <em>any</em> of these nodes then steer the
                        robots by samples instead of the policy. If the colliding robots were all in the set already, no set changes
                        and the expansion simply fails.
                    </p>
                </>}
                ko={<>
                    <p>
                        프레임워크는 두 요소로 이루어진다. 첫 번째는 <em>individual policy</em>{" "}
                        <InlineMath math="\varphi_i"/>다. 다른 robot을 모두 무시하고, robot <InlineMath math="i"/>의 configuration
                        space의 각 점에 goal로 가는 최적 action을 대응시킨다. 논문이 다루는 고차원 설정에서는 goal에서 거꾸로 키운
                        RRT로 policy를 근사할 수밖에 없다. 저자들은 “we prefer to use optimal individual policies”라고 쓰고,
                        고차원에서는 최적 policy를 구성할 수 없어서 RRT를 쓴다고 설명한다. 격자에서는 goal에서 시작하는 BFS 트리로
                        최적 policy를 직접 구할 수 있다. 각 셀의 parent 포인터 <InlineMath math="p"/>가 다음 스텝이고, goal은 자기
                        자신을 가리키므로 goal에 있는 robot은 대기한다.
                    </p>
                    <p>
                        두 번째는 <em>collision set</em>이다. joint 트리 <InlineMath math="T_f"/>의 node는 configuration,
                        predecessor 포인터, 집합 <InlineMath math="C_k"/>로 이루어진다. 이 집합에는 그 node를 지나 충돌에 이르는
                        경로가 발견된 robot들이 들어간다. <InlineMath math="C_k"/> 밖의 robot은 policy를 따르고, 안의 robot은 어느
                        방향으로든 움직일 수 있다. 그래서 탐색 공간의 차원이 위치마다 달라진다.{" "}
                        <InlineMath math="C_r = \varnothing"/>인 node <InlineMath math="q_r"/>에서는 policy들이 정하는 joint 경로
                        하나만 갈 수 있다. 충돌이 발견된 곳에서는 관련된 robot들이 어느 방향으로든 움직일 수 있다. sample은 projection을
                        거쳐 이 node의 탐색 공간으로 옮겨진다.
                    </p>
                    <BlockMath math="q'_s = \prod_i \begin{cases} \varphi_i(q^i_r) & r_i \notin C_r \\ q^i_s & r_i \in C_r \end{cases}"/>
                    <Terms items={[
                        ["\\varphi_i", <>robot <InlineMath math="i"/>의 individual policy. 이 격자에서는 goal에서 거꾸로 키운 BFS 트리다.{" "}
                            <InlineMath math="\varphi_i(q^i_r)"/>는 <InlineMath math="q_r"/>에서 robot <InlineMath math="i"/>가 있는 위치로부터 policy를 따라 한 스텝 간 위치다</>],
                        ["C_r", <>node <InlineMath math="q_r"/>의 collision set. 이 node나 그 아래에서 policy를 따르다 충돌한 robot들의 집합이다. 집합 밖의 robot은 policy를 따르고 안의 robot은 sample 쪽으로 움직인다</>],
                        ["q'_s", <>projection을 거친 sample. 집합 밖 robot의 좌표는 policy 한 스텝으로 바뀌고 나머지는 뽑은 값 그대로다</>],
                    ]}/>
                    <p>
                        나머지는 RRT와 같다. NEAREST가 sample과 가장 가까운 트리 node를 고르고, 그 node에서 sample을 projection한다.
                        이어서 local planner가 그 node에서 projection된 점까지 모든 robot을 lockstep으로 움직인다. 집합 밖의
                        robot은 policy를 따라 한 스텝 간 뒤 기다리고, 집합 안의 robot은 sample 셀을 향해 greedy하게
                        간다. 이 walk에 충돌이 없으면 끝점이 <InlineMath math="C_r"/>을 이어받아 트리에 들어간다. robot끼리 충돌하면
                        관련된 robot을 모두 <InlineMath math="C_r"/>에 넣는다. 이 추가는 predecessor chain을 거슬러 올라가며
                        전파되고, 이미 그 robot들을 포함한 ancestor에서 멈춘다. 이후 이 node들 중 <em>어디에서</em> 확장하든 해당
                        robot은 policy 대신 sample을 따라 움직인다. 충돌한 robot이 모두 이미 집합 안에 있었다면 집합은 바뀌지 않고 확장만
                        실패한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>No completeness or optimality guarantee.</strong> The sRRT paper leaves even probabilistic
                            completeness unproven. The standard proofs do not apply, because the planner never leaves the
                            policies where no collision occurs and so never covers the full configuration space. It is not
                            optimal either: the policies are individually optimal, but once robots are coupled their paths can be
                            arbitrarily far from the optimum. Two properties of this implementation can be proven, and both
                            proofs are given below. Returned plans are valid, and a solution found without any coupling is
                            optimal. If the budget runs out before the goal becomes a vertex, the result is “no solution found”,
                            not “unsolvable”.
                        </li>
                        <li>
                            <strong>The dimension grows only where robots meet.</strong> Until a collision occurs, the tree
                            grows along one deterministic joint path, and every expansion moves every robot one policy step. The
                            samples affect only when the path is extended, not where it goes. This is what happens on{" "}
                            <code>open01_cross</code> and <code>maze01_two</code>. The two BFS policies pass their shared cells at
                            different times, so no collision occurs and the cost is the sum of the individually optimal lengths
                            (33 = 16 + 17 and 66 = 33 + 33). This equals the joint optimum on those scenarios. It depends on the
                            timing in these maps and is not a general property of sRRT. On <code>open01_swap</code> the policies
                            meet head-on and the robots become coupled. From there sRRT behaves like a plain RRT on the joint
                            state, that is, MA-RRT* without rewiring, and it returns 44 where the optimum is 30.
                        </li>
                        <li>
                            <strong>Coupling is permanent along a branch.</strong> A robot that enters{" "}
                            <InlineMath math="C_r"/> never leaves it. New nodes inherit the set, so the dimension drops again only
                            when the tree branches off an ancestor with a smaller set. In graph search, recursive M* (rM*) can
                            split the collision set into independent groups of robots. The paper leaves this as future work for
                            sRRT, and this implementation does not include it.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>completeness도 최적성도 보장하지 않는다.</strong> sRRT 논문은 probabilistic completeness조차 증명하지 않은 채
                            남겨 둔다. 충돌이 없는 곳에서는 policy를 벗어나지 않아 전체 configuration space를 덮지 못하므로 표준적인
                            증명을 적용할 수 없다. 최적도 아니다. policy는 개별적으로 최적이지만, robot들이 결합된 뒤의 경로는 최적에서
                            얼마든지 멀어질 수 있다. 이 구현에 대해 증명할 수 있는 성질은 둘이고 증명은 아래에 있다. 반환하는 계획은
                            유효하고, coupling 없이 찾은 해는 최적이다. goal이 vertex가 되기 전에 budget이 끝나면 “해를 찾지 못했다”는
                            뜻이지 “unsolvable”이라는 뜻이 아니다.
                        </li>
                        <li>
                            <strong>차원은 robot들이 만나는 곳에서만 늘어난다.</strong> 충돌이 나기 전까지 트리는 결정적인 joint
                            경로 하나를 따라 자라고, 확장할 때마다 모든 robot이 policy를 따라 한 스텝씩 움직인다. sample은 경로를 언제
                            연장할지에만 영향을 주고 어디로 갈지는 정하지 않는다. <code>open01_cross</code>와{" "}
                            <code>maze01_two</code>가 이런 경우다. 두 BFS policy가 공유 셀을 서로 다른 시각에 지나므로 충돌이 없고,
                            비용은 개별 최적 길이의 합이다(33 = 16 + 17, 66 = 33 + 33). 이 시나리오들에서는 이 값이 joint 최적값과
                            같다. 이는 이 맵들에서 시간이 맞아떨어진 결과이고 sRRT의 일반적인 성질은 아니다.{" "}
                            <code>open01_swap</code>에서는 policy들이 정면으로 만나 robot들이 결합된다. 그때부터 sRRT는 joint 상태
                            위의 plain RRT, 즉 rewiring이 없는 MA-RRT*처럼 동작한다. 최적값이 30인데 44를 반환한다.
                        </li>
                        <li>
                            <strong>한 branch 안에서 coupling은 풀리지 않는다.</strong> <InlineMath math="C_r"/>에 들어간 robot은 다시
                            나오지 않는다. 새 node는 집합을 이어받으므로, 더 작은 집합을 가진 ancestor에서 branch가 갈라질 때만 차원이
                            내려간다. graph search에서는 recursive M*(rM*)가 collision set을 서로 독립적인 robot 그룹으로 나눌 수 있다.
                            논문은 이를 sRRT의 future work로 남겼고, 이 구현에도 들어 있지 않다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The algorithm is a single loop with two data structures for the multi-agent part: k policy trees built once
                    at the start, and a collision set stored in every joint-tree node. The rest is an RRT that projects each
                    sample. The steps below also fix details the paper leaves open, such as what happens when only robots inside C_r
                    collide and how ties break. One addition is not in the paper. With probability{" "}
                    <InlineMath math="p_{\text{goal}}"/> the sample is the goal tuple (goal biasing), whereas the paper draws
                    only uniform joint samples. On a grid a uniform sample almost never equals the goal tuple, so without this
                    bias the coupled phase would rarely reach the goal within a finite budget.
                </p>}
                ko={<p>
                    알고리즘은 루프 하나이고, multi-agent를 위한 자료구조는 둘이다. 처음에 한 번 만드는 policy 트리 k개와, joint
                    트리의 모든 node가 갖는 collision set이다. 나머지는 sample을 projection하는 RRT다. C_r 안의 robot끼리만 충돌했을 때의
                    처리나 동률 처리처럼 논문이 정해 두지 않은 세부 사항도 아래 단계에서 정했다. 논문에 없는 것도 하나 추가했다.
                    확률 <InlineMath math="p_{\text{goal}}"/>로 goal tuple을 sample로 쓰는 goal biasing이다. 논문은 균일한 joint
                    sample만 뽑는다. 격자에서 균일 sample이 goal tuple과 일치하는 일은 거의 없으므로, 이 bias가 없으면 결합된 뒤에
                    유한한 budget 안에서 goal에 도달하기 어렵다.
                </p>}
            />
            <Pseudocode code={`# φ_i = BFS tree grown backward from q_F^i (fixed neighbor order as tie-break;   # 1
#        the goal's own policy step is a wait at itself)                             # 2
# start not in the tree of φ_i → that agent's goal is unreachable, fail at once      # 3
T_f = {(q_I, no parent, C = ∅)}                                                      # 4
repeat max_iterations times:
    u ← uniform(); x ← q_F w.p. p_goal else k independent uniform waypoints          # 5
    x_near ← argmin_{v ∈ T_f} Σ_i Manhattan(v^i, x^i)   (ties → lowest insertion index)  # 6
    C_r := C_near; targets: i ∉ C_r → φ_i(q^near^i), i ∈ C_r → x^i                    # 7
    walk lockstep from q_near to targets: i ∉ C_r take their one policy step,         # 8
        i ∈ C_r greedy-step (first strict min of Manhattan) and wait on arrival;
        a robot stuck at a local minimum fails the expansion
    collision on any step? abort the expansion; if informative (some involved robot  # 9
        outside C_r), enlarge C_r and back-propagate up until an ancestor lists them
    endpoint already a vertex? no-op. else insert with inherited set; goal check      # 10
result: chain root → goal concatenated per agent, trimmed after each last move       # 11`}
            />
            <T
                en={<ol>
                    <li>Build the individual policies once, before the joint tree. Each is a BFS from the goal over free cells,
                        and the fixed neighbor order (up, down, left, right) decides ties between parents. The paper grows
                        policies with RRTs and extends them on demand. A BFS tree already covers every reachable cell, so no
                        extension is needed.</li>
                    <li>The goal's policy step is to wait in place.</li>
                    <li>If a start cell is not in its policy tree, the goal is unreachable from it. Planning fails at once with
                        zero expansions.</li>
                    <li>The root is the start tuple with an empty collision set. Nodes are stored in insertion order.</li>
                    <li>SAMPLE: one random draw decides the goal bias. Without the bias, one waypoint per agent is drawn
                        uniformly, in agent order.</li>
                    <li>NEAREST scans the whole tree with the distance <InlineMath math="\sum_i \lvert x_i - y_i\rvert"/>, the
                        sum of Manhattan distances. Ties go to the lowest insertion index.</li>
                    <li>Projection: for robots outside C_r, the sample coordinate is replaced by one policy step from their
                        position in the nearest node. Robots inside C_r keep the sampled cell.</li>
                    <li>The walk moves all robots in lockstep. Robots outside C_r arrive after one step and wait. Robots inside C_r move to
                        the neighbor with the smallest Manhattan distance to their target. Every such step reduces the
                        distance, so the walk always ends. A robot with no neighbor closer to its target is stuck, and the
                        expansion fails.</li>
                    <li>A vertex conflict or a swap on any step aborts the expansion. If some robot involved was outside C_r, all
                        robots involved are added to C_r. The addition is propagated to ancestors until one already contains
                        them, since the ancestors above it contain them too. If all robots involved were already in C_r, nothing
                        is updated.</li>
                    <li>If the walk ends on an existing vertex, nothing is added, which keeps T_f a tree. Otherwise the endpoint
                        is added with the nearest node's collision set. The loop stops as soon as the goal tuple becomes a
                        vertex, because sRRT does not improve a solution once it is found.</li>
                    <li>The result is the path root → goal, concatenated per agent without the duplicated segment heads and
                        trimmed after each agent's last move. The trimmed steps are waits at the goal and cost 0.</li>
                </ol>}
                ko={<ol>
                    <li>individual policy는 joint 트리를 만들기 전에 한 번 만든다. goal에서 시작해 free 셀을 훑는 BFS이고, parent의
                        동률은 고정된 이웃 순서(up, down, left, right)로 정한다. 논문은 policy를 RRT로 키우고 필요할 때 확장한다.
                        BFS 트리는 도달 가능한 모든 셀을 이미 덮으므로 확장할 필요가 없다.</li>
                    <li>goal에서의 policy 스텝은 제자리 대기다.</li>
                    <li>start 셀이 자기 policy 트리에 없으면 그곳에서 goal에 도달할 수 없다. 이때는 확장 0회로 즉시 실패한다.</li>
                    <li>root는 collision set이 빈 start tuple이다. node는 삽입 순서로 저장한다.</li>
                    <li>SAMPLE: 난수 하나로 goal bias를 정한다. bias가 걸리지 않으면 agent 순서대로 waypoint를 하나씩 균일하게
                        뽑는다.</li>
                    <li>NEAREST는 Manhattan 거리의 합 <InlineMath math="\sum_i \lvert x_i - y_i\rvert"/>로 트리 전체를 훑는다.
                        동률이면 삽입 index가 가장 낮은 것을 고른다.</li>
                    <li>Projection: C_r 밖의 robot은 sample 좌표를 nearest node의 위치에서 policy를 따라 한 스텝 간 위치로 바꾼다. C_r
                        안의 robot은 뽑은 셀을 그대로 쓴다.</li>
                    <li>walk은 모든 robot을 lockstep으로 움직인다. C_r 밖의 robot은 한 스텝 만에 도착해 기다린다. C_r 안의 robot은
                        target과 Manhattan 거리가 가장 가까운 이웃으로 움직인다. 스텝마다 거리가 줄어들므로 walk은 반드시 끝난다.
                        target에 더 가까운 이웃이 없는 robot은 더 나아갈 수 없고, 이때 확장은 실패한다.</li>
                    <li>walk의 어느 스텝에서든 vertex conflict나 swap이 나오면 확장을 중단한다. 관련된 robot 중 하나라도 C_r 밖에
                        있었다면 관련된 robot을 모두 C_r에 넣는다. 이 추가는 이미 그 robot들을 포함한 ancestor가 나올 때까지 위로
                        전파한다. 그 위의 ancestor들도 이미 포함하고 있기 때문이다. 관련된 robot이 모두 이미 C_r에 있었다면 아무것도
                        갱신하지 않는다.</li>
                    <li>walk이 기존 vertex에서 끝나면 아무것도 추가하지 않는다. 그래야 T_f가 트리로 유지된다. 아니면 nearest node의
                        collision set을 이어받아 끝점을 추가한다. sRRT는 찾은 해를 더 개선하지 않으므로 goal tuple이 vertex가 되는
                        순간 루프를 끝낸다.</li>
                    <li>결과는 root → goal 경로다. 구간마다 중복되는 첫 상태를 빼고 agent별로 이어 붙인 뒤 각 agent의 마지막 이동
                        이후를 잘라낸다. 잘라낸 스텝은 goal에서의 대기라 비용이 0이다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        On an open 2×5 grid robot 0 goes from (0,0) to (0,4) and robot 1 from (0,4) to (0,0). Both policies follow the upper
                        row. The table lists all iterations of the Python implementation with seed 1.{" "}
                        <InlineMath math="q_n"/> is the node inserted <InlineMath math="n"/>-th after the root <InlineMath math="q_0"/>.
                    </p>
                    <table>
                        <thead><tr><th>Iteration</th><th>Sample</th><th>Nearest, <InlineMath math="C_r"/></th><th>Projected sample</th><th>Result</th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>goal tuple</td><td><InlineMath math="q_0"/>, <InlineMath math="\varnothing"/></td><td>(0,1), (0,3)</td><td><InlineMath math="q_1"/> = (0,1), (0,3) is added with <InlineMath math="C_1 = \varnothing"/></td></tr>
                        <tr><td>2</td><td>goal tuple</td><td><InlineMath math="q_1"/>, <InlineMath math="\varnothing"/></td><td>(0,2), (0,2)</td><td>vertex conflict. <InlineMath math="C_1 = \{0,1\}"/>, propagated to <InlineMath math="C_0 = \{0,1\}"/></td></tr>
                        <tr><td>3</td><td>(0,4), (1,0)</td><td><InlineMath math="q_1"/>, <InlineMath math="\{0,1\}"/></td><td>(0,4), (1,0)</td><td>robot 0 follows the upper row, robot 1 goes down to (1,3) and along the lower row. <InlineMath math="q_2"/> is added</td></tr>
                        <tr><td>4</td><td>goal tuple</td><td><InlineMath math="q_2"/>, <InlineMath math="\{0,1\}"/></td><td>(0,4), (0,0)</td><td>robot 1 moves up. The goal tuple is reached</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Iterations 2 and 3 expand the same node. In iteration 2 the search space at <InlineMath math="q_1"/> is one path,
                        and the sample has no influence on it. After the update the same node can be extended toward any pair of
                        cells. The cost is 4 + 6 = 10, which is optimal here. The propagation to <InlineMath math="q_0"/> matters when the
                        conflict can only be avoided earlier. With seed 42 the third node is grown from the root, and
                        robot 1 waits at (0,4) until robot 0 has gone around on the lower row. That solution costs 15, because
                        the first collision-free walk is kept and never improved.
                    </p>
                </>}
                ko={<>
                    <p>
                        빈 2×5 격자에서 robot 0은 (0,0)에서 (0,4)로, robot 1은 (0,4)에서 (0,0)으로 간다. 두 policy 모두 윗줄을 따라간다. Python
                        구현을 seed 1로 실행한 모든 반복을 적었다. <InlineMath math="q_n"/>은 root <InlineMath math="q_0"/> 다음에{" "}
                        <InlineMath math="n"/>번째로 넣은 node다.
                    </p>
                    <table>
                        <thead><tr><th>반복</th><th>Sample</th><th>Nearest, <InlineMath math="C_r"/></th><th>Projection을 거친 sample</th><th>결과</th></tr></thead>
                        <tbody>
                        <tr><td>1</td><td>goal tuple</td><td><InlineMath math="q_0"/>, <InlineMath math="\varnothing"/></td><td>(0,1), (0,3)</td><td><InlineMath math="q_1"/> = (0,1), (0,3)을 <InlineMath math="C_1 = \varnothing"/>으로 추가한다</td></tr>
                        <tr><td>2</td><td>goal tuple</td><td><InlineMath math="q_1"/>, <InlineMath math="\varnothing"/></td><td>(0,2), (0,2)</td><td>vertex conflict. <InlineMath math="C_1 = \{0,1\}"/>이 되고 <InlineMath math="C_0 = \{0,1\}"/>로 전파된다</td></tr>
                        <tr><td>3</td><td>(0,4), (1,0)</td><td><InlineMath math="q_1"/>, <InlineMath math="\{0,1\}"/></td><td>(0,4), (1,0)</td><td>robot 0은 윗줄을 따라가고 robot 1은 (1,3)으로 내려가 아랫줄을 따라간다. <InlineMath math="q_2"/>를 추가한다</td></tr>
                        <tr><td>4</td><td>goal tuple</td><td><InlineMath math="q_2"/>, <InlineMath math="\{0,1\}"/></td><td>(0,4), (0,0)</td><td>robot 1이 위로 올라가 goal tuple에 도달한다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        반복 2와 3은 같은 node를 확장한다. 반복 2에서 <InlineMath math="q_1"/>의 탐색 공간은 경로 하나뿐이라 sample이 아무
                        영향을 주지 못한다. 집합이 갱신된 뒤에는 같은 node를 임의의 셀 쌍 쪽으로 확장할 수 있다. 비용은 4 + 6 = 10이고 이
                        예에서는 최적이다. <InlineMath math="q_0"/>으로의 전파는 충돌을 더 일찍 피해야만 하는 경우에 필요하다. seed 42에서는
                        세 번째 node가 root에서 자라고, robot 0이 아랫줄로 돌아가는 동안 robot 1이 (0,4)에서 기다린다. 이 해의 비용은 15다.
                        처음 찾은 충돌 없는 walk을 그대로 쓰고 개선하지 않기 때문이다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<>
                    <p>
                        The paper proves neither probabilistic completeness nor optimality for sRRT. Two weaker statements can be
                        proven for this implementation. Every returned plan is valid, and a solution whose path was built without
                        any coupling is optimal. Nothing can be said in advance about whether the robots will be coupled in a
                        given instance.
                    </p>
                </>}
                ko={<>
                    <p>
                        논문은 sRRT의 probabilistic completeness도 최적성도 증명하지 않는다. 이 구현에 대해서는 더 약한 두 가지를 증명할 수 있다.
                        반환하는 계획은 모두 유효하고, coupling 없이 만들어진 경로로 얻은 해는 최적이다. 주어진 instance에서 coupling이
                        일어날지는 미리 알 수 없다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (every returned plan is valid)", "정리 (반환하는 모든 계획은 유효하다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> The paths the planner returns are collision-free, and their cost is the total
                            number of steps the agents spend other than waiting at their own goals.
                        </p>
                        <p>
                            <strong>Proof.</strong> A tree edge exists only for a walk whose every step was checked: no two agents
                            enter one cell (vertex conflict) and no pair swaps cells (edge conflict). Consecutive segments along a
                            parent chain share a joint state, so their concatenation is also a conflict-free joint path. Trimming
                            removes the steps after an agent's last move. Those are waits at its own goal with cost 0, so neither
                            the cost nor the motion of the other agents changes. The cost is counted on the resulting paths, 1 for
                            every step that is not a wait at the agent's own goal. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> planner가 반환하는 경로들은 충돌하지 않고, 그 비용은 agent들이 자기 goal에서
                            기다리는 스텝을 제외한 스텝 수의 합이다.
                        </p>
                        <p>
                            <strong>증명.</strong> 트리 edge는 모든 스텝이 검사를 통과한 walk에 대해서만 존재한다. 두 agent가 한 셀에
                            들어가지 않고(vertex conflict) 서로 셀을 맞바꾸지도 않는다(edge conflict). parent chain에서 연속한 구간은
                            joint 상태 하나를 공유하므로, 이어 붙인 결과도 conflict-free한 joint 경로다. 각 agent의 마지막 이동 이후를
                            잘라내도 잘린 스텝은 자기 goal에서의 대기이고 비용이 0이다. 따라서 비용도 다른 agent의 움직임도 변하지
                            않는다. 비용은 이렇게 얻은 경로에서 자기 goal에서의 대기가 아닌 스텝마다 1씩 센 값이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem (a solution without coupling is optimal)", "정리 (coupling 없이 얻은 해는 최적이다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Suppose every expansion on the path from root to goal was made with an empty
                            collision set. Then the returned joint path costs <InlineMath math="\sum_i \ell_i"/>, where{" "}
                            <InlineMath math="\ell_i"/> is the length of agent <InlineMath math="i"/>'s individually optimal path,
                            and no feasible joint solution costs less.
                        </p>
                        <p>
                            <strong>Proof.</strong> With an empty collision set, every expansion moves every agent{" "}
                            <InlineMath math="i"/> along one edge of its BFS tree toward its goal. The concatenated path of each
                            agent is therefore a shortest path from start to goal. Waits at the goal cost 0, so its cost is{" "}
                            <InlineMath math="\ell_i"/>. Conversely, any feasible joint path contains a valid single-agent path for
                            each agent. Every move costs 1, so agent <InlineMath math="i"/> contributes at least{" "}
                            <InlineMath math="\ell_i"/>, and any joint solution costs at least{" "}
                            <InlineMath math="\sum_i \ell_i"/>. The returned path attains this bound and is optimal. The theorem does
                            not apply once robots are coupled. On <code>open01_swap</code> the policies collide head-on, and the
                            cost sRRT returns is above the optimum. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> root에서 goal까지의 경로에 있는 모든 확장이 빈 collision set으로 이루어졌다고 하자.
                            그러면 반환된 joint 경로의 비용은 <InlineMath math="\sum_i \ell_i"/>이고, 이보다 싼 joint 해는 없다. 여기서{" "}
                            <InlineMath math="\ell_i"/>는 agent <InlineMath math="i"/>의 개별 최적 경로 길이다.
                        </p>
                        <p>
                            <strong>증명.</strong> collision set이 비어 있으면 확장할 때마다 모든 agent <InlineMath math="i"/>가 자기
                            BFS 트리의 edge 하나를 따라 goal 쪽으로 움직인다. 따라서 이어 붙인 agent별 경로는 start에서 goal까지의 최단
                            경로다. goal에서의 대기는 비용이 0이므로 그 비용은 <InlineMath math="\ell_i"/>다. 반대로 어떤 유효한 joint
                            경로든 agent마다 유효한 단일 agent 경로를 포함한다. 이동 한 번의 비용이 1이므로 agent{" "}
                            <InlineMath math="i"/>의 비용은 최소 <InlineMath math="\ell_i"/>이고, joint 해의 비용은 최소{" "}
                            <InlineMath math="\sum_i \ell_i"/>다. 반환된 경로는 이 하한과 같으므로 최적이다. robot들이 결합되면 이 정리는
                            적용되지 않는다. <code>open01_swap</code>에서는 policy들이 정면으로 충돌하고, sRRT가 반환하는 비용은
                            최적값보다 크다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs the planner in your browser and shows two kinds of behavior. On{" "}
                    <code>open01_cross</code> and <code>maze01_two</code> no collision occurs. Every expansion moves both robots
                    one policy step, so their cells light up at the same time. The tree is a single line along the policies, and
                    the cost is the sum of the individual optima. On <code>open01_swap</code> the two policy paths meet head-on.
                    The collision adds both robots to the collision set of that node and of all its ancestors, and from then on
                    the tree grows like a plain joint-space RRT with goal-biased samples. You can drag the endpoints to set up
                    either case.
                </p>}
                ko={<p>
                    아래 sandbox는 planner를 브라우저에서 직접 실행하며, 두 가지 동작을 볼 수 있다. <code>open01_cross</code>와{" "}
                    <code>maze01_two</code>에서는 충돌이 없다. 확장할 때마다 두 robot이 policy를 따라 한 스텝씩 움직이므로 두 셀이
                    동시에 표시된다. 트리는 policy를 따라가는 선 하나이고 비용은 개별 최적값의 합이다.{" "}
                    <code>open01_swap</code>에서는 두 policy 경로가 정면으로 만난다. 충돌이 나면 두 robot이 그 node와 모든 ancestor의
                    collision set에 들어가고, 그때부터 트리는 goal-biased sample을 쓰는 plain joint-space RRT처럼 자란다. endpoint를
                    끌어 두 경우를 직접 만들어 볼 수 있다.
                </p>}
            />
            <Sandbox maxAgents={4} label={t(
                "Live sRRT sandbox. Draw walls or drag endpoints and the planner re-runs. While no collision occurs, each expansion moves all agents along their policies at once. After a collision, the robots involved join the collision set and move toward samples instead",
                "라이브 sRRT sandbox. 벽을 그리거나 endpoint를 끌면 다시 계획하고 재생한다. 충돌이 없는 동안에는 확장할 때마다 모든 agent가 policy를 따라 동시에 움직인다. 충돌이 나면 관련된 robot들이 collision set에 들어가 sample 쪽으로 움직인다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The Python and C++ implementations have the same structure, and the sandbox above runs a TypeScript port of
                    them. Every decision after sampling is integer arithmetic: sums of Manhattan distances, cell comparisons and
                    BFS ties decided by the fixed neighbor order. The radius rounding that MA-RRT* needs is not needed here. The
                    only floating-point values are the random draws. They come from the MINSTD Lehmer generator{" "}
                    <InlineMath math="s \leftarrow 16807\, s \bmod (2^{31}-1)"/>, <InlineMath math="u = s/(2^{31}-1)"/>, whose
                    state update is exact both in 64-bit integers and in JavaScript doubles. The same seed therefore gives the
                    same result in every language.
                </p>}
                ko={<p>
                    Python과 C++ 구현은 구조가 같고, 위 sandbox는 이를 TypeScript로 옮긴 엔진을 실행한다. sample을 뽑은 뒤의 판단은
                    모두 정수 계산이다. Manhattan 거리의 합, 셀 비교, 고정된 이웃 순서로 정하는 BFS 동률 처리가 그렇다. 그래서
                    MA-RRT*에서 했던 반지름 내림이 필요 없다. floating-point 값은 난수뿐이고, MINSTD Lehmer 생성기{" "}
                    <InlineMath math="s \leftarrow 16807\, s \bmod (2^{31}-1)"/>, <InlineMath math="u = s/(2^{31}-1)"/>에서 나온다.
                    상태 갱신은 64-bit 정수와 JavaScript double 모두에서 오차가 없으므로, seed가 같으면 언어와 상관없이 결과가 같다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/sampling/srrt.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/sampling/srrt.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/sampling/srrt.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/sampling/srrt.hpp`,
                            },
                            {
                                name: "cpp/src/sampling/srrt.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/sampling/srrt.cpp`,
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
                sRRT was presented by Wagner, Kang and Choset at ICRA 2012. The subdimensional expansion framework it uses
                (individual policies, collision sets and a search space of variable dimension) is described in full in Wagner and
                Choset's 2015 paper in Artificial Intelligence, together with the graph-search version M*. This page applies the
                2012 algorithm on a grid, as the MA-RRT* page does.
            </p>} ko={<p>
                sRRT는 Wagner, Kang, Choset가 ICRA 2012에서 발표했다. 여기서 쓰는 subdimensional expansion 프레임워크(individual
                policy, collision set, 차원이 변하는 탐색 공간)는 Wagner와 Choset의 2015년 Artificial Intelligence 논문이 graph
                search 버전인 M*와 함께 자세히 설명한다. 이 페이지는 MA-RRT* 페이지처럼 2012년 알고리즘을 격자에 적용한다.
            </p>} />
            <ol>
                <li>
                    G. Wagner, M. Kang, H. Choset,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2012.6225297" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic path planning for multiple robots with subdimensional expansion</em>
                    </a>,
                    ICRA, 2012.
                </li>
                <li>
                    G. Wagner, H. Choset,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2014.11.001" target="_blank" rel="noopener noreferrer">
                        <em>Subdimensional expansion for multirobot path planning</em>
                    </a>,
                    Artificial Intelligence 219, 2015.
                </li>
            </ol>
        </>
    )
}

export default SubdimensionalRrt
