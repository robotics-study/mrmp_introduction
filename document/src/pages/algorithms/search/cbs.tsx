import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runCbs} from "../../../libs/algorithms/cbs";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/search/cbs.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/search/cbs.hpp?raw";
import cppImpl from "../../../../../cpp/src/search/cbs.cpp?raw";

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 파라미터는 저장소의 configs/search/cbs.yaml과
// 같은 값: CT 확장 budget 256 (root가 첫 번째 확장으로 계산된다).
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runCbs(map, tasks, {max_ct_expansions: 256})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다. agent 상한은 4:
// coupled 탐색처럼 |V|^k가 아니라도 라이브 실행이 실시간으로 남게 하려는 선이다.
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

const Cbs = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Decoupled planning is fast but incomplete, because a fixed order can miss solutions that
                    exist. Coupled search is optimal and complete, but its state space is{" "}
                    <InlineMath math="|V|^k"/>. CBS never plans the agents jointly and is still optimal, and it
                    finds a solution whenever one exists. It does this by branching on the <em>conflicts</em>.
                    Every agent is planned alone under explicit constraints, using the space-time A* of the
                    prioritized page as the low level. Each resulting set of paths is a node of a{" "}
                    <strong>constraint tree</strong>. If the cheapest node still contains a conflict, the node is
                    split: one child forbids the first agent from that cell at that step, the other forbids the
                    second. Agents are coupled only at the cells and steps where they actually conflict.
                </p>}
                ko={<p>
                    decoupled 계획은 빠르지만 incomplete하다. 순서를 고정하기 때문에 있는 해를 놓칠 수 있다. coupled
                    탐색은 최적이고 complete하지만 상태 공간이 <InlineMath math="|V|^k"/>로 커진다. CBS는 agent들을 한꺼번에
                    계획하지 않으면서도 최적해를 주고, 해가 있으면 반드시 찾는다. 방법은 <em>conflict</em>를 기준으로
                    분기하는 것이다. 각 agent는 명시적인 constraint 아래에서 따로 계획하며, low level로는 prioritized planning
                    페이지의 space-time A*를 쓴다. 이렇게 얻은 경로 집합 하나가 <strong>constraint tree</strong>의 노드가
                    된다. 비용이 가장 작은 노드에 아직 conflict가 있으면 노드를 둘로 나눈다. 한 자식은 첫 번째
                    agent가 그 시각에 그 셀에 있는 것을 금지하고, 다른 자식은 두 번째 agent에게 같은 것을 금지한다.
                    agent들은 실제로 충돌한 셀과 시각에서만 서로 묶인다.
                </p>}
            />

            <h2>{t("The Constraint Tree", "Constraint tree")}</h2>
            <T
                en={<>
                    <p>
                        A node of the constraint tree (CT) holds a whole <em>solution</em>: one space-time path
                        per agent, plus the constraints those paths obey. The root has no constraints, so its
                        solution is every agent's unconstrained shortest path. The high level repeatedly pops the
                        cheapest node and scans its solution for a conflict. It stops if there is none and
                        branches otherwise.
                    </p>
                    <BlockMath math="N = (\{C_0, \dots, C_{k-1}\},\; (p_0, \dots, p_{k-1})), \qquad \mathrm{cost}(N) = \sum_i \bigl(\operatorname{len}(p_i) - 1\bigr)"/>
                    <Terms items={[
                        ["C_i", <>Constraint set of agent <InlineMath math="i"/>. A vertex constraint{" "}
                            <InlineMath math="(c, t)"/> forbids cell <InlineMath math="c"/> at time{" "}
                            <InlineMath math="t"/>. An edge constraint forbids traversing the pair{" "}
                            <InlineMath math="\{c, d\}"/> in either direction during one step</>],
                        ["p_i", <>Path of agent <InlineMath math="i"/>, a shortest one among those that satisfy
                            its constraints. Found by space-time A*</>],
                        ["\\mathrm{cost}", <>Sum of the path lengths (sum-of-costs). The queue is best-first on
                            this value, with ties broken by creation order (FIFO)</>],
                    ]}/>
                    <p>
                        The conflict to branch on is chosen by a fixed rule. All agent pairs are scanned at once,
                        and the earliest conflict is taken. Ties are broken by cell row, then column, then pair
                        order. For an edge conflict the lexicographically smaller cell is stored as{" "}
                        <InlineMath math="c"/> and the larger as <InlineMath math="d"/>, without a direction. A
                        child that forbids the pair to agent <InlineMath math="i"/> therefore forbids traversing it
                        in either direction at that step. No solution is lost, because in a conflict-free plan at
                        most one of the two agents uses that edge at that step.
                    </p>
                </>}
                ko={<>
                    <p>
                        constraint tree(CT)의 노드에는 해(solution) 하나가 통째로 들어 있다. agent별 space-time 경로와, 그
                        경로들이 지키는 constraint다. root에는 constraint가 없으므로 root의 해는 각 agent의 제약 없는
                        최단 경로다. high level은 비용이 가장 작은 노드를 pop해 그 해에 conflict가 있는지 확인한다.
                        없으면 끝내고, 있으면 분기한다.
                    </p>
                    <BlockMath math="N = (\{C_0, \dots, C_{k-1}\},\; (p_0, \dots, p_{k-1})), \qquad \mathrm{cost}(N) = \sum_i \bigl(\operatorname{len}(p_i) - 1\bigr)"/>
                    <Terms items={[
                        ["C_i", <>agent <InlineMath math="i"/>의 constraint 집합. vertex constraint{" "}
                            <InlineMath math="(c, t)"/>는 시각 <InlineMath math="t"/>에 셀 <InlineMath math="c"/>에 있는
                            것을 금지한다. edge constraint는 한 스텝에 두 셀 <InlineMath math="\{c, d\}"/> 사이를 어느
                            방향으로든 지나는 것을 금지한다</>],
                        ["p_i", <>agent <InlineMath math="i"/>의 경로. 자기 constraint를 지키는 경로 중 가장 짧은
                            것이며 space-time A*로 찾는다</>],
                        ["\\mathrm{cost}", <>경로 길이의 합(sum-of-costs). queue는 이 값 기준 best-first이고 동률은
                            생성 순서(FIFO)로 깬다</>],
                    ]}/>
                    <p>
                        분기에 쓸 conflict는 정해진 규칙으로 고른다. 모든 agent 쌍을 한꺼번에 훑어 가장 이른 시각의
                        conflict를 택하고, 동률이면 셀의 row, col, pair 순서로 정한다. edge conflict는 두 셀 중
                        lexicographic 순서로 작은 쪽을 <InlineMath math="c"/>, 큰 쪽을 <InlineMath math="d"/>로 저장하고 방향은
                        기록하지 않는다. 그래서 agent <InlineMath math="i"/>에게 이 쌍을 금지한 자식에서는 그 스텝에
                        어느 방향으로도 지날 수 없다. conflict가 없는 계획에서는 그 스텝에 이 edge를 쓰는 agent가
                        둘 중 많아야 하나이므로, 방향을 무시해도 해를 잃지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Sum-of-costs optimal.</strong> The first conflict-free node popped is
                            optimal (proof below). On the three demo scenarios CBS gives the same costs as
                            joint-space search, 66 / 33 / 30, without searching{" "}
                            <InlineMath math="V^k"/>.
                        </li>
                        <li>
                            <strong>Finds a solution whenever one exists, but may not terminate otherwise.</strong>{" "}
                            If the queue empties, every branch has been cut off by its own constraints and no
                            joint plan exists. An unsolvable instance does not always reach that point. In some
                            of them the conflict keeps moving to later steps forever. The implementation
                            therefore takes a budget, <InlineMath math="256"/> constraint-tree expansions by
                            default with the root counted as the first. Running out of budget means that no
                            solution was found within it, and says nothing about unsolvability.
                        </li>
                        <li>
                            <strong>Cost depends on conflicts.</strong> Every low-level search is a single-agent
                            search, and the tree branches only where agents collide. In the worst case the tree
                            is exponential in the number of conflicts that must be resolved. In the maze
                            CBS spends 2,753 single-agent expansions against joint-space search's 10,344
                            joint states, for the same cost of 66. On <code>open01_swap</code>, where two agents
                            meet head-on, it is the other way around: joint-space search expands 92 states
                            and CBS 574. CBS is efficient when agents interfere little.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>Sum-of-costs 최적.</strong> conflict 없이 pop된 첫 노드가 최적해다(증명은 아래).
                            데모의 세 시나리오에서 비용은 joint-space 탐색과 같은 66 / 33 / 30이고,{" "}
                            <InlineMath math="V^k"/>를 탐색하지 않고 이 값을 얻는다.
                        </li>
                        <li>
                            <strong>해가 있으면 반드시 찾지만, 없으면 끝나지 않을 수 있다.</strong> queue가 비었다면
                            모든 branch가 자기 constraint 때문에 실패한 것이고, joint 계획은 존재하지 않는다. 그러나 풀 수
                            없는 instance에서 항상 queue가 비는 것은 아니다. conflict가 계속 더 늦은 시각으로 밀리기만
                            하는 경우가 있다. 그래서 구현에는 budget이 있다. 기본값은 constraint tree 확장{" "}
                            <InlineMath math="256"/>회이고 root를 첫 번째로 센다. budget을 다 썼다는 것은 그 안에서 해를
                            찾지 못했다는 뜻일 뿐, 해가 없다는 증거는 아니다.
                        </li>
                        <li>
                            <strong>비용은 conflict에 달려 있다.</strong> low level 탐색은 언제나 agent 하나에 대한
                            탐색이고, 트리는 agent들이 충돌할 때만 갈라진다. 최악의 경우 트리 크기는 해소해야 할
                            conflict 수에 지수적이다. 미로에서 CBS는 single-agent 확장을 2,753번 하고, joint-space
                            탐색은 joint 상태를 10,344개 확장한다. 비용은 둘 다 66이다. 두 agent가 정면으로 마주치는{" "}
                            <code>open01_swap</code>에서는 반대다. joint-space 탐색은 92개만 확장하는데 CBS는 574개를
                            확장한다. CBS는 agent들이 서로 적게 간섭할 때 효율적이다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    There are two nested loops. The inner search is the space-time A* of the prioritized page with
                    reservations replaced by constraints. Branching, best-first ordering and conflict selection
                    all happen in the outer loop.
                </p>}
                ko={<p>
                    루프 두 개가 중첩된 구조다. 안쪽 탐색은 prioritized planning 페이지의 space-time A*에서 예약을 constraint로
                    바꾼 것이다. 분기, best-first 순서, conflict 선택은 모두 바깥 루프에서 한다.
                </p>}
            />
            <Pseudocode code={`# root expansion (counts as the budget's first pop): every agent planned unconstrained
for k = 0 … K−1: p_k ← A*(start_k, goal_k, C_k = ∅)                      # 1
if any p_k = None: return failure                                        # 2
queue ← [(Σₖ (len(p_k) − 1), seq₁)];  ct ← 1                             # 3
while queue ≠ ∅ and ct < budget:                                         # 4
    (cost, _, N) ← pop_min(queue);  ct ← ct + 1                          # 5
    conflict ← earliest over all pairs in N.paths                        # 6
    if none: emit paths in agent order; return success                   # 7
    for a ∈ (i, j): C_a += constraint(kind, cell, to, t)                  # 8
        p′_a ← A*(start_a, goal_a, C_a)                                   # 9
        if p′_a ≠ None: push (cost − len(p_a) + len(p′_a), seq_next)      # 10
return failure (queue empty: no plan exists; ct = budget: undecided)     # 11`}
            />
            <T
                en={<ol>
                    <li>The root is expanded at construction. Every agent is planned without constraints, in
                        index order.</li>
                    <li>If one of these searches fails, the whole instance fails. A goal that cannot be reached
                        without constraints cannot be reached with them, because constraints only remove
                        paths.</li>
                    <li>The queue key is (sum-of-costs, creation sequence), so the search is best-first with FIFO
                        tie-breaks. The root counts as the first expansion of the budget.</li>
                    <li>The loop runs while the queue is non-empty and the budget is unspent. The second proof
                        below explains why the budget is needed.</li>
                    <li>Popping takes the cheapest node (ties by creation order) and uses one unit of budget.{" "}
                        <code>expanded_nodes</code> counts every low-level pop across all sub-searches, including
                        those of discarded children. This is the number shown in the sandbox.</li>
                    <li>The conflict scan returns the earliest conflict over all pairs. Ties are broken by cell
                        row, then column, then pair order <InlineMath math="i \lt j"/>. Vertex and edge conflicts
                        are kept distinct, and an edge conflict stores its cell pair without a direction.</li>
                    <li>If there is no conflict, the node's solution is conflict-free, and best-first order makes
                        it optimal (proof below). The paths are returned.</li>
                    <li>Branching creates one child per conflicting agent, in pair order. Each child adds one
                        constraint to one agent. A vertex constraint on an agent's own start cell at{" "}
                        <InlineMath math="t=0"/> cannot be satisfied, so that child is discarded immediately.</li>
                    <li>Only the constrained agent is re-planned, against its full constraint list. The horizon
                        argument also carries over. Nothing is constrained past the last constrained step, so
                        every feasible plan has an equivalent of length ≤ (last constrained step) + |reachable|.</li>
                    <li>A child whose sub-search fails is not pushed. For a child that is kept the other agents'
                        paths are unchanged, so its cost is the parent's cost minus the old path's cost plus the
                        new one's. It is pushed with the next sequence number.</li>
                    <li>Leaving the loop means failure. An empty queue proves that the instance is unsolvable. A
                        spent budget only means that no solution was found within it.</li>
                </ol>}
                ko={<ol>
                    <li>root는 만들 때 바로 확장한다. 모든 agent를 constraint 없이 index 순서로 계획한다.</li>
                    <li>이 중 하나라도 실패하면 instance 전체가 실패다. constraint는 경로를 없애기만 하므로,
                        constraint 없이도 갈 수 없는 goal은 constraint를 더해도 갈 수 없다.</li>
                    <li>queue의 키는 (sum-of-costs, 생성 순서)다. FIFO tie-break를 쓰는 best-first 탐색이 된다. root를
                        budget의 첫 번째 확장으로 센다.</li>
                    <li>queue가 비지 않았고 budget이 남아 있는 동안 반복한다. budget이 필요한 이유는 아래 두 번째
                        증명에서 다룬다.</li>
                    <li>비용이 가장 작은 노드(동률은 생성 순서)를 pop하고 budget을 하나 쓴다.{" "}
                        <code>expanded_nodes</code>는 버려진 자식까지 포함해 모든 sub-search의 low-level pop을 센 값이며,
                        sandbox에 표시되는 수가 이것이다.</li>
                    <li>모든 pair를 훑어 가장 이른 시각의 conflict를 고른다. 동률은 셀의 row, col, pair 순서{" "}
                        <InlineMath math="i \lt j"/>로 깬다. vertex와 edge는 구분하고, edge conflict에는 방향 없이 두
                        셀을 저장한다.</li>
                    <li>conflict가 없으면 그 노드의 해에는 충돌이 없고, best-first 순서 덕분에 최적이다(증명은
                        아래). 경로를 반환하고 끝낸다.</li>
                    <li>conflict에 관련된 agent마다 자식을 하나씩, pair 순서로 만든다. 각 자식은 한 agent에
                        constraint 하나를 더한다. agent의 start 셀에 <InlineMath math="t=0"/>의 vertex constraint가
                        걸리면 지킬 방법이 없으므로 그 자식은 바로 버린다.</li>
                    <li>constraint가 추가된 agent만 자기 constraint 전체를 지키도록 다시 계획한다. horizon 논의도
                        그대로 적용된다. 마지막 constraint의 시각이 지나면 더 이상 제약이 없으므로, 모든 허용되는 계획에는
                        길이가 (마지막 constraint 시각) + |reachable| 이하인 동등한 계획이 있다.</li>
                    <li>sub-search가 실패한 자식은 push하지 않는다. 남은 자식에서는 다른 agent의 경로가
                        그대로이므로, 부모의 비용에서 이전 경로의 비용을 빼고 새 경로의 비용을 더하면 된다. 다음
                        순서 번호를 붙여 push한다.</li>
                    <li>루프를 빠져나오면 실패다. queue가 비어서 나왔다면 해가 없다는 증명이고, budget이 떨어져서
                        나왔다면 budget 안에서 찾지 못했다는 뜻일 뿐이다.</li>
                </ol>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    CBS returns an optimal solution whenever one exists, without searching the joint space. It does
                    not guarantee termination on unsolvable instances. The proofs below cover both statements.
                </p>}
                ko={<p>
                    CBS는 joint 공간을 탐색하지 않으면서, 해가 있으면 최적해를 반환한다. 다만 풀 수 없는 instance에서는
                    종료를 보장하지 않는다. 아래 증명에서 두 가지를 차례로 다룬다.
                </p>}
            />
            <Proof title={t("Theorem (optimality)", "정리 (최적성)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> If CBS pops a node whose solution is conflict-free, that
                            solution minimizes <InlineMath math="\sum_k T_k"/> over all joint plans. If a joint
                            plan exists, such a node is eventually popped.
                        </p>
                        <p>
                            <strong>Nodes that permit an optimal plan.</strong> Fix an optimal joint plan{" "}
                            <InlineMath math="S^{*}"/> of cost <InlineMath math="\mathrm{OPT}"/> and say that a CT node{" "}
                            <InlineMath math="N"/> <em>permits</em> <InlineMath math="S^{*}"/> if <InlineMath math="S^{*}"/> satisfies every constraint in it. The
                            root permits <InlineMath math="S^{*}"/>. In a node that permits it, each path is at most as long as the
                            corresponding path of <InlineMath math="S^{*}"/>, since that path is feasible under the
                            constraints. So its cost is at most <InlineMath math="\mathrm{OPT}"/> and its
                            sub-searches never fail.
                        </p>
                        <p>
                            When such a node is popped with a conflict at <InlineMath math="(x,t)"/> between
                            agents <InlineMath math="i"/> and <InlineMath math="j"/>, at least one child
                            permits <InlineMath math="S^{*}"/>. If neither did, <InlineMath math="S^{*}"/> would itself have{" "}
                            <InlineMath math="i"/> and <InlineMath math="j"/> in conflict there, a contradiction. As
                            long as the search has not succeeded, the queue therefore always contains such a
                            node.
                        </p>
                        <p>
                            <strong>Termination.</strong> Because of that node, every popped node has cost at most{" "}
                            <InlineMath math="\mathrm{OPT}"/>. If the search never ended, infinitely many such nodes
                            would be popped. The tree is binary, so it would contain an infinite branch of them.
                            Along a branch each new constraint forbids what the current solution does, so no path
                            tuple repeats. But only finitely many path tuples have cost ≤{" "}
                            <InlineMath math="\mathrm{OPT}"/>, a contradiction. On a solvable instance some
                            conflict-free node is therefore popped.
                        </p>
                        <p>
                            <strong>Optimality.</strong> The popped node has cost ≤{" "}
                            <InlineMath math="\mathrm{OPT}"/>. Its solution is a feasible joint plan, so its cost is
                            also ≥ <InlineMath math="\mathrm{OPT}"/>. The two are equal and the solution is
                            optimal. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> CBS가 conflict 없는 노드를 pop하면 그 해는 모든 joint 계획 중{" "}
                            <InlineMath math="\sum_k T_k"/>가 최소다. joint 계획이 존재하면 언젠가 그런 노드를 pop한다.
                        </p>
                        <p>
                            <strong>최적 계획을 permit하는 노드.</strong> 비용이 <InlineMath math="\mathrm{OPT}"/>인 최적 joint 계획{" "}
                            <InlineMath math="S^{*}"/>를 하나 고정한다. <InlineMath math="S^{*}"/>가 노드의 constraint를
                            모두 지키면 그 노드가 <InlineMath math="S^{*}"/>를 <em>permit</em>한다고 한다. root는 <InlineMath math="S^{*}"/>를 permit한다. 이런 노드에서는{" "}
                            <InlineMath math="S^{*}"/>의 경로가 constraint를 지키므로, 노드의 각 경로는{" "}
                            <InlineMath math="S^{*}"/>의 대응하는 경로보다 길지 않다. 따라서 비용은{" "}
                            <InlineMath math="\mathrm{OPT}"/> 이하이고 sub-search가 실패하는 일도 없다.
                        </p>
                        <p>
                            이런 노드가 agent <InlineMath math="i"/>와 <InlineMath math="j"/>의{" "}
                            <InlineMath math="(x,t)"/> conflict를 가진 채 pop되면, 두 자식 중 적어도 하나는 <InlineMath math="S^{*}"/>를 permit한다.
                            둘 다 아니라면 <InlineMath math="S^{*}"/>에서도 <InlineMath math="i"/>와{" "}
                            <InlineMath math="j"/>가 그 자리에서 충돌한다는 뜻이므로 모순이다. 따라서 탐색이 성공하기
                            전까지 queue에는 항상 그런 노드가 있다.
                        </p>
                        <p>
                            <strong>종료.</strong> 이 노드가 있으므로 pop되는 모든 노드의 비용은{" "}
                            <InlineMath math="\mathrm{OPT}"/> 이하다. 탐색이 끝나지 않는다면 그런 노드가 무한히 많이
                            pop된다. 트리는 이진 트리이므로 그런 노드로만 이루어진 무한한 branch가 있어야 한다. 그런데
                            가지를 따라 추가되는 constraint는 매번 현재 해가 하던 일을 금지하므로 같은 경로 tuple이
                            다시 나오지 않는다. 비용이 <InlineMath math="\mathrm{OPT}"/> 이하인 경로 tuple은 유한하므로
                            모순이다. 따라서 풀 수 있는 instance에서는 conflict 없는 노드가 언젠가 pop된다.
                        </p>
                        <p>
                            <strong>최적성.</strong> 그렇게 pop된 노드의 비용은 <InlineMath math="\mathrm{OPT}"/> 이하다.
                            그 해는 실행 가능한 joint 계획이므로 비용은 <InlineMath math="\mathrm{OPT}"/> 이상이기도 하다.
                            따라서 두 값이 같고 해는 최적이다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem (an empty queue proves unsolvability, but a budget is still needed)", "정리 (빈 queue는 해가 없음을 증명하지만, 그래도 budget이 필요하다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> If the queue empties, no joint plan exists. The converse
                            fails: on some unsolvable instances the queue never empties, so the search
                            needs an expansion budget.
                        </p>
                        <p>
                            <strong>Proof.</strong> Suppose a joint plan <InlineMath math="S^{*}"/> exists. By the
                            optimality proof the queue contains a node that permits <InlineMath math="S^{*}"/> until the search succeeds, so it
                            cannot be empty. An empty queue therefore means that no plan exists.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>Why the converse fails.</strong> Take two agents that must exchange ends in a
                            corridor of width one. Forbidding agent <InlineMath math="i"/> from cell{" "}
                            <InlineMath math="x"/> at step <InlineMath math="t"/> makes it wait or detour, and the
                            two agents meet head-on again at a later step. The sub-searches keep succeeding because
                            an agent can wait, so new branches keep appearing and the conflicts move to ever later
                            steps. The tree grows without bound. When the budget runs out, all that can be
                            reported is that no solution was found within it.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> queue가 비면 joint 계획이 존재하지 않는다. 역은 성립하지 않는다. 풀 수
                            없는 instance 중에는 queue가 끝내 비지 않는 것이 있고, 그래서 확장 budget이 필요하다.
                        </p>
                        <p>
                            <strong>증명.</strong> joint 계획 <InlineMath math="S^{*}"/>가 존재한다고 하자. 최적성
                            증명에서 보았듯이 탐색이 성공할 때까지 queue에는 <InlineMath math="S^{*}"/>를 permit하는 노드가 있으므로 queue는 빌 수 없다.
                            따라서 queue가 비었다면 계획이 없는 것이다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>역이 성립하지 않는 이유.</strong> 폭 1 통로에서 두 agent가 양 끝을 맞바꿔야 하는
                            경우를 생각한다. agent <InlineMath math="i"/>가 시각 <InlineMath math="t"/>에 셀{" "}
                            <InlineMath math="x"/>에 있는 것을 금지하면, 그 agent는 기다리거나 물러났다가 더 늦은 시각에
                            다시 상대와 마주친다. 기다릴 수 있으므로 sub-search는 계속 성공하고, 새 branch가 계속 생기면서
                            conflict의 시각만 늦어진다. 트리는 끝없이 커진다. budget이 떨어졌을 때 말할 수 있는 것은 그
                            안에서 해를 찾지 못했다는 것뿐이다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. On{" "}
                    <code>open01_cross</code> the root's two paths already miss each other at
                    the crossing (agent 0 passes cell (10,9) one step before agent 1 arrives). There is nothing to
                    branch on, and the 35 expansions are those of two plain A* searches. On{" "}
                    <code>maze01_two</code> the root paths swap cells (2,9)↔(3,9) at step 23. That is one edge
                    conflict and one branch. The re-planned path keeps length 33, so the cost stays 66. On{" "}
                    <code>open01_swap</code> the agents meet head-on in the middle of the row. The first conflict is a
                    vertex conflict at <InlineMath math="(10,9)@7"/>, followed by two edge conflicts and four more
                    vertex conflicts around the same cells at step 8. The tree goes through seven conflicts and 574
                    expansions, where joint-space search needed 92. A red X marks each selected conflict (both cells
                    for a swap), and dashed rectangles mark the constraints it produces. Expansions are colored per
                    agent. Drag the endpoints to create your own conflicts. The budget is 256 CT expansions, so if
                    you build a corridor that cannot be solved, the search stops there.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. <code>open01_cross</code>에서는 root의 두 경로가
                    교차점을 서로 다른 시각에 지난다(agent 0이 agent 1보다 한 스텝 먼저 (10,9)를 지난다). 분기할 conflict가
                    없으므로 확장 35개는 A*를 두 번 돌린 값이다. <code>maze01_two</code>에서는 root의 두 경로가 스텝
                    23에서 (2,9)↔(3,9)를 맞바꾼다. edge conflict 하나로 한 번 분기하고, 다시 계획한 경로의 길이도 33이라
                    비용은 66 그대로다. <code>open01_swap</code>에서는 두 agent가 행 한가운데에서 정면으로 마주친다. 첫
                    conflict는 <InlineMath math="(10,9)@7"/>의 vertex conflict이고, 이어서 스텝 8에 그 주변 셀에서 edge
                    conflict 두 개와 vertex conflict 네 개가 나온다. conflict 7개를 거치는 동안 574개를 확장하는데,
                    joint-space 탐색은 92개였다. 빨간 X는 선택된 conflict(맞바꿈이면 두 셀 모두), 점선 사각형은 거기서
                    나온 constraint다. 확장은 agent별 색으로 표시된다. endpoint를 끌어 직접 conflict를 만들어 볼 수
                    있다. budget은 CT 확장 256회이므로, 풀 수 없는 통로를 만들면 그 지점에서 멈춘다.
                </p>}
            />
            <Sandbox maxAgents={4} label={t(
                "Live cbs sandbox. Draw walls or drag endpoints to re-plan and replay. Red X: conflict, dashed rectangle: constraint",
                "라이브 cbs sandbox. 벽을 그리거나 endpoint를 끌면 다시 계획하고 재생한다. 빨간 X는 conflict, 점선 사각형은 constraint",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version.
                    All three use the same neighbor order, the same <InlineMath math="(f, \text{seq})"/> tie-break
                    inside the sub-searches and the same <InlineMath math="(\mathrm{cost}, \text{seq})"/> queue
                    order, so they produce the same trace on the same scenario. In the trace the root expansions
                    come first in agent-index order. Each pop then emits its <code>conflict_found</code>, followed
                    by <code>constraint_added</code> and the re-planning expansions for each child.{" "}
                    <code>path_found</code> appears only for the final solution. The code below is the repository
                    source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 이웃 순서, sub-search의{" "}
                    <InlineMath math="(f, \text{seq})"/> tie-break,{" "}
                    <InlineMath math="(\mathrm{cost}, \text{seq})"/> queue 순서가 같아서 같은 시나리오에서 같은 trace를
                    낸다. trace에는 root의 확장이 agent index 순서로 먼저 나온다. 그다음 pop할 때마다{" "}
                    <code>conflict_found</code>가 나오고, 자식별로 <code>constraint_added</code>와 replanning의 확장이
                    이어진다. <code>path_found</code>는 최종 해에만 나온다. 아래 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/search/cbs.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/search/cbs.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/search/cbs.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/search/cbs.hpp`,
                            },
                            {
                                name: "cpp/src/search/cbs.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/search/cbs.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "Python planner and its C++ counterpart, from the repository sources",
                    "저장소의 Python planner와 C++ 구현",
                )}
            />

            <h2>References</h2>
            <T en={<p>
                CBS was introduced by Sharon, Stern, Felner and Sturtevant, first at AAAI 2012 and then in the
                journal version, which this implementation follows. The second paper standardizes the MAPF
                definitions.
            </p>} ko={<p>
                CBS는 Sharon, Stern, Felner, Sturtevant가 제안했다. 2012년 AAAI에 먼저 발표되었고, 이 구현은 저널
                논문을 따른다. 두 번째는 MAPF의 용어와 정의를 정리한 논문이다.
            </p>} />
            <ol>
                <li>
                    G. Sharon, R. Stern, A. Felner, N. R. Sturtevant,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2014.11.006" target="_blank" rel="noopener noreferrer">
                        <em>Conflict-based search for optimal multi-agent pathfinding</em>
                    </a>,
                    Artificial Intelligence, 2015.
                </li>
                <li>
                    R. Stern et al.,{" "}
                    <a href="https://doi.org/10.1609/socs.v10i1.18510" target="_blank" rel="noopener noreferrer">
                        <em>Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks</em>
                    </a>,
                    SoCS, 2019.
                </li>
            </ol>
        </>
    )
}

export default Cbs
