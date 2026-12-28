import {T, useTr} from "../../libs/i18n";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import Terms from "../../components/math/Terms";

// decentralized 섹션 소개 페이지 — 계획이라는 매개체 자체를 버린 자리에서 문제를 다시
// 세운다. search 섹션이 우선순위를 어떻게 실행 중에 적용하는지(PIBT),
// 이를 time window로 일반화한 방법(winPIBT)에서 무엇이 남고 무엇이 사라지는지 다룬다.
const DecentralizedPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Most algorithms in the previous sections compute complete paths first and execute them afterwards. The
                    algorithms in this section decide while the agents are moving. At every timestep each agent chooses its next
                    cell based on the current positions and priorities of the others. The question is therefore which agent moves
                    where at this step, and which agent has to make room.
                </p>}
                ko={<p>
                    앞 섹션의 알고리즘은 대부분 전체 경로를 먼저 계산하고 그다음에 실행한다. 이 섹션의 알고리즘은 agent가 움직이는
                    동안 결정한다. 매 스텝 각 agent는 다른 agent의 현재 위치와 우선순위를 보고 다음 셀을 고른다. 따라서 이번 스텝에
                    어느 agent가 어디로 가고 어느 agent가 비켜야 하는지가 문제가 된다.
                </p>}
            />

            <h2>{t("The Problem at Each Timestep", "스텝 단위의 문제 정의")}</h2>
            <T
                en={<>
                    <p>
                        The setting is the same MAPF problem as in the search section: a graph{" "}
                        <InlineMath math="G = (V, E)"/>, <InlineMath math="k"/> agents and fixed goals. Instead of computing a set
                        of paths, we look for a rule that takes the cells and priorities of all agents at time{" "}
                        <InlineMath math="t"/> and returns their cells at <InlineMath math="t + 1"/>. The rule must prevent two kinds
                        of collision. Two agents may not choose the same cell, so a cell that is already taken is no longer
                        available. Two agents may not swap cells either, so an agent that has to make room may not move into the
                        cell of the agent pushing it. The run ends when all agents are on their goals at the same time, and the
                        cells visited along the way are the resulting paths.
                    </p>
                    <BlockMath math="\begin{gathered} \bigl(c_1^{t+1}, \dots, c_k^{t+1}\bigr) = F\bigl(c^{t}, p^{t}\bigr), \\[6pt] c_i^{t+1} \in N(c_i^{t}) \cup \{c_i^{t}\}, \quad c_i^{t+1} \ne c_j^{t+1}, \quad \neg\bigl(c_i^{t+1} = c_j^{t} \wedge c_j^{t+1} = c_i^{t}\bigr) \end{gathered}"/>
                    <Terms items={[
                        ["c_i^{t}", <>new term: cell of agent <InlineMath math="i"/> at step <InlineMath math="t"/>. <InlineMath math="c^{t}"/> collects the cells of all agents</>],
                        ["p^{t}", <>new term: priorities of all agents at step <InlineMath math="t"/></>],
                        ["F", <>new term: the decision rule. It is evaluated once per step</>],
                        ["N(c)", <>new term: free cells adjacent to <InlineMath math="c"/></>],
                        ["i \\ne j", <>every pair of agents. The two conditions exclude vertex conflicts and swaps</>],
                    ]}/>
                    <p>
                        A valid choice always exists, because all agents may wait. The difficulty is progress: the rule must not
                        only avoid collisions but also move the agents toward their goals.
                    </p>
                    <p>
                        Such a rule cannot detect that an instance is unsolvable. If the step budget runs out, we only know that no
                        solution was found in time. The guarantee is weaker than completeness. If every pair of adjacent free cells
                        lies on a cycle, each agent reaches its goal at some point, though not necessarily at the same time as the
                        others. On tree-shaped maps the agents can deadlock.
                    </p>
                </>}
                ko={<>
                    <p>
                        문제는 search 섹션과 같은 MAPF다. 그래프 <InlineMath math="G = (V, E)"/>와{" "}
                        <InlineMath math="k"/>대의 agent, 고정된 goal이 주어진다. 다만 경로의 집합을 미리 계산하는 대신, 시각{" "}
                        <InlineMath math="t"/>의 셀과 우선순위를 받아 <InlineMath math="t + 1"/>의 셀을 정하는 규칙을 찾는다. 이
                        규칙은 두 가지 충돌을 막아야 한다. 두 agent가 같은 셀을 고르면 안 되므로 이미 선택된 셀은 후보에서 뺀다.
                        두 agent가 셀을 맞바꿔도 안 되므로, 비켜야 하는 agent는 자신을 미는 agent의 셀로 들어갈 수 없다. 모든
                        agent가 동시에 goal에 있으면 실행을 끝내고, 그동안 지나온 셀이 경로가 된다.
                    </p>
                    <BlockMath math="\begin{gathered} \bigl(c_1^{t+1}, \dots, c_k^{t+1}\bigr) = F\bigl(c^{t}, p^{t}\bigr), \\[6pt] c_i^{t+1} \in N(c_i^{t}) \cup \{c_i^{t}\}, \quad c_i^{t+1} \ne c_j^{t+1}, \quad \neg\bigl(c_i^{t+1} = c_j^{t} \wedge c_j^{t+1} = c_i^{t}\bigr) \end{gathered}"/>
                    <Terms items={[
                        ["c_i^{t}", <>새로 추가된 항. 스텝 <InlineMath math="t"/>에 agent <InlineMath math="i"/>가 있는 셀. <InlineMath math="c^{t}"/>는 모든 agent의 셀을 모은 것이다</>],
                        ["p^{t}", <>새로 추가된 항. 스텝 <InlineMath math="t"/>에서 모든 agent의 우선순위</>],
                        ["F", <>새로 추가된 항. 결정 규칙. 스텝마다 한 번 계산한다</>],
                        ["N(c)", <>새로 추가된 항. <InlineMath math="c"/>에 인접한 free 셀의 집합</>],
                        ["i \\ne j", <>모든 agent 쌍. 두 조건이 vertex conflict와 swap을 막는다</>],
                    ]}/>
                    <p>
                        모두가 기다리면 되므로 조건을 만족하는 선택은 항상 있다. 어려운 것은 진전이다. 규칙은 충돌을 피하는 데 그치지 않고
                        agent들을 goal 쪽으로 움직여야 한다.
                    </p>
                    <p>
                        이런 규칙으로는 풀 수 없는 instance를 가려낼 수 없다. step budget을 다 쓰면 그 안에 해를 찾지 못했다는 것만
                        알 수 있다. 보장도 completeness보다 약하다. 인접한 빈 셀의 모든 쌍이 어떤 cycle에 속하면 각 agent가 언젠가 goal에
                        도달하지만, 모두가 동시에 도달한다는 보장은 없다. 트리 모양 맵에서는 agent들이 deadlock에 빠질 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Why Not Plan Complete Paths", "전체 경로를 미리 계획하지 않는 이유")}</h2>
            <T
                en={<p>
                    Planning complete paths is expensive. Joint-space search faces up to{" "}
                    <InlineMath math="|V|^{k}"/> states, and CBS branches at every conflict. Prioritized planning takes less computation, but it
                    still computes a whole space-time path for each agent, and later agents cannot change the paths already
                    reserved. When only the next step is decided, each agent compares just a few neighboring cells. The cost per
                    step stays low even with many agents, and the agents can react to changes during execution. This gives up
                    solution quality and completeness. Agents prefer cells closer to their own goals, and no one evaluates the
                    total cost. Where there is no room to step aside, the run may stop making progress. For example, with 100
                    agents the joint state has up to <InlineMath math="5^{100} \approx 7.9 \times 10^{69}"/> successors, whereas
                    100 agents that decide one after another compare at most <InlineMath math="5 \cdot 100 = 500"/> cells.
                </p>}
                ko={<p>
                    전체 경로를 계획하는 데는 비용이 많이 든다. joint 공간 탐색은 상태가 최대{" "}
                    <InlineMath math="|V|^{k}"/>개이고, CBS는 conflict마다 분기한다. prioritized planning은 계산량이 이보다 적지만 agent마다 space-time
                    경로 전체를 계산해야 하고, 뒤의 agent는 이미 예약된 경로를 바꿀 수 없다. 다음 스텝만 정한다면 각 agent는 이웃 셀
                    몇 개만 비교하면 된다. agent가 많아도 스텝당 비용이 낮고, 실행 중의 변화에도 반응할 수 있다. 대신 해의 품질과
                    completeness를 포기한다. agent는 자기 goal에 가까운 셀을 우선할 뿐 전체 비용은 아무도 계산하지 않는다. 비킬 공간이
                    없는 곳에서는 실행이 더 나아가지 못할 수 있다. agent가 100대일 때 joint 상태 하나의 successor는 최대{" "}
                    <InlineMath math="5^{100} \approx 7.9 \times 10^{69}"/>개지만, 100대가 차례로 결정하면 비교하는 셀은 많아야{" "}
                    <InlineMath math="5 \cdot 100 = 500"/>개다.
                </p>}
            />

            <h2>{t("Priorities and Distances Instead of Paths", "경로 대신 쓰는 우선순위와 거리")}</h2>
            <T
                en={<p>
                    The priorities of prioritized planning are still used, but they change during execution. The priority of an
                    agent increases by one at every step while it is travelling and is reset to a small base value on the goal. An
                    agent on its way therefore always outranks one that has arrived. Instead of a path, each agent uses BFS
                    distances to its goal and prefers the neighbor with the smallest distance. If another agent occupies that
                    cell, it inherits the priority and has to move away. If it cannot, the choice is undone. This corresponds to the
                    push of Push and Swap. There is no counterpart to its swap, so two agents that meet head-on in a width-1
                    corridor may be unable to resolve the situation.
                </p>}
                ko={<p>
                    prioritized planning에서 쓰던 우선순위는 그대로 쓰지만, 실행 중에 값이 바뀐다. 이동 중인 agent의 우선순위는 스텝마다
                    1씩 커지고, goal에 있으면 작은 기본값으로 돌아간다. 그래서 이동 중인 agent가 도착한 agent보다 항상 우선한다.
                    경로 대신 goal까지의 BFS 거리를 쓰며, 거리가 가장 짧은 이웃 셀을 먼저 고려한다. 그 셀에 다른 agent가 있으면 그
                    agent가 우선순위를 상속받아 비켜야 하고, 비킬 수 없으면 선택을 취소한다. Push and Swap의 push에 해당하는
                    동작이다. swap에 해당하는 동작은 없으므로, 폭 1 통로에서 정면으로 만난 두 agent는 상황을 풀지 못할 수 있다.
                </p>}
            />

            <h2>{t("Algorithms in This Section", "이 섹션의 알고리즘")}</h2>
            <T
                en={<p>
                    This section covers two algorithms. <strong>PIBT</strong> (Priority Inheritance with Backtracking) decides one
                    step at a time as described above. It is easiest to follow after Push and Rotate, because the demos use the
                    same maps (<code>open01</code>, <code>pocket01</code>, <code>corridor01</code>) and the results can be compared
                    directly. <strong>winPIBT</strong> adds a time window. Each agent reserves its path up to{" "}
                    <InlineMath math="w"/> steps ahead. With <InlineMath math="w = 1"/> it is similar to PIBT, and with a larger
                    window it becomes closer to prioritized planning. The next section, kinodynamic planning, returns to complete
                    plans and adds limits on velocity and acceleration.
                </p>}
                ko={<p>
                    이 섹션에서는 두 알고리즘을 다룬다. <strong>PIBT</strong>(Priority Inheritance with Backtracking)는 위에서
                    설명한 방식으로 한 스텝씩 결정한다. Push and Rotate를 먼저 읽으면 이해하기 쉽다. demo에서 같은
                    맵(<code>open01</code>, <code>pocket01</code>, <code>corridor01</code>)을 쓰므로 결과를 바로 비교할 수 있다.{" "}
                    <strong>winPIBT</strong>는 여기에 time window를 더한 알고리즘이다. 각 agent가 최대{" "}
                    <InlineMath math="w"/>스텝 앞까지 경로를 예약한다. <InlineMath math="w = 1"/>이면 PIBT와 비슷하고, window가
                    커질수록 prioritized planning에 가까워진다. 다음 섹션인 kinodynamic planning은 다시 전체 계획을 세우고 속도와 가속도
                    한계를 더한다.
                </p>}
            />
            <T
                en={<>
                    <p>
                        The table compares them with two planners of the search section. The first two rows are the two-agent
                        instances of the search introduction: the exchange of (0,0) and (0,2) on an open 2×3 grid, and the exchange of the
                        ends of a three-cell corridor with one side cell in the middle. The third row is the exchange of the
                        two upper corners on a ring of ten cells. The entries are the sum of arrival times and the makespan, from the Python
                        planners of this repository.
                    </p>
                    <table>
                        <thead><tr><th>Instance</th><th>Prioritized A*</th><th>CBS</th><th>PIBT</th><th>winPIBT, <InlineMath math="w=2"/></th><th>winPIBT, <InlineMath math="w=4"/></th></tr></thead>
                        <tbody>
                        <tr><td>open 2×3 grid</td><td>6 / 4</td><td>6 / 4</td><td>7 / 5</td><td>6 / 4</td><td>6 / 4</td></tr>
                        <tr><td>corridor with one side cell</td><td>fails</td><td>7 / 4</td><td>fails</td><td>fails</td><td>fails</td></tr>
                        <tr><td>ring of ten cells</td><td>10 / 7</td><td>10 / 7</td><td>fails</td><td>fails</td><td>10 / 7</td></tr>
                        </tbody>
                    </table>
                    <p>
                        The corridor is a tree, so the condition on cycles is violated and both methods deadlock. The ring satisfies it. PIBT
                        still fails there, because the two agents reach their goals alternately and never together. This is the
                        difference between reachability and completeness, and the PIBT page follows the run step by step.
                    </p>
                </>}
                ko={<>
                    <p>
                        아래 표는 두 알고리즘을 search 섹션의 planner 둘과 비교한 것이다. 처음 두 행은 search 소개 페이지에 나온 agent 두
                        대의 instance다. 하나는 빈 2×3 격자에서 (0,0)과 (0,2)를 맞바꾸고, 다른 하나는 가운데 옆에 셀 하나가 붙은 세
                        셀짜리 통로의 양 끝을 맞바꾼다. 세 번째 행은 셀 10개짜리 고리에서 위쪽 두 모서리를 맞바꾸는 문제다. 값은 도착
                        시각의 합과 makespan이고, 이 저장소의 Python planner로 얻었다.
                    </p>
                    <table>
                        <thead><tr><th>Instance</th><th>Prioritized A*</th><th>CBS</th><th>PIBT</th><th>winPIBT, <InlineMath math="w=2"/></th><th>winPIBT, <InlineMath math="w=4"/></th></tr></thead>
                        <tbody>
                        <tr><td>빈 2×3 격자</td><td>6 / 4</td><td>6 / 4</td><td>7 / 5</td><td>6 / 4</td><td>6 / 4</td></tr>
                        <tr><td>옆 셀이 하나 있는 통로</td><td>실패</td><td>7 / 4</td><td>실패</td><td>실패</td><td>실패</td></tr>
                        <tr><td>셀 10개짜리 고리</td><td>10 / 7</td><td>10 / 7</td><td>실패</td><td>실패</td><td>10 / 7</td></tr>
                        </tbody>
                    </table>
                    <p>
                        통로는 트리이므로 cycle 조건이 깨지고 두 방법 모두 deadlock에 빠진다. 고리는 조건을 만족한다. 그런데도 PIBT는
                        실패한다. 두 agent가 번갈아 goal에 도달할 뿐 동시에 도달하지 못하기 때문이다. reachability와 completeness의 차이가
                        여기서 드러나며, PIBT 페이지에서 이 실행을 스텝별로 따라간다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    K. Okumura, M. Machida, F. Défago, Y. Tamura,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2022.103752" target="_blank" rel="noopener noreferrer">
                        <em>Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding</em>
                    </a>,
                    Artificial Intelligence 310, 103752, 2022 (arXiv:1901.11282).
                </li>
                <li>
                    K. Okumura, Y. Tamura, F. Défago,{" "}
                    <a href="https://arxiv.org/abs/1905.10149" target="_blank" rel="noopener noreferrer">
                        <em>winPIBT: Extended Prioritized Algorithm for Iterative Multi-agent Path Finding</em>
                    </a>,
                    IJCAI-20 MAPF workshop, 2020 (arXiv:1905.10149).
                </li>
            </ol>
        </>
    )
}

export default DecentralizedPlanning
