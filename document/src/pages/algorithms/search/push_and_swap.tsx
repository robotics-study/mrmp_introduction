import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runPushAndSwap} from "../../../libs/algorithms/push_and_swap";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/search/push_and_swap.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/search/push_and_swap.hpp?raw";
import cppImpl from "../../../../../cpp/src/search/push_and_swap.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이
// map/agents 변경에만 재실행한다. 이 planner는 파라미터가 없다.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runPushAndSwap(map, tasks, {})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다.
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
    {name: "pocket01_swap", map: "pocket01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "corridor01_head_on", map: "corridor01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "maze01_two", map: "maze01", agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]]},
]

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const PushAndSwap = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Prioritized planning can fail when an earlier agent stays on its goal and a later agent's
                    only route runs through that cell. Push and Swap (Luna and Bekris, 2011) still handles agents
                    one at a time, but finished agents are no longer fixed in place. When agent{" "}
                    <InlineMath math="r"/> finds another agent in its way, it first tries to{" "}
                    <strong>push</strong>: the blocker, and anyone between it and the nearest empty cell, each
                    move over by one cell. If that is impossible it tries to <strong>swap</strong>:{" "}
                    <InlineMath math="r"/> and the blocker trade places through a local maneuver, and every
                    other agent moved in the process is returned to where it was. There are no parameters such as
                    a window size.
                </p>}
                ko={<p>
                    prioritized planning은 앞선 agent가 goal에 자리를 잡고, 뒤 agent의 유일한 경로가 그 셀을 지날 때
                    실패한다. Push and Swap(Luna & Bekris, 2011)도 agent를 한 대씩 처리하지만, 끝난 agent를 제자리에
                    고정해 두지 않는다. agent <InlineMath math="r"/>의 길을 다른 agent가 막고 있으면 먼저{" "}
                    <strong>push</strong>를 시도한다. 막고 있는 agent와, 거기서 가장 가까운 빈 셀까지 늘어선 agent들을
                    한 칸씩 밀어낸다. push가 안 되면 <strong>swap</strong>을 시도한다. <InlineMath math="r"/>과 막고
                    있는 agent의 자리를 국소적인 이동으로 맞바꾸고, 그 과정에서 밀려난 다른 agent는 모두 제자리로
                    돌려보낸다. window 크기 같은 파라미터는 없다.
                </p>}
            />

            <h2>{t("The Push and Swap Operations", "Push와 swap 연산")}</h2>
            <T
                en={<>
                    <p>
                        Prioritized planning reserves a finished agent's whole space-time path. Push and Swap
                        keeps only the order. Agents are still served one at a time in index order, and each
                        follows a static BFS shortest path from its current cell to its goal. The state consists
                        of an assignment <InlineMath math="A"/> (one cell per agent) and the set{" "}
                        <InlineMath math="U"/> of goal cells whose agents have finished:
                    </p>
                    <BlockMath math="A \in V^{n} \text{ injective}, \qquad U = \{\, T_k : \text{agent } k \text{ has reached its goal}\,\, \}"/>
                    <Terms items={[
                        ["A", <>Current assignment, an injective map from agent index to cell. Every move updates it</>],
                        ["T", <>Goal assignment, also injective</>],
                        ["U", <>Goal cells of the agents that have already arrived. The BFS that push uses to find an empty cell treats them as walls, so push never moves a finished agent</>],
                    ]}/>
                    <p>
                        PUSH moves <InlineMath math="r"/> along its shortest path. When the next cell is occupied,
                        a BFS from the blocker (with <InlineMath math="\{A[r]\} \cup U"/> as walls) finds
                        the nearest reachable empty cell, and every occupant on the way steps one
                        cell toward it, farthest from <InlineMath math="r"/> first. SWAP is used when push cannot
                        clear the way. That happens when the blocker has already finished (it is in{" "}
                        <InlineMath math="U"/>), or when no empty cell can be reached from it.
                    </p>
                    <p>
                        In the paper, a swap takes place at any vertex of degree 3 or more with two empty
                        neighbors besides the cell of the other agent. The implementation on this page uses a
                        narrower rule: the two agents circle around a free 2×2 block. On an open grid such blocks
                        are everywhere, but a T-junction in a width-1 corridor has none. There the paper's swap can
                        work and this implementation fails.
                    </p>
                </>}
                ko={<>
                    <p>
                        prioritized planning은 끝난 agent의 space-time 경로 전체를 예약으로 남긴다. Push and Swap에서 남는 것은
                        순서뿐이다. agent는 여전히 index 순서로 한 대씩 처리하고, 각자 현재 셀에서 goal까지의 정적
                        BFS 최단 경로를 따라간다. 상태는 assignment <InlineMath math="A"/>(agent마다 셀 하나)와, 끝난
                        agent들의 goal 셀 집합 <InlineMath math="U"/>로 이루어진다:
                    </p>
                    <BlockMath math="A \in V^{n} \text{ injective}, \qquad U = \{\, T_k : \text{agent } k \text{ has reached its goal}\,\, \}"/>
                    <Terms items={[
                        ["A", <>현재 assignment. agent index에서 셀로 가는 injective 함수이고, 이동할 때마다 갱신된다</>],
                        ["T", <>goal assignment. 역시 injective하다</>],
                        ["U", <>이미 도착한 agent들의 goal 셀 집합. push가 빈 셀을 찾을 때 쓰는 BFS는 이 셀들을 벽으로 본다. 따라서 push는 끝난 agent를 움직이지 않는다</>],
                    ]}/>
                    <p>
                        PUSH는 <InlineMath math="r"/>을 최단 경로를 따라 움직인다. 다음 셀이 점유돼 있으면 그 agent의
                        위치에서 BFS를 돌려(<InlineMath math="\{A[r]\} \cup U"/>는 벽으로 본다) 도달할 수 있는 가장
                        가까운 빈 셀을 찾는다. 그 사이에 있는 agent들은 <InlineMath math="r"/>에서 먼 쪽부터 한
                        칸씩 빈 셀 쪽으로 옮긴다. push로 길을 열지 못하면 SWAP을 쓴다. 막고 있는 agent가 이미
                        끝나서 <InlineMath math="U"/>에 있거나, 그 자리에서 도달할 수 있는 빈 셀이 없는 경우다.
                    </p>
                    <p>
                        논문의 swap은 degree가 3 이상이고, 상대 agent가 있는 셀 말고도 빈 이웃이 둘 있는 vertex이면
                        어디서든 할 수 있다. 이 페이지의 구현은 그보다 좁은 조건을 쓴다. 두 agent가 빈 2×2 block을 돌며
                        자리를 바꾸는 방식이다. 열린 격자에는 이런 block이 흔하지만, 폭 1 통로에 붙은 T자 갈림길에는
                        없다. 그런 맵에서는 논문의 swap은 가능해도 이 구현은 실패한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>No parameters.</strong> There is no window and nothing to tune. Choices the
                            paper leaves open, such as the order in which swap vertices are tried, are fixed in the
                            code.
                        </li>
                        <li>
                            <strong>Not optimal.</strong> The cost is whatever the pushes and swaps add up to.
                            Even a single agent's path need not be shortest. On <code>open01_swap</code> below this
                            planner spends 38 moves where the joint optimum is 30, and on{" "}
                            <code>maze01_two</code> 74 against 66.
                        </li>
                        <li>
                            <strong>Completeness.</strong> The paper claims that the algorithm solves every
                            solvable instance with at most{" "}
                            <InlineMath math="|V|-2"/> agents, on any graph. De Wilde et al. later showed that this
                            does not hold, for example on a graph that is a single cycle, and proposed Push and
                            Rotate as a fix. The implementation here is further limited by its 2×2-block swap.
                        </li>
                        <li>
                            <strong>Cost:</strong> every primitive is a BFS over free cells and every move is
                            one step, so the joint space is never searched. The algorithm has no search frontier of
                            its own, so <code>expanded_nodes</code> counts the BFS dequeues over all shortest-path
                            and empty-cell searches.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>파라미터가 없다.</strong> window도 없고 조정할 값도 없다. swap vertex를 시도하는
                            순서처럼 논문이 정하지 않은 부분은 코드에서 고정했다.
                        </li>
                        <li>
                            <strong>최적이 아니다.</strong> 비용은 push와 swap이 쌓인 만큼이다. agent 하나의 경로만
                            봐도 최단이라는 보장이 없다. 아래 <code>open01_swap</code>에서는 joint 최적 30에 대해 38을,{" "}
                            <code>maze01_two</code>에서는 66에 대해 74를 쓴다.
                        </li>
                        <li>
                            <strong>completeness.</strong> 논문은 agent 수가 <InlineMath math="|V|-2"/> 이하이면 어떤
                            그래프에서든 풀 수 있는 instance를 모두 푼다고 주장한다. 이후 de Wilde 등이 이 주장이
                            성립하지 않음을 보였다. 그래프가 cycle 하나로만 이루어진 경우가 한 예다. 이를 보완한
                            것이 Push and Rotate다. 여기의 구현은 2×2 block swap만 쓰므로 풀 수 있는 범위가 더 좁다.
                        </li>
                        <li>
                            <strong>비용:</strong> 모든 primitive가 free 셀 위의 BFS이고 이동은 한 번에 한 스텝이므로
                            joint 공간을 탐색하는 일은 없다. 이 알고리즘에는 별도의 탐색 frontier가 없어서,{" "}
                            <code>expanded_nodes</code>는 최단 경로와 빈 셀을 찾는 모든 BFS의 dequeue 횟수를 센 값이다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The procedure is one loop over agents in index order. Inside it, push is tried first and swap
                    second.
                </p>}
                ko={<p>
                    절차는 index 순서로 agent를 도는 루프 하나다. 그 안에서 push를 먼저 시도하고, 안 되면 swap을
                    시도한다.
                </p>}
            />
            <Pseudocode code={`for each agent r in index order:                                        # 1
    while A[r] ≠ T[r]:
        PUSH(r):                                                 # 2
            p* ← BFS shortest path from A[r] to T[r]             # 3
            walk r along p*; when the next cell v is occupied:   # 4
                BFS from the blocker avoiding {A[r]} ∪ U;        # 5
                first empty cell in enqueue order, and           #
                the chain's occupants shift toward it            #
        if PUSH failed → SWAP(r):                                # 6
            s ← occupant of p*[1] (the blocker of r's first step)
            for each candidate vertex v in BFS-dequeue order:    # 7
                MULTIPUSH: r leads along path(A[r], v), s follows,
                third-party occupants are chain-pushed away      # 8
                CLEAR + EXECUTE_SWAP on a free 2×2 block:        # 9
                    r:v→w2, s:w1→v, r:w2→w4, r:w4→w1             #
            if T[s] ∈ U: RESOLVE — push/swap r off T[s], send s home   # 10`}
            />
            <T
                en={<ol>
                    <li>Agents are served in index order. When agent{" "}
                        <InlineMath math="r"/> reaches its goal, that cell joins{" "}
                        <InlineMath math="U"/> and push can no longer move the agent there.</li>
                    <li>Push is always tried first. It fails when the blocker is in{" "}
                        <InlineMath math="U"/>, or when no empty cell is reachable from the blocker without
                        crossing <InlineMath math="\{A[r]\} \cup U"/>.</li>
                    <li>The shortest path comes from a BFS over free cells in fixed neighbor order (up/down/left/
                        right). Waiting is not an action here.</li>
                    <li>r advances while the next cell is empty. If it is occupied, r stays where it is while the
                        agents ahead are shifted.</li>
                    <li>The target is the first empty cell in BFS enqueue order from the blocker. The occupants
                        between the blocker and that empty cell move farthest-first, so each target cell is already empty
                        when an agent steps into it.</li>
                    <li>SWAP exchanges r with s, the agent on the first step of{" "}
                        <InlineMath math="p^*"/>. The moves of a candidate are recorded separately and undone if
                        the candidate fails.</li>
                    <li>Candidates are tried in BFS-dequeue order from{" "}
                        <InlineMath math="A[r]"/>, so roughly nearest first. A candidate fails if s stands on
                        the path to it, or if CLEAR cannot free the block.</li>
                    <li>MULTIPUSH moves the pair. r leads along the path and s follows into each vacated cell.
                        Other agents on the path are pushed away, including those in U, because they are returned
                        to their cells afterwards.</li>
                    <li>With r on <InlineMath math="v"/> and s on its neighbor <InlineMath math="w_1"/>, the
                        exchange needs some <InlineMath math="w_2 \in N(v) \setminus \{w_1\}"/> and{" "}
                        <InlineMath math="w_4 \in N(w_1) \setminus \{v\} \cap N(w_2)"/> that can be cleared. An
                        occupant is cleared by stepping into its first free neighbor. With three or more agents,
                        clearing <InlineMath math="w_4"/> can refill <InlineMath math="w_2"/>, and that attempt then
                        fails. After the four moves, the moves recorded in steps 8 and 9 are replayed in reverse
                        with r and s exchanged, which brings every other agent back to its cell.</li>
                    <li>If s had already finished, the swap has moved it off its goal. RESOLVE pushes or swaps r off{" "}
                        <InlineMath math="T[s]"/> and then brings s back in the same way. If a swap fails here, the
                        planner reports failure.</li>
                </ol>}
                ko={<ol>
                    <li>agent를 index 순서로 처리한다. agent <InlineMath math="r"/>이 goal에 도착하면 그 셀은{" "}
                        <InlineMath math="U"/>에 들어가고, 이후 push로는 그 agent를 움직일 수 없다.</li>
                    <li>항상 push를 먼저 시도한다. 막고 있는 agent가 <InlineMath math="U"/>에 있거나, 그 위치에서{" "}
                        <InlineMath math="\{A[r]\} \cup U"/>를 지나지 않고 갈 수 있는 빈 셀이 없으면 실패한다.</li>
                    <li>최단 경로는 free 셀 위의 BFS로 구하며 이웃 순서는 up/down/left/right로 고정한다. 여기서 대기는
                        행동에 포함되지 않는다.</li>
                    <li>다음 셀이 비어 있는 동안 r은 전진한다. 점유돼 있으면 앞의 agent들을 밀어내는 동안 제자리에
                        머문다.</li>
                    <li>막고 있는 agent의 위치에서 BFS를 돌려 enqueue 순서로 처음 나오는 빈 셀을 고른다. 그 사이의
                        agent들은 r에서 먼 쪽부터 움직이므로, 각자 들어갈 셀은 항상 미리 비어 있다.</li>
                    <li>SWAP은 r과 s를 맞바꾼다. s는 <InlineMath math="p^*"/>의 첫 스텝을 막고 있는 agent다. 후보를
                        시도하며 한 이동은 따로 기록해 두고, 실패하면 되돌린다.</li>
                    <li>후보는 <InlineMath math="A[r]"/>에서 시작한 BFS의 dequeue 순서, 즉 대체로 가까운 것부터
                        시도한다. 후보까지 가는 경로 위에 s가 있거나 CLEAR가 block을 비우지 못하면 그 후보는
                        실패한다.</li>
                    <li>MULTIPUSH는 두 agent를 함께 옮긴다. r이 경로를 따라 앞서고 s가 비워진 셀로 따라간다. 경로
                        위의 다른 agent는 U에 있더라도 밀어낸다. 나중에 모두 제자리로 돌려보내기 때문이다.</li>
                    <li>r이 <InlineMath math="v"/>에, s가 그 이웃 <InlineMath math="w_1"/>에 있을 때, 맞교환하려면
                        비울 수 있는 <InlineMath math="w_2 \in N(v) \setminus \{w_1\}"/>와{" "}
                        <InlineMath math="w_4 \in N(w_1) \setminus \{v\} \cap N(w_2)"/>가 있어야 한다. 그 셀에 있는 agent는
                        자기 이웃 중 첫 빈 셀로 비켜난다. agent가 셋 이상이면 <InlineMath math="w_4"/>를 비우다가{" "}
                        <InlineMath math="w_2"/>가 다시 찰 수 있는데, 그 시도는 실패로 처리한다. 네 번의 이동으로 자리를
                        바꾼 뒤에는 8, 9단계에서 기록한 이동을 r과 s의 역할만 바꿔 역순으로 실행한다. 그러면 다른
                        agent는 모두 원래 셀로 돌아간다.</li>
                    <li>s가 이미 끝난 agent였다면 swap 때문에 goal에서 밀려난 상태다. RESOLVE는 push나 swap으로 r을{" "}
                        <InlineMath math="T[s]"/>에서 내보낸 다음, 같은 방법으로 s를 goal로 돌려보낸다. 여기서 swap이
                        실패하면 planner는 실패를 보고한다.</li>
                </ol>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    When the planner returns a plan, the plan is valid, since every action moves one agent into an
                    empty neighboring cell. Failure is harder to interpret. It can mean that the instance is
                    unsolvable, or only that this implementation has no place to swap. The two items below explain
                    the swap condition and that distinction.
                </p>}
                ko={<p>
                    반환된 계획은 항상 유효하다. 모든 행동이 agent 하나를 비어 있는 이웃 셀로 옮기는 것이기 때문이다.
                    실패의 의미는 두 가지다. instance 자체를 풀 수 없는 경우도 있고, 이 구현이 swap할 자리를 찾지 못한
                    것뿐인 경우도 있다. 아래에서 swap의 조건과 이 차이를 설명한다.
                </p>}
            />
            <Proof title={t("Lemma (the four-move swap needs a free 2×2 block)", "보조정리 (네 번의 이동으로 하는 swap에는 빈 2×2 block이 필요하다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Claim.</strong> Let r be on <InlineMath math="v"/> and s on the adjacent
                            cell <InlineMath math="w_1"/>. The moves r: v→w2, s: w1→v, r: w2→w4, r: w4→w1 are possible
                            iff there are empty cells{" "}
                            <InlineMath math="w_2 \in N(v) \setminus \{w_1\}"/> and{" "}
                            <InlineMath math="w_4 \in N(w_1) \setminus \{v\} \cap N(w_2)"/>. On a 4-connected
                            grid the four cells then form a 2×2 block.
                        </p>
                        <p>
                            <strong>Proof.</strong> The path of r uses the edges v–w2, w2–w4 and w4–w1, which are the
                            stated conditions, and s uses the edge w1–v. Conversely, if both cells exist and are
                            empty, the four moves can be executed in this order. Together the edges form a cycle of
                            length 4, and on a 4-connected grid every such cycle is a 2×2 block{" "}
                            <InlineMath math="\{v, w_1, w_2, w_4\}"/>. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>This is not the only way to exchange.</strong> If v has two empty neighbors a and
                            b besides w1, the agents can trade places with r: v→a, s: w1→v→b, r: a→v→w1, s: b→v. This
                            is the swap of the paper, and it also works on a tree.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>주장.</strong> r이 <InlineMath math="v"/>에, s가 이웃 셀{" "}
                            <InlineMath math="w_1"/>에 있다고 하자. r: v→w2, s: w1→v, r: w2→w4, r: w4→w1의 이동을 할 수
                            있을 필요충분조건은 비어 있는 셀 <InlineMath math="w_2 \in N(v) \setminus \{w_1\}"/>와{" "}
                            <InlineMath math="w_4 \in N(w_1) \setminus \{v\} \cap N(w_2)"/>가 존재하는 것이다. 4-connected
                            격자에서 이 네 셀은 2×2 block을 이룬다.
                        </p>
                        <p>
                            <strong>증명.</strong> r의 경로는 edge v–w2, w2–w4, w4–w1을 쓰는데 이것이 위의 조건이고,
                            s는 edge w1–v를 쓴다. 거꾸로 두 셀이 존재하고 비어 있으면 네 이동을 이 순서대로 실행할 수
                            있다. 이 edge들을 합치면 길이 4의 cycle이고, 4-connected 격자에서 그런 cycle은 모두 2×2
                            block <InlineMath math="\{v, w_1, w_2, w_4\}"/>이다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>맞교환 방법이 이것뿐인 것은 아니다.</strong> v에 w1 말고 빈 이웃 a와 b가 있으면 r:
                            v→a, s: w1→v→b, r: a→v→w1, s: b→v로 자리를 바꿀 수 있다. 논문의 swap이 이 방식이고,
                            트리에서도 할 수 있다.
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("What a failure means on corridor maps", "통로 맵에서 실패가 뜻하는 것")}>
                <T
                    en={<p>
                        In <code>corridor01_head_on</code> the free cells form a path. Two agents on a path can never
                        change their order, so the instance is unsolvable for any algorithm, even though{" "}
                        <InlineMath math="n \le |V|-2"/> holds. This does not contradict the paper, whose claim covers
                        solvable instances only.
                    </p>}
                    ko={<p>
                        <code>corridor01_head_on</code>에서는 free 셀이 한 줄로 이어져 있다. 한 줄 위의 두 agent는 서로의
                        순서를 바꿀 수 없으므로, <InlineMath math="n \le |V|-2"/>가 성립하더라도 이 instance는 어떤
                        알고리즘으로도 풀 수 없다. 논문의 주장은 풀 수 있는 instance에 대한 것이므로 모순은 아니다.
                    </p>}
                />
                <T
                    en={<p>
                        A tree with a junction is different. It has no 2×2 block, so by the lemma this implementation
                        never swaps on it and returns <InlineMath math="\text{success} = \text{false}"/>. The instance
                        may still be solvable by exchanging at the junction. The next page, Push and Rotate, solves
                        such a case (<code>tee01_head_on</code>).
                    </p>}
                    ko={<p>
                        갈림길이 있는 트리는 다르다. 2×2 block이 없으므로 보조정리에 따라 이 구현은 swap을 하지 못하고{" "}
                        <InlineMath math="\text{success} = \text{false}"/>를 반환한다. 그래도 갈림길에서 맞교환하면 풀 수
                        있는 instance일 수 있다. 다음 페이지의 Push and Rotate는 그런 경우인{" "}
                        <code>tee01_head_on</code>을 푼다.
                    </p>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. Draw walls, drag a numbered dot or its ring
                    to move an agent's start or goal, or add agents. Every edit re-plans and replays from step 0. In{" "}
                    <code>open01_cross</code> the agents never interfere. Agent 0 finishes row 10 first and agent 1
                    crosses it later, so both keep their unconstrained shortest costs (16 + 17). In{" "}
                    <code>pocket01_swap</code>, a width-1 corridor with a two-cell pocket, agent 0 walks up to agent 1,
                    which stands at the dead end and cannot be pushed. The pair moves into the 2×2 block at the
                    pocket, trades places there and returns (8 + 6 moves).{" "}
                    <code>corridor01_head_on</code> is the same request without the pocket, and it fails. In{" "}
                    <code>open01_swap</code> agent 0 pushes agent 1 aside and stops on its goal{" "}
                    <InlineMath math="(10,16)"/>, which lies on agent 1's path. The two must swap there, and the total
                    is 38 against a joint optimum of 30. In <code>maze01_two</code> the agents pass a one-cell gap in
                    opposite directions, for 74 moves against an optimum of 66. The replay shows only the execution,
                    one move at a time, because this planner has no search frontier to display.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. 벽을 그리거나, 번호가 적힌 점이나 링을 끌어
                    agent의 start/goal을 옮기거나, agent를 추가할 수 있다. 편집할 때마다 다시 계획하고 스텝 0부터
                    재생한다. <code>open01_cross</code>에서는 간섭이 없다. agent 0이 10행을 먼저 지나가고 agent 1은 나중에
                    건너므로 둘 다 제약이 없을 때의 최단 비용을 유지한다(16 + 17). <code>pocket01_swap</code>은 폭 1
                    통로에 두 칸짜리 pocket이 붙은 맵이다. agent 0이 agent 1 앞까지 가지만, agent 1은 막다른 끝에 있어
                    밀리지 않는다. 둘은 pocket 쪽 2×2 block으로 함께 이동해 자리를 바꾸고 돌아온다(8 + 6 이동).{" "}
                    <code>corridor01_head_on</code>은 pocket이 없는 같은 문제이고, 실패한다.{" "}
                    <code>open01_swap</code>에서는 agent 0이 agent 1을 밀어내고 자기 goal{" "}
                    <InlineMath math="(10,16)"/>에 멈추는데, 그 셀이 agent 1의 경로 위에 있다. 거기서 swap을 해야 하므로
                    joint 최적 30에 대해 38을 쓴다. <code>maze01_two</code>에서는 두 agent가 한 칸짜리 틈을 서로 반대
                    방향으로 지나며, 최적 66에 대해 74를 쓴다. 이 planner에는 표시할 탐색 frontier가 없으므로 재생에는
                    실행 과정만 한 번에 한 이동씩 나온다.
                </p>}
            />
            <Sandbox label={t(
                "Live push_and_swap sandbox. Draw walls, drag endpoints or add agents to re-plan and replay",
                "라이브 push_and_swap sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 재생한다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version.
                    All three use the same neighbor order, the same BFS enqueue-order tie-breaks for empty cells and swap
                    candidates, and the same rollback rules, so they produce the same trace on the same scenario. In
                    Python the BFS parent dict also records the enqueue order, because dicts preserve insertion
                    order. The C++ version keeps a separate order vector for this. The code below is the repository
                    source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 이웃 순서, 빈 셀과 swap
                    후보를 고르는 BFS enqueue 순서, rollback 규칙이 같아서 같은 시나리오에서 같은 trace를 낸다. Python의
                    dict는 삽입 순서를 유지하므로 BFS의 parent dict가 enqueue 순서도 함께 기록한다. C++에서는 이를 위해
                    순서 벡터를 따로 둔다. 아래 코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/search/push_and_swap.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/search/push_and_swap.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/search/push_and_swap.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/search/push_and_swap.hpp`,
                            },
                            {
                                name: "cpp/src/search/push_and_swap.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/search/push_and_swap.cpp`,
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
            <ol>
                <li>
                    R. Luna, K. E. Bekris,{" "}
                    <a href="https://doi.org/10.5591/978-1-57735-516-8/IJCAI11-059" target="_blank" rel="noopener noreferrer">
                        <em>Push and Swap: Fast Cooperative Path-Finding with Completeness Guarantees</em>
                    </a>,
                    IJCAI 2011.
                </li>
                <li>
                    B. de Wilde, A. W. ter Mors, C. Witteveen,{" "}
                    <a href="https://doi.org/10.1613/jair.4447" target="_blank" rel="noopener noreferrer">
                        <em>Push and Rotate: a Complete Multi-agent Pathfinding Algorithm</em>
                    </a>,
                    Journal of Artificial Intelligence Research, 2014.
                </li>
            </ol>
        </>
    )
}

export default PushAndSwap
