import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runPushAndRotate} from "../../../libs/algorithms/push_and_rotate";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/search/push_and_rotate.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/search/push_and_rotate.hpp?raw";
import cppImpl from "../../../../../cpp/src/search/push_and_rotate.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이 map/agents 변경에만
// 재실행한다. 이 planner는 파라미터가 없다.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>): TraceEvent[] =>
    runPushAndRotate(map, tasks, {})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계다.
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]]},
    {name: "open01_swap", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]]},
    {name: "pocket01_swap", map: "pocket01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "corridor01_head_on", map: "corridor01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "tee01_head_on", map: "tee01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]]},
    {name: "pocket01_rotate", map: "pocket01",
        agents: [[[1, 5], [1, 2]], [[1, 3], [1, 1]], [[1, 1], [1, 3]]]},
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

const PushAndRotate = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Push and Swap was presented as complete, but it can fail on instances that have a solution. Push
                    and Rotate (de Wilde, ter Mors and Witteveen, 2014) fixes this. With at least two empty cells it
                    finds a sequence of moves whenever one exists, and reports failure when none does. Before moving anyone it analyzes
                    the map. The free graph is split into subgraphs in which agents can trade places, joined by
                    planks. If an agent's start and goal belong to different subgraphs, the instance is unsolvable.
                    Between subgraphs a priority order is derived. The swap needs only a vertex of degree 3 with two
                    neighbors that can be cleared. When agents displaced by swaps wait on each other in a cycle,{" "}
                    <strong>rotate</strong> moves all of them one step forward.
                </p>}
                ko={<p>
                    Push and Swap은 complete한 알고리즘으로 발표되었지만, 해가 있는 instance에서 실패하는 경우가 있다. Push
                    and Rotate(de Wilde, ter Mors, Witteveen, 2014)는 이를 보완했다. 빈 셀이 둘 이상이면, 해가 있을 때
                    반드시 이동 순서를 찾고 없으면 실패를 보고한다. 이 알고리즘은 agent를 움직이기 전에 맵의 구조부터
                    분석한다. free 셀 그래프를 agent끼리 자리를 바꿀 수 있는 subgraph로 나누고, 그 사이를 잇는 부분을
                    plank로 본다. 어떤 agent의 start와 goal이 서로 다른 subgraph에 속하면 풀 수 없는 instance다. subgraph
                    사이에는 처리할 순서를 정한다. swap에는 degree 3 이상인 vertex와, 비울 수 있는 이웃 둘만 있으면 된다.
                    swap으로 밀려난 agent들이 서로를 기다리며 cycle을 이루면 <strong>rotate</strong>로 모두 한 칸씩
                    전진시킨다.
                </p>}
            />

            <h2>{t("Subgraph Decomposition and the Rotate Operation", "Subgraph 분해와 rotate 연산")}</h2>
            <T
                en={<>
                    <p>
                        The basic scheme is the same as on the previous page. Agents are served one at a time, each
                        follows a BFS shortest path to its goal, blockers are pushed into reachable empty cells, and
                        after a swap every other agent is returned to its cell. What is new is a preprocessing step.
                        The free graph is decomposed into <strong>subgraphs</strong>: nontrivial biconnected
                        components, plus single vertices of degree 3 or more outside them. Two subgraphs are merged if
                        the distance between them is at most <InlineMath math="m-2"/>, where{" "}
                        <InlineMath math="m"/> is the number of empty cells. This condition comes from Kornhauser
                        (1984). Then every agent is assigned to a subgraph, once by its start and once by its goal. If
                        the two assignments differ, the instance cannot be solved, and the planner stops before moving
                        anyone.
                    </p>
                    <p>
                        This changes three things. First, there is now a rule for the priority order. If an agent of
                        one subgraph would block the agents of another by stopping at its goal, the blocked subgraph
                        goes first. If these relations form a cycle, the implementation reports failure. Second, the
                        swap is more general. It needs two free neighbors of a junction vertex, and Algorithm 12 of
                        the paper clears them in four stages, covering cases that Push and Swap had left out. Third,
                        there is a new operation. The cells the agents have walked are kept in a path q. If the next
                        step enters a cell already on that path, the path contains a cycle, and{" "}
                        <strong>rotate</strong> moves every agent on it one cell forward.
                    </p>
                    <p>
                        The effect is visible on <code>tee01</code>, a width-1 corridor with one extra cell in the
                        middle. The Push and Swap implementation of the previous page needs a 2×2 block and fails
                        there. This planner swaps at the junction and finishes in 8 + 8 = 16 moves. Without the extra
                        cell there is no junction, and the head-on exchange is impossible.
                    </p>
                </>}
                ko={<>
                    <p>
                        기본 틀은 이전 페이지와 같다. agent를 한 대씩 처리하고, 각자 goal까지의 BFS 최단 경로를 따라가며,
                        막고 있는 agent는 도달할 수 있는 빈 셀 쪽으로 밀어낸다. swap 뒤에는 다른 agent를 모두 제자리로
                        돌려보낸다. 새로 추가된 것은 전처리다. 먼저 free 셀 그래프를 <strong>subgraph</strong>로 분해한다.
                        nontrivial biconnected component와, 거기에 속하지 않는 degree 3 이상의 vertex가 각각 subgraph가 된다.
                        두 subgraph 사이의 거리가 <InlineMath math="m-2"/> 이하이면 하나로 합친다. <InlineMath math="m"/>은
                        빈 셀의 수이고, 이 조건은 Kornhauser(1984)에서 온 것이다. 그다음 모든 agent를 start 기준으로 한 번,
                        goal 기준으로 한 번 subgraph에 할당한다. 두 assignment가 다르면 풀 수 없는 instance이므로 아무도
                        움직이지 않고 끝낸다.
                    </p>
                    <p>
                        달라지는 점은 세 가지다. 첫째, 우선순위를 정하는 기준이 생긴다. 어떤 agent가 goal에 멈추면서 다른
                        subgraph의 agent들을 막게 된다면, 막히는 쪽 subgraph를 먼저 처리한다. 이 관계가 순환하면 구현은
                        실패를 보고한다. 둘째, swap이 더 일반적이다. junction vertex의 빈 이웃 둘만 있으면 되고, 논문의
                        알고리즘 12가 Push and Swap에서 빠졌던 경우까지 포함해 네 단계로 이웃을 비운다. 셋째, 새 연산이
                        있다. agent들이 지나온 셀을 경로 q로 기록해 두는데, 다음 스텝이 이미 q에 있는 셀이면 q에
                        cycle이 생긴 것이다. 이때 <strong>rotate</strong>가 그 cycle 위의 모든 agent를 한 칸씩
                        전진시킨다.
                    </p>
                    <p>
                        차이는 <code>tee01</code>에서 드러난다. 폭 1 통로 가운데에 셀 하나가 더 붙은 맵이다. 이전 페이지의
                        Push and Swap 구현은 2×2 block이 필요해서 여기서 실패한다. 이 planner는 갈림길에서 swap을 해 8 + 8
                        = 16 이동으로 끝낸다. 그 셀 하나가 없으면 junction도 없고, 정면 맞교환은 불가능하다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>Complete with at least two empty cells.</strong> By Theorem 1 of the paper, the
                            algorithm finds a solution whenever one exists and returns failure otherwise. A failure
                            of the algorithm therefore means that the instance is unsolvable. The head-on exchange in
                            the corridor is an example. How closely the implementation matches this is measured
                            below. On <code>tee01</code>, which has a junction, the same exchange is
                            solved.
                        </li>
                        <li>
                            <strong>No parameters.</strong> Choices the paper leaves open (neighbor order, the order in
                            which empty cells are scanned, tie-breaks) are fixed in the code.
                        </li>
                        <li>
                            <strong>Not optimal.</strong> <code>open01_swap</code> costs 36 against a joint optimum of
                            30, and <code>maze01_two</code> 72 against 66. <code>pocket01_rotate</code> costs 35,
                            where the Push and Swap implementation needs 47.
                        </li>
                        <li>
                            <strong>Cost:</strong> the decomposition, assignment, priority and movement steps are all
                            polynomial. As with Push and Swap there is no search frontier, so{" "}
                            <code>expanded_nodes</code> counts the BFS dequeues of path finding and clear_vertex.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>빈 셀이 둘 이상이면 complete하다.</strong> 논문의 정리 1에 따르면 이 알고리즘은 해가 있으면
                            반드시 찾고, 없으면 실패를 반환한다. 따라서 알고리즘의 실패는 instance를 풀 수 없다는 뜻이다. 통로의
                            정면 맞교환이 그런 예다. 구현이 이와 얼마나 일치하는지는 아래에서 측정한다. junction이 있는 <code>tee01</code>에서는 같은 맞교환을 풀 수 있다.
                        </li>
                        <li>
                            <strong>파라미터가 없다.</strong> 이웃 순서, 빈 셀을 훑는 순서, tie-break처럼 논문이 정하지
                            않은 부분은 코드에서 고정했다.
                        </li>
                        <li>
                            <strong>최적이 아니다.</strong> <code>open01_swap</code>은 joint 최적 30에 대해 36,{" "}
                            <code>maze01_two</code>는 66에 대해 72를 쓴다. <code>pocket01_rotate</code>는 35이고, 같은
                            문제에 Push and Swap 구현은 47을 쓴다.
                        </li>
                        <li>
                            <strong>비용:</strong> 분해, assignment, 우선순위 계산, 이동 단계 모두 다항 시간이다. Push and Swap과
                            마찬가지로 탐색 frontier가 없으므로, <code>expanded_nodes</code>는 경로 탐색과 clear_vertex에서
                            BFS가 dequeue한 횟수를 센다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<>
                    <p>
                        The preprocessing runs once per instance, and the solve loop runs once per agent. Push moves an
                        agent forward, swap exchanges two agents at a junction, and rotate advances the agents on a
                        cycle. All three rely on clear_vertex, which empties a given vertex by shifting agents along a
                        path to an empty cell.
                    </p>
                    <BlockMath math="A \in V^{n} \text{ injective}, \qquad T_k \text{ fixed goals}, \qquad m = |V| - n \text{ empty cells}"/>
                    <Terms items={[
                        ["A", <>Current assignment, an injective map from agent index to cell. Each move appends the new assignment to the solution path</>],
                        ["T", <>Goal assignment, also injective</>],
                        ["m", <>Number of empty cells. Two subgraphs are merged when their distance is ≤ m − 2</>],
                        ["q", <>Path of the resolving agents: the cells the agents have walked. It is unwound after an agent reaches its goal, and finished agents that were displaced are returned to their goals then</>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        전처리는 instance마다 한 번, solve 루프는 agent마다 돈다. push는 agent를 전진시키고, swap은
                        junction에서 두 agent를 맞바꾸고, rotate는 cycle 위의 agent들을 전진시킨다. 세 연산 모두
                        clear_vertex를 쓴다. 빈 셀까지의 경로를 따라 agent들을 한 칸씩 옮겨 지정한 vertex를 비우는
                        연산이다.
                    </p>
                    <BlockMath math="A \in V^{n} \text{ injective}, \qquad T_k \text{ fixed goals}, \qquad m = |V| - n \text{ 빈 셀 수}"/>
                    <Terms items={[
                        ["A", <>현재 assignment. agent index에서 셀로 가는 injective 함수. 이동할 때마다 새 assignment가 해 경로에 추가된다</>],
                        ["T", <>goal assignment. 역시 injective하다</>],
                        ["m", <>빈 셀의 수. 두 subgraph의 거리가 m − 2 이하이면 합친다</>],
                        ["q", <>resolving agent의 경로. agent들이 지나온 셀을 기록한다. agent가 goal에 도착하면 뒤에서부터 풀면서, 밀려나 있던 끝난 agent를 goal로 돌려보낸다</>],
                    ]}/>
                </>}
            />
            <Pseudocode code={`# ── per instance, once ───────────────────────────────────────────────
S1  SUBGRAPHS(G): Hopcroft–Tarjan biconnected components + singleton
    junctions; merge pairs at distance ≤ m−2                       # Alg 1
S2  ASSIGN: agent → subgraph, by its start AND by its goal;
    the two assignments differ ⇒ UNSOLVABLE                        # Alg 2
S3  PRIORITY: Si before Sj when the goal of an Sj agent would
    block a plank of Si; close transitively; cycle ⇒ UNSOLVABLE    # Alg 3
# ── per agent, inside solve ────────────────────────────────────────
for each unfinished r (by subgraph priority, one subgraph at a time):    # Alg 8
    p ← BFS path from A[r] to T[r]        (finished agents block it only on polygons)
    while A[r] ≠ T[r]:
        v ← next cell of p
        if v ∈ q: ROTATE(cycle of q)       # every agent on it steps forward     # Alg 6
        else if not PUSH(r, v): SWAP(r, occupant(v))   # exchange at a junction   # Alg 4/5
        append v to the path q
    r is finished; unwind q: send displaced finished agents home; if such a
    goal is occupied, its occupant becomes the next r
PUSH(r, v): if v is occupied, clear_vertex(v) without moving finished agents;
    scan empty cells row-major, first one that reaches v wins, agents shift  # Alg 10
SWAP(r, s): candidates = degree ≥ 3 vertices of r's subgraph in BFS-dequeue order;
    MULTIPUSH walks the pair there (follower fills vacated cells),                  # Alg 11
    CLEAR frees two neighbors of v in four stages,                                  # Alg 12
    EXCHANGE trades the pair at v; failed candidates roll back                      # Alg 13`}
            />
            <T
                en={<ol>
                    <li>The free graph is decomposed once into nontrivial biconnected components (those containing a
                        cycle) and single vertices of degree ≥ 3 not covered by them. Subgraphs at distance{" "}
                        <InlineMath math="m-2"/> or less are merged, because agents can then be exchanged across the
                        gap.</li>
                    <li>Every agent is assigned to a subgraph twice, by its start and by its goal. If the results
                        differ the instance is unsolvable, because an agent cannot leave its subgraph and the planks
                        attached to it.</li>
                    <li>Priority relations come from the goals. If the goal of an agent of{" "}
                        <InlineMath math="S_j"/> lies on a plank of <InlineMath math="S_i"/>, or on the vertex where the
                        plank starts, so that stopping there would shut in the agents of <InlineMath math="S_i"/>, then{" "}
                        <InlineMath math="S_i"/> is processed first. The implementation takes the transitive closure
                        and reports failure if a subgraph precedes itself.</li>
                    <li>Agents are moved one at a time. Assigned agents go first, taken from subgraphs with no
                        unfinished predecessor. The paper leaves the order among these open. The implementation
                        finishes one subgraph before it starts the next and takes the lowest index within it,
                        because an agent parked at its goal in one subgraph can cut off another subgraph from the
                        empty vertices. Unassigned agents go last. Push never moves a
                        finished agent. On a graph that is a single cycle (a polygon) the path also avoids the cells of
                        finished agents. On other graphs the path may run through them, and swap or rotate deals with
                        them.</li>
                    <li>The path <InlineMath math="q"/> records the walked cells. If the next step lands on a cell in q,
                        ROTATE advances the agents on that cycle. If the cycle has an empty cell, the agents
                        shift one after another starting there. If it is full, one agent is pushed off the cycle,
                        swapped with the one behind it, and the push is undone after the shift.</li>
                    <li>PUSH shifts a chain of agents as in Push and Swap. SWAP moves the pair to a vertex of degree ≥ 3
                        and frees two of its neighbors in four stages (Algorithm 12). A corridor has no such vertex.</li>
                    <li>The moves made while trying a swap candidate are recorded. If the candidate fails they are
                        undone. If it succeeds they are replayed in reverse with the two agents' roles exchanged. The
                        move-smoothing step of the paper (Algorithm 9) is not implemented, so the reported costs are move
                        counts without smoothing.</li>
                </ol>}
                ko={<ol>
                    <li>free 셀 그래프를 한 번 분해한다. cycle을 포함하는 nontrivial biconnected component와, 거기에 속하지
                        않는 degree ≥ 3 vertex가 subgraph가 된다. 거리가 <InlineMath math="m-2"/> 이하인 subgraph끼리는
                        합친다. 그 거리라면 사이를 건너가며 agent를 맞바꿀 수 있기 때문이다.</li>
                    <li>모든 agent를 start와 goal 기준으로 각각 subgraph에 할당한다. 두 결과가 다르면 풀 수 없다. agent는
                        자기 subgraph와 거기에 붙은 plank를 벗어날 수 없기 때문이다.</li>
                    <li>우선순위 관계는 goal의 위치에서 나온다. <InlineMath math="S_j"/>에 속한 agent의 goal이{" "}
                        <InlineMath math="S_i"/>의 plank 위나 plank가 시작되는 vertex에 있어서, 거기 멈추면{" "}
                        <InlineMath math="S_i"/>의 agent들이 지나갈 수 없게 되는 경우 <InlineMath math="S_i"/>를 먼저 처리한다. 구현은
                        이 관계의 transitive closure를 구하고, 자기 자신보다 앞서야 하는 subgraph가 생기면 실패를 보고한다.</li>
                    <li>agent를 한 대씩 움직인다. subgraph에 할당된 agent가 먼저이고, 앞서 처리할 subgraph가 남지 않은
                        것들 중에서 고른다. 논문은 그 사이의 순서를 정하지 않는다. 구현은 한 subgraph를 모두 끝낸 뒤 다음
                        subgraph로 넘어가고, 그 안에서는 index가 가장 작은 agent를 고른다. 한 subgraph의 goal에 멈춘
                        agent가 다른 subgraph를 빈 vertex에서 끊어 놓을 수 있기 때문이다. 할당되지 않은 agent는
                        마지막이다. push는 끝난 agent를
                        움직이지 않는다. 그래프가 cycle 하나로만 된 polygon이면 경로도 끝난 agent의 셀을 피한다. 그 밖의
                        그래프에서는 경로가 그 셀을 지날 수 있고, 이때는 swap이나 rotate로 처리한다.</li>
                    <li>경로 <InlineMath math="q"/>에는 지나온 셀이 기록된다. 다음 스텝이 q에 있는 셀이면 ROTATE가 그
                        cycle의 agent들을 전진시킨다. cycle에 빈 셀이 있으면 거기서부터 차례로 한 칸씩 옮긴다. 가득
                        차 있으면 agent 하나를 cycle 밖으로 밀어내고 바로 뒤의 agent와 swap한 다음, 나머지를 옮기고 밀어낸
                        이동을 되돌린다.</li>
                    <li>PUSH는 Push and Swap과 같은 방식으로 늘어선 agent들을 한 칸씩 민다. SWAP은 두 agent를 degree ≥ 3
                        vertex로 옮기고, 그 이웃 둘을 네 단계로 비운다(알고리즘 12). 통로에는 그런 vertex가 없다.</li>
                    <li>swap 후보를 시도하는 동안의 이동은 기록해 둔다. 실패하면 모두 되돌리고, 성공하면 두 agent의 역할을
                        바꿔 역순으로 실행한다. 논문의 알고리즘 9(불필요한 이동 제거)는 구현하지 않았으므로, 표시되는 비용은
                        줄이지 않은 이동 수다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <h3>An exchange at a junction</h3>
                    <p>
                        The corridor L–C–R has one more cell B below C. Agent 0 goes from L to R and agent 1 from R to L. The graph is
                        a star, so its only subgraph is the junction {"{C}"}, and <InlineMath math="m = 4 - 2 = 2"/>. Both agents are
                        assigned to it by their starts and by their goals, and solving begins. These are all moves of the Python
                        implementation:
                    </p>
                    <table>
                        <thead><tr><th>#</th><th>Operation</th><th>Move</th><th>L</th><th>C</th><th>R</th><th>B</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>start</td><td></td><td>0</td><td>–</td><td>1</td><td>–</td></tr>
                        <tr><td>1</td><td>PUSH, C is empty</td><td>0: L → C</td><td>–</td><td>0</td><td>1</td><td>–</td></tr>
                        <tr><td>2</td><td>PUSH fails, since R has no other neighbor. SWAP at C with empty neighbors L and B</td><td>0: C → B</td><td>–</td><td>–</td><td>1</td><td>0</td></tr>
                        <tr><td>3</td><td>exchange</td><td>1: R → C</td><td>–</td><td>1</td><td>–</td><td>0</td></tr>
                        <tr><td>4</td><td>exchange</td><td>1: C → L</td><td>1</td><td>–</td><td>–</td><td>0</td></tr>
                        <tr><td>5</td><td>exchange</td><td>0: B → C</td><td>1</td><td>0</td><td>–</td><td>–</td></tr>
                        <tr><td>6</td><td>exchange</td><td>0: C → R</td><td>1</td><td>–</td><td>0</td><td>–</td></tr>
                        <tr><td>7</td><td>exchange ends, the pair has traded places</td><td>1: L → C</td><td>–</td><td>1</td><td>0</td><td>–</td></tr>
                        <tr><td>8</td><td>PUSH, L is empty</td><td>1: C → L</td><td>1</td><td>–</td><td>0</td><td>–</td></tr>
                        </tbody>
                    </table>
                    <p>
                        Agent 1 passes through its goal L in move 4 but has to return to C, because an exchange always restores the
                        two cells it started from. The optimal plan needs 6 moves. The two extra ones, 7 and 8, are of the kind that
                        the smoothing step of the paper removes.
                    </p>
                    <h3>Number of empty cells and the merge distance</h3>
                    <p>
                        The second example shows what the condition <InlineMath math="m-2"/> means. The map has the shape of an H lying on
                        its side: a corridor (1,0), (1,1), (1,2), (1,3) whose two ends are junctions, each with one cell above and one
                        below. It has 8 cells, and the two junctions are 3 steps apart. The table compares the
                        decomposition computed by the implementation with an exhaustive enumeration of all assignments that can be
                        reached. The first four agents start in the outer cells and any further ones on the junctions.
                    </p>
                    <table>
                        <thead><tr><th>Agents</th><th><InlineMath math="m"/></th><th><InlineMath math="m-2"/></th><th>Subgraphs</th><th>Reachable assignments</th><th>Cells agent 0 can reach</th></tr></thead>
                        <tbody>
                        <tr><td>2</td><td>6</td><td>4</td><td>one, the whole corridor</td><td>56 of 56</td><td>8</td></tr>
                        <tr><td>3</td><td>5</td><td>3</td><td>one, the whole corridor</td><td>336 of 336</td><td>8</td></tr>
                        <tr><td>4</td><td>4</td><td>2</td><td>two, one per junction</td><td>280 of 1,680</td><td>6</td></tr>
                        <tr><td>5</td><td>3</td><td>1</td><td>two</td><td>224 of 6,720</td><td>5</td></tr>
                        <tr><td>6</td><td>2</td><td>0</td><td>two</td><td>112 of 20,160</td><td>4</td></tr>
                        </tbody>
                    </table>
                    <p>
                        With three agents the distance 3 equals <InlineMath math="m-2"/>, the junctions are merged, and every assignment
                        can be reached. A fourth agent splits the map: agent 0, which starts at (0,0), can still walk along the plank up
                        to the other junction, but it can no longer enter the outer cells there. The plank of a subgraph has length at most{" "}
                        <InlineMath math="m-1"/> in the paper, and the last column confirms it. The reachable cells are the junction,
                        its two outer cells and <InlineMath math="m-1 = 3, 2, 1"/> cells of the corridor.
                    </p>
                </>}
                ko={<>
                    <h3>Junction에서의 맞교환</h3>
                    <p>
                        통로 L–C–R이 있고 C 아래에 셀 B가 하나 있다. agent 0은 L에서 R로, agent 1은 R에서 L로 간다. 그래프가 별
                        모양이므로 subgraph는 junction {"{C}"} 하나이고 <InlineMath math="m = 4 - 2 = 2"/>다. 두 agent는 start로 보나 goal로
                        보나 이 subgraph에 할당되므로 solve가 시작된다. Python 구현의 이동을 모두 적으면 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>#</th><th>연산</th><th>이동</th><th>L</th><th>C</th><th>R</th><th>B</th></tr></thead>
                        <tbody>
                        <tr><td>0</td><td>시작</td><td></td><td>0</td><td>–</td><td>1</td><td>–</td></tr>
                        <tr><td>1</td><td>PUSH. C가 비어 있다</td><td>0: L → C</td><td>–</td><td>0</td><td>1</td><td>–</td></tr>
                        <tr><td>2</td><td>R에는 다른 이웃이 없어 PUSH가 실패한다. 빈 이웃 L과 B가 있는 C에서 SWAP</td><td>0: C → B</td><td>–</td><td>–</td><td>1</td><td>0</td></tr>
                        <tr><td>3</td><td>exchange</td><td>1: R → C</td><td>–</td><td>1</td><td>–</td><td>0</td></tr>
                        <tr><td>4</td><td>exchange</td><td>1: C → L</td><td>1</td><td>–</td><td>–</td><td>0</td></tr>
                        <tr><td>5</td><td>exchange</td><td>0: B → C</td><td>1</td><td>0</td><td>–</td><td>–</td></tr>
                        <tr><td>6</td><td>exchange</td><td>0: C → R</td><td>1</td><td>–</td><td>0</td><td>–</td></tr>
                        <tr><td>7</td><td>exchange 끝. 두 agent의 자리가 바뀌었다</td><td>1: L → C</td><td>–</td><td>1</td><td>0</td><td>–</td></tr>
                        <tr><td>8</td><td>PUSH. L이 비어 있다</td><td>1: C → L</td><td>1</td><td>–</td><td>0</td><td>–</td></tr>
                        </tbody>
                    </table>
                    <p>
                        agent 1은 4번 이동에서 이미 goal L에 있지만 C로 돌아가야 한다. exchange는 항상 처음의 두 셀을 서로 바꾼 상태로 끝나기
                        때문이다. 최적 계획은 6번 움직인다. 더 들어간 7번과 8번은 논문의 smoothing 단계가 제거하는 종류의 이동이다.
                    </p>
                    <h3>빈 셀의 수와 병합 거리</h3>
                    <p>
                        두 번째 예제는 조건 <InlineMath math="m-2"/>의 의미를 보여 준다. 맵은 H를 옆으로 눕힌 모양이다. 통로 (1,0), (1,1),
                        (1,2), (1,3)의 양 끝이 junction이고, 각각 위아래에 셀이 하나씩 붙어 있다. 셀은 8개이고 두 junction 사이의 거리는
                        3이다. agent는 바깥쪽 네 셀부터 채우고, 다섯 번째부터는 junction에 놓는다. 이 상태에서 구현이 계산한 분해와 도달 가능한
                        assignment를 전부 열거한 결과를 비교했다.
                    </p>
                    <table>
                        <thead><tr><th>Agent 수</th><th><InlineMath math="m"/></th><th><InlineMath math="m-2"/></th><th>Subgraph</th><th>도달 가능한 assignment</th><th>Agent 0이 갈 수 있는 셀 수</th></tr></thead>
                        <tbody>
                        <tr><td>2</td><td>6</td><td>4</td><td>하나. 통로 전체</td><td>56개 중 56개</td><td>8</td></tr>
                        <tr><td>3</td><td>5</td><td>3</td><td>하나. 통로 전체</td><td>336개 중 336개</td><td>8</td></tr>
                        <tr><td>4</td><td>4</td><td>2</td><td>둘. junction마다 하나</td><td>1,680개 중 280개</td><td>6</td></tr>
                        <tr><td>5</td><td>3</td><td>1</td><td>둘</td><td>6,720개 중 224개</td><td>5</td></tr>
                        <tr><td>6</td><td>2</td><td>0</td><td>둘</td><td>20,160개 중 112개</td><td>4</td></tr>
                        </tbody>
                    </table>
                    <p>
                        agent가 셋이면 거리 3이 <InlineMath math="m-2"/>와 같아 두 junction이 합쳐지고, 모든 assignment에 도달할 수 있다.
                        agent가 하나 더 늘면 맵이 둘로 나뉜다. (0,0)에서 시작한 agent 0은 plank를 따라 반대편 junction까지는 갈 수 있지만
                        그 바깥쪽 셀에는 들어가지 못한다. 논문에서 subgraph의 plank 길이는 <InlineMath math="m-1"/> 이하이고, 마지막
                        열이 이를 확인해 준다. 갈 수 있는 셀은 junction 하나, 바깥쪽 셀 둘, 통로의 셀{" "}
                        <InlineMath math="m-1 = 3, 2, 1"/>개다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    With at least two empty cells, the algorithm guarantees both answers: a returned plan is valid, and a
                    failure means that no plan exists. All of this is computed on the original graph without searching the joint
                    space. The two items below explain the assignment check and why the corridor is unsolvable.
                </p>}
                ko={<p>
                    빈 셀이 둘 이상이면 알고리즘은 두 답을 모두 보장한다. 반환된 계획은 유효하고, 실패는 계획이 없다는 뜻이다.
                    joint 공간을 탐색하지 않고 원래 그래프 위에서 계산해 얻는 결과다. 아래에서 assignment 검사의 근거와 통로를 풀
                    수 없는 이유를 설명한다.
                </p>}
            />
            <Proof title={t("Why the merge distance is m − 2 and the assignment check is valid", "병합 거리가 m − 2인 이유와 assignment 검사의 근거")}>
                <T
                    en={<>
                        <p>
                            Take two subgraphs joined by an isthmus, a chain of degree-2 vertices. Kornhauser (1984)
                            showed that agents separated by an isthmus longer than{" "}
                            <InlineMath math="m-2"/> cannot be exchanged, where <InlineMath math="m"/> is the number of
                            empty cells. Subgraphs within that distance can be merged into one. The paper then proves
                            two facts about the merged subgraphs:
                        </p>
                        <ul>
                            <li>An agent assigned to a subgraph can only reach that subgraph and its planks.</li>
                            <li>Two adjacent agents assigned to the same subgraph can always be swapped (Proposition
                                3). The agent can therefore reach every vertex of the subgraph and its planks.</li>
                        </ul>
                        <p>
                            By the first fact, an agent whose start and goal are assigned differently can never reach its
                            goal. The check <InlineMath math="f \neq f'"/>, which compares the two assignments,
                            therefore never rejects a solvable instance. By the second fact, a swap needed while solving
                            within a subgraph always succeeds.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            두 subgraph가 isthmus, 즉 degree 2인 vertex의 chain으로 이어져 있다고 하자. Kornhauser(1984)는 빈 셀이{" "}
                            <InlineMath math="m"/>개일 때 <InlineMath math="m-2"/>보다 긴 isthmus로 떨어진 agent끼리는 맞바꿀 수
                            없음을 보였다. 거리가 그 이하인 subgraph는 하나로 합칠 수 있다. 논문은 이렇게 합친 subgraph에
                            대해 두 가지를 증명한다:
                        </p>
                        <ul>
                            <li>subgraph에 할당된 agent는 그 subgraph와 plank 안에서만 움직일 수 있다.</li>
                            <li>같은 subgraph에 할당된 인접한 두 agent는 항상 swap할 수 있다(명제 3). 따라서 agent는 그
                                subgraph와 plank의 모든 vertex에 도달할 수 있다.</li>
                        </ul>
                        <p>
                            첫 번째 사실에 따라 start와 goal의 assignment가 다른 agent는 goal에 도달할 수 없다. 그러므로 두 assignment를
                            비교하는 <InlineMath math="f \neq f'"/> 검사가 풀 수 있는 instance를 탈락시키는 일은 없다. 두 번째
                            사실에 따라 한 subgraph 안에서 필요한 swap은 항상 성공한다.
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Why the corridor is unsolvable", "통로를 풀 수 없는 이유")}>
                <T
                    en={<p>
                        A width-1 corridor has no cycle and no vertex of degree ≥ 3, so the decomposition yields no
                        subgraphs. Every agent is unassigned, both for its start and for its goal. The assignment check
                        therefore passes and solve starts. Agent 0 walks up to agent 1, which stands at the dead end and
                        cannot be pushed. A swap is impossible too, because an unassigned agent has no swap vertex, and
                        the planner returns <InlineMath math="\text{success} = \text{false}"/>. This result is correct:
                        two agents in a line can never change their order.
                    </p>}
                    ko={<p>
                        폭 1 통로에는 cycle도 없고 degree ≥ 3 vertex도 없으므로 분해해도 subgraph가 나오지 않는다. 모든
                        agent는 start 기준으로도 goal 기준으로도 할당되지 않은 상태다. 그래서 assignment 검사는 통과하고 solve가
                        시작된다. agent 0은 agent 1 앞까지 가지만, agent 1은 막다른 끝에 있어 밀리지 않는다. 할당되지 않은
                        agent에게는 swap할 vertex도 없으므로 planner는 <InlineMath math="\text{success} = \text{false}"/>를
                        반환한다. 이 결과는 옳다. 한 줄로 선 두 agent는 순서를 바꿀 수 없다.
                    </p>}
                />
            </Proof>

            <T
                en={<>
                    <h3>What the theorem covers</h3>
                    <p>
                        Theorem 1 of de Wilde et al. states that Push and Rotate is complete for the class of Multi-agent Pathfinding
                        problems with at least two empty vertices. The proof has three steps. Each round of the solve loop adds one agent to the
                        finished set. A finished agent that a swap has displaced is always adjacent to its goal and on the path{" "}
                        <InlineMath math="q"/>. After finitely many rounds the path has been unwound and all these agents are back. The
                        first step rests on a lemma: if push fails between two agents of a solvable instance, they belong to the
                        same subgraph, so by Proposition 3 the swap succeeds. The condition of two empty vertices matters. With one empty
                        vertex only the agents next to it can move, and a swap in the sense above is impossible. In terms of cost, the
                        paper bounds the running time by <InlineMath math="O(|V|^5 n)"/> and the number of moves by{" "}
                        <InlineMath math="O(n |V|^3)"/> for <InlineMath math="n"/> agents.
                    </p>
                    <p>
                        The theorem concerns the algorithm of the paper. The implementation was checked against the exhaustive
                        search used on the previous page, with the same 10,000 random instances. It agreed on 9,999: it solved
                        8,060 of the 8,061 solvable instances and rejected all 1,939 unsolvable ones. In the
                        remaining case four agents occupy six cells, so <InlineMath math="m = 2"/>. An agent of one subgraph is finished
                        first and stands on its junction. It thereby shuts in an agent that still has to leave the neighboring
                        subgraph, and the computed priorities do not prevent this order. When{" "}
                        <InlineMath math="m"/> is only just two and several subgraphs are adjacent, a failure of this implementation
                        should therefore be checked with another planner before it is taken as proof that the instance is unsolvable.
                    </p>
                </>}
                ko={<>
                    <h3>정리가 보장하는 범위</h3>
                    <p>
                        de Wilde et al.의 Theorem 1은 빈 vertex가 둘 이상인 Multi-agent Pathfinding 문제에서 Push and Rotate가 complete하다고
                        말한다. 증명은 세 단계다. solve 루프가 한 번 돌 때마다 끝난 agent가 하나 늘어난다. swap 때문에 밀려난 끝난 agent는
                        항상 자기 goal 바로 옆에 있고 경로 <InlineMath math="q"/> 위에 있다. 유한한 횟수 안에 q가 모두 풀리고 이런 agent는
                        전부 제자리로 돌아온다. 첫 단계는 보조정리 하나에 의존한다. 풀 수 있는 instance에서 두 agent 사이의 push가
                        실패하면 둘은 같은 subgraph에 속하고, 따라서 Proposition 3에 의해 swap이 성공한다. 빈 vertex가 둘이라는 조건은 꼭
                        필요하다. 하나뿐이면 그 옆의 agent만 움직일 수 있어 위에서 정의한 swap을 할 수 없다. 계산량에 대해서는 agent{" "}
                        <InlineMath math="n"/>대일 때 실행 시간 <InlineMath math="O(|V|^5 n)"/>, 이동 횟수{" "}
                        <InlineMath math="O(n |V|^3)"/>의 상한이 제시되어 있다.
                    </p>
                    <p>
                        정리는 논문의 알고리즘에 대한 것이다. 구현은 이전 페이지와 같은 무작위 instance 10,000개에서 전수 탐색 결과와
                        비교했고 9,999개에서 일치했다. 풀 수 있는 8,061개 중 8,060개를 풀었고, 풀 수 없는 1,939개는 모두 실패로
                        판정했다. 일치하지 않은 하나는 셀 여섯 개에 agent가 넷 있어 <InlineMath math="m = 2"/>인 경우다. 한 subgraph의
                        agent가 먼저 끝나 자기 junction에 서는 바람에, 옆 subgraph에서 아직 나와야 하는 agent가 갇힌다. 계산된 우선순위는
                        이 순서를 막지 못했다. 따라서 <InlineMath math="m"/>이 겨우 2이고 subgraph 여러 개가 붙어 있을 때 이 구현이
                        실패하면, 풀 수 없다고 결론짓기 전에 다른 planner로 확인해야 한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs this planner in your browser. Draw walls, drag a numbered dot or its ring
                    to move an agent's start or goal, or add agents. Every edit re-plans and replays from step 0.{" "}
                    <code>corridor01_head_on</code> is the head-on exchange without a junction, and it fails.{" "}
                    <code>tee01_head_on</code> adds one cell to that corridor. The pair moves to the junction, trades
                    places there, and finishes in 8 + 8 = 16 moves. <code>pocket01_swap</code> takes 6 + 6 = 12 moves,
                    against 14 for Push and Swap. <code>pocket01_rotate</code> puts three agents in the pocket corridor.
                    After some swaps, agents 0 and 2 stand on each other's goals, the cells (1,3) and (1,2), and form a
                    cycle of length two. Rotate resolves it. The total is 35 moves, against 47 for the Push and Swap
                    implementation. In <code>open01_cross</code> there is no interference and both agents keep their
                    shortest costs (16 + 17). <code>maze01_two</code> takes 72 against an optimum of 66.
                </p>}
                ko={<p>
                    아래 sandbox는 이 planner를 브라우저에서 실행한다. 벽을 그리거나, 번호가 적힌 점이나 링을 끌어 agent의
                    start/goal을 옮기거나, agent를 추가할 수 있다. 편집할 때마다 다시 계획하고 스텝 0부터 재생한다.{" "}
                    <code>corridor01_head_on</code>은 갈림길이 없는 통로의 정면 맞교환이고, 실패한다.{" "}
                    <code>tee01_head_on</code>은 그 통로에 셀 하나를 더한 맵이다. 두 agent가 갈림길로 이동해 자리를 바꾸고 8 +
                    8 = 16 이동으로 끝난다. <code>pocket01_swap</code>은 6 + 6 = 12 이동이고, Push and Swap은 14였다.{" "}
                    <code>pocket01_rotate</code>에는 pocket이 붙은 통로에 agent가 셋 있다. swap을 거치고 나면 agent 0과 2가
                    서로의 goal인 (1,3)과 (1,2)에 서서 길이 2짜리 cycle을 이루고, rotate가 이를 해소한다. 전체 35 이동으로,
                    Push and Swap 구현의 47보다 적다. <code>open01_cross</code>에서는 간섭이 없어 둘 다 최단 비용을
                    유지한다(16 + 17). <code>maze01_two</code>는 최적 66에 대해 72를 쓴다.
                </p>}
            />
            <Sandbox label={t(
                "Live push_and_rotate sandbox. Draw walls, drag endpoints or add agents to re-plan and replay",
                "라이브 push_and_rotate sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 재생한다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner is implemented in Python and C++, and the sandbox above runs a TypeScript version.
                    All three use the same neighbor order, row-major scans, BFS enqueue-order tie-breaks and rollback
                    rules, so they produce the same trace on the same scenario. After each merge of two subgraphs the
                    scan over pairs restarts from the beginning, because the result can depend on which pair is merged
                    first. The code below is the repository source.
                </p>}
                ko={<p>
                    Python과 C++로 구현했고, 위 sandbox는 TypeScript 버전을 실행한다. 셋 모두 이웃 순서, row-major 스캔, BFS
                    enqueue 순서의 tie-break, rollback 규칙이 같아서 같은 시나리오에서 같은 trace를 낸다. subgraph 둘을 합칠
                    때마다 쌍을 처음부터 다시 훑는다. 어느 쌍을 먼저 합치느냐에 따라 이후 결과가 달라질 수 있기 때문이다. 아래
                    코드는 저장소의 실제 소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/search/push_and_rotate.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/search/push_and_rotate.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/search/push_and_rotate.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/search/push_and_rotate.hpp`,
                            },
                            {
                                name: "cpp/src/search/push_and_rotate.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/search/push_and_rotate.cpp`,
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
                    B. de Wilde, A. W. ter Mors, C. Witteveen,{" "}
                    <a href="https://doi.org/10.1613/jair.4447" target="_blank" rel="noopener noreferrer">
                        <em>Push and Rotate: a Complete Multi-agent Pathfinding Algorithm</em>
                    </a>,
                    Journal of Artificial Intelligence Research 51 (2014) 443–492.
                </li>
                <li>
                    D. Kornhauser, G. Miller, P. Spirakis,{" "}
                    <a href="https://doi.org/10.1109/SFCS.1984.715921" target="_blank" rel="noopener noreferrer">
                        <em>Coordinating Pebble Motion on Graphs, the Diameter of Permutation Groups, and Applications</em>
                    </a>,
                    FOCS, 1984.
                </li>
            </ol>
        </>
    )
}

export default PushAndRotate
