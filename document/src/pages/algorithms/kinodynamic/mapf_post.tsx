import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import Sandbox, {ScenarioPreset} from "../../../components/panels/Sandbox";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import {runMapfPost} from "../../../libs/algorithms/mapf_post";
import {GridMap} from "../../../libs/grid";
import {Cell, TraceEvent} from "../../../libs/trace/types";
import pyImpl from "../../../../../python/mrmp/kinodynamic/mapf_post.py?raw";
import cppHeader from "../../../../../cpp/include/mrmp/kinodynamic/mapf_post.hpp?raw";
import cppImpl from "../../../../../cpp/src/kinodynamic/mapf_post.cpp?raw";

// 라이브 sandbox의 엔진 — 모듈 상수여야 identity가 안정적이라 SandboxScene이 map/agents/vmax
// 변경에만 재실행한다. 파라미터는 config 기본값 그대로: safety marker δ = 1/4(모든 데모 vmax가
// 이진 유리수라 시간이 정확하다)와 상속된 CBS budget 256.
const runLive = (map: GridMap, tasks: Array<[Cell, Cell]>, vmax: number[]): TraceEvent[] =>
    runMapfPost(map, tasks, vmax, {delta: 0.25, max_ct_expansions: 256})

// 시나리오 preset — cell 좌표는 데모/parity와 동일한 좌표계이고 vmax가 timed 시나리오의
// 네 번째 입력이다(전부 이진 유리수: 1, 2, 1/4).
const PRESETS: ScenarioPreset[] = [
    {name: "open01_cross_timed", map: "open01", agents: [[[10, 1], [10, 17]], [[1, 9], [18, 9]]], vmax: [1, 2]},
    {name: "open01_swap_timed", map: "open01", agents: [[[10, 2], [10, 16]], [[10, 16], [10, 2]]], vmax: [1, 1]},
    {name: "pocket01_swap_timed", map: "pocket01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]], vmax: [1, 1]},
    {name: "tee01_head_on_timed", map: "tee01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]], vmax: [1, 1]},
    {name: "corridor01_head_on_timed", map: "corridor01", agents: [[[1, 1], [1, 5]], [[1, 5], [1, 1]]], vmax: [1, 1]},
    {name: "maze01_two_timed", map: "maze01", agents: [[[17, 1], [5, 16]], [[17, 16], [5, 1]]], vmax: [1, 0.25]},
]

const REPO = "https://github.com/robotics-study/mrmp_introduction"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 증명은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const MapfPost = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The search and sampling pages end with a path for each agent. MAPF-POST, from “Multi-Agent Path Finding with
                    Kinematic Constraints” (Hönig et al., ICAPS 2016), does not plan new paths. It takes a collision-free
                    discrete plan (here from CBS) and converts it into an execution schedule. Waits are removed from each
                    agent's path, and every location that remains gets its earliest arrival time. A move takes at
                    least <InlineMath math="1/v_k"/> instead of one step, and a robot that has to wait drives part of the edge more
                    slowly instead of stopping on a cell. Around each location there is an open protected cloud of
                    radius <InlineMath math="\delta"/>, and the schedule fixes the order in which agents pass through it.
                </p>}
                ko={<p>
                    search와 sampling 페이지의 결과물은 agent별 경로였다. MAPF-POST는 “Multi-Agent Path Finding with Kinematic
                    Constraints”(Hönig et al., ICAPS 2016)에서 나온 방법으로, 경로를 새로 계획하지 않는다. 충돌 없는 이산
                    계획(여기서는 CBS의 결과)을 받아 실행 스케줄로 바꾼다. agent별 경로에서 대기를 지우고, 남은 위치마다 가장 이른
                    도착 시각을 정한다. 이동 한 번에 한 스텝이 아니라 적어도{" "}
                    <InlineMath math="1/v_k"/>만큼의 시간이 걸리고, 기다려야 하는 robot은 셀에 멈추지 않고 edge의 일부를 천천히
                    지난다. 각 위치 둘레에는 반지름{" "}
                    <InlineMath math="\delta"/>의 열린 protected cloud가 있고, 스케줄은 agent들이 이 영역을 지나는 순서를 지킨다.
                </p>}
            />

            <h2>{t("Converting a MAPF Plan into an Execution Schedule", "MAPF 계획을 실행 스케줄로 변환")}</h2>
            <T
                en={<>
                    <p>
                        A discrete plan says that agent 0 occupies cell <InlineMath math="c"/> at step 7. It does not say when
                        the robot enters the cell, how long it stays, or when it leaves. It also assumes that all robots move at
                        the same speed and stay synchronized, which real robots do not. The conversion deletes every wait,
                        keeping the first occurrence of each location, and assigns the earliest arrival time to every location
                        that is left. The arrival times determine the motion. A robot leaves each cell at{" "}
                        <InlineMath math="v_k"/> until it is <InlineMath math="\delta"/> away, crosses the middle of the edge at
                        the constant speed that uses up the available time, and covers the last{" "}
                        <InlineMath math="\delta"/> at <InlineMath math="v_k"/> again. The discrete step
                        numbers are used only to decide which visitor of a shared cell comes first.
                    </p>
                    <p>
                        Post-processing keeps the guarantees of the discrete planner. The underlying plan is still the one CBS
                        found, optimal in sum of costs on the grid. The conversion turns it into a Temporal Plan Graph (TPG) and
                        then into a Simple Temporal Network (STN) that is always consistent, so the earliest schedule exists
                        whenever a plan does. The limits carry over too. Where CBS exhausts its budget, as in the width-1
                        corridor, there is no plan to post-process, and the planner reports failure with all metrics set to zero.
                    </p>
                </>}
                ko={<>
                    <p>
                        이산 계획은 agent 0이 스텝 7에 셀 <InlineMath math="c"/>를 점유한다고만 말한다. robot이 언제 들어오고,
                        얼마나 머물고, 언제 떠나는지는 알 수 없다. 게다가 모든 robot이 같은 속도로 박자를 맞춰 움직인다고 가정하는데
                        실제 robot은 그렇지 않다. 변환은 각 위치에 처음 도착한 시점만 남기고 대기를 모두 지운 뒤, 남은 위치마다 가장
                        이른 도착 시각을 정한다. 도착 시각이 정해지면 운동도 정해진다. robot은 셀에서 <InlineMath math="\delta"/>만큼
                        벗어날 때까지 <InlineMath math="v_k"/>로 움직이고, edge의 가운데는 남은 시간에 맞춘 일정한 속도로 지나고,
                        마지막 <InlineMath math="\delta"/>는 다시 <InlineMath math="v_k"/>로 움직인다. 이산
                        스텝 번호는 공유 셀에 누가 먼저 오는지 정할 때만 쓴다.
                    </p>
                    <p>
                        후처리를 쓰면 이산 planner의 보장이 유지된다. 바탕이 되는 계획은 CBS가 찾은 그대로이고, 격자에서
                        sum-of-costs가 최적이다. 변환은 이 계획을 Temporal Plan Graph(TPG)로, 다시 Simple Temporal
                        Network(STN)로 바꾼다. 이 STN은 항상 일관되므로 계획이 있으면 가장 이른 스케줄도 반드시 있다. 한계도 그대로
                        이어진다. 폭 1 통로처럼 CBS가 budget을 다 쓰는 곳에는 후처리할 계획이 없고, planner는 모든 metric을 0으로 두고
                        실패를 보고한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li>
                            <strong>It is a post-processor.</strong> The plan comes from CBS, optimal on the grid within its
                            budget, and no search is added. If the discrete instance yields no plan, the result is “no plan to
                            post-process” with every metric at zero. The head-on case on <code>corridor01</code> fails here
                            because it fails in CBS.
                        </li>
                        <li>
                            <strong>The STN is always consistent.</strong> The constraint graph built from a collision-free plan is
                            acyclic, and every constraint has only a lower bound. A schedule therefore exists for every
                            collision-free plan (Theorem 1 below).
                        </li>
                        <li>
                            <strong>Agents keep a positive distance.</strong> Each agent moves at constant speed on every edge of
                            the augmented graph, and any two agents stay at graph distance at least{" "}
                            <InlineMath math="2\delta \cdot v_{\min}/v_{\max} > 0"/> (Theorem 2 below). Here{" "}
                            <InlineMath math="v_{\min}"/> and <InlineMath math="v_{\max}"/> are the slowest and fastest speeds
                            actually driven, so a long wait lowers the bound.
                        </li>
                        <li>
                            <strong>Flow time and makespan are minimal for the given plan.</strong> The earliest schedule minimizes
                            both the sum of arrival times (flow time, reported as <code>sum_of_costs</code>) and the makespan among
                            all schedules that respect the constraints. The routes and the passing order stay fixed, so another
                            discrete plan may give a better schedule. The paper also has an LP that maximizes the minimum velocity{" "}
                            <InlineMath math="v_{\min}"/>, which is not implemented here.
                        </li>
                        <li>
                            <strong>Cost.</strong> For K agents and discrete makespan T the graph has{" "}
                            <InlineMath math="O(KT)"/> vertices and <InlineMath math="O(K^2T)"/> edges. The schedule is computed by
                            Bellman-Ford. One pass visits every edge, and the number of passes is at most about the number of
                            vertices. <code>expanded_nodes</code> counts the relaxations that improved a label. Expansions made
                            inside CBS are not included.
                        </li>
                        <li>
                            <strong>Unit velocity gives the discrete plan as an upper bound.</strong> With{" "}
                            <InlineMath math="v_k = 1"/> for every agent, the discrete arrival steps satisfy all constraints, so the
                            earliest schedule is never later than the plan. If the plan has no waits, the times are identical.
                            Multiplying every velocity by the same factor divides every time by that factor, because all lower
                            bounds are either 0 or a length divided by a velocity.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li>
                            <strong>후처리기다.</strong> 계획은 CBS에서 온다. budget 안에서 찾은 계획은 격자에서 최적이고, 여기서 탐색을
                            더 하지는 않는다. 이산 instance에서 계획을 얻지 못하면 결과는 “후처리할 계획 없음”이고 모든 metric은 0이다.{" "}
                            <code>corridor01</code>의 정면 교환이 여기서 실패하는 것도 CBS가 실패하기 때문이다.
                        </li>
                        <li>
                            <strong>STN은 항상 일관된다.</strong> 충돌 없는 계획에서 만든 제약 그래프는 acyclic이고, 모든 제약에는
                            하한만 있다. 따라서 충돌 없는 계획이 있으면 스케줄도 반드시 존재한다(아래 정리 1).
                        </li>
                        <li>
                            <strong>agent 사이에 양의 거리가 유지된다.</strong> agent는 augmented TPG의 각 edge를 일정한 속도로
                            지나고, 두 agent의 그래프 거리는 항상{" "}
                            <InlineMath math="2\delta \cdot v_{\min}/v_{\max} > 0"/> 이상이다(아래 정리 2).{" "}
                            <InlineMath math="v_{\min}"/>과 <InlineMath math="v_{\max}"/>는 실제로 움직인 속도의 최솟값과 최댓값이므로,
                            오래 기다리는 agent가 있으면 하한도 작아진다.
                        </li>
                        <li>
                            <strong>주어진 계획에 대해 flow time과 makespan이 최소다.</strong> 가장 이른 스케줄은 제약을 지키는 모든
                            스케줄 중에서 도착 시각의 합(flow time, <code>sum_of_costs</code>로 보고)과 makespan을 함께 최소화한다.
                            route와 통과 순서는 고정되어 있으므로 다른 이산 계획에서 더 좋은 스케줄이 나올 수는 있다. 논문에는 최소
                            속도 <InlineMath math="v_{\min}"/>을 최대화하는 LP도 있지만 여기서는 구현하지 않았다.
                        </li>
                        <li>
                            <strong>계산 비용.</strong> agent가 K대이고 이산 makespan이 T이면 vertex는 <InlineMath math="O(KT)"/>개, edge는{" "}
                            <InlineMath math="O(K^2T)"/>개다. 스케줄은 Bellman-Ford로 구한다. 한 패스에서 모든 edge를 한 번씩 보고, 패스
                            수는 많아야 vertex 수 정도다. <code>expanded_nodes</code>는 값을 실제로 개선한 relaxation 횟수다. CBS 내부의 확장은
                            포함하지 않는다.
                        </li>
                        <li>
                            <strong>단위 속도에서는 이산 계획보다 늦어지지 않는다.</strong> 모든 agent가 <InlineMath math="v_k = 1"/>이면
                            이산 도착 스텝이 모든 제약을 만족하므로, 가장 이른 스케줄은 이산 계획보다 늦을 수 없다. 계획에 대기가 없으면
                            두 시각이 같다. 모든 속도에 같은 수를 곱하면 모든 시각이 그 수로 나뉜다. 하한이 전부 0이거나 길이를 속도로 나눈
                            값이기 때문이다.
                        </li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<>
                    <p>
                        The procedure builds a graph and then solves it. Each remaining event, “agent{" "}
                        <InlineMath math="j"/> enters cell <InlineMath math="c"/> at discrete step{" "}
                        <InlineMath math="s"/>”, becomes a vertex. Each move of an agent is split into three constraints by two
                        safety markers, one <InlineMath math="\delta"/> after the cell it leaves and one{" "}
                        <InlineMath math="\delta"/> before the cell it enters. Each cell shared by two agents adds a precedence
                        from the marker after the earlier visit to the marker before the later visit. Every edge is a simple
                        temporal constraint <InlineMath math="[\mathrm{LB}, \infty]"/>, and every agent's first event is fixed at
                        time 0. Bellman-Ford then finds the smallest time that satisfies all constraints at each vertex, which is
                        the earliest schedule.
                    </p>
                    <BlockMath math="\big(u \xrightarrow{\;\delta/v_k\;} m_1 \xrightarrow{\;(1-2\delta)/v_k\;} m_2 \xrightarrow{\;\delta/v_k\;} v\big), \qquad m_1^{j} \xrightarrow{\;[0,\infty]\;} m_2^{k}, \qquad X_S \xrightarrow{\;[0,0]\;} v_{\mathrm{first}}"/>
                    <Terms items={[
                        ["u, v", <>event vertices. Each stands for one event “agent enters a cell at discrete step s”. Waits are deleted, so an agent has one vertex per location it keeps</>],
                        ["m_1, m_2", <>safety markers, extra points on a move edge. <InlineMath math="m_1"/> lies <InlineMath math="\delta"/> past the cell being left and <InlineMath math="m_2"/> lies <InlineMath math="\delta"/> before the cell being entered</>],
                        ["\\delta", <>distance of a safety marker from its cell, 1/4 here. It must be greater than 0, and the paper requires <InlineMath math="2\delta"/> to be smaller than the edge length 1. At <InlineMath math="\delta = 1/2"/> both markers fall on the midpoint of the edge, and an agent waiting there can be hit by the one behind it</>],
                        ["v_k", <>velocity limit of agent k in cells per time unit. The lower bound of each move constraint is a length divided by this velocity</>],
                        ["X_S \\xrightarrow{[0,0]} v_{\\mathrm{first}}", <>the constraint that fixes each agent's first event relative to the start event <InlineMath math="X_S"/>. The interval <InlineMath math="[0,0]"/> makes its time 0</>],
                        ["[\\mathrm{LB}, \\infty]", <>a simple temporal constraint: the time of the tail plus the lower bound is at most the time of the head. The three type-1 pieces use length divided by velocity, and type-2 edges use 0</>],
                    ]}/>
                </>}
                ko={<>
                    <p>
                        먼저 그래프를 만들고 그다음에 푼다. 대기를 지우고 남은 event, 즉 agent <InlineMath math="j"/>가 이산 스텝{" "}
                        <InlineMath math="s"/>에 셀 <InlineMath math="c"/>로 들어가는 event마다 vertex를 하나씩 만든다. agent의 이동
                        하나는 safety marker 두 개를 거쳐 제약 세 개로 나뉜다. marker는 떠나는 셀에서 <InlineMath math="\delta"/>만큼 지난
                        곳과 들어갈 셀의 <InlineMath math="\delta"/> 앞에 놓인다. 두 agent가 공유하는 셀에는 precedence가 하나 생긴다.
                        먼저 온 쪽이 셀을 떠난 뒤의 marker에서 나중에 온 쪽이 셀에 들어가기 전의 marker로 이어진다. 모든 edge는 simple
                        temporal constraint <InlineMath math="[\mathrm{LB}, \infty]"/>이고, 각 agent의 첫 event는 시각 0에 고정한다.
                        Bellman-Ford는 각 vertex에서 모든 제약을 만족하는 가장 작은 시각을 구한다. 이것이 가장 이른 스케줄이다.
                    </p>
                    <BlockMath math="\big(u \xrightarrow{\;\delta/v_k\;} m_1 \xrightarrow{\;(1-2\delta)/v_k\;} m_2 \xrightarrow{\;\delta/v_k\;} v\big), \qquad m_1^{j} \xrightarrow{\;[0,\infty]\;} m_2^{k}, \qquad X_S \xrightarrow{\;[0,0]\;} v_{\mathrm{first}}"/>
                    <Terms items={[
                        ["u, v", <>event vertex. “agent가 이산 스텝 s에 셀로 들어간다”는 event 하나를 나타낸다. 대기를 지웠으므로 남은 위치마다 하나씩 있다</>],
                        ["m_1, m_2", <>safety marker. 이동 edge 위에 추가한 점이다. <InlineMath math="m_1"/>은 떠나는 셀에서 <InlineMath math="\delta"/>만큼 지난 곳, <InlineMath math="m_2"/>는 들어갈 셀의 <InlineMath math="\delta"/> 앞에 있다</>],
                        ["\\delta", <>셀에서 safety marker까지의 거리. 여기서는 1/4이다. 0보다 커야 하고, 논문의 조건에 따라 <InlineMath math="2\delta"/>가 edge 길이 1보다 작아야 한다. <InlineMath math="\delta = 1/2"/>이면 두 marker가 edge의 중점에서 겹치고, 거기서 기다리는 agent에 뒤따르는 agent가 부딪힐 수 있다</>],
                        ["v_k", <>agent k의 속도 한계(단위 시간당 칸 수). 이동 제약의 하한은 길이를 이 속도로 나눈 값이다</>],
                        ["X_S \\xrightarrow{[0,0]} v_{\\mathrm{first}}", <>각 agent의 첫 event를 시작 event <InlineMath math="X_S"/>에 고정하는 제약. 구간이 <InlineMath math="[0,0]"/>이므로 시각은 0이다</>],
                        ["[\\mathrm{LB}, \\infty]", <>simple temporal constraint. 꼬리의 시각에 하한을 더한 값이 머리의 시각을 넘지 않아야 한다. type-1의 세 조각은 길이를 속도로 나눈 값을 하한으로 쓰고, type-2의 하한은 0이다</>],
                    ]}/>
                </>}
            />
            <Pseudocode code={`# ── per instance: build the STN once ───────────────────────────────────────
1  routes ← CBS paths with waits deleted (keep the first cell of every run); a kept
   event remembers its discrete step, which is used only to ORDER type-2 edges
2  vertices: one per event, ids in agent-index order then step order; markers take the
   remaining ids in chain order. An agent that never moves is a single vertex with no edge out
3  type-1: every unit move u→v splits into u→m1 [δ/v_k], m1→m2 [(1−2δ)/v_k], m2→v' [δ/v_k]
4  type-2: for each retained event of j at step s, scan every other agent's RAW path beyond
   s; the FIRST later visit t wins (later ones follow by transitivity):
   edge m1_j → m2_k with bound [0, ∞]. A final event is never a type-2 source.
5  fix: X_S → each agent's first event, bound [0, 0]
# ── solve: the DAG's unique fixed point ────────────────────────────────────
6  max-relaxation Bellman-Ford over the edge list in construction order; a pass that
   improves nothing stops the loop. expanded_nodes counts strict improvements only.
   (−∞ + lb stays −∞, so an edge out of an unrelaxed vertex never fires.)
# ── execute: uniform velocity model ────────────────────────────────────────
7  pass m1 at t(c_i) + δ/v_k and m2 at t(c_{i+1}) − δ/v_k, at constant speed on each
   piece; stay on the final cell`}
            />
            <T
                en={<ol>
                    <li>Waits are deleted by keeping the first cell of every run of identical cells. A kept event remembers its
                        discrete step. The step is used only to decide which agent visited a shared cell first, never as a
                        time.</li>
                    <li>Vertices are numbered in a fixed order: by agent index, then by step, with the markers after all events.
                        An agent that never moves has a single vertex and no outgoing edge.</li>
                    <li>A unit move becomes three edges with lower bounds <InlineMath math="\delta/v_k"/>,{" "}
                        <InlineMath math="(1-2\delta)/v_k"/> and <InlineMath math="\delta/v_k"/>. The first marker is{" "}
                        <InlineMath math="\delta"/> past the cell being left. The second is <InlineMath math="\delta"/> before the
                        cell being entered, and this is where the precedence of a later visitor attaches.</li>
                    <li>For type-2 edges the other agent's original path, waits included, is scanned for its first later visit to the
                        cell. That visit is always an arrival: if the agent had already been there one step earlier, the scan would
                        have found it earlier or the discrete plan would contain a collision. An agent's final event has no
                        outgoing move and is never the source of a type-2 edge. It does not need one, because no other agent can
                        enter that cell later without a collision.</li>
                    <li>Every agent's first event is fixed at time 0.</li>
                    <li>All edges are relaxed in construction order until a pass changes nothing. The graph is acyclic (Theorem 1),
                        so this ends with a finite time at every vertex. The result is{" "}
                        <InlineMath math="t(v) = -\mathrm{dist}(v, X_S)"/>, the earliest schedule.</li>
                    <li>In the earliest schedule a marker time follows directly from the arrival next to it. An agent therefore drives
                        at <InlineMath math="v_k"/> near cells and at <InlineMath math="v_k"/> or slower between the two markers. It
                        stays on its last cell. The paper also extends the method to robots that must
                        turn in place, with orientation vertices and rotate actions. That extension is not implemented here.</li>
                </ol>}
                ko={<ol>
                    <li>같은 셀이 이어지는 구간에서 첫 셀만 남겨 대기를 지운다. 남은 event는 자기 이산 스텝을 기억한다. 이 스텝은 공유
                        셀에 누가 먼저 왔는지 정할 때만 쓰고 시각으로는 쓰지 않는다.</li>
                    <li>vertex 번호는 고정된 순서로 매긴다. agent index, 스텝 순이고 marker는 모든 event 뒤에 온다. 움직이지 않는 agent는
                        vertex 하나만 갖고 나가는 edge가 없다.</li>
                    <li>단위 이동 하나는 하한이 <InlineMath math="\delta/v_k"/>, <InlineMath math="(1-2\delta)/v_k"/>,{" "}
                        <InlineMath math="\delta/v_k"/>인 edge 세 개가 된다. 첫 marker는 떠나는 셀에서 <InlineMath math="\delta"/>만큼
                        지난 곳이다. 두 번째 marker는 들어갈 셀의 <InlineMath math="\delta"/> 앞이고, 나중에 오는 agent의 precedence가
                        여기에 붙는다.</li>
                    <li>type-2 edge를 만들 때는 대기가 포함된 상대 agent의 원래 경로에서 그 셀을 나중에 처음 방문하는 스텝을 찾는다.
                        이렇게 찾은 방문은 항상 도착이다. 한 스텝 전에도 그 셀에 있었다면 더 일찍 발견됐거나 이산 계획에 충돌이 있었을
                        것이기 때문이다. agent의 마지막 event는 나가는 이동이 없어 type-2 edge의 출발점이 되지 않는다. 다른 agent가 그
                        셀에 나중에 들어오면 충돌이므로 edge가 필요하지도 않다.</li>
                    <li>모든 agent의 첫 event를 시각 0에 고정한다.</li>
                    <li>한 패스에서 아무것도 바뀌지 않을 때까지 모든 edge를 만든 순서대로 relax한다. 그래프가 acyclic이므로(정리 1) 모든
                        vertex의 시각이 유한한 값으로 정해지고 끝난다. 결과는{" "}
                        <InlineMath math="t(v) = -\mathrm{dist}(v, X_S)"/>, 즉 가장 이른 스케줄이다.</li>
                    <li>가장 이른 스케줄에서는 marker를 지나는 시각이 옆 셀의 도착 시각에서 바로 나온다. 그래서 agent는 셀 근처에서{" "}
                        <InlineMath math="v_k"/>로, 두 marker 사이에서는 <InlineMath math="v_k"/>나 그보다 느린 속도로 움직인다. 마지막
                        셀에 도착하면 계속 머문다. 논문은 제자리에서 회전해야 하는 robot을 위해 orientation vertex와
                        rotate 동작을 넣은 확장도 다루지만 여기서는 구현하지 않았다.</li>
                </ol>}
            />

            <h2>{t("Worked Example", "계산 예제")}</h2>
            <T
                en={<>
                    <p>
                        On <code>tee01_head_on_timed</code> two agents exchange the ends (1,1) and (1,5) of a corridor. The cell (0,3)
                        above its middle is the only place to step aside. Both velocities are 1 and{" "}
                        <InlineMath math="\delta = 1/4"/>, so each move has the lower bounds 1/4, 1/2 and 1/4. CBS returns the plan
                    </p>
                    <table>
                        <thead><tr><th>Step</th><th>0</th><th>1</th><th>2</th><th>3</th><th>4</th><th>5</th><th>6</th></tr></thead>
                        <tbody>
                        <tr><td>Agent 0</td><td>(1,1)</td><td>(1,2)</td><td>(1,2)</td><td>(1,3)</td><td>(1,4)</td><td>(1,5)</td><td></td></tr>
                        <tr><td>Agent 1</td><td>(1,5)</td><td>(1,4)</td><td>(1,3)</td><td>(0,3)</td><td>(1,3)</td><td>(1,2)</td><td>(1,1)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>Graph.</strong> The wait of agent 0 is deleted. Its event at (1,3) keeps step 3. The 4 + 6 moves give 30
                        type-1 edges. Six cells are visited by one agent and later by the other, so there are six type-2 edges:
                    </p>
                    <table>
                        <thead><tr><th>Cell</th><th>First, passes its marker at</th><th>Second, passes its marker at</th><th>Binding?</th></tr></thead>
                        <tbody>
                        <tr><td>(1,1)</td><td>agent 0, 0.25</td><td>agent 1, 5.75</td><td>no</td></tr>
                        <tr><td>(1,2)</td><td>agent 0, 1.25</td><td>agent 1, 4.75</td><td>no</td></tr>
                        <tr><td>(1,3)</td><td>agent 1, 2.25</td><td>agent 0, 2.25</td><td>yes</td></tr>
                        <tr><td>(1,3)</td><td>agent 0, 2.75</td><td>agent 1, 3.75</td><td>no</td></tr>
                        <tr><td>(1,4)</td><td>agent 1, 1.25</td><td>agent 0, 3.25</td><td>no</td></tr>
                        <tr><td>(1,5)</td><td>agent 1, 0.25</td><td>agent 0, 4.25</td><td>no</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>Schedule.</strong> Along its own chain, agent 0 could pass the marker before (1,3) at 1 + 1/4 + 1/2 = 1.75.
                        The third row requires at least 2 + 1/4 = 2.25, the moment at which agent 1 has moved{" "}
                        <InlineMath math="\delta"/> away from (1,3). Agent 0 therefore reaches (1,3) at 2.5, and its arrival times are 0, 1, 2.5,
                        3.5 and 4.5. Agent 1 is never delayed and arrives at 6. The sum is 10.5, and the discrete plan had 5 + 6 = 11.
                    </p>
                    <p>
                        <strong>Motion.</strong> Agent 0 covers the middle half of the edge from (1,2) to (1,3) between 1.25 and 2.25, at speed
                        1/2. At <InlineMath math="t = 2"/> it is 1/4 + 1/2 · 3/4 = 0.625 past (1,2), while agent 1 is exactly at
                        (1,3). Their distance is 0.375. Theorem 2 below guarantees{" "}
                        <InlineMath math="2 \cdot \tfrac14 \cdot \tfrac{1/2}{1} = 0.25"/> with the speeds that occur here.
                    </p>
                    <p>
                        <strong>Choice of δ.</strong> For general <InlineMath math="\delta"/> agent 0 reaches (1,3) at{" "}
                        <InlineMath math="2 + 2\delta"/>, one <InlineMath math="\delta"/> for agent 1 to leave the cloud and one for itself to
                        cross it. The sum is <InlineMath math="10 + 2\delta"/>, that is 10.25, 10.5 and 10.75 for{" "}
                        <InlineMath math="\delta"/> = 1/8, 1/4 and 3/8. A larger <InlineMath math="\delta"/> gives more
                        separation and later arrivals. It has to be chosen from the size of the robots. The agents are points in the model, so
                        a robot of diameter <InlineMath math="D"/> on cells of unit length needs a guaranteed distance above{" "}
                        <InlineMath math="D"/>, and the bound <InlineMath math="2\delta \cdot v_{\min}/v_{\max}"/> becomes small when an agent
                        waits for a long time.
                    </p>
                </>}
                ko={<>
                    <p>
                        <code>tee01_head_on_timed</code>에서는 두 agent가 통로의 양 끝 (1,1)과 (1,5)를 맞바꾼다. 비켜설 수 있는 곳은 통로 가운데
                        위쪽의 (0,3)뿐이다. 두 속도가 모두 1이고 <InlineMath math="\delta = 1/4"/>이므로 이동 하나의 하한은 1/4, 1/2, 1/4이다.
                        CBS가 반환하는 계획은 다음과 같다.
                    </p>
                    <table>
                        <thead><tr><th>스텝</th><th>0</th><th>1</th><th>2</th><th>3</th><th>4</th><th>5</th><th>6</th></tr></thead>
                        <tbody>
                        <tr><td>Agent 0</td><td>(1,1)</td><td>(1,2)</td><td>(1,2)</td><td>(1,3)</td><td>(1,4)</td><td>(1,5)</td><td></td></tr>
                        <tr><td>Agent 1</td><td>(1,5)</td><td>(1,4)</td><td>(1,3)</td><td>(0,3)</td><td>(1,3)</td><td>(1,2)</td><td>(1,1)</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>그래프.</strong> agent 0의 대기를 지운다. (1,3)의 event는 스텝 3을 그대로 기억한다. 이동 4 + 6번에서 type-1 edge
                        30개가 나온다. 한 agent가 지난 셀을 나중에 다른 agent가 지나는 경우가 여섯 번이므로 type-2 edge는 여섯 개다.
                    </p>
                    <table>
                        <thead><tr><th>셀</th><th>먼저 온 agent가 marker를 지나는 시각</th><th>나중 agent가 marker를 지나는 시각</th><th>제약이 작용하는가</th></tr></thead>
                        <tbody>
                        <tr><td>(1,1)</td><td>agent 0, 0.25</td><td>agent 1, 5.75</td><td>아니다</td></tr>
                        <tr><td>(1,2)</td><td>agent 0, 1.25</td><td>agent 1, 4.75</td><td>아니다</td></tr>
                        <tr><td>(1,3)</td><td>agent 1, 2.25</td><td>agent 0, 2.25</td><td>그렇다</td></tr>
                        <tr><td>(1,3)</td><td>agent 0, 2.75</td><td>agent 1, 3.75</td><td>아니다</td></tr>
                        <tr><td>(1,4)</td><td>agent 1, 1.25</td><td>agent 0, 3.25</td><td>아니다</td></tr>
                        <tr><td>(1,5)</td><td>agent 1, 0.25</td><td>agent 0, 4.25</td><td>아니다</td></tr>
                        </tbody>
                    </table>
                    <p>
                        <strong>스케줄.</strong> 자기 체인만 보면 agent 0은 (1,3) 앞의 marker를 1 + 1/4 + 1/2 = 1.75에 지날 수 있다. 셋째 행은 이
                        시각이 2 + 1/4 = 2.25 이상일 것을 요구한다. agent 1이 (1,3)에서 <InlineMath math="\delta"/>만큼 벗어나는 시각이다.
                        따라서 agent 0은 2.5에 (1,3)에 도착하고, 도착 시각은 차례로 0, 1, 2.5, 3.5, 4.5다. agent 1은 한 번도 늦춰지지 않고 6에
                        도착한다. 합은 10.5이고 이산 계획에서는 5 + 6 = 11이었다.
                    </p>
                    <p>
                        <strong>운동.</strong> agent 0은 (1,2)와 (1,3) 사이 edge의 가운데 절반을 1.25에서 2.25까지 속도 1/2로 지난다.{" "}
                        <InlineMath math="t = 2"/>에 (1,2)에서 1/4 + 1/2 · 3/4 = 0.625만큼 나아가 있고, 이때 agent 1은 정확히 (1,3)에 있다.
                        둘의 거리는 0.375다. 여기서 나온 속도로 아래 정리 2가 보장하는 거리는{" "}
                        <InlineMath math="2 \cdot \tfrac14 \cdot \tfrac{1/2}{1} = 0.25"/>다.
                    </p>
                    <p>
                        <strong>δ의 선택.</strong> 일반적인 <InlineMath math="\delta"/>에서 agent 0은 <InlineMath math="2 + 2\delta"/>에 (1,3)에
                        도착한다. agent 1이 cloud를 벗어나는 데 <InlineMath math="\delta"/>, 자신이 cloud를 지나는 데{" "}
                        <InlineMath math="\delta"/>가 든다. 합은 <InlineMath math="10 + 2\delta"/>이고, <InlineMath math="\delta"/>가 1/8, 1/4,
                        3/8이면 10.25, 10.5, 10.75다. <InlineMath math="\delta"/>가 크면 간격이 넓어지고 도착이 늦어진다. 이 값은 robot의
                        크기를 보고 정해야 한다. 모델에서 agent는 점이므로, 셀 길이가 1일 때 지름이 <InlineMath math="D"/>인 robot에는{" "}
                        <InlineMath math="D"/>보다 큰 거리가 보장되어야 한다. 오래 기다리는 agent가 있으면 하한{" "}
                        <InlineMath math="2\delta \cdot v_{\min}/v_{\max}"/>이 작아진다.
                    </p>
                </>}
            />

            <h2>{t("Guarantees and Limitations", "보장과 한계")}</h2>
            <T
                en={<p>
                    Given a collision-free discrete plan, the construction always yields a schedule, and that schedule is the
                    earliest one that satisfies the constraints. It cannot repair a missing plan. In a width-1 corridor with a
                    head-on exchange CBS finds nothing, and MAPF-POST fails as well. It also cannot change the order in which
                    agents pass a shared cell, so any waiting that this order requires remains. Waiting beyond that disappears: on{" "}
                    <code>tee01_head_on_timed</code> the sum of arrival times drops from 11 to 10.5. The proofs below show why the
                    STN is consistent and where the safety distance comes from.
                </p>}
                ko={<p>
                    충돌 없는 이산 계획이 있으면 항상 스케줄이 나오고, 그 스케줄은 제약을 만족하는 것 중 가장 이르다. 계획이 없는 경우를
                    해결해 주지는 못한다. 폭 1 통로의 정면 교환에서는 CBS가 계획을 찾지 못하므로 MAPF-POST도 실패한다. 공유 셀을 지나는
                    순서도 바꾸지 못하므로, 그 순서 때문에 필요한 대기는 남는다. 그 이상의 대기는 사라진다.{" "}
                    <code>tee01_head_on_timed</code>에서는 도착 시각의 합이 11에서 10.5로 줄어든다. 아래 증명은 STN이 일관되는 이유와 안전
                    거리가 어디서 나오는지를 보인다.
                </p>}
            />
            <Proof title={t("Theorem 1 (the STN is always consistent)", "정리 1 (STN은 항상 일관된다)")}>
                <T
                    en={<p>
                        Give every vertex a rank based on discrete steps. An event at step <InlineMath math="s"/> has rank{" "}
                        <InlineMath math="s"/>, the marker right after it has rank <InlineMath math="s + 1/3"/>, and the marker right
                        before an event at step <InlineMath math="t"/> has rank <InlineMath math="t - 1/3"/>. On one agent's chain,
                        consecutive events have steps <InlineMath math="s < t"/>, so <InlineMath math="s < s + 1/3 < t - 1/3 < t"/> and
                        every type-1 edge goes to a higher rank. A type-2 edge goes from the marker after the earlier visit at step{" "}
                        <InlineMath math="s"/> to the marker before the later visit at step <InlineMath math="t"/>. Since{" "}
                        <InlineMath math="t \ge s + 1"/>, again <InlineMath math="s + 1/3 < t - 1/3"/>. Every edge increases the rank,
                        so the graph is acyclic. All upper bounds except those of the source edges are infinite, so the distance graph
                        has no negative cycle and the STN is consistent. Every vertex can be reached from a first event with finite lower
                        bounds, so <InlineMath math="t(v) = -\mathrm{dist}(v, X_S)"/> is finite and is the earliest schedule.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        이산 스텝을 기준으로 vertex마다 순위를 준다. 스텝 <InlineMath math="s"/>의 event는 순위 <InlineMath math="s"/>, 그 직후의
                        marker는 <InlineMath math="s + 1/3"/>, 스텝 <InlineMath math="t"/>의 event 직전 marker는{" "}
                        <InlineMath math="t - 1/3"/>이다. 한 agent의 체인에서 연속한 두 event의 스텝은 <InlineMath math="s < t"/>이므로{" "}
                        <InlineMath math="s < s + 1/3 < t - 1/3 < t"/>이고, type-1 edge는 모두 순위가 높은 쪽으로 간다. type-2 edge는 스텝{" "}
                        <InlineMath math="s"/>의 먼저 온 방문 직후 marker에서 스텝 <InlineMath math="t"/>의 나중 방문 직전 marker로 간다.{" "}
                        <InlineMath math="t \ge s + 1"/>이므로 여기서도 <InlineMath math="s + 1/3 < t - 1/3"/>이다. 모든 edge에서 순위가
                        커지므로 그래프는 acyclic이다. 시작 edge를 빼면 상한이 모두 무한대이므로 distance graph에 음의 cycle이 없고 STN은
                        일관된다. 모든 vertex는 어떤 agent의 첫 event에서 유한한 하한들을 따라 도달할 수 있다. 따라서{" "}
                        <InlineMath math="t(v) = -\mathrm{dist}(v, X_S)"/>는 유한하고, 이 값이 가장 이른 스케줄이다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <Proof title={t("Theorem 2 (distance stays above 2δ·v_min/v_max)", "정리 2 (거리는 항상 2δ·v_min/v_max 이상)")}>
                <T
                    en={<>
                    <p>
                        This is the paper's Theorem 2. It assumes the uniform velocity model: an agent crosses each edge of the
                        augmented graph, marker to marker, at constant speed.{" "}
                        <InlineMath math="v_{\min}"/> and <InlineMath math="v_{\max}"/> are the smallest and largest of these speeds.
                        Let agent <InlineMath math="j"/> visit cell <InlineMath math="c"/> before agent <InlineMath math="k"/>. The
                        type-2 edge requires
                    </p>
                    <BlockMath math="T(m_1^{j}) \;\le\; T(m_2^{k})"/>
                    <Terms items={[
                        ["T(m_1^{j})", <>time at which <InlineMath math="j"/> passes the marker <InlineMath math="\delta"/> after <InlineMath math="c"/></>],
                        ["T(m_2^{k})", <>time at which <InlineMath math="k"/> passes the marker <InlineMath math="\delta"/> before <InlineMath math="c"/></>],
                    ]}/>
                    <p>
                        So <InlineMath math="j"/> has left the protected cloud of <InlineMath math="c"/>, the points closer than{" "}
                        <InlineMath math="\delta"/>, before <InlineMath math="k"/> enters it. Two agents are never in the same cloud at
                        the same time. They also never cross one edge in opposite directions at the same time, because the discrete plan
                        has no edge conflict. Two cases remain in which they can come close.
                    </p>
                    <p>
                        <strong>Same edge, same direction.</strong> When the leader passes the first marker, the follower is still
                        outside the cloud, at distance at least <InlineMath math="2\delta"/>. The follower needs at least{" "}
                        <InlineMath math="2\delta/v_{\max}"/> to reach that marker, and the leader moves at least{" "}
                        <InlineMath math="2\delta \cdot v_{\min}/v_{\max}"/> in the meantime. The same argument applies at the second
                        marker. Between the markers both speeds are constant, so the smallest distance occurs at one of these two
                        moments.
                    </p>
                    <p>
                        <strong>Around one cell.</strong> When one agent enters or leaves the cloud of <InlineMath math="c"/>, the other
                        is at least <InlineMath math="2\delta"/> away. When the first is exactly at <InlineMath math="c"/>, it needs at
                        least <InlineMath math="\delta/v_{\max}"/> to leave the cloud. The approaching agent covers at least{" "}
                        <InlineMath math="\delta \cdot v_{\min}/v_{\max}"/> in that time without entering the cloud. Their distance is
                        therefore at least <InlineMath math="\delta + \delta \cdot v_{\min}/v_{\max} \ge 2\delta \cdot v_{\min}/v_{\max}"/>.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>
                    <p>
                        <strong>Why waiting on a cell is not allowed.</strong> The proof needs <InlineMath math="j"/> to pass its marker at
                        the scheduled time. An agent that stays on a shared cell and then moves at full speed would reach the next cell on
                        time too, but it would still be on the shared cell when <InlineMath math="k"/> is let in. Take three agents at
                        (10,5), (10,4) and (10,3) on <code>open01</code>, all moving right by 8 cells, with velocities 1/4, 1 and 1. The
                        third agent reaches (10,5) at time 2. The second must not reach (10,6) before 5.25, so if it waited on (10,5) the
                        two would collide. Leaving the cloud at once and crossing the middle of the edge slowly keeps them at distance at
                        least 1/14, which equals the bound for the speeds driven here.
                    </p>
                    </>}
                    ko={<>
                    <p>
                        논문의 Theorem 2이고, uniform velocity model을 가정한다. agent가 augmented TPG의 각 edge(marker와 marker 사이)를 일정한
                        속도로 지난다는 모델이다. <InlineMath math="v_{\min}"/>과 <InlineMath math="v_{\max}"/>는 이 속도들의 최솟값과
                        최댓값이다. agent <InlineMath math="j"/>가 셀 <InlineMath math="c"/>를 agent <InlineMath math="k"/>보다 먼저
                        방문한다고 하자. type-2 edge는 다음을 요구한다.
                    </p>
                    <BlockMath math="T(m_1^{j}) \;\le\; T(m_2^{k})"/>
                    <Terms items={[
                        ["T(m_1^{j})", <><InlineMath math="j"/>가 <InlineMath math="c"/>에서 <InlineMath math="\delta"/>만큼 지난 marker를 통과하는 시각</>],
                        ["T(m_2^{k})", <><InlineMath math="k"/>가 <InlineMath math="c"/>의 <InlineMath math="\delta"/> 앞 marker를 통과하는 시각</>],
                    ]}/>
                    <p>
                        따라서 <InlineMath math="k"/>가 <InlineMath math="c"/>의 protected cloud(거리가 <InlineMath math="\delta"/>보다 가까운
                        점들)에 들어가기 전에 <InlineMath math="j"/>는 이미 그곳을 떠났다. 두 agent가 같은 cloud에 동시에 있는 일은 없다.
                        이산 계획에 edge conflict가 없으므로 한 edge를 동시에 반대 방향으로 지나는 일도 없다. 두 agent가 가까워질 수 있는
                        경우는 두 가지가 남는다.
                    </p>
                    <p>
                        <strong>같은 edge를 같은 방향으로 지날 때.</strong> 앞선 agent가 첫 marker를 지날 때 뒤따르는 agent는 아직 cloud 밖에
                        있고 거리는 <InlineMath math="2\delta"/> 이상이다. 뒤따르는 agent가 그 marker에 닿으려면 적어도{" "}
                        <InlineMath math="2\delta/v_{\max}"/>가 걸리고, 그동안 앞선 agent는 적어도{" "}
                        <InlineMath math="2\delta \cdot v_{\min}/v_{\max}"/>만큼 나아간다. 두 번째 marker에서도 같은 논리가 성립한다. marker
                        사이에서는 둘 다 등속이므로 거리는 이 두 순간 중 하나에서 가장 작다.
                    </p>
                    <p>
                        <strong>한 셀 주변에서 만날 때.</strong> 한 agent가 <InlineMath math="c"/>의 cloud에 들어가거나 나오는 순간 다른
                        agent는 <InlineMath math="2\delta"/> 이상 떨어져 있다. 한 agent가 <InlineMath math="c"/> 위에 있을 때는 cloud를
                        벗어나는 데 적어도 <InlineMath math="\delta/v_{\max}"/>가 걸린다. 다가오는 agent는 그동안 적어도{" "}
                        <InlineMath math="\delta \cdot v_{\min}/v_{\max}"/>를 움직이지만 cloud에는 들어가지 못한다. 따라서 둘의 거리는 적어도{" "}
                        <InlineMath math="\delta + \delta \cdot v_{\min}/v_{\max} \ge 2\delta \cdot v_{\min}/v_{\max}"/>이다.{" "}
                        <InlineMath math="\blacksquare"/>
                    </p>
                    <p>
                        <strong>셀 위에서 기다리면 안 되는 이유.</strong> 증명에는 <InlineMath math="j"/>가 예정된 시각에 marker를 지난다는
                        조건이 필요하다. 공유 셀에 머물다가 최고 속도로 이동해도 다음 셀에는 제시간에 도착한다. 하지만{" "}
                        <InlineMath math="k"/>가 들어올 때 아직 공유 셀에 남아 있게 된다. <code>open01</code>의 (10,5), (10,4), (10,3)에서
                        속도 1/4, 1, 1인 agent가 각각 오른쪽으로 8칸 이동한다고 하자. 세 번째 agent는 시각 2에 (10,5)에 도착한다. 두 번째
                        agent는 5.25 전에 (10,6)에 도착할 수 없으므로, (10,5)에서 기다린다면 둘은 충돌한다. 바로 cloud를 벗어나 edge의
                        가운데를 천천히 지나면 거리는 1/14 이상으로 유지된다. 이 값은 여기서 실제로 움직인 속도로 계산한 하한과 같다.
                    </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<>
                    <p>
                        The sandbox below runs the planner in your browser. Draw walls, drag a numbered dot or its ring to move a
                        start or goal, or add agents, and it re-plans and replays from time 0. The planning phase is compressed into the
                        first few seconds. The schedule is then played in a fixed time window. An agent that has to wait slows down between
                        two cells.
                    </p>
                    <ul>
                        <li><code>open01_swap_timed</code>: both agents move one cell per time unit and the schedule equals the discrete
                            plan, with sum 30 and makespan 16 as in CBS. One agent takes a detour to avoid the head-on swap.</li>
                        <li><code>open01_cross_timed</code>: agent 1 is twice as fast. It passes (9,9) at 4, slows down, and reaches the
                            shared cell (10,9) at <InlineMath math="8 + \delta/1 + \delta/2 = 8.375"/>. The slower agent never waits. The sum
                            is 28.375, against 33 for the discrete plan, and the makespan is the slower agent's 16.</li>
                        <li><code>tee01_head_on_timed</code>: the discrete plan makes agent 0 wait one full step at (1,2). Here agent 1
                            passes (1,3) at t = 2 and then its marker at 2.25, so agent 0 arrives at 2.5 instead of 3. The sum is 10.5
                            instead of 11, and the smallest distance between the agents is 0.375, at <InlineMath math="t = 2"/>.</li>
                        <li><code>pocket01_swap_timed</code>: one agent takes the detour through the pocket at unit velocity, with sum 10.
                            Doubling both velocities halves every time.</li>
                        <li><code>maze01_two_timed</code>: velocities 1 and 1/4 through one gap. The slower agent determines the makespan,
                            132 = 4 × 33. The faster one arrives at the shared cell at 89.25, where the discrete plan had step 23.</li>
                        <li><code>corridor01_head_on_timed</code>: CBS finds no plan, so every metric is 0.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        아래 sandbox는 planner를 브라우저에서 직접 실행한다. 벽을 그리거나, 번호가 적힌 점이나 링을 끌어 start/goal을 옮기거나,
                        agent를 추가하면 다시 계획하고 시각 0부터 재생한다. 계획 과정은 처음 몇 초로 압축되고, 이어서 스케줄이 정해진 길이의
                        시간 안에 재생된다. 기다려야 하는 agent는 두 셀 사이에서 느려진다.
                    </p>
                    <ul>
                        <li><code>open01_swap_timed</code>: 둘 다 단위 시간당 한 칸을 가고 스케줄이 이산 계획과 같다. 합 30, makespan 16으로
                            CBS와 같은 값이다. 한 agent가 우회해 정면 교환을 피한다.</li>
                        <li><code>open01_cross_timed</code>: agent 1이 두 배 빠르다. 시각 4에 (9,9)를 지난 뒤 느려져서{" "}
                            <InlineMath math="8 + \delta/1 + \delta/2 = 8.375"/>에 공유 셀 (10,9)에 도착한다. 느린 agent는 한 번도 기다리지
                            않는다. 합은 28.375로 이산 계획의 33보다 작고, makespan은 느린 agent의 16이다.</li>
                        <li><code>tee01_head_on_timed</code>: 이산 계획에서는 agent 0이 (1,2)에서 한 스텝을 통째로 기다린다. 여기서는 agent 1이
                            t = 2에 (1,3)을 지나고 2.25에 marker를 지나므로 agent 0이 3이 아니라 2.5에 도착한다. 합은 11에서 10.5로 줄고, 두 agent의
                            거리는 <InlineMath math="t = 2"/>에 0.375로 가장 작다.</li>
                        <li><code>pocket01_swap_timed</code>: 한 agent가 단위 속도로 pocket을 거쳐 우회하고 합은 10이다. 두 속도를 모두 두 배로
                            올리면 모든 시각이 절반이 된다.</li>
                        <li><code>maze01_two_timed</code>: 속도 1과 1/4인 agent가 gap 하나를 지난다. 느린 agent가 makespan 132 = 4 × 33을
                            정한다. 빠른 agent가 공유 셀에 도착하는 시점은 이산 계획의 스텝 23에서 89.25로 늦어진다.</li>
                        <li><code>corridor01_head_on_timed</code>: CBS가 계획을 찾지 못하므로 모든 metric이 0이다.</li>
                    </ul>
                </>}
            />
            <Sandbox label={t(
                "Live MAPF-POST sandbox. Draw walls, drag endpoints or add agents and the planner re-runs and replays the schedule",
                "라이브 MAPF-POST sandbox. 벽을 그리거나 endpoint를 끌거나 agent를 추가하면 다시 계획하고 스케줄을 재생한다",
            )} presets={PRESETS} run={runLive}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The Python and C++ implementations have the same structure, and the sandbox above runs a TypeScript port of them.
                    Vertices are numbered and edges are listed in the same order everywhere. <InlineMath math="\delta"/> and the demo
                    velocities are powers of two (1/4, 1, 2), so sums and divisions are exact in double precision and the arrival
                    times agree across languages. CBS runs without recording a trace. The trace of this planner contains only the
                    schedule of each agent (<code>schedule_found</code>), and its metric counts STN relaxations.
                </p>}
                ko={<p>
                    Python과 C++ 구현은 구조가 같고, 위 sandbox는 이를 TypeScript로 옮긴 엔진을 실행한다. vertex 번호와 edge 순서는 모든
                    언어에서 같다. <InlineMath math="\delta"/>와 데모의 속도는 2의 거듭제곱(1/4, 1, 2)이라 덧셈과 나눗셈이 double에서 오차
                    없이 계산되고, 언어가 달라도 도착 시각이 일치한다. CBS는 trace를 남기지 않고 실행된다. 이 planner의 trace에는 agent별
                    스케줄(<code>schedule_found</code>)만 있고, metric은 STN relaxation 횟수를 센다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/mrmp/kinodynamic/mapf_post.py",
                                code: pyImpl,
                                href: `${REPO}/blob/main/python/mrmp/kinodynamic/mapf_post.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/mrmp/kinodynamic/mapf_post.hpp",
                                code: cppHeader,
                                href: `${REPO}/blob/main/cpp/include/mrmp/kinodynamic/mapf_post.hpp`,
                            },
                            {
                                name: "cpp/src/kinodynamic/mapf_post.cpp",
                                code: cppImpl,
                                href: `${REPO}/blob/main/cpp/src/kinodynamic/mapf_post.cpp`,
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
            <ol>
                <li>
                    W. Hönig, T. K. S. Kumar, L. Cohen, H. Ma, H. Xu, N. Ayanian & S. Koenig,{" "}
                    <a href="https://doi.org/10.1609/icaps.v26i1.13796" target="_blank" rel="noopener noreferrer">
                        <em>Multi-Agent Path Finding with Kinematic Constraints</em>
                    </a>,
                    ICAPS 26, 477–485, 2016. DOI 10.1609/icaps.v26i1.13796.
                </li>
            </ol>
        </>
    )
}

export default MapfPost
