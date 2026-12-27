import {ReactNode, useEffect, useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../CanvasFigure";
import TracePlayer from "../player/TracePlayer";
import {loadGridMap} from "../../libs/trace/load";
import {buildTimeline, MultiTimeline} from "../../libs/trace/timeline";
import {Cell, TraceEvent} from "../../libs/trace/types";
import {cellToWorld, freePoint, GridMap} from "../../libs/grid";
import {useTr} from "../../libs/i18n";
import {Localized} from "../../../types/global";

// 라이브 sandbox — 페이지의 알고리즘을 브라우저에서 직접 돌린다. 벽을 그리고,
// agent의 start/goal 핸들을 드래그하고, agent를 더하고 빼면 엔진이 즉시 다시
// 계획하고 재생이 처음부터 돈다. 녹화된 trace가 아니라 libs/algorithms의 엔진을 실행한다.

export interface ScenarioPreset {
    // 버튼 라벨 (수출 trace 시나리오 이름과 동일).
    name: string;
    // data/maps/<map>.json.
    map: string;
    // agent index 순서 그대로의 [start, goal] 셀 — 핸들도 항상 셀에 스냅되고
    // runLive 래퍼가 cellToWorld로 세계 좌표로 바꾼다(연속 알고리즘도 같은 픽셀).
    agents: Array<[Cell, Cell]>;
    // 연속 preset(dRRT 계열): 모든 agent disc의 반지름(미터). 있으면 핸들 드래그와
    // agent 추가가 디스크가 장애물과 겹치는 셀을 거부한다 (planner의 instance 판정 규칙).
    radius?: number;
    // timed preset(kinodynamic): agent index 순서별 속도 한계(칸/시간) — run에 그대로
    // 전달되고 agent 추가 시 1이 늘어난다. 칩 클릭으로 순환 변경하고, discrete 알고리즘은
    // run이 vmax를 무시한다.
    vmax?: number[];
    // window 달린 알고리즘(winPIBT, RHCR)의 window 파라미터 기본값 — 있으면 window 칩이 렌더되고
    // 클릭마다 1 → 2 → 3으로 순환한다. 없는 알고리즘은 run이 네 번째 인자를 무시한다.
    window?: number;
    // db-CBS의 discontinuity bound δ 기본값 — 있으면 δ 칩이 렌더되고 클릭마다 사다리를 순환한다.
    // floor(δ)만 계산에 쓰인다. 0.5는 floor 0(정확한 double integrator)이고 1과 1.5는 floor 1로
    // 결과가 같다. 없는 알고리즘은 run이 다섯 번째 인자를 무시한다.
    delta?: number;
}

// 칩을 클릭할 때마다 순환하는 window 값. winPIBT는 w=1이면 PIBT와 비슷하고 커질수록 prioritized
// planning에 가까워진다. pocket 시나리오는 w=2와 3 사이에서 성공과 실패가 갈린다.
const WINDOW_VALUES = [1, 2, 3]

// db-CBS의 δ 사다리 — 칩 클릭마다 순환. floor(δ)만 쓰이므로 1과 1.5의 결과는 같다.
const DELTA_VALUES = [0.5, 1, 1.5]

// timed preset의 속도 한계 사다리 — 칩 클릭마다 ×2로 순환(4를 넘으면 0.25로 돌아간다).
// 2의 거듭제곱만 쓰므로 도착 시각을 double로 계산해도 오차가 없다.
const VMAX_VALUES = [0.25, 0.5, 1, 2, 4]
const SUBSCRIPT = ["₀", "₁", "₂", "₃", "₄", "₅"]

export interface SandboxProps {
    presets: ScenarioPreset[];
    // 라이브 엔진(libs/algorithms). timed 알고리즘은
    // 세 번째 인자(agent별 속도 한계)를, window 달린 알고리즘은 네 번째 인자(window 크기)를,
    // db-CBS는 다섯 번째 인자(discontinuity bound δ)를 쓰고 나머지는 무시한다. 엔진이 던지면
    // (db-CBS의 정수 vmax 거부처럼) 크래시가 아니라 error 카드로 보인다.
    run: (map: GridMap, tasks: Array<[Cell, Cell]>, vmax: number[], win: number,
          delta: number) => TraceEvent[];
    // agent 수 상한. 라이브 실행은 동기 호출이라 coupled(joint-space) 탐색은
    // agent가 늘면 상태 수가 |V|^k로 커져 화면이 멈춘다. 그런 페이지는 2로 제한한다.
    maxAgents?: number;
    label: string;
    // window 칩이 있는 알고리즘만 쓰는 칩 설명(언어 쌍). window의 의미가 알고리즘마다 달라 페이지가 쓴다.
    windowHint?: Localized<string>;
    // δ 칩이 있는 알고리즘(db-CBS)만 쓰는 칩 설명.
    deltaHint?: Localized<string>;
}

export const SandboxScene = ({presets, run, maxAgents = 6, panel = 340, windowHint, deltaHint}: {
    presets: ScenarioPreset[];
    run: (map: GridMap, tasks: Array<[Cell, Cell]>, vmax: number[], win: number,
          delta: number) => TraceEvent[];
    maxAgents?: number;
    panel?: number;
    windowHint?: Localized<string>;
    deltaHint?: Localized<string>;
}) => {
    const t = useTr()
    const [presetName, setPresetName] = useState(presets[0].name)
    // preset은 페이지가 고정 리터럴로 넘긴다 — presetName 선택만 재로딩을 촉발한다.
    const preset = presets.find((p) => p.name === presetName) ?? presets[0]
    const [map, setMap] = useState<GridMap | null>(null)
    const [error, setError] = useState<string | null>(null)
    // 리셋은 presetName이 이미 같아도 effect를 다시 촉발해야 하므로 별도 nonce를 돈다.
    const [nonce, setNonce] = useState(0)
    const copy = (a: Array<[Cell, Cell]>): Array<[Cell, Cell]> =>
        a.map(([s, g]) => [[s[0], s[1]], [g[0], g[1]]])
    const [agents, setAgents] = useState<Array<[Cell, Cell]>>(() => copy(preset.agents))
    // agent별 속도 한계 — agents와 같은 길이로 유지된다 (추가 시 1, 제거 시 함께 감소).
    // discrete 알고리즘은 run이 vmax를 읽지 않으므로 값은 무관하다.
    const [vmax, setVmax] = useState<number[]>(() => preset.vmax ?? preset.agents.map(() => 1))
    // window 달린 알고리즘의 window — 나머지 알고리즘은 run이 네 번째 인자를 읽지 않는다.
    const [win, setWin] = useState<number>(() => preset.window ?? 1)
    // db-CBS의 δ — 나머지 알고리즘은 run이 다섯 번째 인자를 읽지 않는다.
    const [delta, setDelta] = useState<number>(() => preset.delta ?? 0.5)

    // preset 전환: 그 맵 JSON을 다시 읽고 endpoint·속도 한계·window·δ를 preset 기본값으로 되돌린다.
    useEffect(() => {
        let cancelled = false
        const p = presets.find((q) => q.name === presetName) ?? presets[0]
        setAgents(copy(p.agents))
        setVmax(p.vmax ?? p.agents.map(() => 1))
        if (p.window !== undefined) setWin(p.window)
        if (p.delta !== undefined) setDelta(p.delta)
        loadGridMap(`data/maps/${p.map}.json`).then((m) => {
            if (!cancelled) setMap(m)
        }).catch((e: unknown) => {
            if (!cancelled) setError(e instanceof Error ? e.message : String(e))
        })
        return () => {
            cancelled = true
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [presetName, nonce])

    // 라이브: map/agents/window/δ가 바뀔 때마다 엔진을 다시 돌리고 재생이 0부터 돈다. 엔진이
    // 던지는 거부(db-CBS의 비정수 vmax 같은)는 크래시가 아니라 error 카드로 보인다.
    const outcome = useMemo<{ timeline: MultiTimeline } | { message: string } | null>(() => {
        if (!map) return null
        try {
            return {timeline: buildTimeline(run(map, agents, vmax, win, delta))}
        } catch (e) {
            return {message: e instanceof Error ? e.message : String(e)}
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [map, run, agents, vmax, win, delta])

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            if (!prev) return prev
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }

    // 벽 위로는 옮길 수 없다 (캔버스의 페인팅 가드와 같은 규칙을 여기서도). 연속
    // preset은 disc가 장애물 셀과 strict overlap하는 위치도 거부 — planner의 instance
    // 판정을 드래그로 유도하지 않는다.
    const moveAgent = (agent: number, which: "start" | "goal", cell: Cell) => {
        if (!map || map.occupied[cell[0] * map.width + cell[1]]) return
        if (preset.radius !== undefined && !freePoint(map, cellToWorld(map, cell), preset.radius)) return
        setAgents((prev) => prev.map((a, k) => k !== agent ? a
            : (which === "start"
                ? [[cell[0], cell[1]] as Cell, a[1]]
                : [a[0], [cell[0], cell[1]] as Cell])))
    }

    // agent 추가: start는 행 우선로에서 endpoint로 쓰이지 않은 첫 빈 셀, goal은
    // 반대쪽 끝에서 같은 식으로 고른다(연속 preset은 disc가 들어가는 셀만). agent
    // 제거는 마지막을 뺀다 (최소 1명).
    const freeUnused = (fromEnd: boolean): Cell | null => {
        if (!map) return null
        const taken = new Set(agents.flat().map(([r, c]) => `${r},${c}`))
        const n = map.occupied.length
        for (let i = 0; i < n; i++) {
            const idx = fromEnd ? n - 1 - i : i
            if (map.occupied[idx]) continue
            const cell: Cell = [Math.floor(idx / map.width), idx % map.width]
            if (preset.radius !== undefined && !freePoint(map, cellToWorld(map, cell), preset.radius)) continue
            if (!taken.has(`${cell[0]},${cell[1]}`)) return cell
        }
        return null
    }
    const addAgent = () => {
        if (agents.length >= maxAgents) return
        const start = freeUnused(false)
        const goal = freeUnused(true)
        if (!start || !goal) return
        setAgents((prev) => [...prev, [start, goal]])
        setVmax((prev) => [...prev, 1])
    }
    const removeAgent = () => {
        setAgents((prev) => prev.length > 1 ? prev.slice(0, -1) : prev)
        setVmax((prev) => prev.length > 1 ? prev.slice(0, -1) : prev)
    }

    // 속도 칩 클릭 — 사다리를 한 칸 순환 (×2, 4 → 0.25로 wrap). 사다리 밖의 값은 1로 스냅.
    const cycleVmax = (agent: number) => setVmax((prev) => prev.map((v, k) => {
        if (k !== agent) return v
        const i = VMAX_VALUES.indexOf(v)
        return i < 0 ? 1 : VMAX_VALUES[(i + 1) % VMAX_VALUES.length]
    }))
    // window 칩 클릭 — 사다리 [1, 2, 3]를 한 칸 순환.
    const cycleWin = () => setWin((prev) => {
        const i = WINDOW_VALUES.indexOf(prev)
        return i < 0 ? 1 : WINDOW_VALUES[(i + 1) % WINDOW_VALUES.length]
    })
    // δ 칩 클릭 — 사다리 [0.5, 1, 1.5]를 한 칸 순환.
    const cycleDelta = () => setDelta((prev) => {
        const i = DELTA_VALUES.indexOf(prev)
        return i < 0 ? 0.5 : DELTA_VALUES[(i + 1) % DELTA_VALUES.length]
    })

    const controls: ReactNode = (
        <div className="flex flex-col items-center gap-1.5 text-xs text-muted">
            <div className="flex items-center justify-center gap-1.5 flex-wrap">
                {presets.map((p) => (
                    <button key={p.name} type="button" onClick={() => setPresetName(p.name)}
                            className="px-2 py-0.5 rounded border font-mono"
                            style={p.name === presetName
                                ? {borderColor: "var(--accent)", color: "var(--accent)", fontWeight: 600}
                                : undefined}>
                        {p.name}
                    </button>
                ))}
                <span className="mx-1" aria-hidden="true">·</span>
                <button type="button" onClick={removeAgent} disabled={agents.length <= 1}
                        aria-label={t("remove an agent", "agent 하나 제거")}
                        className="px-2 py-0.5 rounded border border-border hover:bg-surface disabled:opacity-40">
                    −
                </button>
                <button type="button" onClick={addAgent} disabled={agents.length >= maxAgents}
                        aria-label={t("add an agent", "agent 하나 추가")}
                        className="px-2 py-0.5 rounded border border-border hover:bg-surface disabled:opacity-40">
                    +
                </button>
            </div>
            {preset.window !== undefined && (
                <div className="flex items-center justify-center gap-1.5 flex-wrap">
                    <button type="button" onClick={cycleWin}
                            aria-label={t("cycle the time window (1 → 2 → 3)",
                                          "time window 순환 변경 (1 → 2 → 3)")}
                            className="px-1.5 py-0.5 rounded border border-border font-mono tabular-nums hover:bg-surface">
                        {`w=${win}`}
                    </button>
                </div>
            )}
            {preset.vmax !== undefined && (
                <div className="flex items-center justify-center gap-1.5 flex-wrap">
                    {vmax.map((v, i) => (
                        <button key={i} type="button" onClick={() => cycleVmax(i)}
                                aria-label={t(`cycle agent ${i}'s velocity limit (×2 per click)`,
                                              `agent ${i}의 속도 한계를 순환 변경 (클릭마다 ×2)`)}
                                className="px-1.5 py-0.5 rounded border border-border font-mono tabular-nums hover:bg-surface">
                            {`v${SUBSCRIPT[i]}=${v}`}
                        </button>
                    ))}
                </div>
            )}
            <div className="text-xs text-muted text-center">
                {t("Drag over cells to draw walls. Drag a numbered dot or ring to move an agent's start or goal. " +
                    "Playback shows the search first and then the execution. Use the slider to jump to any point and the ⏮/⏭ buttons to move one step at a time.",
                    "셀을 드래그하면 벽이 그려진다. 번호가 적힌 점이나 링을 끌면 agent의 start나 goal이 옮겨진다. " +
                    "재생은 탐색 과정을 먼저 보여주고 이어서 실행을 보여준다. 슬라이더로 원하는 시점으로 가고, ⏮/⏭ 버튼으로 한 단계씩 움직인다.")}
            </div>
            {preset.vmax !== undefined && (
                <div className="text-xs text-muted text-center">
                    {t("Each click on a velocity chip doubles that agent's limit. After 4 it returns to 0.25.",
                        "속도 칩을 누를 때마다 그 agent의 속도 한계가 두 배가 된다. 4 다음에는 0.25로 돌아간다.")}
                </div>
            )}
            {preset.window !== undefined && windowHint && (
                <div className="text-xs text-muted text-center">{t(windowHint.en, windowHint.ko)}</div>
            )}
            {preset.delta !== undefined && (
                <div className="flex items-center justify-center gap-1.5 flex-wrap">
                    <button type="button" onClick={cycleDelta}
                            aria-label={t("cycle the discontinuity bound (0.5 → 1 → 1.5)",
                                          "discontinuity bound를 순환 변경 (0.5 → 1 → 1.5)")}
                            className="px-1.5 py-0.5 rounded border border-border font-mono tabular-nums hover:bg-surface">
                        {`δ=${delta}`}
                    </button>
                </div>
            )}
            {preset.delta !== undefined && deltaHint && (
                <div className="text-xs text-muted text-center">{t(deltaHint.en, deltaHint.ko)}</div>
            )}
        </div>
    )

    if (error || !map || !outcome) {
        return <div className="flex flex-col items-center gap-2">
            <div className="grid place-items-center text-sm text-muted border border-border rounded-lg"
                 style={{width: panel, height: panel}}>
                {error ? `${t("Failed to load the map", "맵을 불러오지 못했다")}: ${error}` : t("Loading…", "불러오는 중…")}
            </div>
            {controls}
        </div>
    }
    if ("message" in outcome) {
        // 엔진이 입력을 거부했다 (예: db-CBS의 비정수 vmax).
        return <div className="flex flex-col items-center gap-2">
            <div className="grid place-items-center text-sm text-muted border border-border rounded-lg"
                 style={{width: panel, height: panel}}>
                {`${t("The planner rejected this input", "planner가 입력을 거부했다")}: ${outcome.message}`}
            </div>
            {controls}
        </div>
    }
    const timeline = outcome.timeline
    return <TracePlayer map={map} timeline={timeline} panel={panel}
                        agents={agents.map(([start, goal]) => ({start, goal}))}
                        onPaintCell={paintCell} onMoveAgent={moveAgent}
                        onReset={() => { setPresetName(preset.name); setNonce((n) => n + 1) }}
                        footer={controls}/>
}

const Sandbox = ({presets, run, maxAgents, label, windowHint, deltaHint}: SandboxProps) => {
    const size = modalCanvasSize(1)
    return <CanvasFigure
        label={label}
        tight
        bodyClassName="w-fit"
        className="w-full"
        modal={<SandboxScene presets={presets} run={run} maxAgents={maxAgents} windowHint={windowHint}
                             deltaHint={deltaHint} panel={Math.min(size.width, 640)}/>}
    >
        <SandboxScene presets={presets} run={run} maxAgents={maxAgents} windowHint={windowHint}
                      deltaHint={deltaHint}/>
    </CanvasFigure>
}

export default Sandbox
