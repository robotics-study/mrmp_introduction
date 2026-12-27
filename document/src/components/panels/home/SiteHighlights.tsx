import {useTr} from "../../../libs/i18n";

// 홈에서 "이 사이트가 무엇인가"를 사실만으로 세우는 카드 줄.
const SiteHighlights = () => {
    const t = useTr()

    const cards: Array<{kicker: string; title: string; desc: string}> = [
        {
            kicker: t("MAPF", "MAPF"),
            title: t("Paths without collisions", "서로 부딪히지 않는 경로"),
            desc: t(
                "Each agent needs a path in space and time. In MAPF, no two agents may occupy the same " +
                "cell at the same step or swap cells across an edge. The notes start with prioritized planning " +
                "and move on to joint-space search and CBS.",
                "agent마다 space-time 경로를 구한다. MAPF에서는 두 agent가 같은 스텝에 같은 셀을 " +
                "차지하거나 서로 자리를 맞바꿀 수 없다. prioritized planning부터 joint-space 탐색, CBS로 이어진다.",
            ),
        },
        {
            kicker: t("proofs", "증명"),
            title: t("Properties with proofs", "성질과 증명"),
            desc: t(
                "Optimality, completeness, and complexity claims come with step-by-step proofs, " +
                "including why prioritized planning is incomplete.",
                "최적성, completeness, 복잡도를 단계별로 증명한다. prioritized planning이 왜 incomplete한지도 다룬다.",
            ),
        },
        {
            kicker: t("live demos", "라이브 데모"),
            title: t("Run it in the browser", "브라우저에서 바로 실행"),
            desc: t(
                "Draw walls, drag a start or goal, or add agents, and the planner runs again. The replay " +
                "shows the search, the conflicts and constraints, and then the agents moving along their paths.",
                "벽을 그리거나 start/goal을 옮기거나 agent를 추가하면 바로 다시 계획한다. 탐색 과정, " +
                "충돌과 제약, agent들이 경로를 따라 움직이는 모습을 차례로 재생한다.",
            ),
        },
        {
            kicker: t("full source", "전체 소스"),
            title: t("C++ and Python source", "C++·Python 구현"),
            desc: t(
                "Each page ends with the full C++ and Python source. The browser engine is a TypeScript " +
                "port, checked against the Python traces.",
                "각 페이지 끝에 C++과 Python 구현 전체를 싣는다. 브라우저 엔진은 TypeScript로 옮긴 것이고, " +
                "결과가 Python trace와 같은지 스크립트로 검증한다.",
            ),
        },
    ]

    return (
        <div className="grid gap-4 sm:grid-cols-2 mb-12">
            {cards.map((c) => (
                <div key={c.title}
                     className="flex flex-col gap-2 rounded-[var(--radius)] border border-border bg-surface p-5 shadow-card">
                    <span className="text-xs font-bold uppercase tracking-wider"
                          style={{color: "var(--accent)"}}>{c.kicker}</span>
                    <span className="font-semibold" style={{fontSize: "1.02rem"}}>{c.title}</span>
                    <p className="m-0 text-sm text-muted leading-relaxed">{c.desc}</p>
                </div>
            ))}
        </div>
    )
}

export default SiteHighlights
