import {ComponentType, lazy} from "react";
import {AlgoSection, Localized} from "../../../types/global";

// 대분류 소개 페이지 레지스트리. 알고리즘 각론 전에 "이 섹션이 무엇인가"류의 개념
// 설명을 담는다. sections의 en/ko 문자열은 렌더된 본문 h2 헤딩과 정확히 일치해야
// TOC/검색 앵커(slug)가 맞는다. 집필된 페이지는 멀티라인 리터럴로 쓴다 (스크립트
// 파싱 규약).
export interface ISectionIntro {
    key: AlgoSection;
    contents: ComponentType;
    sections: Localized[];
}

const data: ISectionIntro[] = [
    {
        key: "search",
        contents: lazy(() => import("./SearchPlanning")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Why It Is Hard", ko: "왜 어려운가"},
            {en: "Decoupled Methods, Coupled Methods, and CBS", ko: "Decoupled 방법, coupled 방법, CBS"},
            {en: "Comparison on Small Instances", ko: "작은 instance에서의 비교"},
            {en: "Reading Order", ko: "읽는 순서"},
            {en: "References", ko: "References"},
        ],
    },
    {
        key: "sampling",
        contents: lazy(() => import("./SamplingPlanning")),
        sections: [
            {en: "The Problem", ko: "문제 정의"},
            {en: "Why Sample", ko: "왜 sampling인가"},
            {en: "Degree of Coupling", ko: "Coupling 정도"},
            {en: "Comparison of the Four Planners", ko: "네 planner 비교"},
            {en: "Reading Order", ko: "읽는 순서"},
            {en: "References", ko: "References"},
        ],
    },
    // 세 번째 섹션 — 계획(plan)이라는 매개체 자체를 버린다. search 섹션의 우선순위
    // 계보의 우선순위를 실행 중 스텝마다 다시 적용한다 (PIBT).
    {
        key: "decentralized",
        contents: lazy(() => import("./DecentralizedPlanning")),
        sections: [
            {en: "The Problem at Each Timestep", ko: "스텝 단위의 문제 정의"},
            {en: "Why Not Plan Complete Paths", ko: "전체 경로를 미리 계획하지 않는 이유"},
            {en: "Priorities and Distances Instead of Paths", ko: "경로 대신 쓰는 우선순위와 거리"},
            {en: "Algorithms in This Section", ko: "이 섹션의 알고리즘"},
            {en: "References", ko: "References"},
        ],
    },
    // 네 번째 섹션 — 속도 한계를 다룬다. MAPF-POST는 CBS의 계획을 TPG → STN으로 바꿔 가장
    // 이른 실행 스케줄을 구하고, db-CBS는 속도를 탐색 상태에 넣는다.
    {
        key: "kinodynamic",
        contents: lazy(() => import("./KinodynamicPlanning")),
        sections: [
            {en: "The Problem in Continuous Time", ko: "연속 시간에서의 문제 정의"},
            {en: "Why Post-Process", ko: "왜 후처리인가"},
            {en: "Input from the Search-Based Planner", ko: "Search 기반 planner에서 받는 입력"},
            {en: "The Two Algorithms", ko: "두 알고리즘"},
            {en: "References", ko: "References"},
        ],
    },
]

export default data
