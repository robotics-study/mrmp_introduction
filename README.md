<div align="center">

# 🤖 MRMP · Multi-Agent Motion Planning study

### 🌐 [robotics-study.github.io/mrmp_introduction](https://robotics-study.github.io/mrmp_introduction/)

문서 사이트에서 알고리즘별 유도와 증명, 라이브 sandbox를 볼 수 있다. (한국어/English)

**Multi-agent motion planning 알고리즘을 C++과 Python으로 각각 구현한 스터디. search 기반(MAPF), sampling 기반, decentralized, kinodynamic 네 분야를 다룬다.**

두 언어가 같은 설계를 따르고 같은 trace 포맷으로 탐색 과정을 기록한다.<br>
브라우저 sandbox에서 직접 돌려볼 수 있고, (scenario × algorithm) 매트릭스로 벤치마크한다.<br>
단일 로봇 navigation은 자매 저장소 [navigation_basic](https://github.com/robotics-study/navigation_basic)에서 다룬다.

*Multi-agent motion planning in C++20 and Python: search-based (MAPF), sampling-based,
decentralized, and kinodynamic planners, with step-by-step visualization, in-browser sandboxes,
and a benchmark matrix. Single-robot navigation lives in the sibling repo navigation_basic.*

![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)
![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB.svg)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A53.20-064F8C.svg)
![Tests](https://img.shields.io/badge/tests-200%20py%20%2B%20193%20cpp-brightgreen.svg)

| CBS (2015) | MA-RRT* (2013) | PIBT (2022) | db-CBS (2024) |
|:---:|:---:|:---:|:---:|
| ![CBS](.github/assets/cbs-open01_swap.gif) | ![MA-RRT*](.github/assets/ma_rrt_star-maze01_two.gif) | ![PIBT](.github/assets/pibt-open01_cross.gif) | ![db-CBS](.github/assets/db_cbs-corridor01_head_on_timed.gif) |

*섹션별 대표 알고리즘(search · sampling · decentralized · kinodynamic). 색은 agent를 구분하고,
빨간 ✕는 선택된 충돌, 점선은 그 충돌에서 나온 제약이다.*

</div>

---

## ✨ 특징

- **📐 공통 추상화**: 모든 planner는 `MultiAgentPlanner`를 상속하고, 구체적인 맵 대신 capability 인터페이스에 의존한다. 격자 알고리즘은 `DiscreteSpace`(4-connected 이동 + wait, Manhattan heuristic)를, dRRT와 dRRT*는 `ContinuousSpace`를 쓴다. 새 맵 타입을 추가해도 알고리즘 코드는 바뀌지 않는다.
- **🪞 언어 미러링**: C++과 Python이 설계, 파라미터, trace 이벤트를 공유하고 코드는 각 언어의 관용을 따른다. 스키마(`spec/`), 파라미터(`configs/`), 맵(`maps/`)은 양쪽이 같은 파일을 읽는다.
- **🎬 Trace 기반 시각화**: 알고리즘은 탐색 과정을 JSON Lines 이벤트로 남기고, `tools/viz/replay.py`가 두 언어의 trace를 모두 재생한다. GIF와 PNG 스냅샷으로 저장할 수 있다.
- **📊 벤치마크 매트릭스**: `tools/bench/run_matrix.py`가 (scenario × algorithm) 전 조합을 실행해 성공 여부, sum_of_costs, makespan, expanded_nodes를 리포트로 정리한다.
- **🌐 브라우저 sandbox**: 벽을 그리거나 start/goal을 옮기면 TypeScript로 옮긴 엔진이 바로 다시 계획한다. Python trace와 결과가 같은지 parity 스크립트로 검증한다.

## 📚 문서 사이트

**[📖 robotics-study.github.io/mrmp_introduction](https://robotics-study.github.io/mrmp_introduction/)** (우상단 토글로 한국어/English 전환)

페이지마다 개념 유도, 성질(completeness·최적성·복잡도) 증명, pseudocode 해설, sandbox 데모,
C++/Python 소스, 원 논문 링크가 있다.

|  |  |  |
|---|---|---|
| [Prioritized A*](https://robotics-study.github.io/mrmp_introduction/algo/prioritized_astar) — Erdmann & Lozano-Pérez 1987 | [Push and Swap](https://robotics-study.github.io/mrmp_introduction/algo/push_and_swap) — Luna & Bekris 2011 | [Push and Rotate](https://robotics-study.github.io/mrmp_introduction/algo/push_and_rotate) — de Wilde et al. 2014 |
| [Joint-Space A*](https://robotics-study.github.io/mrmp_introduction/algo/joint_astar) — 관행적 baseline | [CBS](https://robotics-study.github.io/mrmp_introduction/algo/cbs) — Sharon et al. 2015 | [RHCR](https://robotics-study.github.io/mrmp_introduction/algo/rhcr) — Li et al. 2021 |
| [MA-RRT*](https://robotics-study.github.io/mrmp_introduction/algo/ma_rrt_star) — Čáp et al. 2013 | [sRRT](https://robotics-study.github.io/mrmp_introduction/algo/subdimensional_rrt) — Wagner et al. 2012 | [dRRT](https://robotics-study.github.io/mrmp_introduction/algo/drrt) — Solovey et al. 2016 |
| [dRRT*](https://robotics-study.github.io/mrmp_introduction/algo/drrt_star) — Shome et al. 2020 | [PIBT](https://robotics-study.github.io/mrmp_introduction/algo/pibt) — Okumura et al. 2022 | [winPIBT](https://robotics-study.github.io/mrmp_introduction/algo/winpibt) — Okumura et al. 2020 |
| [MAPF-POST](https://robotics-study.github.io/mrmp_introduction/algo/mapf_post) — Hönig et al. 2016 | [db-CBS](https://robotics-study.github.io/mrmp_introduction/algo/db_cbs) — Moldagalieva et al. 2024 | |

> 사이트 소스는 `document/` (React + Vite SPA). `main` 에 push 되면 GitHub Actions 가
> 빌드해 GitHub Pages 로 배포한다 (`.github/workflows/deploy.yml`).
>
> ```bash
> cd document && yarn install && yarn dev    # 로컬 개발 서버
> yarn build                                 # 배포 번들 (prerender + sitemap 포함)
> node scripts/check-engine-parity.mjs       # 브라우저 데모 엔진 ↔ python trace parity 검증
> ```

## 🗺️ 구현 현황 (parity)

| 섹션 | 알고리즘 | C++ | Python | 원 논문 |
|---|---|:---:|:---:|---|
| search | Prioritized A* | ✅ | ✅ | Erdmann & Lozano-Pérez (1987) |
| search | Push and Swap | ✅ | ✅ | Luna & Bekris (IJCAI 2011) |
| search | Push and Rotate | ✅ | ✅ | de Wilde, ter Mors & Witteveen (JAIR 2014) |
| search | Joint-space A* | ✅ | ✅ | joint-state search (관행적 baseline) |
| search | CBS | ✅ | ✅ | Sharon, Stern, Felner & Sturtevant (2015) |
| search | RHCR | ✅ | ✅ | Li, Tinka, Kiesel, Durham, Kumar & Koenig (AAAI-21, arXiv:2005.07371) |
| sampling | MA-RRT* | ✅ | ✅ | Čáp, Novák, Vokřínek & Pěchouček (2013) |
| sampling | sRRT | ✅ | ✅ | Wagner, Kang & Choset (2012) |
| sampling | dRRT | ✅ | ✅ | Solovey, Salzman & Halperin (2016) |
| sampling | dRRT* | ✅ | ✅ | Shome, Solovey, Dobson, Halperin & Bekris (Autonomous Robots 2020) |
| decentralized | PIBT | ✅ | ✅ | Okumura, Machida, Défago & Tamura (Artificial Intelligence 310, 2022; IJCAI 2019) |
| decentralized | winPIBT | ✅ | ✅ | Okumura, Tamura & Défago (IJCAI-20 MAPF workshop, arXiv:1905.10149) |
| kinodynamic | MAPF-POST | ✅ | ✅ | Hönig, Kumar, Cohen, Ma, Xu, Ayanian & Koenig (ICAPS 2016) |
| kinodynamic | db-CBS | ✅ | ✅ | Moldagalieva, Ortiz-Haro, Toussaint & Hönig (ICRA 2024, arXiv:2309.16445) |

섹션별 특징은 다음과 같다.

**search**: 격자 위에서 space-time 경로를 탐색한다.

- Push and Swap은 먼저 도착한 agent를 push/swap 동작으로 비켜 세운다. 이 구현은 빈 2×2 block에서만 swap하므로 폭 1 통로에서는 실패할 수 있다.
- Push and Rotate는 그래프를 biconnected subgraph와 plank로 나누고 rotate 동작을 더했다. 빈 vertex가 둘 이상이면 complete하다. 해가 있으면 찾고, 없으면 없다고 보고한다.
- RHCR은 충돌을 time horizon w 안에서만 해소하는 CBS를 h 스텝마다 다시 실행한다. w가 무한하면 CBS와 같다.

**sampling**: MA-RRT*와 sRRT는 격자(`DiscreteSpace`) 위에서, dRRT와 dRRT*는 연속 공간(`ContinuousSpace`) 위에서 구현했다. 연속 공간에서는 같은 격자 맵을 쓰되 robot을 반지름이 있는 disc로 다룬다. dRRT*는 dRRT의 개별 roadmap을 PRM* connection radius로 만들고, rewiring과 branch-and-bound를 더해 asymptotic optimality를 얻는다.

**decentralized**: PIBT는 전체 경로를 미리 계획하지 않고, 매 스텝 priority inheritance로 다음 칸을 정한다. 폭 1 통로에서는 deadlock에 빠질 수 있다. winPIBT는 여기에 time window w를 더했다. w=1이면 PIBT와 비슷하고, window가 커질수록 prioritized planning에 가까워진다.

**kinodynamic**: MAPF-POST는 CBS가 찾은 이산 계획을 Temporal Plan Graph로 바꾸고, 속도 한계를 지키는 가장 빠른 실행 스케줄을 구한다. db-CBS는 low-level 탐색을 (cell, velocity) 상태 위의 A*로 바꿔 가속도 제약을 직접 다루며, discontinuity bound δ를 줄여 가며 반복한다.

VO/RVO/ORCA 같은 로컬 회피는 navigation_basic의 local_planning에서 다룬다.

## 🚀 빠른 시작

```bash
# Python (>= 3.11): mrmp 패키지 + viz/dev extras
python3 -m venv .venv && .venv/bin/pip install -e "python[dev,viz]"
PYTHONPATH=$PWD/python .venv/bin/python -m pytest python/tests -q   # 218 passed

# C++ (C++20, CMake >= 3.20, GoogleTest 는 FetchContent 자동)
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build     # 196 tests
```

### 데모 실행 (두 언어의 CLI 인자가 같다)

```bash
# Python
python python/demos/demo_prioritized_astar.py \
  --map maps/grid/maze01.yaml --scenario maps/scenarios/maze01_two.yaml \
  --params configs/search/prioritized_astar.yaml --trace out/trace.jsonl

# C++ (동일 인자)
./cpp/build/demos/demo_prioritized_astar \
  --map maps/grid/maze01.yaml --scenario maps/scenarios/maze01_two.yaml \
  --params configs/search/prioritized_astar.yaml --trace out/trace.cpp.jsonl
```

stdout 에 한 줄 JSON metric(`sum_of_costs`·`makespan`·`expanded_nodes`), `--trace` 경로에 step-by-step JSONL trace 가 남는다.

### 시각화 (C++/Python trace 공용)

```bash
python tools/viz/replay.py out/trace.jsonl                    # interactive 재생
python tools/viz/replay.py out/trace.jsonl --gif out/x.gif --snapshots out/snaps/
```

### 벤치마크

```bash
python tools/bench/run_matrix.py --out out/report.md
```

## 📁 저장소 구조

```
├── spec/          # 언어 공용 계약 — trace/param 스키마, 맵 포맷 (single source of truth)
├── maps/          # 벤치마크 grid 맵 (pgm/yaml) + agents(start/goal) 시나리오
├── configs/       # 알고리즘별 파라미터 yaml — C++/Python 이 같은 파일을 읽는다
├── cpp/           # C++20 구현 (include + src + demos + GoogleTest)
├── python/        # Python 구현 (mrmp 패키지 + demos + pytest)
├── tools/         # viz(trace 재생기) · bench(매트릭스 러너) · web_export(사이트 맵 + parity trace 수출)
└── document/      # 문서 사이트 (React + Vite SPA → GitHub Pages)
```

아키텍처 원칙(의존 방향, capability 모델, trace 계약)은 [CLAUDE.md](CLAUDE.md) 참고.

## 🧭 새 알고리즘 추가

1. `configs/<section>/<algo>.yaml` 파라미터 선언 → 2. 두 언어 구현 (`required_capabilities()` 포함)
→ 3. trace 이벤트 방출 → 4. 두 언어 demo → 5. 단위 테스트 (최적성/충돌 없음/no-path/param 검증)
→ 6. bench 매트릭스 통과 → 7. `replay.py --gif/--snapshots` 렌더 확인 → 8. parity 표 + 문서 사이트 페이지 갱신.

상세 체크리스트는 [CLAUDE.md](CLAUDE.md) 참고.
