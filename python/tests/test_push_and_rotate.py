"""Push and Rotate: the priority branch's decision procedure — solvable instances
resolve through push, swap (generalized to degree >= 3 junctions) or rotate (cycle
rotation), unsolvable ones (a head-on swap in a corridor) fail; single-move
validity of the emitted assignment sequence, and the trace shape of a search-free
planner. Where both algorithms solve the same instance, costs are compared with
Push and Swap's numbers (the suboptimality trade differs per map)."""

from __future__ import annotations

import io
import json
import random

import pytest
from conftest import REPO_ROOT, config, grid_from

from mrmp.core.capabilities import Capability
from mrmp.core.trace import TraceRecorder
from mrmp.core.types import AgentTask, Cell
from mrmp.maps.loader import load_map, load_scenario
from mrmp.maps.occupancy_grid import OccupancyGrid2D
from mrmp.search import PushAndRotate, PushAndSwap


def assert_single_moves(paths: list[list[Cell]], starts: list[Cell], goals: list[Cell]) -> None:
    """Push and Rotate emits full-horizon paths: every agent's path spans the whole
    makespan, at every step EXACTLY one agent moves (the assignment changes by one
    agent), always into a 4-adjacent cell. There is never simultaneous motion —
    this replaces the pairwise conflict checks of the simultaneous-move planners."""
    horizon = len(paths[0]) - 1
    assert all(len(p) == horizon + 1 for p in paths), "paths must span the full horizon"
    for k, path in enumerate(paths):
        assert path[0] == starts[k] and path[-1] == goals[k]
    for t in range(1, horizon + 1):
        movers = [k for k in range(len(paths)) if paths[k][t] != paths[k][t - 1]]
        assert len(movers) == 1, f"step {t} moved {len(movers)} agents at once"
        k = movers[0]
        prev, now = paths[k][t - 1], paths[k][t]
        assert abs(now[0] - prev[0]) + abs(now[1] - prev[1]) == 1, "move must be one grid step"


def _scenario(name: str) -> tuple[OccupancyGrid2D, list[AgentTask]]:
    scenario = load_scenario(REPO_ROOT / "maps" / "scenarios" / f"{name}.yaml")
    grid = load_map(scenario.map_path)
    assert isinstance(grid, OccupancyGrid2D)  # the only map type; narrow for the type checker
    tasks = [
        AgentTask(grid.world_to_cell(*spec.start), grid.world_to_cell(*spec.goal))
        for spec in scenario.agents
    ]
    return grid, tasks


def test_contract_matches_config() -> None:
    planner = PushAndRotate(config("push_and_rotate"))
    assert planner.name == config("push_and_rotate").algorithm == "push_and_rotate"
    assert planner.required_capabilities() == {Capability.DISCRETE_SPACE}


def test_single_agent_walks_its_shortest_path() -> None:
    # One agent, nobody to push: the BFS shortest path walked straight through —
    # cost equals the Manhattan distance exactly like the prioritized baseline.
    planner = PushAndRotate(config("push_and_rotate"))
    result = planner.plan(grid_from(["....."] * 5), [AgentTask((4, 0), (0, 4))])
    assert result.success
    assert_single_moves(result.paths, [(4, 0)], [(0, 4)])
    assert result.cost == pytest.approx(8.0)


def test_already_at_goal_needs_no_moves() -> None:
    # start == goal: the solve loop's walk never runs; cost 0, one-step path.
    planner = PushAndRotate(config("push_and_rotate"))
    result = planner.plan(grid_from(["..", ".."]), [AgentTask((0, 0), (0, 0))])
    assert result.success
    assert result.paths == [[(0, 0)]]
    assert result.cost == pytest.approx(0.0)


def test_duplicate_assignment_is_not_an_instance() -> None:
    # The paper's assignment is injective by definition (unique starts AND unique
    # targets). A violating input is not an instance of this problem at all — the
    # planner reports it instead of running on a contradiction.
    planner = PushAndRotate(config("push_and_rotate"))
    grid = grid_from(["..", ".."])
    result = planner.plan(grid, [AgentTask((0, 0), (1, 1)), AgentTask((0, 0), (0, 1))])
    assert not result.success
    assert result.paths == []


def test_open01_cross_push_only_at_unconstrained_cost() -> None:
    # Crossing paths with nobody in the other's way long enough to matter: agent 0
    # walks its straight path (agent 1 is pushed out of row 10 first), then agent 1
    # walks down column 9 — both at exactly their Manhattan distance (16 + 17 = 33,
    # the same numbers Push and Swap reaches: no swap or rotate fires here).
    grid, tasks = _scenario("open01_cross")
    result = PushAndRotate(config("push_and_rotate")).plan(grid, tasks)
    assert result.success
    starts = [t.start for t in tasks]
    goals = [t.goal for t in tasks]
    assert_single_moves(result.paths, starts, goals)
    per_agent = [sum(1 for t in range(1, len(p)) if p[t] != p[t - 1]) for p in result.paths]
    assert per_agent == [16, 17]
    assert result.cost == pytest.approx(33.0)


def test_open01_swap_uses_the_swap_operation() -> None:
    # Head-on swap on row 10 — the instance prioritized planning cannot solve at
    # any cost. Here agent 1 is chain-pushed off the row and the pair exchanges at
    # a junction; the generalized exchange costs LESS than Push and Swap's rigid
    # 2x2-block maneuver (18 + 18 = 36 vs 38, both above the joint optimum 30).
    grid, tasks = _scenario("open01_swap")
    result = PushAndRotate(config("push_and_rotate")).plan(grid, tasks)
    assert result.success
    starts = [t.start for t in tasks]
    goals = [t.goal for t in tasks]
    assert_single_moves(result.paths, starts, goals)
    per_agent = [sum(1 for t in range(1, len(p)) if p[t] != p[t - 1]) for p in result.paths]
    assert per_agent == [18, 18]
    assert result.cost == pytest.approx(36.0)


def test_maze01_two_solved_through_one_corridor_gap() -> None:
    # Both agents thread the single corridor gap in opposite directions (37 + 35 =
    # 72 — below Push and Swap's 74, above the joint optimum 66; completeness, not
    # speed). The subgraph decomposition merges along planks within m - 2 here.
    grid, tasks = _scenario("maze01_two")
    result = PushAndRotate(config("push_and_rotate")).plan(grid, tasks)
    assert result.success
    starts = [t.start for t in tasks]
    goals = [t.goal for t in tasks]
    assert_single_moves(result.paths, starts, goals)
    per_agent = [sum(1 for t in range(1, len(p)) if p[t] != p[t - 1]) for p in result.paths]
    assert per_agent == [37, 35]
    assert result.cost == pytest.approx(72.0)


def test_head_on_corridor_swap_fails() -> None:
    # One-wide corridor, agents swapping ends: no subgraph hosts a junction, so no
    # exchange site exists anywhere and the rotate has no cycle to ride — the
    # decision procedure reports unsolvable (not a search failure), still reporting
    # the BFS expansions counted until that result.
    planner = PushAndRotate(config("push_and_rotate"))
    grid, tasks = _scenario("corridor01_head_on")
    result = planner.plan(grid, tasks)
    assert not result.success
    assert result.paths == []
    assert result.stats.expanded_nodes == 14


def test_tee01_head_on_is_solved() -> None:
    # The SAME head-on swap on the SAME corridor with one junction cell added at
    # (1,3): Push and Swap has no 2x2 block and fails; Push and Rotate's
    # exchange fires on the degree-3 vertex and solves it at 8 + 8 = 16 moves.
    grid, tasks = _scenario("tee01_head_on")
    result = PushAndRotate(config("push_and_rotate")).plan(grid, tasks)
    assert result.success
    starts = [t.start for t in tasks]
    goals = [t.goal for t in tasks]
    assert_single_moves(result.paths, starts, goals)
    per_agent = [sum(1 for t in range(1, len(p)) if p[t] != p[t - 1]) for p in result.paths]
    assert per_agent == [8, 8]
    assert result.cost == pytest.approx(16.0)
    # ... and the incomplete branch really does give up on this exact instance.
    swap_result = PushAndSwap(config("push_and_swap")).plan(grid, tasks)
    assert not swap_result.success


def test_pocket01_swap_beats_the_rigid_block_swap() -> None:
    # The pocket map's head-on swap: 6 + 6 = 12 moves — the generalized exchange
    # beats Push and Swap's block-bound maneuver on the same instance (14).
    grid, tasks = _scenario("pocket01_swap")
    result = PushAndRotate(config("push_and_rotate")).plan(grid, tasks)
    assert result.success
    starts = [t.start for t in tasks]
    goals = [t.goal for t in tasks]
    assert_single_moves(result.paths, starts, goals)
    per_agent = [sum(1 for t in range(1, len(p)) if p[t] != p[t - 1]) for p in result.paths]
    assert per_agent == [6, 6]
    assert result.cost == pytest.approx(12.0)


def test_pocket01_rotate_rotation_beats_swap_only() -> None:
    # Three agents on the pocket map: agent 0 walks left through (1,3), and the
    # resolving agents' still-open paths q form a cycle — ROTATE moves every
    # agent one step forward instead of swapping pairs. The rotation cuts Push and
    # Swap's 47 moves (21 + 16 + 10) to 15 + 10 + 10 = 35.
    grid, tasks = _scenario("pocket01_rotate")
    result = PushAndRotate(config("push_and_rotate")).plan(grid, tasks)
    assert result.success
    starts = [t.start for t in tasks]
    goals = [t.goal for t in tasks]
    assert_single_moves(result.paths, starts, goals)
    per_agent = [sum(1 for t in range(1, len(p)) if p[t] != p[t - 1]) for p in result.paths]
    assert per_agent == [15, 10, 10]
    assert result.cost == pytest.approx(35.0)


def test_trace_events_and_metrics() -> None:
    # No search frontier exists here: the trace carries NO node_expanded events —
    # path_found (full-horizon, one event per agent) then planning_finished only.
    buf = io.StringIO()
    grid, tasks = _scenario("pocket01_swap")
    PushAndRotate(config("push_and_rotate")).plan(grid, tasks, TraceRecorder(buf))

    events = [json.loads(line) for line in buf.getvalue().splitlines()]
    kinds = {e["event"] for e in events}
    assert kinds == {"path_found", "planning_finished"}
    founds = [e for e in events if e["event"] == "path_found"]
    assert [e["agent"] for e in founds] == [0, 1]
    assert all(len(e["path"]) == 13 for e in founds)  # makespan 12 + the start step
    finished = events[-1]
    assert finished["event"] == "planning_finished" and finished["success"] is True
    assert set(finished["metrics"]) == {"expanded_nodes", "makespan", "sum_of_costs"}
    assert finished["metrics"]["makespan"] == 12.0
    assert finished["metrics"]["sum_of_costs"] == 12.0
    assert finished["metrics"]["expanded_nodes"] == 60.0


@pytest.mark.parametrize(("rows", "starts", "goals"), [
    # Rooms joined at a crossing, 6 or 8 empty vertices: swaps push finished agents aside and back.
    (["..#..", ".....", "..#.."],
     [(0, 0), (1, 3), (2, 4), (1, 2), (1, 1), (2, 0), (0, 1)],
     [(0, 1), (0, 0), (1, 3), (1, 4), (2, 4), (0, 3), (0, 4)]),
    (["..#..", ".....", "..#.."],
     [(1, 4), (2, 3), (0, 0), (2, 0), (2, 1), (1, 2), (1, 3)],
     [(1, 3), (1, 1), (0, 1), (2, 0), (1, 0), (2, 3), (2, 1)]),
    (["..#..", ".....", "..#.."],
     [(2, 0), (1, 3), (1, 0), (0, 0), (2, 1)],
     [(2, 1), (1, 0), (0, 0), (2, 4), (1, 4)]),
    # Two empty vertices on an open 3x3 block.
    (["...", "...", "..."],
     [(2, 0), (1, 1), (0, 2), (0, 0), (0, 1), (2, 1), (1, 0)],
     [(2, 1), (1, 2), (1, 1), (0, 0), (2, 2), (1, 0), (2, 0)]),
    # A plus: the center is the only junction and has no 2x2 block around it.
    (["#.#", "...", "#.#"], [(2, 1), (1, 1), (1, 2)], [(1, 2), (1, 0), (1, 1)]),
    # Clearing two neighbors of the swap vertex takes stage 3 (first case) or stage 2
    # (the second one) here. The swap must undo those moves too: an agent left behind
    # makes the walk loop forever or strands a finished agent off its goal.
    (["..#..", ".....", "..#.."],
     [(2, 4), (1, 2), (0, 0), (1, 1)], [(1, 1), (2, 3), (1, 2), (2, 4)]),
    (["..#..", ".....", "..#.."],
     [(1, 4), (2, 3), (0, 1), (1, 0)], [(0, 0), (1, 0), (0, 4), (1, 3)]),
    # Two junctions in separate subgraphs. Agent 0 parks at the right junction and leaves the
    # left one a single empty vertex, so the right subgraph has to be finished first.
    (["#.##", "....", "##.#"],
     [(1, 3), (1, 0), (1, 1), (0, 1)], [(1, 2), (0, 1), (1, 3), (1, 1)]),
    # A 2x2 ring has no junction, but rotating along it is enough here.
    (["..", ".."], [(1, 1), (0, 0)], [(1, 0), (1, 1)]),
])
def test_crowded_instances_end_at_their_goals(
    rows: list[str], starts: list[Cell], goals: list[Cell],
) -> None:
    tasks = [AgentTask(s, g) for s, g in zip(starts, goals, strict=True)]
    result = PushAndRotate(config("push_and_rotate")).plan(grid_from(rows), tasks)
    assert result.success
    assert_single_moves(result.paths, starts, goals)


def test_a_ring_keeps_the_cyclic_order() -> None:
    # A ring has no degree >= 3 vertex, so two neighbors can never trade places in the
    # cyclic order: with three agents one transposition is unreachable.
    starts, goals = [(0, 0), (0, 1), (0, 2)], [(0, 1), (0, 0), (0, 2)]
    tasks = [AgentTask(s, g) for s, g in zip(starts, goals, strict=True)]
    result = PushAndRotate(config("push_and_rotate")).plan(
        grid_from(["...", ".#.", "..."]), tasks)
    assert not result.success
    assert result.paths == []


def _solvable(rows: list[str], starts: tuple[Cell, ...], goals: tuple[Cell, ...]) -> bool:
    """Ground truth: BFS over every assignment reachable by single moves."""
    free = {(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row) if ch == "."}
    seen = {starts}
    frontier = [starts]
    for state in frontier:
        if state == goals:
            return True
        for i, (r, c) in enumerate(state):
            for cell in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                if cell in free and cell not in state:
                    after = (*state[:i], cell, *state[i + 1:])
                    if after not in seen:
                        seen.add(after)
                        frontier.append(after)
    return False


def test_random_instances_agree_with_exhaustive_search() -> None:
    # At least two empty cells, the paper's completeness condition. Every success must be
    # a valid plan and every failure must be a truly unsolvable instance.
    maps = [
        ["..#..", ".....", "..#.."],
        ["....", ".##.", "...."],
        ["...", "...", "..."],
        ["##.##", ".....", "##.##"],
        ["#.#", "...", "#.#"],
        ["..####", "......", "..####"],
    ]
    rng = random.Random(7)
    outcomes = {True: 0, False: 0}
    for _ in range(300):
        rows = rng.choice(maps)
        cells = [(r, c) for r, row in enumerate(rows) for c, ch in enumerate(row) if ch == "."]
        k = rng.randint(2, min(len(cells) - 2, 7))
        starts, goals = rng.sample(cells, k), rng.sample(cells, k)
        tasks = [AgentTask(s, g) for s, g in zip(starts, goals, strict=True)]
        result = PushAndRotate(config("push_and_rotate")).plan(grid_from(rows), tasks)
        outcomes[result.success] += 1
        if result.success:
            assert_single_moves(result.paths, starts, goals)
        elif k <= 4:  # the state space grows as |V|^k
            assert not _solvable(rows, tuple(starts), tuple(goals)), (rows, starts, goals)
    assert min(outcomes.values()) > 0
