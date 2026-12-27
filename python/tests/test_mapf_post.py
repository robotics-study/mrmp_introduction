"""MAPF-POST: what a plan is worth once it has a clock.

Nothing here re-tests CBS — the discrete plan underneath is the search branch's, already
tested by test_cbs.py. What these tests check is the CONVERSION: one event per retained
location (waits dropped), one Type-2 precedence per shared location running from the
earlier visitor's safety marker to the later one's, and a max-relaxation pass over the
resulting STN whose fixed point is the earliest schedule.

The expected numbers follow from the algorithm: at unit velocity a plan whose agents never bind
keeps its discrete costs (this branch's baseline), a faster agent is held at a
crossing until the slower one's marker clears, a slow agent stretches everything behind
it, and one scenario shows the opposite — compression, where a whole step of discrete
waiting turned out to be unnecessary. The failure case is inherited: no plan to
post-process is reported as a failure with zeroed metrics, never as an empty schedule.

Safety is checked on the executed motion rather than trusted (the paper's Theorem 2):
for every cell two routes share, the visitors' protected clouds are disjoint in time, and
the distance between two robots never falls under 2*delta*v_min/v_max, with v_min and
v_max the slowest and fastest speeds actually driven.
"""

from __future__ import annotations

import io
import itertools
import json
from dataclasses import replace
from pathlib import Path

import pytest
from conftest import REPO_ROOT, config, grid_from, write_config

from mrmp.core.capabilities import Capability
from mrmp.core.params import ParamSet
from mrmp.core.trace import TraceRecorder
from mrmp.core.types import AgentTask, Cell, TimedPlanResult, timed_position
from mrmp.kinodynamic import MapfPost
from mrmp.maps.loader import load_map, load_scenario
from mrmp.maps.occupancy_grid import OccupancyGrid2D


def _scenario(name: str) -> tuple[OccupancyGrid2D, list[AgentTask]]:
    """Scenario cells AND each agent's velocity limit — this branch is the only one that
    reads vmax, so its helper cannot reuse the discrete planners'."""
    scenario = load_scenario(REPO_ROOT / "maps" / "scenarios" / f"{name}.yaml")
    grid = load_map(scenario.map_path)
    assert isinstance(grid, OccupancyGrid2D)  # the only map type; narrow for the type checker
    tasks = [
        AgentTask(
            start=grid.world_to_cell(*spec.start),
            goal=grid.world_to_cell(*spec.goal),
            vmax=spec.vmax,
        )
        for spec in scenario.agents
    ]
    return grid, tasks


def _at(result: TimedPlanResult, agent: int, cell: Cell) -> float:
    """The scheduled arrival time at one retained location."""
    return result.times[agent][result.routes[agent].index(cell)]


def _cloud(times: list[float], v: float, delta: float, index: int) -> tuple[float, float]:
    """The open time interval during which that agent lies strictly INSIDE the radius-
    delta cloud of one retained location: from the entry marker before it to the exit
    marker after it (a final cell never leaves, so its interval is unbounded)."""
    leave = times[index] + delta / v if index + 1 < len(times) else float("inf")
    return (times[index] - delta / v, leave)


def cloud_gap(result: TimedPlanResult, vmax: list[float], delta: float) -> float:
    """Tightest gap between the two visitors' cloud intervals over every shared cell.
    Negative would mean overlap; exactly 0 means the precedence binds (open intervals may
    touch)."""
    worst = float("inf")
    for i in range(len(result.routes)):
        for j in range(i + 1, len(result.routes)):
            index_i = {cell: k for k, cell in enumerate(result.routes[i])}
            for k, cell in enumerate(result.routes[j]):
                if cell not in index_i:
                    continue
                left = _cloud(result.times[i], vmax[i], delta, index_i[cell])
                right = _cloud(result.times[j], vmax[j], delta, k)
                first, second = (left, right) if left[0] <= right[0] else (right, left)
                worst = min(worst, second[0] - first[1])
    return worst


def min_graph_distance(
    result: TimedPlanResult, vmax: list[float], delta: float
) -> tuple[float, float]:
    """Exact minimum distance |drow| + |dcol| over the whole execution and when it happens.

    Positions are piecewise linear in time with breakpoints only at arrivals and markers.
    Between two breakpoints the distance is a sum of absolute values of linear functions,
    so its minimum lies at an end or where one of the two coordinates changes sign."""
    points: set[float] = {0.0}
    for k, times in enumerate(result.times):
        margin = delta / vmax[k]
        points.update(times)
        points.update(t + margin for t in times[:-1])
        points.update(t - margin for t in times[1:])
    taus = sorted(points)

    def offset(i: int, j: int, tau: float) -> tuple[float, float]:
        a = timed_position(result.routes[i], result.times[i], vmax[i], delta, tau)
        b = timed_position(result.routes[j], result.times[j], vmax[j], delta, tau)
        return (a[0] - b[0], a[1] - b[1])

    best, at = float("inf"), 0.0
    for i, j in itertools.combinations(range(len(vmax)), 2):
        for lo, hi in zip(taus, taus[1:], strict=False):
            at_lo, at_hi = offset(i, j, lo), offset(i, j, hi)
            candidates = [lo, hi]
            for u, w in zip(at_lo, at_hi, strict=True):
                if u * w < 0:
                    candidates.append(lo + (hi - lo) * u / (u - w))
            for tau in candidates:
                d_row, d_col = offset(i, j, tau)
                if abs(d_row) + abs(d_col) < best:
                    best, at = abs(d_row) + abs(d_col), tau
    return best, at


def speed_ratio(result: TimedPlanResult, vmax: list[float], delta: float) -> float:
    """Slowest over fastest speed on any piece of any edge. Theorem 2's v_min and v_max are
    the speeds actually driven; a wait slows the middle of an edge below the limit."""
    speeds = list(vmax)
    for times, v in zip(result.times, vmax, strict=True):
        for a, b in zip(times, times[1:], strict=False):
            speeds.append((1.0 - 2.0 * delta) / (b - a - 2.0 * delta / v))
    return min(speeds) / max(speeds)


def _config(tmp_path: Path, delta: float) -> ParamSet:
    """The declared config with `delta` replaced (the inherited CBS budget stays)."""
    return ParamSet.from_yaml(
        write_config(
            tmp_path / "mapf_post.yaml",
            "mapf_post",
            [
                {"name": "delta", "type": "float", "default": delta, "min": 0.0, "max": 0.5,
                 "description": "test delta"},
                {"name": "max_ct_expansions", "type": "int", "default": 256, "min": 1,
                 "description": "test budget"},
            ],
            section="kinodynamic",
        )
    )


def test_contract_matches_config() -> None:
    planner = MapfPost(config("mapf_post"))
    assert planner.name == config("mapf_post").algorithm == "mapf_post"
    # The input stays discrete: cells plus a per-agent velocity limit.
    assert planner.required_capabilities() == {Capability.DISCRETE_SPACE}
    assert config("mapf_post").get_float("delta") == 0.25
    assert config("mapf_post").get_int("max_ct_expansions") == 256


@pytest.mark.parametrize("delta", [0.0, 0.5])
def test_delta_at_either_end_of_the_range_is_refused(tmp_path: Path, delta: float) -> None:
    # Config ranges are inclusive, but 0 puts every marker on its cell and 0.5 puts both
    # markers of an edge on its midpoint. Neither leaves a positive distance bound.
    planner = MapfPost(_config(tmp_path, delta))
    grid, tasks = _scenario("pocket01_swap_timed")
    with pytest.raises(ValueError):
        planner.plan(grid, tasks)


def test_single_agent_scales_time_by_its_own_velocity() -> None:
    # One agent, no Type-2 edge possible: the STN is a single chain, so every arrival is
    # exactly the previous one plus l/v. Velocity alone sets the clock — 4 cells at v = 2
    # arrive 0.5 apart, and the cost is TIME (2.0), not steps (4).
    planner = MapfPost(config("mapf_post"))
    grid = grid_from(["....."] * 3)
    result = planner.plan(grid, [AgentTask((1, 0), (1, 4), vmax=2.0)])
    assert result.success
    assert result.routes == [[(1, 0), (1, 1), (1, 2), (1, 3), (1, 4)]]
    assert result.times == [[0.0, 0.5, 1.0, 1.5, 2.0]]
    assert result.cost == pytest.approx(2.0) and result.makespan == pytest.approx(2.0)
    # Four segments x three edges each, every one of them strictly improving exactly once:
    # the relaxation count is a property of the chain's shape, not of the map.
    assert result.stats.expanded_nodes == 12


def test_unit_velocity_reproduces_the_discrete_plan_exactly() -> None:
    # Both agents at one cell per time unit and every shared location visited a whole step
    # apart: each Type-2 constraint then asks for LESS than the chain already provides, so
    # the schedule IS the discrete plan's own steps — and the metrics equal CBS's cost and
    # makespan, this branch's baseline against which everything else is compared.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("open01_swap_timed")
    result = planner.plan(grid, tasks)
    assert result.success
    assert result.times[0] == [float(t) for t in range(17)]  # 16 moves at v = 1
    assert result.times[1] == [float(t) for t in range(15)]
    assert result.cost == pytest.approx(30.0)  # CBS's sum_of_costs on this scenario
    assert result.makespan == pytest.approx(16.0)


def test_waits_are_dropped_and_steps_only_order_the_edges() -> None:
    # The discrete plan behind tee01_head_on spends a whole step waiting at (1,2); the
    # route keeps one entry per LOCATION and its arrival times stop counting steps.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("tee01_head_on_timed")
    result = planner.plan(grid, tasks)
    assert result.routes[0] == [(1, 1), (1, 2), (1, 3), (1, 4), (1, 5)]
    # ...and dropping the wait is exactly what continuous execution buys back: agent 1
    # passes (1,3) at t = 2 and its marker clears a delta later, so agent 0 arrives at 2.5
    # instead of step 3 — the pair sums to 10.5 where the discrete plan cost 11.
    assert result.times[0] == [0.0, 1.0, 2.5, 3.5, 4.5]
    assert result.cost == pytest.approx(10.5)
    assert result.makespan == pytest.approx(6.0)


def test_a_wider_marker_gives_back_part_of_the_wait(tmp_path: Path) -> None:
    # The same instance with delta = 0.375: the two markers around a shared cell need
    # 2 * 0.375 = 0.75 time units of separation at v = 1, so agent 0 reaches (1,3) at 2.75.
    # As delta approaches 0.5 the arrival approaches the discrete plan's step 3.
    grid, tasks = _scenario("tee01_head_on_timed")
    result = MapfPost(_config(tmp_path, 0.375)).plan(grid, tasks)
    assert result.times[0] == [0.0, 1.0, 2.75, 3.75, 4.75]
    assert result.cost == pytest.approx(10.75)


def test_the_fast_agent_is_held_until_the_slow_one_clears() -> None:
    # The crossing pair at unequal velocities: agent 1 (v = 2) would reach the shared cell
    # (10,9) at t = 4.5 on its own chain alone, but agent 0 (v = 1) only clears ITS marker
    # at 8 + 0.25/1 = 8.25, so agent 1 arrives at 8.25 + 0.25/2 = 8.375 and every later
    # arrival inherits that offset. This schedule is not a rescaled copy of the discrete
    # plan — which is the whole point of putting time on it.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("open01_cross_timed")
    assert [t.vmax for t in tasks] == [1.0, 2.0]
    result = planner.plan(grid, tasks)
    assert result.success
    # Agent 0 is never held: its own chain (one cell per unit time) stays tight.
    assert result.times[0] == [float(t) for t in range(17)]
    assert _at(result, 1, (9, 9)) == pytest.approx(4.0)
    # Agent 0 passes the shared cell at 8 and its exit marker at 8 + delta/1; agent 1
    # needs another delta/v of its own on top of that.
    assert _at(result, 0, (10, 9)) == pytest.approx(8.0)
    assert _at(result, 1, (10, 9)) == pytest.approx(8.375)
    # Sum 28.375 against the discrete plan's 33: the fast agent finishes in 12.375 of its
    # own time units while the slow one still needs its full 16 — makespan is the slower clock.
    assert result.times[1][-1] == pytest.approx(12.375)
    assert result.cost == pytest.approx(28.375)
    assert result.makespan == pytest.approx(16.0)


def test_a_slow_agent_stretches_everything_behind_it() -> None:
    # The same maze swap at v = 1 and v = 1/4. The slow agent needs four time units per
    # cell, so its marker leaves a shared cell a whole unit after it does — the fast one's
    # arrival there is pushed from step 23 to 89.25 (the slow agent passes at 88 and its
    # marker clears at 88 + 0.25/0.25 = 89). The fast agent still finishes in 99.25 of ITS
    # units; the makespan is the slow agent's 132 = 4 x 33.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("maze01_two_timed")
    assert [t.vmax for t in tasks] == [1.0, 0.25]
    result = planner.plan(grid, tasks)
    assert result.success
    assert result.times[1][:6] == [0.0, 4.0, 8.0, 12.0, 16.0, 20.0]
    assert _at(result, 1, (2, 9)) == pytest.approx(88.0)
    assert _at(result, 0, (2, 9)) == pytest.approx(89.25)
    assert result.times[0][-1] == pytest.approx(99.25)
    assert result.cost == pytest.approx(231.25)
    assert result.makespan == pytest.approx(132.0)


def test_scaling_both_velocities_scales_time_and_nothing_else() -> None:
    # Same instance with both velocity limits doubled: every chain bound halves and the
    # fixed point with it (Type-2 edges carry LB 0, so nothing absolute survives), which is
    # a check that no absolute clock leaked into the construction.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("pocket01_swap_timed")
    slow = planner.plan(grid, tasks)
    fast = planner.plan(grid, [replace(t, vmax=t.vmax * 2.0) for t in tasks])
    assert fast.routes == slow.routes
    assert [t / 2.0 for t in slow.times[0]] == pytest.approx(list(fast.times[0]))
    assert [t / 2.0 for t in slow.times[1]] == pytest.approx(list(fast.times[1]))
    assert fast.cost == pytest.approx(slow.cost / 2.0)


def test_every_shared_cell_stays_protected() -> None:
    # Theorem 2, checked on the motion instead of trusted: for every cell two routes share,
    # the two visitors' protected clouds are disjoint in time (a negative gap would mean
    # overlap), and the distance never falls under 2*delta*v_min/v_max.
    planner = MapfPost(config("mapf_post"))
    delta = config("mapf_post").get_float("delta")
    for name in (
        "open01_cross_timed",
        "open01_swap_timed",
        "pocket01_swap_timed",
        "tee01_head_on_timed",
        "maze01_two_timed",
    ):
        grid, tasks = _scenario(name)
        result = planner.plan(grid, tasks)
        assert result.success
        vmax = [t.vmax for t in tasks]
        gap = cloud_gap(result, vmax, delta)
        assert gap >= 0.0, f"{name}: protected clouds overlap by {-gap}"
        bound = 2 * delta * speed_ratio(result, vmax, delta)
        distance, at = min_graph_distance(result, vmax, delta)
        assert distance >= bound - 1e-9, f"{name}: {distance} < {bound} at t={at}"


def test_a_waiting_agent_leaves_the_cell_before_the_next_one_enters() -> None:
    # Three agents in a line, slowest in front. Agent 1 has to wait for agent 0 right after
    # (10,5), and agent 2 is scheduled into (10,5) as soon as agent 1 passes its exit
    # marker. If agent 1 spent the wait standing on the cell, agent 2 would run into it at
    # t = 2; slowing down between the markers keeps the clouds apart, and the closest
    # approach meets Theorem 2's bound with equality.
    planner = MapfPost(config("mapf_post"))
    delta = config("mapf_post").get_float("delta")
    grid, _ = _scenario("open01_cross_timed")
    tasks = [
        AgentTask((10, 5), (10, 13), vmax=0.25),
        AgentTask((10, 4), (10, 12), vmax=1.0),
        AgentTask((10, 3), (10, 11), vmax=1.0),
    ]
    result = planner.plan(grid, tasks)
    vmax = [t.vmax for t in tasks]
    assert _at(result, 1, (10, 5)) == pytest.approx(1.25)
    assert _at(result, 1, (10, 6)) == pytest.approx(5.25)
    assert _at(result, 2, (10, 5)) == pytest.approx(2.0)
    assert cloud_gap(result, vmax, delta) >= 0.0
    distance, _ = min_graph_distance(result, vmax, delta)
    assert distance == pytest.approx(1.0 / 14.0)
    assert distance == pytest.approx(2 * delta * speed_ratio(result, vmax, delta))


def test_a_wait_slows_the_middle_of_the_edge() -> None:
    # tee01: agent 0 has 1.5 time units for the edge (1,2) -> (1,3). It covers the first and
    # last quarter at v = 1 and the half in between in the remaining 1.0.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("tee01_head_on_timed")
    result = planner.plan(grid, tasks)
    route, times = result.routes[0], result.times[0]
    where = [timed_position(route, times, 1.0, 0.25, t) for t in (0.0, 1.25, 1.75, 2.25, 2.5)]
    assert where == [(1.0, 1.0), (1.0, 2.25), (1.0, 2.5), (1.0, 2.75), (1.0, 3.0)]
    assert timed_position(route, times, 1.0, 0.25, 99.0) == (1.0, 5.0)


def test_no_plan_to_post_process_is_reported_as_a_failure() -> None:
    # The corridor swap has no discrete plan at all and this branch invents none: the
    # inherited budget stop comes through as a failure with every metric zeroed, so a
    # reader can never mistake "nothing to schedule" for an empty schedule.
    planner = MapfPost(config("mapf_post"))
    grid, tasks = _scenario("corridor01_head_on_timed")
    result = planner.plan(grid, tasks)
    assert not result.success
    assert result.routes == [] and result.times == []
    assert result.cost == 0.0 and result.makespan == 0.0
    assert result.stats.expanded_nodes == 0


def test_trace_carries_schedules_and_no_search_events() -> None:
    # The underlying CBS runs SILENTLY: a timed trace carries planning_started (with vmax),
    # one schedule_found per agent in index order, and planning_finished — no
    # node_expanded and no conflict_found, because this branch's own work metric counts STN
    # relaxations, not the base search's expansions.
    buf = io.StringIO()
    grid, tasks = _scenario("pocket01_swap_timed")
    with TraceRecorder(buf) as recorder:
        MapfPost(config("mapf_post")).plan(grid, tasks, recorder)
    events = [json.loads(line) for line in buf.getvalue().splitlines()]
    # planning_started is the driver's event (it carries vmax), never the planner's.
    assert {e["event"] for e in events} == {"schedule_found", "planning_finished"}
    founds = [e for e in events if e["event"] == "schedule_found"]
    assert [e["agent"] for e in founds] == [0, 1]
    assert founds[0]["cells"][0] == [1, 1] and founds[0]["times"][0] == 0
    finished = events[-1]
    assert finished["success"] is True
    assert set(finished["metrics"]) == {"expanded_nodes", "makespan", "sum_of_costs"}
    assert finished["metrics"]["sum_of_costs"] == pytest.approx(10.0)
