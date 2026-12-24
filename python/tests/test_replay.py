"""tools/viz/replay.py: every kind of trace renders, and each agent's disc sits where
the trace puts it during execution."""

from __future__ import annotations

import gzip
import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import pytest

matplotlib = pytest.importorskip("matplotlib")
matplotlib.use("Agg")

REPO = Path(__file__).resolve().parents[2]


def _load_replay() -> ModuleType:
    spec = importlib.util.spec_from_file_location("mrmp_replay", REPO / "tools/viz/replay.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    # dataclass resolves its annotations through sys.modules.
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


replay = _load_replay()


def _trace(tmp_path: Path, algo: str, scenario: str) -> str:
    packed = REPO / f"document/public/data/traces/{algo}/{scenario}.py.jsonl.gz"
    out = tmp_path / f"{algo}.jsonl"
    out.write_bytes(gzip.decompress(packed.read_bytes()))
    return str(out)


def _grid(name: str) -> str:
    return str(REPO / f"maps/grid/{name}.yaml")


def _discs(scene: object, tau: float) -> dict[str, tuple[float, float]]:
    """Agent label -> (column, row from the bottom) of its execution disc."""
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots()
    replay.draw(ax, scene, 1.0, tau)
    found = {text.get_text(): text.get_position() for text in ax.texts}
    plt.close(fig)
    return found


def test_db_cbs_agents_are_drawn_between_steps(tmp_path: Path) -> None:
    # A timed trace without schedules: discs follow path_found, linearly in time.
    scene = replay.build_scene(
        _trace(tmp_path, "db_cbs", "corridor01_head_on_timed"), _grid("corridor01"))
    assert scene.timed and not scene.schedules
    path = scene.paths[0].points
    step = next(i for i in range(len(path) - 1) if path[i] != path[i + 1])
    discs = _discs(scene, step + 0.5)
    assert set(discs) == {"0", "1"}
    assert discs["0"][0] == pytest.approx((path[step][1] + path[step + 1][1]) / 2 + 0.5)


def test_mapf_post_discs_follow_the_timed_schedule(tmp_path: Path) -> None:
    from mrmp.core.types import timed_position

    scene = replay.build_scene(
        _trace(tmp_path, "mapf_post", "open01_cross_timed"), _grid("open01"))
    assert scene.delta == 0.25
    discs = _discs(scene, 6.0)
    assert set(discs) == {str(s.agent) for s in scene.schedules}
    for s in scene.schedules:
        row, col = timed_position(s.cells, s.times, scene.vmax[s.agent], scene.delta, 6.0)
        assert discs[str(s.agent)] == pytest.approx((col + 0.5, scene.grid.height - 0.5 - row))


@pytest.mark.parametrize(("algo", "scenario", "grid"), [
    ("cbs", "open01_cross", "open01"),
    ("mapf_post", "tee01_head_on_timed", "tee01"),
    ("drrt_star", "open01_cross_discs", "open01"),
])
def test_every_output_mode_writes_files(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, algo: str, scenario: str, grid: str,
) -> None:
    from PIL import Image

    monkeypatch.setattr(replay, "_DEFAULT_TARGET_FRAMES", 5)
    monkeypatch.setattr(replay, "_HOLD_SECONDS", 0)
    drawn: list[float | None] = []
    real_draw = replay.draw

    def spy(ax: object, scene: object, cutoff: float, step: float | None) -> None:
        drawn.append(step)
        real_draw(ax, scene, cutoff, step)

    monkeypatch.setattr(replay, "draw", spy)
    trace = _trace(tmp_path, algo, scenario)
    gif, png, snaps = tmp_path / "a.gif", tmp_path / "a.png", tmp_path / "snaps"
    monkeypatch.setattr(sys, "argv", [
        "replay.py", trace, "--map", _grid(grid),
        "--gif", str(gif), "--save", str(png), "--snapshots", str(snaps)])
    replay.main()

    with Image.open(gif) as image:
        assert image.format == "GIF"
    assert png.stat().st_size > 0
    assert len(list(snaps.glob("*.png"))) == 8
    # Execution runs from the start to the last arrival and never past it.
    steps = [s for s in drawn if s is not None]
    assert min(steps) == 0
    assert max(steps) == replay.build_scene(trace, _grid(grid)).makespan


def test_a_trace_without_a_map_needs_an_override(tmp_path: Path) -> None:
    trace = tmp_path / "t.jsonl"
    trace.write_text('{"seq": 0, "event": "planning_started", "algorithm": "cbs"}\n')
    with pytest.raises(SystemExit, match="--map"):
        replay.build_scene(str(trace))
