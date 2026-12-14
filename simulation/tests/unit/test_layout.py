"""Layout tests: grid geometry, imperfection bounds, determinism keyed by (row, col), CSV source."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from bamboo_grove.config import load_config
from bamboo_grove.grove import build_grove
from bamboo_grove.layout import CsvLayout, GridLayout

CFG = load_config(Path(__file__).parents[2] / "configs" / "grove_default.yaml")


def _sites(rows=None, seed=0, **over):
    lay = replace(CFG.layout, **over)
    return GridLayout(lay, rows).sites(np.random.default_rng(seed))


def test_grid_ideal_points_and_ids():
    sites = _sites()
    lay = CFG.layout
    assert len(sites) == lay.rows * lay.cols
    lo, hi = lay.in_row_spacing_m.bounds()
    for s in sites:
        assert s.ideal_xy[0] == pytest.approx(s.row * lay.between_row_spacing_m)
        assert s.clump_id == f"Clump_r{s.row:02d}_c{s.col:02d}"
        if s.col == 0:
            assert s.ideal_xy[1] == 0.0
        else:
            prev = next(p for p in sites if (p.row, p.col) == (s.row, s.col - 1))
            gap = s.ideal_xy[1] - prev.ideal_xy[1]
            assert lo <= gap <= hi and gap == pytest.approx(s.extra["gap_before_m"])


def test_jitter_and_waviness_bounds():
    lay = CFG.layout
    amp_max = lay.waviness_amplitude_m.bounds()[1]
    for seed in range(20):
        for s in _sites(seed=seed):
            jit = np.asarray(s.extra["jitter_xy"])
            assert np.all(np.abs(jit) <= np.asarray(lay.jitter_max_m) + 1e-12)
            assert abs(s.extra["waviness_x"]) <= amp_max + 1e-12
            assert np.allclose(s.xy, s.ideal_xy + jit + [s.extra["waviness_x"], 0.0])


def test_no_imperfections_gives_exact_grid():
    from bamboo_grove.distributions import Dist

    zero = Dist("constant", {"value": 0.0})
    for s in _sites(jitter_sd_m=(0.0, 0.0), waviness_amplitude_m=zero):
        assert np.allclose(s.xy, s.ideal_xy)


def test_missing_rate():
    assert all(s.present for s in _sites(missing_rate=0.0))
    assert not any(s.present for s in _sites(missing_rate=1.0))


def test_first_row_is_prefix_of_full_block():
    one, full = _sites(rows=1), _sites()
    for a, b in zip(one, full):
        assert (a.row, a.col) == (b.row, b.col)
        assert np.array_equal(a.xy, b.xy)


def test_csv_round_trip(tmp_path):
    p = tmp_path / "sites.csv"
    p.write_text("row,col,x,y,present\n0,1,0.1,2.5,1\n0,0,0.0,0.0,1\n1,0,3.7,0.2,0\n")
    sites = CsvLayout(p).sites(np.random.default_rng(0))
    assert [(s.row, s.col) for s in sites] == [(0, 0), (0, 1), (1, 0)]
    assert np.allclose(sites[1].xy, [0.1, 2.5]) and not sites[2].present


@pytest.mark.parametrize("seed", [3])
def test_grove_deterministic_and_clump_draws_keyed_by_site(seed):
    small = replace(CFG, layout=replace(CFG.layout, cols=3))
    a, b = build_grove(small, seed, rows=1), build_grove(small, seed, rows=1)
    for ca, cb in zip(a.clumps, b.clumps):
        assert [c.base_position.tolist() for c in ca.culms] == [c.base_position.tolist() for c in cb.culms]
        assert [c.lean_deg for c in ca.culms] == [c.lean_deg for c in cb.culms]
    # a clump's own sampling (count, bases, diameters) depends only on (seed, row, col)
    wider = build_grove(replace(CFG, layout=replace(CFG.layout, cols=4)), seed, rows=1)
    for ca, cw in zip(a.clumps, wider.clumps):
        assert ca.clump_id == cw.clump_id
        assert [c.base_diameter for c in ca.culms] == [c.base_diameter for c in cw.culms]
        assert [c.base_position.tolist() for c in ca.culms] == [c.base_position.tolist() for c in cw.culms]
