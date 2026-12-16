"""Offline tests for perceived cloth corners -> grasp pair (no ROS graph)."""
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'motion'))
from cloth_pick_targets import check_pair, limits_from_config, near_pair, report, stable_pair

CFG = yaml.safe_load((ROOT / 'config/spread_measured.yaml').read_text())
WALK = yaml.safe_load((ROOT / 'config/spread_walk.yaml').read_text())
# Cloth 0.56 m square lying 0.30..0.86 m ahead, 0.10 m below pelvis. Image order TL, BL, BR, TR.
CORNERS = [(0.86, 0.28, -0.10), (0.30, 0.28, -0.10), (0.30, -0.28, -0.10), (0.86, -0.28, -0.10)]


def test_near_pair_uses_geometry_not_image_order():
    pair = near_pair(CORNERS[::-1])
    np.testing.assert_allclose(pair['left'], (0.30, 0.28, -0.10))
    np.testing.assert_allclose(pair['right'], (0.30, -0.28, -0.10))


def test_check_pair_accepts_configured_cloth():
    assert check_pair(near_pair(CORNERS), limits_from_config(CFG)) == pytest.approx(0.56)


@pytest.mark.parametrize('corners,message', [
    ([(0.86, 0.15, -.1), (0.30, 0.15, -.1), (0.30, -0.15, -.1), (0.86, -0.15, -.1)], 'spacing'),
    ([(0.86, 0.28, -.1), (0.30, 0.28, -.05), (0.30, -0.28, -.1), (0.86, -0.28, -.1)], 'height'),
    ([(2.0, 0.28, -.1), (1.9, 0.28, -.1), (1.9, -0.28, -.1), (2.0, -0.28, -.1)], 'workspace'),
])
def test_check_pair_rejects(corners, message):
    with pytest.raises(ValueError, match=message):
        check_pair(near_pair(corners), limits_from_config(CFG))


def test_near_pair_rejects_bad_input():
    with pytest.raises(ValueError):
        near_pair(CORNERS[:3])
    with pytest.raises(ValueError):
        near_pair([(np.nan, 0, 0)] + CORNERS[1:])


def test_stable_pair_median_and_rejects_motion():
    base = near_pair(CORNERS)
    samples = [{k: v + d for k, v in base.items()} for d in (0.0, 0.004, -0.004)]
    np.testing.assert_allclose(stable_pair(samples, 0.01)['left'], base['left'])
    samples.append({k: v + 0.05 for k, v in base.items()})
    with pytest.raises(ValueError, match='unstable'):
        stable_pair(samples, 0.01)


def test_report_heights_and_fixed_prepare():
    out = report(near_pair(CORNERS), CFG, WALK)
    assert out['height_above_floor_m']['left'] == pytest.approx(0.70)
    assert out['fixed_prepare_target']['height_above_floor_m'] == pytest.approx(0.96)
