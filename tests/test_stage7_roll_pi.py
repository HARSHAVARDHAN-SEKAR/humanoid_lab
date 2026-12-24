"""Stage 7B lateral PI controller regression tests; no ROS or simulator needed."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'stage7'))

import pytest
from stage7_math import LateralRollPI


def test_zero_error_stays_zero():
    c = LateralRollPI()
    for _ in range(100):
        assert c.update(0.0, 0.0, 0.0, 0.01) == 0.0
    assert c.last_integral_term == 0.0


def test_integral_boosts_static_reference_tracking():
    c = LateralRollPI()
    initial = c.update(0.075, 0.047, 0.0, 0.01)
    for _ in range(200):
        c.update(0.075, 0.047, 0.0, 0.01)
    assert initial == pytest.approx(0.01)
    assert c.last_integral_term > 0.0
    assert c.output > 2.7 * (0.075 - 0.047)


def test_controller_respects_position_and_rate_limits():
    c = LateralRollPI()
    last = c.output
    for _ in range(300):
        out = c.update(2.0, 0.0, 0.0, 0.01)
        assert -0.20 <= out <= 0.20
        assert abs(out - last) <= 0.010000001
        last = out
    assert c.saturated
    assert c.integral == pytest.approx(0.0)  # antiwindup
    assert c.output == pytest.approx(0.20)


def test_controller_reverses_when_reference_reverses():
    c = LateralRollPI()
    for _ in range(250):
        c.update(0.10, 0.0, 0.0, 0.01)
    for _ in range(250):
        c.update(-0.10, 0.0, 0.0, 0.01)
    assert c.output < 0.0


def test_rejects_nonfinite_and_invalid_dt():
    c = LateralRollPI()
    with pytest.raises(ValueError):
        c.update(float('nan'),0,0,0.01)
    with pytest.raises(ValueError):
        c.update(0,0,0,0)
