"""Standalone Stage 7 math regression tests; no simulator or ROS required."""
import math
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'/'stage7'))
import numpy as np
from stage7_math import smoothstep, clamp, rate_limit, polygon_metrics, weighted_cop, l2_damped_ik


def test_smoothstep_endpoints_and_midpoint():
    assert smoothstep(0)==0 and smoothstep(1)==1
    assert math.isclose(smoothstep(0.5),0.5)
    assert smoothstep(-1)==0 and smoothstep(2)==1


def test_rate_limit():
    assert math.isclose(rate_limit(0,1,0.5,0.01),0.005)
    assert math.isclose(rate_limit(0,-1,0.5,0.01),-0.005)


def test_polygon_noncollinear_and_degenerate():
    rect=[(0,0),(.2,0),(.2,.1),(0,.1)]
    z=polygon_metrics(rect,(.1,.05))
    assert z['valid'] and math.isclose(z['area_m2'],.02)
    assert math.isclose(z['margin_m'],.05)
    assert not polygon_metrics([(0,0),(.1,0),(.2,0),(.3,0)],(.1,0))['valid']


def test_weighted_cop():
    cs=[dict(xyz=[-.02,0,0],normal_n=140),dict(xyz=[.04,0,0],normal_n=100)]
    assert math.isclose(weighted_cop(cs)[0],.005,abs_tol=1e-9)


def test_damped_ik_has_expected_shape_and_reduces_error():
    j=np.array([[.55,.27,0],[.02,.13,.04]])
    delta=l2_damped_ik(j,np.array([.04,.02]))
    assert delta.shape==(3,)
    assert np.linalg.norm(np.array([.04,.02])-j@delta)<.005
