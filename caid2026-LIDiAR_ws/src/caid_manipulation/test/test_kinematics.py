import math

from caid_manipulation.arm_kinematics import (
    ArmGeometry, forward_kinematics, IKError, inverse_kinematics)
import pytest

GEO = ArmGeometry(shoulder_height=0.06, shoulder_offset=0.01, l1=0.10, l2=0.12)


@pytest.mark.parametrize('pt', [(0.12, 0.0, 0.01), (0.10, 0.05, 0.03), (0.15, -0.04, 0.08)])
@pytest.mark.parametrize('elbow_up', [True, False])
def test_ik_fk_roundtrip(pt, elbow_up):
    q = inverse_kinematics(GEO, *pt, elbow_up=elbow_up)
    x, y, z = forward_kinematics(GEO, *q)
    assert math.isclose(x, pt[0], abs_tol=1e-6)
    assert math.isclose(y, pt[1], abs_tol=1e-6)
    assert math.isclose(z, pt[2], abs_tol=1e-6)


def test_unreachable():
    with pytest.raises(IKError):
        inverse_kinematics(GEO, 1.0, 0.0, 0.0)
