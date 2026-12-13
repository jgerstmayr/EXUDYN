#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  mbs.ComputeLinearizedMotion on a stiff system with constraints: a rigid body held by a GenericJoint with
#           the rotation about z free, a mass point on a stiff spring (1e10) at its x-axis; the stiffness is ten orders
#           above the constraint Jacobian, the multiplier of the free axis acts on no coordinate; the eigenvalues
#           against the analytic ones, the rotation about z as the one cyclic direction.
#
# Usage:    pytest python/testing/test_linearizedMotion.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

pytest.importorskip('scipy')
import exudyn as exu                                                        # noqa: E402
from exudyn.utilities import InertiaCuboid, MarkerBodyRigid, GenericJoint   # noqa: E402

(m, r, k) = (2., 0.5, 1e10) #the mass point, its distance from the axis, the spring


def StiffSystem():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    inertia = InertiaCuboid(density=1000, sideLengths=[1, 0.2, 0.1])
    oBody = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 0, 0], nodeType=exu.NodeType.RotationRxyz)
    oPoint = mbs.CreateMassPoint(referencePosition=[r, 0, 0], mass=m)
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT()))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBody, localHT=exu.HT()))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, mBody], constrainedAxes=[1, 1, 1, 1, 1, 0]))
    mbs.CreateCartesianSpringDamper(itemNumbers=[oBody, oPoint], localPosition0=[r, 0, 0], stiffness=[k, k, k],
                                    damping=[0, 0, 0])
    mbs.Assemble()
    return (SC, mbs, inertia.Inertia()[2, 2])


@pytest.mark.parametrize('leaveOutSteadyMotions', [True, False])
def test_StiffSystemWithFreeJointAxis(leaveOutSteadyMotions):
    (SC, mbs, Jz) = StiffSystem()
    (values, data) = mbs.ComputeLinearizedMotion(leaveOutSteadyMotions=leaveOutSteadyMotions)
    #the point along x and z alone; along y with the rotation of the body about z, whose other mode is the rotation
    expected = np.sort([np.sqrt(k/m)]*2 + [np.sqrt(k*(1/m + r**2/Jz))])
    assert np.allclose(np.sort(values.imag[values.imag > 0]), expected, rtol=1e-10)
    assert np.max(np.abs(values.real)) < 1e-6*expected[0]
    assert data['cyclicDirections'].shape[1] == 1                          #the rotation of the system about z
    #the neighbouring steady motion, a rotation at a different speed, is a zero eigenvalue
    assert len(values) == 6 + (not leaveOutSteadyMotions)
