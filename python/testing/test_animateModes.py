#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The coordinates interactive.AnimateModes writes for a mode, without the dialog: a system
#           eigenvector and the mode of a node are both scaled by the amplitude, which AnimateModes takes
#           as the slider value times scaleAmplitude.
#
# Usage:    pytest python/testing/test_animateModes.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import NodePoint, MassPoint
from exudyn.interactive import _SetModeShapeCoordinates


def Model():
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    n0 = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0]))
    n1 = mbs.AddNode(NodePoint(referenceCoordinates=[1, 0, 0]))
    for n in [n0, n1]:
        mbs.AddObject(MassPoint(nodeNumber=n, mass=1))
    mbs.Assemble()
    return mbs, n1


@pytest.mark.parametrize('amplitude', [0.05, -2.5])
def test_systemEigenVectorScaled(amplitude):
    mbs, n1 = Model()
    modes = [list(np.arange(6.)), list(np.ones(6))]
    mbs.sys['modeShapeNodeCoordIndex'] = None
    mbs.sys['modeShapeSystemEigenVectors'] = modes
    _SetModeShapeCoordinates(mbs, 0, amplitude)
    q = mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Visualization)
    assert np.allclose(q, amplitude*np.array(modes[0]), rtol=0, atol=1e-15)


def test_nodeModeScaled():
    mbs, n1 = Model()
    mbs.sys['modeShapeNodeCoordIndex'] = mbs.GetNodeODE2Index(n1)
    _SetModeShapeCoordinates(mbs, 2, 0.75)
    q = mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Visualization)
    assert np.allclose(q, [0, 0, 0, 0, 0, 0.75], rtol=0, atol=1e-15)
