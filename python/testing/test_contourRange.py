#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The automatic range of the contour plot (#3591): a range below contour.advanced.minimumRelativeRange
#           times the larger of |min| and |max| is widened symmetrically, so that a nearly constant field gets the
#           colors of the middle of the color bar; 0 switches it off; a field near zero keeps its range. With
#           the default color bar, blue is the minimum, red the maximum, and the quarter of the range around the
#           middle has the green 0.9. Read from SC.renderer.GetGraphicsData(), no solver, no window.
#
# Usage:    pytest python/testing/test_contourRange.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-18
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

import exudyn as exu
from exudyn.utilities import NodePoint, ObjectGenericODE2, VObjectGenericODE2

meshReference = np.array([[0., 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]])


def ContourColors(offset, spread, minimumRelativeRange=None):
    """the RGB contour colors of the 4 nodes with the z-displacements offset + spread*i"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(meshReference[i]),
                                   initialCoordinates=[0, 0, offset + spread*i])) for i in range(4)]
    M = np.eye(12)
    oGeneric = mbs.AddObject(ObjectGenericODE2(nodeNumbers=nodes, massMatrix=M, stiffnessMatrix=M,
                                               visualization=VObjectGenericODE2(triangleMesh=[[0, 1, 3], [0, 3, 2]])))
    mbs.Assemble()
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
    SC.visualizationSettings.contour.outputVariableComponent = 2
    SC.visualizationSettings.contour.automaticRange = True
    if minimumRelativeRange is not None:
        SC.visualizationSettings.contour.advanced.minimumRelativeRange = minimumRelativeRange
    trigs = SC.renderer.GetGraphicsData()['triangles']
    sel = (trigs['items'][:, 1] == int(exu.ItemType.Object)) & (trigs['items'][:, 2] == int(oGeneric))
    return trigs['colors'][sel][:, :, 0:3].reshape(-1, 3)


def HasMinimumAndMaximum(c):
    return np.any(np.all(np.isclose(c, [0.1, 0.1, 0.9]), axis=1)) and np.any(np.all(np.isclose(c, [0.9, 0.1, 0.1]), axis=1))


def test_theDefaultIs1em4():
    assert exu.SystemContainer().visualizationSettings.contour.advanced.minimumRelativeRange == pytest.approx(1e-4)


def test_aNearlyConstantFieldGetsTheMiddleOfTheColorBar():
    c = ContourColors(1., 1e-6)                     #the range 3e-6, widened to 1e-4 around 1
    assert np.allclose(c[:, 1], 0.9)                #within the quarter around the middle
    assert not np.allclose(c, c[0])                 #the values keep their order


def test_zeroSwitchesItOff():
    c = ContourColors(1., 1e-6, minimumRelativeRange=0)
    assert HasMinimumAndMaximum(c)


def test_aSufficientRangeIsUnchanged():
    c = ContourColors(1., 1e-3)                     #the range 3e-3 > 1e-4
    assert HasMinimumAndMaximum(c)


def test_aFieldNearZeroKeepsItsRange():
    c = ContourColors(0., 1e-10)                    #|max| = 3e-10 < (1e-4)^2
    assert HasMinimumAndMaximum(c)
