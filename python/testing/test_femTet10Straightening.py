#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The check of the Tet10 elements of FEMmodel.MeshFromGeometry after the second order of netgen:
#           an element inverted by a mid node gets straight edges, the elements sharing the mid node keep
#           theirs, an element with inverted corners stays invalid, and MeshFromGeometry raises for it with
#           the name of the solid. The meshes of netgen that need it: geometryFlexibleBodiesTest.py.
#
# Usage:    pytest python/testing/test_femTet10Straightening.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

from exudyn.cFEM import MeshJacobians
from exudyn.FEM.meshFromGeometry import _StraightenedTet10

#two Tet10 sharing the face 1-2-3 and its mid nodes 7, 8, 9 (edges 1-2, 1-3, 2-3); corners 0, 1, 2, 3 and 10
corners = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 1]], dtype=float)
#node numbers: corners 0..3, the mid nodes of A on 0-1, 0-2, 0-3 (4, 5, 6), of the shared face (7, 8, 9), corner 4 as 10,
#the mid nodes of B on 1-4, 3-4, 2-4 (11, 12, 13)
cornerNode = [0, 1, 2, 3, 10]
midNode = {(0, 1): 4, (0, 2): 5, (0, 3): 6, (1, 2): 7, (1, 3): 8, (2, 3): 9, (1, 4): 11, (3, 4): 12, (2, 4): 13}


def Mid(a, b):
    return midNode[(min(a, b), max(a, b))]


def Mesh():
    positions = np.zeros((14, 3))
    positions[cornerNode] = corners
    for ((a, b), n) in midNode.items():
        positions[n] = 0.5*(corners[a] + corners[b])
    #element A: corners 0, 1, 2, 3 positively oriented, the mid nodes in the order of C3D10: 0-1, 1-2, 2-0, 0-3, 1-3, 2-3
    elementA = [0, 1, 2, 3, Mid(0, 1), Mid(1, 2), Mid(2, 0), Mid(0, 3), Mid(1, 3), Mid(2, 3)]
    #element B: corners 1, 2, 3, 4 (corner 4 is node 10), positively oriented
    elementB = [1, 2, 3, 10, Mid(1, 2), Mid(2, 3), Mid(3, 1), Mid(1, 4), Mid(2, 4), Mid(3, 4)]
    return (positions, np.array([elementA, elementB]))


def MinScaled(positions, elements):
    return np.min(MeshJacobians(positions, elements)[1], axis=1)


def test_straightMeshUnchanged():
    (positions, elements) = Mesh()
    assert np.all(MinScaled(positions, elements) > 0.1)
    (p, straightened, invalid) = _StraightenedTet10(positions, elements)
    assert len(straightened) == 0 and len(invalid) == 0
    assert np.array_equal(p, positions)


def test_invertedByMidNodeStraightened():
    (positions, elements) = Mesh()
    positions[4] = [0.5, 0.6, 0.6]      #the mid node of 0-1 of A deep inside: A inverted at corner 0
    positions[8] = [0.5, 0.1, 0.5]      #the shared mid node of 1-3 curved a little: both valid with it
    assert MinScaled(positions, elements)[0] < 0 and MinScaled(positions, elements)[1] > 0
    (p, straightened, invalid) = _StraightenedTet10(positions, elements)
    assert straightened.tolist() == [0] and len(invalid) == 0
    assert np.all(MinScaled(p, elements) > 0.1)
    assert np.allclose(p[4], [0.5, 0, 0]) and np.allclose(p[8], [0.5, 0, 0.5]) #all mid nodes of A straight
    unchanged = [n for n in range(14) if n not in elements[0, 4:]]
    assert np.array_equal(p[unchanged], positions[unchanged])
    assert not np.array_equal(positions[4], p[4]) #the positions given are not changed


def test_invertedCornersStayInvalid():
    (positions, elements) = Mesh()
    elements[1, [1, 2]] = elements[1, [2, 1]] #B with two corners swapped: inverted also with straight edges
    elements[1, [4, 6, 8, 9]] = elements[1, [6, 4, 9, 8]]
    (p, straightened, invalid) = _StraightenedTet10(positions, elements)
    assert invalid.tolist() == [1] and len(straightened) == 0


def test_meshFromGeometryRaisesWithTheSolid(monkeypatch):
    pytest.importorskip('netgen.occ')
    import exudyn.geometry as eg
    import exudyn.FEM.meshFromGeometry as meshFromGeometry
    from exudyn.FEM import FEMmodel
    geo = eg.Box([0, 0, 0], [0.02, 0.01, 0.01])
    geo.Solids().Name('block')
    monkeypatch.setattr(meshFromGeometry, '_StraightenedTet10',
                        lambda positions, elements: (positions, np.zeros(0, dtype=int), np.array([0])))
    with pytest.raises(ValueError, match="'block'.*maxMeshSize"):
        FEMmodel().MeshFromGeometry(geo, maxMeshSize=0.01, order=2)
