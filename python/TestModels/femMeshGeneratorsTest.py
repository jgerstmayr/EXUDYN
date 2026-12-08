#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The meshes of FEM/meshGenerators.py placed by a homogeneous transformation: (1) CreateBlockMesh of Tet4 and
#           Tet10 with a rotated and moved HT against the block at the origin moved by FEMmodel.Transform: the same
#           nodes, the matrices computed for the placed block equal to those rotated by Transform, the same
#           eigenfrequencies; a 4x4 matrix of HTtranslate is taken as an exu.HT; (2) the 2D quad meshes QuadMeshStrip,
#           QuadMeshBetweenLines and QuadMeshAxisAlignedPolygon: counterclockwise quads, their areas, the boundary edges,
#           the errors. The result is the sum of the first four elastic eigenfrequencies of the placed Tet10 block (in
#           kHz) and the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, QuadMeshStrip, QuadMeshBetweenLines, QuadMeshAxisAlignedPolygon
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femMeshGeneratorsTest: FAILED: ' + message)
        failed += 1

steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
def RelativeDifference(A, B):
    return abs(A - B).max()/abs(A).max()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) CreateBlockMesh placed by an HT, against Transform
H = exu.HT(rotation=RotationMatrixZ(0.4) @ RotationMatrixX(-0.7), translation=[0.3, -1.2, 2.])
for elementType in ['Tet4', 'Tet10']:
    placed = FEMmodel()
    placed.CreateBlockMesh(size=[2, 0.5, 0.4], divisions=[4, 2, 1], elementType=elementType, transformation=H)
    moved = FEMmodel()
    moved.CreateBlockMesh(size=[2, 0.5, 0.4], divisions=[4, 2, 1], elementType=elementType)
    moved.ComputeMassAndStiffnessMatrices(steel)
    moved.Transform(H.HT44()) #a 4x4 matrix
    placed.ComputeMassAndStiffnessMatrices(steel)
    Check(np.allclose(placed.nodes['Position'], moved.nodes['Position'], atol=1e-14), elementType + ': the placed nodes')
    Check(RelativeDifference(placed.GetMassMatrix(), moved.GetMassMatrix()) < 1e-12
          and RelativeDifference(placed.GetStiffnessMatrix(), moved.GetStiffnessMatrix()) < 1e-12,
          elementType + ': the matrices of the placed block and the rotated matrices of Transform')
    frequencies = []
    for fem in [placed, moved]:
        fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
        frequencies.append(fem.GetEigenFrequenciesHz())
    Check(np.allclose(frequencies[0], frequencies[1], rtol=1e-10), elementType + ': the eigenfrequencies')

shifted = FEMmodel()
shifted.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], transformation=HTtranslate([1, 2, 3]))
origin = FEMmodel()
origin.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1])
Check(np.array_equal(shifted.nodes['Position'], origin.nodes['Position'] + [1, 2, 3]), 'the translation of HTtranslate, exact')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the 2D quad meshes: counterclockwise quads, their area, the boundary edges, the errors
def QuadAreas(mesh):
    """the signed areas of the quads by their corners"""
    c = mesh['points'][mesh['quads'][:, :4]]
    d1 = c[:, 2] - c[:, 0]
    d2 = c[:, 3] - c[:, 1]
    return 0.5*(d1[:, 0]*d2[:, 1] - d1[:, 1]*d2[:, 0])

strip = QuadMeshStrip([[0, 0], [1, 0], [2, 0]], thickness=0.2, divisions=2)
Check(strip['quads'].shape == (4, 4) and np.all(QuadAreas(strip) > 0) and abs(np.sum(QuadAreas(strip)) - 0.4) < 1e-14
      and np.allclose(strip['points'][strip['edges']['left'], 1], 0.1) and np.allclose(strip['points'][strip['edges']['right'], 1], -0.1),
      'QuadMeshStrip: a straight strip, left of the direction of the points')
stripL = QuadMeshStrip([[0, 1], [0, 0], [1, 0]], thickness=0.1)
c = 0.05/np.sqrt(2) #the corner point offset by thickness/2 along the bisector
Check(np.all(QuadAreas(stripL) > 0) and np.allclose(stripL['points'][[1, 4]], [[-c, -c], [c, c]], atol=1e-15)
      and np.allclose(stripL['points'][[0, 3]], [[-0.05, 1], [0.05, 1]]),
      'QuadMeshStrip: an L, the normal at the corner perpendicular to the line through its neighbours')
angles = np.linspace(0, np.pi, 9)
arc = np.array([[exu.cMath.cos(a), exu.cMath.sin(a)] for a in angles])
ring = QuadMeshBetweenLines(arc, 2*arc, divisions=2, quadratic=True)
Check(ring['quads'].shape == (8, 9) and len(ring['points']) == 9*5 and np.all(QuadAreas(ring) > 0)
      and np.allclose(np.linalg.norm(ring['points'][ring['edges']['line1']], axis=1), 2), 'QuadMeshBetweenLines: a half ring of 9-node quads')
ringReversed = QuadMeshBetweenLines(2*arc, arc, divisions=2, quadratic=True)
Check(np.all(QuadAreas(ringReversed) > 0), 'QuadMeshBetweenLines: the quads made counterclockwise')
cornersL = [[0, 0], [2, 0], [2, 0.5], [0.5, 0.5], [0.5, 1.5], [0, 1.5]]
for quadratic in [False, True]:
    profile = QuadMeshAxisAlignedPolygon(cornersL, elementSize=0.25, quadratic=quadratic)
    edgeLengths = [len(profile['edges']['edge' + str(k)]) for k in range(6)]
    Check(len(profile['quads']) == 24 and np.all(QuadAreas(profile) > 0) and abs(np.sum(QuadAreas(profile)) - 1.5) < 1e-14
          and edgeLengths == ([9, 3, 7, 5, 3, 7] if not quadratic else [17, 5, 13, 9, 5, 13]),
          'QuadMeshAxisAlignedPolygon: an L of 24 quads, quadratic=' + str(quadratic))
def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False
Check(Raises(lambda: QuadMeshStrip([[0, 0], [1, 0]], 0.1, quadratic=True)), 'an even number of points for quadratic quads')
Check(Raises(lambda: QuadMeshAxisAlignedPolygon([[0, 0], [1, 0], [1, 1], [0.5, 1.5]], 0.25)), 'a polygon edge not parallel to an axis')

exu.Print('femMeshGeneratorsTest: eigenfrequencies (Hz) of the placed Tet10 block', frequencies[0])
u = 1e-3*np.sum(frequencies[0]) + failed
exu.Print('solution of femMeshGeneratorsTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
