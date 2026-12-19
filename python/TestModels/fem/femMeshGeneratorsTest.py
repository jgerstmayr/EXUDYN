#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The meshes of FEM/meshGenerators.py placed by a homogeneous transformation: (1) CreateBlockMesh of Tet4 and
#           Tet10 with a rotated and moved HT against the block at the origin moved by FEMmodel.Transform: the same
#           nodes, the matrices computed for the placed block equal to those rotated by Transform, the same
#           eigenfrequencies; a 4x4 matrix of HTtranslate is taken as an exu.HT; (2) the 2D quad meshes QuadMeshStrip,
#           QuadMeshBetweenLines and QuadMeshAxisAlignedPolygon: counterclockwise quads, their areas, the boundary edges,
#           the errors; (3) the extrusion: CreateBlockMesh of Hex8 and Hex20, an L profile extruded straight and a
#           rectangle of 9-node quads bent along a quarter circle by a screw (Hex20), the closed surfaces, volumes, node
#           sets and the errors; (4) the hexahedra split into Tet4, Tet10, Wedge6, Wedge15 and Pyramid5, also of a quad
#           mesh numbered at random: the faces of neighbouring elements match, closed surfaces, volumes, the mid nodes, the
#           surface sets; the eigenfrequencies of an L of Tet10 bent by 90 degrees. The result is the sum of the first
#           four elastic eigenfrequencies of the placed Tet10 block and of the bent L (in kHz) and the number of failed
#           checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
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

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the extrusion: hexahedral blocks, a straight L profile and a profile bent along a screw
def SurfaceVolume(fem):
    """the volume enclosed by the surface triangles (outward) by the divergence theorem, and the largest component of the sum of their normals"""
    X = fem.nodes['Position']
    trigs = np.vstack([np.array(s['Trigs']) for s in fem.surface])
    normals = np.cross(X[trigs[:, 1]] - X[trigs[:, 0]], X[trigs[:, 2]] - X[trigs[:, 0]])
    return (np.sum(np.einsum('ij,ij->i', X[trigs[:, 0]], normals))/6, np.max(np.abs(np.sum(normals, axis=0))))

for (elementType, nNodes) in [('Hex8', 5*3*2), ('Hex20', 5*3*2 + 4*3*2 + 5*2*2 + 5*3*1)]:
    block = FEMmodel()
    block.CreateBlockMesh(size=[2, 1, 0.5], divisions=[4, 2, 1], elementType=elementType, transformation=H)
    (volume, normalSum) = SurfaceVolume(block)
    Check(block.NumberOfNodes() == nNodes and len(block.elements[0][elementType]) == 8 and abs(volume - 1) < 1e-14
          and normalSum < 1e-14, 'CreateBlockMesh of ' + elementType + ': the nodes, the elements and the closed surface')

for (quadratic, elementType) in [(False, 'Hex8'), (True, 'Hex20')]:
    profile = QuadMeshAxisAlignedPolygon(cornersL, elementSize=0.25, quadratic=quadratic)
    fem = FEMmodel()
    fem.CreateExtrudedMesh(profile, layers=3, height=0.6, transformation=H, elementType=elementType)
    (volume, normalSum) = SurfaceVolume(fem)
    Check(abs(volume - 1.5*0.6) < 1e-13 and normalSum < 1e-13 and len(fem.elements[0][elementType]) == 24*3,
          elementType + ': the L profile extruded, its volume')
    bottom = fem.GetNodeSet('bottom')
    startPoints = np.column_stack([profile['points'], np.zeros(len(profile['points']))]) @ np.array(H.rotation).T + H.translation
    distances = np.linalg.norm(fem.nodes['Position'][bottom][:, None, :] - startPoints[None, :, :], axis=2).min(axis=1)
    nEdge = len(profile['edges']['edge1'])
    Check(len(bottom) == len(profile['points']) - (24 if quadratic else 0) and np.max(distances) < 1e-14 #Hex20 without the centres
          and len(fem.GetNodeSet('edge1')) == 4*nEdge + (3*(nEdge + 1)//2 if quadratic else 0),
          elementType + ': the node sets bottom and edge1 of the extrusion')

#a rectangle of 0.2 x 0.1 bent along a quarter circle of radius 1 about the axis through [1,0,0] in y: from the frame at
#the origin, extruded along z, to the frame turned by 90 degrees about y at [1,0,1], extruded along x there
rectangle = QuadMeshBetweenLines([[-0.1, -0.05], [0, -0.05], [0.1, -0.05]], [[-0.1, 0.05], [0, 0.05], [0.1, 0.05]], divisions=2, quadratic=True)
H1 = exu.HT(rotation=RotationMatrixY(0.5*np.pi), translation=[1, 0, 1])
bent = FEMmodel()
bent.CreateExtrudedMesh(rectangle, layers=8, transformation=exu.HT(), endTransformation=H1, elementType='Hex20', setPrefix='bent.')
X = bent.nodes['Position']
radius = np.linalg.norm(X[:, [0, 2]] - [1, 0], axis=1) #the distance from the axis
local = np.column_stack([rectangle['points'], np.zeros(len(rectangle['points']))])
endPoints = local @ np.array(H1.rotation).T + H1.translation #the 15 points of the rectangle in the end frame
distances = np.linalg.norm(X[bent.GetNodeSet('bent.top')][:, None, :] - endPoints[None, :, :], axis=2).min(axis=1)
Check(len(distances) == 13 and np.max(distances) < 1e-14 #without the centre nodes of the quads, which Hex20 has not
      and abs(np.min(radius) - 0.9) < 1e-12 and abs(np.max(radius) - 1.1) < 1e-12,
      'the screw extrusion: the last layer in the end frame, all nodes between the radii 0.9 and 1.1 about the axis')
Check(sorted(entry['Name'] for entry in bent.nodeSets) == ['bent.bottom', 'bent.end', 'bent.line0', 'bent.line1', 'bent.start', 'bent.top'],
      'the node sets named with setPrefix')
Check(Raises(lambda: bent.CreateExtrudedMesh(rectangle, layers=2, height=1, elementType='Hex8')), 'Hex8 of 9-node quads')
Check(Raises(lambda: bent.CreateExtrudedMesh(rectangle, layers=2, elementType='Hex20')), 'neither height nor endTransformation')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the hexahedra split: tetrahedra, wedges, pyramids; matching faces for any numbering of the quad mesh
def FaceCounts(fem, elementType):
    """how often each face (by its sorted corner nodes) occurs among the elements"""
    faces = {'Tet4': [[0,1,2], [0,1,3], [1,2,3], [0,2,3]], 'Tet10': [[0,1,2], [0,1,3], [1,2,3], [0,2,3]],
             'Wedge6': [[0,1,2], [3,4,5], [0,1,4,3], [1,2,5,4], [2,0,3,5]], 'Wedge15': [[0,1,2], [3,4,5], [0,1,4,3], [1,2,5,4], [2,0,3,5]],
             'Pyramid5': [[0,1,2,3], [0,1,4], [1,2,4], [2,3,4], [3,0,4]]}[elementType]
    counts = {}
    for element in fem.elements[0][elementType]:
        for face in faces:
            key = tuple(sorted(element[face]))
            counts[key] = counts.get(key, 0) + 1
    return np.array(list(counts.values()))

profile = QuadMeshAxisAlignedPolygon(cornersL, elementSize=0.25)
hexMesh = FEMmodel()
hexMesh.CreateExtrudedMesh(profile, layers=3, height=0.6, elementType='Hex8')
boundaryQuads = len(hexMesh.surface[0]['Trigs'])//2
permutation = np.random.default_rng(1).permutation(len(profile['points'])) #any numbering: other diagonals and prisms
permuted = {'points': np.zeros_like(profile['points']), 'quads': permutation[profile['quads']], 'edges': {}}
permuted['points'][permutation] = profile['points']
for (name, mesh) in [('the L', profile), ('the L numbered at random', permuted)]:
    for (elementType, nElements, boundaryFaces) in [('Tet4', 6*72, 2*boundaryQuads), ('Wedge6', 2*72, boundaryQuads + 2*24),
                                                    ('Pyramid5', 6*72, boundaryQuads)]:
        fem = FEMmodel()
        fem.CreateExtrudedMesh(mesh, layers=3, height=0.6, transformation=H, elementType=elementType)
        (volume, normalSum) = SurfaceVolume(fem)
        counts = FaceCounts(fem, elementType)
        Check(len(fem.elements[0][elementType]) == nElements and abs(volume - 0.9) < 1e-13 and normalSum < 1e-13
              and np.sum(counts == 1) == boundaryFaces and np.max(counts) == 2,
              elementType + ' of ' + name + ': the elements, matching faces and the closed surface')

for elementType in ['Tet10', 'Wedge15']:
    fem = FEMmodel()
    fem.CreateExtrudedMesh(QuadMeshAxisAlignedPolygon(cornersL, elementSize=0.25, quadratic=True), layers=3, height=0.6, elementType=elementType)
    X = fem.nodes['Position']
    elements = fem.elements[0][elementType]
    edges = [(0,1), (1,2), (2,0), (0,3), (1,3), (2,3)] if elementType == 'Tet10' else [(0,1), (1,2), (2,0), (3,4), (4,5), (5,3), (0,3), (1,4), (2,5)]
    firstMid = 4 if elementType == 'Tet10' else 6
    midError = max(np.max(np.abs(X[elements[:, firstMid + k]] - 0.5*(X[elements[:, a]] + X[elements[:, b]]))) for (k, (a, b)) in enumerate(edges))
    counts = FaceCounts(fem, elementType)
    Check(midError < 1e-15 and np.max(counts) == 2, elementType + ': the mid nodes on the straight edges, matching faces')

#the sets of the tetrahedra and the eigenfrequencies of a bent L of Tet10
bentL = FEMmodel()
bentL.CreateExtrudedMesh(QuadMeshStrip([[0, 0.1], [0, 0.05], [0, 0], [0.05, 0], [0.1, 0]], thickness=0.02, quadratic=True), layers=12,
                         transformation=exu.HT(), endTransformation=H1, elementType='Tet10')
Check(len(bentL.GetSurfaceSet('top')) == 2*2 and len(bentL.GetSurfaceSet('left')) == 2*2*12, 'Tet10: the surface sets top and left')
bentL.ComputeMassAndStiffnessMatrices(steel)
bentL.ComputeEigenmodes(10, useSparseSolver=False)
Check(np.all(np.abs(bentL.eigenValues[:6]) < 1e-6*bentL.eigenValues[6]), 'Tet10: six rigid body modes of the bent L')
bentL.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
exu.Print('femMeshGeneratorsTest: eigenfrequencies (Hz) of the bent L of Tet10', bentL.GetEigenFrequenciesHz())

if not testIsActive: #the L profile extruded along the quarter circle, as a linear body
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    bentL.CreateLinearFEMObjectGenericODE2(mbs)
    mbs.Assemble()
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

exu.Print('femMeshGeneratorsTest: eigenfrequencies (Hz) of the placed Tet10 block', frequencies[0])
u = 1e-3*np.sum(frequencies[0]) + 1e-3*np.sum(bentL.GetEigenFrequenciesHz()) + failed
exu.Print('solution of femMeshGeneratorsTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
