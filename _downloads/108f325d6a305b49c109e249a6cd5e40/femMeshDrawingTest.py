#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The drawing of the faces of solid meshes, counted with SC.renderer.GetGraphicsData() without a window: a
#           block of HEX8 and of HEX20 elements as a reduced body (ObjectFFRFreducedOrder, the faces of
#           FEMmodel.GetSurfaceFaceNodes as triangleMesh) and as solid elements (CreateSolidFEM, ObjectSolidFEM):
#           each quadrilateral face is drawn as two triangles whose diagonal is hidden, so that only the edges of the
#           mesh are drawn, and the 8-node faces of HEX20 as two 6-node triangles through the mid nodes, the mid node of
#           the diagonal at the centre of the face; a block of TET10 draws the 6-node triangles of its surface as
#           before, all edges shown; a mesh of HEX20 and TET10 in one triangleMesh, the rows of the 6-node triangles
#           ending with -1; the rows refused by the check of triangleMesh; the contour color of a stress at the
#           centre of the 8-node faces of a bent HEX20 block; a color per material (SetMaterial, GetSurfaceFaceColors) on a
#           block of two element sets of HEX8 and of TET10, as a reduced body, a linear body and solid elements, and
#           faceColors of the wrong size refused; a face of the surface between two sets
#           in the color of one of its elements; a triangleMesh and faceColors of an ObjectSolidFEM without the heat
#           equation refused. The result is the number of failed checks
#           plus the numbers of triangles, 6-node triangles and drawn edges.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
import copy
import itertools

testIsActive = exu.sys.get('testIsActive', False) #run alone: the meshes are drawn

material = MaterialSolidBasic(density=1000., youngsModulus=1e6, poissonsRatio=0.3)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femMeshDrawingTest: FAILED: ' + message)
        failed += 1

def DrawnEdges(shapes):
    """the number of edges drawn of the triangles or 6-node triangles of GetGraphicsData: 3 per triangle without the
    hidden ones, the bits of hiddenEdges"""
    hidden = np.asarray(shapes['hiddenEdges'], dtype=int)
    return int(np.sum(3 - ((hidden & 1) + ((hidden >> 1) & 1) + ((hidden >> 2) & 1))))

def Counts(SC):
    """the number of triangles, of 6-node triangles and of the edges drawn of both"""
    data = SC.renderer.GetGraphicsData()
    return (len(data['triangles']['items']), len(data['triangles6']['items']),
            DrawnEdges(data['triangles']) + DrawnEdges(data['triangles6']))

def ReducedBody(fem):
    """a SystemContainer with fem as a reduced body of 2 eigenmodes"""
    fem.ComputeMassAndStiffnessMatrices(material)
    fem.ComputeEigenmodes(2, excludeRigidBodyModes=6, useSparseSolver=False)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, color=graphics.color.lightgrey)
    mbs.Assemble()
    return (SC, mbs)

def SolidElements(fem):
    """a SystemContainer with the elements of fem as ObjectSolidFEM"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    CreateSolidFEM(mbs, fem, material)
    mbs.Assemble()
    return (SC, mbs)

result = 0
showSystems = []
#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a block of 2 x 2 x 2 hexahedra: 24 quadrilaterals on its surface with 48 edges, each shared by two faces
for elementType in ['Hex8', 'Hex20']:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.5, 0.5], divisions=[2, 2, 2], elementType=elementType)
    faces = fem.GetSurfaceFaceNodes()
    nFaceNodes = 4 if elementType == 'Hex8' else 8
    Check(faces.shape == (24, nFaceNodes), elementType + ': the faces of the surface ' + str(faces.shape))

    (SC, mbs) = ReducedBody(fem)
    counts = Counts(SC)
    exu.Print(elementType, 'reduced body: triangles, 6-node triangles, drawn edges =', counts)
    expected = (48, 0, 96) if elementType == 'Hex8' else (0, 48, 96) #2 triangles per face, the 48 edges twice
    Check(counts == expected, elementType + ' reduced body: ' + str(counts))
    result += sum(counts)
    showSystems += [SC]
    if elementType == 'Hex20': #the mid node of the diagonal of a flat face at its centre
        points = SC.renderer.GetGraphicsData()['triangles6']['points']
        Check(np.allclose(points[0::2, 5], 0.5*(points[0::2, 0] + points[0::2, 2]), atol=1e-6),
              'the mid node of the diagonal of the first triangle of each face')

    (SC, mbs) = SolidElements(fem)
    counts = Counts(SC)
    exu.Print(elementType, 'solid elements: triangles, 6-node triangles, drawn edges =', counts)
    expected = (48, 0, 96) if elementType == 'Hex8' else (0, 48, 96) #the faces of the surface, as the reduced body
    Check(counts == expected, elementType + ' solid elements: ' + str(counts))
    result += sum(counts)
    showSystems += [SC]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a block of TET10: its 6-node triangles drawn as they are, all edges shown, in the order of the surface
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 0.5, 0.5], divisions=[2, 1, 1], elementType='Tet10')
triangles6 = np.array(fem.GetSurfaceTriangles6())
Check(np.array_equal(fem.GetSurfaceFaceNodes(), triangles6), 'Tet10: the faces are the 6-node triangles of the surface')
(SC, mbs) = ReducedBody(fem)
counts = Counts(SC)
exu.Print('Tet10 reduced body: triangles, 6-node triangles, drawn edges =', counts)
Check(counts == (0, len(triangles6), 3*len(triangles6)), 'Tet10 reduced body: ' + str(counts))
points = SC.renderer.GetGraphicsData()['triangles6']['points']
Check(np.allclose(points, fem.GetNodePositionsAsArray()[triangles6], atol=1e-6), 'Tet10: the points of the 6-node triangles')
result += sum(counts)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a mesh of a HEX20 and a TET10 block side by side as an ObjectGenericODE2: one triangleMesh of 8 columns, the 6-node
#triangles ending with -1
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 0.5, 0.5], divisions=[2, 2, 2], elementType='Hex20')
part = FEMmodel()
part.CreateBlockMesh(size=[1, 0.5, 0.5], divisions=[2, 1, 1], elementType='Tet10', transformation=exu.HT(translation=[0, 1, 0]))
fem.Merge(part)
faces = fem.GetSurfaceFaceNodes()
isTriangle = faces[:, 6] == -1
Check(faces.shape[1] == 8 and np.sum(~isTriangle) == 24 and np.all(faces[isTriangle][:, 7] == -1),
      'Hex20 and Tet10: the faces in 8 columns ' + str(faces.shape))
fem.ComputeMassAndStiffnessMatrices(material)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oGeneric, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs)
mbs.Assemble()
counts = Counts(SC)
exu.Print('Hex20 and Tet10: triangles, 6-node triangles, drawn edges =', counts)
nTriangles6 = int(np.sum(isTriangle))
Check(counts == (0, 48 + nTriangles6, 96 + 3*nTriangles6), 'Hex20 and Tet10: ' + str(counts))
result += sum(counts)
showSystems += [SC]

#the rows the check refuses: 5 nodes, a node after -1, a node number too large
for (row, message) in [([0, 1, 2, 3, 4, -1, -1, -1], '5 nodes'), ([0, 1, 2, -1, 4, -1, -1, -1], 'a node after -1'),
                       ([0, 1, 2, len(nodes), -1, -1, -1, -1], 'an invalid node number')]:
    mbs.SetObjectParameter(oGeneric, 'VtriangleMesh', np.vstack([faces, row]))
    try:
        mbs.Assemble()
        Check(False, 'triangleMesh with ' + message + ' not refused')
    except exu.ExudynError:
        result += 1
mbs.SetObjectParameter(oGeneric, 'VtriangleMesh', faces)
mbs.Assemble()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a contour of the stress of pure bending on a HEX20 block, sigma_zz = -E kappa y: on the faces y = 0 and y = 0.2,
#where all eight nodes have the same value, the centre of the face has it too
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.2, 0.2, 1], divisions=[2, 2, 2], elementType='Hex20')
fem.ComputeMassAndStiffnessMatrices(material)
(X, kappa, nu) = (fem.GetNodePositionsAsArray(), 1e-3, 0.3)
fem.modeBasis = {'matrix': np.c_[nu*kappa*X[:, 0]*X[:, 1], 0.5*kappa*(X[:, 2]**2 + nu*(X[:, 1]**2 - X[:, 0]**2)),
                                 -kappa*X[:, 1]*X[:, 2]].reshape(-1, 1)}
fem.ComputePostProcessingModes(material=material)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, color=graphics.color.lightgrey)
mbs.Assemble()
q = mbs.systemData.GetODE2Coordinates()
q[-1] = 1. #the bending mode
mbs.systemData.SetODE2Coordinates(q, configuration=exu.ConfigurationType.Visualization)
SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
SC.visualizationSettings.contour.outputVariableComponent = 2
colors = np.asarray(SC.renderer.GetGraphicsData()['triangles6']['colors'])
nodeColors = np.concatenate([colors[0::2, :5], colors[1::2][:, [2, 4, 5]]], axis=1) #the 8 nodes of each face
constant = np.all(np.abs(nodeColors - nodeColors[:, :1]) < 1e-6, axis=(1, 2))
Check(np.sum(constant) == 8 and np.allclose(colors[0::2, 5][constant], nodeColors[constant, 0], atol=1e-6),
      'the contour color at the centre of the faces of constant stress')
showSystems += [SC]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a color per material: a block of two element sets, the left one with a color of its own (SetMaterial), the right one
#with the second color of the fixed list; the faces of the reduced body, of the full linear body and of the solid
#elements in the colors of their materials; one material without a color gives no face colors
stiff = MaterialSolidBasic(density=3000., youngsModulus=3e6, poissonsRatio=0.3)
(red, second) = ([1., 0., 0., 1.], [0.4, 0.75, 0.4, 1.])
for elementType in ['Hex8', 'Tet10']:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[2, 0.5, 0.5], divisions=[4, 1, 1], elementType=elementType)
    (numbers, elements) = list(fem.GetSolidElementsByType().values())[0]
    centres = np.mean(fem.GetNodePositionsAsArray()[elements][:, :, 0], axis=1)
    fem.AddElementSet('left', numbers[centres < 1])
    fem.AddElementSet('right', numbers[centres > 1])
    fem.SetMaterial(material, 'left', color=red)
    fem.SetMaterial(stiff, 'right')
    fem.ComputeMassAndStiffnessMatrices() #the stored materials, their colors kept
    fem.ComputeEigenmodes(2, excludeRigidBodyModes=6, useSparseSolver=False)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, color=graphics.color.lightgrey)
    mbs.Assemble()
    faceColors = fem.GetSurfaceFaceColors()
    (rows, counts) = np.unique(faceColors, axis=0, return_counts=True)
    Check(len(faceColors) == len(fem.GetSurfaceFaceNodes()) and np.allclose(rows, sorted([red, second]))
          and counts[0] == counts[1], 'the face colors of two materials, ' + elementType)
    shapes = 'triangles' if elementType == 'Hex8' else 'triangles6'
    drawn = np.unique(np.round(np.asarray(SC.renderer.GetGraphicsData()[shapes]['colors']).reshape(-1, 4), 4), axis=0)
    Check(np.allclose(drawn, sorted([red, second]), atol=1e-6), 'the reduced body drawn in the colors of its materials, ' + elementType)
    showSystems += [SC]
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    [oLinear, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs)
    Check(np.allclose(mbs.GetObject(oLinear)['VfaceColors'], faceColors), 'the face colors of the linear body')
    [oLeft, nodes] = CreateSolidFEM(mbs, fem, elementSet='left', nodeNumbers=nodes)
    [oRight, nodes] = CreateSolidFEM(mbs, fem, elementSet='right', nodeNumbers=nodes)
    (oLeft, oRight) = [o if isinstance(o, list) else [o] for o in (oLeft, oRight)]
    Check(np.allclose(mbs.GetObject(oLeft[0])['Vcolor'], red) and np.allclose(mbs.GetObject(oRight[-1])['Vcolor'], second),
          'the solid elements in the colors of their materials, ' + elementType)
#a surface with a face between the two sets, as the surface of NGsolve has between its domains: the color of an
#element with its corners, not the default color
surface = copy.deepcopy(fem.surface)
x = fem.GetNodePositionsAsArray()[:, 0]
(numbers, elements) = list(fem.GetSolidElementsByType().values())[0]
inner = next([int(n) for n in corners] for row in elements for corners in itertools.combinations(row[:4], 3)
             if np.allclose(x[list(corners)], 1.))
fem.surface.append({'name': 'inner', 'Trigs': [inner]})
faceColors = fem.GetSurfaceFaceColors()
Check(len(faceColors) == len(fem.GetSurfaceFaceNodes())
      and (np.allclose(faceColors[-1], red) or np.allclose(faceColors[-1], second)),
      'a face between two sets in the color of one of its elements')
fem.surface = surface
fem.SetMaterial(material) #one material of the whole mesh, without a color
Check(fem.GetSurfaceFaceColors().shape == (0, 4), 'no face colors for one material without a color')
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oLinear, nodes] = fem.CreateLinearFEMObjectGenericODE2(mbs)
try: #a row of faceColors per face
    mbs.AddObject(ObjectGenericODE2(nodeNumbers=nodes, massMatrix=mbs.GetObject(oLinear)['massMatrix'],
                                    visualization=VObjectGenericODE2(triangleMesh=fem.GetSurfaceFaceNodes(), faceColors=np.ones((3, 4)))))
    mbs.Assemble()
    Check(False, 'faceColors of the wrong size refused')
except exu.ExudynError:
    pass
#the triangleMesh and the faceColors of an ObjectSolidFEM are checked also without the heat equation
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.2, 0.2, 0.2], divisions=[1, 1, 1], elementType='Hex8')
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oSolid, nodes] = CreateSolidFEM(mbs, fem, material)
faces = mbs.GetObject(oSolid)['VtriangleMesh']
for (parameter, value, words) in [('VtriangleMesh', np.vstack([faces, [0, 1, len(nodes)] + [-1]*(faces.shape[1] - 3)]), ['ObjectSolidFEM', 'triangleMesh']),
                                  ('VfaceColors', np.ones((3, 4)), ['ObjectSolidFEM', 'faceColors'])]:
    mbs.SetObjectParameter(oSolid, parameter, value)
    try:
        mbs.Assemble()
        Check(False, 'ObjectSolidFEM: ' + parameter + ' not refused')
    except exu.ExudynError as error:
        Check(all(word in str(error) for word in words), 'ObjectSolidFEM: the message ' + str(error))
    mbs.SetObjectParameter(oSolid, parameter, faces if parameter == 'VtriangleMesh' else np.zeros((0, 4)))
mbs.Assemble()

exu.Print('solution of femMeshDrawingTest=', result + failed)
exu.sys['testResult'] = result + failed

if not testIsActive:
    for SC in showSystems:
        SC.visualizationSettings.nodes.show = False
        SC.visualizationSettings.view0.scene.showMeshEdges = True
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()
