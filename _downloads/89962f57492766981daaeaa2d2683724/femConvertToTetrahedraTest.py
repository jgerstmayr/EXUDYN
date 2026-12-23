#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ConvertToTetrahedra, meshes of hexahedra, wedges and pyramids split into tetrahedra: (1) sheared
#           blocks of Hex8, Wedge6, Pyramid5, Hex20 and Wedge15: 6, 3 and 2 tetrahedra per element, the volume and the
#           mass unchanged, every inner face of the tetrahedra shared by two of them and the outer faces of the area of
#           the surface, CheckMesh clean, the element, node and surface sets kept; (2) bars of Hex8, Wedge6 and Pyramid5
#           and of Hex20 and Wedge15 blocks of two materials, one per element set, merged: conforming after the
#           conversion, the static deflection under gravity and a tip load against the original mesh, the loads of the
#           surface set; (3) J2 plasticity on a cube of Hex8 and of Hex20 converted, the uniaxial stress of loading and
#           unloading against the analytic one; (4) a distorted hexahedron split about its centroid; (5) the refusals.
#           The result is the number of failed checks plus the static tip deflection of the converted quadratic bar.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femConvertToTetrahedraTest: FAILED: ' + message)
        failed += 1

def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False

def TetVolumes(fem):
    """the volumes of the tetrahedra of the mesh by their corners"""
    p = fem.GetNodePositionsAsArray()
    c = p[np.vstack([elements[:, :4] for (numbers, elements) in fem.GetSolidElementsByType().values()])]
    return np.einsum('ij,ij->i', np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]), c[:, 3] - c[:, 0])/6

def OuterFaceArea(fem):
    """the faces of the tetrahedra shared by more than two of them (none in a valid mesh), and the area of the faces of
    one tetrahedron only, which is the area of the surface if the tetrahedra conform"""
    p = fem.GetNodePositionsAsArray()
    tets = np.vstack([elements[:, :4] for (numbers, elements) in fem.GetSolidElementsByType().values()])
    faces = np.sort(tets[:, [[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]]].reshape(-1, 3), axis=1)
    (unique, counts) = np.unique(faces, axis=0, return_counts=True)
    outer = p[unique[counts == 1]]
    area = 0.5*np.sum(np.sqrt(np.sum(np.cross(outer[:, 1] - outer[:, 0], outer[:, 2] - outer[:, 0])**2, axis=1)))
    return (int(np.sum(counts > 2)), area)

def Mass(fem, material):
    """the mass of the consistent mass matrix: the sum of its entries of the x-coordinates"""
    fem.ComputeMassAndStiffnessMatrices(material)
    return float(np.sum(fem.massMatrix[0::3, :][:, 0::3]))

steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) sheared blocks of each type: an affine map keeps the faces plane, so that the volumes are those of the tetrahedra
size = [0.6, 0.2, 0.15]
shear = np.array([[1, 0.3, 0.2], [0.1, 1, -0.2], [0, 0.25, 1]])
for (elementType, perElement) in [('Hex8', 6), ('Wedge6', 3), ('Pyramid5', 2), ('Hex20', 6), ('Wedge15', 3)]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=[3, 2, 2], elementType=elementType)
    endNodes = fem.GetNodesInPlane([size[0], 0, 0], [1, 0, 0])
    fem.nodes['Position'] = fem.GetNodePositionsAsArray() @ shear.T
    nElements = len(fem.GetSolidElements())
    fem.AddElementSet('first', [0, 1, 2])
    fem.AddNodeSet('end', endNodes, weights=np.ones(len(endNodes)))
    fem.AddSurfaceSet('end', fem.GetSolidElementFaces(endNodes))
    endArea = 0.5*np.sum([cMath.norm(np.cross(t[1] - t[0], t[2] - t[0])) for t in
                          fem.GetNodePositionsAsArray()[fem.GetSurfaceTriangles()]])
    mass = Mass(fem, steel)
    nNodes = fem.NumberOfNodes()
    oldOf = fem.ConvertToTetrahedra()
    tetType = 'Tet10' if elementType in ('Hex20', 'Wedge15') else 'Tet4'
    volumes = TetVolumes(fem)
    (shared, outerArea) = OuterFaceArea(fem)
    exu.Print('femConvertToTetrahedraTest:', elementType, nElements, 'elements into', len(oldOf), tetType + ',', nNodes, 'nodes into',
              fem.NumberOfNodes(), ', volume', np.sum(volumes), ', surface', outerArea)
    Check(list(fem.GetSolidElementsByType()) == [tetType] and len(oldOf) == perElement*nElements
          and np.array_equal(oldOf, np.repeat(np.arange(nElements), perElement)), elementType + ': the tetrahedra of each element in its order')
    Check(np.all(volumes > 0) and fem.CheckMesh(), elementType + ': positively oriented, CheckMesh')
    Check(abs(np.sum(volumes)/(np.prod(size)*np.linalg.det(shear)) - 1) < 1e-13, elementType + ': the volume')
    Check(abs(Mass(fem, steel)/mass - 1) < 1e-13, elementType + ': the mass')
    Check(shared == 0 and abs(outerArea/endArea - 1) < 1e-13, elementType + ': conforming, the outer faces of the area of the surface')
    Check(np.array_equal(fem.GetElementSet('first'), np.arange(3*perElement)), elementType + ': the element set')
    newEnd = np.sort(fem.GetNodesInPlane(shear @ [size[0], 0, 0], np.cross(shear[:, 1], shear[:, 2])))
    Check(np.array_equal(fem.GetNodeSet('end'), newEnd) and np.sum(fem.nodeSets[0]['NodeWeights']) == len(endNodes),
          elementType + ': the node set with the new nodes of its face, of weight 0')
    Check(np.array_equal(fem.GetSurfaceSet('end'), fem.GetSolidElementFaces(newEnd)) and len(fem.GetSurfaceSet('end')) == 8,
          elementType + ': the surface set, the faces of the tetrahedra on the faces')
    Check(fem.NumberOfNodes() == nNodes if tetType == 'Tet4' else fem.NumberOfNodes() > nNodes, elementType + ': the new nodes')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) bars of blocks of several types and two materials, clamped at x = 0, under gravity and a tip load: the quadratic
#bar converted against the original one; the linear bar converted against the blocks of Tet4 of CreateBlockMesh, as
#Tet4 is much stiffer than Hex8 in bending
b = 0.2 #the cross section b x b; each block 0.5 x b x b of 4 x 2 x 2 cells
soft = MaterialSolidBasic(density=1000, youngsModulus=1e6, poissonsRatio=0.3)
stiff = MaterialSolidBasic(density=2000, youngsModulus=3e6, poissonsRatio=0.25)

def Bar(types):
    """the blocks of types along x, merged at their common nodes, the element sets 'soft' (the first block) and
    'stiff' (the others) with their materials, the surface set 'end' of the face at the tip"""
    fem = FEMmodel()
    for (k, elementType) in enumerate(types):
        part = FEMmodel()
        part.CreateBlockMesh(size=[0.5, b, b], divisions=[4, 2, 2], elementType=elementType,
                             transformation=exu.HT(translation=[0.5*k, 0, 0]))
        if k == 0:
            fem = part
            nFirst = len(fem.GetSolidElements())
        else:
            fem.Merge(part, tolerance=1e-10)
    nElements = len(fem.GetSolidElements(padded=True))
    fem.AddElementSet('soft', np.arange(nFirst))
    fem.AddElementSet('stiff', np.arange(nFirst, nElements))
    fem.SetMaterial(soft, 'soft')
    fem.SetMaterial(stiff, 'stiff')
    L = 0.5*len(types)
    fem.AddSurfaceSet('end', fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])))
    return fem, L

def Deflection(fem, L, show=False):
    """the static displacement of the tip corner (linear kinematics); show draws the deflected bar"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    options = {'enforceFullIntegration': True} if 'Hex20' in fem.GetSolidElementsByType() else {}
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, linearKinematics=True, **options)
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oMesh)), loadVector=[0, 0, -9.81]))
    tipNode = nodes[fem.GetNodeAtPoint([L, b, b])]
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=tipNode)), loadVector=[0, 2., -10.]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.staticSolver.verboseMode = 0
    mbs.SolveStatic(settings)
    if show: #the tetrahedra of the converted bar, the contour of the deflection
        SC.visualizationSettings.nodes.show = False
        SC.visualizationSettings.view0.scene.showMeshEdges = True
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
        SC.visualizationSettings.contour.outputVariableComponent = 2
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()
    return mbs.GetNodeOutput(tipNode, exu.OutputVariableType.Displacement)

tipQuadratic = 0.
for (types, referenceTypes, tolerance) in [(['Hex8', 'Wedge6', 'Pyramid5'], ['Tet4']*3, 0.03), (['Hex20', 'Wedge15'], None, 0.005)]:
    name = '+'.join(types)
    fem, L = Bar(types)
    tip = Deflection(fem, L) if referenceTypes is None else Deflection(*Bar(referenceTypes))
    loads = fem.GetSurfaceLoadVector('end', traction=[0, 0, -1e3])
    nElements = len(fem.GetSolidElements(padded=True))
    oldSets = {setName: fem.GetElementSet(setName) for setName in ['soft', 'stiff']}
    oldOf = fem.ConvertToTetrahedra()
    (shared, outerArea) = OuterFaceArea(fem)
    Check(shared == 0 and abs(outerArea/(4*L*b + 2*b*b) - 1) < 1e-13 and fem.CheckMesh(), name + ': conforming after the conversion')
    Check(all(np.array_equal(fem.GetElementSet(setName), np.nonzero(np.isin(oldOf, oldSets[setName]))[0]) for setName in oldSets)
          and fem.GetMaterial('soft')['youngsModulus'] == soft.youngsModulus, name + ': the element sets with their materials')
    newLoads = fem.GetSurfaceLoadVector('end', traction=[0, 0, -1e3])
    Check(abs(np.sum(newLoads[2::3]) - np.sum(loads[2::3])) < 1e-10*abs(np.sum(loads[2::3])), name + ': the force of the traction on the surface set')
    tipTets = Deflection(fem, L, show=not testIsActive and 'Hex20' in types)
    difference = cMath.norm(tipTets - tip)/cMath.norm(tip)
    exu.Print('femConvertToTetrahedraTest:', name, nElements, 'elements into', len(oldOf), 'tetrahedra: the tip displacement',
              tipTets, ', of', 'the original mesh' if referenceTypes is None else 'Tet4 blocks', tip, ', relative difference', difference)
    Check(difference < tolerance, name + ': the tip displacement of the converted mesh')
    if 'Hex20' in types:
        tipQuadratic = tipTets[2]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) J2 plasticity on the converted cube, faces x = 0, y = 0, z = 0 on symmetry conditions, the face x = 1 pulled
E, nu, yieldStress, H = 1000., 0.3, 10., 100.
def Analytic(strains):
    """the uniaxial stress of linear isotropic hardening along the strain path"""
    stress, plastic, alpha, result = 0., 0., 0., []
    for eps in strains:
        trial = E*(eps - plastic)
        f = abs(trial) - (yieldStress + H*alpha)
        if f > 0:
            dgamma = f/(E + H)
            plastic += dgamma*np.sign(trial)
            alpha += dgamma
            trial = E*(eps - plastic)
        result.append(trial)
    return result

path = [0.004, 0.008, 0.012, 0.02, 0.03, 0.025, 0.02]
analytic = Analytic(path)
for elementType in ['Hex8', 'Hex20']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=100, youngsModulus=E, poissonsRatio=nu,
                                                  plasticity=LawPlasticityJ2(yieldStress=yieldStress, hardeningModulus=H)))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType=elementType)
    fem.ConvertToTetrahedra()
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(3):
        for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    loaded = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=0))]))
              for i in fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    stresses = []
    for strain in path:
        for c in loaded:
            mbs.SetObjectParameter(c, 'offset', strain)
        mbs.SolveStatic(settings)
        mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
        stresses.append(-sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in loaded)) #on the ground; the face has area 1
    error = max(abs(s - a) for (s, a) in zip(stresses, analytic))
    exu.Print('femConvertToTetrahedraTest: plasticity on', elementType, 'converted: stresses', np.round(stresses, 4), ', error', error)
    Check(error < 1e-8, 'plasticity on ' + elementType + ' converted: ' + str(error))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a distorted hexahedron, whose tetrahedra from its first corner would turn one inside out: 12 tetrahedra about a
#node at its centroid
fem = FEMmodel()
fem.nodes['Position'] = np.array([[0.0, 0.1, -0.1], [1.1, -0.4, -0.2], [1.2, 0.9, 0.1], [0.2, 1.3, -0.2],
                                  [-0.1, -0.1, 0.9], [1.1, -0.4, 1.1], [1.0, 1.3, 0.7], [0.1, 0.9, 0.9]])
fem.elements = [{'Name': 'distorted', 'Hex8': np.arange(8)[None, :]}]
centre = np.mean(fem.GetNodePositionsAsArray(), axis=0)
oldOf = fem.ConvertToTetrahedra()
Check(len(oldOf) == 12 and fem.NumberOfNodes() == 9 and np.allclose(fem.GetNodePositionsAsArray()[8], centre)
      and np.all(TetVolumes(fem) > 0) and OuterFaceArea(fem)[0] == 0, 'the distorted hexahedron about its centroid')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the refusals: ties, and a hexahedron turned inside out
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.3, 0.1, 0.05], divisions=[3, 2, 1], elementType='Hex8')
fem.ties.append({'slaveNodes': [0], 'masterNodes': [[1, 2, 3]], 'weights': [[1/3, 1/3, 1/3]]})
Check(Raises(lambda: fem.ConvertToTetrahedra()), 'a mesh with ties is refused')
fem = FEMmodel()
fem.nodes['Position'] = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [0.2, 0.2, -0.5], [0, 1, 1]], dtype=float)
fem.elements = [{'Name': 'folded', 'Hex8': np.arange(8)[None, :]}]
Check(Raises(lambda: fem.ConvertToTetrahedra()), 'a folded hexahedron is refused')

u = failed + tipQuadratic
exu.Print('femConvertToTetrahedraTest: failed checks =', failed)
exu.Print('solution of femConvertToTetrahedraTest=', u)
exu.sys['testResult'] = u
