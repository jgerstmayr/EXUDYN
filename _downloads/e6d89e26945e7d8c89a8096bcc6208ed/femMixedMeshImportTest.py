#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A mesh of hexahedra, wedges and pyramids imported from Abaqus and gmsh and computed against its all-HEX8
#           counterpart: a block 1 x 0.2 x 0.2 of cubic cells, hexahedra, a slice of cells split into two wedges each
#           and a slice split into six pyramids each about the centre of the cell (testData/abaqus/
#           blockMixedLevel1.inp, blockMixedLevel2.inp with 10 x 2 x 2 and 20 x 4 x 4 cells, testData/gmsh/
#           blockMixed.msh; written by testData/abaqus/makeMixedMeshes.py). The import of both files, the elements and
#           sets per type, the material of Abaqus; the mass, the six rigid body modes and the patch test across the
#           types; the eigenfrequencies of the free block and the static deflection of the clamped block by
#           CreateSolidFEM against the HEX8 mesh of CreateBlockMesh on the same cells and against a HEX20 reference,
#           and their convergence. The result is the number of failed checks plus the tip deflection of the level-1
#           mesh in mm.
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
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
import os

testIsActive = exu.sys.get('testIsActive', False) #run alone: the deflected block is drawn

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femMixedMeshImportTest: FAILED: ' + message)
        failed += 1

folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData')
(L, b) = (1., 0.2)
(density, youngsModulus, poissonsRatio) = (7850., 2.1e11, 0.3) #the steel of the files
steel = MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio)

def Import(level):
    fem = FEMmodel()
    fem.ImportFromAbaqusInputFile(os.path.join(folder, 'abaqus', 'blockMixedLevel' + str(level) + '.inp'))
    return fem

def BlockMesh(level, elementType):
    """the mesh of CreateBlockMesh on the cells of the mixed mesh of the level"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, b, b], divisions=[10*level, 2*level, 2*level], elementType=elementType)
    return fem

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the import of Abaqus and gmsh: the same mesh, its types and sets
fem = Import(1)
gmsh = FEMmodel()
gmsh.ImportFromGmsh(os.path.join(folder, 'gmsh', 'blockMixed.msh'))
positions = fem.GetNodePositionsAsArray()
nNodes = len(positions)
byType = fem.GetSolidElementsByType()
counts = {elementType: len(elements) for (elementType, (numbers, elements)) in byType.items()}
exu.Print('the mesh of level 1:', nNodes, 'nodes, the elements per type', counts)
Check(counts == {'Hex8': 24, 'Wedge6': 16, 'Pyramid5': 48} and nNodes == 99 + 8, 'the elements per type: ' + str(counts)) #8 centres of the pyramid cells
Check(np.array_equal(gmsh.GetNodePositionsAsArray(), positions)
      and all(np.array_equal(gmsh.GetSolidElementsByType()[t][1], byType[t][1]) for t in byType), 'the gmsh mesh equals the Abaqus mesh')
for (name, elementType) in [('hexa', 'Hex8'), ('wedges', 'Wedge6'), ('pyramids', 'Pyramid5')]:
    Check(np.array_equal(fem.GetElementSet(name), byType[elementType][0]) and np.array_equal(gmsh.GetElementSet(name), byType[elementType][0]),
          'the element set ' + name)
for (name, x) in [('clamped', 0), ('tip', L)]:
    nodes = np.sort(fem.GetNodesInPlane([x, 0, 0], [1, 0, 0]))
    Check(np.array_equal(fem.GetNodeSet(name), nodes) and np.array_equal(gmsh.GetNodeSet(name), nodes), 'the node set ' + name)
    Check(np.array_equal(gmsh.GetSurfaceSet(name), fem.GetSolidElementFaces(nodes)), 'the surface set ' + name + ' of gmsh')
material = fem.GetMaterial()
Check(material is not None and material['youngsModulus'] == youngsModulus and material['density'] == density, 'the material of Abaqus')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the matrices of the imported mesh: the mass, the six rigid body modes, a homogeneous deformation u = G x, whose
#forces vanish at the inner nodes - the centres of the pyramid cells and the nodes on the faces between the types
[M, K] = fem.ComputeMassAndStiffnessMatrices() #the material of the import
(M, K) = (M.toarray(), K.toarray())
translation = np.tile([0., 0., 1.], nNodes)
mass = translation @ M @ translation
Check(abs(mass/(density*L*b*b) - 1) < 1e-12, 'the mass of the block: ' + str(mass))
eigenvalues = np.linalg.eigvalsh(K)
zeroModes = int(np.sum(np.abs(eigenvalues) < 1e-9*np.max(eigenvalues)))
Check(zeroModes == 6, 'the zero-energy modes of the block: ' + str(zeroModes))
G = np.array([[1e-3, 2e-4, -1e-4], [3e-4, -2e-4, 5e-4], [-1e-4, 4e-4, 2e-4]])
uHomogeneous = (positions @ G.T).flatten()
inner = [3*i + k for (i, p) in enumerate(positions) if 0 < p[0] < L and 0 < p[1] < b and 0 < p[2] < b for k in range(3)]
residual = np.max(np.abs((K @ uHomogeneous)[inner]))/np.max(np.abs(K @ uHomogeneous))
exu.Print('the patch test across the element types: relative force at', len(inner)//3, 'inner nodes', residual)
Check(len(inner) == 3*(9 + 8) and residual < 1e-12, 'the patch test: ' + str(residual))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the eigenfrequencies of the free block: the mixed meshes and the HEX8 meshes of the same cells against HEX20 of
#10 x 2 x 2 cells, within 4e-4 of 30 x 6 x 6 cells in the first bending modes and 4e-3 in torsion: the first two
#are the bending modes, of which the wedges stiffen the one in y (their triangles lie in the x-y plane), the third is
#the torsion, the next two are the second bending modes; the errors of the mixed meshes are up to twice those of HEX8
#and decrease with h^2 as those
def Frequencies(fem):
    fem.ComputeMassAndStiffnessMatrices(steel)
    fem.ComputeEigenmodes(nEigenModes=5, excludeRigidBodyModes=6)
    return np.array(fem.GetEigenFrequenciesHz())

fReference = Frequencies(BlockMesh(1, 'Hex20'))
errors = {}
for level in [1, 2]:
    for (name, mesh) in [('mixed', Import(level)), ('Hex8', BlockMesh(level, 'Hex8'))]:
        errors[(name, level)] = Frequencies(mesh)/fReference - 1
        exu.Print('the relative errors of the eigenfrequencies of the', name, 'mesh of level', level, ':', np.round(errors[(name, level)], 4))
exu.Print('the eigenfrequencies of the HEX20 reference:', fReference)
for name in ['mixed', 'Hex8']:
    ratio = errors[(name, 1)]/errors[(name, 2)]
    Check(np.all(errors[(name, 1)] > 0) and np.all(errors[(name, 2)] > 0) and np.all(ratio > 3),
          'the convergence of the ' + name + ' mesh, the ratios of the errors ' + str(ratio))
difference = [np.max(np.abs((1 + errors[('mixed', level)])/(1 + errors[('Hex8', level)]) - 1)) for level in [1, 2]]
exu.Print('the largest relative difference of the mixed and the HEX8 mesh:', difference)
Check(difference[0] < 0.12 and difference[1] < 0.04 and difference[0] > 2.5*difference[1], 'the mixed against the HEX8 mesh: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the block clamped at x = 0 and loaded at x = L by CreateSolidFEM, geometrically nonlinear, the material of the
#import; the mixed mesh created per element set on shared nodes, so that the types are drawn in their colors
def TipDeflection(fem, elementSets=None):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if elementSets is None:
        [objects, nodes] = CreateSolidFEM(mbs, fem, steel)
    else:
        nodes = None
        for (name, color) in elementSets:
            [objects, nodes] = CreateSolidFEM(mbs, fem, elementSet=name, nodeNumbers=nodes, color=color)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    for n in clamped:
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[n], coordinate=k))]))
    tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    for n in tip:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[n])), loadVector=[0, 0, -1e5/len(tip)]))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.solution.file.write = False
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(simulationSettings)
    uTip = np.mean([mbs.GetNodeOutput(nodes[n], exu.OutputVariableType.Displacement)[2] for n in tip])
    return (uTip, SC, mbs)

elementSets = [('hexa', [0.6, 0.6, 0.6, 1]), ('wedges', [0.9, 0.5, 0.2, 1]), ('pyramids', [0.3, 0.5, 0.9, 1])]
uReference = TipDeflection(BlockMesh(1, 'Hex20'))[0]
uTip = {}
for level in [1, 2]:
    (uTip[('mixed', level)], SC, mbs) = TipDeflection(Import(level), elementSets)
    uTip[('Hex8', level)] = TipDeflection(BlockMesh(level, 'Hex8'))[0]
deflections = {key: value/uReference - 1 for (key, value) in uTip.items()}
exu.Print('the tip deflection of the HEX20 reference', uReference, '; the relative errors', deflections)
Check(abs(deflections[('mixed', 2)]) < abs(deflections[('mixed', 1)])/3 and abs(deflections[('Hex8', 2)]) < abs(deflections[('Hex8', 1)])/3,
      'the convergence of the tip deflection')
Check(abs(deflections[('mixed', 1)] - deflections[('Hex8', 1)]) < 0.05 and abs(deflections[('mixed', 2)] - deflections[('Hex8', 2)]) < 0.015,
      'the tip deflection of the mixed against the HEX8 mesh')

if not testIsActive: #the deflected block of level 2, scaled
    SC.visualizationSettings.bodies.deformationScaleFactor = 50
    SC.visualizationSettings.openGL.light0.shadow = 0.2
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed - 1000*uTip[('mixed', 1)] #the result of the static solver of Exudyn; the eigenfrequencies differ by 1e-12 between numpy builds
exu.Print('solution of femMixedMeshImportTest=', u)
exu.sys['testResult'] = u
