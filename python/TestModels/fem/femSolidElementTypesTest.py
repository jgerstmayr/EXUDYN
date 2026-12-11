#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A FEMmodel of several solid element types: a bar of a HEX8, a WEDGE6 and a PYRAMID5 block of
#           CreateBlockMesh merged at their common faces; GetSolidElementsByType and the element numbers of the mesh,
#           GetSolidElements per type, GetSolidElementFaces per type and in an element set; the mass and stiffness
#           matrices of ComputeMassAndStiffnessMatrices (the mass of the bar, the six rigid body modes, the patch test
#           of a homogeneous deformation across the faces of the types), the eigenmodes, the postprocessing modes of a
#           homogeneous deformation against the analytic strains and stresses; CreateSolidFEM with one
#           ObjectSolidElement per element: the static deflection of the clamped bar against the matrices; a mesh of
#           tetrahedra and hexahedra as an ObjectSolidFEM and ObjectSolidElement, activeElement=False refused for an
#           ObjectSolidFEM; the surface sets of
#           CreateExtrudedMesh with HEX20. The result is the number of failed checks plus the static tip deflection of
#           the clamped bar.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, QuadMeshStrip
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the deformed bar is drawn

youngsModulus, poissonsRatio, density = 1e4, 0.3, 100.
material = MaterialSolidBasic(density=density, youngsModulus=youngsModulus, poissonsRatio=poissonsRatio)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femSolidElementTypesTest: FAILED: ' + message)
        failed += 1

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the bar [0, 1.5] x [0, 0.2] x [0, 0.2]: HEX8, WEDGE6 and PYRAMID5 blocks of 2 x 2 x 2 cells, merged at x = 0.5 and
#x = 1, where their faces are the same quadrilaterals
(L, b) = (1.5, 0.2)
fem = FEMmodel()
for (k, elementType) in enumerate(['Hex8', 'Wedge6', 'Pyramid5']):
    part = FEMmodel()
    part.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 2, 2], elementType=elementType,
                         transformation=exu.HT(translation=[0.5*k, 0, 0]))
    if k == 0:
        fem = part
    else:
        fem.Merge(part, tolerance=1e-10)
positions = fem.GetNodePositionsAsArray()
nNodes = len(positions)

byType = fem.GetSolidElementsByType()
counts = {elementType: len(elements) for (elementType, (numbers, elements)) in byType.items()}
exu.Print('the mesh:', nNodes, 'nodes, the elements per type', counts)
Check(counts == {'Hex8': 8, 'Wedge6': 16, 'Pyramid5': 48}, 'the elements per type: ' + str(counts))
Check(np.array_equal(np.concatenate([numbers for (numbers, elements) in byType.values()]), np.arange(72)),
      'the element numbers of the mesh, in the order of the blocks')
Check(np.array_equal(fem.GetSolidElements(elementType='Wedge6'), byType['Wedge6'][1]), 'GetSolidElements of one type')
try:
    fem.GetSolidElements()
    Check(False, 'GetSolidElements of a mesh of several types without elementType')
except ValueError as error:
    Check('Hex8, Wedge6, Pyramid5' in str(error), 'the message names the types: ' + str(error))

#the faces at x = 0 (HEX8 face S6), at x = L (the bases of PYRAMID5) and at z = 0 (all types)
facesLeft = fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]))
facesRight = fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
facesBottom = fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]))
Check(len(facesLeft) == 4 and np.all(facesLeft[:, 0] < 8) and np.all(facesLeft[:, 1] == 5), 'the HEX8 faces at x = 0: ' + str(facesLeft.tolist()))
Check(len(facesRight) == 4 and np.all(facesRight[:, 0] >= 24) and np.all(facesRight[:, 1] == 0), 'the PYRAMID5 bases at x = L: ' + str(facesRight.tolist()))
Check(len(facesBottom) == 4 + 8 + 4, 'the faces at z = 0: ' + str(len(facesBottom)))
fem.AddElementSet('wedges', byType['Wedge6'][0])
facesWedges = fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]), elementSet='wedges')
Check(len(facesWedges) == 8 and np.all(facesWedges[:, 0] < 16) and np.all(facesWedges[:, 1] == 0),
      'the WEDGE6 faces at z = 0 in the element set: ' + str(facesWedges.tolist()))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the matrices: the mass of the bar, the six rigid body modes and a homogeneous deformation u = G x, whose forces
#vanish at the inner nodes - also at those of the faces between the types
[M, K] = fem.ComputeMassAndStiffnessMatrices(material)
(M, K) = (M.toarray(), K.toarray())
translation = np.tile([1., 0., 0.], nNodes)
mass = translation @ M @ translation
Check(abs(mass/(density*L*b*b) - 1) < 1e-12, 'the mass of the bar: ' + str(mass))
eigenvalues = np.linalg.eigvalsh(K)
zeroModes = int(np.sum(np.abs(eigenvalues) < 1e-9*np.max(eigenvalues)))
Check(zeroModes == 6, 'the zero-energy modes of the bar: ' + str(zeroModes))
G = np.array([[1e-3, 2e-4, -1e-4], [3e-4, -2e-4, 5e-4], [-1e-4, 4e-4, 2e-4]])
uHomogeneous = (positions @ G.T).flatten()
inner = [3*i + k for (i, p) in enumerate(positions) if 0 < p[0] < L and 0 < p[1] < b and 0 < p[2] < b for k in range(3)]
residual = np.max(np.abs((K @ uHomogeneous)[inner]))/np.max(np.abs(K @ uHomogeneous))
exu.Print('the patch test across the element types: relative force at', len(inner)//3, 'inner nodes', residual)
Check(len(inner) == 3*13 and residual < 1e-12, 'the patch test: ' + str(residual)) #13 nodes: 5 on the axis, 8 centres of the pyramid cells

fem.ComputeEigenmodes(nEigenModes=8, excludeRigidBodyModes=6, useSparseSolver=False)
frequencies = fem.GetEigenFrequenciesHz()
#Euler-Bernoulli: the first bending eigenfrequency of the free bar 4.730^2/(2 pi L^2) sqrt(E I/(rho A)) = 0.914; the
#coarse mesh is stiffer, its two bending directions differ by the wedges, whose triangles lie in the x-y plane
fBernoulli = 4.7300407**2/(2*np.pi*L**2)*np.sqrt(youngsModulus*b**4/12/(density*b*b))
exu.Print('the eigenfrequencies of the free bar:', frequencies[:4], ', Euler-Bernoulli', fBernoulli)
Check(fBernoulli < frequencies[0] < 1.3*fBernoulli, 'the first bending eigenfrequency against Euler-Bernoulli: ' + str(frequencies[0]/fBernoulli))

#the postprocessing modes of the homogeneous deformation: the constant strain and the stress of Hooke's law at every node
mu = youngsModulus/(2*(1 + poissonsRatio))
lam = youngsModulus*poissonsRatio/((1 + poissonsRatio)*(1 - 2*poissonsRatio))
E = 0.5*(G + G.T)
S = 2*mu*E + lam*np.trace(E)*np.eye(3)
fem.modeBasis = {'matrix': uHomogeneous[:, None], 'type': 'NormalModes'}
for (outputVariableType, expected) in [(exu.OutputVariableType.StrainLocal, [E[0, 0], E[1, 1], E[2, 2], 2*E[1, 2], 2*E[0, 2], 2*E[0, 1]]),
                                       (exu.OutputVariableType.StressLocal, [S[0, 0], S[1, 1], S[2, 2], S[1, 2], S[0, 2], S[0, 1]])]:
    fem.ComputePostProcessingModes(material, outputVariableType=outputVariableType)
    error = np.max(np.abs(fem.postProcessingModes['matrix'] - np.array(expected)[None, :]))/np.max(np.abs(expected))
    exu.Print('the postprocessing mode', outputVariableType, 'of the homogeneous deformation: relative error', error)
    Check(error < 1e-12, str(outputVariableType) + ' of the homogeneous deformation: ' + str(error))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#CreateSolidFEM: one ObjectSolidElement per element; the bar clamped at x = 0 and loaded at x = L, linear kinematics:
#the static deflection against the matrices
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[objects, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True)
Check(len(objects) == 72 and all(mbs.GetObject(o)['objectType'] == 'SolidElement' for o in objects), 'the objects of CreateSolidFEM')
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
for n in clamped:
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[n], coordinate=k))]))
tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
force = [0, 0, -1e-2/len(tip)]
for n in tip:
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[n])), loadVector=force))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.write = False
mbs.SolveStatic(simulationSettings)
uTip = np.mean([mbs.GetNodeOutput(nodes[n], exu.OutputVariableType.Displacement) for n in tip], axis=0)
free = np.setdiff1d(np.arange(3*nNodes), (3*np.array(clamped)[:, None] + np.arange(3)[None, :]).ravel())
f = np.zeros(3*nNodes)
for n in tip:
    f[3*n:3*n + 3] = force
u = np.zeros(3*nNodes)
u[free] = np.linalg.solve(K[np.ix_(free, free)], f[free])
uTipMatrices = np.mean([u[3*n:3*n + 3] for n in tip], axis=0)
exu.Print('the tip deflection of CreateSolidFEM:', uTip[2], ', of the matrices:', uTipMatrices[2])
Check(abs(uTip[2]/uTipMatrices[2] - 1) < 1e-10, 'the tip deflection against the matrices: ' + str(uTip[2]/uTipMatrices[2]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a mesh of tetrahedra and hexahedra, apart: an ObjectSolidFEM of the TET4 and an ObjectSolidElement per HEX8
mixed = FEMmodel()
mixed.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 1, 1], elementType='Tet4')
part = FEMmodel()
part.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 1, 1], elementType='Hex8', transformation=exu.HT(translation=[1, 0, 0]))
mixed.Merge(part)
SC2 = exu.SystemContainer()
mbs2 = SC2.AddSystem()
[objects2, nodes2] = CreateSolidFEM(mbs2, mixed, material, linearKinematics=True)
Check([mbs2.GetObject(o)['objectType'] for o in objects2] == ['SolidFEM', 'SolidElement', 'SolidElement'], 'an ObjectSolidFEM and two ObjectSolidElement')
try:
    CreateSolidFEM(mbs2, mixed, material, nodeNumbers=nodes2, initialTemperature=20.)
    Check(False, 'the heat equation of a mesh with hexahedra')
except ValueError as error:
    Check('initialTemperature' in str(error) and 'Hex8' in str(error), 'the heat equation refused: ' + str(error))
#activeElement=False is refused where elements become an ObjectSolidFEM, whose elements are always active, and gives
#inactive ObjectSolidElement for a mesh of several types without tetrahedra
for (mesh, name) in [(mixed, 'the tetrahedra of a mixed mesh'), (part, 'a mesh of one type')]:
    try:
        CreateSolidFEM(exu.SystemContainer().AddSystem(), mesh, material, activeElement=False)
        Check(False, 'activeElement=False not refused for ' + name)
    except ValueError as error:
        Check('activeElement' in str(error) and 'ObjectSolidFEM' in str(error), 'activeElement=False refused for ' + name + ': ' + str(error))
mbs3 = exu.SystemContainer().AddSystem()
[objects3, _] = CreateSolidFEM(mbs3, fem, material, activeElement=False)
Check(all(not mbs3.GetObject(o)['activeElement'] for o in objects3), 'inactive ObjectSolidElement of a mesh without tetrahedra')
[M2, K2] = mixed.ComputeMassAndStiffnessMatrices(material)
mass2 = np.tile([0., 1., 0.], len(nodes2)) @ M2 @ np.tile([0., 1., 0.], len(nodes2))
eigenvalues2 = np.linalg.eigvalsh(K2.toarray())
zeroModes2 = int(np.sum(np.abs(eigenvalues2) < 1e-9*np.max(eigenvalues2)))
Check(abs(mass2/(2*density*0.5*b*b) - 1) < 1e-12 and zeroModes2 == 12, 'the matrices of the two parts: mass ' + str(mass2) + ', ' + str(zeroModes2) + ' zero-energy modes')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the surface sets of CreateExtrudedMesh with HEX20: the faces of the node sets
extruded = FEMmodel()
extruded.CreateExtrudedMesh(QuadMeshStrip([[0, 0], [0.2, 0], [0.4, 0]], thickness=0.1, divisions=2, quadratic=True), layers=3, height=0.6,
                            elementType='Hex20')
nQuads = len(extruded.GetSolidElements())//3
surfaceSets = {entry['Name']: len(entry['Faces']) for entry in extruded.surfaceSets}
exu.Print('the surface sets of the extruded HEX20 mesh:', surfaceSets)
Check(surfaceSets['bottom'] == nQuads and surfaceSets['top'] == nQuads
      and np.all(extruded.GetSurfaceSet('bottom')[:, 1] == 0) and np.all(extruded.GetSurfaceSet('top')[:, 1] == 1),
      'the faces of the surface sets bottom and top (S1, S2): ' + str(surfaceSets))

if not testIsActive: #the deflected bar, scaled
    SC.visualizationSettings.bodies.deformationScaleFactor = 20
    SC.visualizationSettings.openGL.light0.shadow = 0.2
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed - uTip[2] #the result of the static solver of Exudyn; the eigenfrequencies through LAPACK differ by 1e-12 between numpy builds
exu.Print('solution of femSolidElementTypesTest=', u)
exu.sys['testResult'] = u
