#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Hurty-Craig-Bampton modes with interfaces that share nodes: a cantilever of square cross section, clamped
#           at its first face, has two interfaces at its free end, the end face and a strip of the top face next to
#           it, which share the nodes of their common edge. With RBE3 the shared nodes enter the averages of both
#           interfaces; the static modes fulfil the constraints of every interface, and the reduced body
#           (ObjectFFRFreducedOrder) under a force on each interface is compared with the full mesh of tetrahedra
#           (ObjectSolidFEM) with the same forces on MarkerSuperElementRigid of the same nodes. The rigid interfaces of
#           RBE2 cannot share a node, which would follow two rigid motions: a ValueError names the interfaces and
#           the nodes.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
(L, h, E, nu, rho) = (1., 0.2, 1e7, 0.3, 1000.)
divisions = [10, 2, 2]
nEigenModes = 12
forceEnd = [0, 0, 20.]   #on the end face, bends the beam about y
forceTop = [0, 0, -40.]  #on the strip of the top face, normal to it
material = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)

fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=divisions, elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(material)
positions = fem.nodes['Position']

def FaceNodes(rectangle):
    """the mesh nodes in the rectangle [xmin, xmax, ymin, ymax, zmin, zmax] and their weights from the surface areas"""
    tol = 1e-6
    inside = np.all((positions >= np.array(rectangle[0::2]) - tol) & (positions <= np.array(rectangle[1::2]) + tol), axis=1)
    nodes = list(np.nonzero(inside)[0])
    return nodes, list(fem.GetNodeWeightsFromSurfaceAreas(nodes))

faces = [FaceNodes([0, 0, -h/2, h/2, -h/2, h/2]),          #clamped
         FaceNodes([L, L, -h/2, h/2, -h/2, h/2]),          #the end face
         FaceNodes([L - 0.2, L, -h/2, h/2, h/2, h/2])]     #the strip of the top face, with the upper edge of the end face
shared = sorted(set(faces[1][0]) & set(faces[2][0]))
exu.Print('nodes shared by the end face and the strip:', len(shared))

testResult = 0.

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#RBE2: a shared node cannot follow two rigid motions
try:
    fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(f[0], f[1]) for f in faces], nEigenModes=0, useSparseSolver=True,
                                      computationMode=HCBstaticModeSelection.RBE2)
    exu.Print('ERROR: RBE2 accepted interfaces that share nodes')
except ValueError as error:
    exu.Print('RBE2:', str(error)[:150], '...')
    testResult += float('share' in str(error) and '[1, 2]' in str(error))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#RBE3: the static modes fulfil the averages of every interface
fem.ComputeHurtyCraigBamptonModes(interfaces=[fem.GetInterface(f[0], f[1]) for f in faces], nEigenModes=nEigenModes, useSparseSolver=True,
                                  computationMode=HCBstaticModeSelection.RBE3)
modes = fem.modeBasis['matrix']
exu.Print('modes:', modes.shape[1], ', lowest eigen frequencies (Hz):', np.round(fem.GetEigenFrequenciesHz()[:3], 3))

p0 = [sum(w*positions[node] for (node, w) in zip(nodes, weights)) for (nodes, weights) in faces]
def Constraints(k):
    """the six rows of RBE3 of interface k in each mode: the weighted mean displacement, the weighted moment of the
    displacements about the mid point"""
    (nodes, weights) = faces[k]
    return sum(w*np.vstack((np.eye(3), Skew(positions[node] - p0[k]))) @ modes[3*node:3*node + 3, :]
               for (node, w) in zip(nodes, weights))

#the 12 static modes are those of the interfaces 1 and 2, six each: the rows of the constraints of the other
#interfaces are zero, and a translation of an interface moves its mean along one axis only, without its moment
constraintError = 0.
for k in range(3):
    C = Constraints(k)[:, :12]/np.amax(np.abs(modes[:, :12]), axis=0)
    for j in range(12):
        if k != 1 + j//6:
            constraintError = max(constraintError, np.amax(np.abs(C[:, j])))
        elif j % 6 < 3:
            constraintError = max(constraintError, np.amax(np.abs(np.delete(C[:, j], j % 6))))
exu.Print('the rows of the constraints that are zero in the static modes, largest value:', constraintError)
testResult += float(constraintError < 1e-10)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Static(reduced):
    """the displacement of the markers of the end face and the strip under the forces, static"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if reduced:
        cms = ObjectFFRFreducedOrderInterface(fem)
        oBody = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0])['oFFRFreducedOrder']
        mode = exu.MarkerRotationMode.Alternative
    else:
        [oBody, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(material))
        mode = exu.MarkerRotationMode.BestFit
    markers = [mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=nodes, weightingFactors=weights,
                                                     rotationMode=mode)) for (nodes, weights) in faces]
    oGround = mbs.AddObject(ObjectGround())
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, markers[0]], constrainedAxes=[1]*6,
                               visualization=VGenericJoint(axesRadius=0.01, axesLength=0.05)))
    mbs.AddLoad(LoadForceVector(markerNumber=markers[1], loadVector=forceEnd))
    mbs.AddLoad(LoadForceVector(markerNumber=markers[2], loadVector=forceTop))
    mbs.Assemble()
    initial = [mbs.GetMarkerOutput(m, exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Initial) for m in markers[1:]]
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.solution.file.write = False
    mbs.SolveStatic(settings)
    return [mbs.GetMarkerOutput(m, exu.OutputVariableType.Position) - p for (m, p) in zip(markers[1:], initial)]

[uEnd, uTop] = Static(reduced=True)
[uEndFull, uTopFull] = Static(reduced=False)
exu.Print('displacement of the end face, reduced:', uEnd, ', full mesh:', uEndFull)
exu.Print('displacement of the strip,    reduced:', uTop, ', full mesh:', uTopFull)
difference = max(cMath.norm(uEnd - uEndFull)/cMath.norm(uEndFull), cMath.norm(uTop - uTopFull)/cMath.norm(uTopFull))
exu.Print('largest relative difference of the reduced body to the full mesh:', difference)
testResult += float(difference < 0.02) + uEnd[2] + uTop[2]

exu.Print('solution of interfaceSharedNodesTest=', testResult)
exu.sys['testResult'] = testResult
