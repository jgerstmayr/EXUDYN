#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  LoadSurfacePressure on the quadrilateral faces of 4 and 8 nodes of the hexahedra, wedges and pyramids,
#           through MarkerNodesSurface on the nodes of ObjectSolidElement and MarkerSuperElementSurface on the mesh
#           nodes of ObjectSolidFEM, the faces of FEMmodel.GetSolidElementFaceNodes: (1) a block of each type of 2 x 2 x 2
#           cells under a pressure on its face x = L, on symmetry conditions, against the uniaxial stress -p, and the
#           same block of TET10; (2) the pressure on all faces of a single HEX20 and WEDGE15, undistorted and mirrored
#           (negatively oriented, the faces reversed): the forces of the closed surface sum to zero, also their moment,
#           and sum x_k . f_k = -3 p V; distorted and curved: the resultant and the moment vanish; (3) the follower
#           stiffness of the quadrilaterals against the numerical Jacobian of the whole system, on a deformed HEX8, HEX20
#           and WEDGE15 block of Neo-Hooke and on quadrilaterals of the mesh nodes of an ObjectSolidFEM; (4) refused:
#           quadrilaterals with patchType = 1, the faces of two sizes in one array. The result is the number of
#           failed checks plus the displacement of the face x = L of the HEX20 block.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidQuadPressureTest: FAILED: ' + message)
        failed += 1

E, nu, p = 1000., 0.3, 2.
(L, W, H) = (1.2, 0.8, 0.6)

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def ForcesAndJacobian(mbs, numericalJacobian=False, computeLoadsJacobian=1):
    """the generalized forces of the system and its Jacobian by the ODE2 coordinates"""
    solver = exu.MainSolverStatic()
    settings = StaticSettings()
    settings.staticSolver.newton.numericalDifferentiation.doSystemWideDifferentiation = numericalJacobian
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeODE2RHS(mbs)
    forces = np.array(solver.GetSystemResidual())[:n]
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=computeLoadsJacobian)
    jacobian = np.array(solver.GetSystemJacobian())[:n, :n]
    solver.FinalizeSolver(mbs, settings)
    return forces, jacobian

def AddPressure(mbs, fem, faces, nodes, body=None, pressureMode=exu.PressureMode.Reference, pressure=p):
    """a LoadSurfacePressure on the faces [element, face], one marker per face size; MarkerNodesSurface on the nodes,
    or with body MarkerSuperElementSurface on its mesh nodes"""
    for nodesPerFace in [3, 4, 6, 8]:
        rows = fem.GetSolidElementFaceNodes(faces, nodesPerFace=nodesPerFace)
        if len(rows) == 0:
            continue
        if body is None:
            marker = mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=rows))
        else:
            marker = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=rows))
        mbs.AddLoad(LoadSurfacePressure(markerNumber=marker, pressure=pressure, pressureMode=pressureMode))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the block [0, L] x [0, W] x [0, H] under the pressure p on x = L, fixed on the planes x, y, z = 0 in their normal
#direction: the uniaxial stress -p, the face x = L moves by -p L / E, the face y = W by nu p W / E
uHex20 = 0.
for elementType in ['Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5', 'Tet10']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, W, H], divisions=[2, 2, 2], elementType=elementType)
    [body, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu)), linearKinematics=True)
    pressureFaces = fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
    AddPressure(mbs, fem, pressureFaces, nodes, body=body if elementType == 'Tet10' else None)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(3):
        for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    mbs.Assemble()
    mbs.SolveStatic(StaticSettings())
    u = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])
    x = fem.GetNodePositionsAsArray()
    uAnalytic = np.column_stack([-p/E*x[:, 0], nu*p/E*x[:, 1], nu*p/E*x[:, 2]])
    error = np.max(np.abs(u - uAnalytic))
    exu.Print(elementType + ': the faces x = L', len(pressureFaces), ', the largest error against the uniaxial stress', error)
    Check(error < 1e-13, elementType + ': the uniaxial stress, error ' + str(error))
    if elementType == 'Hex20':
        uHex20 = u[fem.GetNodeAtPoint([L, W, H])][0]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the pressure on all faces of a single element: a closed surface
hex20 = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], dtype=float)
hex20Edges = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]]
wedge15 = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1]], dtype=float)
wedge15Edges = [[0, 1], [1, 2], [2, 0], [3, 4], [4, 5], [5, 3], [0, 3], [1, 4], [2, 5]]
def SingleElement(elementType, mirrored=False, distortion=0.):
    """a single element of the unit cube (HEX20) or of half of it (WEDGE15), the mid nodes in the middle of the
    edges; mirrored at z = 0, negatively oriented; distorted: all nodes moved randomly"""
    (corners, edges) = (hex20, hex20Edges) if elementType == 'Hex20' else (wedge15, wedge15Edges)
    positions = np.vstack([corners, [0.5*(corners[a] + corners[b]) for (a, b) in edges]])
    if mirrored:
        positions[:, 2] *= -1
    positions += distortion*np.random.default_rng(3).standard_normal(positions.shape)
    fem = FEMmodel()
    fem.nodes['Position'] = positions
    fem.elements = [{'Name': 'single', elementType: [list(range(len(positions)))]}]
    return fem

for elementType in ['Hex20', 'Wedge15']:
    volume = 1. if elementType == 'Hex20' else 0.5
    for (mirrored, distortion) in [(False, 0.), (True, 0.), (False, 0.08), (True, 0.08)]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        fem = SingleElement(elementType, mirrored, distortion)
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(x))) for x in fem.GetNodePositionsAsArray()] #the nodes alone: ObjectSolidElement refuses the mirrored element
        nFaces = 6 if elementType == 'Hex20' else 5
        AddPressure(mbs, fem, [[0, face] for face in range(nFaces)], nodes)
        mbs.Assemble()
        f = ForcesAndJacobian(mbs)[0].reshape(-1, 3)
        x = fem.GetNodePositionsAsArray()
        resultant = np.max(np.abs(np.sum(f, axis=0)))
        moment = np.max(np.abs(np.sum(np.cross(x, f), axis=0)))
        work = np.sum(x*f)
        exu.Print(elementType + (' mirrored' if mirrored else '') + (' distorted' if distortion else '') + ': the resultant',
                  resultant, ', the moment', moment, ', sum x.f =', work)
        Check(resultant < 1e-13 and moment < 1e-13, elementType + ': the closed surface, resultant ' + str(resultant) + ', moment ' + str(moment))
        if distortion == 0.:
            Check(abs(work + 3*p*volume) < 1e-13, elementType + ': sum x.f = ' + str(work) + ' instead of ' + str(-3*p*volume))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the follower stiffness at a deformed state against the numerical Jacobian of the whole system
def Deformed(elementType, numericalJacobian=False, computeLoadsJacobian=1):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, W, H], divisions=[2, 1, 1], elementType=elementType)
    material = mbs.AddMaterial(MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu))
    [body, nodes] = CreateSolidFEM(mbs, fem, material)
    faces = np.vstack([fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])),
                       fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, H], [0, 0, 1]))])
    if elementType == 'Tet4': #quadrilaterals of the mesh nodes on the top face z = H, which the tetrahedra split
        top = [fem.GetNodeAtPoint(point) for point in [[0, 0, H], [L/2, 0, H], [L/2, W, H], [0, W, H], [L, 0, H], [L, W, H]]]
        mTop = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=[[top[0], top[1], top[2], top[3]], [top[1], top[4], top[5], top[2]]]))
        mbs.AddLoad(LoadSurfacePressure(markerNumber=mTop, pressure=50*p, pressureMode=exu.PressureMode.Follower))
    else:
        AddPressure(mbs, fem, faces, nodes, pressureMode=exu.PressureMode.Follower, pressure=50*p)
    rng = np.random.default_rng(1)
    for n in nodes:
        mbs.SetNodeParameter(n, 'initialCoordinates', list(0.03*rng.standard_normal(3)))
    mbs.Assemble()
    return ForcesAndJacobian(mbs, numericalJacobian, computeLoadsJacobian)[1]

for elementType in ['Hex8', 'Hex20', 'Wedge15', 'Tet4']:
    jacobian = Deformed(elementType)
    stiffness = jacobian - Deformed(elementType, computeLoadsJacobian=0) #the follower stiffness of the pressure
    difference = np.max(np.abs(jacobian - Deformed(elementType, numericalJacobian=True)))/np.max(np.abs(stiffness))
    exu.Print(elementType + ': the follower stiffness, relative to the Jacobian', np.max(np.abs(stiffness))/np.max(np.abs(jacobian)),
              ', the analytic Jacobian against the numerical one, relative to the follower stiffness', difference)
    Check(np.max(np.abs(stiffness)) > 1e-2*np.max(np.abs(jacobian)) and difference < 1e-5,
          elementType + ': the follower stiffness against the numerical Jacobian: ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) refused: quadrilaterals as smooth triangles, faces of two sizes in one array
printToConsole = exu.config.printToConsole
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, W, H], divisions=[1, 1, 1], elementType='Tet4')
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[body, nodes] = CreateSolidFEM(mbs, fem, MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu))
mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=body, faces=[[0, 1, 3, 2]], patchType=1))
exu.config.printToConsole = False
try:
    mbs.Assemble()
    refused = False
except exu.ExudynError:
    refused = True
exu.config.printToConsole = printToConsole
Check(refused, 'quadrilaterals with patchType = 1 are refused')

fem = FEMmodel()
fem.CreateBlockMesh(size=[L, W, H], divisions=[1, 1, 1], elementType='Wedge6')
try:
    fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(np.arange(len(fem.nodes['Position']))))
    refused = False
except ValueError:
    refused = True
Check(refused, 'the faces of two sizes without nodesPerFace are refused')

exu.Print('solidQuadPressureTest: failed checks:', failed, ', the displacement of the face x = L of HEX20', uHex20)
exu.sys['testResult'] = failed + uHex20 #-0.0024
exu.Print('solution of solidQuadPressureTest=', exu.sys['testResult'])
