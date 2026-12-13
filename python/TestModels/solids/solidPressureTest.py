#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A surface pressure on the nodes of single ObjectSolidTetrahedron by LoadSurfacePressure on a
#           MarkerNodesSurface, whose nodeNumbers and faces are the lists of the FEMmodel as they are. (1) A unit cube
#           of 2 x 2 x 2 cells of TET4 and of TET10, linearKinematics, on symmetry conditions, a pressure on the face
#           z = 1: the stress -p in z everywhere and the displacement -p/E, exactly. (2) The static solver ramps the
#           pressure with its load factor. (3) The same cube as an ObjectSolidFEM, the pressure on its nodes: the same
#           displacement. (4) A free cube of Neo-Hooke under a pressure on all six faces, nonlinear: with Follower the
#           Cauchy stress is -p, on the reference faces it is -p/lambda^2. (5) The analytic follower stiffness against
#           the numerical Jacobian of the system, a deformed TET10 with three pressures on three faces; the same
#           pressure on its four curved faces, a closed surface, gives forces and moments summing to zero. (6) Refused:
#           a face of 5 nodes, an index outside nodeNumbers, a node with rotations, BodyFixed, the surface of a contact.
#           The result is the number of failed checks plus the displacement of (1).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the cube under pressure
printToConsole = exu.config.printToConsole #restored after each refusal, whose message is not printed

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidPressureTest: FAILED: ' + message)
        failed += 1

E, nu, p = 1000., 0.3, 2.
tet10Faces = [[0, 2, 1, 6, 5, 4], [0, 1, 3, 4, 8, 7], [1, 2, 3, 5, 9, 8], [0, 3, 2, 7, 9, 6]] #the local faces of Abaqus C3D10, outward

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Cube(meshOrder, useMesh=False, material=None, linearKinematics=True, allFaces=False, pressureMode=exu.PressureMode.Reference, pressure=p):
    """the unit cube of 2 x 2 x 2 cells; single tetrahedra or, with useMesh, an ObjectSolidFEM; the pressure on the
    faces of its nodes; on symmetry conditions with the pressure on z = 1, or free (3-2-1) with the pressure on all faces"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    if material is None:
        material = MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu)
    nMaterial = mbs.AddMaterial(material)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    positions = fem.GetNodePositionsAsArray()
    if useMesh:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=linearKinematics)
    else:
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(x))) for x in positions]
        for element in fem.GetSolidElements():
            mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=[nodes[i] for i in element], materialNumber=nMaterial,
                                                 linearKinematics=linearKinematics))
    planes = [([0, 0, 1], [0, 0, 1])] if not allFaces else [(list(v*np.eye(3)[c]), list(np.eye(3)[c])) for c in range(3) for v in [0, 1]]
    faces = np.vstack([fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane(*plane))) for plane in planes])
    mSurface = mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=faces))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=mSurface, pressure=pressure, pressureMode=pressureMode))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    def Fix(i, k):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    if not allFaces: #symmetry conditions
        for k in range(3):
            for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
                Fix(i, k)
    else: #3-2-1, no reaction for a self-equilibrated pressure
        node = lambda x: int(np.argmin(np.linalg.norm(positions - np.array(x), axis=1)))
        for k in range(3): Fix(node([0, 0, 0]), k)
        for k in [1, 2]: Fix(node([1, 0, 0]), k)
        Fix(node([0, 1, 0]), 2)
    corner = nodes[int(np.argmin(np.linalg.norm(positions - np.array([1, 1, 1]), axis=1)))]
    mbs.Assemble()
    return SC, mbs, corner, [o for o in range(mbs.systemData.NumberOfObjects()) if mbs.GetObject(o)['objectType'] == 'SolidTetrahedron']

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) uniaxial stress under the pressure on z = 1
result = 0
for meshOrder in [1, 2]:
    SC, mbs, corner, tets = Cube(meshOrder)
    mbs.SolveStatic(StaticSettings())
    u = mbs.GetNodeOutput(corner, exu.OutputVariableType.Displacement)
    exu.Print('TET' + str(4 if meshOrder == 1 else 10) + ': displacement of the corner', u)
    Check(abs(u[2] + p/E) < 1e-12 and abs(u[0] - nu*p/E) < 1e-12 and abs(u[1] - nu*p/E) < 1e-12,
          'the displacement of the corner, mesh order ' + str(meshOrder) + ': ' + str(u))
    stressError = max(np.max(np.abs(np.array(mbs.GetObjectOutputBody(o, exu.OutputVariableType.StressLocal, [0.25, 0.25, 0.25])[:6])
                                    - np.array([0, 0, -p, 0, 0, 0]))) for o in tets)
    Check(stressError < 1e-10, 'the stress -p in z, mesh order ' + str(meshOrder) + ': ' + str(stressError))
    if meshOrder == 1:
        result = u[2]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the static solver ramps the pressure with its load factor
SC, mbs, corner, tets = Cube(1)
sCorner = mbs.AddSensor(SensorNode(nodeNumber=corner, outputVariableType=exu.OutputVariableType.Displacement, storeInternal=True))
mbs.Assemble()
settings = StaticSettings()
settings.staticSolver.numberOfLoadSteps = 4
settings.solution.sensors.writePeriod = 0
mbs.SolveStatic(settings)
values = mbs.GetSensorStoredData(sCorner)
ramp = values[1:, 3]/(-p/E)
exu.Print('the displacement over the load steps, divided by the final one:', ramp)
Check(np.max(np.abs(ramp - np.array([0.25, 0.5, 0.75, 1.]))) < 1e-10, 'the ramp of the load factor: ' + str(ramp))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) ObjectSolidFEM, the pressure on its nodes
for meshOrder in [1, 2]:
    SC, mbs, corner, tets = Cube(meshOrder, useMesh=True)
    mbs.SolveStatic(StaticSettings())
    u = mbs.GetNodeOutput(corner, exu.OutputVariableType.Displacement)
    Check(abs(u[2] + p/E) < 1e-12 and abs(u[0] - nu*p/E) < 1e-12, 'the mesh with the pressure on its nodes, mesh order ' + str(meshOrder) + ': ' + str(u))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a free cube of Neo-Hooke under a pressure on all faces: follower against reference faces
pLarge = 100.
for meshOrder in [1, 2]:
    for follower in [True, False]:
        SC, mbs, corner, tets = Cube(meshOrder, material=MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu), linearKinematics=False,
                                     allFaces=True, pressureMode=exu.PressureMode.Follower if follower else exu.PressureMode.Reference,
                                     pressure=pLarge)
        settings = StaticSettings()
        settings.staticSolver.numberOfLoadSteps = 4
        mbs.SolveStatic(settings)
        stretch = 1 + mbs.GetNodeOutput(corner, exu.OutputVariableType.Displacement)[0]
        expected = -pLarge if follower else -pLarge/stretch**2
        stress = np.array([mbs.GetObjectOutputBody(o, exu.OutputVariableType.Stress, [0.25, 0.25, 0.25])[:6] for o in tets])
        error = np.max(np.abs(stress - np.array([expected]*3 + [0]*3)))/pLarge
        exu.Print('Neo-Hooke, mesh order', meshOrder, ', follower', follower, ': stretch', stretch, ', Cauchy stress', stress[0, 0],
                  ', expected', expected)
        Check(error < 1e-8, 'the Cauchy stress under the pressure on all faces, mesh order ' + str(meshOrder) + ', follower '
              + str(follower) + ': ' + str(error))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the analytic follower stiffness against the numerical Jacobian of the system, a deformed TET10 with a pressure
#on three faces
corners = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float)
X = list(corners) + [0.5*(corners[a] + corners[b]) for (a, b) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]]
U = 0.05*np.random.default_rng(1).standard_normal((10, 3))

def Tetrahedron(mbs, activeElement=True):
    nMaterial = mbs.AddMaterial(MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu))
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(X[i]), initialCoordinates=list(U[i]))) for i in range(10)]
    mbs.AddObject(ObjectSolidTetrahedron(nodeNumbers=nodes, materialNumber=nMaterial, activeElement=activeElement))
    return nodes

def Jacobian(numericalJacobian):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = Tetrahedron(mbs)
    for (face, pressure) in [(0, 30.), (2, -20.), (3, 50.)]:
        mFace = mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=[tet10Faces[face]]))
        mbs.AddLoad(LoadSurfacePressure(markerNumber=mFace, pressure=pressure, pressureMode=exu.PressureMode.Follower))
    mbs.Assemble()
    solver = exu.MainSolverStatic()
    settings = StaticSettings()
    settings.staticSolver.newton.numericalDifferentiation.doSystemWideDifferentiation = numericalJacobian
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=1)
    return np.array(solver.GetSystemJacobian())[:n, :n]

numericalJacobian = Jacobian(True)
difference = np.max(np.abs(Jacobian(False) - numericalJacobian))/np.max(np.abs(numericalJacobian))
exu.Print('the Jacobian with the follower pressure against the numerical one:', difference)
Check(difference < 1e-6, 'the follower stiffness against the numerical Jacobian: ' + str(difference))

#the same element, inactive, the same pressure on all four curved faces: a closed surface, the forces and their
#moments sum to zero
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nodes = Tetrahedron(mbs, activeElement=False)
mbs.AddLoad(LoadSurfacePressure(markerNumber=mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=tet10Faces)), pressure=30.,
                                pressureMode=exu.PressureMode.Follower))
mbs.Assemble()
solver = exu.MainSolverStatic()
solver.InitializeSolver(mbs, StaticSettings())
solver.ComputeODE2RHS(mbs)
forces = np.array(solver.GetSystemResidual())[:30].reshape(10, 3)
x = np.array(X) + U
closed = max(np.max(np.abs(forces.sum(axis=0))), np.max(np.abs(np.cross(x, forces).sum(axis=0))))/np.max(np.abs(forces))
exu.Print('the forces and moments of the pressure on the closed, curved surface:', closed)
Check(closed < 1e-12, 'the pressure on a closed curved surface sums to zero: ' + str(closed))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) refused at Assemble: a face of 5 nodes, an index outside nodeNumbers, a node with rotations, BodyFixed
def Refused(faces, rigidNode=False, pressureMode=exu.PressureMode.Reference):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=x)) for x in [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]]
    if rigidNode:
        nodes[3] = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, 0, 1] + list(eulerParameters0)))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=faces)), pressure=p,
                                    pressureMode=pressureMode))
    refused = False
    exu.config.printToConsole = False #the message of the refusal
    try:
        mbs.Assemble()
    except exu.ExudynError as error:
        refused = 'NodesSurface' in str(error) or 'SurfacePressure' in str(error)
    exu.config.printToConsole = printToConsole
    Check(refused, 'refused: faces ' + str(faces) + ', rigid node ' + str(rigidNode) + ', ' + str(pressureMode))

Refused([[0, 1, 2, 3, 0]])
Refused([[0, 2, 4]])
Refused([[0, 1, 3]], rigidNode=True)
Refused([[0, 2, 1]], pressureMode=exu.PressureMode.BodyFixed)

#no surface for the contacts: the evaluation of a patch is refused with a message naming the marker
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nodes = [mbs.AddNode(NodePoint(referenceCoordinates=x)) for x in [[0, 0, 0], [1, 0, 0], [0, 1, 0]]]
mNodes = mbs.AddMarker(MarkerNodesSurface(nodeNumbers=nodes, faces=[[0, 1, 2]]))
mbs.Assemble()
refused = False
exu.config.printToConsole = False
try:
    mbs.GetMarkerSurfaceOutput(mNodes, patch=0, u=0.5, v=0.5)
except exu.ExudynError as error:
    refused = 'MarkerNodesSurface' in str(error)
exu.config.printToConsole = printToConsole
Check(refused, 'no surface for the contacts')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if not testIsActive: #run alone: the free cube of Neo-Hooke under the follower pressure, a larger pressure
    SC, mbs, corner, tets = Cube(2, material=MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu), linearKinematics=False,
                                 allFaces=True, pressureMode=exu.PressureMode.Follower, pressure=300.)
    settings = StaticSettings()
    settings.staticSolver.numberOfLoadSteps = 10
    settings.solution.storeInternal = True #for the SolutionViewer
    settings.solution.file.writePeriod = 0
    mbs.SolveStatic(settings)
    mbs.SolutionViewer()

exu.Print('solidPressureTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('solidPressureTest result =', exu.sys['testResult'])
