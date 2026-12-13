#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  LoadSurfacePressure on a MarkerSuperElementSurface of ObjectSolidFEM, a unit cube of TET10 and Neo-Hooke:
#           (1) at the reference state the resultant of the pressure on the face z = 1 is -p in z, in both modes;
#           (2) at a deformed state Reference keeps the forces of the reference faces and adds nothing to the Jacobian,
#           while Follower changes the forces, and its analytic Jacobian agrees with the numerical Jacobian of the
#           whole system; (3) the static solve with numberOfLoadSteps = 4: the parameter pressure is scaled by the
#           load factor, the loadUserFunction is not; GetLoadValues gives the pressure; (4) refused at Assemble:
#           BodyFixed on ObjectSolidFEM, a marker that is not a surface, and Follower on an ObjectFFRFreducedOrder,
#           which takes BodyFixed only. The result
#           is the number of failed checks plus the final displacement of the face under the user function.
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
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface
from exudyn.FEM.nonlinear import CreateSolidFEM

printToConsole = exu.config.printToConsole #restored after each refusal, whose message is not printed
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('loadSurfacePressureTest: FAILED: ' + message)
        failed += 1

E, nu, p = 1000., 0.3, 2.

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def TopFaces(fem):
    """the faces z = 1 as rows of mesh nodes"""
    return fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))

def Cube(pressureMode, linearKinematics=False, initialDeformation=0., loadUserFunction=0, symmetry=False):
    """the unit cube of TET10 under the pressure p on its face z = 1; with symmetry fixed on the planes x, y, z = 0"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu) if linearKinematics else MaterialSolidNeoHooke(youngsModulus=E, poissonsRatio=nu)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet10')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(material), linearKinematics=linearKinematics)
    mTop = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=TopFaces(fem)))
    load = mbs.AddLoad(LoadSurfacePressure(markerNumber=mTop, pressure=p, pressureMode=pressureMode, loadUserFunction=loadUserFunction))
    if initialDeformation != 0: #a deformed mesh
        rng = np.random.default_rng(1)
        for n in nodes:
            mbs.SetNodeParameter(n, 'initialCoordinates', list(initialDeformation*rng.standard_normal(3)))
    if symmetry:
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for k in range(3):
            for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    mbs.Assemble()
    return SC, mbs, fem, nodes, load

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

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the resultant at the reference state, where the elastic forces vanish
for mode in [exu.PressureMode.Reference, exu.PressureMode.Follower]:
    SC, mbs, fem, nodes, load = Cube(mode)
    resultant = np.sum(ForcesAndJacobian(mbs)[0].reshape(-1, 3), axis=0)
    exu.Print(str(mode) + ': the resultant at the reference state', resultant)
    Check(np.max(np.abs(resultant - [0, 0, -p])) < 1e-13, 'the resultant, ' + str(mode) + ': ' + str(resultant))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) at a deformed state: the forces of the modes, the Jacobian of the load against the numerical one
def Deformed(mode, **arguments):
    return ForcesAndJacobian(Cube(mode, initialDeformation=0.03)[1], **arguments)

(forcesReference, jacobianReference) = Deformed(exu.PressureMode.Reference)
jacobianReferenceNoLoads = Deformed(exu.PressureMode.Reference, computeLoadsJacobian=0)[1]
(forcesFollower, jacobianFollower) = Deformed(exu.PressureMode.Follower)
jacobianNoLoads = Deformed(exu.PressureMode.Follower, computeLoadsJacobian=0)[1]
jacobianNumerical = Deformed(exu.PressureMode.Follower, numericalJacobian=True)[1]
scale = np.max(np.abs(jacobianNumerical))
differenceNumerical = np.max(np.abs(jacobianFollower - jacobianNumerical))/scale
followerStiffness = np.max(np.abs(jacobianFollower - jacobianNoLoads))/scale
differenceReference = np.max(np.abs(jacobianReference - jacobianReferenceNoLoads))
differenceForces = np.max(np.abs(forcesFollower - forcesReference))/p
exu.Print('deformed: the forces of Follower against Reference', differenceForces, ', the follower stiffness', followerStiffness,
          ', against the numerical Jacobian', differenceNumerical, ', the Jacobian of Reference', differenceReference)
Check(differenceForces > 1e-3, 'Follower changes the forces: ' + str(differenceForces))
Check(followerStiffness > 1e-4 and differenceNumerical < 1e-7, 'the follower stiffness against the numerical Jacobian: ' + str(differenceNumerical))
Check(differenceReference == 0, 'Reference adds nothing to the Jacobian: ' + str(differenceReference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the load factor of the static solve on the parameter, not on the user function; the face moves by -p/E
def Steps(loadUserFunction):
    SC, mbs, fem, nodes, load = Cube(exu.PressureMode.Reference, linearKinematics=True, loadUserFunction=loadUserFunction, symmetry=True)
    sensor = mbs.AddSensor(SensorNode(nodeNumber=nodes[fem.GetNodeAtPoint([1, 1, 1])], outputVariableType=exu.OutputVariableType.Displacement,
                                      storeInternal=True, writeToFile=False))
    mbs.Assemble()
    settings = StaticSettings()
    settings.staticSolver.numberOfLoadSteps = 4
    settings.solution.sensors.writePeriod = 0 #every load step
    mbs.SolveStatic(settings)
    return mbs.GetSensorStoredData(sensor)[:, 3], mbs.GetLoadValues(load)

(uParameter, valueParameter) = Steps(0)
(uUser, valueUser) = Steps(lambda mbs, t, load, pressure: 1.5*pressure)
exu.Print('the face in the load steps, parameter:', uParameter, ', user function:', uUser, ', load values', valueParameter, valueUser)
Check(np.max(np.abs(uParameter[-4:] - [-p/E*0.25*(i + 1) for i in range(4)])) < 1e-12, 'the load factor on the parameter: ' + str(uParameter))
Check(np.max(np.abs(uUser[-4:] + 1.5*p/E)) < 1e-12, 'no load factor on the user function: ' + str(uUser))
Check(valueParameter == p and valueUser == 1.5*p, 'GetLoadValues: ' + str([valueParameter, valueUser]))
result = uUser[-1]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) refused at Assemble, with a message naming the load type
def Refused(build, name):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    build(mbs)
    refused = False
    exu.config.printToConsole = False #the message of the refusal
    try:
        mbs.Assemble()
    except exu.ExudynError as error:
        refused = 'SurfacePressure' in str(error)
    exu.config.printToConsole = printToConsole
    Check(refused, 'refused: ' + name)

def SolidFEM(mbs, pressureMode, surface=True):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet4')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=nu)))
    if surface:
        marker = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=TopFaces(fem)))
    else:
        marker = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[0]))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=marker, pressure=p, pressureMode=pressureMode))

def FFRFreducedOrder(mbs):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet4')
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=E, poissonsRatio=nu))
    fem.ComputeEigenmodes(2, excludeRigidBodyModes=6)
    reduced = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
    marker = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=reduced['oFFRFreducedOrder'], faces=TopFaces(fem)))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=marker, pressure=p, pressureMode=exu.PressureMode.Follower))

Refused(lambda mbs: SolidFEM(mbs, exu.PressureMode.BodyFixed), 'BodyFixed on ObjectSolidFEM')
Refused(lambda mbs: SolidFEM(mbs, exu.PressureMode.Reference, surface=False), 'a marker that is not a surface')
Refused(FFRFreducedOrder, 'ObjectFFRFreducedOrder')

exu.Print('loadSurfacePressureTest: failed checks =', failed)
result += failed
exu.Print('solution of loadSurfacePressureTest=', result)
exu.sys['testResult'] = result
