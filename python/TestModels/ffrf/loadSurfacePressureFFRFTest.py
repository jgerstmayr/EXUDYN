#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  LoadSurfacePressure with pressureMode = BodyFixed on the floating frame bodies: a free block of TET10, spinning
#           about z, under a pressure on its face y = h/2, whose force turns with the block and drives its center of
#           mass on the curve (a/w)*(t - sin(w*t)/w, -(1 - cos(w*t))/w) of a rigid body; as ObjectFFRFreducedOrder and
#           ObjectFFRF with BodyFixed against ObjectSolidFEM with Follower on the same mesh: (1) at a rotated state the
#           resultant of the pressure turns with the frame, and the Jacobian of the load, by numerical differentiation
#           of the load, agrees with the numerical Jacobian of the whole system; (2) the dynamics of the three bodies
#           against the rigid curve, to the order of the deformation and of the time integration; (3) refused at
#           Assemble: Reference and Follower on both floating frame bodies. The result is the number of failed checks
#           plus the final position of the center of mass of ObjectFFRFreducedOrder in x.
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
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, ObjectFFRFinterface
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn.cMath import sin, cos, norm

testIsActive = exu.sys.get('testIsActive', False)
printToConsole = exu.config.printToConsole #restored after each refusal, whose message is not printed
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('loadSurfacePressureFFRFTest: FAILED: ' + message)
        failed += 1

L, h, b = 1., 0.2, 0.4          #the block in x, y, z, centered at the origin
rho, E, nu = 1000., 1e7, 0.3
p = 2000.                       #on the face y = h/2: the force p*L*b in -y of the body
omega = np.pi                   #the angular velocity about z
mass = rho*L*h*b
a0 = p*L*b/mass                 #the acceleration of the center of mass
tEnd, stepSize = 1., 5e-3

def Mesh():
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, b], divisions=[4, 1, 2], elementType='Tet10', transformation=exu.HT(translation=[-0.5*L, -0.5*h, -0.5*b]))
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    fem.ComputeEigenmodes(8, excludeRigidBodyModes=6)
    return fem

def Faces(fem):
    """the faces y = h/2 as rows of mesh nodes"""
    return fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0.5*h, 0], [0, 1, 0])))

def RigidCenter(t):
    """the center of mass of the rigid block under the force turning with it"""
    return a0/omega*np.array([t - sin(omega*t)/omega, -(1 - cos(omega*t))/omega, 0])

def Body(mbs, fem, kind, pressureMode):
    """the block as kind = 'reduced', 'FFRF' or 'solid', spinning about z, with the pressure in pressureMode; returns the
    load and a function of the center of mass at the current state"""
    if kind == 'reduced':
        body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, initialAngularVelocity=[0, 0, omega])
        objectNumber, frameNode = body['oFFRFreducedOrder'], body['nRigidBody']
    elif kind == 'FFRF':
        body = ObjectFFRFinterface(fem)
        body.AddObjectFFRF(exu, mbs, initialAngularVelocity=[0, 0, omega])
        objectNumber, frameNode = body.oFFRF, body.nRigidBody
    else:
        [objectNumber, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)))
        for node, position in zip(nodes, fem.GetNodePositionsAsArray()):
            mbs.SetNodeParameter(node, 'initialVelocities', list(np.cross([0, 0, omega], position)))
    marker = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=objectNumber, faces=Faces(fem)))
    load = mbs.AddLoad(LoadSurfacePressure(markerNumber=marker, pressure=p, pressureMode=pressureMode))
    if kind == 'solid':
        weights = np.asarray(fem.GetMassMatrix().sum(axis=0)).flatten()[::3]/mass #the center of mass of the consistent masses
        return load, lambda: weights @ np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Position) for n in nodes])
    #the floating frame of the free-free modes is the center of mass
    return load, lambda: np.array(mbs.GetNodeOutput(frameNode, exu.OutputVariableType.Position))

def System(kind, pressureMode):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    load, Center = Body(mbs, Mesh(), kind, pressureMode)
    mbs.Assemble()
    return SC, mbs, load, Center

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) at the frame turned by 30 degrees about z: the resultant turns with it; the Jacobian of the load against the numerical
#    Jacobian of the system
def ForcesAndJacobian(mbs, numericalJacobian=False, computeLoadsJacobian=1):
    solver = exu.MainSolverStatic()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.numericalDifferentiation.doSystemWideDifferentiation = numericalJacobian
    solver.InitializeSolver(mbs, settings)
    n = mbs.systemData.ODE2Size()
    solver.ComputeODE2RHS(mbs)
    forces = np.array(solver.GetSystemResidual())[:n]
    solver.ComputeJacobianODE2RHS(mbs, scalarFactor_ODE2=1, scalarFactor_ODE2_t=0, scalarFactor_ODE1=0, computeLoadsJacobian=computeLoadsJacobian)
    jacobian = np.array(solver.GetSystemJacobian())[:n, :n]
    solver.FinalizeSolver(mbs, settings)
    return forces, jacobian

angle = np.pi/6
for kind in ['reduced', 'FFRF']:
    def Rotated(**arguments):
        SC, mbs, load, Center = System(kind, exu.PressureMode.BodyFixed)
        q = mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Initial)
        q[3:7] = [cos(0.5*angle) - 1, 0, 0, sin(0.5*angle)] #the Euler parameters of the frame, relative to (1,0,0,0)
        mbs.systemData.SetODE2Coordinates(q, exu.ConfigurationType.Initial)
        mbs.systemData.SetODE2Coordinates_t(0*q, exu.ConfigurationType.Initial) #no velocity terms in the forces
        return ForcesAndJacobian(mbs, **arguments)
    (forces, jacobian) = Rotated()
    jacobianNoLoads = Rotated(computeLoadsJacobian=0)[1]
    jacobianNumerical = Rotated(numericalJacobian=True)[1]
    resultant = forces[0:3] #the forces on the frame position: the resultant of the pressure
    expected = p*L*b*np.array([sin(angle), -cos(angle), 0])
    scale = np.max(np.abs(jacobianNumerical))
    frameStiffness = np.max(np.abs(jacobian - jacobianNoLoads))/scale
    differenceNumerical = np.max(np.abs(jacobian - jacobianNumerical))/scale
    exu.Print(kind + ': the resultant', resultant, ', the frame stiffness', frameStiffness, ', against the numerical Jacobian', differenceNumerical)
    Check(np.max(np.abs(resultant - expected)) < 1e-10*p, kind + ': the resultant turns with the frame: ' + str(resultant))
    Check(frameStiffness > 1e-6 and differenceNumerical < 1e-5, kind + ': the frame stiffness against the numerical Jacobian: '
          + str([frameStiffness, differenceNumerical]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the dynamics: the center of mass against the rigid curve
def Simulate(kind, pressureMode):
    SC, mbs, load, Center = System(kind, pressureMode)
    show = not testIsActive and kind == 'reduced' #the spinning block in the solution viewer when run directly
    settings = exu.SimulationSettings()
    settings.solution.file.write = show
    settings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.computeLoadsJacobian = 1
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveDynamic(settings)
    if show:
        mbs.SolutionViewer()
    return Center()

centers = {}
rigid = RigidCenter(tEnd)
for kind, mode in [('reduced', exu.PressureMode.BodyFixed), ('FFRF', exu.PressureMode.BodyFixed), ('solid', exu.PressureMode.Follower)]:
    centers[kind] = Simulate(kind, mode)
    exu.Print(kind + ': the center of mass at t =', tEnd, centers[kind], ', against the rigid body', centers[kind] - rigid)
for kind in centers:
    Check(norm(centers[kind] - rigid) < 5e-4*norm(rigid), kind + ': against the rigid body: ' + str(centers[kind] - rigid))
Check(norm(centers['reduced'] - centers['solid']) < 3e-4*norm(rigid), 'ObjectFFRFreducedOrder against ObjectSolidFEM: '
      + str(centers['reduced'] - centers['solid']))
result = centers['reduced'][0]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) refused at Assemble, with a message naming the load type
for kind in ['reduced', 'FFRF']:
    for mode in [exu.PressureMode.Reference, exu.PressureMode.Follower]:
        refused = False
        exu.config.printToConsole = False #the message of the refusal
        try:
            System(kind, mode)
        except exu.ExudynError as error:
            refused = 'SurfacePressure' in str(error) and 'BodyFixed' in str(error)
        exu.config.printToConsole = printToConsole
        Check(refused, 'refused: ' + str(mode) + ' on ' + kind)

exu.Print('loadSurfacePressureFFRFTest: failed checks =', failed)
result += failed
exu.Print('solution of loadSurfacePressureFFRFTest=', result)
exu.sys['testResult'] = result
