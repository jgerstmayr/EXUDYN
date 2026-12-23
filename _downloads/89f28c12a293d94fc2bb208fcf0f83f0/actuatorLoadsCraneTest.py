#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Inverse dynamics with an actuator away from the prescribed motion: a luffing boom crane in the vertical
#           plane, the boom angle prescribed by a servo constraint, the hydraulic cylinder between the ground and
#           the boom as the actuator, a load whose force follows the current direction of the cylinder;
#           mbs.SolveKinematic with actuators and servoConstraints gives the cylinder force against the moment
#           balance about the pivot, the multipliers of the joint of the payload against its inertia and weight,
#           and mbs.ComputeActuatorLoads the same at the last time point; a forward simulation without the servo
#           constraint, moved by the cylinder force, follows the prescribed angle.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
(Lb, mb, mp, g) = (4., 200., 300., 9.81)  #boom length and mass, payload mass, gravity
sB = 1.5                                  #the cylinder acts on the boom at the distance sB from the pivot
A = np.array([1.2, -0.6])                 #the cylinder bearing on the ground
phi0 = 0.4
def Phi(t):
    """the prescribed boom angle and its first two time derivatives"""
    return (phi0 + 0.3*(1 - cMath.cos(1.5*t)), 0.45*cMath.sin(1.5*t), 0.675*cMath.cos(1.5*t))

def Crane(CylinderForce=None):
    """the crane with the servo constraint on the boom angle; with the function CylinderForce(t) the boom is free,
    moved by the cylinder with this force"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    (c0, s0) = (cMath.cos(phi0), cMath.sin(phi0))
    def DrawCylinder(mbs, itemNumber):
        """the ground and the cylinder from its bearing A to the current point B of the boom"""
        pB = np.array(mbs.GetMarkerOutput(mB, exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Visualization))
        pA = np.array([A[0], A[1], 0])
        return [graphics.CheckerBoard(point=[1.5, 0.5, -0.3], size=6, nTiles=12),
                graphics.Brick(centerPoint=[A[0], A[1] - 0.1, 0], size=[0.3, 0.2, 0.3], color=graphics.color.darkgrey),
                graphics.Cylinder(pAxis=pA, vAxis=0.6*(pB - pA), radius=0.1, color=graphics.color.grey, nTiles=16),
                graphics.Cylinder(pAxis=pA, vAxis=pB - pA, radius=0.05, color=graphics.color.lightgrey, nTiles=16)]
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsDataUserFunction=DrawCylinder)))
    nBoom = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5*Lb*c0, 0.5*Lb*s0, phi0]))
    oBoom = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nBoom, mass=mb, inertia=mb*Lb**2/12, visualization=VObjectRigidBody2D(
        graphicsData=[graphics.Brick(size=[Lb, 0.15, 0.15], color=graphics.color.orange)])))
    nPayload = mbs.AddNode(NodePoint2D(referenceCoordinates=[Lb*c0, Lb*s0]))
    mbs.AddObject(MassPoint2D(nodeNumber=nPayload, mass=mp, visualization=VMassPoint2D(graphicsData=[
        graphics.Sphere(radius=0.25, color=graphics.color.steelblue, nTiles=16)])))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
    mbs.AddObject(RevoluteJoint2D(markerNumbers=[mGround, mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBoom, localPosition=[-0.5*Lb, 0, 0]))],
                                  visualization=VRevoluteJoint2D(drawSize=0.2)))
    mPayload = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPayload))
    oPayloadJoint = mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBoom, localPosition=[0.5*Lb, 0, 0])),
                                                                 mPayload], visualization=VRevoluteJoint2D(drawSize=0.2)))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBoom)), loadVector=[0, -mb*g, 0]))
    mbs.AddLoad(LoadForceVector(markerNumber=mPayload, loadVector=[0, -mp*g, 0]))

    #the cylinder: a force on the boom at B along the cylinder axis from A to B; its magnitude is the first
    #component of the load vector, so that the force is linear in the load vector
    mB = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBoom, localPosition=[sB - 0.5*Lb, 0, 0]))
    def CylinderAxis(mbs):
        d = np.array(mbs.GetMarkerOutput(mB, exu.OutputVariableType.Position))[0:2] - A
        return d/cMath.norm(d)
    if CylinderForce is None:
        UFload = lambda mbs, t, loadVector: list(loadVector[0]*CylinderAxis(mbs)) + [0]
    else:
        UFload = lambda mbs, t, loadVector: list(CylinderForce(t)*CylinderAxis(mbs)) + [0]
    lCylinder = mbs.AddLoad(LoadForceVector(markerNumber=mB, loadVector=[1, 0, 0], loadVectorUserFunction=UFload))
    #the servo constraint: the boom angle, relative to phi0
    nGround = mbs.AddNode(NodePointGround())
    oServo = mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                               mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nBoom, coordinate=2))],
                                                offsetUserFunction=lambda mbs, t, itemNumber, offset: Phi(t)[0] - phi0,
                                                activeConnector=CylinderForce is None,
                                                visualization=VCoordinateConstraint(show=False)))
    sAngle = mbs.AddSensor(SensorNode(nodeNumber=nBoom, outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
    mbs.Assemble()
    return SC, mbs, lCylinder, oServo, oPayloadJoint, nPayload, sAngle

def CylinderForceAnalytic(t):
    """the moment balance about the pivot: J_O phi_tt = (r_B x e) F - g cos(phi) (mb Lb/2 + mp Lb)"""
    (phi, phi_t, phi_tt) = Phi(t)
    (c, s) = (cMath.cos(phi), cMath.sin(phi))
    d = np.array([sB*c - A[0], sB*s - A[1]])
    e = d/cMath.sqrt(d[0]**2 + d[1]**2)
    lever = sB*c*e[1] - sB*s*e[0]
    J = mb*Lb**2/3 + mp*Lb**2
    return (J*phi_tt + g*c*(0.5*mb*Lb + mp*Lb))/lever

SC, mbs, lCylinder, oServo, oPayloadJoint, nPayload, sAngle = Crane()
endTime = 2.
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = endTime
settings.kinematicSolver.numberOfSteps = 400
settings.kinematicSolver.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
payloadJoint = []
startState = []
def PostStep(mbs, t):
    if t == 0:
        startState.extend([mbs.systemData.GetODE2Coordinates(), mbs.systemData.GetODE2Coordinates_t()])
    #the multipliers of the joint of the payload against its inertia and weight
    multipliers = mbs.sys['actuatorLoads']['multipliers'][mbs.systemData.GetObjectLTGAE(oPayloadJoint)]
    acceleration = np.array(mbs.systemData.GetODE2Coordinates_tt())[mbs.systemData.GetNodeLTGODE2(nPayload)]
    payloadJoint.append(abs(cMath.norm(multipliers) - mp*cMath.norm(acceleration + [0, g])))
    return True
mbs.SetPostStepUserFunction(PostStep)
result = mbs.SolveKinematic(settings, actuators=[lCylinder], servoConstraints=[oServo])
mbs.SetPostStepUserFunction(0)
t = result['time']
force = result['actuatorLoads'][:, 0]
forceError = np.max(abs(force - CylinderForceAnalytic(t)))
exu.Print('cylinder force in', [min(force), max(force)], ', error against the moment balance', forceError,
          ', residual', max(result['actuatorResidual']), ', payload joint error', max(payloadJoint))
checks += [len(t) == 401, forceError < 1e-6*max(abs(force)), max(result['actuatorResidual']) < 1e-8, max(payloadJoint) < 1e-8]
loads = mbs.ComputeActuatorLoads([lCylinder], [oServo])
checks += [abs(loads['actuatorLoads'][0] - force[-1]) < 1e-10*abs(force[-1]), loads['rank'] == 2 + 2 + 1,
           mbs.GetLoadParameter(lCylinder, 'loadVector')[0] == 1, abs(Phi(endTime)[0] - mbs.GetSensorValues(sAngle)[2]) < 1e-12]
message = ''
try:
    mbs.SolveKinematic(settings, actuators=[lCylinder])
except ValueError as error:
    message = str(error)
checks += ['given together' in message]
if not testIsActive:
    mbs.SolutionViewer()

#forward: the boom free, moved by the cylinder force of the kinematic solver, from the state at t = 0
SC, mbs, lCylinder, oServo, oPayloadJoint, nPayload, sAngle = Crane(CylinderForce=lambda time: np.interp(time, t, force))
mbs.systemData.SetODE2Coordinates(startState[0], configuration=exu.ConfigurationType.Initial)
mbs.systemData.SetODE2Coordinates_t(startState[1], configuration=exu.ConfigurationType.Initial)
settings = exu.SimulationSettings()
settings.timeIntegration.endTime = endTime
settings.timeIntegration.numberOfSteps = 400
settings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
settings.solution.sensors.writePeriod = 0
mbs.SolveDynamic(settings)
data = mbs.GetSensorStoredData(sAngle)
forwardError = np.max(abs(data[:, 3] - Phi(data[:, 0])[0]))
exu.Print('forward simulation with the cylinder force: boom angle error', forwardError)
checks += [forwardError < 5e-5]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of actuatorLoadsCraneTest=', testResult)
exu.sys['testResult'] = testResult
