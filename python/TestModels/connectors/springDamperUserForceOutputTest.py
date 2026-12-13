#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The force outputs of the spring-dampers with a user function, and the messages of the sensors:
#           (a) ObjectConnectorSpringDamper, CartesianSpringDamper, CoordinateSpringDamper and TorsionalSpringDamper,
#               each with a user function of its displacement and velocity on a free mass or body, simulated: the
#               sensor of Force (or Torque) equals the user function of the stored state, and the force acts - it
#               equals the mass times the acceleration (#3818);
#           (b) ObjectConnectorSpringDamper with coincident points at rest: no direction, so Force is zero and no
#               force acts, while ForceLocal gives the value of the user function;
#           (c) the messages of a sensor with a type its item does not have list the available output variables; a
#               SensorObject on ObjectGenericODE2, a body and a superelement, names SensorBody and SensorSuperElement,
#               and SensorSuperElement names its mesh node and object (#3819).
#           The result is the sum of the forces at the end plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)
OVT = exu.OutputVariableType

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('springDamperUserForceOutputTest: FAILED: ' + message)
        failed += 1

(k, d, f0) = (50., 3., 2.)
def Law(u, v):
    """the force of the user functions, nonlinear in the displacement"""
    return k*u + 0.5*k*u**3 + d*v + f0

def Settings(show=False):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 200
    settings.timeIntegration.endTime = 0.2
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive and show
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    return settings

#(a) each connector between the ground and a free mass point or body
mass = 2.
inertia = InertiaCuboid(1000, [0.2, 0.2, 0.2])
results = {}
for case in ['SpringDamper', 'CartesianSpringDamper', 'CoordinateSpringDamper', 'TorsionalSpringDamper']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.3], size=3)])
    if case == 'SpringDamper': #along the direction [0.6, 0.8, 0], length 1, stretched by 0.1
        oMass = mbs.CreateMassPoint(referencePosition=[0.66, 0.88, 0], mass=mass, graphicsDataList=[graphics.Sphere(radius=0.05)])
        def UF(mbs, t, itemNumber, deltaL, deltaL_t, stiffness, damping, force):
            return Law(deltaL, deltaL_t)
        oConnector = mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], referenceLength=1, springForceUserFunction=UF)
        sForce = mbs.AddSensor(SensorObject(objectNumber=oConnector, storeInternal=True, outputVariableType=OVT.Force))
    elif case == 'CartesianSpringDamper': #the law per component
        oMass = mbs.CreateMassPoint(referencePosition=[0.1, -0.05, 0.02], mass=mass, graphicsDataList=[graphics.Sphere(radius=0.05)])
        def UF(mbs, t, itemNumber, displacement, velocity, stiffness, damping, offset):
            return [Law(displacement[i], velocity[i]) for i in range(3)]
        oConnector = mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oMass], localPosition0=[0, 0, 0], springForceUserFunction=UF)
        sForce = mbs.AddSensor(SensorObject(objectNumber=oConnector, storeInternal=True, outputVariableType=OVT.Force))
    elif case == 'CoordinateSpringDamper': #the x-coordinate of a mass point, displaced by 0.1
        oMass = mbs.CreateMassPoint(referencePosition=[0.1, 0, 0], mass=mass, graphicsDataList=[graphics.Sphere(radius=0.05)])
        mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        mCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.GetObject(oMass)['nodeNumber'], coordinate=0))
        def UF(mbs, t, itemNumber, displacement, velocity, stiffness, damping, offset):
            return Law(displacement, velocity)
        oConnector = mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGroundCoordinate, mCoordinate], springForceUserFunction=UF))
        sForce = mbs.AddSensor(SensorObject(objectNumber=oConnector, storeInternal=True, outputVariableType=OVT.Force))
    else: #a body turned by 0.1 about z, its other motions locked by a generic joint
        oMass = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 0, 0], initialRotationMatrix=RotationMatrixZ(0.1),
                                    graphicsDataList=[graphics.Brick(size=[0.2, 0.2, 0.2], color=graphics.color.orange)])
        mbs.CreateGenericJoint(itemNumbers=[oGround, oMass], position=[0, 0, 0], constrainedAxes=[1, 1, 1, 1, 1, 0])
        def UF(mbs, t, itemNumber, rotation, angularVelocity, stiffness, damping, offset):
            return Law(rotation, angularVelocity)
        oConnector = mbs.CreateTorsionalSpringDamper(itemNumbers=[oGround, oMass], position=[0, 0, 0], axis=[0, 0, 1],
                                                     springTorqueUserFunction=UF)
        sForce = mbs.AddSensor(SensorObject(objectNumber=oConnector, storeInternal=True, outputVariableType=OVT.TorqueLocal))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(show=(case == 'SpringDamper')))
    if not testIsActive and case == 'SpringDamper':
        mbs.SolutionViewer()

    force = np.array(mbs.GetSensorStoredData(sForce)[-1, 1:])
    nMass = mbs.GetObject(oMass)['nodeNumber']
    if case == 'SpringDamper':
        p = np.array(mbs.GetNodeOutput(nMass, OVT.Position))
        v = np.array(mbs.GetNodeOutput(nMass, OVT.Velocity))
        L = cMath.norm(p)
        expected = Law(L - 1, np.dot(p, v)/L)*p/L
        acting = mass*np.array(mbs.GetNodeOutput(nMass, OVT.Acceleration)) #the force on the mass is -Force
    elif case == 'CartesianSpringDamper':
        p = np.array(mbs.GetNodeOutput(nMass, OVT.Position))
        v = np.array(mbs.GetNodeOutput(nMass, OVT.Velocity))
        expected = np.array([Law(p[i], v[i]) for i in range(3)])
        acting = mass*np.array(mbs.GetNodeOutput(nMass, OVT.Acceleration))
    elif case == 'CoordinateSpringDamper':
        expected = np.array([Law(mbs.GetNodeOutput(nMass, OVT.Displacement)[0], mbs.GetNodeOutput(nMass, OVT.Velocity)[0])]) #the marker gives the coordinate without the reference
        acting = np.array([mass*mbs.GetNodeOutput(nMass, OVT.Acceleration)[0]])
    else:
        A = np.array(mbs.GetNodeOutput(nMass, OVT.RotationMatrix)).reshape((3, 3))
        expected = np.array([Law(cMath.atan2(A[1, 0], A[0, 0]), mbs.GetNodeOutput(nMass, OVT.AngularVelocity)[2])])
        acting = np.array([inertia.GetInertia6D()[2]*mbs.GetNodeOutput(nMass, OVT.AngularAcceleration)[2]])
    scale = max(1., np.abs(expected).max())
    results[case] = force
    exu.Print('(a) %-22s output %s, the user function %s, mass times acceleration %s' % (case, force, expected, acting))
    Check(np.abs(force - expected).max() < 1e-10*scale, case + ': the output equals the user function of the state')
    Check(np.abs(force + acting.reshape(force.shape)).max() < 1e-6*scale, case + ': the force of the user function acts')
    Check(np.abs(force).max() > 0.01, case + ': a force')

#(b) coincident points at rest: no direction
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=mass)
oConnector = mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], referenceLength=1,
                                    springForceUserFunction=lambda mbs, t, itemNumber, deltaL, deltaL_t, stiffness, damping, force: 7.)
sForce = mbs.AddSensor(SensorObject(objectNumber=oConnector, storeInternal=True, outputVariableType=OVT.Force))
sForceLocal = mbs.AddSensor(SensorObject(objectNumber=oConnector, storeInternal=True, outputVariableType=OVT.ForceLocal))
mbs.Assemble()
mbs.SolveDynamic(Settings())
forceCoincident = mbs.GetSensorStoredData(sForce)[-1, 1:]
forceLocalCoincident = mbs.GetSensorStoredData(sForceLocal)[-1, 1]
exu.Print('(b) coincident points: Force', forceCoincident, ', ForceLocal', forceLocalCoincident)
Check(np.abs(forceCoincident).max() == 0 and forceLocalCoincident == 7., 'coincident points: Force zero, ForceLocal the user function')
Check(cMath.norm(mbs.GetNodeOutput(mbs.GetObject(oMass)['nodeNumber'], OVT.Position)) == 0, 'coincident points: no force acts')

#(c) the messages of the sensors
def Message(mbs, sensor):
    try:
        mbs.AddSensor(sensor)
        mbs.Assemble()
    except exu.ExudynError as error:
        return str(error)
    return ''

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oBody = mbs.CreateRigidBody(inertia=inertia, referencePosition=[1, 0, 0])
oRigidBodySD = mbs.CreateRigidBodySpringDamper(itemNumbers=[oGround, oBody], localPosition0=[1, 0, 0], stiffness=np.eye(6))
messageAvailable = Message(mbs, SensorObject(objectNumber=oRigidBodySD, outputVariableType=OVT.Force))

def GenericODE2():
    """a system with an ObjectGenericODE2 of two points, object 0"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=[i, 0, 0])) for i in range(2)]
    return (SC, mbs, mbs.AddObject(ObjectGenericODE2(nodeNumbers=nodes, massMatrix=np.eye(6), stiffnessMatrix=np.eye(6))))
(SC, mbs, oGeneric) = GenericODE2()
messageBody = Message(mbs, SensorObject(objectNumber=oGeneric, outputVariableType=OVT.Coordinates))
(SC, mbs, oGeneric) = GenericODE2()
messageMeshNode = Message(mbs, SensorSuperElement(bodyNumber=oGeneric, meshNodeNumber=1, outputVariableType=OVT.StrainLocal))
for message in [messageAvailable, messageBody, messageMeshNode]:
    exu.Print('(c)', message.split('\n')[-1][:300])
Check('available: ' in messageAvailable and 'ForceLocal' in messageAvailable, 'the available output variables in the message')
Check('SensorBody' in messageBody and 'SensorSuperElement' in messageBody, 'a SensorObject on a superelement body')
Check('mesh node 1 of object 0' in messageMeshNode, 'the mesh node and the object of SensorSuperElement')

exu.Print('failed checks:', failed)
u = sum(np.sum(force) for force in results.values()) + failed
exu.Print('solution of springDamperUserForceOutputTest=', u)
exu.sys['testResult'] = u
