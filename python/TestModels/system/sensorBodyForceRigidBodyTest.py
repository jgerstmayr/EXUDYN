#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The force and the torque on a rigid body by SensorBody with the outputs Force, Torque, ForceLocal and
#           TorqueLocal: the items acting on its coordinates, selected by forceSources (1 connectors, 2 constraints,
#           4 loads, 8 GeneralContact):
#           (a) a bar on a spherical joint at its end, tumbling under gravity, for Euler parameters, the rotation
#               vector and Tait-Bryan angles: all forces against m a of the center of mass (the reference point), the
#               local torque against the Euler equations J alpha + omega x J omega, the torque of the joint against
#               the moment of its force about the reference point, the global and the local values against each other;
#           (b) a 2D bar on a revolute joint, swinging: the force against m a, the torque against J alpha;
#           (c) a cube on 4 spheres of a GeneralContact on a ground of triangles, at rest: the contact force the weight;
#           (d) two rigid bodies on one node: refused.
#           The result is the number of passed checks plus the largest joint force of (a).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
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

checks = []
(g, m, L, w) = (9.81, 2., 1., 0.1)
OVT = exu.OutputVariableType

def Settings(tEnd, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-10
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.sensors.writePeriod = tEnd/50
    return settings

def Stored(sensor):
    return mbs.GetSensorStoredData(sensor)[1:, 1:]

#(a) a bar on a spherical joint at its end, released with an angular velocity, for three parametrizations
inertia = InertiaCuboid(m/(L*w*w), [L, w, w]) #about the center of mass, the reference point
J = inertia.InertiaCOM()
largestJointForce = 0.
for nodeType in [exu.NodeType.RotationEulerParameters, exu.NodeType.RotationRotationVector, exu.NodeType.RotationRxyz]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -1.2], size=3)])
    oBar = mbs.CreateRigidBody(inertia=inertia, nodeType=nodeType, referencePosition=[0.5*L, 0, 0], initialAngularVelocity=[0.5, 1., 2.],
                               initialVelocity=list(np.cross([0.5, 1., 2.], [0.5*L, 0, 0])), gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Brick(size=[L, w, w], color=graphics.color.orange)])
    mbs.CreateSphericalJoint(itemNumbers=[oGround, oBar], position=[0, 0, 0])
    sensors = {}
    for (name, ovt, sources) in [('F', OVT.Force, 15), ('T', OVT.Torque, 15), ('FL', OVT.ForceLocal, 15), ('TL', OVT.TorqueLocal, 15),
                                 ('Fjoint', OVT.Force, 2), ('Tjoint', OVT.Torque, 2), ('Tgravity', OVT.Torque, 4)]:
        sensors[name] = mbs.AddSensor(SensorBody(bodyNumber=oBar, outputVariableType=ovt, forceSources=sources, storeInternal=True))
    for (name, ovt) in [('a', OVT.Acceleration), ('omegaL', OVT.AngularVelocityLocal), ('alphaL', OVT.AngularAccelerationLocal),
                        ('A', OVT.RotationMatrix), ('p', OVT.Position)]:
        sensors[name] = mbs.AddSensor(SensorBody(bodyNumber=oBar, outputVariableType=ovt, storeInternal=True))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1., 1000))
    S = {name: Stored(s) for (name, s) in sensors.items()}
    rotations = S['A'].reshape(-1, 3, 3)
    errorNewton = np.max(np.abs(S['F'] - m*S['a']))
    euler = S['alphaL'] @ J.T + np.cross(S['omegaL'], S['omegaL'] @ J.T)
    errorEuler = np.max(np.abs(S['TL'] - euler))
    #the joint acts at the end of the bar, at -L/2 along its local x axis, relative to the reference point
    lever = -0.5*L*rotations[:, :, 0]
    errorJointTorque = np.max(np.abs(S['Tjoint'] - np.cross(lever, S['Fjoint'])))
    errorLocal = max(np.max(np.abs(np.einsum('nij,nj->ni', rotations, S['FL']) - S['F'])),
                     np.max(np.abs(np.einsum('nij,nj->ni', rotations, S['TL']) - S['T'])))
    largestJointForce = max(largestJointForce, max(cMath.norm(f) for f in S["Fjoint"]))
    exu.Print('(a)', nodeType, ': F - m a', errorNewton, ', TorqueLocal - Euler', errorEuler, ', joint torque - r x F', errorJointTorque,
              ', local - global', errorLocal, ', gravity torque', np.max(np.abs(S['Tgravity'])))
    scale = m*g*L
    checks += [errorNewton < 1e-6*m*g, errorEuler < 1e-6*scale, errorJointTorque < 1e-10*scale, errorLocal < 1e-10*scale,
               np.max(np.abs(S['Tgravity'])) < 1e-12*scale]
    if not testIsActive and nodeType == exu.NodeType.RotationEulerParameters:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()

#(b) a 2D bar on a revolute joint at its end, released horizontally: the force against m a, the torque about the
#    reference point, the center of mass, against J alpha
SC = exu.SystemContainer()
mbs = SC.AddSystem()
J2D = m*L**2/12
nBar = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5*L, 0, 0]))
oBar = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nBar, mass=m, inertia=J2D,
                                       visualization=VObjectRigidBody2D(graphicsData=[graphics.Brick(size=[L, w, w], color=graphics.color.orange)])))
mBar = mbs.AddMarker(MarkerBodyMass(bodyNumber=oBar))
mbs.AddLoad(LoadMassProportional(markerNumber=mBar, loadVector=[0, -g, 0]))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.CreateGround())),
                                             mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBar, localPosition=[-0.5*L, 0, 0]))]))
sForce = mbs.AddSensor(SensorBody(bodyNumber=oBar, outputVariableType=OVT.Force, storeInternal=True))
sTorque = mbs.AddSensor(SensorBody(bodyNumber=oBar, outputVariableType=OVT.Torque, storeInternal=True))
sAcceleration = mbs.AddSensor(SensorBody(bodyNumber=oBar, outputVariableType=OVT.Acceleration, storeInternal=True))
sAlpha = mbs.AddSensor(SensorBody(bodyNumber=oBar, outputVariableType=OVT.AngularAcceleration, storeInternal=True))
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 1000))
errorNewton2D = np.max(np.abs(Stored(sForce) - m*Stored(sAcceleration)))
errorTorque2D = np.max(np.abs(Stored(sTorque) - J2D*Stored(sAlpha)))
exu.Print('(b) the 2D bar: F - m a', errorNewton2D, ', T - J alpha', errorTorque2D)
checks += [errorNewton2D < 1e-6*m*g, errorTorque2D < 1e-6*m*g*L]

#(c) a cube on 4 spheres of a GeneralContact, at rest on a ground of two triangles: the contact force is the weight
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(a, r, k) = (0.2, 0.02, 1e5)
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=1)])
oCube = mbs.CreateRigidBody(inertia=InertiaCuboid(m/a**3, [a]*3), referencePosition=[0, 0, 0.5*a + r - m*g/(4*k)], gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Brick(size=[a]*3, color=graphics.color.orange)])
gContact = mbs.AddGeneralContact()
gContact.SetFrictionPairings(0.3*np.eye(1))
gContact.SetSearchTreeCellSize(numberOfCells=[1, 1, 1])
gContact.AddTrianglesRigidBodyBased(rigidBodyMarkerIndex=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)), contactStiffness=k,
                                    contactDamping=1e3, frictionMaterialIndex=0,
                                    pointList=[[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]], triangleList=[[0, 1, 2], [0, 2, 3]])
for (x, y) in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
    gContact.AddSphereWithMarker(mbs.AddMarker(MarkerBodyRigid(bodyNumber=oCube, localHT=exu.HT(translation=[0.4*a*x, 0.4*a*y, -0.5*a]))), radius=r,
                                 contactStiffness=k, contactDamping=1e3, frictionMaterialIndex=0)
sContact = mbs.AddSensor(SensorBody(bodyNumber=oCube, outputVariableType=OVT.Force, forceSources=8))
sContactTorque = mbs.AddSensor(SensorBody(bodyNumber=oCube, outputVariableType=OVT.Torque, forceSources=8))
sAll = mbs.AddSensor(SensorBody(bodyNumber=oCube, outputVariableType=OVT.Force))
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 500))
(fContact, tContact, fAll) = (mbs.GetSensorValues(sContact), mbs.GetSensorValues(sContactTorque), mbs.GetSensorValues(sAll))
exu.Print('(c) the cube on GeneralContact: the contact force', fContact, ', its torque', tContact, ', all forces', fAll)
checks += [cMath.norm(fContact - [0, 0, m*g]) < 1e-3*m*g, cMath.norm(tContact) < 1e-3*m*g*a, cMath.norm(fAll) < 1e-3*m*g]

#(d) two rigid bodies on one node: the force of one cannot be separated, refused
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nShared = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, 0, 0, 1, 0, 0, 0]))
oA = mbs.AddObject(ObjectRigidBody(nodeNumber=nShared, mass=1, inertia=[1, 1, 1, 0, 0, 0]))
mbs.AddObject(ObjectRigidBody(nodeNumber=nShared, mass=1, inertia=[1, 1, 1, 0, 0, 0]))
mbs.AddSensor(SensorBody(bodyNumber=oA, outputVariableType=OVT.Torque))
try:
    mbs.Assemble()
    checks += [False]
except exu.ExudynError as error:
    exu.Print('(d) refused:', str(error).split('\n')[0][:150])
    checks += ['cannot be separated' in str(error)]

u = sum(checks) + largestJointForce
exu.Print('checks:', checks)
exu.Print('solution of sensorBodyForceRigidBodyTest=', u)
exu.sys['testResult'] = u
