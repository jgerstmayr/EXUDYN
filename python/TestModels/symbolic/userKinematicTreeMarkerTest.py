#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Markers on the links of the user kinematic tree, UserItemCreator.AddKinematicTreeMarker (#3513), against
#           MarkerKinematicTreeRigid on ObjectKinematicTree, with a fixed and with a floating base: the position, velocity,
#           rotation and angular velocity of a marker on every link at random states, Python and recorded, also off the
#           unit norm of the Euler parameters of the base (#3514); then the
#           tree with a CartesianSpringDamper, a spherical joint closing a loop, a force and a torque and a
#           SensorMarker on its markers, simulated with generalized-alpha and, without the joint, with RK44; a sphere
#           of GeneralContact on a marker against a ground triangle.
#           Run directly, the SolutionViewer shows the recorded tree on the floating base.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.symbolics.userItems import UserItemCreator
from exudyn import cMath #the norm of the C++ code, the same bits on every platform

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('userKinematicTreeMarkerTest: FAILED: ' + message)
        testError += 1

L = 0.4
gravity = [0, -9.81, 0]
localPositions = [[L, 0.02, -0.01], [0.3, 0.05, 0.], [0.02, -0.03, 0.25], [0.2, 0., 0.04]]
def Links():
    return [TreeLink(linkInertia=InertiaCuboid(800, [L, 0.06, 0.05]).Translated([L/2, 0.01, 0.]), jointType=exu.JointType.RevoluteZ,
                     jointHT=HTtranslate([0.1, 0.05, 0]) @ HTrotateY(0.3), parent=-1, PDcontrol=(200, 5)),
            TreeLink(linkInertia=InertiaCuboid(600, [L, 0.05, 0.04]).Translated([L/2, 0., 0.02]), jointType=exu.JointType.RevoluteX,
                     jointHT=HTtranslate([L, 0, 0]), parent=0, PDcontrol=(100, 2)),
            TreeLink(linkInertia=InertiaCuboid(500, [0.1, 0.05, 0.3]).Translated([0., 0., 0.15]), jointType=exu.JointType.PrismaticZ,
                     jointHT=HTtranslate([L, 0, 0]) @ HTrotateX(0.2), parent=1, PDcontrol=(50, 1)),
            TreeLink(linkInertia=InertiaCuboid(400, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.RevoluteY,
                     jointHT=HTtranslate([-0.1, 0., 0.05]), parent=-1, PDcontrol=(80, 1))]

def Model(user, floating, record=False, connectors=False, joint=False):
    """the tree by ObjectKinematicTree with MarkerKinematicTreeRigid, or as user body by UserItemCreator with
    AddKinematicTreeMarker, recorded or not; a marker on every link; with connectors, a spring-damper, a force, a
    torque and a sensor on the markers, with joint a spherical joint of the tip of link 2 to the ground"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    arguments = dict(listOfTreeLinks=Links(), initialCoordinates=[0.3, -0.4, 0.05, 0.2],
                     initialCoordinates_t=[0.]*4 if joint else [1.5, -0.8, 0.2, 0.5], gravity=gravity,
                     baseOffset=[0.05, -0.02, 0.1], jointForceVector=[1, 2, 3, 4],
                     jointPositionOffsetVector=[0.1, 0.2, 0.0, -0.1])
    base = None
    if floating:
        base = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.3, 0.2, 0.1]), referencePosition=[0, 0, 0],
                                   referenceRotationMatrix=RotationMatrixX(0.4),
                                   initialVelocity=[0.]*3 if joint else [0.2, 0.1, -0.3],
                                   initialAngularVelocity=[0.]*3 if joint else [0.5, 1.2, -0.7], gravity=gravity,
                                   nodeType=exu.NodeType.RotationEulerParameters, returnDict=True)['nodeNumber']
    if user:
        creator = UserItemCreator(mbs)
        tree = creator.CreateKinematicTree(baseNodeNumber=base, **arguments)
        markers = [creator.AddKinematicTreeMarker(tree, i, localPositions[i]) for i in range(4)]
    else:
        tree = mbs.CreateKinematicTree(**arguments)
        if floating:
            mbs.SetObjectParameter(tree, 'baseNodeNumber', base)
        markers = [mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=i, localHT=exu.HT(translation=localPositions[i])))
                   for i in range(4)]
    if connectors:
        ground = mbs.AddObject(ObjectGround())
        mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=[0.5, 0.3, -0.2])))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, markers[3]], stiffness=[500, 800, 300], damping=[5, 5, 5]))
        mbs.AddLoad(LoadForceVector(markerNumber=markers[1], loadVector=[3, -20, 10], bodyFixed=True))
        mbs.AddLoad(LoadTorqueVector(markerNumber=markers[0], loadVector=[2, 1, -5]))
        mbs.variables['sensor'] = mbs.AddSensor(SensorMarker(markerNumber=markers[2], outputVariableType=exu.OutputVariableType.Velocity,
                                                             storeInternal=True, writeToFile=False))
    if joint:
        mbs.Assemble()
        tip = mbs.GetMarkerOutput(markers[2], exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Initial)
        ground = mbs.AddObject(ObjectGround())
        mTip = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=tip)))
        mbs.AddObject(GenericJoint(markerNumbers=[mTip, markers[2]], constrainedAxes=[1, 1, 1, 0, 0, 0]))
    mbs.variables['baseNode'] = base
    if user and record:
        creator.Record()
        mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs, markers)

#the markers at random states, the Euler parameters on the unit norm
outputs = [exu.OutputVariableType.Position, exu.OutputVariableType.Velocity, exu.OutputVariableType.RotationMatrix,
           exu.OutputVariableType.AngularVelocity]
rng = np.random.default_rng(5)
for floating in [False, True]:
    models = [Model(False, floating), Model(True, floating), Model(True, floating, True)]
    mbs0 = models[0][1]
    nODE2 = len(mbs0.systemData.GetODE2Coordinates())
    qRef = np.array(mbs0.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
    difference = 0.
    #the norm of the Euler parameters 1, and 1.001 as in the stages of an explicit solver before the projection, where
    #the velocity of a marker is its Jacobian times the velocities as well (#3514)
    for (k, norm) in [(0, 1.), (1, 1.), (2, 1.), (3, 1.001)]:
        (q, q_t) = (rng.standard_normal(nODE2), rng.standard_normal(nODE2))
        if floating:
            i0 = mbs0.GetNodeODE2Index(mbs0.variables['baseNode']) + 3 #the Euler parameters of the base node
            theta = q[i0:i0 + 4] + qRef[i0:i0 + 4]
            q[i0:i0 + 4] = norm*theta/cMath.norm(theta) - qRef[i0:i0 + 4]
        values = []
        for (SC, mbs, markers) in models:
            mbs.systemData.SetODE2Coordinates(q)
            mbs.systemData.SetODE2Coordinates_t(q_t)
            values.append(np.hstack([np.array(mbs.GetMarkerOutput(m, output)).flatten() for m in markers for output in outputs]))
        difference = max(difference, np.max(np.abs(values[1] - values[0])), np.max(np.abs(values[2] - values[0])))
    exu.Print('floating base' if floating else 'fixed base', ': the markers against MarkerKinematicTreeRigid at random states:', difference)
    Check(difference < 1e-13, 'the markers, floating=' + str(floating) + ': ' + str(difference))

#the simulation with the markers in connectors, loads, a sensor and a joint
u = 0.
for (floating, joint, solverType) in [(False, False, exu.DynamicSolverType.RK44), (True, False, exu.DynamicSolverType.RK44),
                                      (False, True, exu.DynamicSolverType.GeneralizedAlpha),
                                      (True, True, exu.DynamicSolverType.GeneralizedAlpha)]:
    results = []
    for (user, record) in [(False, False), (True, True)]: #the Python functions are compared above, at random states
        (SC, mbs, markers) = Model(user, floating, record, True, joint)
        settings = exu.SimulationSettings()
        settings.timeIntegration.numberOfSteps = 200
        settings.timeIntegration.endTime = 0.2
        settings.timeIntegration.verboseMode = 0
        settings.timeIntegration.newton.relativeTolerance = 1e-12
        settings.timeIntegration.newton.absoluteTolerance = 1e-14
        show = not testIsActive and user and record and floating and joint
        settings.solution.file.write = False
        settings.solution.storeInternal = show #for the SolutionViewer
        mbs.SolveDynamic(settings, solverType=solverType)
        if show:
            mbs.SolutionViewer()
        sensorValues = np.array(mbs.GetSensorStoredData(mbs.variables['sensor']))[-1, 1:]
        results.append(np.hstack([np.array(mbs.systemData.GetODE2Coordinates()), sensorValues]))
    difference = np.max(np.abs(results[1] - results[0]))
    exu.Print(str(solverType).split('.')[-1], ', floating base' if floating else ', fixed base', ', joint' if joint else '',
              ': the user tree against ObjectKinematicTree after 0.2 s:', difference)
    Check(difference < 1e-10, str(solverType) + ', floating=' + str(floating) + ': ' + str(difference))
    u += float(np.sum(np.abs(results[0])))

#a sphere of GeneralContact on the marker of link 2, against a ground triangle
results = []
for (user, record) in [(False, False), (True, True)]:
    (SC, mbs, markers) = Model(user, False, record)
    contact = mbs.AddGeneralContact()
    contact.SetFrictionPairings(np.zeros((1, 1)))
    contact.AddSphereWithMarker(markers[2], radius=0.05, contactStiffness=1e4, contactDamping=10, frictionMaterialIndex=0)
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.AddObject(ObjectGround())))
    contact.AddTrianglesRigidBodyBased(rigidBodyMarkerIndex=mGround, contactStiffness=1e4, contactDamping=10, frictionMaterialIndex=0,
                                       pointList=[[-5, 0.3, -5], [5, 0.3, -5], [0, 0.3, 5]], triangleList=[[0, 2, 1]])
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 100
    settings.timeIntegration.endTime = 0.1
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    mbs.SolveDynamic(settings)
    results.append(np.array(mbs.systemData.GetODE2Coordinates()))
difference = np.max(np.abs(results[1] - results[0]))
exu.Print('GeneralContact on the marker against MarkerKinematicTreeRigid after 0.1 s:', difference)
Check(difference < 1e-10, 'GeneralContact: ' + str(difference))
u += float(np.sum(np.abs(results[0])))

#what is refused
(SC, mbs, markers) = Model(True, False)
creator = UserItemCreator(mbs)
for (objectNumber, linkNumber, localPosition) in [(0, 0, [0, 0, 0])]:
    try:
        creator.AddKinematicTreeMarker(objectNumber, linkNumber, localPosition)
        Check(False, 'a marker on an object that is not a tree of the creator')
    except ValueError:
        pass
tree = creator.CreateKinematicTree(listOfTreeLinks=Links())
for (linkNumber, localPosition) in [(4, [0, 0, 0]), (-1, [0, 0, 0]), (0, [0, 0])]:
    try:
        creator.AddKinematicTreeMarker(tree, linkNumber, localPosition)
        Check(False, 'link ' + str(linkNumber) + ', local position ' + str(localPosition) + ' not refused')
    except ValueError:
        pass

u = round(u, 8) + testError #rounded: the explicit and implicit results agree to the error of the iterations, not to the last bit
exu.Print('solution of userKinematicTreeMarkerTest=', u)
exu.sys['testResult'] = u
