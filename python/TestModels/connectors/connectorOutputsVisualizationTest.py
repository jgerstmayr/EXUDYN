#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  GetObjectOutput of connectors in ConfigurationType.Visualization: during a simulation, a postStepUserFunction
#           puts the state of its previous call into the visualization state - lagging behind, as when drawn - and every
#           output variable of the spring-dampers, the gravity connector, the joints, the journal bearing and two
#           contacts in the visualization configuration must equal the one computed in the current configuration of
#           that call; ConstraintEquation raises in the visualization configuration, and so do the connectors whose
#           outputs depend on more than their markers (a coordinate marker, the data of a contact of spheres, the
#           continuous angle of a torsional spring), and all connectors in ConfigurationType.Initial. After the solve,
#           without a render window, the visualization state is the end state: every output in the visualization
#           configuration equals the one in the current configuration.
#           The result is the number of the compared outputs plus the number of the refused ones, plus the number of
#           the outputs compared after the solve.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

OV = exu.OutputVariableType
CT = exu.ConfigurationType

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.AddObject(ObjectGround())
g = [0, -9.81, 0]

def RigidBody(position, velocity=[0, 0, 0], angularVelocity=[0, 0, 0], mass=1, inertia=[0.01, 0.01, 0.01, 0, 0, 0]):
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=position + eulerParameters0,
                                       initialVelocities=velocity + list(AngularVelocity2EulerParameters_t(angularVelocity, eulerParameters0))))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=mass, inertia=inertia))
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=g))
    return body

def Marker(body, position=[0, 0, 0], rotation=np.eye(3)):
    return mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(rotation=rotation, translation=position)))

def MarkerGround(position=[0, 0, 0], rotation=np.eye(3)):
    return Marker(oGround, position, rotation)

connectors = []
#a pendulum on a revolute joint, a second link on a spherical joint, a spring-damper and a Cartesian spring-damper to it
b1 = RigidBody([0.5, 0, 0], velocity=[0, 0.5, 0], angularVelocity=[0, 0, 1])
connectors.append(mbs.AddObject(ObjectJointRevoluteZ(markerNumbers=[MarkerGround(), Marker(b1, [-0.5, 0, 0])])))
b2 = RigidBody([1.5, 0, 0], velocity=[0, 1, 0])
connectors.append(mbs.AddObject(ObjectJointSpherical(markerNumbers=[Marker(b1, [0.5, 0, 0]), Marker(b2, [-0.5, 0, 0])])))
connectors.append(mbs.AddObject(ObjectConnectorSpringDamper(markerNumbers=[MarkerGround([2, 0.5, 0]), Marker(b2, [0.5, 0, 0])],
                                                            stiffness=100, damping=1, referenceLength=1)))
connectors.append(mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[MarkerGround([1.5, 0, 0]), Marker(b2)],
                                                                     stiffness=[50, 20, 30], damping=[1, 1, 1])))
#a slider on a prismatic joint, with a linear spring-damper along its axis and a rigid-body spring-damper
b3 = RigidBody([0, -1, 0], velocity=[0.5, 0, 0])
connectors.append(mbs.AddObject(ObjectJointPrismaticX(markerNumbers=[MarkerGround([0, -1, 0]), Marker(b3)])))
connectors.append(mbs.AddObject(ObjectConnectorLinearSpringDamper(markerNumbers=[MarkerGround([0, -1, 0]), Marker(b3)],
                                                                  stiffness=40, damping=0.5)))
b4 = RigidBody([0, -2, 0], angularVelocity=[0.3, 0.2, 0.5])
connectors.append(mbs.AddObject(ObjectConnectorRigidBodySpringDamper(markerNumbers=[MarkerGround([0, -2, 0]), Marker(b4)],
                                                                     stiffness=np.diag([100, 200, 300, 5, 6, 7]), damping=np.diag([1, 1, 1, 0.1, 0.1, 0.1]))))
#a generic joint with free rotation about z and free translation along x, a helical joint
b5 = RigidBody([0, -3, 0], velocity=[0.2, 0, 0], angularVelocity=[0, 0, 2])
connectors.append(mbs.AddObject(ObjectJointGeneric(markerNumbers=[MarkerGround([0, -3, 0]), Marker(b5)], constrainedAxes=[0, 1, 1, 1, 1, 0])))
b6 = RigidBody([0, -4, 0], velocity=[0, 0, 0.3], angularVelocity=[0, 0, 3])
connectors.append(mbs.AddObject(ObjectJointHelicalZ(markerNumbers=[MarkerGround([0, -4, 0]), Marker(b6)], pitch=0.1)))
#gravity between two bodies
connectors.append(mbs.AddObject(ObjectConnectorGravity(markerNumbers=[Marker(b5), Marker(b6)], mass0=1e9, mass1=1e9)))
#a distance constraint of a mass point
nPoint = mbs.AddNode(NodePoint(referenceCoordinates=[3, 0, 0], initialVelocities=[1, 0, 0]))
oPoint = mbs.AddObject(ObjectMassPoint(nodeNumber=nPoint, mass=1))
mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=g))
connectors.append(mbs.AddObject(ObjectConnectorDistance(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[3, 1, 0])), mPoint], distance=1)))
#planar joints
for joint, velocities in [(ObjectJointRevolute2D, [-0.25, 0, 0.5]), (ObjectJointPrismatic2D, [0.3, 0, 0])]:
    node2D = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[5, len(connectors), 0], initialVelocities=velocities))
    body2D = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node2D, mass=1, inertia=0.1))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node2D)), loadVector=[1, -2, 0]))
    m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[5, len(connectors) - 0.5, 0]))
    m1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body2D, localPosition=[0, -0.5, 0]))
    if joint is ObjectJointRevolute2D:
        connectors.append(mbs.AddObject(joint(markerNumbers=[m0, m1])))
    else:
        m0 = MarkerGround([5, len(connectors) - 0.5, 0])
        m1 = Marker(body2D, [0, -0.5, 0])
        connectors.append(mbs.AddObject(joint(markerNumbers=[m0, m1], axisMarker0=[1, 0, 0], normalMarker1=[0, 1, 0], constrainRotation=True)))
#a journal floating in a bearing
R, c = 0.02, 1e-4
journal = RigidBody([0, -6, 0], angularVelocity=[0, 0, 100], mass=10, inertia=[1e-3, 1e-3, 2e-3, 0, 0, 0])
connectors.append(mbs.AddObject(ObjectJournalBearing(markerNumbers=[Marker(journal), MarkerGround([0, -6, 0])], journalRadius=R,
                                                     bearingRadius=R + c, bearingLength=0.01, viscosity=0.04, contactStiffness=1e8, contactDamping=1e3)))
#a cube on a box and a disc on a cylinder, both falling into contact (gravity along -y)
def Box(size):
    points = [[sx*size[0]/2, sy*size[1]/2, sz*size[2]/2] for sz in [-1, 1] for sy in [-1, 1] for sx in [-1, 1]]
    triangles = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]
    return points, triangles
cube = RigidBody([0, -7.69, 0], velocity=[0.1, 0, 0], mass=8, inertia=[0.05, 0.05, 0.05, 0, 0, 0])
points0, triangles0 = Box([0.2, 0.2, 0.2])
points1, triangles1 = Box([1, 0.4, 1])
connectors.append(mbs.AddObject(ObjectContactConvexConvex(markerNumbers=[Marker(cube), MarkerGround([0, -8, 0])],
                                                          nodeNumber=mbs.AddNode(NodeGenericData(numberOfDataCoordinates=24, initialCoordinates=[0]*24)),
                                                          points0=points0, triangles0=triangles0, points1=points1, triangles1=triangles1,
                                                          contactStiffness=1e5, contactDamping=1e3, dynamicFriction=0.2)))
disc = RigidBody([0.05, -8.69, 0], mass=3, inertia=[0.01, 0.01, 0.015, 0, 0, 0])
connectors.append(mbs.AddObject(ObjectContactCylinderCylinder(markerNumbers=[Marker(disc), MarkerGround([0, -9, 0], RotationMatrixY(0.5*np.pi))],
                                                              nodeNumber=mbs.AddNode(NodeGenericData(numberOfDataCoordinates=12, initialCoordinates=[0]*12)),
                                                              cylindersRadii=[0.1, 0.2], cylindersLengths=[0.1, 1], contactStiffness=1e5, contactDamping=1e3)))

#connectors refused in the visualization configuration
refused = []
nCoordinate = mbs.AddNode(Node1D(referenceCoordinates=[0]))
mbs.AddObject(ObjectMass1D(nodeNumber=nCoordinate, mass=1))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
refused.append(mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mGroundCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nCoordinate, coordinate=0))])))
b7 = RigidBody([0, -11, 0], angularVelocity=[0, 0, 1])
mbs.AddObject(ObjectJointRevoluteZ(markerNumbers=[MarkerGround([0, -11, 0]), Marker(b7)]))
refused.append(mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[MarkerGround([0, -11, 0]), Marker(b7)], stiffness=1, damping=0.1)))
sphere = RigidBody([0, -11.89, 0])
refused.append(mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[Marker(sphere), MarkerGround([0, -12, 0])],
                                                       nodeNumber=mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0.1, 0, 0, 0])),
                                                       spheresRadii=[0.1, 0.1], contactStiffness=1e5, contactDamping=1e3)))

results = {'compared': set(), 'refused': set(), 'maxError': 0.} #the pairs of item and output variable
previous = {} #the state and the current outputs of the previous comparison
def CompareOutputs(mbs):
    #the visualization state lags behind, as when drawn: the state of the previous comparison, whose current outputs are known
    state = mbs.systemData.GetSystemState(CT.Current)
    if previous:
        mbs.systemData.SetSystemState(previous['state'], CT.Visualization)
    outputs = {}
    for o in connectors:
        for variableType in OV.__members__.values():
            try:
                outputs[(o, variableType)] = np.array(mbs.GetObjectOutput(o, variableType, CT.Current))
            except exu.ExudynError:
                continue #not an output variable of this connector
            if previous and variableType == OV.ConstraintEquation:
                try:
                    mbs.GetObjectOutput(o, variableType, CT.Visualization)
                except exu.NotImplementedFeatureError:
                    results['refused'].add((o, variableType))
            elif previous:
                visualization = np.array(mbs.GetObjectOutput(o, variableType, CT.Visualization))
                error = np.max(np.abs(visualization - previous['outputs'][(o, variableType)]), initial=0.)
                if error != 0:
                    exu.Print('output', variableType, 'of', mbs.GetObject(o)['objectType'], 'differs by', error)
                results['maxError'] = max(results['maxError'], error)
                results['compared'].add((o, variableType))
    for o in refused:
        try:
            mbs.GetObjectOutput(o, OV.Force, CT.Visualization)
        except exu.NotImplementedFeatureError:
            results['refused'].add((o, OV.Force))
    previous['state'] = state
    previous['outputs'] = outputs

def PostStep(mbs, t):
    if round(t*1000) % 50 == 0: #about every 50th step
        CompareOutputs(mbs)
    return True
mbs.SetPostStepUserFunction(PostStep)

mbs.Assemble()

#the initial configuration is refused for all connectors
initialRefused = 0
try:
    mbs.GetObjectOutput(connectors[0], OV.Force, CT.Initial)
except exu.ExudynError:
    initialRefused = 1

simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.numberOfSteps = 200
simulationSettings.timeIntegration.endTime = 0.2
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)

#after the solve without a render window, the visualization state is the end state
endCompared = 0
for (o, variableType) in results['compared']:
    current = np.array(mbs.GetObjectOutput(o, variableType, CT.Current))
    visualization = np.array(mbs.GetObjectOutput(o, variableType, CT.Visualization))
    error = np.max(np.abs(visualization - current), initial=0.)
    if error != 0:
        exu.Print('after the solve, output', variableType, 'of', mbs.GetObject(o)['objectType'], 'differs by', error)
    results['maxError'] = max(results['maxError'], error)
    endCompared += 1

exu.Print('compared outputs:', len(results['compared']), '+', endCompared, ', max. difference:', results['maxError'], ', refused:', len(results['refused']), '+', initialRefused)
u = len(results['compared']) + len(results['refused']) + initialRefused + endCompared
if results['maxError'] != 0:
    u += 1e3
exu.Print('solution of connectorOutputsVisualizationTest =', u)
exu.sys['testResult'] = u
