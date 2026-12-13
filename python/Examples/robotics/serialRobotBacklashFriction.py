#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A serial robot with four revolute joints - a turret about the vertical axis, shoulder, elbow and wrist about
#           horizontal axes - of rigid bodies and CreateRevoluteJoint; each joint gets the features of its axis by
#           JointAxisFeatures: a PD servo whose set values are the desired angle and velocity, written into the
#           connector of the axis in a PreStepUserFunction, the play of a gear (backlash) between the servo and the
#           link, and dry friction (bristle model). The desired motion is a trajectory through five waypoints,
#           blended so that the robot does not stop at them (Trajectory.FromWaypoints); the turret turns by 1.25 turns
#           on it. The scopes of the render window show the desired and the real angles and velocities while the
#           simulation runs, the desired ones by SensorUserFunction from the trajectory, the real ones by SensorMarker
#           on the joint coordinate (the MarkerBodiesRelativeRotationCoordinate of the axis, with its data node
#           continuing the angle over the turns), and the tracking errors, in which the play and the friction show:
#           each link lags by about half the play, plus the deflection of the servo under gravity and friction, and
#           crosses the play where its torque changes sign. A SensorObject with RotationVector on the turret joint
#           measures its rotation over the turns, too.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface, rigidBodyUtilities and JointAxisFeatures
import exudyn.graphics as graphics
from exudyn.robotics.motion import Trajectory
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
OVT = exu.OutputVariableType

gravity = [0, 0, -9.81]
density = 2700 #aluminium

#the robot in its reference configuration, all joint angles 0: the upper arm upright, the forearm horizontal along x,
#the hand pointing down; the joints at the points jointPoints, about the axes jointAxes
jointPoints = [[0, 0, 0.3], [0, 0, 0.5], [0, 0, 1.0], [0.5, 0, 1.0]]
jointAxes = [[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0]]
#the links as bricks: center and size
links = [([0, 0, 0.4], [0.24, 0.24, 0.2]),    #turret
         ([0, 0, 0.75], [0.1, 0.1, 0.5]),     #upper arm
         ([0.25, 0, 1.0], [0.5, 0.08, 0.08]), #forearm
         ([0.5, 0, 0.9], [0.06, 0.06, 0.2])]  #hand
colors = [graphics.color.grey, graphics.color.orange, graphics.color.dodgerblue, graphics.color.red]

oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=2.4),
                                             graphics.Cylinder([0, 0, 0], [0, 0, 0.29], radius=0.15, color=graphics.color.darkgrey)])
bodies = [oGround]
for ((center, size), color) in zip(links, colors):
    bodies += [mbs.CreateRigidBody(inertia=InertiaCuboid(density, size), referencePosition=center, gravity=gravity,
                                   graphicsDataList=[graphics.Brick(size=size, color=color)])]

#the axes: a PD servo acting on the link through a gear with play - P is the stiffness at the flanks
#(backlashStiffness; stiffness 0 inside the play), D the damping against the desired velocity -, and dry friction by
#the bristle model, which needs stickingStiffness (implicit solver)
backlash = 0.01            #rad, the play of each gear
P = [2e4, 4e4, 2e4, 2e3]   #Nm/rad
D = [400, 600, 300, 20]    #Nms/rad
friction = [8, 10, 6, 1]   #Nm, sliding
joints = []
for i in range(4):
    axisFeatures = JointAxisFeatures(damping=D[i], backlash=backlash, backlashStiffness=P[i], backlashDamping=0.,
                                     dynamicFriction=friction[i], staticFriction=0.2*friction[i],
                                     stickingStiffness=50*P[i], stickingDamping=D[i])
    joints += [mbs.CreateRevoluteJoint(name='joint'+str(i+1), itemNumbers=[bodies[i], bodies[i+1]], position=jointPoints[i],
                                       axis=jointAxes[i], axisFeatures=axisFeatures, axisRadius=0.06, axisLength=0.14)]
servos = [joint.createInfo.axisConnectorNumber for joint in joints] #the connectors of the axes, with servo, play and friction

#the desired motion: from waypoint to waypoint, blended (blend='auto'): each motion starts while the one before
#decelerates, so that the robot passes near the waypoints without stopping; the turret turns 1.25 times
waypoints = [[0,          0,    0,    0],
             [0.5*np.pi,  0.5,  0.6, -0.6],
             [1.25*np.pi, -0.3, 0.9,  0.4],
             [2.0*np.pi,  0.6, -0.4,  0.9],
             [2.5*np.pi,  0,    0,    0]]
trajectory = Trajectory.FromWaypoints(waypoints, maxVelocities=[2.5, 1.2, 1.5, 2.], maxAccelerations=[4, 3, 4, 6],
                                      blend='auto', initialTime=0.2)
tEnd = trajectory.GetTimes()[-1] + 0.5

def PreStepUserFunction(mbs, t):
    [q, q_t, q_tt] = trajectory.Evaluate(t)
    for i in range(4):
        mbs.SetObjectParameter(servos[i], 'offset', q[i])          #the desired angle
        mbs.SetObjectParameter(servos[i], 'velocityOffset', q_t[i]) #the desired velocity
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#the sensors of each joint; the scopes plot what the sensors store (storeInternal=True), the legend shows their names
def DesiredSensor(name, i, level):
    """a SensorUserFunction of the trajectory: angle (level 0) or velocity (level 1) of joint i"""
    return mbs.AddSensor(SensorUserFunction(name=name, storeInternal=True,
                         sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration: [trajectory.Evaluate(t)[level][i]]))
sDesired = [DesiredSensor('q'+str(i+1)+' desired', i, 0) for i in range(4)]
sDesired_t = [DesiredSensor('q'+str(i+1)+'_t desired', i, 1) for i in range(4)]
#the joint coordinates: the marker of the axis, createInfo.axisMarkerNumber, is a MarkerBodiesRelativeRotationCoordinate
#with a data node, which continues the angle over the turns; the marker gives Coordinates and Coordinates_t (no
#RotationVector, which belongs to the joint, see sTurret below)
sAngles = [mbs.AddSensor(SensorMarker(name='q'+str(i+1), markerNumber=joint.createInfo.axisMarkerNumber, storeInternal=True,
                                      outputVariableType=OVT.Coordinates)) for (i, joint) in enumerate(joints)]
sVelocities = [mbs.AddSensor(SensorMarker(name='q'+str(i+1)+'_t', markerNumber=joint.createInfo.axisMarkerNumber,
                                          storeInternal=True, outputVariableType=OVT.Coordinates_t)) for (i, joint) in enumerate(joints)]
#the tracking errors, desired minus real
def ErrorSensor(i):
    """a SensorUserFunction of the tracking error of joint i"""
    return mbs.AddSensor(SensorUserFunction(name='q'+str(i+1)+' error', sensorNumbers=[sAngles[i]], storeInternal=True,
                         sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration:
                             [trajectory.Evaluate(t)[0][i] - mbs.GetSensorValues(sensorNumbers[0], configuration=configuration)]))
sErrors = [ErrorSensor(i) for i in range(4)]
#the rotation of the turret joint over the turns: RotationVector of the joint, the rotation of its frame J1 relative to J0,
#continued from the last stored row; its component 2 is the angle about the axis z
sTurret = mbs.AddSensor(SensorObject(name='turret', objectNumber=joints[0], storeInternal=True, outputVariableType=OVT.RotationVector))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
stepSize = 1e-3
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = True #steps to the flanks of the play
simulationSettings.timeIntegration.realtime.active = not exu.special.userInterface.suppressRenderer #without a window as fast as possible
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 5e-3

#the scopes: desired and real angles of turret and shoulder, their velocities, and the tracking errors of all joints
window = SC.visualizationSettings.view0.window
window.renderWindowSize = [1600, 1000]
window.showScopes = True
window.scope0.sensors = [[sDesired[0], 0], [sAngles[0], 0], [sDesired[1], 0], [sAngles[1], 0]]
window.scope0.yLabel = 'angle (rad)'
window.scope1.sensors = [[sDesired_t[0], 0], [sVelocities[0], 0], [sDesired_t[1], 0], [sVelocities[1], 0]]
window.scope1.yLabel = 'velocity (rad/s)'
window.scope2.sensors = [[sError, 0] for sError in sErrors]
window.scope2.yLabel = 'desired - real (rad)'
window.scope2.minMaxY = [-0.012, 0.012]
for scope in [window.scope0, window.scope1, window.scope2]:
    scope.minMaxX = [0, tEnd]
SC.visualizationSettings.sensors.scopes.fontSizeFactor = 1.2
#the half play as lines in the scope of the errors: a link resting on a flank lags by it, plus the elastic deflection
SC.renderer.scopes.SetGraphics([{'type': 'Line', 'scope': 2, 'points': [[0, y], [tEnd, y]], 'color': [0.5, 0.5, 0.5, 1],
                                 'width': 1, 'name': 'half play' if y > 0 else ''} for y in [0.5*backlash, -0.5*backlash]])

SC.visualizationSettings.loads.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.connectors.showJointAxes = False
SC.visualizationSettings.view0.scene.drawWorldBasis = False
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixZ(0.5*np.pi + 0.5) @ RotationMatrixX(0.5*np.pi - 0.4) #from the front, above
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.position = [1, -1, 3, 0]
SC.visualizationSettings.openGL.light0.shadow = 0.3

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

turret = mbs.GetSensorStoredData(sTurret)
exu.Print('final joint angles:', np.round([mbs.GetSensorStoredData(s)[-1, 1] for s in sAngles], 5))
exu.Print('turret: RotationVector', round(float(turret[-1, 3]), 5), ', the joint coordinate', round(float(mbs.GetSensorStoredData(sAngles[0])[-1, 1]), 5),
          ', desired', round(waypoints[-1][0], 5))
exu.Print('largest tracking errors:', np.round([np.max(np.abs(mbs.GetSensorStoredData(s)[:, 1])) for s in sErrors], 5))

#the animation shows the scopes up to its time
mbs.SolutionViewer()
