#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The forces in the joints of a serial robot: the Puma560 of exudyn.robotics.models as ObjectKinematicTree
#           carries a payload of 5 kg, a load at its tool, along a trajectory of point-to-point motions. A
#           SensorKinematicTree with jointReaction=True on every link measures the force and the torque the parent
#           link transmits through the joint, in the frame of the link (ForceLocal, TorqueLocal), as a force sensor
#           in the joint would: its component along the joint axis is the drive torque of the PD control and the
#           dynamic compensation (Robot.AddSensors), the others are the loads of the bearing. The script checks the
#           axis component against the drive torques and plots the drive torques, the radial bearing forces and
#           the bending torques of the joints.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixZ
from exudyn.itemInterface import MarkerKinematicTreeRigid, LoadForceVector, SensorKinematicTree
from exudyn.robotics import Robot, RobotBase, VRobotBase, RobotTool, VRobotTool
from exudyn.robotics.models import ManipulatorPuma560, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration

import numpy as np
from math import pi

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#the robot with a payload drawn at its tool
payloadMass = 5
pTool = [0,0,0.1]   #the tool center point in the frame of the last link
graphicsBaseList = [graphics.Brick([0,0,-0.15], [0.12,0.12,0.1], graphics.color.grey),
                    graphics.Cylinder([0,0,-0.1], [0,0,0.1], 0.05, graphics.colorList[0])]
graphicsToolList = [graphics.Brick(pTool, [0.08,0.08,0.08], graphics.color.orange)]
robot = LinkDict2Robot(ManipulatorPuma560(),
                       robotClass=Robot(gravity=[0,0,-9.81],
                                        base=RobotBase(visualization=VRobotBase(graphicsData=graphicsBaseList)),
                                        tool=RobotTool(HT=exu.HT(translation=pTool),
                                                       visualization=VRobotTool(graphicsData=graphicsToolList))))
nLinks = robot.NumberOfLinks()

q0 = [0,0,0,0,0,0]
q1 = [0.5*pi, 0.25*pi, -0.25*pi, 0, 0.25*pi, 0]
q2 = [-0.25*pi, -0.25*pi, 0.5*pi, 0.5*pi, -0.25*pi, 0]
robot.q0 = q0
trajectory = Trajectory(initialCoordinates=q0, initialTime=0)
trajectory.Add(ProfileConstantAcceleration(q1, 0.5))
trajectory.Add(ProfileConstantAcceleration(q2, 0.5))
trajectory.Add(ProfileConstantAcceleration(q0, 0.5))

robotDict = robot.CreateKinematicTree(mbs)
oKT = robotDict['objectKinematicTree']
robot.SetControl(trajectory, compensation='dynamic')
mbs.SetPreStepUserFunction(robot.PreStepControl)

#the payload as its weight at the tool, a load on a marker of the last link; the compensation does not know it
mTool = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=oKT, linkNumber=nLinks-1, localHT=exu.HT(translation=pTool)))
mbs.AddLoad(LoadForceVector(markerNumber=mTool, loadVector=[0,0,-9.81*payloadMass]))

#the drive torques, and the force and the torque in each joint, in the frame of its link
driveSensor = robot.AddSensors(mbs, [exu.OutputVariableType.Force])[exu.OutputVariableType.Force]
jointForceSensors = []
jointTorqueSensors = []
for i in range(nLinks):
    jointForceSensors += [mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=i, jointReaction=True,
                                                            outputVariableType=exu.OutputVariableType.ForceLocal,
                                                            storeInternal=True))]
    jointTorqueSensors += [mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=i, jointReaction=True,
                                                             outputVariableType=exu.OutputVariableType.TorqueLocal,
                                                             storeInternal=True))]

mbs.Assemble()

SC.visualizationSettings.loads.show = False
SC.visualizationSettings.sensors.show = False
SC.visualizationSettings.bodies.kinematicTree.frameSize = 0.1 #the frames of the links, in which the joint forces are given
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixZ(0.5*np.pi + 0.5) @ RotationMatrixX(0.5*np.pi - 0.4)
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.view0.window.renderWindowSize = [1600,1200]

tEnd = 1.75
h = 0.002
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = h
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True

mbs.SolveDynamic(simulationSettings)

#the revolute joints of the Puma560 turn about the z-axis of their link: the z-component of the joint torque is
#the drive torque, up to the tolerance of the Newton iteration, with which the accelerations are computed
drive = mbs.GetSensorStoredData(driveSensor)[:,1:]
torques = [mbs.GetSensorStoredData(s)[:,1:] for s in jointTorqueSensors]
forces = [mbs.GetSensorStoredData(s)[:,1:] for s in jointForceSensors]
axisError = max(np.max(np.abs(torques[i][:,2] - drive[:,i])) for i in range(nLinks))/np.max(np.abs(drive))
exu.Print('largest difference of the axis torques and the drive torques, relative:', axisError)
for i in range(nLinks):
    exu.Print('joint', i, ': drive torque up to', round(np.max(np.abs(drive[:,i])),1),
              'Nm, radial force up to', round(np.max(np.linalg.norm(forces[i][:,0:2], axis=1)),1),
              'N, bending torque up to', round(np.max(np.linalg.norm(torques[i][:,0:2], axis=1)),1), 'Nm')

mbs.SolutionViewer()

#the drive torques, the radial forces and the bending torques of the bearings, over time
import matplotlib.pyplot as plt
t = mbs.GetSensorStoredData(driveSensor)[:,0]
(fig, axes) = plt.subplots(3, 1, sharex=True, figsize=(8,9))
for i in range(nLinks):
    axes[0].plot(t, drive[:,i], label='joint '+str(i))
    axes[1].plot(t, np.linalg.norm(forces[i][:,0:2], axis=1), label='joint '+str(i))
    axes[2].plot(t, np.linalg.norm(torques[i][:,0:2], axis=1), label='joint '+str(i))
axes[0].set_ylabel('drive torque (Nm)')
axes[1].set_ylabel('radial force (N)')
axes[2].set_ylabel('bending torque (Nm)')
axes[2].set_xlabel('time (s)')
for ax in axes:
    ax.grid(True)
axes[0].legend(ncol=3)
plt.tight_layout()
plt.show()
