#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The Puma560 of exudyn.robotics.models as a serial robot in minimal coordinates (ObjectKinematicTree) or,
#           with useKinematicTree = False, in redundant coordinates (rigid bodies and joints, see also
#           serialRobotTSD.py); both give the same motion. The robot follows a trajectory of four point-to-point
#           motions by Robot.SetControl and PreStepControl, the PD control of the model with the static
#           compensation of gravity; the joint angles and torques are measured by Robot.AddSensors and plotted with
#           PlotSensor. At the end, the graphics of the scene are drawn by matplotlib (PlotImage).
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2022-06-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
from exudyn.itemInterface import ObjectGround, MarkerBodyRigid
from exudyn.robotics import Robot, RobotBase, VRobotBase, RobotTool, VRobotTool
from exudyn.robotics.models import ManipulatorPuma560, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration

import numpy as np
from math import pi

SC = exu.SystemContainer()
mbs = SC.AddSystem()

useKinematicTree = True #False: the redundant coordinate model

#the base with the axes of the global frame, and a gripper as tool
graphicsBaseList = [graphics.Brick([0,0,-0.15], [0.12,0.12,0.1], graphics.color.grey),
                    graphics.Cylinder([0,0,0], [0.5,0,0], 0.0025, graphics.color.red),
                    graphics.Cylinder([0,0,0], [0,0.5,0], 0.0025, graphics.color.green),
                    graphics.Cylinder([0,0,0], [0,0,0.5], 0.0025, graphics.color.blue),
                    graphics.Cylinder([0,0,-0.1], [0,0,0.1], 0.05, graphics.colorList[0])] #belongs to the first link
ty = 0.03
tz = 0.04
zOff = -0.05
toolSize = [0.05,0.5*ty,0.06]
graphicsToolList = [graphics.Cylinder(pAxis=[0,0,zOff], vAxis=[0,0,tz], radius=ty*1.5, color=graphics.color.red),
                    graphics.Brick([0,ty,1.5*tz+zOff], toolSize, graphics.color.grey),
                    graphics.Brick([0,-ty,1.5*tz+zOff], toolSize, graphics.color.grey)]

#the Puma560 with its PD control values (models.py); gravity, base and tool from the robot given
robot = LinkDict2Robot(ManipulatorPuma560(),
                       robotClass=Robot(gravity=[0,0,-9.81],
                                        base=RobotBase(visualization=VRobotBase(graphicsData=graphicsBaseList)),
                                        tool=RobotTool(HT=exu.HT(translation=[0,0,0.1]),
                                                       visualization=VRobotTool(graphicsData=graphicsToolList))))

#configurations and trajectory, starting at rest in q0
q0 = [0,0,0,0,0,0] #zero angle configuration
q1 = [0, pi/8, pi*0.5, 0,pi/8,0]
q2 = [0.8*pi,-0.8*pi, -pi*0.5,0.75*pi,-pi*0.4,pi*0.4]
q3 = [0.5*pi,0,-0.25*pi,0,0,0]
robot.q0 = q0

trajectory = Trajectory(initialCoordinates=q0, initialTime=0)
trajectory.Add(ProfileConstantAcceleration(q3,0.25))
trajectory.Add(ProfileConstantAcceleration(q1,0.25))
trajectory.Add(ProfileConstantAcceleration(q2,0.25))
trajectory.Add(ProfileConstantAcceleration(q0,0.25))

#the model, its control and its sensors
if useKinematicTree:
    robotDict = robot.CreateKinematicTree(mbs)
else:
    objectGround = mbs.AddObject(ObjectGround(referencePosition=[0,0,0]))
    baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround))
    robotDict = robot.CreateRedundantCoordinateMBS(mbs, baseMarker=baseMarker)

robot.SetControl(trajectory, compensation='static')
mbs.SetPreStepUserFunction(robot.PreStepControl)
sensors = robot.AddSensors(mbs, [exu.OutputVariableType.Coordinates, exu.OutputVariableType.Force])

mbs.Assemble()

SC.visualizationSettings.connectors.showJointAxes = True
SC.visualizationSettings.connectors.jointAxesLength = 0.02
SC.visualizationSettings.connectors.jointAxesRadius = 0.002
SC.visualizationSettings.nodes.showBasis = True
SC.visualizationSettings.nodes.basisSize = 0.1
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.general.autoFitScene = False
SC.visualizationSettings.view0.window.renderWindowSize = [1920,1200]

tEnd = 1.25
h = 0.001
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.writePeriod = 0.005
simulationSettings.solution.sensors.writePeriod = 0.005
simulationSettings.solution.file.binary = True
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.show.statistics = True
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True

mbs.SolveDynamic(simulationSettings)

q = mbs.GetSensorValues(sensors[exu.OutputVariableType.Coordinates])
exu.Print("rotations at tEnd=", np.sum(q), ',', q)
f = mbs.GetSensorValues(sensors[exu.OutputVariableType.Force])
exu.Print("torques at tEnd=", np.sum(f), ',', f)

mbs.SolutionViewer() #the stored solution, replayed in the render window

mbs.PlotSensor(sensors[exu.OutputVariableType.Coordinates], components=list(range(6)),
               labels=['q'+str(i) for i in range(6)], title='joint angles', closeAll=True)
mbs.PlotSensor(sensors[exu.OutputVariableType.Force], components=list(range(6)),
               labels=['tau'+str(i) for i in range(6)], title='joint torques')

#the graphics of the scene drawn by matplotlib, without render window; matplotlib draws hidden triangles as well
from exudyn.plot import PlotImage
data = SC.renderer.GetGraphicsData()
PlotImage(data, triangleEdgeWidths=0, plot3D=True, trianglesAsLines=False,
          fileName='solution/serialRobotKinematicTree_PlotImage.pdf')
