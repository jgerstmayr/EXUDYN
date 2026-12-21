#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The Puma560 of the example serialRobotTSD.py in redundant coordinates, its joints driven by the stiff PD
#           controllers of ObjectConnectorTorsionalSpringDamper, solved with full Newton (a Jacobian in every
#           iteration): the Jacobian of the spring-dampers between the rotating links contains the derivative of the
#           damping torque by the coordinates through the angular velocities, about a third of their stiffness here,
#           without which Newton diverges after 0.05 s. The first 0.2 s of the trajectory in the test, the full
#           trajectory when run directly; the result is the sum of the joint torques at the end, the Newton
#           iterations are in the solver statistics of the test suite.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import ObjectGround, MarkerBodyRigid
from exudyn.robotics import Robot, RobotBase
from exudyn.robotics.models import ManipulatorPuma560, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration

import numpy as np
from math import pi

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

robot = LinkDict2Robot(ManipulatorPuma560(), robotClass=Robot(gravity=[0, 0, -9.81], base=RobotBase()))

#the trajectory of serialRobotTSD.py, with rotations of more than pi
q0 = [0, 0, 0, 0, 0, 0]
q1 = [0, pi/8, pi*0.75, 0, pi/8, 0]
q2 = [pi, -pi, -pi*0.5, 1.5*pi, -pi*2, pi*2]
q3 = [3*pi, 0, -0.25*pi, 0, 0, 0]
trajectory = Trajectory(initialCoordinates=q0, initialTime=0)
trajectory.Add(ProfileConstantAcceleration(q3, 0.25))
trajectory.Add(ProfileConstantAcceleration(q1, 0.25))
trajectory.Add(ProfileConstantAcceleration(q2, 0.25))
trajectory.Add(ProfileConstantAcceleration(q0, 0.25))

objectGround = mbs.AddObject(ObjectGround(referencePosition=[0, 0, 0]))
baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround))
robotDict = robot.CreateRedundantCoordinateMBS(mbs, baseMarker=baseMarker)

robot.SetControl(trajectory, compensation='static')
mbs.SetPreStepUserFunction(robot.PreStepControl)
sensors = robot.AddSensors(mbs, [exu.OutputVariableType.Force])

mbs.Assemble()

tEnd = 0.2 if testIsActive else 1.25
h = 0.002
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.write = not testIsActive
simulationSettings.solution.sensors.writePeriod = h
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.newton.useModifiedNewton = False #full Newton: a Jacobian in every iteration
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True

mbs.SolveDynamic(simulationSettings, storeSolver=True)

f = mbs.GetSensorValues(sensors[exu.OutputVariableType.Force])
iterationsPerStep = mbs.sys['dynamicSolver'].it.newtonStepsCount/simulationSettings.timeIntegration.numberOfSteps
exu.Print('torques at tEnd=', np.sum(np.abs(f)), ', Newton iterations per step', iterationsPerStep)

if not testIsActive:
    mbs.SolutionViewer()

testResult = np.sum(np.abs(f))
exu.Print('solution of serialRobotFullNewtonTest=', testResult)
exu.sys['testResult'] = testResult
