#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.SolveKinematic as inverse dynamics of a robot: the Puma 560 as redundant coordinate model
#           (Robot.CreateRedundantCoordinateMBS), its six joint coordinates prescribed by CoordinateConstraints on the
#           joint coordinate markers; the joint torques, measured by the sensors Force of the drives, against
#           Robot.InverseDynamics (recursive Newton-Euler) at the prescribed joint motion; the joint torque is the
#           negative of the measured force of the drive.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.cMath as cMath
from exudyn.robotics import Robot
from exudyn.robotics.models import ManipulatorPuma560, LinkDict2Robot
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
q0 = np.array([0., 0.4, -0.8, 0., 0.5, 0.])     #the configuration at t = 0
amplitude = np.array([0.8, 0.4, 0.5, 1., 0.6, 1.2])
omega = np.array([1., 1.5, 2., 2.5, 3., 1.2])

def JointMotion(t):
    """the prescribed joint coordinates, velocities and accelerations"""
    return (q0 + amplitude*cMath.sin(omega*t), amplitude*omega*cMath.cos(omega*t), -amplitude*omega**2*cMath.sin(omega*t))

robot = LinkDict2Robot(ManipulatorPuma560())
for link in robot.links:
    link.PDcontrol = (0., 0.) #no control: the drives move the joints
robot.q0 = q0
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
    graphics.CheckerBoard(point=[0, 0, -0.7], size=2.5, nTiles=10)])))
robotModel = robot.CreateRedundantCoordinateMBS(mbs, mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)))
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
driveSensors = []
for i, marker in enumerate(robotModel['jointCoordinateMarkerList']):
    oDrive = mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, marker],
                           offsetUserFunction=lambda mbs, t, itemNumber, offset, i=i: JointMotion(t)[0][i]))
    driveSensors += [mbs.AddSensor(SensorObject(objectNumber=oDrive, outputVariableType=exu.OutputVariableType.Force,
                                                storeInternal=True))]
mbs.Assemble()

settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = 2
settings.kinematicSolver.numberOfSteps = 40
settings.kinematicSolver.verboseMode = 0
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
result = mbs.SolveKinematic(settings, outputs=[{'marker': marker, 'variableType': exu.OutputVariableType.Coordinates}
                                               for marker in robotModel['jointCoordinateMarkerList']])
t = result['time']
qError = max(np.max(np.abs(result['outputs'][k] - JointMotion(t[k])[0])) for k in range(len(t)))
torques = -np.array([mbs.GetSensorStoredData(sensor)[:, 1] for sensor in driveSensors]).T #the joint torques
torquesRNE = np.array([robot.InverseDynamics(*JointMotion(tk)) for tk in t])
scale = np.max(np.abs(torquesRNE))
torqueError = np.max(np.abs(torques - torquesRNE))
exu.Print('robot: joint coordinates', qError, '; joint torques up to', scale, ', error', torqueError)
checks += [len(t) == 41, qError < 1e-12, torqueError < 1e-7*scale]
if not testIsActive:
    mbs.SolutionViewer()

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of kinematicSolverRobotTest=', testResult)
exu.sys['testResult'] = testResult
