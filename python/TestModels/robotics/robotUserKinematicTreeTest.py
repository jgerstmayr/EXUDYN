#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Robot.CreateKinematicTree with a UserItemCreator (#3519): the robot as user kinematic tree against
#           ObjectKinematicTree. (1) The Staubli TX2-90L with joint friction, an end stop, SetControl with the static
#           compensation, PreStepControl and AddSensors (joint coordinates, velocities and drive forces), recorded. (2)
#           QuadrupedANYmalB on a floating base - Euler parameters for the user tree, the rotation vector for the
#           built-in one -, falling with its joints held by the PD control: joints and position of the base. (3) The
#           user ANYmal in SymbolicSystem: SolveGeneralizedAlpha against SolveDynamic. Run directly, the SolutionViewer
#           shows the user ANYmal.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.robotics import RobotBase
from exudyn.robotics.models import ManipulatorStaubliTX2_90L, QuadrupedANYmalB, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.solvers import SolveGeneralizedAlpha
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
OVT = exu.OutputVariableType

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('robotUserKinematicTreeTest: FAILED: ' + message)
        testError += 1

def Settings(endTime, numberOfSteps):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.timeIntegration.numberOfSteps = numberOfSteps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-12
    settings.solution.sensors.writePeriod = endTime/numberOfSteps
    return settings

#(1) the TX2-90L with friction, an end stop and the static compensation
q0 = np.array([0.3, -0.4, 0.5, 0.2, -0.6, 0.7])
robot = LinkDict2Robot(ManipulatorStaubliTX2_90L())
robot.q0 = q0
robot.SetJointFriction(viscous=0.5, coulomb=1.)
for (i, link) in enumerate(robot.links):
    if i != 1:
        link.jointLimits = None
robot.links[1].jointLimits = [-0.5, 0.2]
robot.SetEndStops(stiffness=1e5, damping=1e3)
trajectory = Trajectory(initialCoordinates=q0, initialTime=0)
trajectory.Add(ProfileConstantAcceleration([0.5, 0.5, 0.2, 0.5, 0., 0.2], 0.25))
robot.SetControl(trajectory, compensation='static')
results = []
for user in [False, True]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs) if user else None
    robot.CreateKinematicTree(mbs, userItemCreator=creator)
    sensors = robot.AddSensors(mbs, [OVT.Coordinates, OVT.Coordinates_t, OVT.Force])
    mbs.SetPreStepUserFunction(robot.PreStepControl)
    if user:
        creator.Record()
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.25, 250))
    results.append([np.array(mbs.GetSensorStoredData(sensors[ovt]))[:, 1:] for ovt in [OVT.Coordinates, OVT.Coordinates_t, OVT.Force]])
differences = [np.max(np.abs(results[1][k] - results[0][k]))/np.max(np.abs(results[0][k])) for k in range(3)]
exu.Print('TX2-90L, user tree against ObjectKinematicTree: joint coordinates, velocities, drive forces', differences)
Check(max(differences) < 1e-9, 'TX2-90L: ' + str(differences))
exu.Print('max of joint 1', np.max(results[0][0][:, 1]))
Check(0.2 < np.max(results[0][0][:, 1]) < 0.3, 'the end stop of joint 1')
u = float(np.sum(np.abs(results[0][0][-1])))

#(2) ANYmal on a floating base, its joints held
def Quadruped(user):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    model = QuadrupedANYmalB()
    robot = LinkDict2Robot(model, initialConfiguration='model')
    robot.base = RobotBase(HT=exu.HT(translation=[0, 0, 1.]))
    base = model['baseInertia']
    inertia = RigidBodyInertia(mass=base['mass'], inertiaTensor=base['inertia'], com=base['COM'], inertiaTensorAtCOM=True)
    creator = UserItemCreator(mbs) if user else None
    tree = robot.CreateKinematicTree(mbs, floatingBase=inertia, userItemCreator=creator)
    sensor = mbs.AddSensor(SensorNode(nodeNumber=tree['nodeBase'], storeInternal=True, outputVariableType=OVT.Position))
    if user:
        creator.Record()
        mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs, tree, sensor)

values = []
for user in [False, True]:
    (SC, mbs, tree, sensor) = Quadruped(user)
    settings = Settings(0.2, 200)
    show = not testIsActive and user
    settings.solution.storeInternal = show #for the SolutionViewer
    mbs.SolveDynamic(settings)
    if show:
        mbs.SolutionViewer()
    joints = mbs.GetNodeOutput(tree['nodeGeneric'], OVT.Coordinates)
    values.append(np.hstack([joints, mbs.GetSensorStoredData(sensor)[-1, 1:]]))
difference = np.max(np.abs(values[1] - values[0]))
exu.Print('ANYmal on a floating base, user tree against ObjectKinematicTree: joints and base position', difference)
Check(difference < 1e-9, 'ANYmal: ' + str(difference))
u += float(np.sum(np.abs(values[0])))

#(3) the user ANYmal in SymbolicSystem
(SC, mbs, tree, sensor) = Quadruped(True)
system = SymbolicSystem(mbs)
settings = Settings(0.05, 50)
result = SolveGeneralizedAlpha(system, settings)
mbs.SolveDynamic(settings)
qExudyn = np.array(mbs.systemData.GetODE2Coordinates())
differenceSymbolic = np.max(np.abs(result['q'][-1] - qExudyn))/np.max(np.abs(qExudyn))
exu.Print('ANYmal in SymbolicSystem: SolveGeneralizedAlpha against SolveDynamic', differenceSymbolic)
Check(differenceSymbolic < 1e-9, 'SymbolicSystem: ' + str(differenceSymbolic))

#refused: a forceUserFunction with the user tree
try:
    mbs2 = exu.SystemContainer().AddSystem()
    robot.CreateKinematicTree(mbs2, forceUserFunction=lambda mbs, t, itemNumber, q, q_t: q, userItemCreator=UserItemCreator(mbs2))
    Check(False, 'a forceUserFunction with the user tree')
except ValueError:
    pass

u = round(u, 8) + testError #rounded: the results agree to the error of the iterations
exu.Print('solution of robotUserKinematicTreeTest=', u)
exu.sys['testResult'] = u
