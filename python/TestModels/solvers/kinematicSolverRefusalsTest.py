#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.SolveKinematic refuses what it cannot solve, with the reason: redundant constraints (a slider-crank
#           in 3D with revolute joints only) raise exudyn.ModelError; a velocity-level constraint (a rolling disc)
#           raises at the start of the solver; a drive that pulls a point on a rod beyond the length of the rod stops at
#           the dead point with its time; the outputs and the post-step function of the user are kept.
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
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

def Message(error):
    return str(error) + ' '.join(getattr(error, '__notes__', []))

settings = exu.SimulationSettings()
settings.kinematicSolver.verboseMode = 0
settings.kinematicSolver.numberOfSteps = 20
settings.solution.file.write = False

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#redundant constraints: three revolute joints and a prismatic joint in 3D constrain the plane three times
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
crank = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2, 0.04, 0.04]), referencePosition=[0.1, 0, 0])
rod = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.6, 0.04, 0.04]), referencePosition=[0.5, 0, 0])
slider = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.1, 0.1, 0.1]), referencePosition=[0.8, 0, 0])
mbs.CreateRevoluteJoint(itemNumbers=[oGround, crank], position=[0, 0, 0], axis=[0, 0, 1], useGlobalFrame=True)
mbs.CreateRevoluteJoint(itemNumbers=[crank, rod], position=[0.2, 0, 0], axis=[0, 0, 1], useGlobalFrame=True)
mbs.CreateRevoluteJoint(itemNumbers=[rod, slider], position=[0.8, 0, 0], axis=[0, 0, 1], useGlobalFrame=True)
mbs.CreatePrismaticJoint(itemNumbers=[oGround, slider], position=[0.8, 0, 0], axis=[1, 0, 0], useGlobalFrame=True)
mbs.Assemble()
message = ''
try:
    mbs.SolveKinematic(settings)
except exu.ModelError as error:
    message = Message(error)
exu.Print('redundant constraints:', message)
checks += ['3 redundant constraint' in message]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a velocity-level constraint: a disc rolling on the ground does not determine the positions
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
disc = mbs.CreateRigidBody(inertia=InertiaCylinder(1000, 0.05, 0.5, axis=0), referencePosition=[0, 0, 0.5],
                           nodeType=exu.NodeType.RotationRxyz)
mbs.AddObject(ObjectJointRollingDisc(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                                    mbs.AddMarker(MarkerBodyRigid(bodyNumber=disc))], discRadius=0.5))
mbs.Assemble()
message = ''
try:
    mbs.SolveKinematic(settings, checkDegreeOfFreedom=False)
except exu.ExudynError as error:
    message = Message(error)
exu.Print('rolling disc:', message.split('\n')[0])
checks += ['kinematic solver evaluates the constraints at position level' in message]

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a dead point: a mass point on a rod of length 1 to the origin, its x-coordinate driven by x = 0.5 + t, which exceeds
#the length of the rod at t = 0.5
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.AddObject(ObjectGround())
nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, -1]))
mbs.AddObject(MassPoint2D(mass=1, nodeNumber=nPoint))
mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
mbs.AddObject(DistanceConstraint(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)), mPoint], distance=1))
nGround = mbs.AddNode(NodePointGround())
mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                  mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=0))],
                                   offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.5 + t))
sPosition = mbs.AddSensor(SensorNode(nodeNumber=nPoint, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
mbs.Assemble()
timesOfUser = []
def PostStepOfUser(mbs, t):
    timesOfUser.append(t)
    return True
mbs.SetPostStepUserFunction(PostStepOfUser)
settings.kinematicSolver.endTime = 1
message = ''
try:
    mbs.SolveKinematic(settings, outputs=[{'marker': mPoint, 'variableType': exu.OutputVariableType.Position}])
except exu.SolverError as error:
    message = Message(error)
stored = mbs.GetSensorStoredData(sPosition)
exu.Print('dead point:', message.split('\n')[0], '; time points before:', len(timesOfUser), ', last t =', stored[-1, 0])
checks += ['SolveKinematic terminated' in message or 'singular' in message]
checks += [len(timesOfUser) >= 9, abs(stored[-1, 0] - (len(timesOfUser) - 1)*0.05) < 1e-12, stored[-1, 0] < 0.5 + 1e-12]
checks += [mbs.GetPostStepUserFunction()['function'] == PostStepOfUser] #restored

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of kinematicSolverRefusalsTest=', testResult)
exu.sys['testResult'] = testResult
