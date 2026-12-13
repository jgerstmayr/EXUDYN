#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The Newton iteration at the round-off level of its residual (#3792), with the default tolerances:
#           (a) the two-link flexible robot of Gerstmayr and Sinwel (2010), 2 x 18 ObjectANCFCable2D of aluminium with
#               prescribed hinge angles by GenericJoint offsets, generalized-alpha: the residual of the elastic forces
#               stagnates at about 3e-7, far above absoluteTolerance; the iteration accepts it, every step keeps its
#               size, and the tip agrees with the run at absoluteTolerance = 1e-6;
#           (b) a double pendulum of rigid bodies with LobattoIIIA4 at tolerances of 1e-16, below the round-off of
#               its residual: the implicit Runge-Kutta Newton accepts the round-off level, the run ends with its
#               steps unreduced.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-28
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

def Theta(t):
    return np.pi/2*(10*t**3 - 15*t**4 + 6*t**5) if t < 1 else np.pi/2

def Robot(absoluteTolerance=None, endTime=0.05, h=5e-4, nElements=18):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    L, hB, bB, rho, E = 0.5, 0.01, 0.02, 2700., 7e10
    A = bB*hB
    oGround = mbs.AddObject(ObjectGround())
    lElement = L/nElements
    arms = []
    for j in range(2):
        nodes = [mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[j*L + i*lElement, 0, 1, 0])) for i in range(nElements+1)]
        arms.append(nodes)
        for i in range(nElements):
            mbs.AddObject(ObjectANCFCable2D(nodeNumbers=[nodes[i], nodes[i+1]], length=lElement, massPerLength=rho*A,
                                            bendingStiffness=E*bB*hB**3/12, axialStiffness=E*A, useReducedOrderIntegration=0))
    def Offset(mbs, t, itemNumber, parameters):
        return [0, 0, 0, 0, 0, Theta(t)]
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                              mbs.AddMarker(MarkerNodeRigid(nodeNumber=arms[0][0]))],
                               constrainedAxes=[1, 1, 0, 0, 0, 1], offsetUserFunction=Offset))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerNodeRigid(nodeNumber=arms[0][-1])),
                                              mbs.AddMarker(MarkerNodeRigid(nodeNumber=arms[1][0]))],
                               constrainedAxes=[1, 1, 0, 0, 0, 1], offsetUserFunction=Offset))
    nTip = mbs.AddNode(NodePoint2D(referenceCoordinates=[2*L, 0]))
    mbs.AddObject(ObjectMassPoint2D(nodeNumber=nTip, mass=1))
    mbs.AddObject(ObjectJointRevolute2D(markerNumbers=[mbs.AddMarker(MarkerNodePosition(nodeNumber=arms[1][-1])),
                                                       mbs.AddMarker(MarkerNodePosition(nodeNumber=nTip))]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = int(round(endTime/h))
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.95
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    if absoluteTolerance is not None:
        settings.timeIntegration.newton.absoluteTolerance = absoluteTolerance
    mbs.SolveDynamic(settings, storeSolver=True)
    steps = mbs.sys['dynamicSolver'].it.currentStepIndex
    return np.array(mbs.GetNodeOutput(nTip, exu.OutputVariableType.Position))[:2], steps

errors = 0
#(a)
roundOff0 = exu.diagnostics.solver.counts.get('newtonRoundOff', 0)
(tip, steps) = Robot()
roundOffRobot = exu.diagnostics.solver.counts.get('newtonRoundOff', 0) - roundOff0
(tipLoose, stepsLoose) = Robot(absoluteTolerance=1e-6)
errors += steps != stepsLoose or roundOffRobot == 0 #no step reduced: as many steps as with the loose tolerance
errors += max(abs(tip - tipLoose)) > 1e-8
exu.Print('(a) the robot: steps', steps, ', round-off acceptances', roundOffRobot, ', tip', tip, ', at absoluteTolerance 1e-6', tipLoose)

#(b)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
b0 = mbs.CreateRigidBody(referencePosition=[1, 0, 0], inertia=InertiaCuboid(1000, [0.2, 0.05, 0.05]), gravity=[0, -9.81, 0])
mbs.CreateRevoluteJoint(itemNumbers=[oGround, b0], position=[0, 0, 0], axis=[0, 0, 1])
b1 = mbs.CreateRigidBody(referencePosition=[2, 0, 0], inertia=InertiaCuboid(1000, [0.2, 0.05, 0.05]), gravity=[0, -9.81, 0])
mbs.CreateRevoluteJoint(itemNumbers=[b0, b1], position=[1.5, 0, 0], axis=[0, 0, 1])
mbs.Assemble()
settings = exu.SimulationSettings()
settings.timeIntegration.numberOfSteps = 100
settings.timeIntegration.endTime = 0.1
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.automaticStepSize = False
settings.solution.file.write = False
settings.timeIntegration.newton.absoluteTolerance = 1e-16
settings.timeIntegration.newton.relativeTolerance = 1e-16
mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.LobattoIIIA4, storeSolver=True)
stepsLobatto = mbs.sys['dynamicSolver'].it.currentStepIndex
position = mbs.GetObjectOutputBody(b1, exu.OutputVariableType.Position, localPosition=[0, 0, 0])
errors += stepsLobatto > 101 #100 steps, none reduced
exu.Print('(b) LobattoIIIA4 at tolerances 1e-16: steps', stepsLobatto, ', position', position)

exu.Print('newtonRoundOffFloorTest: errors =', errors)
exu.sys['testResult'] = 10*errors + tip[0] + tip[1] + position[0] + position[1]
