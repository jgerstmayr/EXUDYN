#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointGeneric with a time-dependent offset at position level (index 3, offsetUserFunction) and at
#           velocity level (index 2, offsetUserFunction_t, the time derivative of the offset): a bar on a revolute
#           joint whose support moves along x and whose axis tilts about x, swinging under gravity. Both levels give
#           the same motion. A solver refuses at its start a constraint whose user function it would not evaluate:
#           offsetUserFunction alone at index 2, offsetUserFunction_t alone at index 3, the same for
#           ObjectConnectorCoordinate.
#           The result is the position of the tip at index 2 plus the number of passed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

a, b, omega = 0.1, 0.3, 2*np.pi #amplitudes of the translation and of the rotation offset, angular frequency
def UFoffset(mbs, t, itemNumber, parameters):
    return [a*(1 - cMath.cos(omega*t)), 0, 0, b*(1 - cMath.cos(omega*t)), 0, 0]
def UFoffset_t(mbs, t, itemNumber, parameters):
    return [a*omega*cMath.sin(omega*t), 0, 0, b*omega*cMath.sin(omega*t), 0, 0]

def Model(offsetUserFunction, offsetUserFunction_t):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -0.5, 0], normal=[0, 1, 0], size=2)])
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.4, 0.05, 0.05]), referencePosition=[0.2, 0, 0],
                               gravity=[0, -9.81, 0],
                               graphicsDataList=[graphics.Brick(size=[0.4, 0.05, 0.05], color=graphics.color.orange, addEdges=True)])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(translation=[-0.2, 0, 0])))
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mGround, mBody], constrainedAxes=[1, 1, 1, 1, 1, 0],
                                     offsetUserFunction=offsetUserFunction, offsetUserFunction_t=offsetUserFunction_t,
                                     visualization=VObjectJointGeneric(axesRadius=0.01, axesLength=0.1)))
    sensor = mbs.AddSensor(SensorBody(bodyNumber=body, localPosition=[0.2, 0, 0], storeInternal=True,
                                      outputVariableType=exu.OutputVariableType.Position))
    mbs.Assemble()
    return SC, mbs, sensor

def Settings(index2):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 500
    settings.timeIntegration.endTime = 1
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.generalizedAlpha.useIndex2Constraints = index2 #velocity level (index 2)
    settings.timeIntegration.generalizedAlpha.useNewmark = index2
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    return settings

#index 3: the offset of offsetUserFunction
SC3, mbs3, sensor3 = Model(UFoffset, 0)
mbs3.SolveDynamic(Settings(False))
tip3 = mbs3.GetSensorStoredData(sensor3)[-1, 1:]

#index 2: the rate of the offset of offsetUserFunction_t; offsetUserFunction gives the rotation of the joint frame
SC2, mbs2, sensor2 = Model(UFoffset, UFoffset_t)
mbs2.SolveDynamic(Settings(True))
tip2 = mbs2.GetSensorStoredData(sensor2)[-1, 1:]
difference = cMath.norm(tip2 - tip3)
exu.Print('tip at index 3', tip3, ', at index 2', tip2, ', difference', difference)
checks = [bool(difference < 1e-4)] #the drift of the positions at index 2, 2.2e-5 at this step size

#refused at the start of the solver: a user function that the level of the solver does not evaluate
printToConsole = exu.config.printToConsole
exu.config.printToConsole = False #the refused cases print their error
try:
    for (offsetUserFunction, offsetUserFunction_t, index2) in [(UFoffset, 0, True), (0, UFoffset_t, False)]:
        SC, mbs, sensor = Model(offsetUserFunction, offsetUserFunction_t)
        try:
            mbs.SolveDynamic(Settings(index2))
            checks += [False]
        except exu.ModelError:
            checks += [True]

    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1)
    mbs.CreateCoordinateConstraint(itemNumbers=[None, mass], coordinates=[None, 0],
                                   offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.1*t**2)
    mbs.Assemble()
    try:
        mbs.SolveDynamic(Settings(True))
        checks += [False]
    except exu.ModelError:
        checks += [True]
finally:
    exu.config.printToConsole = printToConsole

if not testIsActive:
    mbs3.SolutionViewer()
    mbs2.SolutionViewer()

u = float(round(sum(tip2), 8) + sum(checks))
exu.Print('checks', checks)
exu.Print('solution of genericJointOffsetIndex2Test=', u)
exu.sys['testResult'] = u
