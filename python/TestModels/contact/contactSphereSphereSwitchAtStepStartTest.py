#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A ball hits a fixed sphere (ObjectContactSphereSphere, contactStiffness 2e7) with the gap closing a tiny
#           distance after a step boundary: the step starts with a gap of 1e-11 m, so that the time to the contact,
#           which the contact recommends as step size, is far below the minimum step size. The solver reduces the
#           step to the minimum step size and lets the iteration of the contact state switch there, instead of
#           stopping. The rebound velocity agrees with that of a solve with ten times more steps. The result is the
#           rebound velocity plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

testIsActive = exu.sys.get('testIsActive', False)

(r0, r1, speed) = (0.025, 0.03, 8.)
endTime = 0.01  #the gap of 0.02 closes at t = 0.0025, at the end of step 250 of 1000

def Impact(extraGap, numberOfSteps=1000, show=False):
    """the rebound velocity of the ball, which starts at the gap 0.02 + extraGap; None if the solver fails"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0.05, -0.04], size=0.3),
                                                graphics.Sphere(radius=r0, color=graphics.color.steelblue, nTiles=24)])
    ball = mbs.CreateRigidBody(inertia=InertiaSphere(0.88, r1), referencePosition=[0, r0 + r1 + 0.02 + extraGap, 0],
                               initialVelocity=[0, -speed, 0],
                               graphicsDataList=[graphics.Sphere(radius=r1, color=graphics.color.red, nTiles=24)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0]*4))
    mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                                           mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball))],
                                            nodeNumber=nData, spheresRadii=[r0, r1], contactStiffness=2e7, contactDamping=2e3))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = numberOfSteps
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive
    try:
        mbs.SolveDynamic(settings)
    except exu.SolverError as e:
        exu.Print('contactSphereSphereSwitchAtStepStartTest: the solver failed with the extra gap', extraGap, ':', e)
        return None
    if show and not testIsActive:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.connectors.show = False
        mbs.SolutionViewer()
    return mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Velocity)[1]

vShifted = Impact(1e-11, show=True)
vFine = Impact(1e-11, numberOfSteps=10000)
exu.Print('rebound velocity: the gap closing 1e-11 m after a step boundary', vShifted, ', with ten times more steps', vFine)
checks = [vShifted is not None, vFine is not None]
checks += [all(checks) and abs(vShifted - vFine) < 2e-3*abs(vFine)]
exu.Print('checks:', checks)
u = (vShifted if vShifted is not None else 0.) + sum(checks) - len(checks)
exu.Print('solution of contactSphereSphereSwitchAtStepStartTest=', u)
exu.sys['testResult'] = u
