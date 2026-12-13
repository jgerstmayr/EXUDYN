#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectConnectorRollingDiscPenalty with the explicit solvers: a coin (NodeRigidBodyEP) rolls on the ground,
#           (a) started on the ground, with RK44 and DOPRI5 against the implicit solver, (b) dropped from 1 cm, with
#           DOPRI5 against the implicit solver with 10 times the steps of the model. At the impact the friction of the
#           proportional zone is far beyond the stability limit of the step: the stages of DOPRI5 get nan coordinates,
#           and the step is rejected and repeated with a smaller one instead of stopping with a singular mass matrix.
#           The position of the contact point is compared, after 0.25 s in (a) and after 0.5 s in (b); after the impact it depends on how the impact
#           is resolved, for the implicit solver with 1 to 7 times the steps by up to 9 %, so (b) checks that DOPRI5
#           finishes with a finite result close to the implicit one.
#           Run alone, it shows the dropped coin of the DOPRI5 run in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn import cMath
import numpy as np
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('explicitRollingDiscTest: FAILED:', text)

r = 0.01            #radius of the coin
m = 1
phi0 = 5./180.*np.pi #the initial tilt

def ContactPosition(drop, solverType, stepFactor, show=False, tEnd=0.5):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    p0 = [r*cMath.sin(phi0), 0, r*cMath.cos(phi0) + drop]
    initialRotation = RotationMatrixY(phi0)
    omega0 = [40, 0, 0]
    v0 = Skew(omega0) @ initialRotation @ [0, 0, r]
    inertia = RigidBodyInertia(mass=m, inertiaTensor=np.diag([0.5*m*r**2, 0.25*m*r**2, 0.25*m*r**2]))
    body = mbs.CreateRigidBody(referencePosition=p0, referenceRotationMatrix=initialRotation, initialVelocity=v0,
                               initialAngularVelocity=omega0, inertia=inertia, gravity=[0, 0, -9.81],
                               graphicsDataList=[graphics.Cylinder(pAxis=[-0.0005, 0, 0], vAxis=[0.001, 0, 0], radius=r,
                                                                   color=graphics.color.orange)])
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -0.05, 0], size=0.2)])
    nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0, 0, 0], numberOfDataCoordinates=3))
    oRolling = mbs.AddObject(ObjectConnectorRollingDiscPenalty(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))],
                             nodeNumber=nData, discRadius=r, dryFriction=[0.8, 0.8], dryFrictionProportionalZone=1e-2,
                             rollingViscousFriction=0.2, contactStiffness=1e5, contactDamping=1e4,
                             visualization=VObjectConnectorRollingDiscPenalty(show=False)))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = int(stepFactor*tEnd/1e-4)
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.newton.useModifiedNewton = False
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
    simulationSettings.timeIntegration.automaticStepSize = True #used by DOPRI5 only
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    simulationSettings.solution.file.writePeriod = 0.002
    mbs.SolveDynamic(simulationSettings, solverType=solverType)
    if show:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    return mbs.GetObjectOutput(oRolling, exu.OutputVariableType.Position)[0]

implicit = exu.DynamicSolverType.GeneralizedAlpha
#(a) on the ground: all solvers converge to the same path
xImplicit = ContactPosition(-1e-5, implicit, 3, tEnd=0.25)
for solverType in [exu.DynamicSolverType.RK44, exu.DynamicSolverType.DOPRI5]:
    x = ContactPosition(-1e-5, solverType, 3, tEnd=0.25)
    Check(abs(x - xImplicit) < 1e-5*abs(xImplicit), str(solverType) + ' on the ground: ' + str(x) + ' against ' + str(xImplicit))

#(b) dropped: DOPRI5 reduces its step at the impact
xDropImplicit = ContactPosition(0.01, implicit, 10)
xDrop = ContactPosition(0.01, exu.DynamicSolverType.DOPRI5, 1, show=not testIsActive)
Check(np.isfinite(xDrop) and abs(xDrop - xDropImplicit) < 0.05*abs(xDropImplicit), 'DOPRI5 dropped: ' + str(xDrop) + ' against ' + str(xDropImplicit))
exu.Print('explicitRollingDiscTest: errors', errors, ', on the ground', xImplicit, ', dropped', xDrop, xDropImplicit)

exu.sys['testResult'] = errors + round(xImplicit, 8) + round(xDrop, 8)
