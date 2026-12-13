#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Bodies without mass (#3820): mass and inertia 0 are allowed, and the implicit solvers need every
#           coordinate without mass fixed by constraints or held by a stiffness:
#           (a) a massless rigid link between two revolute joints, with a heavy body whose center of mass is at the
#               second joint: a pendulum of length 1, against a mass point on a distance constraint;
#           (b) a massless point between two equal springs, a mass at the end: the point stays halfway; its initial
#               accelerations cannot be computed, and the warning names its coordinate and node;
#           (c) the explicit solvers invert the mass matrix: the error names the coordinate and the node, or with
#               computeMassMatrixInversePerBody the body.
#           The result is the angle of the pendulum (a) plus the position of the mass (b) plus the number of failed
#           checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)
OVT = exu.OutputVariableType

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('masslessBodiesTest: FAILED: ' + message)
        failed += 1

(mass, L, g) = (2., 1., 9.81)

def Settings(show=False, explicit=None):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 1000
    settings.timeIntegration.endTime = 1
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive and show
    if explicit is not None:
        settings.timeIntegration.explicit.computeMassMatrixInversePerBody = explicit
    return settings

#(a) the massless link, and the same pendulum as a mass point on a distance constraint
def Pendulum(massless, show=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -0.5, -0.2], size=3)])
    if massless:
        oLink = mbs.CreateRigidBody(inertia=RigidBodyInertia(mass=0, inertiaTensor=np.zeros((3, 3))), referencePosition=[0.5*L, 0, 0],
                                    graphicsDataList=[graphics.Brick(size=[L, 0.05, 0.05], color=graphics.color.grey)])
        oBody = mbs.CreateRigidBody(inertia=InertiaSphere(mass, 0.1), referencePosition=[L, 0, 0], gravity=[0, -g, 0],
                                    graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.orange)])
        mbs.CreateRevoluteJoint(itemNumbers=[oGround, oLink], position=[0, 0, 0], axis=[0, 0, 1])
        mbs.CreateRevoluteJoint(itemNumbers=[oLink, oBody], position=[L, 0, 0], axis=[0, 0, 1])
    else:
        oBody = mbs.CreateMassPoint(referencePosition=[L, 0, 0], mass=mass, gravity=[0, -g, 0])
        mbs.CreateDistanceConstraint(itemNumbers=[oGround, oBody], localPosition0=[0, 0, 0], localPosition1=[0, 0, 0])
    mbs.Assemble()
    mbs.SolveDynamic(Settings(show))
    if not testIsActive and show:
        mbs.SolutionViewer()
    p = mbs.GetNodeOutput(mbs.GetObject(oBody)['nodeNumber'], OVT.Position)
    return cMath.atan2(p[1], p[0])

angleMassless = Pendulum(True, show=True)
angleMassPoint = Pendulum(False)
exu.Print('(a) the angle of the pendulum with the massless link', angleMassless, ', of the mass point', angleMassPoint)
Check(abs(angleMassless - angleMassPoint) < 1e-5, 'the massless link against the distance constraint')
Check(abs(angleMassless) > 0.5, 'the pendulum swings')

#(b) a massless point between two springs, the mass at the end moving with an initial velocity
def SpringChain(solverType=exu.DynamicSolverType.GeneralizedAlpha, explicit=None):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    oPoint = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=0)
    oMass = mbs.CreateMassPoint(referencePosition=[2, 0, 0], mass=mass, initialVelocity=[1, 0, 0])
    mbs.CreateSpringDamper(itemNumbers=[oGround, oPoint], stiffness=1000)
    mbs.CreateSpringDamper(itemNumbers=[oPoint, oMass], stiffness=1000)
    mbs.Assemble()
    mbs.SolveDynamic(Settings(explicit=explicit), solverType=solverType)
    return (mbs.GetNodeOutput(mbs.GetObject(oPoint)['nodeNumber'], OVT.Displacement)[0],
            mbs.GetNodeOutput(mbs.GetObject(oMass)['nodeNumber'], OVT.Displacement)[0])

warned = exu.diagnostics.warnings.counts.get('solver.singularInitialJacobian', 0)
(displacementPoint, displacementMass) = SpringChain()
exu.Print('(b) the massless point', displacementPoint, ', the mass', displacementMass)
Check(abs(displacementPoint - 0.5*displacementMass) < 1e-10, 'the massless point halfway')
Check(abs(displacementMass) > 1e-3, 'the mass moves')
Check(exu.diagnostics.warnings.counts.get('solver.singularInitialJacobian', 0) == warned + 1, 'the warning of the initial accelerations')

#(c) the explicit solvers
messages = []
for perBody in [False, True]:
    try:
        SpringChain(exu.DynamicSolverType.RK44, explicit=perBody)
        messages.append('')
    except exu.ExudynError as error:
        messages.append(str(error))
    exu.Print('(c) computeMassMatrixInversePerBody =', perBody, ':', messages[-1].split('\n')[0][:200])
Check('has no mass' in messages[0] and 'of node 0' in messages[0], 'the explicit solver names the coordinate')
Check('mass may not be 0' in messages[1], 'the explicit solver with the inverse per body names the body')

exu.Print('failed checks:', failed)
u = angleMassless + displacementMass + failed
exu.Print('solution of masslessBodiesTest=', u)
exu.sys['testResult'] = u
