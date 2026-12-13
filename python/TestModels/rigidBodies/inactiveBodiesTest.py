#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Inactive bodies (#3527): a rigid body and a mass point each share their node with a second body that has
#           activeBody=False. An inactive body contributes nothing to the equations - no mass, no forces, no M q_tt -,
#           so the system moves as the system without it: implicit (generalized-alpha), explicit (RK44) and explicit
#           with the mass inverse per body. Its own outputs work, the system energy skips it, and activated by
#           SetObjectParameter it adds its mass again. Run directly, the SolutionViewer shows the motion.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
from exudyn.itemInterface import (ObjectGround, NodeRigidBodyRxyz, NodePoint, ObjectRigidBody, MassPoint, MarkerBodyRigid,
                                  MarkerBodyPosition, MarkerBodyMass, ObjectConnectorCartesianSpringDamper,
                                  ObjectConnectorSpringDamper, LoadMassProportional)
from exudyn.rigidBodyUtilities import InertiaCuboid
from exudyn.systemUtilities import SystemEnergy
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('inactiveBodiesTest: FAILED: ' + message)
        failed += 1

def Model(withInactive, active=False):
    """a rigid body on spring-dampers and a mass point hanging from it; withInactive: a second body on each node with
    activeBody=active"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.AddObject(ObjectGround())
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=[0, 0, 0]))
    inertia = InertiaCuboid(density=1000, sideLengths=[0.4, 0.05, 0.05])
    nRigid = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=[0.2, 0, 0, 0, 0, 0], initialVelocities=[0, 0, 0, 0, 0, 2.]))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=nRigid, mass=inertia.Mass(), inertia=inertia.GetInertia6D(),
                                         visualization={'graphicsData': [graphics.Brick(size=[0.4, 0.05, 0.05], color=graphics.color.steelblue)]}))
    nPoint = mbs.AddNode(NodePoint(referenceCoordinates=[0.4, -0.3, 0]))
    point = mbs.AddObject(MassPoint(nodeNumber=nPoint, mass=0.5,
                                    visualization={'graphicsData': [graphics.Sphere(radius=0.03, color=graphics.color.red)]}))
    inactive = []
    if withInactive: #on the same nodes, with other masses and a center of mass of their own
        other = InertiaCuboid(density=3000, sideLengths=[0.2, 0.1, 0.1]).Translated([0.05, 0.02, 0])
        inactive.append(mbs.AddObject(ObjectRigidBody(nodeNumber=nRigid, mass=other.Mass(), inertia=other.GetInertia6D(),
                                                      centerOfMass=other.COM(), activeBody=active)))
        inactive.append(mbs.AddObject(MassPoint(nodeNumber=nPoint, mass=2., activeBody=active)))
    mBody = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(translation=[-0.2, 0, 0])))
    mTip = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0.2, 0, 0]))
    mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=point, localPosition=[0, 0, 0]))
    mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mGround, mBody], stiffness=[1e4]*3, damping=[20]*3))
    mbs.AddObject(ObjectConnectorSpringDamper(markerNumbers=[mTip, mPoint], referenceLength=0.3, stiffness=500, damping=2))
    for b in [body, point]: #gravity on the active bodies; a load on an inactive body would act on its node (D17)
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=b)), loadVector=[0, -9.81, 0]))
    mbs.Assemble()
    return (SC, mbs, nRigid, nPoint, inactive)

def Simulate(mbs, solver, perBody=False, show=False):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 400
    settings.timeIntegration.endTime = 0.4
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-10
    settings.timeIntegration.explicit.computeMassMatrixInversePerBody = perBody
    settings.solution.file.write = False
    settings.solution.storeInternal = show #for the SolutionViewer
    settings.solution.sensors.writePeriod = 0.01
    mbs.SolveDynamic(settings, solverType=solver)
    return np.array(mbs.systemData.GetODE2Coordinates())

cases = [(exu.DynamicSolverType.GeneralizedAlpha, False), (exu.DynamicSolverType.RK44, False),
         (exu.DynamicSolverType.RK44, True)]
u = 0.
for (solver, perBody) in cases:
    (SC, mbs, nRigid, nPoint, inactive) = Model(True)
    (SC0, mbs0) = Model(False)[:2]
    (q, q0) = (Simulate(mbs, solver, perBody), Simulate(mbs0, solver, perBody))
    difference = np.max(np.abs(q - q0))
    exu.Print(str(solver) + (' (mass inverse per body)' if perBody else '') + ': with inactive bodies against without', difference)
    Check(difference < 1e-12, str(solver) + ': ' + str(difference))
    u += float(np.sum(np.abs(q0)))

#the energy of the system skips the inactive bodies; their own outputs work
energy = SystemEnergy(mbs).Compute()
energy0 = SystemEnergy(mbs0).Compute()
exu.Print('system energy with and without the inactive bodies', energy, energy0)
Check(np.max(np.abs(np.array(energy) - np.array(energy0))) < 1e-10*np.max(np.abs(energy0)), 'the system energy')
kinetic = mbs.GetObjectOutputBody(inactive[0], exu.OutputVariableType.KineticEnergy)
Check(kinetic > 0, 'the kinetic energy of the inactive rigid body is its own: ' + str(kinetic))

#activated: the masses count again, as in the system with both bodies active from the start
(SC, mbs, nRigid, nPoint, inactive) = Model(True)
for i in inactive:
    mbs.SetObjectParameter(i, 'activeBody', True)
(SC1, mbs1) = Model(True, active=True)[:2]
difference = np.max(np.abs(Simulate(mbs, exu.DynamicSolverType.GeneralizedAlpha)
                           - Simulate(mbs1, exu.DynamicSolverType.GeneralizedAlpha)))
exu.Print('activated by SetObjectParameter against active from the start', difference)
Check(difference < 1e-12, 'activated: ' + str(difference))

if not testIsActive:
    (SC, mbs) = Model(True)[:2]
    Simulate(mbs, exu.DynamicSolverType.GeneralizedAlpha, show=True)
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = round(u, 8) + failed
exu.Print('solution of inactiveBodiesTest=', u)
exu.sys['testResult'] = u
