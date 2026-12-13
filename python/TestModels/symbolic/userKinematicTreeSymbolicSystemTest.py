#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The kinematic tree of UserItemCreator in SymbolicSystem (#3515): a tree of four links with two branches, with a
#           fixed and with a floating base (a user rigid body on a NodeRigidBodyEP), its markers of
#           AddKinematicTreeMarker with a Cartesian spring-damper, a distance constraint of the creator, a force (bodyFixed) and a torque on them, all recorded. The mass matrix, the right-hand side, the constraint equations and the
#           reaction forces of SymbolicSystem equal those of Exudyn at random states, the exact Jacobian of the system
#           equals the central differences of SymbolicSystemBase, the numpy code of GetFlatProgram equals the system,
#           and SolveGeneralizedAlpha equals SolveDynamic. Run directly, the SolutionViewer shows the floating tree.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem, SymbolicSystemBase
from exudyn.symbolics.solvers import SolveGeneralizedAlpha
from exudyn import cMath #the norm of the C++ code, the same bits on every platform

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('userKinematicTreeSymbolicSystemTest: FAILED: ' + message)
        testError += 1

L = 0.4
gravity = [0, -9.81, 0]
def Links():
    return [TreeLink(linkInertia=InertiaCuboid(800, [L, 0.06, 0.05]).Translated([L/2, 0.01, 0.]), jointType=exu.JointType.RevoluteZ,
                     jointHT=HTtranslate([0.1, 0.05, 0]) @ HTrotateY(0.3), parent=-1, PDcontrol=(200, 5)),
            TreeLink(linkInertia=InertiaCuboid(600, [L, 0.05, 0.04]).Translated([L/2, 0., 0.02]), jointType=exu.JointType.RevoluteX,
                     jointHT=HTtranslate([L, 0, 0]), parent=0, PDcontrol=(100, 2)),
            TreeLink(linkInertia=InertiaCuboid(500, [0.1, 0.05, 0.3]).Translated([0., 0., 0.15]), jointType=exu.JointType.PrismaticZ,
                     jointHT=HTtranslate([L, 0, 0]) @ HTrotateX(0.2), parent=1, PDcontrol=(50, 1)),
            TreeLink(linkInertia=InertiaCuboid(400, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.RevoluteY,
                     jointHT=HTtranslate([-0.1, 0., 0.05]), parent=-1, PDcontrol=(80, 1))]

def Model(floating):
    """the recorded user tree with its markers, a spring-damper, a distance constraint and loads on the markers"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs)
    ground = creator.CreateGround()
    base = None
    if floating:
        body = creator.CreateRigidBody(inertia=InertiaCuboid(1000, [0.3, 0.2, 0.1]), referencePosition=[0, 0, 0],
                                       referenceRotationMatrix=RotationMatrixX(0.4), gravity=gravity,
                                       nodeType=exu.NodeType.RotationEulerParameters)
        base = mbs.GetObject(body)['nodeNumbers'][0]
    tree = creator.CreateKinematicTree(listOfTreeLinks=Links(), initialCoordinates=[0.3, -0.4, 0.05, 0.2], gravity=gravity,
                                       baseOffset=[0.05, -0.02, 0.1], jointForceVector=[1, 2, 3, 4],
                                       jointPositionOffsetVector=[0.1, 0.2, 0.0, -0.1], baseNodeNumber=base)
    markers = [creator.AddKinematicTreeMarker(tree, i, [0.2, 0.02*i, -0.01]) for i in range(4)]
    creator.CreateCartesianSpringDamper(itemNumbers=[ground, markers[3]], localPosition0=[0.5, 0.3, -0.2],
                                        stiffness=[500, 800, 300], damping=[5, 5, 5])
    mbs.Assemble() #the initial position of the marker for the constraint
    tip = mbs.GetMarkerOutput(markers[2], exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Initial)
    creator.CreateDistanceConstraint(itemNumbers=[ground, markers[2]], localPosition0=[0.6, 0.5, 0.3],
                                     distance=float(cMath.norm(tip - np.array([0.6, 0.5, 0.3]))))
    mbs.AddLoad(LoadForceVector(markerNumber=markers[1], loadVector=[3, -20, 10], bodyFixed=True))
    mbs.AddLoad(LoadTorqueVector(markerNumber=markers[0], loadVector=[2, 1, -5]))
    creator.Record()
    mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs, base)

def ExudynEquations(mbs, q, q_t, z):
    """the mass matrix, the right-hand side - forces minus the reaction forces - and the constraint equations of Exudyn"""
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(q_t)
    mbs.systemData.SetAECoordinates(z)
    solver.ComputeMassMatrix(mbs)
    n = len(q)
    M = solver.GetSystemMassMatrix()[0:n, 0:n].copy()
    solver.ComputeODE2RHS(mbs)
    f = solver.GetSystemResidual()[0:n].copy()
    solver.ComputeAlgebraicEquations(mbs)
    c = solver.GetSystemResidual()[n:].copy()
    solver.FinalizeSolver(mbs, settings)
    return (M, f, c)

u = 0.
rng = np.random.default_rng(7)
for floating in [False, True]:
    name = 'floating base' if floating else 'fixed base'
    (SC, mbs, base) = Model(floating)
    system = SymbolicSystem(mbs)
    qRef = np.array(mbs.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
    (q0, q_t0) = system.InitialState()
    #the equations at random states, the Euler parameters on the unit norm
    differences = [0., 0., 0.]
    for k in range(3):
        (q, q_t, z) = (q0 + 0.2*rng.standard_normal(system.nODE2), rng.standard_normal(system.nODE2), rng.standard_normal(system.nAE))
        if floating:
            i0 = mbs.GetNodeODE2Index(base) + 3
            theta = q[i0:i0 + 4] + qRef[i0:i0 + 4]
            q[i0:i0 + 4] = theta/cMath.norm(theta) - qRef[i0:i0 + 4]
        (M0, f0, c0) = ExudynEquations(mbs, q, q_t, z)
        M = system.MassMatrix(q, q_t, 0.)
        f = system.ODE2RHS(q, q_t, 0.) #Exudyn's ComputeODE2RHS is without the reaction forces
        c = system.AlgebraicEquations(q, q_t, None, z, 0.)
        differences = [max(differences[0], np.max(np.abs(M - M0))/np.max(np.abs(M0))),
                       max(differences[1], np.max(np.abs(f - f0))/np.max(np.abs(f0))),
                       max(differences[2], np.max(np.abs(c - c0[0:len(c)]))/max(1., np.max(np.abs(c0))))]
    exu.Print(name, ': mass matrix, right-hand side and constraint equations against Exudyn at random states:', differences)
    Check(max(differences) < 1e-12, name + ': the equations ' + str(differences))

    #the exact Jacobian against the central differences of the base class, with the factors of generalized-alpha
    state = (q, q_t, rng.standard_normal(system.nODE2), np.zeros(0), np.zeros(0), z, 0.1)
    factors = dict(factor_q=1., factor_q_t=30., factor_q_tt=4000.)
    jacobian = system.SystemJacobian(*state, **factors)
    differenceJacobian = np.max(np.abs(jacobian - SymbolicSystemBase.SystemJacobian(system, *state, **factors)))/np.max(np.abs(jacobian))
    exu.Print(name, ': exact Jacobian against central differences', differenceJacobian)
    Check(differenceJacobian < 1e-6, name + ': the Jacobian ' + str(differenceJacobian))

    #the numpy code of the flat program; the equation of the Euler parameters is not in the expressions
    names = ['ODE2RHS', 'massMatrix'] if floating else ['ODE2RHS', 'massMatrix', 'algebraicEquations', 'ODE2ReactionForcesLHS']
    space = {}
    exec(system.GetFlatProgram(format='numpy', results=names), space)
    results = space['Equations'](*((q, q_t, 0.3) if floating else (q, q_t, 0.3, z)))
    reference = [system.ODE2RHS(q, q_t, 0.3), system.MassMatrix(q, q_t, 0.3), system.AlgebraicEquations(q, q_t, None, z, 0.3),
                 system.ODE2ReactionForcesLHS(q, q_t, None, z, 0.3)][0:len(names)]
    differenceProgram = max(np.max(np.abs(np.ravel(results[k]) - np.ravel(reference[k])))/max(1., np.max(np.abs(reference[k])))
                            for k in range(len(names)))
    exu.Print(name, ': the numpy code of GetFlatProgram against the system', differenceProgram)
    Check(differenceProgram < 1e-12, name + ': GetFlatProgram ' + str(differenceProgram))

    #SolveGeneralizedAlpha against SolveDynamic
    (SC, mbs, base) = Model(floating)
    system = SymbolicSystem(mbs)
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 100
    settings.timeIntegration.endTime = 0.1
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-14
    show = not testIsActive and floating
    settings.solution.file.write = False
    settings.solution.storeInternal = show #for the SolutionViewer
    mbs.SolveDynamic(settings)
    qExudyn = np.array(mbs.systemData.GetODE2Coordinates())
    if show:
        mbs.SolutionViewer()
    result = SolveGeneralizedAlpha(system, settings)
    differenceSolver = np.max(np.abs(result['q'][-1] - qExudyn))/np.max(np.abs(qExudyn))
    exu.Print(name, ': SolveGeneralizedAlpha against SolveDynamic', differenceSolver)
    Check(differenceSolver < 1e-9, name + ': SolveGeneralizedAlpha ' + str(differenceSolver))
    u += float(np.sum(np.abs(qExudyn)))

u = round(u, 8) + testError #rounded: the results of the two solvers agree to the error of the iterations
exu.Print('solution of userKinematicTreeSymbolicSystemTest=', u)
exu.sys['testResult'] = u
