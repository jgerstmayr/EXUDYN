#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  UserItemCreator.CreateKinematicTree (#3508): a kinematic tree with a fixed base as user body, against the
#           built-in ObjectKinematicTree of mbs.CreateKinematicTree with the same arguments. A tree of five links with
#           all three kinds of revolute and two kinds of prismatic joints, two branches, joint transformations,
#           centers of mass off the joint axes, gravity, joint forces and PD control with offsets. The mass matrix and
#           the forces at random states, with the Python user functions and recorded, also with forces and torques per
#           link (#3510); generalized-alpha and RK44 over 0.05 s by 10 steps; the graphics of the links; the refused
#           forceUserFunction. Run directly, the SolutionViewer shows the user tree.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.symbolics.userItems import UserItemCreator

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('userKinematicTreeTest: FAILED: ' + message)
        testError += 1

L = 0.4
def Links():
    return [TreeLink(linkInertia=InertiaCuboid(800, [L, 0.06, 0.05]).Translated([L/2, 0.01, 0.]), jointType=exu.JointType.RevoluteZ,
                     jointHT=HTtranslate([0.1, 0.05, 0]) @ HTrotateY(0.3), parent=-1, PDcontrol=(200, 5)),
            TreeLink(linkInertia=InertiaCuboid(600, [L, 0.05, 0.04]).Translated([L/2, 0., 0.02]), jointType=exu.JointType.RevoluteX,
                     jointHT=HTtranslate([L, 0, 0]), parent=0, PDcontrol=(100, 2)),
            TreeLink(linkInertia=InertiaCuboid(500, [0.1, 0.05, 0.3]).Translated([0., 0., 0.15]), jointType=exu.JointType.PrismaticZ,
                     jointHT=HTtranslate([L, 0, 0]) @ HTrotateX(0.2), parent=1, PDcontrol=(50, 1)),
            TreeLink(linkInertia=InertiaCuboid(400, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.RevoluteY,
                     jointHT=HTtranslate([0, 0.1, 0]), parent=0, PDcontrol=(80, 1)),
            TreeLink(linkInertia=InertiaCuboid(300, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.PrismaticX,
                     jointHT=HTtranslate([0.2, 0, 0]), parent=3, PDcontrol=(30, 1))]

linkLoads = {'linkForces': exu.Vector3DList([[2., -1., 0.5], [0., 3., -1.], [1., 0., 2.], [-2., 1., 0.], [0.5, 0.5, -3.]]),
             'linkTorques': [[0.1, 0., 0.3], [0., -0.2, 0.1], [0.3, 0.1, 0.], [0., 0., -0.4], [0.2, -0.1, 0.]]}

def Model(user, record=False, loads=False):
    """the tree by mbs.CreateKinematicTree, or as user body by UserItemCreator, with the user functions recorded; with
    loads, forces and torques per link"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs) if user else mbs
    tree = creator.CreateKinematicTree(**(linkLoads if loads else {}), listOfTreeLinks=Links(), initialCoordinates=[0.3, -0.4, 0.05, 0.2, 0.01],
                                       initialCoordinates_t=[1.5, -0.8, 0.2, 0.5, -0.1], gravity=[0, -9.81, 0],
                                       baseOffset=[0.2, 0, 0], jointForceVector=[1, 2, 3, 4, 5],
                                       jointPositionOffsetVector=[0.1, 0.2, 0.0, -0.1, 0.02],
                                       jointVelocityOffsetVector=[0.5, 0, 0, 0, 0])
    if record:
        creator.Record()
        mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs, tree)

def MassMatrixAndForces(mbs, q, q_t):
    """the mass matrix and the right-hand side of the system at the coordinates q, q_t"""
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(q_t)
    solver.ComputeMassMatrix(mbs)
    M = solver.GetSystemMassMatrix().copy()
    solver.ComputeODE2RHS(mbs)
    f = solver.GetSystemResidual()[0:len(q)].copy()
    solver.FinalizeSolver(mbs, settings)
    return (M, f)

#the mass matrix and the forces at random states, without and with forces per link
models = [Model(False), Model(True), Model(True, True)]
modelsLoads = [Model(False, False, True), Model(True, False, True), Model(True, True, True)]
rng = np.random.default_rng(1)
differenceM = 0.
differenceF = 0.
for k in range(3):
    (q, q_t) = (rng.standard_normal(5), rng.standard_normal(5))
    for group in [models, modelsLoads]:
        (M0, f0) = MassMatrixAndForces(group[0][1], q, q_t)
        for (SC, mbs, tree) in group[1:]:
            (M, f) = MassMatrixAndForces(mbs, q, q_t)
            differenceM = max(differenceM, np.max(np.abs(M - M0))/np.max(np.abs(M0)))
            differenceF = max(differenceF, np.max(np.abs(f - f0))/np.max(np.abs(f0)))
exu.Print('at random states, against the built-in tree: mass matrix', differenceM, ', forces', differenceF)
Check(differenceM < 1e-14 and differenceF < 1e-14, 'the mass matrix or the forces: ' + str(differenceM) + ', ' + str(differenceF))

#the simulation with generalized-alpha and RK44
u = 0.
for solverType in [exu.DynamicSolverType.GeneralizedAlpha, exu.DynamicSolverType.RK44]:
    results = []
    for (user, record) in [(False, False), (True, False), (True, True)]:
        (SC, mbs, tree) = Model(user, record)
        settings = exu.SimulationSettings()
        settings.timeIntegration.numberOfSteps = 10
        settings.timeIntegration.endTime = 0.05
        settings.timeIntegration.verboseMode = 0
        settings.timeIntegration.newton.relativeTolerance = 1e-12
        settings.timeIntegration.newton.absoluteTolerance = 1e-14
        show = not testIsActive and user and record and solverType == exu.DynamicSolverType.RK44
        settings.solution.file.write = False
        settings.solution.storeInternal = show #for the SolutionViewer
        mbs.SolveDynamic(settings, solverType=solverType)
        if show:
            mbs.SolutionViewer()
        results.append(np.array(mbs.systemData.GetODE2Coordinates()))
    difference = max(np.max(np.abs(results[1] - results[0])), np.max(np.abs(results[2] - results[0])))
    exu.Print(str(solverType).split('.')[-1], ': the user tree against the built-in tree after 0.05 s:', difference)
    #generalized-alpha: the Jacobian of the user body by differences, so the Newton iterations differ
    Check(difference < 1e-10, str(solverType) + ': ' + str(difference))
    u += float(np.sum(np.abs(results[0])))

#the graphics of the links, in global coordinates
(SC, mbs, tree) = models[2]
item = mbs.GetObject(tree)
qRef = np.array(mbs.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
graphicsList = item['VgraphicsDataUserFunction']['function'](mbs, 0., int(tree), qRef, qRef, 0*qRef, item['parameters'])
Check(len(graphicsList) > 0, 'the graphics of the links')

#a forceUserFunction, a Python function, cannot be recorded with the tree and is refused; link forces of a wrong size
for (argument, value) in [('forceUserFunction', lambda *args: np.zeros(5)), ('linkForces', [[0, 0, 1]]*4)]:
    try:
        SCrefused = exu.SystemContainer()
        UserItemCreator(SCrefused.AddSystem()).CreateKinematicTree(listOfTreeLinks=Links(), **{argument: value})
        Check(False, argument + ' is not refused')
    except ValueError:
        pass

u = round(u, 8) + testError #rounded: the explicit and implicit results agree to the error of the iterations, not to the last bit
exu.Print('solution of userKinematicTreeTest=', u)
exu.sys['testResult'] = u
