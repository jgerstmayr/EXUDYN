#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  UserItemCreator.CreateKinematicTree with a floating base (#3511): the user tree on the joint coordinates and
#           a NodeRigidBodyEP, against ObjectKinematicTree with the same node as baseNodeNumber. The base is a rigid
#           body of its own on the node, with initial translational and angular velocity; on it a tree of four links
#           with revolute and prismatic joints, two root links, a base offset, gravity, joint forces, PD control and
#           forces per link. The mass matrix and the forces at random states, with the Python user functions and
#           recorded; generalized-alpha and RK44 - the Euler-parameter constraint of the node handled by the solvers -
#           over 0.05 s by 10 steps, and the norm of the Euler parameters. Run directly, the SolutionViewer shows the
#           user tree.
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
from exudyn import cMath #the norm of the C++ code, the same bits on every platform

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('userKinematicTreeFloatingBaseTest: FAILED: ' + message)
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

def Model(user, record=False):
    """the tree on the base node by ObjectKinematicTree, or as user body by UserItemCreator, recorded or not"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    base = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.3, 0.2, 0.1]), referencePosition=[0, 0, 0],
                               referenceRotationMatrix=RotationMatrixX(0.4), initialVelocity=[0.2, 0.1, -0.3],
                               initialAngularVelocity=[0.5, 1.2, -0.7], gravity=gravity,
                               nodeType=exu.NodeType.RotationEulerParameters, returnDict=True)
    arguments = dict(listOfTreeLinks=Links(), initialCoordinates=[0.3, -0.4, 0.05, 0.2],
                     initialCoordinates_t=[1.5, -0.8, 0.2, 0.5], gravity=gravity, baseOffset=[0.05, -0.02, 0.1],
                     jointForceVector=[1, 2, 3, 4], jointPositionOffsetVector=[0.1, 0.2, 0.0, -0.1],
                     jointVelocityOffsetVector=[0.5, 0, 0, 0], linkForces=[[2., -1., 0.5], [0., 3., -1.], [1., 0., 2.], [-2., 1., 0.]],
                     linkTorques=[[0.1, 0., 0.3], [0., -0.2, 0.1], [0.3, 0.1, 0.], [0., 0., -0.4]])
    if user:
        creator = UserItemCreator(mbs)
        tree = creator.CreateKinematicTree(baseNodeNumber=base['nodeNumber'], **arguments)
        if record:
            creator.Record()
            mbs.variables['creator'] = creator #the recordings live as long as the system
    else:
        tree = mbs.CreateKinematicTree(**arguments)
        mbs.SetObjectParameter(tree, 'baseNodeNumber', base['nodeNumber'])
    mbs.variables['baseNode'] = base['nodeNumber']
    mbs.Assemble()
    return (SC, mbs, tree)

def MassMatrixAndForces(mbs, q, q_t):
    """the mass matrix and the right-hand side of the ODE2 coordinates at q, q_t"""
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(q_t)
    solver.ComputeMassMatrix(mbs)
    nODE2 = len(q)
    M = solver.GetSystemMassMatrix()[0:nODE2, 0:nODE2].copy()
    solver.ComputeODE2RHS(mbs)
    f = solver.GetSystemResidual()[0:nODE2].copy()
    solver.FinalizeSolver(mbs, settings)
    return (M, f)

#the mass matrix and the forces at random states, the Euler parameters on the unit norm
models = [Model(False), Model(True), Model(True, True)]
rng = np.random.default_rng(3)
nODE2 = len(models[0][1].systemData.GetODE2Coordinates())
baseCoordinates = models[0][1].GetNodeODE2Index(models[0][1].variables['baseNode'])
differenceM = 0.
differenceF = 0.
for k in range(3):
    (q, q_t) = (rng.standard_normal(nODE2), rng.standard_normal(nODE2))
    #the total Euler parameters on the unit norm: q holds the displacements from the reference
    qRef = np.array(models[0][1].systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
    theta = q[baseCoordinates + 3:baseCoordinates + 7] + qRef[baseCoordinates + 3:baseCoordinates + 7]
    q[baseCoordinates + 3:baseCoordinates + 7] = theta/cMath.norm(theta) - qRef[baseCoordinates + 3:baseCoordinates + 7]
    (M0, f0) = MassMatrixAndForces(models[0][1], q, q_t)
    for (SC, mbs, tree) in models[1:]:
        (M, f) = MassMatrixAndForces(mbs, q, q_t)
        differenceM = max(differenceM, np.max(np.abs(M - M0))/np.max(np.abs(M0)))
        differenceF = max(differenceF, np.max(np.abs(f - f0))/np.max(np.abs(f0)))
exu.Print('at random states, against ObjectKinematicTree: mass matrix', differenceM, ', forces', differenceF)
Check(differenceM < 1e-13 and differenceF < 1e-13, 'the mass matrix or the forces: ' + str(differenceM) + ', ' + str(differenceF))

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
        qTotal = results[-1] + np.array(mbs.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
        normError = abs(cMath.norm(qTotal[baseCoordinates + 3:baseCoordinates + 7]) - 1)
        Check(normError < 1e-10, str(solverType) + ': the norm of the Euler parameters ' + str(normError))
    difference = max(np.max(np.abs(results[1] - results[0])), np.max(np.abs(results[2] - results[0])))
    exu.Print(str(solverType).split('.')[-1], ': the user tree against ObjectKinematicTree after 0.05 s:', difference)
    Check(difference < 1e-9, str(solverType) + ': ' + str(difference))
    u += float(np.sum(np.abs(results[0])))

#the graphics of the links move with the base
(SC, mbs, tree) = models[2]
item = mbs.GetObject(tree)
qRef = np.array(mbs.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
q = np.array(mbs.systemData.GetODE2Coordinates()) + qRef
graphicsList = item['VgraphicsDataUserFunction']['function'](mbs, 0., int(tree), qRef, q, 0*q, item['parameters'])
Check(len(graphicsList) > 0, 'the graphics of the links')

#a base node other than NodeRigidBodyEP is refused
try:
    SCrefused = exu.SystemContainer()
    mbsRefused = SCrefused.AddSystem()
    node = mbsRefused.CreateRigidBody(inertia=InertiaSphere(1, 0.1), nodeType=exu.NodeType.RotationRxyz, returnDict=True)['nodeNumber']
    UserItemCreator(mbsRefused).CreateKinematicTree(listOfTreeLinks=Links(), baseNodeNumber=node)
    Check(False, 'a base node on Tait-Bryan angles is not refused')
except ValueError:
    pass

u = round(u, 8) + testError #rounded: the explicit and implicit results agree to the error of the iterations, not to the last bit
exu.Print('solution of userKinematicTreeFloatingBaseTest=', u)
exu.sys['testResult'] = u
