#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The forces and torques per link of ObjectKinematicTree (linkForces, linkTorques, #3510) and the arguments
#           linkForces, linkTorques and forceUserFunction of mbs.CreateKinematicTree (#3509). A tree of five links
#           with revolute and prismatic joints and two branches gets a constant force and torque per link, in global
#           coordinates, the force acting at the origin of the link; the same tree without them gets a LoadForceVector
#           and a LoadTorqueVector on a MarkerKinematicTreeRigid at the origin of each link. The generalized forces at
#           random states and the motion with RK44 over 0.3 s agree; a forceUserFunction returning constant forces
#           acts as the same jointForceVector; the potential energy is not available with link forces. Run directly,
#           the SolutionViewer shows the tree with the link forces.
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

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('kinematicTreeLinkForcesTest: FAILED: ' + message)
        testError += 1

L = 0.4
def Links():
    return [TreeLink(linkInertia=InertiaCuboid(800, [L, 0.06, 0.05]).Translated([L/2, 0.01, 0.]), jointType=exu.JointType.RevoluteZ,
                     jointHT=HTtranslate([0.1, 0.05, 0]) @ HTrotateY(0.3), parent=-1),
            TreeLink(linkInertia=InertiaCuboid(600, [L, 0.05, 0.04]).Translated([L/2, 0., 0.02]), jointType=exu.JointType.RevoluteX,
                     jointHT=HTtranslate([L, 0, 0]), parent=0),
            TreeLink(linkInertia=InertiaCuboid(500, [0.1, 0.05, 0.3]).Translated([0., 0., 0.15]), jointType=exu.JointType.PrismaticZ,
                     jointHT=HTtranslate([L, 0, 0]) @ HTrotateX(0.2), parent=1),
            TreeLink(linkInertia=InertiaCuboid(400, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.RevoluteY,
                     jointHT=HTtranslate([0, 0.1, 0]), parent=0),
            TreeLink(linkInertia=InertiaCuboid(300, [0.2, 0.05, 0.05]).Translated([0.1, 0., 0.]), jointType=exu.JointType.PrismaticX,
                     jointHT=HTtranslate([0.2, 0, 0]), parent=3)]

linkForces = [[2., -1., 0.5], [0., 3., -1.], [1., 0., 2.], [-2., 1., 0.], [0.5, 0.5, -3.]]
linkTorques = [[0.1, 0., 0.3], [0., -0.2, 0.1], [0.3, 0.1, 0.], [0., 0., -0.4], [0.2, -0.1, 0.]]

def Model(variant):
    """'linkForces': the forces per link of the tree; 'loads': the same as loads on markers at the link origins;
    'jointForces' and 'userFunction': constant joint forces as jointForceVector or by forceUserFunction"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    arguments = {}
    if variant == 'linkForces':
        arguments = {'linkForces': exu.Vector3DList(linkForces), 'linkTorques': linkTorques}
    elif variant == 'jointForces':
        arguments = {'jointForceVector': [1., -2., 3., 0.5, -1.]}
    elif variant == 'userFunction':
        arguments = {'forceUserFunction': lambda mbs, t, itemNumber, q, q_t: [1., -2., 3., 0.5, -1.]}
    tree = mbs.CreateKinematicTree(listOfTreeLinks=Links(), initialCoordinates=[0.3, -0.4, 0.05, 0.2, 0.01],
                                   initialCoordinates_t=[1.5, -0.8, 0.2, 0.5, -0.1], gravity=[0, -9.81, 0],
                                   baseOffset=[0.2, -0.1, 0.3], **arguments)
    if variant == 'loads':
        for i in range(5):
            marker = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=i))
            mbs.AddLoad(LoadForceVector(markerNumber=marker, loadVector=linkForces[i]))
            mbs.AddLoad(LoadTorqueVector(markerNumber=marker, loadVector=linkTorques[i]))
    mbs.Assemble()
    return (SC, mbs, tree)

def Forces(mbs, q, q_t):
    """the right-hand side of the system at the coordinates q, q_t"""
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    solver = exu.MainSolverImplicitSecondOrder()
    solver.InitializeSolver(mbs, settings)
    mbs.systemData.SetODE2Coordinates(q)
    mbs.systemData.SetODE2Coordinates_t(q_t)
    solver.ComputeODE2RHS(mbs)
    f = solver.GetSystemResidual()[0:len(q)].copy()
    solver.FinalizeSolver(mbs, settings)
    return f

#the generalized forces at random states: link forces against loads on markers, forceUserFunction against jointForceVector
models = {variant: Model(variant) for variant in ['linkForces', 'loads', 'jointForces', 'userFunction']}
rng = np.random.default_rng(2)
(differenceLoads, differenceUser) = (0., 0.)
for k in range(3):
    (q, q_t) = (rng.standard_normal(5), rng.standard_normal(5))
    f = {variant: Forces(model[1], q, q_t) for (variant, model) in models.items()}
    differenceLoads = max(differenceLoads, np.max(np.abs(f['linkForces'] - f['loads']))/np.max(np.abs(f['loads'])))
    differenceUser = max(differenceUser, np.max(np.abs(f['userFunction'] - f['jointForces']))/np.max(np.abs(f['jointForces'])))
exu.Print('at random states: link forces against loads on markers', differenceLoads, ', forceUserFunction against jointForceVector', differenceUser)
Check(differenceLoads < 1e-14, 'link forces against loads: ' + str(differenceLoads))
Check(differenceUser < 1e-14, 'forceUserFunction against jointForceVector: ' + str(differenceUser))

#the motion with RK44
results = []
for variant in ['linkForces', 'loads']:
    (SC, mbs, tree) = Model(variant)
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 300
    settings.timeIntegration.endTime = 0.3
    settings.timeIntegration.verboseMode = 0
    show = not testIsActive and variant == 'linkForces'
    settings.solution.file.write = False
    settings.solution.storeInternal = show #for the SolutionViewer
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44)
    if show:
        mbs.SolutionViewer()
    results.append(np.array(mbs.systemData.GetODE2Coordinates()))
difference = np.max(np.abs(results[0] - results[1]))
exu.Print('RK44 after 0.3 s, link forces against loads on markers:', difference)
Check(difference < 1e-12, 'RK44: ' + str(difference))

#no potential energy with link forces
(SC, mbs, tree) = models['linkForces']
try:
    mbs.GetObjectOutput(tree, exu.OutputVariableType.PotentialEnergy)
    Check(False, 'the potential energy with link forces')
except Exception:
    pass

u = float(np.sum(np.abs(results[0]))) + testError
exu.Print('solution of kinematicTreeLinkForcesTest=', u)
exu.sys['testResult'] = u
