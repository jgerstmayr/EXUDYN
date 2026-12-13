#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The joints of UserItemCreator on the markers of the user kinematic tree (#3517): a tree of four links, with
#           a fixed and with a floating base, a rigid body each on a revolute joint at link 3, a prismatic joint at link 1
#           and a spherical joint at link 2, all on markers of AddKinematicTreeMarker,
#           against the same model of ObjectKinematicTree, MarkerKinematicTreeRigid and mbs.Create...Joint with
#           generalized-alpha over 0.05 s; the rotation of a marker with localRotation; SymbolicSystem of the user model:
#           its exact Jacobian against central differences and SolveGeneralizedAlpha against SolveDynamic. Run directly,
#           the SolutionViewer shows the user model on the floating base.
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

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('userKinematicTreeJointsTest: FAILED: ' + message)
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

def Model(user, floating, record=True):
    """the tree with three bodies on a revolute, a prismatic and a spherical joint, by
    UserItemCreator (recorded or not) or by the built-in items"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs) if user else mbs
    base = None
    if floating:
        body = creator.CreateRigidBody(inertia=InertiaCuboid(1000, [0.3, 0.2, 0.1]), referencePosition=[0, 0, 0],
                                       referenceRotationMatrix=RotationMatrixX(0.4), gravity=gravity,
                                       nodeType=exu.NodeType.RotationEulerParameters)
        base = mbs.GetObject(body)['nodeNumbers'][0] if user else mbs.GetObject(body)['nodeNumber']
    arguments = dict(listOfTreeLinks=Links(), referenceCoordinates=[0.3, -0.4, 0.05, 0.2], gravity=gravity,
                     baseOffset=[0.05, -0.02, 0.1], jointForceVector=[1, 2, 3, 4], jointPositionOffsetVector=[0.3, -0.2, 0.05, 0.1])
    if user:
        tree = creator.CreateKinematicTree(baseNodeNumber=base, **arguments)
        markers = [creator.AddKinematicTreeMarker(tree, i, [0.2, 0.02*i, -0.01]) for i in range(4)]
    else:
        tree = mbs.CreateKinematicTree(**arguments)
        if floating:
            mbs.SetObjectParameter(tree, 'baseNodeNumber', base)
        markers = [mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=i, localHT=exu.HT(translation=[0.2, 0.02*i, -0.01])))
                   for i in range(4)]
    mbs.Assemble() #the reference positions and rotations of the markers for the joints
    for (marker, joint, axis) in [(markers[3], 'revolute', [0, 0, 1]), (markers[1], 'prismatic', [1, 0.2, 0]),
                                  (markers[2], 'spherical', None)]:
        position = mbs.GetMarkerOutput(marker, exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Reference)
        body = creator.CreateRigidBody(inertia=InertiaCuboid(500, [0.2, 0.1, 0.1]), referencePosition=position + [0.1, 0, 0],
                                       gravity=gravity, nodeType=exu.NodeType.RotationEulerParameters)
        if joint == 'revolute':
            creator.CreateRevoluteJoint(itemNumbers=[marker, body], position=[], axis=axis)
        elif joint == 'prismatic':
            creator.CreatePrismaticJoint(itemNumbers=[marker, body], position=[], axis=axis)
        else:
            creator.CreateSphericalJoint(itemNumbers=[body, marker], position=[])
    if user and record:
        creator.Record()
        mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs, markers)

def Settings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.timeIntegration.numberOfSteps = 10
    settings.timeIntegration.endTime = 0.05
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-14
    return settings

u = 0.
for floating in [False, True]:
    name = 'floating base' if floating else 'fixed base'
    results = []
    for user in [False, True]:
        (SC, mbs, markers) = Model(user, floating)
        settings = Settings()
        show = not testIsActive and user and floating
        settings.solution.storeInternal = show #for the SolutionViewer
        mbs.SolveDynamic(settings)
        if show:
            mbs.SolutionViewer()
        results.append(np.array(mbs.systemData.GetODE2Coordinates()))
    difference = np.max(np.abs(results[1] - results[0]))/np.max(np.abs(results[0]))
    exu.Print(name, ': the joints on the markers of the user tree against the built-in items after 0.05 s:', difference)
    Check(difference < 1e-9, name + ': ' + str(difference))
    u += float(np.sum(np.abs(results[0])))

    #the symbolic system of the user model
    (SC, mbs, markers) = Model(True, floating)
    system = SymbolicSystem(mbs)
    (q0, q_t0) = system.InitialState()
    rng = np.random.default_rng(3)
    state = (q0, q_t0 + 0.1*rng.standard_normal(system.nODE2), rng.standard_normal(system.nODE2), np.zeros(0), np.zeros(0),
             rng.standard_normal(system.nAE), 0.1)
    factors = dict(factor_q=1., factor_q_t=30., factor_q_tt=4000.)
    jacobian = system.SystemJacobian(*state, **factors)
    differenceJacobian = np.max(np.abs(jacobian - SymbolicSystemBase.SystemJacobian(system, *state, **factors)))/np.max(np.abs(jacobian))
    result = SolveGeneralizedAlpha(system, Settings())
    differenceSolver = np.max(np.abs(result['q'][-1] - results[1]))/np.max(np.abs(results[1]))
    exu.Print(name, ': SymbolicSystem, exact Jacobian against central differences', differenceJacobian,
              ', SolveGeneralizedAlpha against SolveDynamic', differenceSolver)
    Check(differenceJacobian < 1e-8 and differenceSolver < 1e-9, name + ': SymbolicSystem ' + str(differenceJacobian) + ', '
          + str(differenceSolver))

#a marker with localRotation: the rotation of the link turned by it
SC = exu.SystemContainer()
mbs = SC.AddSystem()
creator = UserItemCreator(mbs)
tree = creator.CreateKinematicTree(listOfTreeLinks=Links(), referenceCoordinates=[0.3, -0.4, 0.05, 0.2])
R = RotationMatrixZ(0.3) @ RotationMatrixX(-0.7)
(marker, markerTurned) = [creator.AddKinematicTreeMarker(tree, 2, [0.1, 0, 0], localRotation=rotation) for rotation in [None, R]]
mbs.Assemble()
(A, ATurned) = [np.array(mbs.GetMarkerOutput(m, exu.OutputVariableType.RotationMatrix)).reshape(3, 3) for m in [marker, markerTurned]]
Check(np.max(np.abs(ATurned - A @ R)) < 1e-14, 'localRotation: ' + str(np.max(np.abs(ATurned - A @ R))))
try:
    creator.AddKinematicTreeMarker(tree, 0, [0, 0, 0], localRotation=[1, 0, 0])
    Check(False, 'a localRotation that is not 3 x 3')
except ValueError:
    pass

u = round(u, 8) + testError #rounded: the results of the solvers agree to the error of the iterations
exu.Print('solution of userKinematicTreeJointsTest=', u)
exu.sys['testResult'] = u
