#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  UserItemCreator.SetKinematicTreeParameter (#3518): the joint offsets, joint forces, gravity and link forces of
#           the user kinematic tree changed in a preStepUserFunction, in the tree and in its markers, against
#           ObjectKinematicTree with mbs.SetObjectParameter: a tree of four links on a floating base, a spring-damper on
#           a marker of link 2, recorded, with generalized-alpha; what it refuses. Run directly, the SolutionViewer shows
#           the user tree.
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

from exudyn import cMath #the functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('userKinematicTreeParametersTest: FAILED: ' + message)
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

def Parameters(t):
    """the parameters of the tree at time t"""
    return {'jointPositionOffsetVector': [0.3*cMath.sin(5*t), -0.2*t, 0.05*cMath.cos(3*t), 0.4*t],
            'jointVelocityOffsetVector': [1.5*cMath.cos(5*t), -0.2, -0.15*cMath.sin(3*t), 0.4],
            'jointForceVector': [2*t, -3*t, 10*t, 1],
            'gravity': [0, -9.81*(1 + t), 0.5*t],
            'linkForces': [[t, 0, 0], [0, 2*t, 0], [0, 0, -t], [t, t, 0]]}

def Model(user):
    """the tree on a floating base with a spring-damper on a marker of link 2; its parameters set before each step"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs) if user else mbs
    ground = creator.CreateGround()
    body = creator.CreateRigidBody(inertia=InertiaCuboid(1000, [0.3, 0.2, 0.1]), referencePosition=[0, 0, 0],
                                   referenceRotationMatrix=RotationMatrixX(0.4), gravity=gravity,
                                   nodeType=exu.NodeType.RotationEulerParameters)
    base = mbs.GetObject(body)['nodeNumbers'][0] if user else mbs.GetObject(body)['nodeNumber']
    arguments = dict(listOfTreeLinks=Links(), initialCoordinates=[0.3, -0.4, 0.05, 0.2], gravity=gravity,
                     baseOffset=[0.05, -0.02, 0.1], linkForces=[[0., 0., 0.]]*4)
    if user:
        tree = creator.CreateKinematicTree(baseNodeNumber=base, **arguments)
        marker = creator.AddKinematicTreeMarker(tree, 2, [0.1, 0.02, 0.2])
        Set = creator.SetKinematicTreeParameter
    else:
        tree = mbs.CreateKinematicTree(**arguments)
        mbs.SetObjectParameter(tree, 'baseNodeNumber', base)
        marker = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=2, localHT=exu.HT(translation=[0.1, 0.02, 0.2])))
        def Set(objectNumber, name, value):
            mbs.SetObjectParameter(objectNumber, name, exu.Vector3DList(value) if name == 'linkForces' else value)
    creator.CreateCartesianSpringDamper(itemNumbers=[ground, marker], localPosition0=[0.6, 0.4, 0.3], stiffness=[500, 800, 300],
                                        damping=[5, 5, 5])
    def PreStep(mbs, t):
        for (name, value) in Parameters(t).items():
            Set(tree, name, value)
        return True
    mbs.SetPreStepUserFunction(PreStep)
    if user:
        creator.Record()
        mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs, creator, tree)

results = []
for user in [False, True]:
    (SC, mbs, creator, tree) = Model(user)
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = 200
    settings.timeIntegration.endTime = 0.2
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-14
    show = not testIsActive and user
    settings.solution.file.write = False
    settings.solution.storeInternal = show #for the SolutionViewer
    mbs.SolveDynamic(settings)
    if show:
        mbs.SolutionViewer()
    results.append(np.array(mbs.systemData.GetODE2Coordinates()))
difference = np.max(np.abs(results[1] - results[0]))/np.max(np.abs(results[0]))
exu.Print('parameters set before each step, the user tree against ObjectKinematicTree after 0.2 s:', difference)
Check(difference < 1e-9, 'the parameters set in the steps: ' + str(difference))

#what is refused
for (name, value) in [('baseOffset', [0, 0, 0]), ('jointForceVector', [1, 2, 3]), ('gravity', [0, -9.81])]:
    try:
        creator.SetKinematicTreeParameter(tree, name, value)
        Check(False, name + ' ' + str(value) + ' not refused')
    except ValueError:
        pass
SC = exu.SystemContainer()
mbs = SC.AddSystem()
creatorNoLoads = UserItemCreator(mbs)
treeNoLoads = creatorNoLoads.CreateKinematicTree(listOfTreeLinks=Links())
try:
    creatorNoLoads.SetKinematicTreeParameter(treeNoLoads, 'linkForces', [[0, 0, 0]]*4)
    Check(False, 'linkForces of a tree without them not refused')
except ValueError:
    pass

u = float(np.sum(np.abs(results[0])))
u = round(u, 8) + testError #rounded: the results agree to the error of the iterations
exu.Print('solution of userKinematicTreeParametersTest=', u)
exu.sys['testResult'] = u
