#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.SetPreStageUserFunction (#3535): a value set at the time of each stage keeps the order of the
#           multi-stage solvers. (1) Two masses on a spring, the first fixed, a load 10 sin(2t) on the second, set in
#           the PreStageUserFunction: Radau5 and RK44 give the solution of a loadUserFunction to rounding.
#           (2) A serial robot of three revolute joints, ObjectKinematicTree with PD control, its joint targets set
#           along a trajectory in the PreStageUserFunction: the error at h and h/2 against h/8 (Radau5 h = 0.02, RK44
#           h = 0.002) shows order 5 and 4; with the targets set in the PreStepUserFunction, constant during
#           the step, about 1. (3) Radau5 calls the PreNewtonResidualUserFunction, with the time of the end of
#           the step: a load set there acts as one set in the PreStepUserFunction.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

omega = 2.

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) and (3): two masses on a spring, the load on the second set in different ways
def TwoMasses(solver, h, mode):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(Node1D(referenceCoordinates=[0])) for i in range(2)]
    markers = [mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=n, coordinate=0)) for n in nodes]
    for n in nodes:
        mbs.AddObject(Mass1D(nodeNumber=n, mass=1.))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    mbs.AddObject(CoordinateSpringDamper(markerNumbers=markers, stiffness=100., damping=1.))
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, markers[0]]))
    if mode == 'loadUserFunction':
        load = mbs.AddLoad(LoadCoordinate(markerNumber=markers[1], loadUserFunction=lambda mbs, t, load: 10*cMath.sin(omega*t)))
    else:
        load = mbs.AddLoad(LoadCoordinate(markerNumber=markers[1], load=0.))
    def SetLoad(mbs, t):
        mbs.SetLoadParameter(load, 'load', 10*cMath.sin(omega*t))
    if mode == 'preStage':
        mbs.SetPreStageUserFunction(SetLoad)
    elif mode == 'preStep':
        mbs.SetPreStepUserFunction(lambda mbs, t: SetLoad(mbs, t) or True)
    elif mode == 'preNewton':
        mbs.SetPreNewtonResidualUserFunction(lambda mbs, t, newtonIt, discontinuousIt: SetLoad(mbs, t))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = int(round(1/h))
    settings.timeIntegration.endTime = 1
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.automaticStepSize = False
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-14
    settings.timeIntegration.explicit.eliminateConstraints = True
    settings.solution.file.write = False
    mbs.SolveDynamic(settings, solverType=solver)
    return mbs.GetNodeOutput(nodes[1], exu.OutputVariableType.Coordinates)

result = 0.
for solver in [exu.DynamicSolverType.Radau5, exu.DynamicSolverType.RK44]:
    xUser = TwoMasses(solver, 0.01, 'loadUserFunction')
    xStage = TwoMasses(solver, 0.01, 'preStage')
    exu.Print(solver, ': loadUserFunction', xUser, ', PreStageUserFunction', xStage)
    result += xStage + (1 if abs(xStage - xUser) > 1e-12 else 0) #the second part must be zero

xStep = TwoMasses(exu.DynamicSolverType.Radau5, 0.01, 'preStep')
xNewton = TwoMasses(exu.DynamicSolverType.Radau5, 0.01, 'preNewton')
exu.Print('Radau5: PreStepUserFunction', xStep, ', PreNewtonResidualUserFunction', xNewton)
result += (1 if abs(xNewton - xStep) > 1e-12 else 0) #must be zero

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a serial robot, the joint targets along a trajectory
amplitudes = [0.8, -0.6, 0.5]

def Targets(t):
    return [a*cMath.sin(omega*t) for a in amplitudes]

def Robot(solver, h, mode, showGraphics=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    L, w = 0.4, 0.04
    nLinks = len(amplitudes)
    nKT = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0]*nLinks, initialCoordinates=[0]*nLinks,
                                      initialCoordinates_t=[0]*nLinks, numberOfODE2Coordinates=nLinks))
    linkGraphics = [[graphics.Brick(centerPoint=[0.5*L, 0, 0], size=[L, w, w], color=graphics.color.steelblue)]]*nLinks
    oKT = mbs.AddObject(ObjectKinematicTree(nodeNumber=nKT, linkParents=list(range(-1, nLinks-1)),
                                            jointTypes=[exu.JointType.RevoluteZ, exu.JointType.RevoluteY, exu.JointType.RevoluteY],
                                            jointTransformations=exu.Matrix3DList([np.eye(3)]*nLinks),
                                            jointOffsets=exu.Vector3DList([[0, 0, 0]] + [[L, 0, 0]]*(nLinks-1)),
                                            linkInertiasCOM=exu.Matrix3DList([np.eye(3)*0.002]*nLinks),
                                            linkCOMs=exu.Vector3DList([[0.5*L, 0, 0]]*nLinks),
                                            linkMasses=[1.]*nLinks, gravity=[0, 0, -9.81],
                                            jointPositionOffsetVector=[0]*nLinks, jointPControlVector=[200]*nLinks,
                                            jointVelocityOffsetVector=[0]*nLinks, jointDControlVector=[5]*nLinks,
                                            visualization=VObjectKinematicTree(graphicsDataList=linkGraphics)))
    def SetTargets(mbs, t):
        mbs.SetObjectParameter(oKT, 'jointPositionOffsetVector', Targets(t))
        mbs.SetObjectParameter(oKT, 'jointVelocityOffsetVector', [a*omega*cMath.cos(omega*t) for a in amplitudes])
    if mode == 'preStage':
        mbs.SetPreStageUserFunction(SetTargets)
    else:
        mbs.SetPreStepUserFunction(lambda mbs, t: SetTargets(mbs, t) or True)
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = int(round(1/h))
    settings.timeIntegration.endTime = 1
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.automaticStepSize = False
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-14
    settings.solution.file.write = False
    settings.solution.storeInternal = showGraphics #for the SolutionViewer
    mbs.SolveDynamic(settings, solverType=solver)
    if showGraphics:
        mbs.SolutionViewer()
    return np.array(mbs.GetNodeOutput(nKT, exu.OutputVariableType.Coordinates))

for (solver, h) in [(exu.DynamicSolverType.Radau5, 0.02), (exu.DynamicSolverType.RK44, 0.002)]: #RK44 is unstable from h = 0.004 on
    reference = Robot(solver, h/8, 'preStage')
    for mode in ['preStage', 'preStep']:
        errors = [cMath.norm(Robot(solver, hh, mode) - reference) for hh in [h, h/2]]
        order = cMath.log(errors[0]/errors[1])/cMath.log(2.)
        exu.Print(solver, mode, ': errors', errors, ', order', round(order, 2))
        if mode == 'preStage':
            result += cMath.norm(reference) + (0 if order >= 3.5 else 1) #the second part must be zero
        else:
            result += (0 if order <= 1.5 else 1) #must be zero

if not testIsActive:
    Robot(exu.DynamicSolverType.Radau5, 0.01, 'preStage', showGraphics=True)

exu.Print('preStageUserFunctionTest result=', result)
exu.sys['testResult'] = result
