#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The implicit Runge-Kutta solvers with modified Newton in the local frame
#           (newton.modifiedNewtonInLocalFrame): the factorized stage Jacobian is kept over the steps and turned with
#           the nodes, so that a rotating model needs a few Jacobians instead of one per step. Two
#           models: (a) a robot of 7 rigid links (Euler parameters) with revolute joints, spinning about the vertical
#           axis under gravity; (b) an ANCF cable (NodePointSlope1), hinged by a spherical joint, spinning under
#           gravity, with a small stiffness-proportional damping. Radau5 and LobattoIIIA4 with constant step size,
#           each with the default modified Newton (a Jacobian per step) and in the local frame; the tips agree to the
#           Newton tolerance. LobattoIIIA4, without numerical damping, keeps the vibrations of the cable: without its
#           damping it needs about every second Jacobian. The cable also with automatic step size, where the step
#           size changes in every step and the Jacobian is kept over the changes, and a cable of 32 elements with
#           automatic step size by RadauIIA3 and LobattoIIIC4GGL, whose Newton iteration stagnates at the round-off of
#           the stiff axial forces and is accepted there instead of reducing the step size. Run directly, 500 steps
#           of 2 ms print the Jacobians and times; the suite runs 0.02 to 0.1 s, the cable of 32 elements with
#           RadauIIA3 only.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-18, shorter in the suite 2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np
import time

testIsActive = exu.sys.get('testIsActive', False)

def Robot(nLinks=7, lLink=0.3, omega=4*np.pi):
    """a serial robot of rigid links (Euler parameters) with revolute joints, spinning about z under gravity"""
    SC = exu.SystemContainer(); mbs = SC.AddSystem()
    previous = mbs.AddObject(ObjectGround())
    axes = [[0, 0, 1], [0, 1, 0], [1, 0, 0], [0, 1, 0], [1, 0, 0], [0, 1, 0], [1, 0, 0]]
    w = np.array([0, 0, omega])
    for i in range(nLinks):
        com = np.array([(i + 0.5)*lLink, 0, 0])
        body = mbs.CreateRigidBody(referencePosition=com, inertia=InertiaCuboid(2000., [lLink, 0.06, 0.06]),
                                   nodeType=exu.NodeType.RotationEulerParameters, gravity=[0, 0, -9.81],
                                   initialVelocity=np.cross(w, com), initialAngularVelocity=w)
        mbs.CreateRevoluteJoint(itemNumbers=[previous, body], position=[i*lLink, 0, 0], axis=axes[i],
                                useGlobalFrame=True)
        previous = body
    sTip = mbs.AddSensor(SensorBody(bodyNumber=previous, localPosition=[0.5*lLink, 0, 0], storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Position))
    return SC, mbs, sTip

def Cable(nElements=16, omega=2*np.pi, length=1.):
    """an ANCF cable along x under gravity, hinged by a spherical joint, started with the velocity field of a
    rotation about z; damped proportionally to the stiffness, 2e-5 s"""
    SC = exu.SystemContainer(); mbs = SC.AddSystem()
    lElement = length/nElements
    nodes = []
    for i in range(nElements+1):
        x = i*lElement
        nodes.append(mbs.AddNode(NodePointSlope1(referenceCoordinates=[x, 0, 0, 1, 0, 0],
                                                 initialVelocities=[0, omega*x, 0, 0, omega, 0])))
    for i in range(nElements):
        mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=lElement, massPerLength=1.,
                                      bendingStiffness=2., axialStiffness=1e5, axialDamping=2., bendingDamping=4e-5))
    oGround = mbs.AddObject(ObjectGround())
    mbs.AddObject(ObjectJointSpherical(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)),
                                                      mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[0]))]))
    for node in nodes:
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=[0, 0, -9.81*lElement]))
    sTip = mbs.AddSensor(SensorNode(nodeNumber=nodes[-1], storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Position))
    return SC, mbs, sTip

def Solve(model, solverType, localFrame, endTime, stepSize, automaticStepSize=False):
    """returns the Jacobians, the time and the tip position at the end"""
    SC, mbs, sTip = model()
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
    simulationSettings.timeIntegration.automaticStepSize = automaticStepSize
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.newton.modifiedNewtonInLocalFrame = localFrame
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = 0.01
    start = time.perf_counter()
    mbs.SolveDynamic(simulationSettings, solverType=solverType)
    cpuTime = time.perf_counter() - start
    return mbs.sys['dynamicSolver'].it.newtonJacobiCount, cpuTime, mbs.GetSensorStoredData(sTip)[-1, 1:]

#name, model, automatic step size, the end time of the suite run, the solvers with the largest counts of Jacobians of
#the suite run in the local frame
Radau5, LobattoIIIA4 = exu.DynamicSolverType.Radau5, exu.DynamicSolverType.LobattoIIIA4
Radau3, LobattoIIIC4GGL = exu.DynamicSolverType.Radau3, exu.DynamicSolverType.LobattoIIIC4GGL
cases = [('robot', Robot, False, 0.1, [(Radau5, 10), (LobattoIIIA4, 10)]),
         ('cable', Cable, False, 0.1, [(Radau5, 5), (LobattoIIIA4, 15)]),
         ('cable, automatic step size', Cable, True, 0.02, [(Radau5, 40), (LobattoIIIA4, 30)]),
         ('cable 32, automatic step size', lambda: Cable(nElements=32), True, 0.02,
          [(Radau3, 60)] + ([] if testIsActive else [(LobattoIIIC4GGL, 60)]))] #the suite: Radau3 only, for its time

testResult = 0
errors = 0
for name, model, automaticStepSize, suiteEndTime, solvers in cases:
    for solverType, maxJacobiansSolver in solvers:
        caseEndTime = suiteEndTime if testIsActive else 1.
        (jacobians0, time0, tip0) = Solve(model, solverType, False, caseEndTime, 2e-3, automaticStepSize)
        (jacobians, cpuTime, tip) = Solve(model, solverType, True, caseEndTime, 2e-3, automaticStepSize)
        difference = np.max(np.abs(tip - tip0))
        exu.Print('%-29s %-15s Jacobians %4d / %4d in the local frame, time %.3f / %.3f s, tip difference %.1e' % (
            name, str(solverType).split('.')[-1], jacobians0, jacobians, time0, cpuTime, difference))
        if difference > 1e-6 or (testIsActive and jacobians > maxJacobiansSolver):
            errors += 1
            exu.Print('  ERROR: tip difference or more Jacobians than', maxJacobiansSolver)
        testResult += np.sum(tip)

testResult += 10*errors
exu.Print('solution of implicitRungeKuttaLocalFrameTest=', testResult)
exu.sys['testResult'] = testResult
