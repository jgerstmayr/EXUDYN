#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Modified Newton in the local frame (newton.modifiedNewtonLocalFrame): the kept Jacobian is turned with
#           the rotations of the nodes and of the joints' equations, so that a structure with large rotations needs
#           far fewer Jacobian updates than with modified Newton. Four models, generalized-alpha:
#           (a) a chain of rigid bodies (Euler parameters) connected by springs, spinning about the ground point;
#           (b) a robot of 7 rigid links with revolute joints, spinning about the vertical axis under gravity;
#           (c) an ANCF cable (NodePointSlope1), hinged by a spherical joint, spinning under gravity;
#           (d) a highly flexible ANCF cable, clamped, started with a spinning velocity field: large deformation.
#           newton.maxModifiedNewtonIterations = 6 lowers the number of iterations against the default of 8 at the
#           cost of a few more Jacobians. Run directly, the full models (1000 steps, 40 links, 64 elements) print
#           the iterations, Jacobians and times of full Newton, modified Newton and the local frame, and show each
#           in the SolutionViewer; the suite runs short versions with the local frame only.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np
import time

testIsActive = exu.sys.get('testIsActive', False)

def View(SC, zoom):
    """an oblique view from above onto the plane of rotation, the ground point in the center"""
    SC.visualizationSettings.general.autoFitScene = False
    SC.visualizationSettings.openGL.advanced.initialZoom = zoom
    SC.visualizationSettings.openGL.advanced.initialCenterPoint = [0, 0, 0]
    SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixX(0.3*np.pi)
    SC.visualizationSettings.loads.show = False

def RigidChain(nLinks=40, lLink=0.2, gap=0.01, omega=2*np.pi):
    """a chain of rigid bodies, springs between the end of a link and the start of the next, spinning about z"""
    SC = exu.SystemContainer(); mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround())
    w = np.array([0, 0, omega])
    bodies = []
    for i in range(nLinks):
        com = np.array([(i + 0.5)*(lLink + gap), 0, 0])
        bodies.append(mbs.CreateRigidBody(referencePosition=com, inertia=InertiaCuboid(1000., [lLink, 0.02, 0.02]),
                                          nodeType=exu.NodeType.RotationEulerParameters,
                                          initialVelocity=np.cross(w, com), initialAngularVelocity=w))
    for i in range(nLinks):
        mbs.CreateSpringDamper(itemNumbers=[oGround if i == 0 else bodies[i-1], bodies[i]],
                               localPosition0=[-0.5*gap, 0, 0] if i == 0 else [0.5*lLink, 0, 0],
                               localPosition1=[-0.5*lLink, 0, 0], referenceLength=gap, stiffness=1e4, damping=1.)
    sTip = mbs.AddSensor(SensorBody(bodyNumber=bodies[-1], localPosition=[0.5*lLink, 0, 0], storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Position))
    View(SC, 1.25*nLinks*(lLink + gap))
    return SC, mbs, sTip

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
    View(SC, 1.2*nLinks*lLink)
    return SC, mbs, sTip

def Cable(nElements=64, omega=2*np.pi, clamped=False, length=1.):
    """an ANCF cable along x under gravity, started with the velocity field of a rotation about z; hinged by a
    spherical joint, or clamped"""
    SC = exu.SystemContainer(); mbs = SC.AddSystem()
    lElement = length/nElements
    nodes = []
    for i in range(nElements+1):
        x = i*lElement
        velocities = [0]*6 if clamped and i == 0 else [0, omega*x, 0, 0, omega, 0] #the clamped node at rest
        nodes.append(mbs.AddNode(NodePointSlope1(referenceCoordinates=[x, 0, 0, 1, 0, 0], initialVelocities=velocities)))
    for i in range(nElements):
        mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i+1]], length=lElement, massPerLength=1.,
                                      bendingStiffness=2., axialStiffness=1e5,
                                      visualization=VObjectANCFCable(radius=0.01)))
    oGround = mbs.AddObject(ObjectGround())
    if clamped:
        for i in range(6):
            mbs.CreateCoordinateConstraint(itemNumbers=[nodes[0], None], coordinates=[i, None])
    else:
        mbs.AddObject(ObjectJointSpherical(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)),
                                                          mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[0]))]))
    for node in nodes:
        mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=node)), loadVector=[0, 0, -9.81*lElement]))
    sTip = mbs.AddSensor(SensorNode(nodeNumber=nodes[-1], storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Position))
    View(SC, 1.2*length)
    return SC, mbs, sTip

def Solve(model, method, endTime, stepSize, maxModifiedNewtonIterations=6):
    """method: 'full', 'modified' or 'local'; returns the statistics, the tip position and the model"""
    SC, mbs, sTip = model()
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
    simulationSettings.timeIntegration.adaptiveStep = False
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    newton = simulationSettings.timeIntegration.newton
    newton.useModifiedNewton = (method == 'modified')
    newton.modifiedNewtonLocalFrame = (method == 'local')
    if method != 'full':
        newton.maxModifiedNewtonIterations = maxModifiedNewtonIterations
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.file.writePeriod = 0.01
    simulationSettings.solution.sensors.writePeriod = 0.01
    start = time.perf_counter()
    mbs.SolveDynamic(simulationSettings)
    cpuTime = time.perf_counter() - start
    solver = mbs.sys['dynamicSolver']
    statistics = dict(iterations=solver.it.newtonStepsCount, jacobians=solver.it.newtonJacobiCount, time=cpuTime)
    return statistics, mbs.GetSensorStoredData(sTip)[-1, 1:], SC, mbs

#name, model of the full run, model of the suite, largest count of Jacobians of the suite run
cases = [('rigid chain', lambda: RigidChain(), lambda: RigidChain(nLinks=10), 3),
         ('robot', lambda: Robot(), lambda: Robot(), 15),
         ('cable spinning', lambda: Cable(), lambda: Cable(nElements=8), 3),
         ('cable clamped', lambda: Cable(omega=4*np.pi, clamped=True), lambda: Cable(nElements=8, omega=4*np.pi, clamped=True), 60)]

testResult = 0
errors = 0
for name, modelFull, modelSuite, maxJacobians in cases:
    if testIsActive: #short runs, the local frame only
        statistics, tip, SC, mbs = Solve(modelSuite, 'local', endTime=0.2, stepSize=1e-3)
        exu.Print(name + ': local frame, iterations', statistics['iterations'], ', Jacobians', statistics['jacobians'])
        if statistics['jacobians'] > maxJacobians:
            errors += 1
            exu.Print('  ERROR: more Jacobians than', maxJacobians)
    else:
        exu.Print('\n' + name + ' (1000 steps):')
        for method in ['full', 'modified', 'local']:
            statistics, tip, SC, mbs = Solve(modelFull, method, endTime=1., stepSize=1e-3)
            if method == 'full':
                tipFull = tip
            exu.Print('  %-9s iterations %5d, Jacobians %5d, time %.3f s, tip difference to full Newton %.1e' % (
                method, statistics['iterations'], statistics['jacobians'], statistics['time'], np.max(np.abs(tip - tipFull))))
        mbs.SolutionViewer() #the run with the local frame
    testResult += np.sum(tip)

testResult += 10*errors
exu.Print('solution of modifiedNewtonLocalFrameTest=', testResult)
exu.sys['testResult'] = testResult
