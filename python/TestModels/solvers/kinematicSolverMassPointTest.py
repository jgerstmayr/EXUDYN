#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.SolveKinematic: a mass point on a rod of length 1 to the origin, its x-coordinate driven by a
#           CoordinateConstraint with x = 0.5 sin(t); the positions, velocities, accelerations, the rod force and the
#           drive force against the analytic solution, with gravity and mass, without both (a pure kinematic model),
#           without the accelerations, and with two difference steps.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

def MassPointOnRod(mass, g):
    """the model, with the analytic solution as a function of time"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
        graphics.CheckerBoard(point=[0, -1.2, -0.1], size=3, nTiles=12)])))
    nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, -1], initialCoordinates=[0.1, 0.05]))
    mbs.AddObject(MassPoint2D(mass=mass, nodeNumber=nPoint, visualization=VMassPoint2D(graphicsData=[
        graphics.Sphere(radius=0.06, color=graphics.color.red, nTiles=24)])))
    mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
    mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
    oRod = mbs.AddObject(DistanceConstraint(markerNumbers=[mGround, mPoint], distance=1,
                                            visualization=VDistanceConstraint(drawSize=0.02)))
    nGround = mbs.AddNode(NodePointGround())
    mGroundX = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    mPointX = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=0))
    oDrive = mbs.AddObject(CoordinateConstraint(markerNumbers=[mGroundX, mPointX],
                                                offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.5*cMath.sin(t)))
    if mass != 0:
        mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[0, -mass*g, 0]))
    sAcceleration = mbs.AddSensor(SensorNode(nodeNumber=nPoint, outputVariableType=exu.OutputVariableType.Acceleration,
                                             storeInternal=True))
    sRod = mbs.AddSensor(SensorObject(objectNumber=oRod, outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
    sDrive = mbs.AddSensor(SensorObject(objectNumber=oDrive, outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
    mbs.Assemble()
    return SC, mbs, mPoint, sAcceleration, sRod, sDrive

def Analytic(t, mass, g):
    """positions, velocities and accelerations relative to the reference [0, -1], the tension of the rod and the
    force of the drive on the coordinate x"""
    x, xd, xdd = 0.5*cMath.sin(t), 0.5*cMath.cos(t), -0.5*cMath.sin(t)
    y = -np.sqrt(1 - x**2)
    yd = -x*xd/y
    ydd = -(xd**2 + x*xdd + yd**2)/y
    tension = -mass*(ydd + g)/y   #m [xdd, ydd] = [F, -m g] - tension [x, y]
    force = mass*xdd + tension*x
    return np.array([x, y + 1]).T, np.array([xd, yd]).T, np.array([xdd, ydd]).T, tension, force

def Run(mass, g, computeAccelerations=True, differenceTimeStep=1e-3, show=False):
    SC, mbs, mPoint, sAcceleration, sRod, sDrive = MassPointOnRod(mass, g)
    settings = exu.SimulationSettings()
    settings.kinematicSolver.endTime = 3
    settings.kinematicSolver.numberOfSteps = 30
    settings.kinematicSolver.verboseMode = 0
    settings.kinematicSolver.computeAccelerations = computeAccelerations
    settings.kinematicSolver.differenceTimeStep = differenceTimeStep
    settings.solution.file.write = False
    settings.solution.storeInternal = show #for the SolutionViewer
    result = mbs.SolveKinematic(settings, outputs=[
        {'marker': mPoint, 'variableType': exu.OutputVariableType.Displacement, 'components': [0, 1], 'name': 'u'},
        {'marker': mPoint, 'variableType': exu.OutputVariableType.Velocity, 'components': [0, 1], 'name': 'v'}])
    t = result['time']
    position, velocity, acceleration, tension, force = Analytic(t, mass, g)
    errors = {'u': np.max(abs(result['outputs'][:, 0:2] - position)),
              'v': np.max(abs(result['outputs'][:, 2:4] - velocity)),
              'a': np.max(abs(mbs.GetSensorStoredData(sAcceleration)[:, 1:3] - acceleration)) if computeAccelerations else 0.,
              'rod': np.max(abs(mbs.GetSensorStoredData(sRod)[:, 1] - tension)) if computeAccelerations else 0.,
              'drive': np.max(abs(mbs.GetSensorStoredData(sDrive)[:, 1] + force)) if computeAccelerations else 0.}
    if show:
        mbs.SolutionViewer()
    return result, errors, mbs, sAcceleration, sRod

#with mass and gravity
result, errors, mbs, sAcceleration, sRod = Run(1., 1., show=not testIsActive)
exu.Print('mass and gravity:', len(result['time']), 'time points, the largest errors', errors, result['outputNames'])
checks += [len(result['time']) == 31, result['time'][0] == 0., abs(result['time'][-1] - 3) < 1e-14]
checks += [result['outputNames'] == ['u.x', 'u.y', 'v.x', 'v.y']]
checks += [errors['u'] < 1e-14, errors['v'] < 1e-11, errors['a'] < 1e-8, errors['rod'] < 1e-8, errors['drive'] < 1e-8]

#a pure kinematic model: no mass, no load; the accelerations from the constraints alone, the forces zero
result, errors, mbs, sAcceleration, sRod = Run(0., 0.)
exu.Print('no mass:', errors)
checks += [errors['u'] < 1e-14, errors['v'] < 1e-11, errors['a'] < 1e-8, errors['rod'] < 1e-14, errors['drive'] < 1e-14]

#velocities only: no accelerations, the multipliers of the static equilibrium (the rod carries the weight)
result, errors, mbs, sAcceleration, sRod = Run(1., 1., computeAccelerations=False)
staticTension = 1./np.sqrt(1 - (0.5*cMath.sin(result['time']))**2)
exu.Print('without accelerations:', errors)
checks += [errors['u'] < 1e-14, errors['v'] < 1e-11, np.max(abs(mbs.GetSensorStoredData(sAcceleration)[:, 1:3])) == 0.,
           np.max(abs(mbs.GetSensorStoredData(sRod)[:, 1] - staticTension)) < 1e-10]

#the difference step: 1e-2 is still accurate for the drive of angular frequency 1, 1e-5 has the round-off 1e-16/h^2
for (h, tolerance) in [(1e-2, 1e-8), (1e-5, 1e-5)]:
    result, errors, mbs, sAcceleration, sRod = Run(1., 1., differenceTimeStep=h)
    exu.Print('difference step', h, ':', errors)
    checks += [errors['a'] < tolerance, errors['drive'] < tolerance]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of kinematicSolverMassPointTest=', testResult)
exu.sys['testResult'] = testResult
