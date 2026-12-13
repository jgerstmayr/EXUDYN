#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJointCurve: a rigid body with all rotations locked runs once around three closed horizontal tracks
#           without gravity, at constant speed; at the joints of the segments its angular velocity jumps where the
#           curvature jumps, and its angular acceleration where the derivative of the curvature jumps:
#           (a) a stadium of lines and arcs (screw segments), C1: the angular velocity jumps by v/R = 2 rad/s, an
#               impact that costs kinetic energy;
#           (b) the cubic spline through points of the stadium, C2: the angular velocity is continuous, the angular
#               acceleration jumps by v^2 times the jump of the derivative of the curvature, 8 rad/s^2 (measured 18,
#               with the ringing of generalized-alpha at a jump, which a mean over 10 steps does not remove);
#           (c) the quintic spline through the same points, C4: both continuous, the energy kept.
#           A jump is the largest difference of the means over 10 steps after and before a step, of the angular
#           velocity and acceleration about the vertical; a single step shows the ringing of generalized-alpha at a
#           jump. The result is the number of passed checks plus the curve parameter of (a) at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-23
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn.cUtilities import Curve
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
R, a, v0 = 1., 2., 2. #the radius of the arcs, the length of the lines, the speed
tEnd, nSteps = 5.2, 5200

#the stadium: a line along x at y=-R, an arc about [a/2, 0], a line back at y=R, an arc about [-a/2, 0]
stadium = curves.CurveMatrix([curves.LineSegment([-a/2, -R, 0], [a/2, -R, 0], normal=[0, 1, 0]),
                              curves.ArcSegment([a/2, -R, 0], [1, 0, 0], [0, 1, 0], R, np.pi),
                              curves.LineSegment([a/2, R, 0], [-a/2, R, 0], normal=[0, -1, 0]),
                              curves.ArcSegment([-a/2, R, 0], [-1, 0, 0], [0, -1, 0], R, np.pi)])
#points on the stadium for the splines: 4 on each line, 6 on each arc
points = []
for (x0, y0, sign) in [(-a/2, -R, 1), (a/2, R, -1)]:
    points += [[x0 + sign*a/4*i, y0, 0] for i in range(4)]
    centre = [sign*a/2, 0]
    points += [[centre[0] + sign*R*cMath.sin(np.pi/6*i), -sign*R*cMath.cos(np.pi/6*i), 0] for i in range(6)]
directors = [[0, 0, 1]]*len(points)
tracks = [('C1, lines and arcs', stadium),
          ('C2, cubic spline', curves.SplineCurve(points, degree=3, closed=True, directors=directors)),
          ('C4, quintic spline', curves.SplineCurve(points, degree=5, closed=True, directors=directors))]

def Jump(x, w=10):
    """the largest difference of the means of w values after and before an index"""
    c = np.cumsum(np.concatenate([[0.], x]))
    mean = (c[w:] - c[:-w])/w #mean[k]: the mean of x[k:k+w]
    return np.max(np.abs(mean[w:] - mean[:-w]))

def Run(segments, name):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.1], size=5)])
    mTrack = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=segments,
                                            visualization=VMarkerRigidCurve(pointsPerSegment=32)))
    start = Curve(segments).Evaluate(0, 0.)
    tangent = start['position'][1]
    body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.2, 0.1, 0.1]), referencePosition=start['position'][0],
                               referenceRotationMatrix=start['frame'], initialVelocity=v0*tangent/cMath.norm(tangent),
                               initialAngularVelocity=v0/cMath.norm(tangent)*np.array(start['curvature']), gravity=[0, 0, 0],
                               graphicsDataList=[graphics.Brick(size=[0.2, 0.1, 0.1], color=graphics.color.orange)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
    joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)), mTrack], nodeNumber=nData,
                                           constrainRotations=[1, 1, 1]))
    sOmega = mbs.AddSensor(SensorBody(bodyNumber=body, storeInternal=True, outputVariableType=exu.OutputVariableType.AngularVelocity))
    sAlpha = mbs.AddSensor(SensorBody(bodyNumber=body, storeInternal=True, outputVariableType=exu.OutputVariableType.AngularAcceleration))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = nSteps
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = 0.02
    settings.solution.sensors.writePeriod = tEnd/nSteps #every step
    mbs.SolveDynamic(settings)
    omega = mbs.GetSensorStoredData(sOmega)[:, 3]
    alpha = mbs.GetSensorStoredData(sAlpha)[:, 3]
    speed = cMath.norm(mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity))
    s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
    return SC, mbs, Jump(omega[1:]), Jump(alpha[2:]), speed, s

results = []
for (name, segments) in tracks:
    results.append(Run(segments, name))
    exu.Print(name, ': jump of omega', results[-1][2], ', of alpha', results[-1][3], ', speed', results[-1][4], ', s', results[-1][5])

jumpOmega = [r[2] for r in results]
jumpAlpha = [r[3] for r in results]
checks += [abs(jumpOmega[0] - v0/R) < 0.1*v0/R, jumpOmega[1] < 0.05*v0/R, jumpOmega[2] < 0.05*v0/R]
checks += [jumpAlpha[1] > 5., jumpAlpha[2] < 0.1*jumpAlpha[1]]
checks += [results[0][4] < v0, abs(results[1][4] - v0) < 1e-3*v0, abs(results[2][4] - v0) < 1e-3*v0]

if not testIsActive:
    for r in results:
        r[0].visualizationSettings.openGL.light0.shadow = 0.3
        r[1].SolutionViewer()

u = float(sum(checks) + results[0][5])
exu.Print('checks', checks)
exu.Print('solution of jointCurveTracksTest=', u)
exu.sys['testResult'] = u
