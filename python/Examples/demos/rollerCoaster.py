#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A roller coaster: a car, a rigid body, runs around a closed track with a drop, a vertical loop and two
#           banked turns, without friction. The track is a quintic spline through points (exudyn.curves.SplineCurve),
#           C4, with directors that point up on the straights, to the centre in the loop and tilt into the turns;
#           ObjectJointCurve keeps the car on the track with all its rotations locked to the frame of the curve,
#           so that the car follows the banking and its angular velocity and acceleration are continuous. The energy
#           is kept; the joint force divided by the weight of the car is the load factor felt in it.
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

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

#the points of the track and the up directions of the car there; z is up
up = [0, 0, 1]
def Bank(towards, angle):
    """up, tilted by angle (degrees) towards the horizontal direction towards"""
    a = angle*np.pi/180
    d = np.array(towards, dtype=float)
    return list(cMath.cos(a)*np.array(up) + cMath.sin(a)*d/cMath.norm(d))
R = 3. #the radius of the loop, about [18, y, 4] in the x-z plane, drifting in y
track = [([0, 0, 10], up), ([5, 0, 9.6], up), ([9, 0, 5], up), ([13, 0, 1.2], up), #the drop
         ([18, 0.1, 1], up), ([18 + R, 0.4, 1 + R], [-1, 0, 0]), ([18, 0.8, 1 + 2*R], [0, 0, -1]), #the loop
         ([18 - R, 1.2, 1 + R], [1, 0, 0]), ([18, 1.5, 1], up),
         ([24, 1.7, 1.2], up), ([30, 3, 1.8], Bank([0, 1, 0], 10)), #the first banked turn, about [30, 9]
         ([35, 9, 2.5], Bank([-1, 0, 0], 35)), ([30, 15, 3.2], Bank([0, -1, 0], 10)),
         ([20, 15.5, 4.5], up), ([10, 15, 7.5], up), ([2, 14, 9.6], up), #the climb back
         ([-4, 11, 10], Bank([1, -0.3, 0], 25)), ([-6, 5, 10], Bank([1, 0, 0], 35)), #the second turn
         ([-4, 1, 10], Bank([1, 1, 0], 15))]
points = [p for (p, d) in track]
directors = [d for (p, d) in track]
segments = curves.SplineCurve(points, degree=5, closed=True, directors=directors)
curve = Curve(segments)
length = curve.Length()

#the rails and sleepers along the track, from the curve
rails = []
nSamples = int(length/0.25)
samples = []
for k in range(nSamples + 1):
    s = length*k/nSamples
    c = curve.Evaluate(curve.FindSegment(s), s)
    samples.append((np.array(c['position'][0]), np.array(c['frame'])))
for side in [-0.35, 0.35]: #two rails, below the car, at the sides
    rails.append(graphics.Tube([p + side*A[:, 2] - 0.12*A[:, 1] for (p, A) in samples], [A[:, 0] for (p, A) in samples],
                               radius=0.05, color=graphics.color.grey, nTiles=8))
for (p, A) in samples[::2]: #sleepers across the rails
    rails.append(graphics.Move(graphics.Brick(size=[0.12, 0.08, 0.9], color=graphics.color.brown), p - 0.2*A[:, 1], A))
for (p, A) in samples[::12]: #posts from the ground to the track, where the track is above its centre line
    if A[2, 1] > 0.5:
        bottom = p - 0.25*A[:, 1]
        rails.append(graphics.Cylinder(pAxis=[bottom[0], bottom[1], -0.2], vAxis=[0, 0, bottom[2] + 0.2], radius=0.08,
                                       color=graphics.color.steelblue, nTiles=8))
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[15, 7.5, -0.2], size=50, nTiles=10)] + rails)
mTrack = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=segments,
                                        visualization=VMarkerRigidCurve(show=False)))

#the car, its frame on the frame of the curve at s = 0: x along the track, y up, z sideways
start = curve.Evaluate(0, 0.)
v0, mCar = 3., 500.
sizeCar = [1.6, 0.6, 1.0]
tangent = np.array(start['position'][1])
car = mbs.CreateRigidBody(inertia=InertiaCuboid(density=mCar/np.prod(sizeCar), sideLengths=sizeCar),
                          referencePosition=start['position'][0], referenceRotationMatrix=start['frame'],
                          initialVelocity=v0*tangent/cMath.norm(tangent),
                          initialAngularVelocity=v0/cMath.norm(tangent)*np.array(start['curvature']), gravity=[0, 0, -g],
                          graphicsDataList=[graphics.Brick(centerPoint=[0, 0.45, 0], size=sizeCar, color=graphics.color.red),
                                            graphics.Brick(centerPoint=[-0.3, 0.9, 0], size=[0.5, 0.4, 0.8], color=graphics.color.lightgrey)])
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=car)), mTrack], nodeNumber=nData,
                                       constrainRotations=[1, 1, 1], visualization=VObjectJointCurve(show=False)))
sForce = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.Force))
sS = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.SlidingCoordinate))
mbs.Assemble()

inertia = InertiaCuboid(density=mCar/np.prod(sizeCar), sideLengths=sizeCar)
def Energy():
    v = mbs.GetObjectOutputBody(car, exu.OutputVariableType.Velocity)
    omega = mbs.GetObjectOutputBody(car, exu.OutputVariableType.AngularVelocityLocal)
    z = mbs.GetObjectOutputBody(car, exu.OutputVariableType.Position)[2]
    return 0.5*mCar*(v @ v) + 0.5*omega @ (inertia.InertiaCOM() @ omega) + mCar*g*z
energy0 = Energy()

tEnd = 20
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/2e-3)
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.9
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.file.writePeriod = 0.02
simulationSettings.solution.sensors.writePeriod = 0.02

SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixZ(0.4) @ RotationMatrixX(0.5*np.pi - 0.45) #z up, seen from above
SC.visualizationSettings.openGL.lineWidth = 2
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()

s = mbs.GetObjectOutput(joint, exu.OutputVariableType.SlidingCoordinate)
forces = mbs.GetSensorStoredData(sForce)[:, 1:4]
loadFactor = max(cMath.norm(f) for f in forces)/(mCar*g)
exu.Print('track length', length, ', laps', s/length, ', energy', Energy(), 'of', energy0, ', largest load factor', loadFactor)
mbs.SolutionViewer()
