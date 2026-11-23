#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The roller coaster of rollerCoaster.py on a flexible track: the track is a closed chain of geometrically
#           exact beam elements (ObjectBeamGeometricallyExact) along the same spline, clamped on posts every few
#           meters, and the car runs on MarkerBeamCurve over the chain, with the spline as its reference curve, so
#           that the car follows the exact track where the track is undeformed. The rails sag under the weight of the
#           car between the posts and swing after it has passed; ObjectJointCurve keeps the car on the deformed track
#           with its rotations locked to the frame of the curve, which turns with the twist of the beams. The
#           track sags under its weight first, by a static solution; a thin grey line shows the undeformed track,
#           and deformationScale draws the deflection of the track larger (the car is drawn where it is).
#           Printed: the sag under the weight, the largest deflection below the car and the largest load factor.
#
# Author:   Johannes Gerstmayr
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

#the track of rollerCoaster.py: points and the up directions of the car there; z is up
up = [0, 0, 1]
def Bank(towards, angle):
    """up, tilted by angle (degrees) towards the horizontal direction towards"""
    a = angle*np.pi/180
    d = np.array(towards, dtype=float)
    return list(cMath.cos(a)*np.array(up) + cMath.sin(a)*d/cMath.norm(d))
R = 3. #the radius of the loop
track = [([0, 0, 10], up), ([5, 0, 9.6], up), ([9, 0, 5], up), ([13, 0, 1.2], up), #the drop
         ([18, 0.1, 1], up), ([18 + R, 0.4, 1 + R], [-1, 0, 0]), ([18, 0.8, 1 + 2*R], [0, 0, -1]), #the loop
         ([18 - R, 1.2, 1 + R], [1, 0, 0]), ([18, 1.5, 1], up),
         ([24, 1.7, 1.2], up), ([30, 3, 1.8], Bank([0, 1, 0], 10)), #the first banked turn
         ([35, 9, 2.5], Bank([-1, 0, 0], 35)), ([30, 15, 3.2], Bank([0, -1, 0], 10)),
         ([20, 15.5, 4.5], up), ([10, 15, 7.5], up), ([2, 14, 9.6], up), #the climb back
         ([-4, 11, 10], Bank([1, -0.3, 0], 25)), ([-6, 5, 10], Bank([1, 0, 0], 35)), #the second turn
         ([-4, 1, 10], Bank([1, 1, 0], 15))]
segments = curves.SplineCurve([p for (p, d) in track], degree=5, closed=True, directors=[d for (p, d) in track])
curve = Curve(segments)
length = curve.Length()

#the track as beams: a closed chain of nElements geometrically exact elements, the nodes on the spline with the frame
#of the curve [tangent, up, side] as the frame of the cross section; a box girder 0.9 wide and 0.2 high below the car
nElements = 150
h = length/nElements
section = exu.BeamSection()
EA, GA, GJ, EI = 2e8, 8e7, 2e5, 2e5
section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
section.dampingMatrix = 5e-4*section.stiffnessMatrix #Kelvin-Voigt damping of the strain rates
rhoA = 40.
section.massPerLength = rhoA
section.inertia = rhoA*np.diag([0.08, 0.04, 0.04])
sectionGeometry = exu.BeamSectionGeometry()
box = exu.Vector2DList()
for p in [[-0.25, -0.45], [-0.05, -0.45], [-0.05, 0.45], [-0.25, 0.45]]: #(y, z) of the cross section, below the car
    box.Append(p)
sectionGeometry.polygonalPoints = box
nodes, frames, positions = [], [], []
for k in range(nElements):
    c = curve.Evaluate(curve.FindSegment(k*h), k*h)
    A = np.array(c['frame'])
    positions.append(np.array(c['position'][0]))
    frames.append(A)
    nodes.append(mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(c['position'][0]) + list(RotationMatrix2EulerParameters(A)))))
beams = [mbs.AddObject(ObjectBeamGeometricallyExact(nodeNumbers=[nodes[k], nodes[(k + 1) % nElements]], length=h, sectionData=section,
                                                    visualization=VObjectBeamGeometricallyExact(sectionGeometry=sectionGeometry)))
         for k in range(nElements)]
for beam in beams:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=beam)), loadVector=[0, 0, -g]))

#the posts: every postSpacing-th node clamped to the ground; drawn where the track is above its centre line
postSpacing = 8
posts = []
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[15, 7.5, -0.2], size=50, nTiles=10)])
for k in range(0, nElements, postSpacing):
    p, A = positions[k], frames[k]
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=HomogeneousTransformation(A, p))),
                                              mbs.AddMarker(MarkerNodeRigid(nodeNumber=nodes[k]))],
                               visualization=VGenericJoint(show=False)))
    if A[2, 1] > 0.5:
        bottom = p - 0.25*A[:, 1]
        posts.append(graphics.Cylinder(pAxis=[bottom[0], bottom[1], -0.2], vAxis=[0, 0, bottom[2] + 0.2], radius=0.08,
                                       color=graphics.color.steelblue, nTiles=8))
#the undeformed track as a thin line along the top of the girder, to show the deflection
reference = [curve.Evaluate(curve.FindSegment(s), s) for s in np.linspace(0, length, 600)]
posts.append(graphics.Tube([np.array(c['position'][0]) - 0.04*np.array(c['frame'])[:, 1] for c in reference],
                           [c['position'][1] for c in reference], radius=0.012, color=graphics.color.lightgrey, nTiles=6))
mbs.CreateGround(graphicsDataList=posts)

#the curve over the beams, with the spline as reference curve: exact where the track is undeformed
mTrack = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beams, closed=True, referenceSegments=segments, visualization=VMarkerBeamCurve(show=False)))

#the track sagging under its weight: the static solution becomes the initial state of the nodes
mbs.Assemble()
staticSettings = exu.SimulationSettings()
staticSettings.staticSolver.verboseMode = 0
staticSettings.solution.file.write = False #the file of the dynamic solution only
staticSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.SolveStatic(staticSettings)
for node in nodes:
    mbs.SetNodeParameter(node, 'initialCoordinates', mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates))
mbs.Assemble()
ds = 0.05 #the sagging track at a spacing of ds, for the deflection under the car
sagged = [mbs.GetMarkerCurveOutput(mTrack, s=i*ds)['position'][0] for i in range(int(length/ds) + 1)]
sagMax = max(cMath.norm(sagged[i] - np.array(curve.Evaluate(curve.FindSegment(i*ds), i*ds)['position'][0])) for i in range(0, len(sagged) - 1, 10))

#the car of rollerCoaster.py, its frame on the frame of the curve at s = 0, on the sagging track: x along the track,
#y up, z sideways
start = mbs.GetMarkerCurveOutput(mTrack, s=0.)
v0, mCar = 4., 500.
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
sPosition = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
mbs.Assemble()

tEnd = 20
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/2e-3)
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.9 #little numerical damping: the energy of the car is needed for the climb at the end
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.writePeriod = 0.02
simulationSettings.solution.sensors.writePeriod = 0.02

SC.visualizationSettings.openGL.light0.shadow = 0.3
deformationScale = 1 #e.g. 10: the deflection of the track drawn 10 times; the car stays at its true position
SC.visualizationSettings.bodies.deformationScaleFactor = deformationScale
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixZ(0.4) @ RotationMatrixX(0.5*np.pi - 0.45) #z up, seen from above
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.bodies.beams.axialTiling = 4
SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()

#the deflection of the track below the car: the distance of the curve point of the joint from the sagging track at its s
sData = mbs.GetSensorStoredData(sS)[:, 1]
pData = mbs.GetSensorStoredData(sPosition)[:, 1:4]
deflections = [cMath.norm(p - sagged[int(round((s % length)/ds))]) for (s, p) in zip(sData, pData)]
forces = mbs.GetSensorStoredData(sForce)[:, 1:4]
loadFactor = max(cMath.norm(f) for f in forces)/(mCar*g)
exu.Print('track length', length, ', laps', sData[-1]/length, ', sag of the track under its weight', sagMax,
          'm, largest deflection of the track below the car', max(deflections), 'm, largest load factor', loadFactor)
mbs.SolutionViewer()
