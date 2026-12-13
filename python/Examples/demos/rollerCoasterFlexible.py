#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The roller coaster of rollerCoaster.py on a flexible track: the track is a closed chain of geometrically
#           exact beam elements (ObjectBeamGeometricallyExact) along the same spline, clamped on posts every few
#           meters, with two tubular rails beside the girder. With carOnWheels the car rolls on two bogies, both turning
#           about its long axis with the twist of the track, the rear one held by a soft roll spring, so that the car
#           does not roll on their common axis: each has a running wheel on top of each rail, a rigid body
#           on a revolute joint in contact with the rail by ObjectContactCircleCurve with friction, and guide rollers
#           without friction below and outside the rails; the rails are MarkerBeamCurve on the chain at a point of
#           the cross section (sectionOffset), with the offset of the spline as reference curve;
#           else ObjectJointCurve keeps the car on the curve of the axis with its rotations locked to the frame
#           of the curve. The rails sag under the weight of the car between the posts and swing after it has passed.
#           The track sags under its weight first, by a static solution; a thin grey line shows the undeformed track,
#           and deformationScale draws the deflection of the track larger (the car is drawn where it is).
#           The car on wheels runs 8 s, the drop, the loop and the first turn, in about a minute; with the joint
#           20 s, more than a lap, in a minute.
#           Printed: the sag under the weight, the largest deflection below the car and the largest load factor.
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
#the rails: tubes of radius rRail at (yRail, +-zRail) of the cross section, on arms beside the girder
carOnWheels = True #False: the car on ObjectJointCurve along the axis
rRail, yRail, zRail = 0.05, -0.1, 0.55
sectionGeometry = exu.BeamSectionGeometry()
box = exu.Vector2DList()
def RailPoints(zCenter, psi0, psi1):
    #the points (y, z) of a rail tube from the angle psi0 to psi1 in the (z, y) plane
    return [[yRail + rRail*cMath.sin(psi), zCenter + rRail*cMath.cos(psi)] for psi in np.linspace(psi0, psi1, 12)]
armAngle = cMath.asin(0.6) #where the arms of half height 0.6 rRail meet the tubes
outline = ([[-0.25, -0.45], [-0.25, 0.45], [yRail - 0.6*rRail, 0.45]] + RailPoints(zRail, np.pi + armAngle, 3*np.pi - armAngle) +
           [[yRail + 0.6*rRail, 0.45], [-0.05, 0.45], [-0.05, -0.45], [yRail + 0.6*rRail, -0.45]] + RailPoints(-zRail, armAngle, 2*np.pi - armAngle) +
           [[yRail - 0.6*rRail, -0.45]]) #(y, z) of the cross section: the girder below the car and the arms with the rails
if not carOnWheels: outline = [[-0.25, -0.45], [-0.05, -0.45], [-0.05, 0.45], [-0.25, 0.45]]
for p in outline:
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
if carOnWheels: #the car on the chord of its axles at s = -0.6 and 0.6, so that all four running wheels touch the rails
    front, rear = mbs.GetMarkerCurveOutput(mTrack, s=0.6), mbs.GetMarkerCurveOutput(mTrack, s=length - 0.6)
    chord = np.array(front['position'][0]) - np.array(rear['position'][0])
    up = np.array(front['frame'])[:, 1] + np.array(rear['frame'])[:, 1]
    axleUp = {-0.6: np.array(rear['frame'])[:, 1], 0.6: np.array(front['frame'])[:, 1]} #the up directions of the track at the axles
    start['frame'] = np.array(curves.CurveState(curves.LineSegment([0, 0, 0], chord, normal=up), 0.)['frame'])
    start['position'][0] = 0.5*(np.array(front['position'][0]) + np.array(rear['position'][0]))
v0, mCar = 4., 500.
sizeCar = [1.6, 0.6, 1.0]
tangent = np.array(start['position'][1])
car = mbs.CreateRigidBody(inertia=InertiaCuboid(density=mCar/np.prod(sizeCar), sideLengths=sizeCar),
                          referencePosition=start['position'][0], referenceRotationMatrix=start['frame'],
                          initialVelocity=v0*tangent/cMath.norm(tangent),
                          initialAngularVelocity=v0/cMath.norm(tangent)*np.array(start['curvature']), gravity=[0, 0, -g],
                          graphicsDataList=[graphics.Brick(centerPoint=[0, 0.45, 0], size=sizeCar, color=graphics.color.red),
                                            graphics.Brick(centerPoint=[-0.3, 0.9, 0], size=[0.5, 0.4, 0.8], color=graphics.color.lightgrey)])
if not carOnWheels:
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
    joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=car)), mTrack], nodeNumber=nData,
                                           constrainRotations=[1, 1, 1], visualization=VObjectJointCurve(show=False)))
    sForce = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.Force))
    sS = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.SlidingCoordinate))
    sPosition = mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
else:
    #the rails: curves on the chain at the points of the rails in the cross section, with the offset curve of the
    #spline as reference curve, quintic in each element from the position, frame and their derivatives
    def RailSegments(offset):
        def State(s):
            e = curve.Evaluate(curve.FindSegment(s), s)
            r, F, F_s = np.array(e['position']), np.array(e['frame']), np.array(e['frame_s'])
            return r[0] + F @ offset, r[1] + F_s @ offset, F[:, 1]
        rows = []
        for k in range(nElements):
            s0, s1 = k*h, (k + 1)*h
            (p0, t0, d0), (p1, t1, d1) = State(s0), State(s1)
            a0 = (State(s0 + 1e-5)[1] - State(s0 - 1e-5)[1])/2e-5 #the second derivative by differences
            a1 = (State(s1 + 1e-5)[1] - State(s1 - 1e-5)[1])/2e-5
            rows.append(curves.HermiteSegment(p0, p1, t0, t1, h, a0, a1, d0, d1))
        return curves.CurveMatrix(rows)
    rails = [mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beams, closed=True, sectionOffset=[yRail, side*zRail],
                                           referenceSegments=RailSegments(np.array([0, yRail, side*zRail])),
                                           visualization=VMarkerBeamCurve(show=False))) for side in [1, -1]]
    #two bogies under the car, at the axles x = -0.6 and 0.6, each on a revolute joint about the x-axis of the car, so
    #that it follows the twist of the track; the car would roll freely on the common axis of the joints, so a soft roll
    #spring holds it to the rear bogie. On each bogie and rail a running wheel on top, rolling with friction on
    #a revolute joint, and two guide rollers without friction, fixed to the bogie: below the rail and outside it.
    #The positions in the frame of the car (x along the track, y up, z sideways): [x, y, z], the radius, the axis,
    #the clearance to the rail, rolling
    rWheel, rSmall, clearance, mWheel, mBogie = 0.1, 0.06, 0.003, 10., 30.
    rollStiffness, rollDamping = 2e4, 1e3 #of the car about the axis of the rear bogie, 1.8 Hz in roll
    A0 = np.array(start['frame'])
    omega0 = v0/cMath.norm(tangent)*np.array(start['curvature']) #global
    vCar = v0*tangent/cMath.norm(tangent)
    contactLaw = dict(contactStiffness=2e7, contactDamping=1e4, curveRadius=rRail)
    contacts = []
    for x in [-0.6, 0.6]:
        #the bogie turned about the x-axis of the car to the frame of the track at its axle
        up = axleUp[x]
        angle = cMath.atan2(np.cross(A0[:, 1], up) @ A0[:, 0], A0[:, 1] @ up)
        AB = A0 @ RotationMatrixX(angle)
        center = np.array(start['position'][0]) + A0 @ np.array([x, yRail, 0])
        bogie = mbs.CreateRigidBody(inertia=InertiaCuboid(density=mBogie/(0.3*0.1*1.2), sideLengths=[0.3, 0.1, 1.2]),
                                    referencePosition=center, referenceRotationMatrix=AB, initialVelocity=vCar + np.cross(omega0, center - np.array(start['position'][0])),
                                    initialAngularVelocity=omega0, gravity=[0, 0, -g],
                                    graphicsDataList=[graphics.Brick(centerPoint=[0, 0.02, 0], size=[0.3, 0.06, 1.0], color=graphics.color.grey)])
        mbs.CreateRevoluteJoint(itemNumbers=[car, bogie], position=center, axis=A0[:, 0], useGlobalFrame=True, show=False)
        if x < 0: #the roll spring, relaxed in the initial state
            mbs.CreateTorsionalSpringDamper(itemNumbers=[car, bogie], position=center, axis=A0[:, 0], useGlobalFrame=True,
                                            stiffness=rollStiffness, damping=rollDamping, show=False)
        for (k, side) in enumerate([1, -1]):
            for (local, radius, axis, gap, rolling) in [([0, rRail + rWheel, side*zRail], rWheel, 2, 0., True), #in the frame of the bogie
                                                        ([0, -rRail - rSmall - clearance, side*zRail], rSmall, 2, clearance, False),
                                                        ([0, 0, side*(zRail + rRail + rSmall + clearance)], rSmall, 1, clearance, False)]:
                position = center + AB @ np.array(local)
                axisGlobal = AB[:, axis]
                wheelGraphics = [graphics.Cylinder(pAxis=-0.02*np.eye(3)[axis], vAxis=0.04*np.eye(3)[axis], radius=radius,
                                                   color=graphics.color.darkgrey, nTiles=24, addEdges=True)]
                if rolling:
                    #rolling at the start: the lowest point of the wheel at rest relative to the rail
                    spin = -(np.cross(axisGlobal, -radius*AB[:, 1]) @ vCar)/(radius**2)
                    wheel = mbs.CreateRigidBody(inertia=InertiaCylinder(density=mWheel/(np.pi*radius**2*0.04), length=0.04, outerRadius=radius, axis=axis),
                                                referencePosition=position, referenceRotationMatrix=AB,
                                                initialVelocity=vCar + np.cross(omega0, position - np.array(start['position'][0])),
                                                initialAngularVelocity=omega0 + spin*axisGlobal, gravity=[0, 0, -g], graphicsDataList=wheelGraphics)
                    mbs.CreateRevoluteJoint(itemNumbers=[bogie, wheel], position=position, axis=axisGlobal, useGlobalFrame=True, show=False)
                    mWheelCenter = mbs.AddMarker(MarkerBodyRigid(bodyNumber=wheel))
                    friction = dict(dynamicFriction=0.2, frictionProportionalZone=0.1)
                else:
                    mbs.SetObjectParameter(bogie, 'VgraphicsData', mbs.GetObjectParameter(bogie, 'VgraphicsData') +
                                           [graphics.Move(item, np.array(local), np.eye(3)) for item in wheelGraphics])
                    mWheelCenter = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bogie, localHT=exu.HT(translation=local)))
                    friction = {}
                nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1 if gap == 0 else 1, x % length, 0, 0, 0]))
                contacts.append(mbs.AddObject(ObjectContactCircleCurve(markerNumbers=[mWheelCenter, rails[k]], nodeNumber=nData, circleRadius=radius,
                                                                       circleAxis=np.eye(3)[axis], **contactLaw, **friction,
                                                                       visualization=VObjectContactCircleCurve(show=False))))
    #the load factor from the forces of all contacts on the car, the position of the car along the track by the first wheel
    sForces = [mbs.AddSensor(SensorObject(objectNumber=c, storeInternal=True, outputVariableType=exu.OutputVariableType.Force)) for c in contacts]
    sS = mbs.AddSensor(SensorObject(objectNumber=contacts[6], storeInternal=True, outputVariableType=exu.OutputVariableType.SlidingCoordinate))
    sPosition = mbs.AddSensor(SensorObject(objectNumber=contacts[6], storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
mbs.Assemble()
if carOnWheels: #the sagging rail, for the deflection under the first running wheel
    sagged = [mbs.GetMarkerCurveOutput(rails[0], s=i*ds)['position'][0] for i in range(int(length/ds) + 1)]

tEnd = 8 if carOnWheels else 20 #the wheels through the drop and the loop; the joint for more than a lap
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/2e-3)
#little numerical damping with the joint: the energy of the car is needed for the climb at the end; on wheels more, as
#the wheels and rollers rattle in their clearance on the twisting track at the entry of the banked turn (about 5.2 s),
#which takes the step size down to microseconds with 0.9
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7 if carOnWheels else 0.9
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = False #the wheel contacts would reduce the step at each impact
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

#the deflection of the track below the car: the distance of the curve point of the joint from the sagging track at its
#s; with the wheels, the contact point of the first running wheel on the rail against the sagging rail, less its radius
sData = mbs.GetSensorStoredData(sS)[:, 1]
pData = mbs.GetSensorStoredData(sPosition)[:, 1:4]
if not carOnWheels:
    deflections = [cMath.norm(p - sagged[int(round((s % length)/ds))]) for (s, p) in zip(sData, pData)]
    forces = mbs.GetSensorStoredData(sForce)[:, 1:4]
    loadFactor = max(cMath.norm(f) for f in forces)/(mCar*g)
else:
    deflections = [abs(cMath.norm(p - sagged[int(round((s % length)/ds))]) - rRail) for (s, p) in zip(sData, pData)]
    forces = sum(mbs.GetSensorStoredData(sensor)[:, 1:4] for sensor in sForces) #on the wheels, from the rails
    loadFactor = max(cMath.norm(f) for f in forces)/((mCar + 2*mBogie + 4*mWheel)*g)
exu.Print('track length', length, ', laps', sData[-1]/length, ', sag of the track under its weight', sagMax,
          'm, largest deflection of the track below the car', max(deflections), 'm, largest load factor', loadFactor)
mbs.SolutionViewer()
