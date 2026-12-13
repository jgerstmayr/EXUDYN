#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The curve markers in one model, and what to watch for with them:
#           (a) two beads sliding through a valley on rigid wires (MarkerRigidCurve, ObjectJointCurve), through the
#               same points: one wire of cubic Hermite segments with the tangents of the neighbouring points, C1,
#               the other the cubic spline exudyn.curves.SplineCurve, C2. Where the curvature of the C1 wire jumps,
#               the force on its bead jumps and the solver rings after it (the plot of the force over x); the C2
#               wire gives a smooth force;
#           (b) a sleeve sliding on a flexible zip line of ANCF cable elements (MarkerBeamCurve, ObjectJointCurve),
#               its rotations locked to the frame of the curve, so that it tilts with the sagging cable;
#           (c) a marble rolling with friction on two rails through a valley (ObjectContactSphereCurve); the
#               closest points are followed from the curve parameters of the start, which must be near them;
#           (d) a slider on the top of a cantilever of 3-node ANCF beam elements, twisted by a torque at its tip
#               (MarkerBeamCurve with sectionOffset, ObjectJointCurve with locked rotations): the curve runs on the
#               surface of the beam, and the frame of the curve, so the slider, turns with the cross sections.
#           Printed after the run: the jumps of the curvature of the wires (Curve.JointJump), the largest change of
#           the force on the beads in a step, the constraint errors - largest in the steps in which a joint switches
#           its segment, as that step is solved on the old segment continued; repeatSwitchingSteps = True solves
#           these steps again on the new segment - and exudyn.diagnostics, where a closest point that did not
#           converge or a joint that passed more than one segment in a step would be recorded.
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

#True: a step in which a joint switches its segment is solved again on the new segment
repeatSwitchingSteps = False

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81
gravity = [0, 0, -g]
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 1, -0.2], size=6, nTiles=12)])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))

def Valley(y0, xEnd=2, n=9):
    """the points of a valley z = x^2/4 in the x-z plane, at y = y0"""
    return [np.array([x, y0, 0.25*x**2]) for x in np.linspace(-xEnd, xEnd, n)]

def Unit(v):
    return np.array(v)/cMath.norm(v)

def DataNode(s0, size=2):
    """the data node of a joint (size 2) or a contact (size 5): the active segment, -1 for the one that contains s0,
    and the curve parameter s0, at which the joint starts or the contact starts to search the closest point"""
    return mbs.AddNode(NodeGenericData(numberOfDataCoordinates=size, initialCoordinates=[-1, s0] + [0]*(size - 2)))

def Wire(segments, radius, n=200):
    """a tube along a curve, for drawing"""
    curve = Curve(segments)
    states = [curve.Evaluate(curve.FindSegment(s), s) for s in np.linspace(0, curve.Length(), n)]
    return graphics.Tube([c['position'][0] for c in states], [c['position'][1] for c in states], radius=radius,
                         color=graphics.color.grey, nTiles=12)

#(a) two wires through the same points: C1, cubic Hermite segments with the tangents of the neighbouring points
#    (the curvature jumps at the points), and C2, the cubic spline through the points; a bead of 0.1 kg on each
beads = []
for (name, y0, color) in [('C1', -0.5, graphics.color.red), ('C2', -0.2, graphics.color.blue)]:
    points = Valley(y0)
    if name == 'C1':
        tangents = [Unit(points[min(i + 1, len(points) - 1)] - points[max(i - 1, 0)]) for i in range(len(points))]
        segments = curves.CurveMatrix([curves.HermiteSegment(points[i], points[i + 1], tangents[i], tangents[i + 1],
                                                             director0=[0, 1, 0]) for i in range(len(points) - 1)])
    else:
        segments = curves.SplineCurve(points, degree=3, directors=[[0, 1, 0]]*len(points))
    curvatureJump = max(Curve(segments).JointJump(i, 2) for i in range(len(points) - 2)) #the largest jump of r'' at a joint
    mbs.CreateGround(graphicsDataList=[Wire(segments, 0.008)])
    mWire = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=segments, visualization=VMarkerRigidCurve(show=False)))
    bead = mbs.CreateMassPoint(referencePosition=points[0], mass=0.1, gravity=gravity,
                               graphicsDataList=[graphics.Sphere(radius=0.04, color=color, nTiles=12)])
    joint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=bead)), mWire],
                                           nodeNumber=DataNode(0.), visualization=VObjectJointCurve(show=False)))
    sensors = [mbs.AddSensor(SensorObject(objectNumber=joint, storeInternal=True, outputVariableType=variable))
               for variable in [exu.OutputVariableType.Force, exu.OutputVariableType.Position]]
    sensors.append(mbs.AddSensor(SensorBody(bodyNumber=bead, storeInternal=True, outputVariableType=exu.OutputVariableType.Position)))
    beads.append((name, sensors, curvatureJump))

#(b) a sleeve of 1 kg on a zip line: a cable of 12 elements, clamped at both ends on two posts 3 m apart, which sags
#    under the sleeve; its curve is the C2 B-spline over the nodes, with the frame of the tangent and the director y
p0, p1, nElements = np.array([-1.5, 2, 1.8]), np.array([1.5, 2, 1.9]), 12
mbs.CreateGround(graphicsDataList=[graphics.Cylinder(pAxis=[p[0], p[1], -0.2], vAxis=[0, 0, p[2] + 0.2], radius=0.04,
                                                     color=graphics.color.steelblue, nTiles=12) for p in [p0, p1]])
lengthCable = cMath.norm(p1 - p0)
t0 = Unit(p1 - p0)
hE = lengthCable/nElements
nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=list(p0 + i*hE*t0) + list(t0))) for i in range(nElements + 1)]
cable = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i + 1]], length=hE, massPerLength=0.2, bendingStiffness=2,
                                       axialStiffness=1e4, bendingDamping=0.02, visualization=VObjectANCFCable(radius=0.01)))
         for i in range(nElements)]
for node in [nodes[0], nodes[-1]]: #clamped: the positions and the slopes
    for c in range(6):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=c))],
                                           visualization=VCoordinateConstraint(show=False)))
for element in cable: #the weight of the cable
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=element)), loadVector=gravity))
mZipLine = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=cable, director=[0, 1, 0], visualization=VMarkerBeamCurve(show=False)))
s0Sleeve = 0.3
frame = np.array([t0, [0, 1, 0], np.cross(t0, [0, 1, 0])]).T #tangent, normal (the director) and binormal of the curve
sleeve = mbs.CreateRigidBody(inertia=InertiaCylinder(density=2000, length=0.12, outerRadius=0.04, innerRadius=0.015, axis=0),
                             referencePosition=p0 + s0Sleeve*t0, referenceRotationMatrix=frame, gravity=gravity,
                             graphicsDataList=[graphics.Cylinder(pAxis=[-0.06, 0, 0], vAxis=[0.12, 0, 0], radius=0.04,
                                                                 color=graphics.color.orange, nTiles=16)])
jointSleeve = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=sleeve)), mZipLine],
                                             nodeNumber=DataNode(s0Sleeve), constrainRotations=[1, 1, 1],
                                             visualization=VObjectJointCurve(show=False)))
sSleeveSensors = [mbs.AddSensor(SensorObject(objectNumber=jointSleeve, storeInternal=True, outputVariableType=exu.OutputVariableType.Position)),
                  mbs.AddSensor(SensorBody(bodyNumber=sleeve, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))]

#(c) a marble of 0.5 kg and radius 0.1 rolling with friction on two rails of radius 0.02, 0.12 apart, through a valley
rS, rT, b, y0 = 0.1, 0.02, 0.06, 0.8
rails = [curves.SplineCurve(Valley(y0 + side*b, xEnd=2.5, n=11), degree=3, directors=[[0, 1, 0]]*11) for side in [-1, 1]]
mbs.CreateGround(graphicsDataList=[Wire(rail, rT) for rail in rails])
#the start: the contact points on the two rails at x = -1.5, the center above them at the distance of the radii
xStart = -1.5
railPoints = []
for rail in rails:
    curve = Curve(rail)
    sValues = np.linspace(0, curve.Length(), 2000)
    states = [curve.Evaluate(curve.FindSegment(s), s) for s in sValues]
    k = int(np.argmin([abs(c['position'][0][0] - xStart) for c in states]))
    railPoints.append((sValues[k], np.array(states[k]['position'][0]), np.array(states[k]['position'][1])))
normal = Unit(np.cross(railPoints[0][2], railPoints[1][1] - railPoints[0][1])) #normal of the tangent and of the line across the rails
center = 0.5*(railPoints[0][1] + railPoints[1][1]) + cMath.sqrt((rS + rT)**2 - b**2)*normal
marble = mbs.CreateRigidBody(inertia=InertiaSphere(mass=0.5, radius=rS), referencePosition=center, gravity=gravity,
                             graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.green, nTiles=16),
                                               graphics.Brick(size=[0.02, 2*rS + 0.01, 0.02], color=graphics.color.grey)])
mMarble = mbs.AddMarker(MarkerBodyRigid(bodyNumber=marble))
#the closest point is followed from step to step by a local Newton iteration, from s0 on: s0 must be near the
#closest point, here that of the contact point of the start
contacts = []
for (rail, (s0, _, _)) in zip(rails, railPoints):
    mRail = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=rail, visualization=VMarkerRigidCurve(show=False)))
    contacts.append(mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mMarble, mRail], nodeNumber=DataNode(s0, size=5),
                                                           sphereRadius=rS, curveRadius=rT, contactStiffness=1e6, contactDamping=1e3,
                                                           dynamicFriction=0.3, frictionProportionalZone=1e-3)))
sMarble = mbs.AddSensor(SensorBody(bodyNumber=marble, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))

#(d) a cantilever of 6 ANCF beam elements with 3 nodes, 0.06 x 0.06, sloping down along x, clamped at the post; a
#    torque about its axis, raised in 1 s, twists it by about 0.4 rad at the tip; a slider of 0.48 kg sits on its
#    top face, on the curve at sectionOffset [0, 0.05] (z of the cross section), its rotations locked to the curve
pB0, pB1, nBeam = np.array([-1.5, -1.7, 0.5]), np.array([1.5, -1.7, 0.35]), 6
mbs.CreateGround(graphicsDataList=[graphics.Cylinder(pAxis=[pB0[0], pB0[1], -0.2], vAxis=[0, 0, pB0[2] + 0.2], radius=0.05,
                                                     color=graphics.color.steelblue, nTiles=12)])
tB = Unit(pB1 - pB0)
yB = np.array([0, 1., 0])
zB = np.cross(tB, yB)
lengthBeam = cMath.norm(pB1 - pB0)
section = exu.BeamSection()
section.stiffnessMatrix = np.diag([1e6, 4e5, 4e5, 30, 4000, 4000]) #EA, GA_y, GA_z, GJ, EI_y, EI_z
section.dampingMatrix = 0.01*section.stiffnessMatrix
section.massPerLength = 3.
section.inertia = np.diag([2, 1, 1])*3.*0.06**2/12 #rho A b^2/12 for the second moments of the square
sectionGeometry = exu.BeamSectionGeometry()
squarePoints = exu.Vector2DList()
for p in [[-0.03, -0.03], [0.03, -0.03], [0.03, 0.03], [-0.03, 0.03]]:
    squarePoints.Append(p)
sectionGeometry.polygonalPoints = squarePoints
beamNodes = [mbs.AddNode(NodePointSlope23(referenceCoordinates=list(pB0 + i*lengthBeam/(2*nBeam)*tB) + list(yB) + list(zB)))
             for i in range(2*nBeam + 1)]
beam = [mbs.AddObject(ObjectANCFBeam(nodeNumbers=beamNodes[2*k:2*k + 3], length=lengthBeam/nBeam, sectionData=section,
                                     visualization=VObjectANCFBeam(sectionGeometry=sectionGeometry, color=graphics.color.lightgrey)))
        for k in range(nBeam)]
for c in range(9): #clamped: the position and the cross section of the first node
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixed, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=beamNodes[0], coordinate=c))],
                                       visualization=VCoordinateConstraint(show=False)))
for element in beam:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=element)), loadVector=gravity))
mBeamTip = mbs.AddMarker(MarkerBodyRigid(bodyNumber=beam[-1], localHT=exu.HT(translation=[0.5*lengthBeam/nBeam, 0, 0])))
mbs.AddLoad(LoadTorqueVector(markerNumber=mBeamTip, bodyFixed=True, loadVectorUserFunction=lambda mbs, t, load: [4*min(t, 1.), 0, 0]))
mRail = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=beam, sectionOffset=[0, 0.05], visualization=VMarkerBeamCurve(show=False)))
s0Slider = 0.1
slider = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.12, 0.1, 0.04]),
                             referencePosition=pB0 + s0Slider*tB + 0.05*zB, referenceRotationMatrix=np.array([tB, yB, zB]).T,
                             gravity=gravity, graphicsDataList=[graphics.Brick(size=[0.12, 0.1, 0.04], color=graphics.color.orange)])
jointSlider = mbs.AddObject(ObjectJointCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=slider)), mRail],
                                             nodeNumber=DataNode(s0Slider), constrainRotations=[1, 1, 1],
                                             visualization=VObjectJointCurve(show=False)))
sSliderSensors = [mbs.AddSensor(SensorObject(objectNumber=jointSlider, storeInternal=True, outputVariableType=exu.OutputVariableType.Position)),
                  mbs.AddSensor(SensorBody(bodyNumber=slider, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))]

mbs.Assemble()

tEnd = 3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/1e-3)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = 0 #every step, for the errors of the switching steps
if repeatSwitchingSteps:
    #the error a joint returns after a switch is the distance between the old and the new segment at s; above the
    #tolerance, the step is solved again on the new segment
    simulationSettings.timeIntegration.discontinuous.iterationTolerance = 1e-10

SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixZ(0.25) @ RotationMatrixX(0.5*np.pi - 0.6)
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]

exu.diagnostics.Reset()
SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.Stop()

#what the run shows
def ConstraintErrors(sensorCurve, sensorBody):
    """the distance of the guided point from the curve in each step"""
    return np.linalg.norm(mbs.GetSensorStoredData(sensorCurve)[:, 1:4] - mbs.GetSensorStoredData(sensorBody)[:, 1:4], axis=1)

for (name, sensors, curvatureJump) in beads:
    forces = np.linalg.norm(mbs.GetSensorStoredData(sensors[0])[:, 1:4], axis=1)
    errors = ConstraintErrors(sensors[1], sensors[2])
    exu.Print('(a) bead on the', name, "wire: largest jump of r'' at a joint", curvatureJump,
              '; largest change of the force in a step', np.max(np.abs(np.diff(forces))),
              'N; constraint error largest', np.max(errors), ', median', np.median(errors))
errors = ConstraintErrors(*sSleeveSensors)
exu.Print('(b) sleeve on the zip line: at s =', mbs.GetObjectOutput(jointSleeve, exu.OutputVariableType.SlidingCoordinate),
          'm; constraint error largest', np.max(errors), ', median', np.median(errors))
exu.Print('(c) marble on the rails: x from', xStart, 'to', mbs.GetSensorStoredData(sMarble)[-1, 1])
errors = ConstraintErrors(*sSliderSensors)
#the rotations about the axis, relative to the frame of the start [tB, yB, zB]
twistTip = RotationMatrix2RotXYZ(np.array([tB, yB, zB]) @ mbs.GetObjectOutputBody(beam[-1], exu.OutputVariableType.RotationMatrix,
                                                                                  localPosition=[0.5*lengthBeam/nBeam, 0, 0]).reshape(3, 3))[0]
twistSlider = RotationMatrix2RotXYZ(np.array([tB, yB, zB]) @ mbs.GetObjectOutputBody(slider, exu.OutputVariableType.RotationMatrix,
                                                                                     localPosition=[0, 0, 0]).reshape(3, 3))[0]
exu.Print('(d) slider on the twisted beam: at s =', mbs.GetObjectOutput(jointSlider, exu.OutputVariableType.SlidingCoordinate),
          'm, turned about the axis by', twistSlider, 'rad, the tip of the beam by', twistTip, 'rad; constraint error largest', np.max(errors))
exu.Print('diagnostics:', exu.diagnostics.Summary(asText=True) if exu.diagnostics.HasEvents() else 'no events')

#the force on the beads over x: it jumps at the points of the C1 wire, where the curvature jumps, and rings after it
data = []
for (name, sensors, curvatureJump) in beads:
    force = mbs.GetSensorStoredData(sensors[0])
    data.append(np.column_stack([force[:, 0], mbs.GetSensorStoredData(sensors[2])[:, 1], np.linalg.norm(force[:, 1:4], axis=1)]))
mbs.PlotSensor(data, components=[1, 1], componentsX=[0, 0], labels=['bead on the C1 wire', 'bead on the C2 wire'],
               xLabel='x in m', yLabel='force of the joint in N')

mbs.SolutionViewer()
