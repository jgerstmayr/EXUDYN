#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The contact models of ObjectContactCurveCircles (#3634): a circle of radius R and mass m under gravity on
#           curves of straight and polynomial segments, against analytic results.
#           - integral model on a straight line: at rest, m g = k (a R - h^2 ln((R+a)/h)), h the height of the center,
#             a = sqrt(R^2 - h^2), the integral of the penetration over the part of the line inside the circle;
#           - point model on a straight line: h = R - m g / k; the force and torque on the curve body (outputs Force
#             and Torque, the circle at x = 0.5);
#           - the same circle across the joint of two segments, and across the joint at the start and end of a
#             closed curve: the same height as on one segment;
#           - two contact regions, the point model in a V-groove of flanks at 30 degrees: h = (R - delta)/cos(30),
#             2 k delta cos(30) = m g;
#           - a circle rolling with friction on a line from v0 without rotation rolls at v = 2/3 v0 (a disc);
#           - a circle sliding without friction and damping in a parabolic bowl of quintic segments, from x = 0.4:
#             it reaches x = -0.4 on the other side (energy conserved by the trapezoidal rule).
#           Run alone, it shows the bowl in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.cMath import sqrt, log, cos, sin, pi
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('contactCurveCirclesModelsTest: FAILED:', text)

g, R, m = 10., 0.1, 1.

def Model(segments, contactModel=1, k=1e6, damping=None, polynomials=None, position=[0, R], v0=0., mu=0.,
          endTime=1., numberOfSteps=1000, trapezoidal=False, show=False):
    """a disc of radius R on the curve of segments, settled under gravity; returns mbs, node, contact, sensor"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
        graphics.CheckerBoard(point=[0, 0.5, -0.15], size=2, nTiles=8)])))
    mCurve = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[position[0], position[1], 0], initialVelocities=[v0, 0, 0]))
    oDisc = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=m, inertia=0.5*m*R**2,
                                            visualization=VObjectRigidBody2D(graphicsData=[
                                                graphics.Cylinder(pAxis=[0, 0, -0.02], vAxis=[0, 0, 0.04], radius=R,
                                                                  color=graphics.color.orange, nTiles=32, addEdges=True)])))
    mDisc = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oDisc))
    mbs.AddLoad(LoadForceVector(markerNumber=mDisc, loadVector=[0, -m*g, 0]))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[-1]*4)) #2 regions of 2 values
    if damping is None:
        damping = 2*sqrt(k*m) #settles within 1 s
    oContact = mbs.AddObject(ObjectContactCurveCircles(markerNumbers=[mCurve, mDisc], nodeNumber=nData, circlesRadii=[R],
                                                       segmentsData=exu.MatrixContainer(np.array(segments)),
                                                       polynomialData=exu.MatrixContainer(np.array(polynomials if polynomials is not None else [[]])),
                                                       contactStiffness=k, contactDamping=damping, contactModel=contactModel,
                                                       dynamicFriction=mu, frictionProportionalZone=1e-3))
    sensor = mbs.AddSensor(SensorBody(bodyNumber=oDisc, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.verboseMode = 0
    if trapezoidal:
        simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = show #for the SolutionViewer
    simulationSettings.solution.sensors.writePeriod = endTime/numberOfSteps
    mbs.SolveDynamic(simulationSettings)
    if show:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    return mbs, node, oContact, sensor

def Height(mbs, node):
    return mbs.GetNodeOutput(node, exu.OutputVariableType.Position)[1]

u = 0
line = [[1,0, -1,0]] #the contact side is y > 0

#integral model on a line
k = 1e6
mbs, node, oContact, sensor = Model(line)
h = Height(mbs, node)
def ForceIntegral(h):
    a = sqrt(R*R - h*h)
    return k*(a*R - h*h*log((R + a)/h))
(lo, hi) = (0.5*R, R)
for i in range(80):
    (lo, hi) = (0.5*(lo + hi), hi) if ForceIntegral(0.5*(lo + hi)) > m*g else (lo, 0.5*(lo + hi))
exu.Print('integral model: penetration', R - h, ', analytic', R - lo)
Check(abs((R - h) - (R - lo)) < 2e-3*(R - lo), 'integral model: the penetration of the analytic integral')
Check(np.abs(mbs.GetObjectOutput(oContact, exu.OutputVariableType.ForceLocal) - [0, m*g]).max() < 1e-6, 'integral model: the force on the circle')
u += h

#point model on a line, at x = 0.5: the force and torque on the curve body
k = 1e5
mbs, node, oContact, sensor = Model(line, contactModel=2, k=k, position=[0.5, R])
h = Height(mbs, node)
force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
torque = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Torque)
exu.Print('point model: height', h, ', expected', R - m*g/k, '; force on the curve', force, ', torque', torque)
Check(abs(h - (R - m*g/k)) < 1e-9, 'point model: h = R - m g / k')
Check(np.abs(force - [0, -m*g, 0]).max() < 1e-6 and np.abs(torque - [0, 0, -0.5*m*g]).max() < 1e-6, 'the force and torque on the curve body')
Check(abs(np.atleast_1d(mbs.GetObjectOutput(oContact, exu.OutputVariableType.DisplacementLocal))[0] + m*g/k) < 1e-9, 'the gap output')
u += h

#across the joint of two segments and across the joint of a closed curve: the height of one segment
k = 1e6
hLine = Model(line)[0:2]
hLine = Height(*hLine)
mbs, node = Model([[1,0, 0,0], [0,0, -1,0]])[0:2]
hJoint = Height(mbs, node)
box = [[0,0, -1,0], [-1,0, -1,1], [-1,1, 1,1], [1,1, 1,0], [1,0, 0,0]] #closed, clockwise: the contact side is inside
mbs, node, oContact, sensor = Model(box)
hClosed = Height(mbs, node)
regions = mbs.GetNodeOutput(mbs.GetObject(oContact)['nodeNumber'], exu.OutputVariableType.Coordinates)
exu.Print('heights: one segment', hLine, ', joint', hJoint, ', closed curve', hClosed, '; regions', regions)
Check(abs(hJoint - hLine) < 1e-9 and abs(hClosed - hLine) < 1e-9, 'the joints of segments do not change the contact')
Check(regions[0] > 4 and regions[1] > 5 and regions[2] == -1, 'one region across the joint of the closed curve')
u += hJoint + hClosed

#two regions: a V-groove of flanks at 30 degrees, point model
k = 1e5
angle = 30*pi/180
L = 0.5
groove = [[L*cos(angle), L*sin(angle), 0,0], [0,0, -L*cos(angle), L*sin(angle)]]
mbs, node, oContact, sensor = Model(groove, contactModel=2, k=k, position=[0, R/cos(angle)])
h = Height(mbs, node)
delta = m*g/(2*k*cos(angle))
regions = mbs.GetNodeOutput(mbs.GetObject(oContact)['nodeNumber'], exu.OutputVariableType.Coordinates)
exu.Print('V-groove: height', h, ', expected', (R - delta)/cos(angle), '; regions', regions)
Check(abs(h - (R - delta)/cos(angle)) < 1e-9, 'V-groove: the height of two contacts')
Check(regions[0] >= 0 and regions[2] >= 0, 'V-groove: two contact regions')
u += h

#rolling with friction: a disc from v0 without rotation rolls at 2/3 v0
k = 1e6
mbs, node, oContact, sensor = Model([[3,0, -1,0]], damping=0.02*sqrt(k*m), v0=1., mu=0.3, endTime=0.5, numberOfSteps=2000)
v = mbs.GetNodeOutput(node, exu.OutputVariableType.Velocity)[0]
omega = mbs.GetNodeOutput(node, exu.OutputVariableType.AngularVelocity)[2]
exu.Print('rolling: v', v, ', -omega R', -omega*R, ', expected', 2/3)
Check(abs(v + omega*R) < 2e-3 and abs(v - 2/3) < 5e-3, 'rolling at 2/3 v0 by the friction torque')
u += v

#a parabolic bowl y = x^2 of quintic segments, from x = 0.4 without friction and damping
nSegments = 10
xs = np.linspace(0.6, -0.6, nSegments + 1) #from right to left: the contact side is above
segments = []
polynomials = []
for j in range(nSegments):
    (x0, x1) = (xs[j], xs[j+1])
    p0 = np.array([x0, x0**2])
    p1 = np.array([x1, x1**2])
    t = (p1 - p0)/cMath.norm(p1 - p0)
    n = np.array([t[1], -t[0]])
    coefficients = []
    for x in [x0, x1]:
        T = np.array([-1, -2*x])/sqrt(1 + 4*x*x) #the tangent in the direction of p0 -> p1
        coefficients += [(T @ n)/(T @ t)]
    for (x, alpha) in zip([x0, x1], coefficients[:]):
        kappa = 2/cMath.pow(1 + 4*x*x, 1.5) #curving towards the contact side
        coefficients += [kappa*cMath.pow(1 + alpha**2, 1.5)]
    segments += [list(p0) + list(p1)]
    polynomials += [coefficients]
x0 = 0.4
y0 = x0**2 + R*sqrt(1 + 4*x0**2) #the center at distance R from the curve, approximately
mbs, node, oContact, sensor = Model(segments, k=1e7, damping=0, polynomials=polynomials, position=[x0, y0],
                                    endTime=1.2, numberOfSteps=2400, trapezoidal=True, show=not testIsActive)
xMin = np.min(mbs.GetSensorStoredData(sensor)[:, 1])
exu.Print('bowl: smallest x', xMin, ', expected', -x0)
Check(abs(xMin + x0) < 3e-3, 'bowl: the energy is conserved')
u += xMin

u += errors
exu.Print('contactCurveCirclesModelsTest: failed checks:', errors)
exu.Print('solution of contactCurveCirclesModelsTest=', u)
exu.sys['testResult'] = u
