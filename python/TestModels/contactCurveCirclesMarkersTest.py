#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCurveCircles with circle markers that are not at the reference point of their body, and with
#           circle markers on bodies of different kinds (#3625). The curve is a straight line of two segments of
#           length 2 on the ground, the contact side y > 0.
#           - A bar of mass 2 and length 2 carries two circles of radius 0.1 at its ends (MarkerBodyRigid with a local
#             position); it settles under gravity with damping and stays level, each circle pressed in by
#             m g / (2 k l) for the penalty force k gap l of the default contact model; the force of each circle acts
#             through the Jacobian of its own marker, so the bar has no torque.
#           - A planar rigid body (3 coordinates) and a rigid body in 3D (7 coordinates, Euler parameters) rest each on
#             one segment, with the gap m g / (k l) of each.
#           Run alone, it shows the bar in the SolutionViewer.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
testIsActive = exu.sys.get('testIsActive', False)

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('contactCurveCirclesMarkersTest: FAILED:', text)

g, k, d, radius, lSegment = 10., 1e5, 400., 0.1, 2.
segments = np.array([[0,0, -2,0], [2,0, 0,0]]) #two segments of length 2 along x; the contact side is y > 0

def Model(case):
    """'bar': a bar with two circles at its ends; 'bodies': a planar and a 3D rigid body with one circle each"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
        graphics.CheckerBoard(point=[0, 0, -0.15], size=5, size2=2, nTiles=20, nTiles2=8)]))) #the x-y plane behind the model
    mCurve = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    circleMarkers = []
    bodies = []
    if case == 'bar':
        mass = 2.
        gap = mass*g/(2*k*lSegment)
        node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, radius - gap, 0]))
        oBar = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=mass, inertia=mass*2**2/12,
                                               visualization=VObjectRigidBody2D(graphicsData=[
                                                   graphics.Brick(size=[2, 0.04, 0.04], color=graphics.color.steelblue),
                                                   graphics.Cylinder(pAxis=[-1, 0, -0.03], vAxis=[0, 0, 0.06], radius=radius, color=graphics.color.orange, nTiles=24),
                                                   graphics.Cylinder(pAxis=[1, 0, -0.03], vAxis=[0, 0, 0.06], radius=radius, color=graphics.color.orange, nTiles=24)])))
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBar)), loadVector=[0, -mass*g, 0]))
        circleMarkers = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBar, localPosition=[x, 0, 0])) for x in [-1, 1]]
        bodies = [(node, gap)]
    else:
        mass = 1.
        gap = mass*g/(k*lSegment)
        node2D = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[-1, radius - gap, 0]))
        oBody2D = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node2D, mass=mass, inertia=0.01,
                                                  visualization=VObjectRigidBody2D(graphicsData=[
                                                      graphics.Cylinder(pAxis=[0, 0, -0.03], vAxis=[0, 0, 0.06], radius=radius, color=graphics.color.orange, nTiles=24)])))
        oBody3D = mbs.CreateRigidBody(referencePosition=[1, radius - gap, 0], inertia=InertiaSphere(mass, radius),
                                      graphicsDataList=[graphics.Sphere(radius=radius, color=graphics.color.red, nTiles=16)])
        node3D = mbs.GetObject(oBody3D)['nodeNumber']
        for body in [oBody2D, oBody3D]:
            marker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))
            mbs.AddLoad(LoadForceVector(markerNumber=marker, loadVector=[0, -mass*g, 0]))
            circleMarkers += [marker]
        bodies = [(node2D, gap), (node3D, gap)]
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3*len(segments), initialCoordinates=[-1,0,0]*len(segments)))
    mbs.AddObject(ObjectContactCurveCircles(markerNumbers=[mCurve] + circleMarkers, nodeNumber=nData,
                                            circlesRadii=[radius]*len(circleMarkers),
                                            segmentsData=exu.MatrixContainer(segments),
                                            contactStiffness=k, contactDamping=d))
    if case == 'bar': #a disturbance: one end pressed down at the start, the bar levels again
        mbs.AddLoad(LoadForceVector(markerNumber=circleMarkers[0], loadVector=[0, 0, 0],
                                    loadVectorUserFunction=lambda mbs, t, loadVector: [0, -20*(t < 0.05), 0]))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = 1000
    simulationSettings.timeIntegration.endTime = 1
    simulationSettings.timeIntegration.verboseMode = 0
    #at rest the residual of the numerical Jacobian stays near 1e-9, above the default absolute tolerance of 1e-10
    simulationSettings.timeIntegration.newton.absoluteTolerance = 1e-8
    simulationSettings.solution.file.write = not testIsActive
    mbs.SolveDynamic(simulationSettings)
    if not testIsActive and case == 'bar':
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        mbs.SolutionViewer()
    return mbs, bodies

u = 0
mbs, bodies = Model('bar')
(node, gap) = bodies[0]
y = mbs.GetNodeOutput(node, exu.OutputVariableType.Position)[1]
angle = mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates)[2] #the rotation of the bar
exu.Print('bar: y', y, ', expected', radius - gap, '; angle', angle)
Check(abs(angle) < 1e-6, 'the bar stays level')
Check(abs(y - (radius - gap)) < 1e-6, 'the gap of each circle is m g / (2 k l)')
u += y + angle

mbs, bodies = Model('bodies')
for (node, gap) in bodies:
    y = mbs.GetNodeOutput(node, exu.OutputVariableType.Position)[1]
    exu.Print('bodies: y', y, ', expected', radius - gap)
    Check(abs(y - (radius - gap)) < 1e-6, 'the gap of a circle on a body of its own kind')
    u += y

u += errors
exu.Print('contactCurveCirclesMarkersTest: failed checks:', errors)
exu.Print('solution of contactCurveCirclesMarkersTest=', u)
exu.sys['testResult'] = u
