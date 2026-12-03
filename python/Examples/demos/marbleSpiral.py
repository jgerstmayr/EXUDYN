#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Five glass marbles roll down a banked spiral track of two helical rails (two turns), leave it on a short
#           exit and drop into a spherical bowl, where they roll, hit each other and gather at the bottom. The rails
#           are curves of exudyn.curves.CurveBuilder - the helix as a C2 quintic spline of a function, then a spline
#           through points - on MarkerRigidCurve, the marbles touch them with ObjectContactSphereCurve. The bowl is the
#           lower half of a sphere, surfaces.SpherePatch with the normal inward, on MarkerRigidSurface, touched by
#           ObjectContactSphereSurface; the contact is one-sided, so the marbles on the track, outside the sphere,
#           feel nothing of it. The marbles hit each other by mbs.CreateSphereSphereContact.
#           Printed after the run: the distance of the centers from the rails on the track, which is the sum of the
#           radii, and the distance from the center of the bowl at the end, which is its radius minus that of a marble.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
import exudyn.surfaces as surfaces
from exudyn.cUtilities import Curve
from exudyn import cMath
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

#the track: two rails at the radii Rc -+ b about the z-axis, descending by 'drop' per turn
Rc, b, rT = 0.5, 0.025, 0.006   #the radius of the center of the track, half the distance of the rails, the radius of a rail
rS = 0.035                      #the radius of a marble
h0, drop, turns = 1.0, 0.15, 2
bank = 0.012                    #the outer rail is higher by 2*bank: the track is banked against the centrifugal force
tEndHelix = 2*np.pi*turns
zEnd = h0 - drop*turns          #the height of the end of the helix, at (Rc, 0), heading +y
#the exit: points (y, dz, bank factor) from the end of the helix to above the bowl, the banking removed on the way
exitPoints = [(0.3, -0.015, 0.5), (0.7, -0.045, 0), (1.2, -0.09, 0)]

def HelixPoint(R, t):
    return [R*cMath.cos(t), R*cMath.sin(t), h0 - drop*t/(2*np.pi) + bank*np.sign(R - Rc)]

def Rail(R):
    """the segments of a rail: the helix as a C2 quintic spline, then a spline through the exit points"""
    p0 = np.array(HelixPoint(R, 0))
    t0 = np.array([0, R, -drop/(2*np.pi)])
    builder = curves.CurveBuilder(position=p0, tangent=t0/cMath.norm(t0), up=[0, 0, 1])
    builder.Function(lambda t: HelixPoint(R, t), 0, tEndHelix, tolerance=1e-6)
    builder.Points([[R, y, zEnd + dz + f*bank*np.sign(R - Rc)] for (y, dz, f) in exitPoints])
    return builder.Segments()

rails = [Rail(Rc - b), Rail(Rc + b)]
railCurves = [Curve(r) for r in rails]

def CurvePoints(curve, n):
    """n points along the curve"""
    return np.array([curve.Evaluate(curve.FindSegment(s), s)['position'][0] for s in np.linspace(0, curve.Length(), n)])

def Tube(curve, radius, color, n=400):
    states = [curve.Evaluate(curve.FindSegment(s), s) for s in np.linspace(0, curve.Length(), n)]
    return graphics.Tube([c['position'][0] for c in states], [c['position'][1] for c in states], radius=radius, color=color, nTiles=12)

def ClosestParameter(curve, point, n=4000):
    """the arc length of the point of the curve closest to point, by sampling: where the contact starts its search"""
    points = CurvePoints(curve, n)
    return np.linspace(0, curve.Length(), n)[int(np.argmin(np.linalg.norm(points - point, axis=1)))]

#the bowl: the lower half of a sphere, its normal inward; the exit of the rails ends above it. The poles of the patch lie
#horizontal, on the rim, as marbles that collide while crossing a pole at the bottom may still fall through the bowl
Rb = 0.4
cBowl = np.array([Rc, 1.3, zEnd - 0.14])

#the ground: the floor, the central column, the posts under the track, the bowl on its stand
posts = [graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[0, 0, h0 + 0.05], radius=0.04, color=graphics.color.grey, nTiles=24)]
for t in np.linspace(0, tEndHelix, 10):
    p = np.array(HelixPoint(Rc, t))
    posts += [graphics.Cylinder(pAxis=[p[0], p[1], 0], vAxis=[0, 0, p[2] - 0.02], radius=0.008, color=graphics.color.lightgrey, nTiles=12),
              graphics.Cylinder(pAxis=[0, 0, p[2] - 0.02], vAxis=[p[0], p[1], 0], radius=0.006, color=graphics.color.lightgrey, nTiles=12)]
for (y, dz, f) in exitPoints[:2]:
    posts += [graphics.Cylinder(pAxis=[Rc, y, 0], vAxis=[0, 0, zEnd + dz - 0.02], radius=0.008, color=graphics.color.lightgrey, nTiles=12),
              graphics.Cylinder(pAxis=[Rc - b - 0.01, y, zEnd + dz - 0.02], vAxis=[2*b + 0.02, 0, 0], radius=0.006,
                                color=graphics.color.lightgrey, nTiles=12)]
bowlGraphics = graphics.SolidOfRevolution(pAxis=cBowl, vAxis=[0, 0, 1], contour=[[Rb*cMath.sin(a), Rb*cMath.cos(a)] for a in np.linspace(-0.5*np.pi, 0, 16)],
                                          color=[0.2, 0.5, 0.8, 0.6], nTiles=48, smoothContour=True)
stand = graphics.Cylinder(pAxis=[cBowl[0], cBowl[1], 0], vAxis=[0, 0, cBowl[2] - Rb], radius=0.05, color=graphics.color.grey, nTiles=24)
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.2, -0.2, 0], size=2.6, nTiles=13)]
                           + [Tube(c, rT, graphics.color.steelblue) for c in railCurves] + posts + [bowlGraphics, stand])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
mRails = [mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=r, visualization=VMarkerRigidCurve(show=False))) for r in rails]
mBowl = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.SpherePatch(cBowl, Rb,
                      longitudeRange=[np.pi, 2*np.pi], latitudeRange=[-0.5*np.pi, 0.5*np.pi],
                      rotationMatrix=RotationMatrixX(0.5*np.pi), inward=True)]), visualization=VMarkerRigidSurface(show=False)))

#the marbles: resting on both rails at the angles t of the helix, the first one ahead
density = 2500 #glass
colors = [graphics.color.red, graphics.color.orange, graphics.color.yellow, graphics.color.green, graphics.color.dodgerblue]
law = dict(contactStiffness=1e5, contactDamping=50, dynamicFriction=0.3, frictionProportionalZone=1e-3)
marbles, sensors = [], []
for k in range(len(colors)):
    t = 0.3 + (len(colors) - 1 - k)*2.3*rS/Rc
    pIn, pOut = np.array(HelixPoint(Rc - b, t)), np.array(HelixPoint(Rc + b, t))
    tangent = np.array([-cMath.sin(t), cMath.cos(t), -drop/(2*np.pi*Rc)])
    normal = np.cross(pOut - pIn, tangent)
    normal = normal/cMath.norm(normal)*np.sign(normal[2])
    center = 0.5*(pIn + pOut) + cMath.sqrt((rS + rT)**2 - b**2)*normal
    marble = mbs.CreateRigidBody(inertia=InertiaSphere(mass=density*4/3*np.pi*rS**3, radius=rS), referencePosition=center, gravity=[0, 0, -g],
                                 graphicsDataList=[graphics.Sphere(radius=rS, color=colors[k], nTiles=20),
                                                   graphics.Sphere(point=[0, 0, 0.75*rS], radius=0.4*rS, color=graphics.color.white, nTiles=8)])
    mMarble = mbs.AddMarker(MarkerBodyRigid(bodyNumber=marble))
    for (mRail, curve, p) in zip(mRails, railCurves, [pIn, pOut]):
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, ClosestParameter(curve, p), 0, 0, 0]))
        mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mMarble, mRail], nodeNumber=nData, sphereRadius=rS, curveRadius=rT, **law))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, 1., 0, 0]))
    mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mMarble, mBowl], nodeNumber=nData, sphereRadius=rS, **law))
    for other in marbles:
        mbs.CreateSphereSphereContact(itemNumbers=[marble, other], spheresRadii=[rS, rS], contactStiffness=law['contactStiffness'],
                                      contactDamping=law['contactDamping'], dynamicFriction=0.1)
    marbles.append(marble)
    sensors.append(mbs.AddSensor(SensorBody(bodyNumber=marble, outputVariableType=exu.OutputVariableType.Position, storeInternal=True)))
mbs.Assemble()

tEnd, h = 10, 5e-4
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.02
simulationSettings.solution.sensors.writePeriod = 0.02

v = SC.visualizationSettings
v.nodes.show = False
v.connectors.show = False
v.loads.show = False
v.markers.show = False
v.openGL.light0.position = [2, -3, 6, 0]
v.openGL.light0.shadow = 0.3
v.openGL.light0.lightRadius = 0.1
v.openGL.lightModelAmbient = [0.5, 0.5, 0.5, 1]
v.openGL.advanced.initialModelRotation = RotationMatrixZ(-0.9) @ RotationMatrixX(0.5*np.pi - 0.35)

SC.renderer.Start()         #the render window shows the simulation while it runs
SC.renderer.DoIdleTasks()   #press SPACE to start
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()   #press Q to continue to the SolutionViewer
SC.renderer.Stop()

#the distance of the centers from the rails while on the track, where it is rS + rT, and from the center of the bowl at the end
railPoints = [CurvePoints(c, 4000) for c in railCurves]
exu.Print('on the track the distance of the center from a rail is rS + rT =', rS + rT, '; in the bowl the distance from its center Rb - rS =', Rb - rS)
for k, s in enumerate(sensors):
    data = mbs.GetSensorStoredData(s)
    onTrack = np.linalg.norm(data[:, 1:3] - cBowl[0:2], axis=1) > Rb
    distances = np.array([[np.min(np.linalg.norm(points - p, axis=1)) for points in railPoints] for p in data[onTrack, 1:4]])
    exu.Print('marble %d: the distance from the rails %.4f to %.4f; at the end %.4f from the center of the bowl, z = %.3f'
              % (k, distances.min(), distances.max(), cMath.norm(data[-1, 1:4] - cBowl), data[-1, 3]))

mbs.SolutionViewer()
