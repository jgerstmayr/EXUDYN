#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactSphereSurface on MarkerRigidSurface: spheres against surfaces of patches:
#           (a) a ball at rest on a plane: the height against the sphere radius and the penetration m g/k;
#           (b) a ball sliding without friction down an incline of three patches - a plane, a bilinear Bezier patch,
#               a plane -, across the patches: the travel against g sin(alpha) t^2/2, the active patch;
#           (c) the same ball rolling with friction: the travel against 5/7 g sin(alpha) t^2/2;
#           (d) a ball oscillating without friction in a horizontal bore, the inside of a cylinder: at a quarter of
#               the period of the pendulum of length R - r, from the series of the elliptic integral, at the bottom;
#           (e) a ball sliding off a sphere without friction: it leaves the sphere at cos(theta) = (2 + v0^2/(g R'))/3;
#           (f) a ball hitting a free plate in space: the velocities of the elastic impact, the reaction on the body
#               of the surface;
#           (g) a ball released beside the bottom pole of a bowl, a sphere patch with inward normal: it stays on the bowl;
#           (h) a ball falling beside the same bowl as a two-sided surface: untouched;
#           (i) a ball falling onto the bowl while it crosses the seam of the sphere patch 1.4 mm beside the pole: it
#               stays on the bowl.
#           The result is the number of passed checks plus the travel of (b) in m.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
g = 9.81
viewers = [] #the systems for the SolutionViewer

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = endTime/200
    return settings

def Contact(mbs, mSphere, mSurface, initialGap=0, **kwargs):
    """a contact of the sphere marker with the surface marker, its patch found over all patches; initialGap < 0 for a
    sphere that starts in contact; returns the contact and its data node"""
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, initialGap, 0, 0]))
    return (mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mSphere, mSurface], nodeNumber=nData, **kwargs)), nData)

def NewSystem(boardPoint, boardSize):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=boardPoint, size=boardSize)])
    viewers.append((SC, mbs))
    return (mbs, mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)))

#(a) a ball of 1 kg at rest on a square plane patch
mbs, mGround = NewSystem([0, 0, -0.01], 3)
rS, k, mBall = 0.1, 1e5, 1.
mPlane = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([-1, -1, 0], [2, 0, 0], [0, 2, 0])])))
ball = mbs.CreateMassPoint(referencePosition=[0.3, -0.2, rS + 0.05], mass=mBall, gravity=[0, 0, -g],
                           graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
(contactA, _) = Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)), mPlane, sphereRadius=rS, contactStiffness=k, contactDamping=200)
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 1000))
zA = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2]
exu.Print('(a) the ball at rest: z =', zA, ', expected', rS - mBall*g/k)
checks += [abs(zA - (rS - mBall*g/k)) < 1e-6, cMath.norm(mbs.GetObjectOutput(contactA, exu.OutputVariableType.Director1) - [0, 0, -1]) < 1e-12]

#(b), (c) a ball of radius 0.1 on an incline by alpha of three patches of length 1, the middle one a bilinear Bezier
#    patch; without and with friction
alpha = 0.2
direction = np.array([cMath.cos(alpha), 0, -cMath.sin(alpha)])
up = np.array([cMath.sin(alpha), 0, cMath.cos(alpha)])
width = np.array([0, 0.6, 0])
patches = []
for i in range(3):
    corner = i*direction - 0.5*width
    if i == 1:
        patches.append(surfaces.BezierPatch([[corner, corner + width], [corner + direction, corner + direction + width]]))
    else:
        patches.append(surfaces.PlanePatch(corner, direction, width))
def Incline(friction, tEnd):
    mbs, mGround = NewSystem([1.5, 0, -0.8], 4)
    mIncline = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix(patches)))
    ball = mbs.CreateRigidBody(inertia=InertiaSphere(mass=1, radius=rS), referencePosition=0.2*direction + rS*up, gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16),
                                                 graphics.Brick(size=[0.05, 2*rS, 0.05], color=graphics.color.grey)])
    (contact, nData) = Contact(mbs, mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball)), mIncline, sphereRadius=rS, contactStiffness=1e6,
                               contactDamping=1e3, dynamicFriction=0.8 if friction else 0, frictionProportionalZone=1e-4)
    mbs.Assemble()
    mbs.SolveDynamic(Settings(tEnd, 1000))
    travel = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position) @ direction - 0.2
    return (travel, mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0])

tEnd = 1.5
(travelB, patchB) = Incline(False, tEnd)
travelBexact = 0.5*g*cMath.sin(alpha)*tEnd**2
exu.Print('(b) frictionless on the incline: travel', travelB, ', exact', travelBexact, ', the active patch', patchB)
checks += [abs(travelB - travelBexact) < 1e-4*travelBexact, patchB == 2]

(travelC, patchC) = Incline(True, tEnd)
travelCexact = 5/7*travelBexact
exu.Print('(c) rolling on the incline: travel', travelC, ', exact', travelCexact, ', the active patch', patchC)
checks += [abs(travelC - travelCexact) < 2e-3*travelCexact, patchC == 1]

#(d) a ball of radius 0.1 in a horizontal bore of radius 0.5 along y, released at theta0 from the bottom, without
#    friction: at a quarter of the period of the pendulum of length R - r it passes the bottom
mbs, mGround = NewSystem([0, 0, -0.6], 2)
R, theta0 = 0.5, 0.1
L = R - rS
bore = surfaces.SurfaceMatrix([surfaces.CylinderPatch([0, 0, 0], R, [-0.3, 0.3], rotationMatrix=RotationMatrixX(-0.5*np.pi), inward=True)])
mBore = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=bore, visualization=VMarkerRigidSurface(color=[0.6, 0.6, 0.8, 0.3])))
ballD = mbs.CreateMassPoint(referencePosition=[L*cMath.sin(theta0), 0, -L*cMath.cos(theta0)], mass=1, gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballD)), mBore, sphereRadius=rS, contactStiffness=1e7)
mbs.Assemble()
period = 2*np.pi*cMath.sqrt(L/g)*(1 + theta0**2/16 + 11*theta0**4/3072)
mbs.SolveDynamic(Settings(0.25*period, 2000))
xD = mbs.GetObjectOutputBody(ballD, exu.OutputVariableType.Position)[0]
exu.Print('(d) in the bore at a quarter of the period: x =', xD, 'relative to the amplitude', xD/(L*theta0))
checks += [abs(xD) < 2e-3*L*theta0]

#(e) a ball of radius 0.1 sliding off a sphere of radius 0.5 without friction, from the top with v0; its poles on the
#    y-axis
mbs, mGround = NewSystem([0, 0, -0.5], 3)
R, v0 = 0.5, 0.3
Rc = R + rS
mSphere = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], R,
                                           rotationMatrix=RotationMatrixX(0.5*np.pi))])))
ballE = mbs.CreateMassPoint(referencePosition=[0, 0, Rc], initialVelocity=[v0, 0, 0], mass=1, gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
(contactE, _) = Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballE)), mSphere, initialGap=-1e-10, sphereRadius=rS,
                        contactStiffness=1e7, contactDamping=2e3)
sGap = mbs.AddSensor(SensorObject(objectNumber=contactE, outputVariableType=exu.OutputVariableType.Distance, storeInternal=True, writeToFile=False))
sPosition = mbs.AddSensor(SensorBody(bodyNumber=ballE, outputVariableType=exu.OutputVariableType.Position, storeInternal=True, writeToFile=False))
mbs.Assemble()
settings = Settings(0.8, 8000)
settings.solution.sensors.writePeriod = 1e-4 #every step
mbs.SolveDynamic(settings)
gaps = mbs.GetSensorStoredData(sGap)
positions = mbs.GetSensorStoredData(sPosition)
leave = np.argmax(gaps[:, 1] > 0) #the first time the contact force is zero: the ball leaves the sphere
cosLeave = positions[leave, 3]/cMath.norm(positions[leave, 1:4])
cosExact = (2 + v0**2/(g*Rc))/3
exu.Print('(e) off the sphere at cos(theta) =', cosLeave, ', exact', cosExact)
checks += [abs(cosLeave - cosExact) < 2e-3]

#(f) a ball of 1 kg with 1 m/s against a free plate of 3 kg in space, without damping: after the impact -0.5 m/s and
#    0.5 m/s; the plate gets the reaction through the surface marker on its body
mbs, mGround = NewSystem([0, 0, -0.5], 2)
plate = mbs.CreateRigidBody(inertia=InertiaCuboid(density=3/(0.4*0.4*0.02), sideLengths=[0.4, 0.4, 0.02]), referencePosition=[0, 0, 0],
                            graphicsDataList=[graphics.Brick(size=[0.4, 0.4, 0.02], color=graphics.color.grey)])
mPlate = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=plate)),
                                          patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([0.2, -0.2, -0.01], [-0.4, 0, 0], [0, 0.4, 0])])))
ballF = mbs.CreateMassPoint(referencePosition=[0, 0, -0.01 - rS - 0.02], initialVelocity=[0, 0, 1], mass=1,
                            graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballF)), mPlate, sphereRadius=rS, contactStiffness=1e5)
mbs.Assemble()
settings = Settings(0.2, 4000)
settings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping of the elastic impact
mbs.SolveDynamic(settings)
vBall = mbs.GetObjectOutputBody(ballF, exu.OutputVariableType.Velocity)[2]
vPlate = mbs.GetObjectOutputBody(plate, exu.OutputVariableType.Velocity)[2]
exu.Print('(f) after the impact on the free plate: the ball', vBall, ', the plate', vPlate, ', exact -0.5, 0.5')
checks += [abs(vBall + 0.5) < 1e-3, abs(vPlate - 0.5) < 1e-3]

#(g) a ball in a bowl, the lower part of a sphere with its pole at the bottom, released beside the pole: the closest
#    point leaves the pole towards the ball (its start u = v = 0.5 lies on the far side); it swings about the pole
#    on the bowl, Rb - r from the center
mbs, mGround = NewSystem([0, 0, -0.45], 1.5)
Rb, rG = 0.4, 0.035
mBowl = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], Rb,
                                         latitudeRange=[-0.5*np.pi, -0.3], inward=True)]), visualization=VMarkerRigidSurface(color=[0.6, 0.6, 0.8, 0.5])))
ballG = mbs.CreateMassPoint(referencePosition=[0.05, 0, -0.3], mass=0.45, gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Sphere(radius=rG, color=graphics.color.red, nTiles=16)])
Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballG)), mBowl, sphereRadius=rG, contactStiffness=1e5, contactDamping=50)
sG = mbs.AddSensor(SensorBody(bodyNumber=ballG, outputVariableType=exu.OutputVariableType.Position, storeInternal=True, writeToFile=False))
mbs.Assemble()
mbs.SolveDynamic(Settings(2., 4000))
pG = mbs.GetObjectOutputBody(ballG, exu.OutputVariableType.Position)
exu.Print('(g) in the bowl: the ball', pG, ', distance from the center', cMath.norm(pG), ', expected about', Rb - rG)
checks += [abs(cMath.norm(pG) - (Rb - rG)) < 1e-3, np.max(np.linalg.norm(mbs.GetSensorStoredData(sG)[:, 1:4], axis=1)) < Rb - rG + 5e-3] #the impact penetrates by 1.1e-3

#(h) the same bowl two-sided, of thickness 0.01: a ball falling beside its rim passes outside the sphere, behind the
#    inward surface - as a one-sided surface it would penetrate and be shot away -, untouched
mbs, mGround = NewSystem([0, 0, -0.45], 1.5)
mBowlH = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], Rb,
                                          latitudeRange=[-0.5*np.pi, -0.3], inward=True)]), twoSided=True, thickness=0.01,
                                          visualization=VMarkerRigidSurface(color=[0.6, 0.6, 0.8, 0.5])))
ballH = mbs.CreateMassPoint(referencePosition=[0.5, 0, 0], mass=0.45, gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Sphere(radius=rG, color=graphics.color.red, nTiles=16)])
Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballH)), mBowlH, sphereRadius=rG, contactStiffness=1e5, contactDamping=50)
mbs.Assemble()
mbs.SolveDynamic(Settings(0.4, 800))
pH = mbs.GetObjectOutputBody(ballH, exu.OutputVariableType.Position)
exu.Print('(h) beside the two-sided bowl: the ball', pH, ', in free fall to z =', -0.5*g*0.4**2)
checks += [abs(pH[0] - 0.5) < 1e-10, abs(pH[2] + 0.5*g*0.4**2) < 1e-6]

#(i) a ball falling onto the bowl of (g) at 2.1 m/s across the seam of the patch, the meridian of u = 0 and u = 1, 1.4 mm
#    beside the pole: the closest point continues across the seam on the other side of the pole, the ball stays on the
#    bowl (before, the closest point stayed on the seam and the ball fell through the bowl)
mbs, mGround = NewSystem([0, 0, -0.45], 1.5)
mBowlI = mbs.AddMarker(MarkerRigidSurface(markerNumber=mGround, patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], Rb,
                                          latitudeRange=[-0.5*np.pi, -0.3], inward=True)]), visualization=VMarkerRigidSurface(color=[0.6, 0.6, 0.8, 0.5])))
ballI = mbs.CreateMassPoint(referencePosition=[0.0014, 0.05, -(Rb - rG) + 0.012], initialVelocity=[0, -2.1, 0], mass=0.45, gravity=[0, 0, -g],
                            graphicsDataList=[graphics.Sphere(radius=rG, color=graphics.color.red, nTiles=16)])
Contact(mbs, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ballI)), mBowlI, sphereRadius=rG, contactStiffness=1e5, contactDamping=50)
sI = mbs.AddSensor(SensorBody(bodyNumber=ballI, outputVariableType=exu.OutputVariableType.Position, storeInternal=True, writeToFile=False))
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 2000))
pI = mbs.GetObjectOutputBody(ballI, exu.OutputVariableType.Position)
distancesI = np.linalg.norm(mbs.GetSensorStoredData(sI)[:, 1:4], axis=1)
exu.Print('(i) across the seam beside the pole: the ball', pI, ', distance from the center', cMath.norm(pI), ', at most', np.max(distancesI),
          ', expected about', Rb - rG)
checks += [abs(cMath.norm(pI) - (Rb - rG)) < 1e-3, np.max(distancesI) < Rb - rG + 5e-3]

if not testIsActive:
    for (SC, mbsv) in viewers:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(travelB, 6))
exu.Print('checks', checks)
exu.Print('solution of contactSphereSurfaceTest=', u)
exu.sys['testResult'] = u
