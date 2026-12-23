#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The tooth geometry of machines.InvoluteGear and the play of two meshed gears by machines.InvoluteGearMesh:
#           the tooth thickness on the pitch circle of the outline GenerateGear(), pi*m/2 - backlash/2, and the gap of
#           an internal gear, pi*m/2 + backlash/2, for several numbers of teeth; then a pinion and a wheel as in
#           Examples/gearBacklash.py, at a larger center distance and with thinned teeth: the wheel is turned against
#           the fixed pinion until the outlines touch on either side, and the play of the drawn teeth is compared with
#           the backlash of InvoluteGearMesh; its approximation 2*(a' - a)*tan(alpha); the refused meshes; the flank of
#           very many teeth and of few points (maxSteps) with the exact tooth thickness. Run alone, it draws the gears
#           touching on either side.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.machines import InvoluteGear, InvoluteGearMesh
from exudyn import cMath #the functions of the C++ code, the same bits on every platform
import numpy as np
testIsActive = exu.sys.get('testIsActive', False) #run alone: draws the gears

u = 0. #the test result: sums of checked quantities
errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('involuteGearMeshTest: FAILED:', text)

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the tooth thickness on the pitch circle, from the outline
def WidthsOnCircle(points, r):
    """the arc lengths on the circle r of the parts of the closed outline: (inside, outside) of the outline, for the
    first crossings"""
    radii = np.linalg.norm(points, axis=1)
    nextPoints = np.roll(points, -1, axis=0)
    nextRadii = np.roll(radii, -1)
    crossing = (radii >= r) != (nextRadii >= r) #a point on the circle, as the pitch point of the flank, counted once
    with np.errstate(all='ignore'): #equal radii are not a crossing
        s = ((r - radii)/(nextRadii - radii))[crossing]
    p = points[crossing] + s[:, None]*(nextPoints[crossing] - points[crossing])
    angles = cMath.atan2(p[:, 1], p[:, 0])
    outwards = (nextRadii > radii)[crossing]
    order = np.argsort(angles)
    (angles, outwards) = (angles[order], outwards[order])
    i = 0 if outwards[0] else 1 #the outline runs counterclockwise: the material between an outward and an inward crossing
    return (r*(angles[i+1] - angles[i]), r*(angles[i+2] - angles[i+1]))

module = 0.012
for nTeeth in [10, 30, 150]: #150: the base circle below the root circle
    for backlash in [0, 0.002]:
        gear = InvoluteGear(module=module, nTeeth=nTeeth, backlash=backlash, maxSteps=300)
        (tooth, gap) = WidthsOnCircle(gear.GenerateGear(), gear.pitchRadius)
        Check(abs(tooth - (0.5*np.pi*module - 0.5*backlash)) < 1e-5, 'tooth thickness, nTeeth=' + str(nTeeth) + ', backlash=' + str(backlash))
        u += tooth
        internal = InvoluteGear(module=module, nTeeth=nTeeth, backlash=backlash, maxSteps=300, isInternalGear=True)
        (gapInternal, toothInternal) = WidthsOnCircle(internal.GenerateGear(), internal.pitchRadius) #the outline encloses the gap
        Check(abs(gapInternal - (0.5*np.pi*module + 0.5*backlash)) < 1e-5, 'internal gear: gap, nTeeth=' + str(nTeeth) + ', backlash=' + str(backlash))
        u += gapInternal

#the outline of a gear with many teeth runs around once, the polar angle increasing; a ring with internal teeth drawn
#as a closed surface
outline = InvoluteGear(module=module, nTeeth=150).GenerateGear()
angleSteps = np.diff(np.unwrap(cMath.atan2(outline[:, 1], outline[:, 0])))
Check(angleSteps.min() > -1e-14 and 2*np.pi - np.pi/150 < np.sum(angleSteps) < 2*np.pi, 'outline of 150 teeth') #closed across a gap
ring = InvoluteGear(module=module, nTeeth=30, isInternalGear=True)
gRing = graphics.InvoluteGear(ring, width=0.02, radius=ring.outerRadius + 0.01)
Check(graphics.CheckTriangleOrientation(gRing)['consistent'], 'ring with internal teeth: orientation of the triangles')

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the play of the drawn teeth against InvoluteGearMesh
(moduleMesh, nTeeth0, nTeeth1) = (0.009, 14, 42) #no interference of the tips at the standard center distance, as in the example
def Sector(points, angle0, angle1):
    """the closed polygon of the outline between the polar angles angle0 and angle1 and the center"""
    angles = cMath.atan2(points[:, 1], points[:, 0])
    return np.vstack((points[(angles > angle0) & (angles < angle1)], [[0, 0]])) #the outline runs monotonic in the angle

def Inside(points, polygon):
    """even-odd rule: True for each of the points inside the closed polygon"""
    (x0, y0) = (polygon[:, 0][:, None], polygon[:, 1][:, None])
    (x1, y1) = (np.roll(polygon[:, 0], -1)[:, None], np.roll(polygon[:, 1], -1)[:, None])
    (px, py) = (points[:, 0][None, :], points[:, 1][None, :])
    with np.errstate(all='ignore'): #a horizontal edge is excluded by the first condition
        crossing = ((y0 > py) != (y1 > py)) & (px < x0 + (py - y0)*(x1 - x0)/(y1 - y0))
    return np.sum(crossing, axis=0) % 2 == 1

def Rotate(points, angle):
    return points @ np.array([[cMath.cos(angle), cMath.sin(angle)], [-cMath.sin(angle), cMath.cos(angle)]])

def DrawnPlay(gearPinion, gearWheel, centerDistance):
    """the angles of the wheel at which its outline touches the fixed pinion, in either direction; the pinion turned by
    half a tooth pitch, as in Examples/gearBacklash.py"""
    pinionOutline = Rotate(gearPinion.GenerateGear(), -0.5*gearPinion.angleToothAndGap)
    pinionSector = Sector(pinionOutline, -0.5*np.pi - 1.2, -0.5*np.pi + 1.2) + [0, centerDistance]
    pinion = pinionSector[:-1][np.linalg.norm(pinionSector[:-1], axis=1) < gearWheel.outerRadius] #the points near the wheel
    wheelSector = Sector(gearWheel.GenerateGear(), 0.5*np.pi - 0.6, 0.5*np.pi + 0.6)
    wheel = wheelSector[:-1][np.linalg.norm(wheelSector[:-1] - [0, centerDistance], axis=1) < gearPinion.outerRadius]
    def Contact(angle):
        return Inside(pinion, Rotate(wheelSector, angle)).any() or Inside(Rotate(wheel, angle), pinionSector).any()
    limits = []
    for direction in [1, -1]:
        (free, touching) = (0., 0.)
        while not Contact(touching):
            (free, touching) = (touching, touching + direction*0.01)
        for i in range(16):
            middle = 0.5*(free + touching)
            if Contact(middle):
                touching = middle
            else:
                free = middle
        limits.append(0.5*(free + touching))
    return limits

alpha = np.pi/9
for (centerDistanceIncrease, toothBacklash) in [(0.004, 0), (0, 0.004), (0.004, 0.006)]:
    gearPinion = InvoluteGear(module=moduleMesh, nTeeth=nTeeth0, backlash=toothBacklash, maxSteps=250)
    gearWheel = InvoluteGear(module=moduleMesh, nTeeth=nTeeth1, backlash=toothBacklash, maxSteps=250)
    centerDistance = gearPinion.pitchRadius + gearWheel.pitchRadius + centerDistanceIncrease
    mesh = InvoluteGearMesh(gearPinion, gearWheel, centerDistance)
    (upper, lower) = DrawnPlay(gearPinion, gearWheel, centerDistance)
    play = upper - lower
    exu.Print('involuteGearMeshTest: center distance +', centerDistanceIncrease, ', backlash', toothBacklash,
              ': drawn play', play*gearWheel.pitchRadius, ', InvoluteGearMesh', mesh['backlash'], ', contact ratio', mesh['contactRatio'])
    Check(abs(play*gearWheel.pitchRadius - mesh['backlash']) < 3e-3*mesh['backlash'], 'play of the drawn teeth, ' + str((centerDistanceIncrease, toothBacklash)))
    Check(abs(upper + lower) < 1e-3*play, 'the play symmetric about the middle')
    Check(abs(mesh['backlash'] - toothBacklash - 2*centerDistanceIncrease*cMath.tan(alpha)) < 0.1*mesh['backlash'], 'approximation 2*da*tan(alpha)')
    Check(abs(cMath.cos(mesh['pressureAngle'])*centerDistance - cMath.cos(alpha)*(gearPinion.pitchRadius + gearWheel.pitchRadius)) < 1e-15, 'operating pressure angle')
    u += mesh['backlash'] + mesh['contactRatio']

standard = InvoluteGearMesh(InvoluteGear(module=moduleMesh, nTeeth=nTeeth0), InvoluteGear(module=moduleMesh, nTeeth=nTeeth1))
Check(abs(standard['backlash']) < 1e-15 and abs(standard['centerDistance'] - 0.252) < 1e-15, 'the standard center distance')
u += standard['contactRatio']

#what InvoluteGearMesh refuses
def Refused(function):
    try:
        function()
    except ValueError:
        return True
    return False
(g0, g1) = (InvoluteGear(module=moduleMesh, nTeeth=nTeeth0), InvoluteGear(module=moduleMesh, nTeeth=nTeeth1))
Check(Refused(lambda: InvoluteGearMesh(g0, g1, 0.251)), 'center distance too small, the teeth interpenetrate')
Check(Refused(lambda: InvoluteGearMesh(g0, g1, 0.28)), 'center distance too large')
Check(Refused(lambda: InvoluteGearMesh(g0, InvoluteGear(module=0.01, nTeeth=nTeeth1))), 'different modules')
Check(Refused(lambda: InvoluteGearMesh(g0, InvoluteGear(module=moduleMesh, nTeeth=56, isInternalGear=True), 0.189)), 'internal gear')

#maxSteps is the number of points of one flank, at least 2; from 3 points on, the pitch point is one of them and the
#tooth thickness on the pitch circle is exact, also for very many teeth
Check(Refused(lambda: InvoluteGear(module=moduleMesh, nTeeth=nTeeth1, maxSteps=1)), 'maxSteps below 2')
for (nTeeth, maxSteps) in [(nTeeth1, 3), (1000, 3), (1000, 100)]:
    gear = InvoluteGear(module=module, nTeeth=nTeeth, maxSteps=maxSteps)
    outline = gear.GenerateGear()
    (tooth, gap) = WidthsOnCircle(outline, gear.pitchRadius)
    Check(abs(tooth - 0.5*np.pi*module) < 1e-12, 'tooth thickness with few points or many teeth, ' + str((nTeeth, maxSteps)))
    radii = np.linalg.norm(gear.GenerateHalfTooth().T, axis=1)
    Check(np.sum((radii > gear.rootRadius*(1 + 1e-12)) & (radii < gear.outerRadius*(1 - 1e-12))) == maxSteps - 2,
          'the inner points of the flank, ' + str((nTeeth, maxSteps)))
    u += 1e-6*len(outline)

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#run alone: the last pinion and wheel, touching on the upper and the lower side
if not testIsActive:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    graphicsList = []
    for (i, angle) in enumerate([upper, lower]):
        graphicsList += [graphics.InvoluteGear(gearWheel, width=0.02, centerPoint=[0.5*i, 0, 0], rotationMatrix=RotationMatrixZ(angle),
                                               radius=0.02, color=graphics.color.dodgerblue),
                         graphics.InvoluteGear(gearPinion, width=0.03, centerPoint=[0.5*i, centerDistance, 0], radius=0.01,
                                               relativeAngleOffset=0.5, color=graphics.color.orange)]
    mbs.CreateGround(graphicsDataList=graphicsList)
    mbs.Assemble()
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

exu.Print('involuteGearMeshTest: failed checks:', errors)
u += errors
exu.Print('solution of involuteGearMeshTest=', u)
exu.sys['testResult'] = u
