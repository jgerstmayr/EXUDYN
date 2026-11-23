#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCurveCurve with friction, impact model and user function; the user function of
#           ObjectContactSphereCurve:
#           (a) a rod lying crosswise on a fixed tube, pushed along the tube, point contact: it slides to rest after
#               v0^2/(2 mu g), the deceleration mu g;
#           (b) a rod lying on two parallel fixed rods, pushed along them, line contact: the same distance with the
#               normal forces of the two inclined contacts, v0^2/(2 mu g/cos(beta));
#           (c) a rod dropped crosswise onto a fixed tube with the impact model of Gonthier et al. and the
#               restitution coefficient 0.5: it rebounds as a sphere dropped on a sphere (ObjectContactSphereSphere)
#               with the same contact law and mass, with 0.43 of the impact velocity (the impact model and the
#               numerical damping of the solver);
#           (d) the contact law of (a) as contactForceUserFunction: the same motion;
#           (e) a ball on a tube (ObjectContactSphereCurve) with the contact law as contactForceUserFunction: the
#               same motion as with the built-in law.
#           The result is the number of passed checks plus the sliding distance of (a).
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
from exudyn import cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
g = 9.81
solutionFiles = [] #each simulation its own solution file, for the SolutionViewer of its system

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.solution.file.write = not testIsActive
    settings.solution.file.writePeriod = endTime/200
    solutionFiles.append('solution/contactCurveCurveFrictionTest' + str(len(solutionFiles)) + '.txt')
    settings.solution.file.name = solutionFiles[-1]
    return settings

def Contact(mbs, m0, m1, s0, s1, **kwargs):
    """a contact of two curve markers, its closest points started at s0 and s1"""
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7, initialCoordinates=[-1, s0, -1, s1, 0, 0, 0]))
    return mbs.AddObject(ObjectContactCurveCurve(markerNumbers=[m0, m1], nodeNumber=nData, **kwargs))

def Line(start, end, normal=[0, 0, 1], n=1):
    """a straight curve of n segments"""
    start, end = np.array(start, dtype=float), np.array(end, dtype=float)
    return curves.CurveMatrix([curves.LineSegment(start + (end - start)*i/n, start + (end - start)*(i + 1)/n, normal=normal) for i in range(n)])

def Rod(mbs, position, length, radius, mass, constrained, velocity=[0, 0, 0]):
    """a rigid rod along x, with a straight curve on it; constrained: the axes of the generic joint to the ground"""
    rod = mbs.CreateRigidBody(inertia=InertiaCylinder(density=mass/(np.pi*radius**2*length), length=length, outerRadius=radius, axis=0),
                              referencePosition=position, initialVelocity=velocity, gravity=[0, 0, -g],
                              graphicsDataList=[graphics.Cylinder(pAxis=[-0.5*length, 0, 0], vAxis=[length, 0, 0], radius=radius,
                                                                  color=graphics.color.orange, nTiles=16)])
    mRod = mbs.AddMarker(MarkerBodyRigid(bodyNumber=rod))
    mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mRod, segments=Line([-0.5*length, 0, 0], [0.5*length, 0, 0])))
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=0, localPosition=position))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, mRod], constrainedAxes=constrained, visualization=VGenericJoint(show=False)))
    return rod, mCurve

r0, r1, k, d, mRod, mu, v0 = 0.02, 0.03, 1e5, 500, 1., 0.3, 1.

def UFcontact(mbs, t, itemNumber, gap, gap_t, normal, tangentialVelocity, impactVelocity):
    """the linear contact law with the regularized friction of the item, as a user function"""
    vReg = 1e-3
    fN = -k*gap - d*gap_t
    vt = np.array(tangentialVelocity)
    vtNorm = cMath.norm(vt)
    return -fN*np.array(normal) + mu*fN/max(vtNorm, vReg)*vt

#(a), (d) a rod of 1 kg across a fixed tube along y, pushed with v0 along y; it moves only along y and z
viewers = []
travel = {}
for case in ['a', 'd']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.2], size=2)])
    mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=Line([0, -1, 0], [0, 1, 0])))
    rod, mCurve = Rod(mbs, [0, 0, r0 + r1 - mRod*g/k], 1., r0, mRod, [1, 0, 0, 1, 1, 1], velocity=[0, v0, 0])
    law = dict(contactStiffness=k, contactDamping=d, dynamicFriction=mu) if case == 'a' else dict(contactForceUserFunction=UFcontact)
    contact = Contact(mbs, mCurve, mFixed, 0.5, 1., curveRadius0=r0, curveRadius1=r1, **law)
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.5, 1000))
    y = mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Position)[1]
    vy = mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Velocity)[1]
    travel[case] = y
    exu.Print('(' + case + ') rod pushed along a crossing tube: travel', y, ', expected', v0**2/(2*mu*g), ', velocity', vy)
    checks += [abs(y/(v0**2/(2*mu*g)) - 1) < 1e-3, abs(vy) < 1e-2]
    viewers.append((SC, mbs))
checks += [abs(travel['d'] - travel['a']) < 1e-6] #the friction regime from the current state in the user function, from the data node in the item

#(b) a rod on two parallel fixed rods, pushed along them, line contact with friction
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.2], size=2)])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
b, kl, length = 0.02, 1e6, 0.4
h = cMath.sqrt((r0 + r1)**2 - b**2) #the height of the rod above the fixed rods
cosBeta = h/(r0 + r1)
rod, mCurve = Rod(mbs, [0, 0, h], length, r0, mRod, [0, 1, 0, 1, 1, 1], velocity=[v0, 0, 0])
for side in [-1, 1]:
    mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=Line([-1, side*b, 0], [1, side*b, 0], n=4)))
    Contact(mbs, mCurve, mFixed, 0.5*length, 1., curveRadius0=r0, curveRadius1=r1, lineContactStiffness=kl, lineContactDamping=1e3,
            lineContactLength=length, numberOfIntegrationPoints=8, dynamicFriction=mu)
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 1000))
xB = mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Position)[0]
expectedB = v0**2/(2*mu*g/cosBeta)
exu.Print('(b) rod pushed along two parallel rods: travel', xB, ', expected', expectedB)
checks += [abs(xB/expectedB - 1) < 2e-3]
viewers.append((SC, mbs))

#(c) a rod dropped crosswise onto a fixed tube from 0.05 above, the impact model with restitution 0.5; the same with
#    a sphere of the same mass on a fixed sphere
hDrop = 0.05
law = dict(contactStiffness=1e8, contactStiffnessExponent=1.5, restitutionCoefficient=0.5, impactModel=exu.ContactImpactModel.GonthierCarvalhoMartins)
ratios = []
for case in ['rod', 'sphere']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.2], size=2)])
    if case == 'rod':
        mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=Line([0, -1, 0], [0, 1, 0])))
        body, mCurve = Rod(mbs, [0, 0, r0 + r1 + hDrop], 1., r0, mRod, [1, 1, 0, 1, 1, 1])
        Contact(mbs, mCurve, mFixed, 0.5, 1., curveRadius0=r0, curveRadius1=r1, **law)
    else:
        body = mbs.CreateRigidBody(inertia=InertiaSphere(mRod, r0), referencePosition=[0, 0, r0 + r1 + hDrop], gravity=[0, 0, -g])
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=4, initialCoordinates=[0.1, 0, 0, 0]))
        mbs.AddObject(ObjectContactSphereSphere(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))],
                                                nodeNumber=nData, spheresRadii=[r1, r0], **law))
    sVelocity = mbs.AddSensor(SensorBody(bodyNumber=body, storeInternal=True, outputVariableType=exu.OutputVariableType.Velocity))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.15, 6000))
    vz = mbs.GetSensorStoredData(sVelocity)[:, 3]
    ratios.append(np.max(vz)/cMath.sqrt(2*g*hDrop))
    if case == 'rod': viewers.append((SC, mbs))
exu.Print('(c) dropped: the rebound velocity over the impact velocity, rod on tube', ratios[0], ', sphere on sphere', ratios[1])
checks += [abs(ratios[0] - ratios[1]) < 1e-6, ratios[0] < 0.6]

#(e) a ball of 0.5 kg on a tube along x, rolling down a slope with friction: the built-in law and the user function
traces = []
for useUserFunction in [False, True]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.2], size=2)])
    slope = 0.2
    mTube = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                           segments=Line([-1, 0, slope], [1, 0, -slope])))
    rS = 0.05
    normal = np.array([2*slope, 0, 2])/cMath.norm([2*slope, 0, 2])
    ball = mbs.CreateRigidBody(inertia=InertiaSphere(mass=0.5, radius=rS), referencePosition=list((r1 + rS)*normal + np.array([-0.5, 0, 0.5*slope])),
                               gravity=[0, 0, -g], graphicsDataList=[graphics.Sphere(radius=rS, color=graphics.color.red, nTiles=16)])
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, 0.5, 0, 0, 0]))
    law = dict(contactStiffness=k, contactDamping=d, dynamicFriction=mu) if not useUserFunction else dict(dynamicFriction=mu, contactForceUserFunction=UFcontact)
    mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ball)), mTube], nodeNumber=nData,
                                           sphereRadius=rS, curveRadius=r1, **law))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.5, 1000))
    traces.append(mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position))
    viewers.append((SC, mbs))
exu.Print('(e) ball on a tube, built-in law', traces[0], ', user function', traces[1])
checks += [cMath.norm(traces[0] - traces[1]) < 1e-10, traces[0][0] > -0.45]

if not testIsActive:
    for (SCv, mbsv) in viewers:
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.contact.showContactForces = True
        mbsv.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(travel['a'], 6))
exu.Print('solution of contactCurveCurveFrictionTest=', u)
exu.sys['testResult'] = u
