#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactCurveCurve: two tubes, curve markers with a radius each:
#           (a) crossing tubes: a rod resting crosswise on a fixed tube, point contact: the height against the
#               radii and the penetration m g/k, the closest points at the crossing;
#           (b) the rod turned by 30 degrees against the fixed tube: the same, with the crossing angle;
#           (c) parallel tubes: a rod resting on two parallel fixed rods, line contact: the penetration against
#               m g/(2 cos(beta) k_l L), beta the angle of the contact normals from the vertical;
#           (d) a fixed rod of three segments, the rod sliding along it without friction on a slope, through the
#               segments: the travel against g sin(alpha) t^2/2;
#           (e) an ANCF cable, clamped at both ends, lying across a fixed tube below its middle: the force of the
#               point contact against half of the weight of the cable;
#           (f) the rod across the tube at an angle between point and line contact: the blended forces carry it.
#           The result is the number of passed checks plus the height of the rod in (a) in mm.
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
    solutionFiles.append('solution/contactCurveCurveTest' + str(len(solutionFiles)) + '.txt')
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

def Rod(mbs, position, rotationMatrix, length, radius, mass, constrained):
    """a rigid rod along its local x, with a straight curve on it; constrained: the axes of the generic joint to the ground"""
    rod = mbs.CreateRigidBody(inertia=InertiaCylinder(density=mass/(np.pi*radius**2*length), length=length, outerRadius=radius, axis=0),
                              referencePosition=position, referenceRotationMatrix=rotationMatrix, gravity=[0, 0, -g],
                              graphicsDataList=[graphics.Cylinder(pAxis=[-0.5*length, 0, 0], vAxis=[length, 0, 0], radius=radius,
                                                                  color=graphics.color.orange, nTiles=16)])
    mRod = mbs.AddMarker(MarkerBodyRigid(bodyNumber=rod))
    mCurve = mbs.AddMarker(MarkerRigidCurve(markerNumber=mRod, segments=Line([-0.5*length, 0, 0], [0.5*length, 0, 0])))
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=0, localHT=HomogeneousTransformation(rotationMatrix, position)))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, mRod], constrainedAxes=constrained, visualization=VGenericJoint(show=False)))
    return rod, mCurve

r0, r1, k, mRod = 0.02, 0.03, 1e5, 1.
#(a), (b) a rod of 1 kg across a fixed tube along y, crossing at 90 and 60 degrees; the rod moves only vertically
for (case, angle) in [('a', 0.5*np.pi), ('b', np.pi/3)]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.2], size=2)])
    mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=Line([0, -1, 0], [0, 1, 0])))
    rotation = RotationMatrixZ(0.5*np.pi - angle) #the rod along x turned towards y: the angle to the fixed tube along y
    rod, mCurve = Rod(mbs, [0, 0, r0 + r1], rotation, 1., r0, mRod, [1, 1, 0, 1, 1, 1])
    contact = Contact(mbs, mCurve, mFixed, 0.5, 1., curveRadius0=r0, curveRadius1=r1, contactStiffness=k, contactDamping=500)
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1., 1000))
    z = mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Position)[2]
    s = mbs.GetObjectOutput(contact, exu.OutputVariableType.Coordinates)
    crossing = mbs.GetObjectOutput(contact, exu.OutputVariableType.Rotation)
    exu.Print('(' + case + ') crossing rods: z =', z, ', expected', r0 + r1 - mRod*g/k, ', closest points', s, ', angle', crossing)
    checks += [abs(z - (r0 + r1 - mRod*g/k)) < 1e-8, abs(s[0] - 0.5) < 1e-8, abs(s[1] - 1) < 1e-8, abs(crossing - angle) < 1e-8]
    if case == 'a':
        zA = z
        SCa, mbsA = SC, mbs

#(c) a rod of 1 kg, length 1, on two parallel fixed rods 0.04 apart: line contact
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.2], size=2)])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground))
b, kl, length = 0.02, 1e6, 1.
h = cMath.sqrt((r0 + r1)**2 - b**2) #the height of the rod above the fixed rods
rod, mCurve = Rod(mbs, [0, 0, h], np.eye(3), length, r0, mRod, [1, 1, 0, 1, 1, 1])
contactsC = []
for side in [-1, 1]:
    mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mGround, segments=Line([-0.6, side*b, 0], [0.6, side*b, 0])))
    contactsC.append(Contact(mbs, mCurve, mFixed, 0.5, 0.6, curveRadius0=r0, curveRadius1=r1, lineContactStiffness=kl, lineContactDamping=1e3,
                             lineContactLength=length, numberOfIntegrationPoints=8))
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 1000))
cosBeta = h/(r0 + r1)
penetration = mRod*g/(2*cosBeta*kl*length)
zC = mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Position)[2]
expectedC = cMath.sqrt((r0 + r1 - penetration)**2 - b**2)
forceC = mbs.GetObjectOutput(contactsC[0], exu.OutputVariableType.Force)
exu.Print('(c) parallel rods: z =', zC, ', expected', expectedC, ', force of one contact', forceC)
checks += [abs(zC - expectedC) < 1e-8, abs(forceC[2] - 0.5*mRod*g) < 1e-6]
SCc, mbsC = SC, mbs

#(d) a rod sliding down a fixed rod of three segments, inclined by alpha, in line contact; the rod moves only along
#    the slope and normal to it
alpha = 0.2
direction = np.array([cMath.cos(alpha), 0, -cMath.sin(alpha)])
up = np.array([cMath.sin(alpha), 0, cMath.cos(alpha)])
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[1.5, 0, -1], size=4)])
mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                        segments=Line([0, 0, 0], 3*direction, normal=up, n=3)))
rotation = np.array([direction, [0, 1, 0], up]).T
rod, mCurve = Rod(mbs, 0.4*direction + (r0 + r1)*up, rotation, 0.4, r0, mRod, [0, 1, 0, 1, 1, 1])
contactD = Contact(mbs, mCurve, mFixed, 0.2, 0.4, curveRadius0=r0, curveRadius1=r1, lineContactStiffness=kl, lineContactDamping=1e3,
                   lineContactLength=0.4, numberOfIntegrationPoints=4)
mbs.Assemble()
tEnd = 0.8
mbs.SolveDynamic(Settings(tEnd, 1600))
travel = (mbs.GetObjectOutputBody(rod, exu.OutputVariableType.Position) - 0.4*direction) @ direction
sD = mbs.GetObjectOutput(contactD, exu.OutputVariableType.Coordinates)
exactD = 0.5*g*cMath.sin(alpha)*tEnd**2
exu.Print('(d) sliding along three segments: travel', travel, ', exact', exactD, ', closest points', sD)
checks += [abs(travel - exactD) < 1e-4*exactD, abs(sD[1] - 0.4 - travel) < 1e-6]
SCd, mbsD = SC, mbs

#(f) the rod across the fixed tube at 0.15 rad, between lineContactAngle and pointContactAngle: point and line
#    contact blended, half each; together they carry the weight
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround()
mFixed = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=Line([0, -1, 0], [0, 1, 0])))
rod, mCurve = Rod(mbs, [0, 0, r0 + r1], RotationMatrixZ(0.5*np.pi - 0.15), 1., r0, mRod, [1, 1, 0, 1, 1, 1])
contactF = Contact(mbs, mCurve, mFixed, 0.5, 1., curveRadius0=r0, curveRadius1=r1, contactStiffness=k, contactDamping=500,
                   lineContactStiffness=k, lineContactDamping=500, lineContactLength=0.2, numberOfIntegrationPoints=16)
mbs.Assemble()
mbs.SolveDynamic(Settings(1., 1000))
forceF = mbs.GetObjectOutput(contactF, exu.OutputVariableType.Force)
exu.Print('(f) blended at 0.15 rad: force', forceF, ', weight', mRod*g)
checks += [abs(forceF[2] - mRod*g) < 1e-6]

#(e) an ANCF cable of length 1, clamped at both ends at the height of the top of a fixed tube across its middle,
#    sags onto the tube: point contact at the crossing; the contact force carries the part of the weight there
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5, 0, -0.3], size=2)])
nElements, L, EI, rC, rhoA = 16, 1., 1., 0.01, 1.
hE = L/nElements
z0 = rC + r1 #the cable axis touches the tube
nodes = [mbs.AddNode(NodePointSlope1(referenceCoordinates=[i*hE, 0, z0, 1, 0, 0])) for i in range(nElements + 1)]
elements = [mbs.AddObject(ObjectANCFCable(nodeNumbers=[nodes[i], nodes[i + 1]], length=hE, massPerLength=rhoA, bendingStiffness=EI,
                                          axialStiffness=1e5, bendingDamping=0.01, visualization=VObjectANCFCable(radius=rC)))
            for i in range(nElements)]
for element in elements:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=element)), loadVector=[0, 0, -g]))
mFixedCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for (node, coordinates) in [(nodes[0], range(6)), (nodes[-1], [1, 2, 4, 5])]: #the right end free along the axis
    for c in coordinates:
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mFixedCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=c))],
                                           visualization=VCoordinateConstraint(show=False)))
mCable = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, director=[0, 1, 0]))
mTube = mbs.AddMarker(MarkerRigidCurve(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), segments=Line([0.5, -0.3, 0], [0.5, 0.3, 0])))
contactE = Contact(mbs, mCable, mTube, 0.5, 0.3, curveRadius0=rC, curveRadius1=r1, contactStiffness=1e6, contactDamping=100)
mbs.Assemble()
mbs.SolveDynamic(Settings(2., 2000))
forceE = mbs.GetObjectOutput(contactE, exu.OutputVariableType.Force)
#a beam clamped at both ends, supported in the middle, under its weight: by symmetry each half is clamped at the
#support, which carries half of the weight
exu.Print('(e) cable on the tube: contact force', forceE, ', half of the weight', 0.5*rhoA*L*g)
checks += [abs(forceE[2] - 0.5*rhoA*L*g) < 0.01*rhoA*L*g]
SCe, mbsE = SC, mbs

if not testIsActive:
    for (SCv, mbsv) in [(SCa, mbsA), (SCc, mbsC), (SCd, mbsD), (SCe, mbsE)]:
        SCv.visualizationSettings.openGL.light0.shadow = 0.3
        SCv.visualizationSettings.nodes.show = False
        mbsv.SolutionViewer()

u = float(sum(checks) + round(zA*1000, 6))
exu.Print('checks', checks)
exu.Print('solution of contactCurveCurveTest=', u)
exu.sys['testResult'] = u
