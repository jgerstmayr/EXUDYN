#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactConvexConvex (#3331): the Distance of a deactivated contact of two tilted boxes against
#           exudyn.cUtilities.Distance; the depth and the normal of a cube and of an icosahedron resting on a face, in
#           poses where the expanding polytope algorithm failed (#3338, #3346); then five cubes side by side, each in its own contact with a fixed box, which
#           show the contact points: a cube on a large box, resting on its 4 lower corners (0.3 - m g/(4k)); a cube
#           dropped tilted, which settles on its face; a cube on a small box, resting on the 4 upper corners of the
#           box; a cube sliding with friction until it stops, after about v0^2/(2 mu g); the same cube with the law as
#           contactForceUserFunction; an icosahedron dropped flat, resting on 3 points (#3349). Run directly, the
#           SolutionViewer shows the five cubes and the icosahedron. The result is the sum of
#           the checks and of the final heights.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.cUtilities import ConvexShape, Distance
from exudyn import cMath
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 4.75, -0.153], size=3, size2=11, nTiles=6, nTiles2=22)]) #below the fixed boxes

k, d = 1e5, 1e3     #contact stiffness and damping
g = 9.81
a = 0.2            #edge of the cubes
checks = []

def Box(size):
    """the 8 corners and the 12 triangles, with outward normals, of a box centered at the origin"""
    points = [[sx*size[0]/2, sy*size[1]/2, sz*size[2]/2] for sz in [-1, 1] for sy in [-1, 1] for sx in [-1, 1]]
    triangles = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]
    return np.array(points), np.array(triangles)

def Cube(position, color, velocity=[0, 0, 0], rotation=np.eye(3)):
    """a rigid cube of edge a; returns its node, its mass and its marker"""
    inertia = InertiaCuboid(density=1000, sideLengths=[a]*3)
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(position) + list(RotationMatrix2EulerParameters(rotation)),
                                       initialVelocities=velocity + [0]*4))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(), inertia=inertia.GetInertia6D(),
                                         visualization=VObjectRigidBody(graphicsData=[graphics.Brick(size=[a]*3, color=color, addEdges=True)])))
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=[0, 0, -g]))
    return node, inertia.Mass(), mbs.AddMarker(MarkerBodyRigid(bodyNumber=body))

def Contact(marker, fixedPosition, fixedSize, active=True, **law):
    """the contact of the cube of marker with a fixed box of fixedSize centered at fixedPosition, drawn on the ground"""
    mbs.AddObject(ObjectGround(referencePosition=fixedPosition,
                               visualization=VObjectGround(graphicsData=[graphics.Brick(size=fixedSize, color=graphics.color.lightgrey)])))
    points0, triangles0 = Box([a]*3)
    points1, triangles1 = Box(fixedSize)
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=24, initialCoordinates=[1, 0, 0]*8)) #apart at the start
    return mbs.AddObject(ObjectContactConvexConvex(markerNumbers=[marker, mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=fixedPosition)))],
                                                   nodeNumber=nData, points0=points0, triangles0=triangles0, points1=points1, triangles1=triangles1,
                                                   contactStiffness=k, contactDamping=d, activeConnector=active, **law))

#the Distance of a deactivated contact: a tilted cube and a tilted box
rotation = RotationMatrixZ(0.4) @ RotationMatrixX(0.3)
nTest, _, mTest = Cube([0.15, 10.1, 0.35], graphics.color.grey, rotation=rotation)
cTest = Contact(mTest, [0, 10, 0], [0.6, 0.4, 0.3], active=False)
mbs.Assemble()
errorDistance = 0.
for position in [[0.15, 10.1, 0.35], [0.3, 9.9, 0.2], [0.0, 10.0, 0.1]]: #apart, apart, penetrating
    mbs.SetNodeParameter(nTest, 'referenceCoordinates', position + list(RotationMatrix2EulerParameters(rotation)))
    mbs.Assemble()
    H0 = HomogeneousTransformation(rotation, position)
    dExact = Distance(ConvexShape('Points', points=Box([a]*3)[0]), H0, ConvexShape('Points', points=Box([0.6, 0.4, 0.3])[0]),
                      HTtranslate([0, 10, 0]))[0]
    errorDistance = max(errorDistance, abs(mbs.GetObjectOutput(cTest, exu.OutputVariableType.Distance) - dExact))
mbs.SetNodeParameter(nTest, 'referenceCoordinates', [0.15, 10.1, 0.35] + list(RotationMatrix2EulerParameters(rotation)))
exu.Print('Distance of the deactivated contact against cUtilities.Distance:', errorDistance)
checks += [errorDistance < 1e-14]

#a cube resting flat on a box, turned about z, slightly tilted and slightly penetrating: the faces touch, and the
#penetration depth and the normal must be those of the faces (#3338)
cube, box = ConvexShape('Points', points=Box([0.15]*3)[0]), ConvexShape('Points', points=Box([0.8, 0.8, 0.2])[0])
generator = np.random.default_rng(1)
errorResting, nResting = 0., 2000
for i in range(nResting):
    depth = 1e-4*generator.uniform(0.2, 2)
    position = [-0.079 + 1e-4*generator.standard_normal(), 0.039 + 1e-4*generator.standard_normal(), 0.1 + 0.075 - depth]
    H0 = HTtranslate(position) @ HTrotateZ(0.2333 + 1e-3*generator.standard_normal()) @ HTrotateX(1e-9*generator.standard_normal())
    distance, _, _, normal = Distance(cube, H0, box, np.eye(4))
    errorResting = max(errorResting, abs(distance + depth), abs(normal[2] + 1))
exu.Print('resting cube, largest error of depth and normal:', errorResting)
checks += [errorResting < 1e-8]

#an icosahedron resting on a face on a slab, in the pose of contactPrimitivesShowcase.py where EPA stopped before it
#converged and its normal was 0.01 rad off the face (#3346): the normal must be that of the face
phi = 0.5*(1 + cMath.sqrt(5))
ico = ConvexShape('Points', points=0.1/cMath.sqrt(1 + phi*phi)*np.array([[0, s1, s2*phi] for s1 in [-1, 1] for s2 in [-1, 1]]
    + [[s1, s2*phi, 0] for s1 in [-1, 1] for s2 in [-1, 1]] + [[s1*phi, 0, s2] for s1 in [-1, 1] for s2 in [-1, 1]]))
slab = ConvexShape('Points', points=[[sx*1.5, 3 + sy*0.5, -0.2*sz] for sx in [-1, 1] for sy in [-1, 1] for sz in [0, 1]])
icoRotation = RotationVector2RotationMatrix([1.4577485821616545e-09, -0.3648638264325505, 2.1823974721104404e-09])
icoPosition = np.array([0.09192147370913861, 2.999999999740251, 0.07940004729572492])
generator = np.random.default_rng(2)
errorIco = 0.
for i in range(5000):
    H0 = HomogeneousTransformation(RotationVector2RotationMatrix(1e-6*generator.standard_normal(3)) @ icoRotation,
                                   icoPosition + 1e-6*generator.standard_normal(3))
    normal = Distance(ico, H0, slab, np.eye(4))[3]
    errorIco = max(errorIco, abs(normal[2] + 1))
exu.Print('resting icosahedron, largest error of the normal:', errorIco)
checks += [errorIco < 1e-8]

#five cubes side by side, each on its own fixed box
big = [1, 1, 0.2]
nRest, mRest, marker = Cube([0, 0, 0.1 + a/2], graphics.color.orange)
Contact(marker, [0, 0, 0], big)
nDrop, mDrop, marker = Cube([0, 1.5, 0.1 + a/2 + 0.1], graphics.color.steelblue, rotation=RotationMatrixX(0.3) @ RotationMatrixY(0.2))
Contact(marker, [0, 1.5, 0], big)
nSmall, mSmall, marker = Cube([0, 3, 0.1 + a/2], graphics.color.green)
Contact(marker, [0, 3, 0], [0.1, 0.1, 0.2])
mu, v0 = 0.3, 1.
nSlide, mSlide, marker = Cube([-0.6, 4.5, 0.1 + a/2], graphics.color.red, velocity=[v0, 0, 0])
Contact(marker, [0, 4.5, 0], [2, 1, 0.2], dynamicFriction=mu, frictionProportionalZone=1e-3)
def UFcontact(mbs, t, itemNumber, gap, gap_t, normal, tangentialVelocity, impactVelocity):
    fN = -k*gap - d*gap_t #normal force, > 0 in compression
    vt = tangentialVelocity
    fT = mu*fN/max(cMath.norm(vt), 1e-3) #regularized Coulomb friction
    return [-fN*normal[i] + fT*vt[i] for i in range(3)]
nSlideUF, _, marker = Cube([-0.6, 6, 0.1 + a/2], graphics.color.brown, velocity=[v0, 0, 0])
Contact(marker, [0, 6, 0], [2, 1, 0.2], dynamicFriction=mu, contactForceUserFunction=UFcontact)
#an icosahedron dropped flat from 1 mm onto a box: 12 points over the face of the box for 8 blocks, the 3 points in contact
#must keep their blocks (#3349); it rests on its face, m g/(3k) deep
icoPoints = 0.1/cMath.sqrt(1 + phi*phi)*np.array([[0, s1, s2*phi] for s1 in [-1, 1] for s2 in [-1, 1]]
    + [[s1, s2*phi, 0] for s1 in [-1, 1] for s2 in [-1, 1]] + [[s1*phi, 0, s2] for s1 in [-1, 1] for s2 in [-1, 1]])
edge = min(cMath.sqrt((p - q) @ (p - q)) for p in icoPoints for q in icoPoints if (p - q) @ (p - q) > 0)
icoTriangles = []
for i in range(12):
    for j in range(i+1, 12):
        for m in range(j+1, 12):
            if all(abs(cMath.sqrt((icoPoints[x] - icoPoints[y]) @ (icoPoints[x] - icoPoints[y])) - edge) < 1e-12 for (x, y) in [(i, j), (j, m), (i, m)]):
                normal = np.cross(icoPoints[j] - icoPoints[i], icoPoints[m] - icoPoints[i])
                icoTriangles += [[i, j, m] if normal @ icoPoints[i] > 0 else [i, m, j]]
faceCenter = np.mean(icoPoints[icoTriangles[0]], axis=0)
inRadius = cMath.sqrt(faceCenter @ faceCenter)
axis = np.cross(faceCenter/inRadius, [0, 0, -1])
faceDown = RotationVector2RotationMatrix(axis/cMath.sqrt(axis @ axis)*cMath.acos(-faceCenter[2]/inRadius))
mIco = 1.
nIco = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, 7.5, 0.1 + inRadius + 1e-3] + list(RotationMatrix2EulerParameters(faceDown))))
oIco = mbs.AddObject(ObjectRigidBody(nodeNumber=nIco, mass=mIco, inertia=[0.004, 0.004, 0.004, 0, 0, 0],
                                     visualization=VObjectRigidBody(graphicsData=[graphics.FromPointsAndTrigs(icoPoints, icoTriangles, color=graphics.color.yellow)])))
mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oIco)), loadVector=[0, 0, -g]))
mbs.AddObject(ObjectGround(referencePosition=[0, 7.5, 0], visualization=VObjectGround(graphicsData=[graphics.Brick(size=big, color=graphics.color.lightgrey)])))
mbs.AddObject(ObjectContactConvexConvex(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oIco)), mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0, 7.5, 0])))],
                                        nodeNumber=mbs.AddNode(NodeGenericData(numberOfDataCoordinates=24, initialCoordinates=[1, 0, 0]*8)),
                                        points0=icoPoints, triangles0=icoTriangles, points1=Box(big)[0], triangles1=Box(big)[1], contactStiffness=k, contactDamping=d))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 2000
simulationSettings.timeIntegration.endTime = 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(simulationSettings)

def Position(node):
    return np.array(mbs.GetNodeOutput(node, exu.OutputVariableType.Position))
heights = [Position(n)[2] for n in [nRest, nDrop, nSmall, nIco]]
expected = [0.1 + a/2 - m*g/(4*k) for m in [mRest, mDrop, mSmall]] + [0.1 + inRadius - mIco*g/(3*k)]
xSlide = Position(nSlide)[0] + 0.6
errorUF = cMath.norm(Position(nSlideUF) - Position(nSlide) - [0, 1.5, 0])
exu.Print('heights', heights, '\n expected', expected)
exu.Print('sliding distance', xSlide, ', v0^2/(2 mu g) =', v0**2/(2*mu*g), '; the user function against the law:', errorUF)
checks += [abs(h - e) < 1e-6 for h, e in zip(heights, expected)]
checks += [abs(xSlide - v0**2/(2*mu*g)) < 2e-3, errorUF < 1e-5]

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

u = sum(checks) + sum(heights) + xSlide
exu.Print('checks:', checks)
exu.Print('solution of convexConvexContactTest=', u)
exu.sys['testResult'] = u
