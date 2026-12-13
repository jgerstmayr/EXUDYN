#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A ball touching a surface, its contact distributed over the contact area: ObjectContactSurfaceSurface with
#           the Gauss points of surface 0 against a sphere, a MarkerRigidSurface of a SpherePatch. (1) A point of a plane
#           patch inside the sphere by delta has the gap -delta, at 90 positions and orientations: inside a patch the
#           side of the normal decides, also where the distance vector has a tangential part of the round-off of the
#           closest point (#3841). (2) A steel ball rolling with friction over a soft
#           rubber mat of Tet10 (ObjectSolidFEM, Neo-Hooke, E = 0.2 MPa), the points on the top faces of the mat: the
#           mat dents under the ball sharper than the ball, where one closest point (ObjectContactSphereSurface)
#           fails (#3841); the ball rolls on, carried by the mat, with few step reductions. The result is the number
#           of failed checks plus the position of the ball at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn import cMath #the functions of the C++ code, the same bits on every platform
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the rolling ball

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactSoftSolidSphereTest: FAILED: ' + message)
        failed += 1

g = 9.81

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) one Gauss point of a small plane patch inside a sphere of the ground by delta: the gap -delta
rS = 0.05
ratios = []
for angle in np.linspace(0.1, 3.0, 30):
    for delta in [1e-6, 1e-5, 1e-4]:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        oGround = mbs.AddObject(ObjectGround())
        rotation = RotationMatrixZ(angle) @ RotationMatrixX(0.5*np.pi + 0.3*angle)
        mSphere = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], rS, rotationMatrix=rotation)])))
        n = np.array([0.3*cMath.sin(angle), 0.2, -1.])
        n = n/cMath.norm(n) #the direction of the point from the center
        t1 = np.cross(n, [1, 0, 0])
        t1 = t1/cMath.norm(t1)
        t2 = np.cross(n, t1)
        a = 0.004
        oPatch = mbs.CreateRigidBody(referencePosition=list((rS - delta)*n), inertia=InertiaCuboid(1000, [a, a, a]), gravity=[0, 0, 0])
        mPatch = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oPatch)), #its normal -n
                               patches=surfaces.SurfaceMatrix([surfaces.PlanePatch(list(-0.5*a*t2 - 0.5*a*t1), list(a*t2), list(a*t1))])))
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]))
        oContact = mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mPatch, mSphere], nodeNumber=nData, pointsPerPatch=1, contactStiffness=1e9))
        mbs.Assemble()
        ratios.append(mbs.GetObjectOutput(oContact, exu.OutputVariableType.Distance)/delta)
exu.Print('(1) the gap over delta of a point inside the sphere: from', min(ratios), 'to', max(ratios))
Check(max(abs(np.array(ratios) + 1)) < 1e-6, 'the gap of a point inside the sphere is -delta: ' + str(max(ratios)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the ball rolling over the mat
SC = exu.SystemContainer()
mbs = SC.AddSystem()

#the mat: 0.2 x 0.12 x 0.04 m of 5 x 3 x 2 blocks of Tet10, soft rubber, its bottom fixed
size = [0.2, 0.12, 0.04]
fem = FEMmodel()
fem.CreateBlockMesh(size=size, divisions=[5, 3, 2], elementType='Tet10')
material = mbs.AddMaterial(MaterialSolidNeoHooke(density=1100, youngsModulus=2e5, poissonsRatio=0.45, damping=LawDampingRayleigh(beta=2e-3)))
[oMat, matNodes] = CreateSolidFEM(mbs, fem, material, color=(0.25, 0.25, 0.3, 1.0))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for i in fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]):
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGroundCoordinate, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=matNodes[i], coordinate=k))],
                                           visualization=VCoordinateConstraint(show=False)))
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.5*size[0], 0.5*size[1], -0.001], size=0.6, nTiles=8)])

#the ball: steel, radius 5 cm, 4.1 kg, rolling at 0.5 m/s; its poles on the axis of rolling
v0 = 0.5
inertia = InertiaSphere(mass=7850*4/3*np.pi*rS**3, radius=rS)
p0 = [0.06, 0.5*size[1], size[2] + rS]
oBall = mbs.CreateRigidBody(inertia=inertia, referencePosition=p0, initialVelocity=[v0, 0, 0], initialAngularVelocity=[0, v0/rS, 0],
                            gravity=[0, 0, -g], graphicsDataList=[graphics.Sphere(radius=rS, color=[0.75, 0.75, 0.8, 1], nTiles=24),
                                                                  graphics.Sphere(point=[0, 0, 0.8*rS], radius=0.3*rS, color=graphics.color.red, nTiles=8)])
mBallSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBall)),
                                                patches=surfaces.SurfaceMatrix([surfaces.SpherePatch([0, 0, 0], rS, rotationMatrix=RotationMatrixX(0.5*np.pi))])))

#the contact points on the top faces of the mat against the ball
faces = fem.GetSurfaceTriangles6()
points = fem.GetNodePositionsAsArray()
top = [i for i, face in enumerate(faces) if all(abs(points[face[k]][2] - size[2]) < 1e-8 for k in range(3))]
mMat = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMat, faces=faces, visualization=VMarkerSuperElementSurface(show=False)))
nP = 3
nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nP**2*len(top), initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*(nP**2*len(top))))
oContact = mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mMat, mBallSurface], nodeNumber=nData, patches0=top, pointsPerPatch=nP,
                                                     contactStiffness=2e9, contactDamping=5e5, dynamicFriction=0.6, frictionProportionalZone=0.02))
sBall = mbs.AddSensor(SensorBody(bodyNumber=oBall, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
mbs.Assemble()

tEnd, h = 0.025, 1e-3
settings = exu.SimulationSettings()
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
settings.solution.file.writePeriod = 0.005
settings.solution.sensors.writePeriod = 0.005
settings.timeIntegration.endTime = tEnd
settings.timeIntegration.numberOfSteps = int(tEnd/h)
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.newton.useModifiedNewton = False
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

if not testIsActive:
    SC.renderer.Start() #the solution takes some seconds
mbs.SolveDynamic(settings)
if not testIsActive:
    SC.renderer.Stop()

it = mbs.sys['dynamicSolver'].it
position = mbs.GetObjectOutputBody(oBall, exu.OutputVariableType.Position)
force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
exu.Print('(2) the ball at', position, ', the force on the mat', force, ', steps', it.currentStepIndex, ', Newton iterations', it.newtonStepsCount)
Check(position[0] > p0[0] + 0.8*v0*tEnd, 'the ball rolls on: ' + str(position[0] - p0[0]))
Check(abs(position[2] - p0[2]) < 0.01, 'the ball is carried by the mat: ' + str(position[2] - p0[2]))
Check(it.currentStepIndex <= 2.5*tEnd/h, 'few steps reduced: ' + str(it.currentStepIndex)) #26 steps of 25 planned; over 0.04 s 63 of 40: the friction of the many points still reduces steps

if not testIsActive:
    v = SC.visualizationSettings
    v.nodes.show = False
    v.markers.show = False
    v.connectors.show = False
    v.contact.show.forces = True
    v.contact.forcesFactor = 0.002
    v.openGL.light0.position = [1, -2, 4, 0]
    v.openGL.light0.shadow = 0.4
    v.openGL.light0.lightRadius = 0.05
    v.openGL.lightModelAmbient = [0.5, 0.5, 0.5, 1]
    v.openGL.advanced.initialModelRotation = RotationMatrixZ(-0.35) @ RotationMatrixX(0.5*np.pi - 0.5)
    mbs.SolutionViewer()

exu.Print('contactSoftSolidSphereTest: failed checks:', failed)
result = failed + round(position[0] + position[2], 6)
exu.Print('solution of contactSoftSolidSphereTest=', result)
exu.sys['testResult'] = result
