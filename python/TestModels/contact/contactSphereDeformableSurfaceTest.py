#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactSphereSurface on the deformable surface markers: MarkerShellSurface on the elements of
#           ObjectANCFThinPlate, MarkerSuperElementSurface on the triangles of ObjectSolidFEM (Tet10) and of
#           ObjectFFRFreducedOrder:
#           (a) a ball resting on a clamped plate, on its upper face: the deflection under the ball against that of the
#               plate under the weight of the ball as a point load;
#           (b) a ball sliding without friction across the elements of a stiff plate, gravity inclined: the travel
#               against g sin(alpha) t^2/2 and against the same ball on the plate as a rigid plane;
#           (c) the same on the curved triangles of a stiff solid block, across many triangles;
#           (d) a ball resting on a soft solid block: the deflection under the ball against that of the block under the
#               weight of the ball as a point load on the nodes of the triangle;
#           (e) a ball hitting a free reduced body: the momentum of ball and body, the rebound;
#           (f) as (b) with a heavy ball on a soft plate, dented by 3.5 cm: across the elements in a few Newton
#               iterations per step;
#           (g) a ball thrown up against the lower face of the plate, a two-sided surface: it bounces off.
#           In (a), (d) and (f) the Jacobian of the contact against the numerical one.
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
from exudyn.shells import ShellMesh
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
from exudyn.systemUtilities import NumericalJacobian
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
g = 9.81
viewers = [] #the systems for the SolutionViewer

def Settings(endTime, steps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.staticSolver.verboseMode = 0
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = steps
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = endTime/200
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Contact(mbs, mSphere, mSurface, initialGap=0, **kwargs):
    """a contact of the sphere marker with the surface marker, its patch found over all patches; initialGap < 0 for a
    sphere that starts in contact; returns the contact and its data node"""
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6, initialCoordinates=[-1, 0.5, 0.5, initialGap, 0, 0]))
    return (mbs.AddObject(ObjectContactSphereSurface(markerNumbers=[mSphere, mSurface], nodeNumber=nData, **kwargs)), nData)

def JacobianErrors(mbs, contact, velocities):
    """the relative differences of the Jacobians of the contact by the coordinates and, with velocities, by the
    velocities against the numerical ones, at the current state with some velocities; by the coordinates up to the
    change of the closest point and of the surface Jacobians with the coordinates of the surface"""
    mbs.systemData.SetODE2Coordinates_t(0.01*np.array([cMath.sin(i) for i in range(mbs.systemData.ODE2Size())]))
    coordinates = mbs.systemData.GetObjectLTGODE2(contact)
    LHS = lambda: mbs.ComputeItem(contact, exu.ComputeItemType.ODE2LHS)
    errors = []
    for (what, velocityLevel) in [(exu.ComputeItemType.JacobianODE2, False), (exu.ComputeItemType.JacobianODE2_t, True)][0:1 + velocities]:
        numerical = NumericalJacobian(mbs, LHS, coordinates, velocityLevel=velocityLevel, epsilon=1e-7)
        errors.append(cMath.norm(mbs.ComputeItem(contact, what) - numerical)/cMath.norm(numerical))
    return errors

def NewSystem(boardPoint, boardSize):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=boardPoint, size=boardSize)])
    viewers.append((SC, mbs))
    return (mbs, ground)

def Ball(mbs, position, radius, mass, gravity, fixXY=False):
    """a mass point drawn as sphere; fixXY: only z free"""
    ball = mbs.CreateMassPoint(referencePosition=position, mass=mass, gravity=gravity,
                               graphicsDataList=[graphics.Sphere(radius=radius, color=graphics.color.red, nTiles=16)])
    if fixXY:
        nBall = mbs.GetObject(ball)['nodeNumber']
        mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
        for k in range(2):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nBall, coordinate=k))]))
    return (ball, mbs.AddMarker(MarkerBodyPosition(bodyNumber=ball)))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the plates: a square of side 1 in the plane z = 0, of 2 x 2 elements, clamped at all edges
def Plate(mbs, ground, youngsModulus, thickness):
    plate = ShellMesh(vertices=[[0,0,0],[1,0,0],[1,1,0],[0,1,0]], numberOfElementsX=2, numberOfElementsY=2,
                      youngsModulus=youngsModulus, poissonsRatio=0.3, density=1000, thickness=thickness)
    plate.CreateANCFThinPlateElements(mbs)
    for node in plate.boundaryNodeNumbers['all']:
        position = mbs.GetNodeOutput(node, exu.OutputVariableType.Position, exu.ConfigurationType.Reference)
        mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=position))),
                                                        mbs.AddMarker(MarkerNodeRigid(nodeNumber=node))]))
    return plate

#(a) a ball of 1 kg resting on a soft plate at a point inside an element; the ball moves along z only
(E, h, rS, k, mBall) = (2e9, 0.01, 0.05, 1e7, 1.)
pA = [0.3, 0.4]
mbs, ground = NewSystem([0.5, 0.5, -0.02], 1.4)
plate = Plate(mbs, ground, E, h)
(ball, mBallA) = Ball(mbs, [pA[0], pA[1], 0.5*h + rS], rS, mBall, [0, 0, -g], fixXY=True)
mUpper = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers)) #two-sided, the faces at half the thickness
(contactA, nDataA) = Contact(mbs, mBallA, mUpper, initialGap=-1e-10, sphereRadius=rS, contactStiffness=k)
mbs.Assemble()
mbs.SolveStatic(Settings(1, 1))
zA = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2]
(patchA, uA, vA) = mbs.GetNodeOutput(nDataA, exu.OutputVariableType.Coordinates)[0:3]
forceA = mbs.GetObjectOutput(contactA, exu.OutputVariableType.Force)

#the plate under the weight of the ball at the same point of the same element, as a point load at the midsurface
mbsL, groundL = NewSystem([0.5, 0.5, -0.02], 1.4)
plateL = Plate(mbsL, groundL, E, h)
element = plateL.elementNumbers[int(patchA)]
local = [2*uA - 1, 2*vA - 1, 0]
mPoint = mbsL.AddMarker(MarkerBodyPosition(bodyNumber=element, localPosition=local))
mbsL.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[0, 0, -mBall*g]))
mbsL.Assemble()
mbsL.SolveStatic(Settings(1, 1))
wL = mbsL.GetMarkerOutput(mPoint, exu.OutputVariableType.Position)[2]
expectedA = wL + 0.5*h + rS - mBall*g/k
exu.Print('(a) the ball on the plate: z =', zA, ', from the point load', expectedA, ', the deflection', wL, ', the force', forceA)
checks += [abs(zA - expectedA) < 1e-3*abs(wL), abs(forceA[2] - mBall*g) < 1e-6*mBall*g]
#the Jacobian of the contact against the numerical one, by the coordinates (the contact has no damping)
errorsA = JacobianErrors(mbs, contactA, False)
exu.Print('(a) the Jacobian of the contact: relative difference to the numerical one', errorsA[0])
checks += [errorsA[0] < 1e-4]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(b) a ball sliding without friction across the elements of a stiff plate; gravity inclined by alpha along x; the
#    same ball on the plate as a rigid plane
alpha = 0.5
gravity = [g*cMath.sin(alpha), 0, -g*cMath.cos(alpha)]
(tEnd, x0) = (0.4, 0.15)
travel = {}
for surfaceType in ['plate', 'rigid']:
    mbs, ground = NewSystem([0.5, 0.5, -0.02], 1.4)
    (ball, mBallB) = Ball(mbs, [x0, 0.45, 0.01 + rS], rS, mBall, gravity)
    if surfaceType == 'plate':
        plate = Plate(mbs, ground, 2e11, 0.02)
        mSurface = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers))
    else:
        mSurface = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)),
                                 patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([0, 0, 0.01], [1, 0, 0], [0, 1, 0])])))
    (contactB, nDataB) = Contact(mbs, mBallB, mSurface, initialGap=-1e-10, sphereRadius=rS, contactStiffness=1e7, contactDamping=1e4)
    mbs.Assemble()
    mbs.SolveDynamic(Settings(tEnd, 50))
    travel[surfaceType] = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[0] - x0
    if surfaceType == 'plate':
        patchB = mbs.GetNodeOutput(nDataB, exu.OutputVariableType.Coordinates)[0]
travelB = travel['plate']
expectedB = 0.5*g*cMath.sin(alpha)*tEnd**2
exu.Print('(b) the travel on the stiff plate', travelB, ', on the rigid plane', travel['rigid'], ', expected', expectedB, ', the patch at the end', patchB)
checks += [abs(travelB - expectedB) < 1e-3*expectedB, abs(travelB - travel["rigid"]) < 1e-3*expectedB, patchB == 1]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the solid blocks: Tet10, the bottom z = 0 fixed; the faces of the upper side z = height
def Block(mbs, youngsModulus, size, divisions):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=divisions, elementType='Tet10')
    fem.VolumeToSurfaceElements()
    material = mbs.AddMaterial(MaterialSolidBasic(density=1000, youngsModulus=youngsModulus, poissonsRatio=0.3))
    [body, nodes] = CreateSolidFEM(mbs, fem, material)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    return (fem, body)

#(c) a ball sliding without friction across the curved triangles of a stiff block
height = 0.1
mbs, ground = NewSystem([0.5, 0.2, -0.01], 1.4)
(fem, block) = Block(mbs, 2e11, [1, 0.4, height], [4, 3, 1])
(ball, mBallC) = Ball(mbs, [x0, 0.2, height + rS], rS, mBall, gravity)
mFaces = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=block, faces=fem.GetSurfaceTriangles6()))
(contactC, nDataC) = Contact(mbs, mBallC, mFaces, initialGap=-1e-10, sphereRadius=rS, contactStiffness=1e7, contactDamping=1e4)
mbs.Assemble()
patchStart = mbs.GetNodeOutput(nDataC, exu.OutputVariableType.Coordinates)[0]
mbs.SolveDynamic(Settings(tEnd, 50))
travelC = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[0] - x0
patchC = mbs.GetNodeOutput(nDataC, exu.OutputVariableType.Coordinates)[0]
exu.Print('(c) the travel on the stiff block', travelC, ', expected', expectedB, ', the triangle at the end', patchC)
checks += [abs(travelC - expectedB) < 1e-3*expectedB, patchC != patchStart]

#(d) a ball resting on a soft block, at a point inside a triangle of the upper face; the ball moves along z only
pD = [0.43, 0.17]
mbs, ground = NewSystem([0.5, 0.2, -0.01], 1.4)
(fem, block) = Block(mbs, 1e7, [1, 0.4, height], [8, 3, 1])
(ball, mBallD) = Ball(mbs, [pD[0], pD[1], height + rS], rS, mBall, [0, 0, -g], fixXY=True)
faces = fem.GetSurfaceTriangles6()
mFaces = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=block, faces=faces))
(contactD, nDataD) = Contact(mbs, mBallD, mFaces, initialGap=-1e-10, sphereRadius=rS, contactStiffness=k)
mbs.Assemble()
mbs.SolveStatic(Settings(1, 1))
zD = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2]
(patchD, uD, vD) = mbs.GetNodeOutput(nDataD, exu.OutputVariableType.Coordinates)[0:3]

#the block under the weight of the ball at the same point, on the nodes of the triangle by its shape functions
(xi, eta) = (uD*(1 - vD), vD)
L = [1 - xi - eta, xi, eta]
weights = [L[i]*(2*L[i] - 1) for i in range(3)] + [4*L[i]*L[(i + 1) % 3] for i in range(3)]
mbsL, groundL = NewSystem([0.5, 0.2, -0.01], 1.4)
(femL, blockL) = Block(mbsL, 1e7, [1, 0.4, height], [8, 3, 1])
mPoint = mbsL.AddMarker(MarkerSuperElementPosition(bodyNumber=blockL, meshNodeNumbers=faces[int(patchD)], weightingFactors=weights))
mbsL.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[0, 0, -mBall*g]))
mbsL.Assemble()
mbsL.SolveStatic(Settings(1, 1))
wD = mbsL.GetMarkerOutput(mPoint, exu.OutputVariableType.Position)[2] - height
expectedD = height + wD + rS - mBall*g/k
exu.Print('(d) the ball on the soft block: z =', zD, ', from the point load', expectedD, ', the deflection', wD)
checks += [abs(zD - expectedD) < 1e-3*abs(wD)]
errorsD = JacobianErrors(mbs, contactD, False)
exu.Print('(d) the Jacobian of the contact: relative difference to the numerical one', errorsD[0])
checks += [errorsD[0] < 1e-3]

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(e) a ball hitting a free reduced body (no gravity): the momentum of ball and body
mbs, ground = NewSystem([0.2, 0.1, -0.5], 1.4)
fem = FEMmodel()
fem.CreateBlockMesh(size=[0.4, 0.2, 0.1], divisions=[4, 2, 1], elementType='Tet10')
fem.VolumeToSurfaceElements()
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e8, poissonsRatio=0.3))
fem.ComputeEigenmodes(10, excludeRigidBodyModes=6)
reduced = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
massBody = 1000*0.4*0.2*0.1
vBall0 = -1.
(ball, mBallE) = Ball(mbs, [0.23, 0.08, 0.1 + rS + 0.01], rS, 1., [0, 0, 0])
mbs.SetNodeParameter(mbs.GetObject(ball)['nodeNumber'], 'initialVelocities', [0, 0, vBall0])
mFaces = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=reduced['oFFRFreducedOrder'], faces=fem.GetSurfaceTriangles6()))
Contact(mbs, mBallE, mFaces, sphereRadius=rS, contactStiffness=1e6)
mbs.Assemble()
settings = Settings(0.025, 250)
settings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping of the elastic impact
mbs.SolveDynamic(settings)
vBall = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Velocity)[2]
#the momentum of the body is that of its center of mass, as the modes are mass-orthogonal to the rigid motions; the
#frame is at the corner of the block
nFrame = reduced['nRigidBody']
A = mbs.GetNodeOutput(nFrame, exu.OutputVariableType.RotationMatrix).reshape(3, 3)
vCenter = (mbs.GetNodeOutput(nFrame, exu.OutputVariableType.Velocity)
           + np.cross(mbs.GetNodeOutput(nFrame, exu.OutputVariableType.AngularVelocity), A @ [0.2, 0.1, 0.05]))
vBody = vCenter[2]
momentum = 1.*vBall + massBody*vBody
exu.Print('(e) after the impact on the reduced body: the ball', vBall, ', the body', vBody, ', the momentum', momentum, ', before', vBall0)
checks += [abs(momentum - vBall0) < 1e-6, vBall > 0]

#(f) as (b) on a soft plate with a heavy ball, which dents the plate by some centimeters: the contact takes the
#    coordinates of each new element, also in its numerical Jacobian, so that Newton converges as fast across the
#    elements as on the first one
mbs, ground = NewSystem([0.5, 0.5, -0.02], 1.4)
(ball, mBallF) = Ball(mbs, [x0, 0.45, 0.01 + rS], rS, 10., gravity)
plate = Plate(mbs, ground, 2e7, 0.02)
mSurface = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers))
(contactF, nDataF) = Contact(mbs, mBallF, mSurface, initialGap=-1e-10, sphereRadius=rS, contactStiffness=1e7, contactDamping=1e4)
mbs.Assemble()
stepsF = 100
mbs.SolveDynamic(Settings(tEnd, stepsF))
iterationsF = mbs.sys['dynamicSolver'].it.newtonStepsCount
patchF = mbs.GetNodeOutput(nDataF, exu.OutputVariableType.Coordinates)[0]
dentF = 0.01 + rS + 0.01 - mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Position)[2]
exu.Print('(f) the heavy ball on the soft plate: the dent', dentF, ', the patch at the end', patchF, ', Newton iterations per step', iterationsF/stepsF)
checks += [patchF == 1, dentF > 0.02, iterationsF < 12*stepsF]
errorsF = JacobianErrors(mbs, contactF, True)
exu.Print('(f) the Jacobian of the contact: relative difference to the numerical one by the coordinates', errorsF[0], ', by the velocities', errorsF[1])
checks += [errorsF[0] < 1e-4, errorsF[1] < 1e-8]

#(g) the plate is two-sided, its faces at half the thickness: a ball thrown up from below, without gravity, bounces
#    off the lower face, at the gap - h/2 - r below the mid-surface, and does not pass the plate
mbs, ground = NewSystem([0.5, 0.5, -0.2], 1.4)
(hG, vG) = (0.02, 1.)
plate = Plate(mbs, ground, 2e9, hG)
(ball, mBallG) = Ball(mbs, [0.4, 0.45, -0.5*hG - rS - 0.01], rS, 1., [0, 0, 0])
mbs.SetNodeParameter(mbs.GetObject(ball)['nodeNumber'], 'initialVelocities', [0, 0, vG])
mSurface = mbs.AddMarker(MarkerShellSurface(bodyNumbers=plate.elementNumbers))
Contact(mbs, mBallG, mSurface, sphereRadius=rS, contactStiffness=1e6, contactDamping=0)
sBallG = mbs.AddSensor(SensorBody(bodyNumber=ball, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
mbs.Assemble()
mbs.SolveDynamic(Settings(0.1, 1000))
zG = mbs.GetSensorStoredData(sBallG)[:, 3]
vGend = mbs.GetObjectOutputBody(ball, exu.OutputVariableType.Velocity)[2]
exu.Print('(g) the ball from below: highest center', max(zG), ', the lower face minus the radius', -0.5*hG - rS, ', the velocity after', vGend)
checks += [max(zG) < -0.5*hG - rS + 0.005, vGend < -0.2*vG] #part of the energy stays in the vibration of the plate

if not testIsActive:
    for (SC, mbsv) in viewers:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.nodes.show = False
        SC.visualizationSettings.markers.show = False #the surface markers on the faces of the bodies
        mbsv.SolutionViewer()

u = float(sum(checks) + round(travelB, 6))
exu.Print('checks', checks)
exu.Print('solution of contactSphereDeformableSurfaceTest=', u)
exu.sys['testResult'] = u
