#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A truck on a quay tilts its bed with a hydraulic cylinder and tips four crates into a pit, then lowers the
#           bed. The cylinder is an ObjectConnectorHydraulicActuatorSimple (the pressure build-up equations of both
#           chambers), its proportional valve set in a PreStepUserFunction towards a target tilt, 42 degrees for dumping
#           and 2 degrees after it. The crates stick on the bed with Coulomb friction until the tilt reaches the
#           friction angle, slide off over the rear edge, fall and tumble in the pit. The crates are convex polytopes
#           against the bed, the quay, the pit floor and each other (mbs.CreateConvexConvexContact, with friction).
#           The implicit solver integrates the model with a revolute joint as the hinge of the bed; the minimum step
#           size of 1e-6 keeps the step reductions where a contact point switches above the round-off of the stiff
#           pressure equations. With useExplicitSolver = True the explicit RK44 solver integrates it instead, the hinge
#           then a stiff rigid-body spring-damper, as the explicit solvers take no joints.
#           Printed after the run: the tilt at which each crate starts to slide, against the friction angle, the
#           largest head pressure, and where the crates rest.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn import cMath
import numpy as np

useExplicitSolver = False #True: RK44 with the hinge as a stiff spring-damper

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

def BoxPolytope(size):
    """the points and the outward triangles of a box centered at 0"""
    return graphics.ToPointsAndTrigs(graphics.Brick(size=size))

#the ground: the quay (top z = 0, its edge at x = xQuay), the pit (floor at zPit) and the truck (chassis, cab, wheels)
xQuay, zPit = 0.6, -2.0
groundGraphics = [graphics.Brick(centerPoint=[xQuay + 4.5, 0, 0.5*zPit], size=[9, 8, -zPit], color=graphics.color.lightgrey, addEdges=True),
                  graphics.CheckerBoard(point=[xQuay - 4.5, 0, zPit], size=9, nTiles=9)]
for x in [1.4, 4.3]:
    for y in [-1.05, 1.05]:
        s = np.sign(y)
        groundGraphics += [graphics.Cylinder(pAxis=[x, y - 0.2*s, 0.5], vAxis=[0, 0.4*s, 0], radius=0.5, radiusInner=0.25,
                                             color=graphics.color.grey, nTiles=32, addEdges=True),
                           graphics.Cylinder(pAxis=[x, y - 0.15*s, 0.5], vAxis=[0, 0.3*s, 0], radius=0.25, color=graphics.color.lightgrey, nTiles=24)]
groundGraphics += [graphics.Brick(centerPoint=[2.4, y, 0.85], size=[5.4, 0.15, 0.3], color=graphics.color.darkgrey, addEdges=True) for y in [-0.45, 0.45]] #rails
groundGraphics += [graphics.Brick(centerPoint=[2.6, 0, 0.3], size=[0.3, 1.05, 0.12], color=graphics.color.darkgrey, addEdges=True), #cylinder base
                   graphics.Brick(centerPoint=[5.0, 0, 1.8], size=[1.4, 2.2, 1.6], color=graphics.color.red, addEdges=True),        #cab
                   graphics.Brick(centerPoint=[5.72, 0, 2.1], size=[0.05, 1.8, 0.7], color=graphics.color.dodgerblue),               #windscreen
                   graphics.Brick(centerPoint=[0.05, 0, 1.15], size=[0.25, 1.05, 0.3], color=graphics.color.darkgrey)]               #hinge block
oGround = mbs.CreateGround(graphicsDataList=groundGraphics)

#the bed: a plate of Lb x Wb x tb, its top at zTop, open at the rear edge (x = 0), with side and front walls
Lb, Wb, tb, zTop = 4.0, 2.0, 0.1, 1.4
pBed = np.array([0.5*Lb + 0.05, 0, zTop - 0.5*tb])   #the center of the plate, the reference point of the bed
pHinge = np.array([0.05, 0, zTop - tb])               #the rear lower edge
bedGraphics = [graphics.Brick(size=[Lb, Wb, tb], color=graphics.color.orange, addEdges=True)]
bedGraphics += [graphics.Brick(centerPoint=[0, y, 0.35], size=[Lb, 0.08, 0.6], color=graphics.color.orange, addEdges=True)
                for y in [-0.5*Wb + 0.04, 0.5*Wb - 0.04]]
bedGraphics += [graphics.Brick(centerPoint=[0.5*Lb - 0.05, 0, 0.55], size=[0.1, Wb, 1.0], color=graphics.color.orange, addEdges=True)]
bedInertia = InertiaCuboid(density=2000, sideLengths=[Lb, Wb, tb])   #800 kg
oBed = mbs.CreateRigidBody(inertia=bedInertia, referencePosition=pBed, gravity=[0, 0, -g], graphicsDataList=bedGraphics)
#the hinge: a revolute joint about y, or for the explicit solver a spring-damper stiff in all directions except that rotation
if useExplicitSolver:
    mbs.CreateRigidBodySpringDamper(itemNumbers=[oGround, oBed], localPosition0=pHinge, localPosition1=pHinge - pBed,
                                    stiffness=np.diag([1e8]*3 + [1e7, 0, 1e7]), damping=np.diag([2e5]*3 + [1e4, 0, 1e4]), drawSize=0.12)
else:
    mbs.CreateRevoluteJoint(itemNumbers=[oGround, oBed], position=pHinge, axis=[0, 1, 0], axisRadius=0.06, axisLength=1.0)

#the hydraulic cylinder from the chassis to the bed
pBase = np.array([2.6, 0, 0.35])                  #on the cross member, between the rails
pRodBed = np.array([2.0, 0, zTop - tb - 0.05])    #below the bed
L0 = cMath.norm(pRodBed - pBase)
A0, A1 = 0.008, 0.005                             #the piston areas of the head and the rod side
pSystem, pTank = 200e5, 1e5
#the static head pressure that holds the bed with the crates: the torque balance about the hinge
mCrate = 220
lever = cMath.norm(np.cross(pRodBed - pHinge, (pRodBed - pBase)/L0))
p0Static = (bedInertia.Mass() + 4*mCrate)*g*(pBed[0] - pHinge[0])/lever/A0 + pTank*A1/A0
nPressure = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[p0Static, pTank], numberOfODE1Coordinates=2))
oCylinder = mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(
    markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=pBase)),
                   mbs.AddMarker(MarkerBodyPosition(bodyNumber=oBed, localPosition=pRodBed - pBed))],
    nodeNumbers=[nPressure], offsetLength=L0, strokeLength=1.6, chamberCrossSection0=A0, chamberCrossSection1=A1,
    hoseVolume0=0.002, hoseVolume1=0.002, valveOpening0=0, valveOpening1=0, oilBulkModulus=1.5e9, actuatorDamping=2e4,
    nominalFlow=6e-7, systemPressure=pSystem, tankPressure=pTank, useChamberVolumeChange=True,
    visualization=VObjectConnectorHydraulicActuatorSimple(cylinderRadius=0.1, rodRadius=0.06, pistonRadius=0.09, pistonLength=0.06,
                                                          baseMountRadius=0.07, baseMountLength=0.12, rodMountRadius=0.05,
                                                          colorCylinder=graphics.color.steelblue, colorPiston=graphics.color.lightgrey)))

#the crates: boxes on the bed, sliding with friction against the bed, the quay and the pit floor, and against each other
law = dict(contactStiffness=1e7, contactDamping=2e4, dynamicFriction=0.35, frictionProportionalZone=0.01)
plateP, plateT = BoxPolytope([Lb, Wb, tb])
quayP, quayT = BoxPolytope([9, 8, -zPit])
pitP, pitT = BoxPolytope([9, 8, 1.0])
grounds = [(oBed, plateP, plateT, [0, 0, 0]), (oGround, quayP, quayT, [xQuay + 4.5, 0, 0.5*zPit]),
           (oGround, pitP, pitT, [xQuay - 4.5, 0, zPit - 0.5])]
crateSize = [0.8, 0.75, 0.7]
crateP, crateT = BoxPolytope(crateSize)
crateColors = [graphics.color.brown, graphics.color.green, graphics.color.yellow, graphics.color.lightred]
crates = []
for i, (x, y) in enumerate([(1.1, -0.45), (1.1, 0.45), (2.4, -0.45), (2.4, 0.45)]):
    crate = mbs.CreateRigidBody(inertia=InertiaCuboid(density=mCrate/np.prod(crateSize), sideLengths=crateSize),
                                referencePosition=[x, y, zTop + 0.5*crateSize[2] + 1e-4], gravity=[0, 0, -g],
                                graphicsDataList=[graphics.Brick(size=crateSize, color=crateColors[i], addEdges=True),
                                                  graphics.Brick(size=[crateSize[0] + 0.01, 0.12, crateSize[2] + 0.01], color=graphics.color.darkgrey)])
    for (item, points, triangles, offset) in grounds:
        mbs.CreateConvexConvexContact(itemNumbers=[crate, item], points0=crateP, triangles0=crateT, points1=points, triangles1=triangles,
                                      localPosition1=offset, **law)
    for other in crates:
        mbs.CreateConvexConvexContact(itemNumbers=[crate, other], points0=crateP, triangles0=crateT, points1=crateP, triangles1=crateT, **law)
    crates.append(crate)

#the valve: proportional to the error of the tilt, saturated at +-1, ramped up during the first second
tiltDump, tiltBack, tBack = 42/180*np.pi, 2/180*np.pi, 7.5
def BedTilt(mbs):
    A = mbs.GetObjectOutputBody(oBed, exu.OutputVariableType.RotationMatrix).reshape(3, 3)
    return cMath.atan2(A[2, 0], A[0, 0])

def PreStep(mbs, t):
    target = tiltDump if t < tBack else tiltBack
    opening = np.clip((target - BedTilt(mbs))/(4/180*np.pi), -1, 1)*np.clip(t - 0.5, 0, 1)
    mbs.SetObjectParameter(oCylinder, 'valveOpening0', opening)
    mbs.SetObjectParameter(oCylinder, 'valveOpening1', -opening)
    return True
mbs.SetPreStepUserFunction(PreStep)

sBedPosition = mbs.AddSensor(SensorBody(bodyNumber=oBed, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
sBedRotation = mbs.AddSensor(SensorBody(bodyNumber=oBed, outputVariableType=exu.OutputVariableType.RotationMatrix, storeInternal=True))
sPressure = mbs.AddSensor(SensorNode(nodeNumber=nPressure, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
sCrates = [mbs.AddSensor(SensorBody(bodyNumber=c, outputVariableType=exu.OutputVariableType.Position, storeInternal=True)) for c in crates]
mbs.Assemble()

tEnd, h = 14, (5e-4 if useExplicitSolver else 1e-3)
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.verboseMode = 1
if not useExplicitSolver:
    simulationSettings.timeIntegration.minimumStepSize = 1e-6 #the step reductions where a contact point switches stop there
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.02
simulationSettings.solution.sensors.writePeriod = 0.02

v = SC.visualizationSettings
v.nodes.show = False
v.loads.show = False
v.markers.show = False
v.openGL.light0.position = [4, -6, 10, 0]
v.openGL.light0.shadow = 0.3
v.openGL.light0.lightRadius = 0.2
v.openGL.lightModelAmbient = [0.5, 0.5, 0.5, 1]
v.openGL.advanced.initialModelRotation = RotationMatrixZ(-0.8) @ RotationMatrixX(0.5*np.pi - 0.25)

SC.renderer.Start()         #the render window shows the simulation while it runs
SC.renderer.DoIdleTasks()   #press SPACE to start
mbs.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.RK44 if useExplicitSolver else exu.DynamicSolverType.GeneralizedAlpha)
SC.renderer.DoIdleTasks()   #press Q to continue to the SolutionViewer
SC.renderer.Stop()

#the tilt at which each crate starts to slide on the bed, against the friction angle, and where it rests
bedPosition = mbs.GetSensorStoredData(sBedPosition)[:, 1:]
bedRotation = mbs.GetSensorStoredData(sBedRotation)[:, 1:].reshape(-1, 3, 3)
tiltDeg = np.arctan2(bedRotation[:, 2, 0], bedRotation[:, 0, 0])*180/np.pi
pressure = mbs.GetSensorStoredData(sPressure)
exu.Print('bed tilt: largest %.1f deg, at the end %.1f deg; largest head pressure %.0f bar; friction angle %.1f deg'
          % (tiltDeg.max(), tiltDeg[-1], pressure[:, 1].max()/1e5, np.arctan(law['dynamicFriction'])*180/np.pi))
for i, s in enumerate(sCrates):
    data = mbs.GetSensorStoredData(s)
    xLocal = np.einsum('kji,kj->ki', bedRotation, data[:, 1:] - bedPosition)[:, 0] #the position of the crate along the bed
    iSlide = np.argmax(abs(xLocal - xLocal[0]) > 0.01)
    exu.Print('crate %d: slides at the tilt %.1f deg (t = %.2f s), rests at' % (i, tiltDeg[iSlide], data[iSlide, 0]), np.round(data[-1, 1:], 3),
              ', in the pit' if data[-1, 3] < 0 else '')

mbs.SolutionViewer()
