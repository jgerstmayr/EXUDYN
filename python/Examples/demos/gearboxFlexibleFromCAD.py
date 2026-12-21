#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A two-stage spur gearbox (ratio 9) from a CAD assembly with flexible shafts and wheels: an electric motor,
#           the lower half of an aluminium housing with bearing bosses, three stepped steel shafts, two pinions and
#           two wheels with hub, web and rim, and a brake disc on the output shaft, built in the script, written as
#           STEP and read back as a CAD file would be. ContactPairs finds where the parts touch (with the switches
#           'machine': the shafts rotate in their bearings); the model description (gearboxFlexibleFromCAD.json
#           beside this file) has the three shafts and the two wheels as reduced flexible bodies ('ffrf') of steel,
#           the housing of aluminium, the gears shrink-fitted on their shafts and the faces where the drive, the gear
#           meshes and the load act. The GeometryViewer opens with it: choose the body types, the materials and the
#           options of the flexible parts (the number of modes, the mesh size), save it with 'save...' and close the
#           dialog; CreateMultibodyModel then builds the model of the description and the script simulates it. The
#           motor follows a smooth speed profile (run-up to 1500 rpm, constant speed, run-down), the brake at the
#           output a torque profile (two steps with a ripple of the load). Each gear mesh is a coordinate connector
#           between the rotations of the two gears with the mesh stiffness, which transmits the torque, and the tooth
#           force at the pitch point - its tangential part and the radial part of the pressure angle of 20 degrees -
#           acts as a load on both gears, so that the teeth twist and bend the shafts and the bearings take the
#           reaction. The contour (showContour) shows the deformation of the flexible bodies relative to their frames;
#           StressLocal in the contour menu of the render window shows their stresses.
#           The console prints the speeds, the torque at the motor against the load torque divided by the ratio,
#           the twist of the output shaft against the torsion of its stepped round bar, the tooth force of the
#           output wheel, the bearing forces of the output shaft against the statics and its bending under the wheel
#           against a stepped beam in two bearings; with plotResults the speeds, the torques, the twist and the
#           bending are plotted over time. The bench and the floor are drawn with the textures
#           hardwood.jpg and concrete468.jpg of OpenGameArt (CC0) from the CommonData repository beside the Exudyn
#           repository, in plain colors without them. Needs netgen.occ (pip install netgen-mesher) and, for the
#           dialog, a Qt binding (pip install PySide6-Essentials); without a dialog the description of the file is
#           used. The meshes and the modes take about 20 s, the simulation of 3.3 s about 10 s; the coarse tooth
#           profiles keep the meshes of the flexible wheels at about 14000 nodes.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import time
import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.basicUtilities import OutputFilePath
from exudyn.machines import InvoluteGear
import netgen.occ #noqa: F401 - exudyn.geometry needs netgen.occ
import exudyn.geometry as eg

showDialog = True     #False: no GeometryViewer, the description of the file is simulated
plotResults = True    #the speeds, the torques and the twist over time
showContour = True    #the flexible parts in the colors of their deformation; False: in the colors of the parts
here = os.path.dirname(os.path.abspath(__file__))
descriptionFile = os.path.join(here, 'gearboxFlexibleFromCAD.json')
timer = time.time()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the parameters, in m; the shafts along y, z up
nTeeth = [14, 42, 14, 42]                       #pinion and wheel of the two stages, ratio 3 each
modules = [0.003, 0.003, 0.004, 0.004]          #the second stage carries three times the torque
widths = [0.020, 0.020, 0.028, 0.028]
#the tooth profiles coarse (maxSteps=3: the start, the pitch point and the end of each flank), for moderate meshes
#of the flexible wheels
gears = [InvoluteGear(module=modules[g], nTeeth=nTeeth[g], backlash=0.0002, maxSteps=3) for g in range(4)]
ratio = nTeeth[1]*nTeeth[3]/(nTeeth[0]*nTeeth[2])
distances = [gears[0].pitchRadius + gears[1].pitchRadius, gears[2].pitchRadius + gears[3].pitchRadius]
xShaft = [0., distances[0], distances[0] + distances[1]] #input, intermediate, output shaft
gearPlaces = [(0, 0.025), (1, 0.025), (1, 0.095), (2, 0.095)] #the shaft and the y of the side of each gear facing -y
rJournal = [0.008, 0.010, 0.012]                #the shafts in the bearings
rSeat = [0.010, 0.012, 0.015]                   #the shafts under the gears, a shoulder near each bearing
(wall, lengthInside) = (0.014, 0.17)            #the walls of the housing, the length between them
rBore = [r + 0.008 for r in rJournal]           #the bores of the housing, the outer radius of the bearings
zBase = -0.12                                   #the top of the base plate
yMotor = (-0.17, -0.06)                         #the motor body
yDisc = lengthInside + wall + 0.07              #the brake disc
yAxis = [0, 1, 0]

#the drive and the load: the motor speed (rpm) with a run-up and a run-down of tRamp, the load torque (Nm) at the
#output in two steps with a ripple; the time of the evaluation lies in the second step
(rpmMotor, tRamp, tDown) = (1500, 0.5, 2.6)     #run-up from 0, constant, run-down from tDown
(torqueSteps, ripple, fRipple) = ([(1.0, 25.), (1.6, 50.), (2.4, 0.)], 0.1, 20.) #(time, torque); ripple relative, Hz
tEvaluate = (2.0, 2.3)
(endTime, stepSize) = (3.3, 5e-4)


def GearHub(g):
    """the hub of the gear g along y: its start and length; the pinions with a hub on the side facing -y"""
    y = gearPlaces[g][1]
    if g in (0, 2):
        return (y - 0.008, widths[g] + 0.008)
    return (y - 0.25*widths[g], 1.5*widths[g])


def ShaftSegments(k):
    """the stepped shaft k as cylinders (yStart, yEnd, radius) along y: the journals in the bearings, the seat of the
    gears between shoulders, the input shaft reaching through the motor, the output shaft out to the brake disc"""
    start = yMotor[0] - 0.012 if k == 0 else -wall - 0.002
    end = yDisc + 0.03 if k == 2 else lengthInside + wall + 0.002
    (seat0, seat1) = (0.004, lengthInside - 0.004)
    return [(start, seat0, rJournal[k]), (seat0, seat1, rSeat[k]), (seat1, end, rJournal[k])]


def Gear(g, x, y):
    """the gear g with its side facing -y at y, on the shaft at x: the pinions solid with a hub on the side facing -y,
    the wheels with rim, web with six holes, and hub; the wheels turned by half a tooth to mesh with the pinions"""
    (gear, width, rBoreGear) = (gears[g], widths[g], rSeat[gearPlaces[g][0]])
    (yHub, lengthHub) = GearHub(g)
    rotation = 0. if g in (0, 2) else np.pi/nTeeth[g]
    (c, s) = (np.cos(rotation), np.sin(rotation))
    profile = [[c*p[0] - s*p[1], s*p[0] + c*p[1]] for p in gear.GenerateGear()]
    body = eg.ExtrudePolygon(profile, width, origin=[x, y, 0], normal=yAxis, xAxis=[1, 0, 0])
    rRoot = gear.pitchRadius - 1.25*gear.module
    if g in (0, 2): #the pinion with a hub
        rHub = rRoot - 0.003
        body = body + eg.Cylinder([x, yHub, 0], yAxis, rHub, y - yHub)
    else:
        (rRim, rHub, web) = (rRoot - 2*gear.module, 2*rBoreGear, 0.3*width)
        body = body - eg.Cylinder([x, y, 0], yAxis, rRim, width)
        body = body + eg.Cylinder([x, y + 0.5*(width - web), 0], yAxis, rRim + 0.001, web)
        body = body + eg.Cylinder([x, yHub, 0], yAxis, rHub, lengthHub)
        (rHoles, rHole) = (0.5*(rRim + rHub), 0.3*(rRim - rHub))
        for k in range(6):
            a = 2*np.pi*k/6
            body = body - eg.Cylinder([x + rHoles*np.cos(a), y, rHoles*np.sin(a)], yAxis, rHole, width)
    return body - eg.Cylinder([x, yHub, 0], yAxis, rBoreGear, lengthHub)


def Gearbox():
    """the parts of the gearbox as an assembly, the faces of the drive, the gear meshes and the load named"""
    parts = []
    def Part(g, name):
        g.Solids().Name(name)
        g.name = name
        parts.append(g)
        return g
    (x0, x1) = (-0.045, xShaft[2] + gears[3].pitchRadius + 0.02) #the housing in x
    Part(eg.Box([x0 - 0.06, yMotor[0] - 0.03, zBase - 0.015], [x1 + 0.06, yDisc + 0.06, zBase]), 'baseplate')
    #the lower half of the housing, split in the plane of the shafts, with a flange, feet and bearing bosses
    (y0, y1) = (-wall, lengthInside + wall)
    lower = eg.Box([x0 - 0.05, y0 - 0.05, zBase], [x1 + 0.05, y1 + 0.05, 0.])
    housing = (eg.Box([x0, y0, zBase + 0.01], [x1, y1, 0.])
               + eg.Box([x0 - 0.012, y0 - 0.008, -0.012], [x1 + 0.012, y1 + 0.008, 0.])
               + eg.Box([x0 - 0.02, y0 - 0.02, zBase], [x1 + 0.02, y1 + 0.02, zBase + 0.012]))
    for (k, x) in enumerate(xShaft):
        housing = housing + (eg.Cylinder([x, y0 - 0.008, 0], yAxis, rBore[k] + 0.012, y1 - y0 + 0.016) * lower)
    housing = housing - eg.Box([x0 + 0.01, 0., zBase + 0.02], [x1 - 0.01, lengthInside, 0.01])
    for (k, x) in enumerate(xShaft):
        housing = housing - eg.Cylinder([x, y0 - 0.01, 0], yAxis, rBore[k], y1 - y0 + 0.02)
    Part(housing, 'housing')
    #the bearings, drawn as bushes with the radius of the shaft, as CAD models draw bearings
    for (k, x) in enumerate(xShaft):
        for (j, yb) in enumerate([y0, lengthInside]):
            Part(eg.Cylinder([x, yb, 0], yAxis, rBore[k], wall) - eg.Cylinder([x, yb, 0], yAxis, rJournal[k], wall),
                 'bearing%d%d' % (k, j))
    #the motor with cooling fins and feet; its bore leaves the input shaft free
    rMotor = 0.05
    (ya, yb) = yMotor
    motor = eg.Cylinder([0, ya, 0], yAxis, rMotor, yb - ya) + eg.Box([-0.04, ya + 0.01, zBase], [0.04, yb - 0.01, -0.02])
    for k in range(6):
        motor = motor + eg.Cylinder([0, ya + 0.012 + 0.016*k, 0], yAxis, rMotor + 0.006, 0.006)
    motor = motor + eg.Cylinder([0, yb, 0], yAxis, 0.035, 0.01) #the flange
    Part(motor - eg.Cylinder([0, ya, 0], yAxis, rJournal[0] + 0.004, yb - ya + 0.01), 'motor')
    #the stepped shafts: the journal through, the seat on it
    for k in range(3):
        (journal0, seat, journal1) = ShaftSegments(k)
        shaft = (eg.Cylinder([xShaft[k], journal0[0], 0], yAxis, journal0[2], journal1[1] - journal0[0])
                 + eg.Cylinder([xShaft[k], seat[0], 0], yAxis, seat[2], seat[1] - seat[0]))
        shaft = Part(shaft, 'shaft%d' % k)
        if k == 0:
            shaft.Faces(normal=[0, -1, 0], extreme='min y').Expect(1).Name('inputEnd')
    #the gears; the faces of the gear meshes on the side facing +y: the rims of the wheels, the pinions
    for (g, (k, y)) in enumerate(gearPlaces):
        gear = Part(Gear(g, xShaft[k], y), 'gear%d' % g)
        gear.Faces(normal=yAxis, surfaceType='plane', near=[xShaft[k] + gears[g].pitchRadius, y + widths[g], 0]
                   ).Expect(1).Name('gear%dSide' % g)
    #the brake disc with its hub, and the caliper
    x = xShaft[2]
    disc = Part(eg.Cylinder([x, yDisc, 0], yAxis, 0.075, 0.012) + eg.Cylinder([x, yDisc - 0.014, 0], yAxis, 0.024, 0.04)
                - eg.Cylinder([x, yDisc - 0.014, 0], yAxis, rJournal[2], 0.04), 'brakeDisc')
    disc.Faces(normal=yAxis, surfaceType='plane', extreme='max y').Expect(1).Name('brakeHub')
    Part(eg.Box([x - 0.025, yDisc - 0.012, zBase], [x + 0.025, yDisc + 0.024, -0.055])
         - eg.Box([x - 0.03, yDisc - 0.003, -0.08], [x + 0.03, yDisc + 0.015, -0.045]), 'caliper')
    return eg.Assembly(parts, name='gearbox')


def DefaultDescription(geo):
    """the description shipped as gearboxFlexibleFromCAD.json: the frame fixed, the housing of aluminium, the other
    parts of steel; the shafts and the wheels reduced flexible bodies, the gears and the disc shrink-fitted, the faces
    of the drive, the meshes and the load named"""
    desc = eg.ModelDescription(geo, parts='solids', pairOptions={'clearance': 2e-4, 'couplings': 'machine'})
    for name in ['baseplate', 'housing', 'bearing*', 'motor', 'caliper']:
        desc.SetPart(name, bodyType='ground')
    desc.SetPart('baseplate', color=[0.30, 0.32, 0.35])
    desc.SetPart('housing', material='Aluminium', color=[0.62, 0.66, 0.70])
    desc.SetPart('motor', color=[0.20, 0.35, 0.60])
    desc.SetPart('caliper', color=[0.75, 0.15, 0.12])
    desc.SetPart('bearing*', color=[0.80, 0.65, 0.30])
    desc.SetPart('shaft*', bodyType='ffrf', color=[0.72, 0.74, 0.76], options={'nModes': 4, 'maxMeshSize': 0.008})
    desc.SetPart('gear*', color=[0.55, 0.57, 0.62])
    for name in ['gear1', 'gear3']:
        desc.SetPart(name, bodyType='ffrf', options={'nModes': 4, 'maxMeshSize': 0.01})
    desc.SetPart('brakeDisc', color=[0.50, 0.50, 0.52])
    #'machine' makes a hub on a shaft without a key rotate; the gears and the disc are shrink-fitted
    for (hub, shaft) in [('gear0', 'shaft0'), ('gear1', 'shaft1'), ('gear2', 'shaft1'), ('gear3', 'shaft2'),
                         ('brakeDisc', 'shaft2')]:
        desc.SetCoupling('tie', parts=[hub, shaft])
    for name in loadFaces:
        desc.SetFace(geo.Faces(name=name).Expect(1), role='load')
    return desc


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the CAD file: written and read back
stepFile = OutputFilePath('solution/gearboxFlexibleFromCAD.step')
Gearbox().SaveSTEP(stepFile)
geo = eg.ImportSTEP(stepFile)
print(geo.Describe(maxLines=8))

#the faces of the drive, the gear meshes and the load, named in the CAD geometry
loadFaces = ['inputEnd', 'gear0Side', 'gear1Side', 'gear2Side', 'gear3Side', 'brakeHub']
if os.path.isfile(descriptionFile):
    desc = eg.ModelDescription.Load(descriptionFile, geo)
else:
    desc = DefaultDescription(geo)
    desc.Save(descriptionFile)
if showDialog: #choose the body types, materials and options; 'save...' writes the file, close to simulate
    desc = eg.GeometryViewer(geo, description=desc, fileName=descriptionFile,
                             title='gearboxFlexibleFromCAD: body types and faces; close to simulate').description
loadFaceIds = [geo.Faces(name=name).Expect(1).Ids()[0] for name in loadFaces]
for f in loadFaceIds: #the loads need a marker: a face without a role becomes a load face
    if not desc.faces.get(f, {}).get('role'):
        desc.SetFace(f, role='load')
print(desc.BodiesText())
print('geometry and description after', round(time.time() - timer, 1), 's')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the multibody model of the description: the flexible parts meshed, their modes computed
SC = exu.SystemContainer()
mbs = SC.AddSystem()
model = eg.CreateMultibodyModel(mbs, geo, description=desc, gravity=[0, 0, -9.81], addEdges=False)
print(model['text'])
print('multibody model after', round(time.time() - timer, 1), 's')
oGround = model['ground']['objectNumber']
markers = {name: m for body in model['bodies'] + [model['ground']] for (name, m) in body['markers'].items()}

def Rotation(face):
    """the rotation coordinate about y of the marker of a face, relative to the ground, over any number of turns"""
    center = geo._table['face']['center'][face]
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=HTtranslate(center)))
    nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0], numberOfDataCoordinates=1))
    return mbs.AddMarker(MarkerRelativeRotationCoordinate(markerNumbers=[mGround, markers[desc.FaceName(face)]],
                                                          nodeNumber=nData, axis0=yAxis))
(mInput, mGear0, mGear1, mGear2, mGear3, mBrake) = [Rotation(f) for f in loadFaceIds]

#the gear meshes: the rotations coupled with the ratio of each stage, external gears turning against each other; the
#mesh stiffness from the stiffness of a tooth pair of 14 N/(mm um) along the width (the single tooth stiffness c' of
#ISO 6336 is 12 to 16 N/(mm um)), at the pitch radius of the wheel; the force f of the connector is the torque on the
#wheel, -f about y
meshes = []
for (m0, m1, g0, g1) in [(mGear0, mGear1, 0, 1), (mGear2, mGear3, 2, 3)]:
    kMesh = 1.4e10*widths[g1]*gears[g1].pitchRadius**2
    meshes += [mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[m0, m1],
               factor0=-nTeeth[g0]/nTeeth[g1], factor1=1, stiffness=kMesh, damping=1e-4*kMesh,
               visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))]

#the tooth forces: the force of a mesh acts at the pitch point along the line of action, its tangential part
#Ft = torque/pitch radius, its radial part |Ft| tan(alpha) with the pressure angle alpha (20 degrees) pushing the gears
#apart; on the axis of a gear it is the same force with the torque Ft*r about the axis, which the connector applies, and
#the torque of the offset from the middle of the gear to the face of its marker; the pinion takes the opposite force;
#loads on the marker of each gear, set in each step from the connector at its start (the stiffness of the mesh is in
#the connector; the bending hardly changes the rotations, so the force needs no Jacobian)
def ToothForceOfMesh(meshForce, mesh):
    """the tooth force of the mesh 0 or 1 with the force of its connector on its wheel, in global coordinates: the
    wheel lies in +x of its pinion"""
    tangential = -meshForce/gears[2*mesh + 1].pitchRadius
    return np.array([abs(tangential)*np.tan(gears[2*mesh + 1].pressureAngle), 0., tangential])

toothLoads = [] #(mesh, sign, offset, force load, torque load) of each gear
for g in range(4):
    gearMarker = markers[desc.FaceName(loadFaceIds[g + 1])]
    toothLoads += [(g//2, 1. if g in (1, 3) else -1., np.array([0., -0.5*widths[g], 0.]), #the offset to the middle
                    mbs.AddLoad(LoadForceVector(markerNumber=gearMarker, loadVector=[0, 0, 0], bodyFixed=False)),
                    mbs.AddLoad(LoadTorqueVector(markerNumber=gearMarker, loadVector=[0, 0, 0], bodyFixed=False)))]

def SetToothForces(mbs):
    forces = [ToothForceOfMesh(mbs.GetObjectOutput(o, exu.OutputVariableType.Force), mesh)
              for (mesh, o) in enumerate(meshes)]
    for (mesh, sign, offset, loadForce, loadTorque) in toothLoads:
        mbs.SetLoadParameter(loadForce, 'loadVector', sign*forces[mesh])
        mbs.SetLoadParameter(loadTorque, 'loadVector', np.cross(offset, sign*forces[mesh]))

#the motor: a speed controller (PD on the angle) following the speed profile
omegaMotor = rpmMotor*2*np.pi/60
def MotorProfile(t):
    """the angle and the speed of the motor: a run-up of tRamp with a cosine-shaped acceleration, the constant speed,
    the run-down from tDown in the same way"""
    def Ramp(tau): #the speed rising from 0 to 1 in tRamp, and its integral
        if tau <= 0.:
            return (0., 0.)
        if tau >= tRamp:
            return (tau - 0.5*tRamp, 1.)
        return (0.5*tau - tRamp/(2*np.pi)*np.sin(np.pi*tau/tRamp), 0.5*(1 - np.cos(np.pi*tau/tRamp)))
    (a0, v0) = Ramp(t)
    (a1, v1) = Ramp(t - tDown)
    return (omegaMotor*(a0 - a1), omegaMotor*(v0 - v1))

mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
oMotor = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGroundCoordinate, mInput],
                       stiffness=1000., damping=10., visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
def PreStepUserFunction(mbs, t):
    SetToothForces(mbs)
    (angle, speed) = MotorProfile(t)
    mbs.SetObjectParameter(oMotor, 'offset', angle)
    mbs.SetObjectParameter(oMotor, 'velocityOffset', speed)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#the load at the output: the brake torque in steps, smoothed over 0.05 s, with a ripple at fRipple
def LoadTorque(t):
    torque = 0.
    previous = 0.
    for (tStep, value) in torqueSteps:
        torque += (value - previous)*min(max((t - tStep)/0.05, 0.), 1.)
        previous = value
    return torque*(1 + ripple*np.sin(2*np.pi*fRipple*t))
mbs.AddLoad(LoadTorqueVector(markerNumber=markers[desc.FaceName(loadFaceIds[-1])], loadVector=[0, 0, 0],
                             loadVectorUserFunction=lambda mbs, t, loadVector: [0, -LoadTorque(t), 0],
                             bodyFixed=False))

#the sensors: the speeds of the motor and of the brake disc, the torque of the motor, the angles of the output wheel
#and of the brake disc
sensorList = [(mInput, exu.OutputVariableType.Coordinates_t), (mBrake, exu.OutputVariableType.Coordinates_t),
              (mGear3, exu.OutputVariableType.Coordinates), (mBrake, exu.OutputVariableType.Coordinates)]
sensors = [mbs.AddSensor(SensorMarker(markerNumber=m, outputVariableType=output, storeInternal=True))
           for (m, output) in sensorList]
sensors += [mbs.AddSensor(SensorObject(objectNumber=o, outputVariableType=exu.OutputVariableType.Force,
                                       storeInternal=True)) for o in [oMotor, meshes[1]]]
#the bearings of the output shaft: the force and the torque of its revolute joint on the housing, in the joint frame
#(z along the shaft); the position of the shaft under the output wheel: the marker of the shaft at the fixed joint of
#the wheel, if the shaft is flexible
(bodyShaft, bodyWheel) = [model['solidBodies'][geo.Solids(name=name).Expect(1).Ids()[0]]
                          for name in ['shaft2', 'gear3']]
def Joint(jointType, bodies):
    return next((j for j in model['joints'] if j['type'] == jointType and sorted(j['bodies']) == sorted(bodies)), None)
(bearingJoint, wheelJoint) = (Joint('revolute', [-1, bodyShaft]), Joint('fixed', [bodyShaft, bodyWheel]))
oBearing = bearingJoint['objectNumber']
sensors += [mbs.AddSensor(SensorObject(objectNumber=oBearing, outputVariableType=output, storeInternal=True))
            for output in [exu.OutputVariableType.ForceLocal, exu.OutputVariableType.TorqueLocal]]
mSeat = None #the shaft and the wheel rigid: one body, no joint
if wheelJoint is not None and 'markers' in wheelJoint: #a joint of a flexible body: the marker of the shaft at the wheel
    mSeat = wheelJoint['markers'][wheelJoint['bodies'].index(bodyShaft)]
    sensors += [mbs.AddSensor(SensorMarker(markerNumber=mSeat, outputVariableType=exu.OutputVariableType.Position,
                                           storeInternal=True))]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the bench and the floor
textureFolder = os.path.join(here, '..', '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'textures', 'OpenGameArt')
(woodFile, concreteFile) = (os.path.join(textureFolder, 'hardwood.jpg'), os.path.join(textureFolder, 'concrete468.jpg'))
zBench = zBase - 0.015 #the top of the bench
(bx0, bx1, by0, by1) = (-0.40, 0.65, -0.45, 0.55)
benchTop = [[bx0, by0, zBench], [bx1, by0, zBench], [bx1, by1, zBench], [bx0, by1, zBench]]
zFloor = zBench - 0.85
floor = [[-3, -3, zFloor], [3, -3, zFloor], [3, 3, zFloor], [-3, 3, zFloor]]
if os.path.isfile(woodFile) and os.path.isfile(concreteFile): #the textured look needs these files
    SC.renderer.AddTexture('wood', graphics.ImageFromFile(woodFile), interpretation=exu.TextureInterpretation.RGB)
    SC.renderer.AddTexture('concrete', graphics.ImageFromFile(concreteFile), interpretation=exu.TextureInterpretation.RGB)
    groundGraphics = [graphics.Quad(benchTop, texture='wood', textureTiles=[2, 2]),
                      graphics.Quad(floor, texture='concrete', textureTiles=[6, 6])]
else:
    groundGraphics = [graphics.Quad(benchTop, color=[0.62, 0.45, 0.30, 1]), graphics.Quad(floor, color=[0.60, 0.60, 0.58, 1])]
benchColor = [0.45, 0.32, 0.22, 1]
groundGraphics += [graphics.Brick(centerPoint=[0.5*(bx0 + bx1), 0.5*(by0 + by1), zBench - 0.0205],
                                  size=[bx1 - bx0, by1 - by0, 0.039], color=benchColor)] #the top of the bench
for x in (bx0 + 0.04, bx1 - 0.04): #its legs
    for y in (by0 + 0.04, by1 - 0.04):
        groundGraphics += [graphics.Brick(centerPoint=[x, y, 0.5*(zFloor + zBench - 0.04)],
                                          size=[0.06, 0.06, zBench - 0.04 - zFloor], color=benchColor)]
mbs.CreateGround(graphicsDataList=groundGraphics)
mbs.Assemble()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = endTime
simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.storeInternal = True
simulationSettings.solution.file.write = False
simulationSettings.solution.file.writePeriod = 0.005
simulationSettings.solution.sensors.writePeriod = 0.002

v = SC.visualizationSettings
v.general.autoFitScene = False
v.view0.scene.drawWorldBasis = False
v.view0.scene.drawCoordinateSystem = False
v.view0.scene.showMeshEdges = False
v.general.useGradientBackground = True
v.general.backgroundColor = [0.55, 0.60, 0.68, 1]
v.general.backgroundColorBottom = [0.88, 0.90, 0.93, 1]
v.general.showSolverInformation = False
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.connectors.show = False
v.view0.window.renderWindowSize = [1600, 1200]
v.openGL.multiSampling = 4
v.openGL.light0.position = [1, -2, 3, 1]
v.openGL.light0.shadow = 0.35
v.openGL.light0.lightRadius = 0.05
v.openGL.lightModelAmbient = [0.45, 0.45, 0.45, 1]
if showContour: #the deformation of the flexible bodies relative to their frames: the twist of the shafts under the load
    v.contour.outputVariable = exu.OutputVariableType.DisplacementLocal
    v.contour.outputVariableComponent = -1 #the norm
    v.contour.automaticRange = False
    v.contour.minValue = 0.
    v.contour.maxValue = 3e-5
    v.contour.reduceRange = False
v.view0.camera.perspective = 0.5
viewRotation = RotationMatrixX(-0.3*np.pi) @ RotationMatrixZ(-0.2*np.pi) #from the front, above the open housing
v.openGL.advanced.initialModelRotation = viewRotation.T.tolist()
v.openGL.advanced.initialCenterPoint = (viewRotation @ [0.12, 0.06, -0.04]).tolist() #in the coordinates of the view
v.openGL.advanced.initialZoom = 0.36

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the results in the second load step against the state at constant speed without load (0.6 s to 0.95 s): the speeds
#and the torque of the motor against the load; the twist of the output shaft against the torsion of its stepped round
#bar from the middle of the hub of the wheel to the middle of the hub of the brake disc; the tooth force of the
#second stage, the bearing forces of the output shaft against the statics of a shaft in two bearings, the bending of
#the shaft under the wheel against a stepped beam (Timoshenko) simply supported in the middle of the bearings
(speedMotor, speedOutput, angleGear3, angleBrake, forceMotor, forceMesh, forceBearing,
 torqueBearing) = [mbs.GetSensorStoredData(s) for s in sensors[:8]]
positionSeat = mbs.GetSensorStoredData(sensors[8]) if mSeat is not None else None
t = speedMotor[:, 0]
window = (t >= tEvaluate[0]) & (t <= tEvaluate[1])
if not np.any(window): #a shortened run, as in the test of the examples: the last 0.2 s simulated
    window = t >= t[-1] - 0.2
unloaded = (t >= 0.6) & (t <= 0.95)
if not np.any(unloaded): #a shortened run: the start
    unloaded = t <= t[0] + 1e-3
def Change(data):
    """the mean of the columns of the sensor data in the window minus their mean without load"""
    return np.mean(data[window, 1:], axis=0) - np.mean(data[unloaded, 1:], axis=0)
(speedM, speedO) = (np.mean(speedMotor[window, 1]), np.mean(speedOutput[window, 1]))
torqueMotor = -np.mean(forceMotor[window, 1])
torqueLoad = np.mean([LoadTorque(x) for x in t[window]])
twist = np.mean(angleGear3[window, 1] - angleBrake[window, 1])
material = desc.MaterialValues(desc.parts[desc.PartIndex('shaft2')]['material'])
(E, G) = (material['youngsModulus'], material['youngsModulus']/(2*(1 + material['poissonsRatio'])))
segments = ShaftSegments(2)
def Radius(y):
    return next(r for (y0, y1, r) in segments if y0 <= y <= y1)
def Integral(values, y): #the trapezoidal rule
    return np.sum(0.5*(values[1:] + values[:-1])*np.diff(y))
yHub3 = GearHub(3)[0] + 0.5*GearHub(3)[1]               #the middle of the hub of the wheel, the middle of the wheel
yHubDisc = yDisc + 0.006                                #the middle of the hub of the disc
y = np.linspace(yHub3, yHubDisc, 2001)
twistBar = torqueLoad*Integral(1/(G*0.5*np.pi*np.array([Radius(x) for x in y])**4), y)
#the tooth force on the wheel of the second stage, the bearing forces on the housing in global coordinates
toothForce = Change(np.column_stack([t, [ToothForceOfMesh(f, 1) for f in forceMesh[:, 1]]]))
A = np.array(mbs.GetMarkerOutput(mbs.GetObject(oBearing)['markerNumbers'][0],
                                 exu.OutputVariableType.RotationMatrix)).reshape(3, 3) #the joint frame
(force, torque) = (A @ Change(forceBearing), A @ Change(torqueBearing))
(yA, yB, yJ) = (-0.5*wall, lengthInside + 0.5*wall, bearingJoint['point'][1]) #the bearings, the point of the joint
#F_A + F_B = force and (yA - yJ) e_y x F_A + (yB - yJ) e_y x F_B = torque, in x and z
solve = np.linalg.inv([[1, 1], [yA - yJ, yB - yJ]])
(fAx, fBx) = solve @ [force[0], -torque[2]]
(fAz, fBz) = solve @ [force[2], torque[0]]
(bearingA, bearingB) = (np.hypot(fAx, fAz), np.hypot(fBx, fBz))
toothNorm = np.linalg.norm(toothForce)
L = yB - yA
#the stepped beam: the bending moment and the shear force of the tooth force at the wheel, the deflection at the wheel
#by the principle of virtual work with the unit load there (bending and shear, shear coefficient 0.9 of a round bar)
y = np.linspace(yA, yB, 4001)
r = np.array([Radius(x) for x in y])
moment = np.where(y <= yHub3, (yB - yHub3)/L*(y - yA), (yHub3 - yA)/L*(yB - y)) #of a unit load
shear = np.where(y <= yHub3, (yB - yHub3)/L, (yHub3 - yA)/L)
bendingBeam = toothNorm*Integral(moment**2/(E*0.25*np.pi*r**4) + shear**2/(0.9*G*np.pi*r**2), y)
bending = np.linalg.norm(Change(positionSeat)[[0, 2]]) if mSeat is not None else 0.

exu.Print('computation time', round(time.time() - timer, 1), 's; mean values from', round(t[window][0], 3), 'to',
          round(t[window][-1], 3), 's:')
exu.Print('motor', round(speedM*60/(2*np.pi), 1), 'rpm, output', round(speedO*60/(2*np.pi), 2), 'rpm: ratio',
          round(speedM/speedO, 4) if speedO != 0 else '-', '(' + str(ratio), 'expected)')
exu.Print('torque of the motor', round(torqueMotor, 3), 'Nm; load torque / ratio', round(torqueLoad/ratio, 3), 'Nm')
exu.Print('twist of the output shaft under', round(torqueLoad, 2), 'Nm:', round(1e3*twist, 3),
          'mrad; a stepped round bar', round(1e3*twistBar, 3), 'mrad (0 for a rigid shaft)')
exu.Print('tooth force on the output wheel', np.round(toothForce, 1), 'N (tangential: load torque / pitch radius',
          round(torqueLoad/gears[3].pitchRadius, 1), 'N), magnitude', round(toothNorm, 1), 'N')
exu.Print('bearing forces of the output shaft', round(bearingA, 1), 'N and', round(bearingB, 1), 'N, sum',
          np.round(force, 1), 'N; statics', round(toothNorm*(yB - yHub3)/L, 1), 'N and',
          round(toothNorm*(yHub3 - yA)/L, 1), 'N')
exu.Print('bending of the output shaft under the wheel', round(1e6*bending, 2), 'um; a stepped beam in two bearings',
          round(1e6*bendingBeam, 2), 'um (0 for a rigid shaft)')

if plotResults:
    import matplotlib.pyplot as plt
    (figure, axes) = plt.subplots(4, 1, sharex=True, figsize=(8, 10))
    axes[0].plot(t, speedMotor[:, 1]*60/(2*np.pi), label='motor')
    axes[0].plot(t, ratio*speedOutput[:, 1]*60/(2*np.pi), '--', label='output x ' + str(ratio))
    axes[0].plot(t, [MotorProfile(x)[1]*60/(2*np.pi) for x in t], ':', label='speed profile')
    axes[0].set_ylabel('speed (rpm)')
    axes[1].plot(t, -forceMotor[:, 1], label='motor')
    axes[1].plot(t, [LoadTorque(x)/ratio for x in t], '--', label='load / ' + str(ratio))
    axes[1].set_ylabel('torque (Nm)')
    axes[2].plot(t, 1e3*(angleGear3[:, 1] - angleBrake[:, 1]), label='output shaft, simulated')
    axes[2].plot(t, [1e3*twistBar/torqueLoad*LoadTorque(x) if torqueLoad != 0 else 0 for x in t], '--',
                 label='stepped round bar')
    axes[2].set_ylabel('twist (mrad)')
    if mSeat is not None: #the bending of the flexible output shaft under the wheel, from its position without load
        reference = np.mean(positionSeat[unloaded, 1:], axis=0)
        axes[3].plot(t, 1e6*np.linalg.norm((positionSeat[:, 1:] - reference)[:, [0, 2]], axis=1),
                     label='output shaft under the wheel, simulated')
        axes[3].plot(t, [1e6*bendingBeam/toothNorm*np.linalg.norm(ToothForceOfMesh(f, 1)) if toothNorm != 0 else 0
                         for f in forceMesh[:, 1]], '--', label='stepped beam')
    axes[3].set_ylabel('bending (um)')
    axes[3].set_xlabel('time (s)')
    for a in axes:
        a.grid(True)
        if a.get_legend_handles_labels()[0]:
            a.legend()
    figure.tight_layout()
    plt.show()

mbs.SolutionViewer()
