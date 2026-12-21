#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A drive train from a CAD assembly with exudyn.geometry: an electric motor, an elastic coupling, a
#           two-stage spur gearbox (ratio 9) with its cover taken off and a brake disc on a long output shaft, built
#           in the script, written as STEP and read back as a CAD file would be. ContactPairs finds where the parts
#           touch and suggests the couplings, with the switches 'machine' for rotating shafts in bearings drawn
#           with equal radii; the model description (driveTrainFromCAD.json beside this file) says which parts are
#           fixed, rigid or flexible, the couplings that differ from the suggestion (the gears shrink-fitted on their
#           shafts) and the faces where the drive, the gear meshes and the brake act. The GeometryViewer opens with
#           it: choose the body types of the parts (rigid, ground, ffrf, fem), their materials and the roles of the
#           faces in the tree of the parts, save it with 'save...' and close the dialog; CreateMultibodyModel then builds the
#           model of the description and the script simulates it. The shipped description has the coupling as
#           nonlinear finite elements of an elastomer ('fem') and the output shaft as a reduced flexible body
#           ('ffrf'). The motor runs up to 1500 rpm, then the brake is applied; the gear meshes are coordinate
#           connectors between the rotations of the gears, the motor a speed controller and the brake a torque, all
#           attached to named faces through the markers of the model, so they hold whatever body type a part has.
#           The console prints the speed ratio and the twist of the output shaft under the brake torque against the
#           torsion of a round bar. The bench and the floor are drawn with the textures hardwood.jpg and
#           concrete468.jpg of OpenGameArt (CC0) from the CommonData repository beside the Exudyn repository, in
#           plain colors without them. Needs netgen.occ (pip install netgen-mesher) and, for the dialog, a Qt
#           binding (pip install PySide6-Essentials); without a dialog the description of the file is used.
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
here = os.path.dirname(os.path.abspath(__file__))
descriptionFile = os.path.join(here, 'driveTrainFromCAD.json')
timer = time.time()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the parameters, in m; the shafts along y, z up
(module, nTeeth, width) = (0.003, [14, 42, 14, 42], 0.02) #two stages 14:42, ratio 9
(rShaft, rBush, wall, lengthInside) = (0.008, 0.014, 0.012, 0.16)
gears = [InvoluteGear(module=module, nTeeth=n, backlash=0.0002, maxSteps=24) for n in nTeeth]
distance = gears[0].pitchRadius + gears[1].pitchRadius #of the shafts
xShaft = [0., distance, 2*distance] #input, intermediate, output shaft
gearPlaces = [(0, 0.03), (1, 0.03), (1, 0.10), (2, 0.10)] #the shaft and the y of each gear
zBase = -0.10                  #the top of the base plate
yCoupling = -0.06              #the elastic coupling from yCoupling - 0.012 to yCoupling
yDisc = lengthInside + wall + 0.10 #the brake disc
(rpmMotor, torqueBrake) = (1500, 20.) #the speed of the motor, the brake torque at the output in Nm
(endTime, stepSize) = (2., 5e-4)
yAxis = [0, 1, 0]


def DriveTrain():
    """the parts of the drive train as an assembly, the faces of the drive, the gear meshes and the brake named"""
    parts = []
    def Part(g, name):
        g.Solids().Name(name)
        g.name = name
        parts.append(g)
        return g
    Part(eg.Box([-0.10, -0.21, zBase - 0.015], [2*distance + 0.12, 0.34, zBase]), 'baseplate')
    #the lower half of the housing, split in the plane of the shafts
    (x0, x1) = (-0.045, 2*distance + 0.085)
    housing = (eg.Box([x0, -wall, zBase + 0.01], [x1, lengthInside + wall, 0.])
               + eg.Box([x0 - 0.012, -wall - 0.008, -0.012], [x1 + 0.012, lengthInside + wall + 0.008, 0.]) #the flange
               + eg.Box([x0 - 0.015, -wall - 0.015, zBase], [x1 + 0.015, lengthInside + wall + 0.015, zBase + 0.01]))
    housing = housing - eg.Box([x0 + 0.01, 0., zBase + 0.02], [x1 - 0.01, lengthInside, 0.01])
    for x in xShaft:
        housing = housing - eg.Cylinder([x, -wall - 0.01, 0], yAxis, rBush, lengthInside + 2*wall + 0.02)
    Part(housing, 'housing')
    #the bearings, drawn as bushes with the radius of the shaft, as CAD models draw bearings
    for (k, x) in enumerate(xShaft):
        for (j, y0) in enumerate([-wall, lengthInside]):
            Part(eg.Cylinder([x, y0, 0], yAxis, rBush, wall) - eg.Cylinder([x, y0, 0], yAxis, rShaft, wall),
                 'bearing%d%d' % (k, j))
    #the motor with cooling fins and feet, its shaft through it with the flange of the coupling
    (y0, y1, rMotor) = (-0.185, -0.085, 0.045)
    motor = eg.Cylinder([0, y0, 0], yAxis, rMotor, y1 - y0) + eg.Box([-0.035, y0 + 0.01, zBase], [0.035, y1 - 0.01, -0.02])
    for k in range(5):
        motor = motor + eg.Cylinder([0, y0 + 0.015 + 0.018*k, 0], yAxis, rMotor + 0.006, 0.006)
    Part(motor - eg.Cylinder([0, y0, 0], yAxis, rShaft, y1 - y0), 'motor')
    motorShaft = Part(eg.Cylinder([0, y0 - 0.012, 0], yAxis, rShaft, yCoupling - 0.016 - (y0 - 0.012))
                      + eg.Cylinder([0, yCoupling - 0.020, 0], yAxis, 0.03, 0.008), 'motorShaft')
    motorShaft.Faces(normal=[0, -1, 0], extreme='min y').Expect(1).Name('motorEnd')
    Part(eg.Cylinder([0, yCoupling - 0.012, 0], yAxis, 0.03, 0.012), 'coupling')
    #the shafts: the input shaft with the flange of the coupling, the output shaft reaching out to the brake disc
    ends = [(yCoupling, lengthInside + wall + 0.002), (-wall - 0.002, lengthInside + wall + 0.002),
            (-wall - 0.002, yDisc + 0.026)]
    for (k, (ya, yb)) in enumerate(ends):
        shaft = eg.Cylinder([xShaft[k], ya, 0], yAxis, rShaft, yb - ya)
        if k == 0:
            shaft = shaft + eg.Cylinder([0, yCoupling, 0], yAxis, 0.03, 0.008)
        Part(shaft, 'shaft%d' % k)
    #the gears; the wheels turned by half a tooth to mesh with the pinions
    for (g, (k, y)) in enumerate(gearPlaces):
        rotation = 0. if g in (0, 2) else np.pi/nTeeth[g]
        (c, s) = (np.cos(rotation), np.sin(rotation))
        profile = [[c*p[0] - s*p[1], s*p[0] + c*p[1]] for p in gears[g].GenerateGear()]
        gear = Part(eg.ExtrudePolygon(profile, width, origin=[xShaft[k], y, 0], normal=yAxis, xAxis=[1, 0, 0])
                    - eg.Cylinder([xShaft[k], y, 0], yAxis, rShaft, width), 'gear%d' % g)
        gear.Faces(normal=yAxis).Expect(1).Name('gear%dSide' % g)
    #the brake disc with its hub, and the caliper
    disc = Part(eg.Cylinder([2*distance, yDisc, 0], yAxis, 0.065, 0.012)
                + eg.Cylinder([2*distance, yDisc - 0.014, 0], yAxis, 0.02, 0.04)
                - eg.Cylinder([2*distance, yDisc - 0.014, 0], yAxis, rShaft, 0.04), 'brakeDisc')
    disc.Faces(normal=yAxis, radius=None, surfaceType='plane', extreme='max y').Expect(1).Name('brakeHub')
    Part(eg.Box([2*distance - 0.025, yDisc - 0.012, zBase], [2*distance + 0.025, yDisc + 0.024, -0.05])
         - eg.Box([2*distance - 0.03, yDisc - 0.003, -0.075], [2*distance + 0.03, yDisc + 0.015, -0.04]), 'caliper')
    return eg.Assembly(parts, name='driveTrain')


def DefaultDescription(geo):
    """the description shipped as driveTrainFromCAD.json: the parts of steel, the frame fixed, the gears
    shrink-fitted, a coupling of finite elements of an elastomer (a material added to the standard ones), the output
    shaft a reduced flexible body, the faces of the loads named"""
    desc = eg.ModelDescription(geo, parts='solids', pairOptions={'clearance': 2e-4, 'couplings': 'machine'})
    for name in ['baseplate', 'housing', 'bearing*', 'motor', 'caliper']:
        desc.SetPart(name, bodyType='ground')
    desc.SetPart('baseplate', color=[0.30, 0.32, 0.35])
    desc.SetPart('housing', color=[0.25, 0.40, 0.55])
    desc.SetPart('motor', color=[0.20, 0.35, 0.60])
    desc.SetPart('caliper', color=[0.75, 0.15, 0.12])
    desc.SetPart('bearing*', color=[0.80, 0.65, 0.30])
    desc.SetPart('*haft*', color=[0.72, 0.74, 0.76])
    desc.SetPart('gear*', color=[0.62, 0.64, 0.68])
    desc.SetPart('brakeDisc', color=[0.50, 0.50, 0.52])
    desc.AddMaterial('elastomer', density=1200., youngsModulus=5e7, poissonsRatio=0.45)
    desc.SetPart('coupling', bodyType='fem', material='elastomer', color=[0.15, 0.15, 0.15],
                 options={'maxMeshSize': 0.015})
    desc.SetPart('shaft2', bodyType='ffrf', options={'nModes': 6, 'maxMeshSize': 0.01})
    #'machine' makes a hub on a shaft without a key rotate; the gears and the disc are shrink-fitted
    for (hub, shaft) in [('gear0', 'shaft0'), ('gear1', 'shaft1'), ('gear2', 'shaft1'), ('gear3', 'shaft2'),
                         ('brakeDisc', 'shaft2')]:
        desc.SetCoupling('tie', parts=[hub, shaft])
    for name in loadFaces:
        desc.SetFace(geo.Faces(name=name).Expect(1), role='load')
    return desc


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the CAD file: written and read back
stepFile = OutputFilePath('solution/driveTrainFromCAD.step')
DriveTrain().SaveSTEP(stepFile)
geo = eg.ImportSTEP(stepFile)
print(geo.Describe(maxLines=8))

#the faces of the drive, the gear meshes and the brake, named in the CAD geometry
loadFaces = ['motorEnd', 'gear0Side', 'gear1Side', 'gear2Side', 'gear3Side', 'brakeHub']
if os.path.isfile(descriptionFile):
    desc = eg.ModelDescription.Load(descriptionFile, geo)
else:
    desc = DefaultDescription(geo)
    desc.Save(descriptionFile)
if showDialog: #choose the body types and the interfaces; 'save...' writes the file, close to simulate
    desc = eg.GeometryViewer(geo, description=desc, fileName=descriptionFile,
                             title='driveTrainFromCAD: body types and faces; close to simulate').description
loadFaceIds = [geo.Faces(name=name).Expect(1).Ids()[0] for name in loadFaces]
for f in loadFaceIds: #the loads need a marker: a face without a role becomes a load face
    if not desc.faces.get(f, {}).get('role'):
        desc.SetFace(f, role='load')
print(desc.BodiesText())
print('geometry and description after', round(time.time() - timer, 1), 's')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the multibody model of the description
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
(mMotor, mGear0, mGear1, mGear2, mGear3, mBrake) = [Rotation(f) for f in loadFaceIds]

#the gear meshes: the rotations coupled with the ratio of each stage, external gears turning against each other; the
#mesh stiffness about 1.2e5 Nm/rad from the stiffness of a tooth pair of 14 N/(mm um) along the width
for (m0, m1, g0, g1) in [(mGear0, mGear1, 0, 1), (mGear2, mGear3, 2, 3)]:
    ratio = nTeeth[g1]/nTeeth[g0]
    kMesh = 1.4e10*width*gears[g1].pitchRadius**2
    mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[m0, m1], factor0=-1/ratio, factor1=1,
                  stiffness=kMesh, damping=1e-4*kMesh, visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))

#the motor: a speed controller (PD on the angle) running up to rpmMotor in 0.5 s
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
oMotor = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGroundCoordinate, mMotor],
                       stiffness=400., damping=4., visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))
omegaMotor = rpmMotor*2*np.pi/60
def PreStepUserFunction(mbs, t):
    tRun = 0.5
    (angle, speed) = ((0.5*t**2/tRun, t/tRun) if t < tRun else (t - 0.5*tRun, 1.))
    mbs.SetObjectParameter(oMotor, 'offset', omegaMotor*angle)
    mbs.SetObjectParameter(oMotor, 'velocityOffset', omegaMotor*speed)
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#the brake: a torque against the rotation of the disc, applied from 1 s to 1.3 s
def BrakeTorque(mbs, t, loadVector):
    return [0, -torqueBrake*min(max((t - 1.)/0.3, 0.), 1.), 0]
mbs.AddLoad(LoadTorqueVector(markerNumber=markers[desc.FaceName(loadFaceIds[-1])], loadVector=[0, 0, 0],
                             loadVectorUserFunction=BrakeTorque, bodyFixed=False))

#the sensors: the speeds of the motor and of the brake disc, the angles of the output gear and of the brake disc
sensors = [mbs.AddSensor(SensorMarker(markerNumber=m, outputVariableType=output, storeInternal=True))
           for (m, output) in [(mMotor, exu.OutputVariableType.Coordinates_t), (mBrake, exu.OutputVariableType.Coordinates_t),
                               (mGear3, exu.OutputVariableType.Coordinates), (mBrake, exu.OutputVariableType.Coordinates)]]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the bench and the floor
textureFolder = os.path.join(here, '..', '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'textures', 'OpenGameArt')
(woodFile, concreteFile) = (os.path.join(textureFolder, 'hardwood.jpg'), os.path.join(textureFolder, 'concrete468.jpg'))
zBench = zBase - 0.015 #the top of the bench
(bx0, bx1, by0, by1) = (-0.45, 0.65, -0.45, 0.55)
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
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse #the finite elements of the coupling
simulationSettings.timeIntegration.newton.modifiedNewtonInLocalFrame = True #the Jacobian turned with the shafts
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
v.view0.camera.perspective = 0.5
viewRotation = RotationMatrixX(-0.3*np.pi) @ RotationMatrixZ(-0.2*np.pi) #from the front, above the open housing
v.openGL.advanced.initialModelRotation = viewRotation.T.tolist()
v.openGL.advanced.initialCenterPoint = (viewRotation @ [0.11, 0.05, -0.04]).tolist() #in the coordinates of the view
v.openGL.advanced.initialZoom = 0.32

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the results: the speed ratio at the end, the twist of the output shaft under the brake torque
(speedMotor, speedOutput, angleGear3, angleBrake) = [mbs.GetSensorStoredData(s) for s in sensors]
last = speedMotor[:, 0] >= speedMotor[-1, 0] - 0.2 #the mean over the last 0.2 s simulated (shorter in the examples test)
(speedMotor, speedOutput) = (np.mean(speedMotor[last, 1]), np.mean(speedOutput[last, 1]))
twist = np.mean(angleGear3[last, 1] - angleBrake[last, 1])
shaftLength = (yDisc + 0.006) - (gearPlaces[3][1] + 0.5*width) #from the middle of the gear to the middle of the disc
twistBar = torqueBrake*shaftLength/(80.8e9*0.5*np.pi*rShaft**4)
exu.Print('computation time', round(time.time() - timer, 1), 's')
exu.Print('motor', round(speedMotor*60/(2*np.pi), 1), 'rpm, output', round(speedOutput*60/(2*np.pi), 2), 'rpm: ratio',
          round(speedMotor/speedOutput, 4), '(9 expected)')
exu.Print('twist of the output shaft under the brake torque', round(1e3*twist, 3), 'mrad; a round bar of its length',
          round(1e3*twistBar, 3), 'mrad (0 for a rigid shaft)')

mbs.SolutionViewer()
