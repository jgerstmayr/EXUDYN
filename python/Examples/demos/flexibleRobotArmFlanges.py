#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A lightweight robot arm of three axes with two flexible links: hollow cast-aluminium tubes with end flanges,
#           fillets, chamfers and bolt holes, built with netgen.occ and meshed with TET10 elements. Each link is an
#           ObjectFFRFreducedOrder with the interface modes FlexibleIE (Hurty-Craig-Bampton modes whose flange faces
#           deform with polynomial fields); its flanges are joined to the rigid joint housings by ObjectJointInterface on
#           MarkerSuperElementInterface markers at the named flange faces. The joints follow a pick-and-place motion,
#           prescribed by ObjectJointGeneric with offset user functions, with a payload of 2 kg at the tool and gravity.
#           For comparison the same arm is built with rigid flange faces (RBE2 modes and MarkerSuperElementRigid); the
#           console prints the static sag of the tool against the rigid-link kinematics and the first eigenfrequency of
#           both, and the deflection of the tool during and after the motion of the flexible arm.
#           Needs NGsolve (pip install ngsolve); the floor texture is concrete516.png of OpenGameArt (CC0) from the
#           CommonData repository beside the Exudyn repository; without it the floor is drawn in a concrete color.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import time
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection, HCBframe
import numpy as np

try:
    import netgen.occ as occ
    from ngsolve import Mesh
except ImportError:
    raise ImportError('flexibleRobotArmFlanges.py needs NGsolve for the geometry and the mesh of the links: pip install ngsolve')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the parameters: lengths in m, the links along their local x axis between their flange faces
compareRigidInterfaces = True  #False: only the arm with the flexible flange interfaces
(lengthUpperArm, lengthForearm) = (0.40, 0.35)
(radiusTube, wallTube) = (0.040, 0.004)       #tube of 80 mm diameter, 4 mm wall
(radiusFlange, thicknessFlange) = (0.060, 0.010)
meshSize = 0.016            #maxh of netgen; the wall, fillets and bolt holes refine it
nEigenModes = 10            #per link
fields = 2                  #the degree of the polynomial fields of the flange faces (FlexibleIE)
aluminium = MaterialSolidBasic(density=2700, youngsModulus=7.0e10, poissonsRatio=0.33) #cast aluminium

zPedestal = 0.42            #top of the pedestal on the floor
heightShoulder = 0.19       #shoulder axis above the pedestal
radiusHousing = 0.065       #joint housings of 130 mm diameter, their axes along y of the arm
widthHousing = 0.135        #each half of a joint along its axis: the fixed part and the rotating hub
distanceBoss = 0.075        #from a joint axis to the flange face on its boss
(yUpperArm, yForearm) = (widthHousing, 0.)  #the planes of the links: the upper arm beside the forearm
distanceWrist = 0.065       #from the wrist axis to the face of its boss
massPayload = 2.0
toolPoint = [0.17, 0, 0]    #the center of the payload in the frame of the wrist
g = [0, 0, -9.81]

#the pick-and-place motion: the joint angles of the pick and the place pose, the lift in between
qPick = np.array([-0.8, -0.5, 1.9])    #base, shoulder (negative: the upper arm up), elbow
qPlace = np.array([0.8, -0.5, 1.9])
qLift = np.array([0, -0.2, -0.35])      #added in the middle of the motion: the tool lifts
(tStart, tMove, endTime) = (0.1, 2.0, 3.0)
stepSize = 0.002

def JointAngles(t):
    """the joint angles and their rates at time t: quintic from the pick to the place pose, the lift a bump
    64 s^3 (1-s)^3 with zero slope and curvature at both ends"""
    s = min(max((t - tStart)/tMove, 0), 1)
    (blend, blend_s) = (10*s**3 - 15*s**4 + 6*s**5, 30*s**2 - 60*s**3 + 30*s**4)
    (bump, bump_s) = (64*s**3*(1 - s)**3, 192*s**2*(1 - s)**3 - 192*s**3*(1 - s)**2)
    q = qPick + (qPlace - qPick)*blend + qLift*bump
    q_t = ((qPlace - qPick)*blend_s + qLift*bump_s)/tMove if 0 < s < 1 else np.zeros(3)
    return (q, q_t)

def Kinematics(q):
    """the frames (4x4) of the rigid-link arm at the joint angles q: turret, shoulder hub, upper arm (mesh frame at
    flange A), elbow housing, elbow hub, forearm, wrist"""
    turret = HTtranslate([0, 0, zPedestal]) @ HTrotateZ(q[0])
    shoulder = turret @ HTtranslate([0, 0, heightShoulder]) @ HTrotateY(q[1])
    upperArm = shoulder @ HTtranslate([distanceBoss, yUpperArm, 0])
    elbow = shoulder @ HTtranslate([2*distanceBoss + lengthUpperArm, 0, 0])
    elbowHub = elbow @ HTrotateY(q[2])
    forearm = elbowHub @ HTtranslate([distanceBoss, yForearm, 0])
    wrist = elbowHub @ HTtranslate([distanceBoss + lengthForearm + distanceWrist, 0, 0])
    return {'turret':turret, 'shoulder':shoulder, 'upperArm':upperArm, 'elbow':elbow, 'elbowHub':elbowHub,
            'forearm':forearm, 'wrist':wrist}

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the links: OCC geometry, TET10 mesh, the flange faces named flangeA (x = 0) and flangeB (x = length)
def LinkMesh(length):
    """the NGsolve mesh of a link of the length between its flange faces: tube and flanges with fillets, chamfers and
    bolt holes, along x"""
    def CylinderX(x0, radius, height, y=0, z=0):
        return occ.Cylinder(occ.Axes(p=(x0, y, z), n=occ.X, h=occ.Y), radius, height)
    body = CylinderX(0, radiusTube, length) + CylinderX(0, radiusFlange, thicknessFlange) + CylinderX(length - thicknessFlange, radiusFlange, thicknessFlange)
    def Circles(radius, xList): #the circular edges of the radius at the positions xList
        return [e for e in body.edges if abs(e.Properties()[0] - 2*np.pi*radius) < 1e-6 and min(abs(e.center.x - x) for x in xList) < 1e-6]
    body = body.MakeFillet(Circles(radiusTube, [thicknessFlange, length - thicknessFlange]), 0.008)
    body = body.MakeChamfer(Circles(radiusFlange, [0, thicknessFlange, length - thicknessFlange, length]), 0.0015)
    body = body - CylinderX(-0.01, radiusTube - wallTube, length + 0.02)
    for i in range(6): #six bolt holes of 6.6 mm in each flange
        phi = 2*np.pi*(i + 0.5)/6
        for x0 in [-0.01, length - thicknessFlange - 0.002]:
            body = body - CylinderX(x0, 0.0033, thicknessFlange + 0.012, 0.05*np.cos(phi), 0.05*np.sin(phi))
    for face in body.faces:
        if abs(face.center.x) < 1e-9:
            face.name = 'flangeA'
        elif abs(face.center.x - length) < 1e-9:
            face.name = 'flangeB'
    return Mesh(occ.OCCGeometry(body).GenerateMesh(maxh=meshSize, curvaturesafety=1.5))

def LinkFEM(length, flexibleInterfaces):
    """the FEMmodel of a link with the Hurty-Craig-Bampton modes of its two flanges, FlexibleIE with fields or RBE2;
    the frame of the reduced body at flange A; a new mesh for each FEMmodel, as the import makes the mesh of NGsolve
    quadratic"""
    fem = FEMmodel()
    fem.ImportMeshFromNGsolve(LinkMesh(length), material=aluminium, meshOrder=2)
    interfaces = [fem.GetInterface(fem.GetNodeSet(name)) for name in ['flangeA', 'flangeB']]
    if flexibleInterfaces:
        fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection.FlexibleIE,
                                          interfaceFields=fields, frame=HCBframe.firstInterface, backend='ngsolve')
    else:
        fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection.RBE2,
                                          frame=HCBframe.firstInterface, backend='ngsolve')
    return fem

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the graphics of the rigid parts
colorHousing = [0.13, 0.14, 0.16, 1]
colorCap = [0.62, 0.63, 0.65, 1]
colorAluminium = [0.74, 0.76, 0.79, 1]

def HousingGraphics(center, axis, length, radius, color, rounding=0.012):
    """a cylinder with rounded edges, centered at center along axis"""
    n = 6
    contour = [[0, 0]] + [[rounding*(1 - np.sin(a)), radius - rounding*(1 - np.cos(a))] for a in np.linspace(0, 0.5*np.pi, n)]
    contour += [[length - x, r] for (x, r) in reversed(contour[1:])] + [[length, 0]]
    axis = np.array(axis)/np.linalg.norm(axis)
    return graphics.SolidOfRevolution(pAxis=np.array(center) - 0.5*length*axis, vAxis=axis, contour=contour, color=color,
                                      nTiles=48, smoothContour=True, smoothingAngle=0.4)

def BossGraphics(y, xFace, direction=1):
    """the boss of a housing from its axis to the flange face at xFace along direction (+-x), with six bolt heads
    behind the flange of the link"""
    gList = [graphics.Cylinder(pAxis=[0, y, 0], vAxis=[direction*xFace, 0, 0], radius=radiusFlange, color=colorCap, nTiles=48)]
    for i in range(6):
        phi = 2*np.pi*(i + 0.5)/6
        gList += [graphics.Cylinder(pAxis=[direction*(xFace + thicknessFlange), y + 0.05*np.cos(phi), 0.05*np.sin(phi)],
                                    vAxis=[direction*0.005, 0, 0], radius=0.0055, color=colorHousing, nTiles=6)]
    return gList

def AddHousing(mbs, name, frame, inertia, graphicsList):
    return mbs.CreateRigidBody(name=name, referenceHT=frame, inertia=inertia, gravity=g, graphicsDataList=graphicsList)

def CylinderInertia(mass, length, radius, axis, com=[0, 0, 0]):
    return InertiaCylinder(density=mass/(np.pi*radius**2*length), length=length, outerRadius=radius, axis=axis).Translated(com)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def RobotModel(SC, flexibleInterfaces):
    """the arm in the pick pose in a new system of SC; returns the system and the items for the evaluation"""
    mbs = SC.AddSystem()
    frames = Kinematics(qPick)

    #the floor, the pedestal with its base plate and flange
    textureFile = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'CommonData_git',
                               'data', 'Exudyn', 'textures', 'OpenGameArt', 'light_tile.jpg')
    floorPoints = [[-3, -3, 0], [3, -3, 0], [3, 3, 0], [-3, 3, 0]]
    if os.path.isfile(textureFile):
        SC.renderer.AddTexture('light_tile', graphics.ImageFromFile(textureFile), interpretation=exu.TextureInterpretation.RGB)
        floor = graphics.Quad(floorPoints, texture='light_tile', textureTiles=[6, 6])
    else: #the textured floor needs concrete516.png of the CommonData repository
        floor = graphics.Quad(floorPoints, color=[0.55, 0.54, 0.50, 1])
    groundList = [floor,
                  graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[0, 0, 0.02], radius=0.17, color=colorCap, nTiles=64),
                  graphics.Cylinder(pAxis=[0, 0, 0.02], vAxis=[0, 0, zPedestal - 0.045], radius=0.085, color=[0.35, 0.36, 0.38, 1], nTiles=64),
                  graphics.Cylinder(pAxis=[0, 0, zPedestal - 0.025], vAxis=[0, 0, 0.025], radius=0.11, color=colorCap, nTiles=64)]
    for (q, color) in [(qPick, [0.25, 0.32, 0.45, 1]), (qPlace, [0.45, 0.30, 0.22, 1])]: #the stands of the pick and the place pose
        p = Kinematics(q)['wrist'] @ np.array(toolPoint + [1])
        groundList += [graphics.Brick(centerPoint=[p[0], p[1], 0.5*(p[2] - 0.05)], size=[0.16, 0.16, p[2] - 0.05], color=color, roundness=0.05)]
    ground = mbs.CreateGround(graphicsDataList=groundList)

    #the rigid bodies: turret with the fixed half of the shoulder, shoulder hub, elbow housing, elbow hub, wrist with tool and payload
    turret = AddHousing(mbs, 'turret', frames['turret'], CylinderInertia(6., 0.2, 0.07, 2, [0, 0, 0.1]),
                        [graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[0, 0, 0.03], radius=0.1, color=colorCap, nTiles=64),
                         HousingGraphics([0, 0, 0.09], [0, 0, 1], 0.12, 0.07, colorHousing),
                         HousingGraphics([0, 0, heightShoulder], [0, 1, 0], widthHousing, radiusHousing, colorHousing)])
    shoulder = AddHousing(mbs, 'shoulder', frames['shoulder'], CylinderInertia(1.5, widthHousing, radiusHousing, 1, [0, yUpperArm, 0]),
                          [HousingGraphics([0, yUpperArm, 0], [0, 1, 0], widthHousing, radiusHousing, colorCap)] + BossGraphics(yUpperArm, distanceBoss))
    elbow = AddHousing(mbs, 'elbow', frames['elbow'], CylinderInertia(2.5, widthHousing, radiusHousing, 1, [0, yUpperArm, 0]),
                       [HousingGraphics([0, yUpperArm, 0], [0, 1, 0], widthHousing, radiusHousing, colorHousing)] + BossGraphics(yUpperArm, distanceBoss, -1))
    elbowHub = AddHousing(mbs, 'elbowHub', frames['elbowHub'], CylinderInertia(0.8, widthHousing, radiusHousing, 1),
                          [HousingGraphics([0, 0, 0], [0, 1, 0], widthHousing, radiusHousing, colorCap)] + BossGraphics(yForearm, distanceBoss))
    radiusWrist = 0.055
    wristInertia = (CylinderInertia(1.2, 0.12, radiusWrist, 1) + CylinderInertia(0.6, 0.07, 0.035, 0, [0.095, 0, 0])
                    + CylinderInertia(massPayload, 0.09, 0.03, 0, toolPoint))
    wristList = [HousingGraphics([0, 0, 0], [0, 1, 0], 0.12, radiusWrist, colorHousing),
                 graphics.Cylinder(pAxis=[-distanceWrist, 0, 0], vAxis=[distanceWrist, 0, 0], radius=radiusFlange, color=colorCap, nTiles=48),
                 graphics.Cylinder(pAxis=[radiusWrist - 0.005, 0, 0], vAxis=[0.015, 0, 0], radius=0.0315, color=colorCap, nTiles=48), #tool flange
                 graphics.Brick(centerPoint=[0.095, 0, 0], size=[0.05, 0.10, 0.06], color=[0.2, 0.22, 0.25, 1], roundness=0.2),   #gripper
                 graphics.Brick(centerPoint=[0.16, 0.038, 0], size=[0.08, 0.012, 0.03], color=colorCap),                             #fingers
                 graphics.Brick(centerPoint=[0.16, -0.038, 0], size=[0.08, 0.012, 0.03], color=colorCap),
                 graphics.Cylinder(pAxis=[toolPoint[0] - 0.045, 0, 0], vAxis=[0.09, 0, 0], radius=0.03, color=[0.75, 0.45, 0.15, 1], nTiles=48)] #payload
    wrist = AddHousing(mbs, 'wrist', frames['wrist'], wristInertia, wristList)

    #the joints, driven by offsets of the rotation about their z axes: base about z, shoulder and elbow about y of the
    #arm; the offsets are zero until mbs.variables['moving'] is set, in the static solver, whose time is the load factor
    mbs.variables['moving'] = False
    def JointDrive(bodies, jointFrame, index):
        def UFoffset(mbs, t, itemNumber, parameters):
            return [0, 0, 0, 0, 0, JointAngles(t)[0][index] - qPick[index] if mbs.variables['moving'] else 0]
        def UFoffset_t(mbs, t, itemNumber, parameters):
            return [0, 0, 0, 0, 0, JointAngles(t)[1][index] if mbs.variables['moving'] else 0]
        markers = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(InverseHT(frame) @ jointFrame)))
                   for (body, frame) in bodies]
        mbs.AddObject(ObjectJointGeneric(markerNumbers=markers, constrainedAxes=[1]*6, offsetUserFunction=UFoffset,
                                         offsetUserFunction_t=UFoffset_t, visualization=VObjectJointGeneric(show=False)))
    zToY = HTrotateX(-0.5*np.pi)
    JointDrive([(ground, np.eye(4)), (turret, frames['turret'])], frames['turret'], 0)
    JointDrive([(turret, frames['turret']), (shoulder, frames['shoulder'])], frames['shoulder'] @ zToY, 1)
    JointDrive([(elbow, frames['elbow']), (elbowHub, frames['elbowHub'])], frames['elbowHub'] @ zToY, 2)

    #the links, each joined at flange A to the hub and at flange B to the next housing
    links = {}
    for (name, length, hubs) in [('upperArm', lengthUpperArm, [(shoulder, 'shoulder'), (elbow, 'elbow')]),
                                 ('forearm', lengthForearm, [(elbowHub, 'elbowHub'), (wrist, 'wrist')])]:
        fem = LinkFEM(length, flexibleInterfaces)
        body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, positionRef=HT2translation(frames[name]),
                                                                              rotationMatrixRef=HT2rotationMatrix(frames[name]),
                                                                              gravity=g, color=colorAluminium,
                                                                              stiffnessProportionalDamping=1e-4)
        oLink = body['oFFRFreducedOrder']
        for (flange, (hub, hubName)) in zip(['flangeA', 'flangeB'], hubs):
            nodes = fem.GetNodeSet(flange)
            weights = fem.GetNodeWeightsFromSurfaceAreas(nodes)
            if flexibleInterfaces:
                interface = fem.GetInterface(nodes, weights, fields)
                mLink = mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=oLink, meshNodeNumbers=interface['nodes'],
                                                                  weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                                                                  interfaceFieldCoefficients=interface['coefficients'],
                                                                  interfaceAxes=interface['axes'], interfaceLength=interface['length']))
            else:
                mLink = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oLink, meshNodeNumbers=nodes, weightingFactors=weights))
            faceFrame = frames[name] @ HTtranslate(weights @ fem.GetNodePositionsAsArray()[nodes]) #at the weighted center of the face, as the marker
            mHub = mbs.AddMarker(MarkerBodyRigid(bodyNumber=hub, localHT=exu.HT(InverseHT(frames[hubName]) @ faceFrame)))
            mbs.AddObject(ObjectJointInterface(markerNumbers=[mHub, mLink], visualization=VObjectJointInterface(show=False)))
        links[name] = (oLink, fem)

    sTool = mbs.AddSensor(SensorBody(bodyNumber=wrist, localPosition=toolPoint, outputVariableType=exu.OutputVariableType.Position,
                                     storeInternal=True))
    mbs.Assemble()
    return (mbs, sTool, links)

def ToolPointRigid(t):
    """the tool point of the rigid-link arm at time t"""
    return (Kinematics(JointAngles(t)[0])['wrist'] @ np.array(toolPoint + [1]))[0:3]

def StaticSagAndFrequency(mbs, sTool):
    """the static equilibrium in the pick pose, which becomes the initial state; the sag of the tool against the
    rigid-link arm and the lowest eigenfrequency of the arm with the joints locked"""
    mbs.SolveStatic(settings)
    mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(), configuration=exu.ConfigurationType.Initial)
    sag = np.linalg.norm(mbs.GetSensorValues(sTool) - ToolPointRigid(0))
    [eigenValues, _] = mbs.ComputeODE2Eigenvalues()
    frequencies = np.sqrt(np.abs(eigenValues))/(2*np.pi)
    return (sag, frequencies[frequencies > 1][0])

def PickAndPlace(mbs, sTool):
    """the motion from the initial state; the largest deflection of the tool against the rigid-link arm, and the
    largest change of the deflection in the rest after the motion, the vibration that the stop leaves"""
    mbs.variables['moving'] = True
    mbs.SolveDynamic(settings)
    data = mbs.GetSensorStoredData(sTool)
    deflection = np.array([row[1:4] - ToolPointRigid(row[0]) for row in data])
    rest = data[:, 0] >= tStart + tMove
    vibration = np.linalg.norm(deflection[rest] - deflection[-1], axis=1)
    return (np.max(np.linalg.norm(deflection, axis=1)), np.max(vibration))

settings = exu.SimulationSettings()
settings.timeIntegration.endTime = endTime
settings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
settings.timeIntegration.verboseMode = 1
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.solution.file.write = False
settings.solution.storeInternal = True
settings.solution.file.writePeriod = 0.02
settings.solution.sensors.writePeriod = stepSize
results = {}

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the comparison: the arm with rigid flange faces
if compareRigidInterfaces:
    timer = time.time()
    SCrigid = exu.SystemContainer()
    (mbsRigid, sToolRigid, _) = RobotModel(SCrigid, flexibleInterfaces=False)
    results['rigid flange faces (RBE2)'] = StaticSagAndFrequency(mbsRigid, sToolRigid) + PickAndPlace(mbsRigid, sToolRigid)
    exu.Print('the arm with rigid flange faces: %.1f s' % (time.time() - timer))

#the arm with the flexible flange interfaces, shown in the render window while it computes
timer = time.time()
SC = exu.SystemContainer()
(mbs, sTool, links) = RobotModel(SC, flexibleInterfaces=True)
for (name, (oLink, fem)) in links.items():
    exu.Print('%s: %d TET10 elements, %d nodes, %d modes, the first fixed-interface eigenfrequency %.0f Hz'
              % (name, len(fem.elements[0]['Tet10']), fem.NumberOfNodes(), fem.modeBasis['matrix'].shape[1], fem.GetEigenFrequenciesHz()[0]))

v = SC.visualizationSettings
v.general.autoFitScene = False
v.general.showSolverInformation = False
v.view0.scene.drawWorldBasis = False
v.view0.window.renderWindowSize = [1280, 800]
viewRotation = RotationMatrixZ(-1.9) @ RotationMatrixX(0.5*np.pi - 0.45) #z up, seen from the front, slightly from above
v.openGL.advanced.initialModelRotation = viewRotation
v.openGL.advanced.initialCenterPoint = viewRotation.T @ [0.25, 0, 0.55] #the center point in the rotated frame of the view
v.openGL.advanced.initialZoom = 0.7
v.openGL.light0.position = [2, -3, 5, 0]
v.openGL.light0.shadow = 0.25
v.openGL.lightModelAmbient = [0.45, 0.45, 0.45, 1]
v.openGL.multiSampling = 4
v.view0.scene.showMeshEdges = False
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.sensors.show = False
v.connectors.show = False
v.raytracer.numberOfThreads = 8

SC.renderer.Start()
SC.renderer.DoIdleTasks(waitSeconds=1)
results['flexible flanges (FlexibleIE)'] = StaticSagAndFrequency(mbs, sTool) + PickAndPlace(mbs, sTool)
SC.renderer.DoIdleTasks(waitSeconds=1)
SC.renderer.Stop()
exu.Print('the arm with flexible flange interfaces: %.1f s' % (time.time() - timer))

#the tool against the rigid-link arm: the static sag in the pick pose, the largest deflection during the motion and
#the vibration after the stop; the lowest eigenfrequency of the arm with the joints locked in the pick pose
for (name, (sag, frequency, deflection, vibration)) in results.items():
    exu.Print('%-30s static sag %.3f mm, deflection during the motion up to %.3f mm, vibration after the stop %.4f mm, '
              'first eigenfrequency %.1f Hz' % (name + ':', 1000*sag, 1000*deflection, 1000*vibration, frequency))

mbs.SolutionViewer()
