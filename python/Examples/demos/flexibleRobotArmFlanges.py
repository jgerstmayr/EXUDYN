#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A lightweight six-axis robot arm with two flexible plastic links: hollow tubes with end flanges, fillets,
#           chamfers and bolt holes, built with netgen.occ and meshed with TET10 elements. Each link is an
#           ObjectFFRFreducedOrder with the interface modes FlexibleIE (Hurty-Craig-Bampton modes whose flange faces
#           deform with polynomial fields) and modes of the stress for the contour plot; its flanges are joined to the
#           rigid joint housings by ObjectJointInterface on MarkerSuperElementInterface markers at the named flange
#           faces. The joints are prescribed by ObjectJointGeneric with offset user functions that follow a trajectory
#           of exudyn.robotics: the payload is lifted straight up, carried over to the other stand with the forearm
#           about horizontal and set down straight, the straight lines by the analytic inverse kinematics of the arm.
#           The arm sags under gravity: its static deflection at the pick pose is compensated by the inverse
#           kinematics, so that the deformed arm holds the payload at the stands. For comparison the same arm is
#           built with rigid flange faces (RBE2 modes and MarkerSuperElementRigid); the console prints the static sag
#           of the tool, the deviation from its path during the motion and the first eigenfrequency of both.
#           Needs NGsolve (pip install ngsolve); the floor texture is light_tile.jpg of OpenGameArt (CC0) from the
#           CommonData repository beside the Exudyn repository; without it the floor is drawn in a tile color.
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
from exudyn.robotics import Robot, RobotLink, RobotTool
from exudyn.robotics.motion import Trajectory, ProfileCartesianLinear, ProfilePolynomial5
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
(radiusTube, wallTube) = (0.025, 0.003)       #tube of 50 mm diameter, 3 mm wall
(radiusFlange, thicknessFlange) = (0.050, 0.010)
radiusBolts = 0.038         #the bolt circle of the flanges
meshSize = 0.016            #maxh of netgen; the wall, fillets and bolt holes refine it
nEigenModes = 10            #per link
fields = 2                  #the degree of the polynomial fields of the flange faces (FlexibleIE)
plastic = MaterialSolidBasic(density=1000, youngsModulus=2.0e9, poissonsRatio=0.4)
damping = 3e-3              #stiffness proportional damping of the links: plastics have loss factors of a few percent

zPedestal = 0.30            #top of the pedestal on the floor
heightShoulder = 0.19       #shoulder axis above the pedestal
radiusHousing = 0.065       #shoulder and elbow housings of 130 mm diameter, their axes along y of the arm
widthHousing = 0.135        #each half of a joint along its axis: the fixed part and the rotating hub
distanceBoss = 0.075        #from a joint axis to the flange face on its boss
(yUpperArm, yForearm) = (widthHousing, 0.)  #the planes of the links: the upper arm beside the forearm
distanceWrist = 0.065       #from the axis of wrist 1 to the face of its boss
(radiusWrist, widthWrist) = (0.050, 0.10)   #the three wrist housings
distanceWrist2 = 0.11       #from the axis of wrist 1 to the axis of wrist 2, along the hub of wrist 1
massPayload = 1.0
toolPoint = [0.16, 0, 0]    #the center of the payload in the frame of the tool (wrist 3)
g = [0, 0, -9.81]

#the pick-and-place motion: the pick pose with the tool pointing down and the forearm slightly down, about horizontal
#when lifted; the place pose turned about the base axis; the times of the lift, the transfer and the set-down
qPick = np.array([-1.0, -0.8, 0.95, 0.5*np.pi - 0.15, 0, 0])
angleBase = 2.0             #the turn of the base from the pick to the place pose
heightLift = 0.12
(tStart, durationLift, durationTransfer, timeBlend, endTime) = (0.1, 0.5, 1.5, 0.2, 3.0)
stepSize = 0.002

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the kinematics: the joint frames as an exudyn.robotics.Robot, whose KinematicChain gives the forward and the
#analytic inverse kinematics (axes 2, 3, 4 parallel, the axes 5 and 6 crossing, as the UR robots)
def ToHT(M):
    M = np.asarray(M)
    return exu.HT(rotation=M[0:3, 0:3], translation=M[0:3, 3])

robot = Robot(gravity=g, tool=RobotTool(HT=ToHT(HTtranslate(toolPoint))))
for (jointType, offset) in [('Rz', [0, 0, zPedestal]), ('Ry', [0, 0, heightShoulder]),
                            ('Ry', [2*distanceBoss + lengthUpperArm, 0, 0]),
                            ('Ry', [distanceBoss + lengthForearm + distanceWrist, yForearm - widthWrist, 0]),
                            ('Rz', [distanceWrist2, 0, 0]), ('Rx', [0, 0, widthWrist])]:
    robot.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=np.eye(3), preHT=ToHT(HTtranslate(offset)), jointType=jointType))
chain = robot.GetKinematicChain()

def Kinematics(q):
    """the frames (4x4) of the rigid-link arm at the joint angles q: the joint frames of turret, shoulder hub, elbow hub,
    wrist 1, wrist 2 and tool; the mesh frames of the links at their flange A; the frames of the elbow housing and of
    the wrist housing, fixed to the links"""
    frames = dict(zip(['turret', 'shoulder', 'elbowHub', 'wrist1', 'wrist2', 'tool'], [np.asarray(H) for H in chain.JointHT(q)]))
    frames['upperArm'] = frames['shoulder'] @ HTtranslate([distanceBoss, yUpperArm, 0])
    frames['elbow'] = frames['shoulder'] @ HTtranslate([2*distanceBoss + lengthUpperArm, 0, 0])
    frames['forearm'] = frames['elbowHub'] @ HTtranslate([distanceBoss, yForearm, 0])
    frames['wristHousing'] = frames['elbowHub'] @ HTtranslate([distanceBoss + lengthForearm + distanceWrist, yForearm, 0])
    return frames

def ToolHT(q):
    return np.asarray(chain.ToolHT(q))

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
    body = body.MakeFillet(Circles(radiusTube, [thicknessFlange, length - thicknessFlange]), 0.006)
    body = body.MakeChamfer(Circles(radiusFlange, [0, thicknessFlange, length - thicknessFlange, length]), 0.0015)
    body = body - CylinderX(-0.01, radiusTube - wallTube, length + 0.02)
    for i in range(6): #six bolt holes of 6.6 mm in each flange
        phi = 2*np.pi*(i + 0.5)/6
        for x0 in [-0.01, length - thicknessFlange - 0.002]:
            body = body - CylinderX(x0, 0.0033, thicknessFlange + 0.012, radiusBolts*np.cos(phi), radiusBolts*np.sin(phi))
    for face in body.faces:
        if abs(face.center.x) < 1e-9:
            face.name = 'flangeA'
        elif abs(face.center.x - length) < 1e-9:
            face.name = 'flangeB'
    return Mesh(occ.OCCGeometry(body).GenerateMesh(maxh=meshSize, curvaturesafety=1.5))

def LinkFEM(length, flexibleInterfaces):
    """the FEMmodel of a link with the Hurty-Craig-Bampton modes of its two flanges, FlexibleIE with fields or RBE2,
    and the modes of the stress; the frame of the reduced body at flange A; a new mesh for each FEMmodel, as the
    import makes the mesh of NGsolve quadratic"""
    fem = FEMmodel()
    fem.ImportMeshFromNGsolve(LinkMesh(length), material=plastic, meshOrder=2)
    interfaces = [fem.GetInterface(fem.GetNodeSet(name)) for name in ['flangeA', 'flangeB']]
    if flexibleInterfaces:
        fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection.FlexibleIE,
                                          interfaceFields=fields, frame=HCBframe.firstInterface, backend='ngsolve')
    else:
        fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection.RBE2,
                                          frame=HCBframe.firstInterface, backend='ngsolve')
    fem.ComputePostProcessingModes(material=plastic, outputVariableType=exu.OutputVariableType.StressLocal, backend='ngsolve')
    return fem

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the graphics of the rigid parts
colorHousing = [0.30, 0.32, 0.36, 1]
colorCap = [0.66, 0.67, 0.69, 1]
colorLink = [0.80, 0.80, 0.78, 1]

def HousingGraphics(center, axis, length, radius, color, rounding=0.010):
    """a cylinder with rounded edges, centered at center along axis"""
    n = 6
    contour = [[0, 0]] + [[rounding*(1 - np.cos(a)), radius - rounding*(1 - np.sin(a))] for a in np.linspace(0, 0.5*np.pi, n)]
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
        gList += [graphics.Cylinder(pAxis=[direction*(xFace + thicknessFlange), y + radiusBolts*np.cos(phi), radiusBolts*np.sin(phi)],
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

    #the floor, the pedestal with its base plate and flange, the stands of the pick and the place pose
    textureFile = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'CommonData_git',
                               'data', 'Exudyn', 'textures', 'OpenGameArt', 'light_tile.jpg')
    fs = 2
    floorPoints = [[-fs, -fs, 0], [fs, -fs, 0], [fs, fs, 0], [-fs, fs, 0]]
    if os.path.isfile(textureFile):
        SC.renderer.AddTexture('light_tile', graphics.ImageFromFile(textureFile), interpretation=exu.TextureInterpretation.RGB)
        floor = graphics.Quad(floorPoints, texture='light_tile', textureTiles=[8, 8])
    else: #the textured floor needs light_tile.jpg of the CommonData repository
        floor = graphics.Quad(floorPoints, color=[0.78, 0.77, 0.74, 1])
    groundList = [floor,
                  graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[0, 0, 0.02], radius=0.17, color=colorCap, nTiles=64),
                  graphics.Cylinder(pAxis=[0, 0, 0.02], vAxis=[0, 0, zPedestal - 0.045], radius=0.085, color=[0.35, 0.36, 0.38, 1], nTiles=64),
                  graphics.Cylinder(pAxis=[0, 0, zPedestal - 0.025], vAxis=[0, 0, 0.025], radius=0.11, color=colorCap, nTiles=64)]
    for (angle, color) in [(0, [0.25, 0.32, 0.45, 1]), (angleBase, [0.45, 0.30, 0.22, 1])]:
        p = HTrotateZ(angle) @ frames['tool'] @ np.array(toolPoint + [1])
        top = p[2] - 0.045 #the bottom of the payload
        groundList += [graphics.Brick(centerPoint=[p[0], p[1], 0.5*top], size=[0.16, 0.16, top], color=color, roundness=0.05)]
    ground = mbs.CreateGround(graphicsDataList=groundList)

    #the rigid bodies: turret with the fixed half of the shoulder, shoulder hub, elbow housing, elbow hub, the
    #housing of wrist 1 on the forearm, wrist 1 with the housing of wrist 2, wrist 2 with the housing of wrist 3, the
    #tool with gripper and payload
    turret = AddHousing(mbs, 'turret', frames['turret'], CylinderInertia(6., 0.2, 0.07, 2, [0, 0, 0.1]),
                        [graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[0, 0, 0.03], radius=0.1, color=colorCap, nTiles=64),
                         HousingGraphics([0, 0, 0.09], [0, 0, 1], 0.12, 0.07, colorHousing),
                         HousingGraphics([0, 0, heightShoulder], [0, 1, 0], widthHousing, radiusHousing, colorHousing)])
    shoulder = AddHousing(mbs, 'shoulder', frames['shoulder'], CylinderInertia(1.5, widthHousing, radiusHousing, 1, [0, yUpperArm, 0]),
                          [HousingGraphics([0, yUpperArm, 0], [0, 1, 0], widthHousing, radiusHousing, colorCap)] + BossGraphics(yUpperArm, distanceBoss))
    elbow = AddHousing(mbs, 'elbow', frames['elbow'], CylinderInertia(1.5, widthHousing, radiusHousing, 1, [0, yUpperArm, 0]),
                       [HousingGraphics([0, yUpperArm, 0], [0, 1, 0], widthHousing, radiusHousing, colorHousing)] + BossGraphics(yUpperArm, distanceBoss, -1))
    elbowHub = AddHousing(mbs, 'elbowHub', frames['elbowHub'], CylinderInertia(0.8, widthHousing, radiusHousing, 1),
                          [HousingGraphics([0, 0, 0], [0, 1, 0], widthHousing, radiusHousing, colorCap)] + BossGraphics(yForearm, distanceBoss))
    wristHousing = AddHousing(mbs, 'wristHousing', frames['wristHousing'], CylinderInertia(0.5, widthWrist, radiusWrist, 1),
                              [HousingGraphics([0, 0, 0], [0, 1, 0], widthWrist, radiusWrist, colorHousing)] + BossGraphics(0, distanceWrist, -1))
    wrist1 = AddHousing(mbs, 'wrist1', frames['wrist1'], CylinderInertia(0.5, widthWrist, radiusWrist, 1),
                        [HousingGraphics([0, 0, 0], [0, 1, 0], widthWrist, radiusWrist, colorCap),
                         graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[distanceWrist2, 0, 0], radius=0.75*radiusWrist, color=colorCap, nTiles=48),
                         HousingGraphics([distanceWrist2, 0, 0], [0, 0, 1], widthWrist, radiusWrist, colorHousing)])
    wrist2 = AddHousing(mbs, 'wrist2', frames['wrist2'], CylinderInertia(0.4, widthWrist, radiusWrist, 2, [0, 0, widthWrist]),
                        [HousingGraphics([0, 0, widthWrist], [0, 0, 1], widthWrist, radiusWrist, colorCap)])
    toolInertia = (CylinderInertia(0.1, 0.015, 0.032, 0, [radiusWrist + 0.007, 0, 0]) + CylinderInertia(0.4, 0.05, 0.03, 0, [0.087, 0, 0])
                   + CylinderInertia(massPayload, 0.09, 0.03, 0, toolPoint))
    toolList = [graphics.Cylinder(pAxis=[radiusWrist - 0.005, 0, 0], vAxis=[0.017, 0, 0], radius=0.032, color=colorHousing, nTiles=48), #tool flange
                graphics.Brick(centerPoint=[0.087, 0, 0], size=[0.05, 0.10, 0.06], color=[0.2, 0.22, 0.25, 1], roundness=0.2),   #gripper
                graphics.Brick(centerPoint=[0.152, 0.038, 0], size=[0.08, 0.012, 0.03], color=colorCap),                         #fingers
                graphics.Brick(centerPoint=[0.152, -0.038, 0], size=[0.08, 0.012, 0.03], color=colorCap),
                graphics.Cylinder(pAxis=[toolPoint[0] - 0.045, 0, 0], vAxis=[0.09, 0, 0], radius=0.03, color=[0.75, 0.45, 0.15, 1], nTiles=48)] #payload
    tool = AddHousing(mbs, 'tool', frames['tool'], toolInertia, toolList)

    #the joints, driven by offsets of the rotation about their z axes from the pick pose: in the static solver, whose
    #time is the load factor, the offsets mbs.variables['qStatic'] - qPick times the load factor; in the dynamic
    #solver those of the trajectory mbs.variables['trajectory']
    mbs.variables['qStatic'] = qPick
    mbs.variables['trajectory'] = None
    mbs.variables['cache'] = (None, None)
    def Motion(mbs, t):
        if mbs.variables['trajectory'] is None:
            return [t*(mbs.variables['qStatic'] - qPick), np.zeros(6)]
        if mbs.variables['cache'][0] != t: #the joint drives evaluate the trajectory once per time
            [q, q_t, _] = mbs.variables['trajectory'].Evaluate(max(t, tStart))
            mbs.variables['cache'] = (t, [q - qPick, q_t])
        return mbs.variables['cache'][1]
    def JointDrive(bodies, jointFrame, index):
        def UFoffset(mbs, t, itemNumber, parameters):
            return [0, 0, 0, 0, 0, Motion(mbs, t)[0][index]]
        def UFoffset_t(mbs, t, itemNumber, parameters):
            return [0, 0, 0, 0, 0, Motion(mbs, t)[1][index]]
        markers = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(InverseHT(frames[name]) @ jointFrame)))
                   for (body, name) in bodies]
        mbs.AddObject(ObjectJointGeneric(markerNumbers=markers, constrainedAxes=[1]*6, offsetUserFunction=UFoffset,
                                         offsetUserFunction_t=UFoffset_t, visualization=VObjectJointGeneric(show=False)))
    frames['ground'] = np.eye(4)
    zToY = HTrotateX(-0.5*np.pi)
    zToX = HTrotateY(0.5*np.pi)
    JointDrive([(ground, 'ground'), (turret, 'turret')], frames['turret'], 0)
    JointDrive([(turret, 'turret'), (shoulder, 'shoulder')], frames['shoulder'] @ zToY, 1)
    JointDrive([(elbow, 'elbow'), (elbowHub, 'elbowHub')], frames['elbowHub'] @ zToY, 2)
    JointDrive([(wristHousing, 'wristHousing'), (wrist1, 'wrist1')], frames['wrist1'] @ zToY, 3)
    JointDrive([(wrist1, 'wrist1'), (wrist2, 'wrist2')], frames['wrist2'], 4)
    JointDrive([(wrist2, 'wrist2'), (tool, 'tool')], frames['tool'] @ zToX, 5)

    #the links, each joined at flange A to the hub and at flange B to the next housing
    links = {}
    for (name, length, hubs) in [('upperArm', lengthUpperArm, [(shoulder, 'shoulder'), (elbow, 'elbow')]),
                                 ('forearm', lengthForearm, [(elbowHub, 'elbowHub'), (wristHousing, 'wristHousing')])]:
        fem = LinkFEM(length, flexibleInterfaces)
        body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, positionRef=HT2translation(frames[name]),
                                                                              rotationMatrixRef=HT2rotationMatrix(frames[name]),
                                                                              gravity=g, color=colorLink,
                                                                              stiffnessProportionalDamping=damping)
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

    sTool = mbs.AddSensor(SensorBody(bodyNumber=tool, localPosition=toolPoint, outputVariableType=exu.OutputVariableType.Position,
                                     storeInternal=True))
    mbs.Assemble()
    return (mbs, tool, sTool, links)

def ToolFrame(mbs, tool):
    """the frame of the tool of the deformed arm at the payload, 4x4"""
    R = mbs.GetObjectOutputBody(tool, exu.OutputVariableType.RotationMatrix, [0, 0, 0]).reshape(3, 3)
    p = mbs.GetObjectOutputBody(tool, exu.OutputVariableType.Position, toolPoint)
    return HomogeneousTransformation(R, p)

def CompensatedPick(mbs, tool, iterations=3):
    """the static equilibrium in the pick pose, which becomes the initial state; the joint angles that hold the payload
    of the deformed arm at the pick pose of the rigid arm, by the inverse kinematics of the target frame times the
    inverse of the deflection of the tool frame, repeated; returns the joint angles, the deflection (4x4, in the tool
    frame), the static sag of the tool and the remaining error of its position"""
    target = ToolHT(qPick)
    q = qPick
    for k in range(iterations + 1):
        mbs.variables['qStatic'] = q
        mbs.SolveStatic(settings)
        deformed = ToolFrame(mbs, tool)
        deflection = InverseHT(ToolHT(q)) @ deformed
        if k == 0:
            sag = np.linalg.norm(deformed[0:3, 3] - target[0:3, 3])
        if k < iterations:
            q = chain.InverseKinematicsAnalytic(ToHT(target @ InverseHT(deflection)), q)[0]
    mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(), configuration=exu.ConfigurationType.Initial)
    return (q, deflection, sag, np.linalg.norm(deformed[0:3, 3] - target[0:3, 3]))

def PickAndPlaceTrajectory(qStart):
    """the trajectory from the compensated pick pose: straight up by heightLift, over to the place pose by the base
    with the other joints as they are, straight down; blended, so that the arm does not stop at the corners"""
    start = ToolHT(qStart)
    trajectory = Trajectory(qStart, initialTime=tStart)
    trajectory.Add(ProfileCartesianLinear(robot, ToHT(HTtranslate([0, 0, heightLift]) @ start), durationLift), blendTimeWithNext=timeBlend)
    trajectory.Add(ProfilePolynomial5(trajectory.GetFinalCoordinates() + np.array([angleBase, 0, 0, 0, 0, 0]), durationTransfer),
                   blendTimeWithNext=timeBlend)
    trajectory.Add(ProfileCartesianLinear(robot, ToHT(HTrotateZ(angleBase) @ start), durationLift))
    return trajectory

def Eigenfrequency(mbs):
    """the lowest eigenfrequency of the arm with the joints locked"""
    [eigenValues, _] = mbs.ComputeODE2Eigenvalues()
    frequencies = np.sqrt(np.abs(eigenValues))/(2*np.pi)
    return frequencies[frequencies > 0.1][0]

def PickAndPlace(mbs, tool, sTool):
    """the compensated pick pose, the motion from it; returns the static sag before the compensation, the remaining
    error of the pick pose, the largest deviation of the tool from its quasi-static path (the rigid arm along the
    trajectory, with the static deflection), the largest change of that deviation in the rest after the motion (the
    vibration that the stop leaves) and the lowest eigenfrequency"""
    mbs.variables['trajectory'] = None
    (q, deflection, sag, error) = CompensatedPick(mbs, tool)
    frequency = Eigenfrequency(mbs)
    trajectory = PickAndPlaceTrajectory(q)
    mbs.variables['trajectory'] = trajectory
    mbs.SolveDynamic(settings)
    data = mbs.GetSensorStoredData(sTool)
    path = np.array([(ToolHT(trajectory.Evaluate(max(t, tStart))[0]) @ deflection)[0:3, 3] for t in data[:, 0]])
    deviation = data[:, 1:4] - path
    rest = data[:, 0] >= trajectory.GetTimes()[-1]
    vibrationMax = 0. #no rest when the run stops early (the test of the examples)
    if np.any(rest):
        vibrationMax = np.max(np.linalg.norm(deviation[rest] - np.mean(deviation[rest], axis=0), axis=1))
    return (sag, error, np.max(np.linalg.norm(deviation, axis=1)), vibrationMax, frequency)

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
settings.staticSolver.verboseMode = 0
results = {}

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the comparison: the arm with rigid flange faces
if compareRigidInterfaces:
    timer = time.time()
    SCrigid = exu.SystemContainer()
    (mbsRigid, toolRigid, sToolRigid, _) = RobotModel(SCrigid, flexibleInterfaces=False)
    results['rigid flange faces (RBE2)'] = PickAndPlace(mbsRigid, toolRigid, sToolRigid)
    exu.Print('the arm with rigid flange faces: %.1f s' % (time.time() - timer))

#the arm with the flexible flange interfaces, shown in the render window while it computes
timer = time.time()
SC = exu.SystemContainer()
(mbs, tool, sTool, links) = RobotModel(SC, flexibleInterfaces=True)
for (name, (oLink, fem)) in links.items():
    exu.Print('%s: %d TET10 elements, %d nodes, %d modes, the first fixed-interface eigenfrequency %.0f Hz'
              % (name, len(fem.elements[0]['Tet10']), fem.NumberOfNodes(), fem.modeBasis['matrix'].shape[1], fem.GetEigenFrequenciesHz()[0]))

v = SC.visualizationSettings
v.general.autoFitScene = False
v.general.showSolverInformation = False
v.view0.scene.drawWorldBasis = False
v.view0.window.renderWindowSize = [1600, 1200]
v.openGL.light0.position = [2, -3, 5, 1]
v.openGL.light0.shadow = 0.4
v.openGL.light0.lightRadius = 0.05
v.openGL.lightModelAmbient = [0.45, 0.45, 0.45, 1]
v.openGL.multiSampling = 4
v.view0.scene.showMeshEdges = False
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.sensors.show = False
v.connectors.show = False
v.contour.outputVariable = exu.OutputVariableType.StressLocal
v.contour.outputVariableComponent = -1
v.contour.reduceRange = False

SC.renderer.Start()
SC.renderer.SetModelView(zoom=0.95, rotationVector=[-0.8494809, -0.9466678, -1.506708], centerPoint=[-0.1, 0.22, 0])
SC.renderer.DoIdleTasks(waitSeconds=1)
results['flexible flanges (FlexibleIE)'] = PickAndPlace(mbs, tool, sTool)
SC.renderer.DoIdleTasks(waitSeconds=1)
SC.renderer.Stop()
exu.Print('the arm with flexible flange interfaces: %.1f s' % (time.time() - timer))

#the tool of the deformed arm: its static sag in the pick pose and the error left by the compensation, the largest
#deviation from the quasi-static path during the motion and the vibration after the stop; the lowest eigenfrequency of
#the arm with the joints locked in the pick pose
for (name, (sag, error, deviation, vibration, frequency)) in results.items():
    exu.Print('%-30s static sag %.1f mm (compensated to %.3f mm), deviation from the path up to %.1f mm, vibration after the stop %.2f mm, '
              'first eigenfrequency %.2f Hz' % (name + ':', 1000*sag, 1000*error, 1000*deviation, 1000*vibration, frequency))

mbs.SolutionViewer()
