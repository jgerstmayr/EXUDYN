#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two UR5 robots in redundant coordinates (rigid bodies and joints, Robot.CreateRedundantCoordinateMBS),
#           whose first axis turns three times and whose last axis turns five times, while the other axes move by up
#           to 25 degrees; it shows the three ways to follow a joint over several turns:
#           - robot A (front) is controlled by the ObjectConnectorTorsionalSpringDamper of each joint, which
#             CreateRedundantCoordinateMBS adds with a data node for the PD control of the links; Robot.SetControl
#             and Robot.PreStepControl set their offsets and the joint torques of the inverse dynamics (feed-forward);
#           - robot B (back) is controlled by an ObjectConnectorCoordinateSpringDamper per joint between a ground
#             coordinate and the joint coordinate: CreateRedundantCoordinateMBS adds for every joint a
#             MarkerBodiesRelativeRotationCoordinate with a data node, returned in jointCoordinateMarkerList; the
#             offsets of the spring-dampers and a LoadCoordinate with the feed-forward are set in the
#             PreStepUserFunction;
#           - the measurement: SensorObject with RotationVector on the joints of robot A (continued over the turns),
#             SensorMarker with Coordinates on the joint coordinate markers of robot B, and SensorObject with
#             Rotation on the joints of robot A, which wraps at +-pi.
#           The robots are drawn with the meshes of the URDF, if the file of CommonData_git is found.
#           See the section on the rotation of a joint over several turns in the general information of the joints.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
from exudyn.itemInterface import (ObjectGround, VObjectGround, MarkerBodyRigid, NodePointGround, MarkerNodeCoordinate,
                                  ObjectConnectorCoordinateSpringDamper, VCoordinateSpringDamper, LoadCoordinate,
                                  SensorObject, SensorMarker, SensorUserFunction)
from exudyn.robotics import Robot, RobotBase, RobotTool, VRobotBase, VRobotLink, VRobotTool
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration
from exudyn.advancedUtilities import LoadDictFromHDF5

import numpy as np
from math import pi
import os

SC = exu.SystemContainer()
mbs = SC.AddSystem()
OVT = exu.OutputVariableType

useGraphics = True
tEnd = 3     #serialRobotMultiTurnTest.py runs a shorter version
P = np.array([4000, 4000, 2000, 200, 200, 50])   #the PD control of the joints, the same for both robots
D = np.array([40, 40, 20, 2, 2, 0.5])

#the meshes of the URDF, stored in the HDF5 file of the repository CommonData_git
ur5File = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'robotics', 'RobotHDF5', 'ur5Data.h5')
meshData = LoadDictFromHDF5(ur5File) if os.path.exists(ur5File) else None
if meshData is None:
    exu.Print(ur5File, 'not found; the links are drawn as cylinders')

def CreateUR5(offset, colorFactor):
    """a UR5 with its base at offset, drawn with the meshes or as cylinders"""
    robot = LinkDict2Robot(ManipulatorUR5(), robotClass=Robot(gravity=[0,0,-9.81], base=RobotBase(HT=exu.HT(translation=offset))),
                           initialConfiguration='model')
    if meshData is not None:
        robot.base.visualization = VRobotBase(graphicsData=list(meshData['graphicsBaseList']))
        for (link, linkData) in zip(robot.links, meshData['linkList']):
            link.visualization = VRobotLink(graphicsData=list(linkData['graphicsDataList']), showMBSjoint=False, showCOM=False)
    else:
        robot.base.visualization = VRobotBase(graphicsData=[graphics.Cylinder([0,0,-0.05], [0,0,0.05], 0.1, graphics.color.grey)])
        for (i, link) in enumerate(robot.links):
            color = list(np.array(graphics.colorList[i][:3])*colorFactor) + [1]
            link.visualization = VRobotLink(jointRadius=0.05, jointWidth=0.11, showMBSjoint=False, linkWidth=0.08,
                                            linkColor=color, showCOM=False)
    robot.tool = RobotTool(HT=exu.HT(translation=[0,0.08,0]),
                           visualization = VRobotTool(graphicsData=[graphics.Basis(length=0.2, radius=0.01)]))

    return robot

#the trajectory: axis 1 turns three times, axis 6 five times, and back by one and two turns; the other axes by up to 25 degrees
robotPy=0.7
robotA = CreateUR5([0,-robotPy,0], 1.)
robotB = CreateUR5([0, robotPy,0], 0.6)
small = 45/180*pi
q0 = np.array(robotA.q0)
q1 = q0 + np.array([3*pi,-2*small,-2*small, 0.5*small, 0.5*small, 5*pi])
q2 = q0 + np.array([6*pi,-1*small, 1*small,-0.5*small,-0.5*small, 10*pi])
q3 = q0 + np.array([4*pi, 0, 0, 0, 0, 6*pi])
trajectory = Trajectory(initialCoordinates=list(q0), initialTime=0)
trajectory.Add(ProfileConstantAcceleration(list(q1), 0.3*tEnd))
trajectory.Add(ProfileConstantAcceleration(list(q2), 0.3*tEnd))
trajectory.Add(ProfileConstantAcceleration(list(q3), 0.4*tEnd))

groundOffZ = 0.4
groundGraphics = [graphics.CheckerBoard([0,0,-groundOffZ], size=3)]
groundGraphics += [graphics.Cylinder(pAxis=[0, robotPy,-groundOffZ],vAxis=[0,0,groundOffZ],
                                     radius=0.08,color=graphics.color.grey)]
groundGraphics += [graphics.Cylinder(pAxis=[0,-robotPy,-groundOffZ],vAxis=[0,0,groundOffZ],
                                     radius=0.08,color=graphics.color.grey)]
objectGround = mbs.AddObject(ObjectGround(referencePosition=[0,0,0],
                                          visualization=VObjectGround(graphicsData=groundGraphics)))
def BaseMarker(robot): #the base frame of the robot on the ground
    return mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround, localHT=exu.HT(translation=robot.base.HT.translation)))

#robot A: the torsional spring-dampers with their data nodes, which CreateRedundantCoordinateMBS adds for the PD control
for (i, link) in enumerate(robotA.links):
    link.SetPDcontrol(P[i], D[i])
robotDictA = robotA.CreateRedundantCoordinateMBS(mbs, baseMarker=BaseMarker(robotA))
robotA.SetControl(trajectory, compensation='dynamic')

#robot B: without the PD control of the model, so that CreateRedundantCoordinateMBS adds no torsional spring-dampers
for link in robotB.links:
    if link.HasPDcontrol():
        del link.PDcontrol
robotDictB = robotB.CreateRedundantCoordinateMBS(mbs, baseMarker=BaseMarker(robotB))
#the joint coordinates: one MarkerBodiesRelativeRotationCoordinate per joint, with a NodeGenericData that continues the
#angle at every step; a coordinate spring-damper from a ground coordinate to it is the PD controller of the joint
jointCoordinateMarkersB = robotDictB['jointCoordinateMarkerList']
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
controllersB = []
feedForwardB = []
for (i, mJoint) in enumerate(jointCoordinateMarkersB):
    controllersB += [mbs.AddObject(ObjectConnectorCoordinateSpringDamper(markerNumbers=[mGroundCoordinate, mJoint],
                                   stiffness=P[i], damping=D[i], offset=q0[i],
                                   visualization=VCoordinateSpringDamper(show=False)))]
    feedForwardB += [mbs.AddLoad(LoadCoordinate(markerNumber=mJoint, load=0))]
chainB = robotB.GetKinematicChain()

def PreStepUserFunction(mbs, t):
    robotA.PreStepControl(mbs, t)
    [q, q_t, q_tt] = trajectory.Evaluate(t)
    drive = chainB.InverseDynamics(q, q_t, q_tt) #the joint torques of the trajectory, a feed-forward
    for i in range(len(q)):
        mbs.SetObjectParameter(controllersB[i], 'offset', q[i])
        mbs.SetObjectParameter(controllersB[i], 'velocityOffset', q_t[i])
        mbs.SetLoadParameter(feedForwardB[i], 'load', drive[i])
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#the measurement of the joint angles
axisIndex = {'Rx': 0, 'Ry': 1, 'Rz': 2} #the free axis of the generic joint of a link, the component of its rotation vector
sensorsRotationVectorA = [mbs.AddSensor(SensorObject(objectNumber=joint, outputVariableType=OVT.RotationVector, storeInternal=True))
                          for joint in robotDictA['jointList']]  #continued over the turns
sensorsRotationA = [mbs.AddSensor(SensorObject(objectNumber=joint, outputVariableType=OVT.Rotation, storeInternal=True))
                    for joint in robotDictA['jointList']]        #Tait-Bryan angles, wrapped at +-pi
sensorsCoordinateB = [mbs.AddSensor(SensorMarker(markerNumber=mJoint, outputVariableType=OVT.Coordinates, storeInternal=True))
                      for mJoint in jointCoordinateMarkersB]     #the joint coordinates of the markers
sensorTrajectory = mbs.AddSensor(SensorUserFunction(storeInternal=True,
                                 sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration: trajectory.Evaluate(t)[0]))
mbs.Assemble()

SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.general.autoFitScene = False
SC.visualizationSettings.view0.window.renderWindowSize = [1600,1000]

h = 0.001
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = 0.005 #much less than a quarter turn of the fastest axis between two writes
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True

mbs.SolveDynamic(simulationSettings)

#the joint angles of robot A from the sensors of the joints: the component of the free axis of each joint
anglesA = np.array([mbs.GetSensorStoredData(s)[:, 1 + axisIndex[link.jointType]]
                    for (s, link) in zip(sensorsRotationVectorA, robotA.links)]).T
anglesB = np.array([mbs.GetSensorStoredData(s)[:, 1] for s in sensorsCoordinateB]).T
dataTrajectory = mbs.GetSensorStoredData(sensorTrajectory)[:, 1:]
exu.Print('joint angles at the end: robot A', np.round(anglesA[-1], 4), ', robot B', np.round(anglesB[-1], 4),
          ', trajectory', np.round(dataTrajectory[-1], 4))
exu.Print('largest tracking error: robot A', np.max(np.abs(anglesA - dataTrajectory)), ', robot B',
          np.max(np.abs(anglesB - dataTrajectory)))

if useGraphics:
    mbs.SolutionViewer()

    import exudyn.plot
    legendArgs = {'loc': 'upper left', 'bbox_to_anchor': (0.11, 0.92), 'fontsize': 8} #inside the axes, in the room above the curves
    for (i, axis, rangeY) in [(0, 'axis 1, three turns', [-4, 32]), (5, 'axis 6, five turns', [-4, 52])]:
        k = axisIndex[robotA.links[i].jointType]
        mbs.PlotSensor([sensorTrajectory, sensorsRotationVectorA[i], sensorsCoordinateB[i], sensorsRotationA[i]],
                       components=[i, k, 0, k],
                       labels=['trajectory (SensorUserFunction)',
                               'robot A: SensorObject on the joint, RotationVector[' + str(k) + ']',
                               'robot B: SensorMarker on MarkerBodiesRelativeRotationCoordinate, Coordinates',
                               'robot A: SensorObject on the joint, Rotation[' + str(k) + '], wrapped'],
                       markerStyles=['', 'o', 'x', '^'], markerDensity=25, fontSize=8, legendArgs=legendArgs, rangeY=rangeY,
                       yLabel='joint angle (rad)', title=axis, newFigure=True, closeAll=(i == 0))
    mbs.PlotSensor([sensorTrajectory]*4 + sensorsCoordinateB[1:5], components=[1,2,3,4] + [0]*4,
                   labels=['trajectory, axis ' + str(i) for i in range(2,6)] +
                          ['robot B: SensorMarker, Coordinates, axis ' + str(i) for i in range(2,6)],
                   markerStyles=['']*4 + ['o','x','^','v'], markerDensity=25, fontSize=8, legendArgs=legendArgs, rangeY=[-0.6, 3.],
                   yLabel='joint angle (rad)', title='axes 2 to 5, up to 25 degrees', newFigure=True)
