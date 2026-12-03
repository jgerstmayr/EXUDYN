#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two UR5 robots draw the same figure on their tables at the same time: a square with rounded corners and a
#           circle inside it, Cartesian paths (ProfileCartesianLinear, ProfileCartesianCircular) blended into one
#           trajectory and followed by the PD joint control of the kinematic tree (Robot.SetControl). The red robot
#           has the static compensation (gravity only), the green one the dynamic compensation (inverse dynamics as
#           feed-forward): its pen stays on the path, the other one lags behind in the fast corners. The start pose
#           above the figure is found by KinematicChain.InverseKinematicsNumerical; the robots are drawn with the meshes
#           of their URDF if CommonData_git is found beside the repository. A scope in the render window shows the
#           tracking errors over time, the position traces of the pens show the drawn figures.
#           Printed after the run: the largest and the rms tracking error of each robot, and the largest distance of the
#           pen from the figure while drawing.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.robotics.models import ManipulatorUR5, LinkDict2Robot
from exudyn.robotics.motion import Trajectory, ProfileCartesianLinear, ProfileCartesianCircular
from exudyn import cMath
import numpy as np
import os
import tempfile

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#the URDF files of the repository CommonData_git, beside the repository of Exudyn
urdfPath = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'robotics', 'URDF')

#the figure relative to the base of a robot, in the plane z = zDraw: a square of side a with rounded corners (radius
#rc), then a line to a circle of radius rCircle in its middle
center = np.array([0.45, 0.0])
a, rc, rCircle = 0.28, 0.05, 0.08
zDraw, zLift = 0.05, 0.15
lPen = 0.12                                                #the length of the pen on the flange
toolDown = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]])   #the axis of the tool points down
tLine, tArc, tBlend = 0.35, 0.15, 0.04                     #the durations of the profiles and the blending time: fast

def P(xy, z=zDraw):
    return np.array([xy[0], xy[1], z])

def FigureSegments():
    """the start of the figure, its segments ('line', end) and ('arc', via, end), and dense points along it"""
    h = 0.5*a
    corners = [np.array(c) for c in [[h, h], [-h, h], [-h, -h], [h, -h]]]
    start = center + [h, -h + rc]
    segments, xy, dense = [], start.copy(), [start]
    for k, c in enumerate(corners): #counterclockwise along the sides, each followed by the arc of its corner
        d = (c - corners[k - 1])/a  #the direction of the side
        lineEnd = center + c - rc*d
        segments.append(('line', P(lineEnd)))
        dense += list(np.linspace(xy, lineEnd, 40))
        nextDirection = (corners[(k + 1) % 4] - c)/a
        arcCenter = center + c - rc*d + rc*nextDirection
        arcEnd = center + c + rc*nextDirection
        segments.append(('arc', P(arcCenter + rc*(d - nextDirection)/cMath.sqrt(2)), P(arcEnd)))
        phi0 = cMath.atan2((lineEnd - arcCenter)[1], (lineEnd - arcCenter)[0])
        dense += [arcCenter + rc*np.array([cMath.cos(phi0 + s), cMath.sin(phi0 + s)]) for s in np.linspace(0, 0.5*np.pi, 15)]
        xy = arcEnd
    #to the circle and around it, counterclockwise in two halves
    circleStart = center + [rCircle, 0]
    segments.append(('line', P(circleStart)))
    dense += list(np.linspace(xy, circleStart, 30))
    segments.append(('arc', P(center + [0, rCircle]), P(center - [rCircle, 0])))
    segments.append(('arc', P(center - [0, rCircle]), P(circleStart)))
    dense += [center + rCircle*np.array([cMath.cos(s), cMath.sin(s)]) for s in np.linspace(0, 2*np.pi, 120)]
    return start, segments, np.array(dense)

startXY, figure, figureDense = FigureSegments()

def CreateRobot(yBase, compensation, color):
    """a UR5 on its base at (0, yBase), its trajectory along the figure and its control; returns the robot, the sensor
    of the pen and the trajectory"""
    model = ManipulatorUR5()
    flange = np.array(model['tool']['HT'].translation)
    model['tool']['HT'] = exu.HT(rotation=np.array(model['tool']['HT'].rotation), translation=flange + [0, lPen, 0]) #the tip of the pen
    robot = LinkDict2Robot(model)
    robot.base.HT = exu.HT(translation=[0, yBase, 0])
    urdf = model['urdfGraphics']
    urdfFile = os.path.join(urdfPath, urdf['file'])
    if os.path.exists(urdfFile):
        #the visual meshes of the UR5 are Collada files, which AddURDFgraphics does not read; a copy of the URDF takes
        #its collision meshes, STL files, as visual meshes
        from exudyn.robotics.urdfImport import AddURDFgraphics
        with open(urdfFile) as file:
            text = file.read().replace('/visual/', '/collision/').replace('.dae"', '.stl"')
        stlUrdf = os.path.join(tempfile.gettempdir(), 'ur5_stlVisual.urdf')
        with open(stlUrdf, 'w') as file:
            file.write(text)
        AddURDFgraphics(robot, stlUrdf, urdf['links'], baseLinkName=urdf['baseLink'], packagePath=urdfPath, color=color)
    #the pen on the flange, along the y-axis of the last link
    pen = graphics.SolidOfRevolution(pAxis=flange, vAxis=[0, 1, 0], contour=[[0, 0], [0, 0.012], [lPen - 0.025, 0.012], [lPen - 0.025, 0.007],
                                                                              [lPen, 0.001], [lPen, 0]], color=graphics.color.dodgerblue, nTiles=16)
    robot.links[-1].visualization.graphicsData = list(robot.links[-1].visualization.graphicsData) + [pen]
    offset = np.array([0, yBase, 0])
    #the start: above the first point of the figure, the elbow up
    HTstart = exu.HT(rotation=toolDown, translation=P(startXY, zLift) + offset)
    q0, success, _ = robot.GetKinematicChain().InverseKinematicsNumerical(HTstart, [0, -1.2, 1.6, -1.97, -1.57, 0], restarts=5)
    if not success:
        raise ValueError('robotsDrawing: no start pose found')
    trajectory = Trajectory(initialCoordinates=q0, initialTime=0.)
    trajectory.Add(ProfileCartesianLinear(robot, exu.HT(rotation=toolDown, translation=P(startXY) + offset), 0.6)) #the pen down
    for k, segment in enumerate(figure):
        if segment[0] == 'line':
            profile = ProfileCartesianLinear(robot, exu.HT(rotation=toolDown, translation=segment[1] + offset), tLine, timeLaw='constantAcceleration')
        else:
            profile = ProfileCartesianCircular(robot, segment[1] + offset, exu.HT(rotation=toolDown, translation=segment[2] + offset), tArc,
                                               timeLaw='constantAcceleration')
        trajectory.Add(profile, blendTimeWithNext=tBlend if k < len(figure) - 1 else 0)
    trajectory.Add(ProfileCartesianLinear(robot, exu.HT(rotation=toolDown, translation=P(center + [rCircle, 0], zLift) + offset), 0.6)) #the pen up
    robot.q0 = q0 #the robot starts at rest at the start of its trajectory
    robotDict = robot.CreateKinematicTree(mbs)
    robot.SetControl(trajectory, compensation=compensation)
    sPen = mbs.AddSensor(SensorKinematicTree(objectNumber=robotDict['objectKinematicTree'], linkNumber=5, localPosition=list(robot.tool.HT.translation),
                                             storeInternal=True, outputVariableType=exu.OutputVariableType.Position, name='pen ' + compensation))
    return robot, sPen, trajectory

yBases = [-0.6, 0.6]
robots = [CreateRobot(yBases[0], 'static', [0.9, 0.55, 0.5, 1]), CreateRobot(yBases[1], 'dynamic', [0.55, 0.85, 0.55, 1])]

def PreStep(mbs, t):
    for (robot, sPen, trajectory) in robots:
        robot.PreStepControl(mbs, t)
    return True
mbs.SetPreStepUserFunction(PreStep)

#the tracking error: the distance of the pen from its position on the trajectory at the same time (mm); and the
#distance from the figure while the pen is down (mm), which includes the corners cut by the blending
chains = [robot.GetKinematicChain() for (robot, sPen, trajectory) in robots]
def ErrorSensor(mbs, t, sensorNumbers, factors, configuration, i):
    p = mbs.GetSensorValues(sensorNumbers[0], configuration)
    pDesired = np.array(chains[i].ToolHT(robots[i][2].Evaluate(t)[0]).translation)
    return [1000*cMath.norm(p - pDesired)]

def FigureSensor(mbs, t, sensorNumbers, factors, configuration):
    errors = []
    for (s, yBase) in zip(sensorNumbers, yBases):
        p = mbs.GetSensorValues(s, configuration)
        errors.append(1000*np.min(np.linalg.norm(figureDense - (p[0:2] - [0, yBase]), axis=1)) if p[2] < zDraw + 0.005 else 0.)
    return errors

sErrors = [mbs.AddSensor(SensorUserFunction(sensorNumbers=[robots[i][1]], storeInternal=True, name=name + ' compensation',
                                            sensorUserFunction=lambda mbs, t, sn, f, c, i=i: ErrorSensor(mbs, t, sn, f, c, i)))
           for (i, name) in enumerate(['static', 'dynamic'])]
sFigure = mbs.AddSensor(SensorUserFunction(sensorNumbers=[r[1] for r in robots], storeInternal=True, sensorUserFunction=FigureSensor,
                                           name='distance from the figure'))

#the tables, with the figure drawn on them
groundGraphics = [graphics.CheckerBoard(point=[0.4, 0, -0.75], size=4, nTiles=8)]
for yBase in yBases:
    groundGraphics += [graphics.Brick(centerPoint=[0, yBase, -0.375], size=[0.2, 0.2, 0.75], color=graphics.color.grey, addEdges=True),
                       graphics.Brick(centerPoint=[center[0], yBase, zDraw - 0.405], size=[0.45, 0.45, 0.8], color=[0.85, 0.8, 0.7, 1], addEdges=True),
                       graphics.Lines([list(P(xy, zDraw + 0.0005) + [0, yBase, 0]) for xy in figureDense], color=graphics.color.darkgrey)]
mbs.CreateGround(graphicsDataList=groundGraphics)
mbs.Assemble()

tEnd, h = robots[0][2].GetTimes()[-1] + 0.5, 1e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.02
simulationSettings.solution.sensors.writePeriod = 0.005
mbs.SolveDynamic(simulationSettings)

errors = [mbs.GetSensorStoredData(s)[:, 1] for s in sErrors]
figureErrors = mbs.GetSensorStoredData(sFigure)
for i, name in enumerate(['static', 'dynamic']):
    exu.Print('compensation %-7s: tracking error largest %.2f mm, rms %.2f mm; distance from the figure while drawing largest %.2f mm'
              % (name, errors[i].max(), cMath.sqrt(np.mean(errors[i]**2)), figureErrors[:, 1 + i].max()))

v = SC.visualizationSettings
v.nodes.show = False
v.connectors.show = False
v.markers.show = False
v.loads.show = False
v.sensors.show = False
v.bodies.kinematicTree.showJointFrames = False
v.sensors.traces.showPositionTrace = True
v.sensors.traces.listOfPositionSensors = [r[1] for r in robots]
v.sensors.traces.traceColors = [0.8, 0.1, 0.1, 1, 0.1, 0.6, 0.1, 1]
v.sensors.traces.lineWidth = 3
v.openGL.light0.position = [2, -3, 6, 0]
v.openGL.light0.shadow = 0.3
v.openGL.light0.lightRadius = 0.1
v.openGL.lightModelAmbient = [0.5, 0.5, 0.5, 1]
v.openGL.advanced.initialModelRotation = RotationMatrixZ(-1.0) @ RotationMatrixX(0.5*np.pi - 0.6)
v.view0.window.showScopes = True
v.view0.window.scope0.sensors = [[sErrors[0], 0], [sErrors[1], 0]]
v.view0.window.scope0.yLabel = 'tracking error (mm)'
v.view0.window.scope0.location = [[0.62, 0.0], [1.0, 0.38]]

mbs.SolutionViewer()
