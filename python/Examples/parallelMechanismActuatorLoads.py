#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Inverse dynamics of a planar parallel mechanism (3-RPR) in the vertical plane: a triangular platform is
#           held by three legs, each a linear actuator between a bearing on the ground and a corner of the
#           platform. The motion of the platform (position and rotation) is prescribed by three servo constraints;
#           the leg forces, which act along the current axes of the legs, are the unknown actuator loads.
#           mbs.SolveKinematic with actuators and servoConstraints computes them at each time point
#           (mbs.ComputeActuatorLoads), including the inertia of the platform. Sliders change the speed of the
#           motion, its amplitude and the mass of the platform; the scopes show the three leg forces and the leg
#           lengths; the legs are drawn red under compression and blue under tension. With the render window, the
#           solver paces itself to real time.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import *
from exudyn.interactive import WindowControls
import exudyn.graphics as graphics
import numpy as np
import time

SC = exu.SystemContainer()
mbs = SC.AddSystem()

g = 9.81
bearings = [np.array([-1., 0.]), np.array([1., 0.]), np.array([0., 1.6])] #the bearings of the legs on the ground
radius = 0.25                                                            #the corners of the platform, from its center
corners = [radius*np.array([np.cos(a), np.sin(a)]) for a in np.radians([210, 330, 90])]
center0 = np.array([0., 0.7])                                            #the center of the platform at rest
platform = {'mass': 10.}

#the motion of the platform: a figure of eight with a rotation; the phase grows with the speed, without a jump
motion = {'speed': 1.5, 'time': 0., 'phase': 0., 'amplitude': 1.}
def Phase(t):
    return motion['phase'] + motion['speed']*(t - motion['time'])
def SetSpeed(speed):
    t = mbs.systemData.GetTime()
    motion.update({'phase': Phase(t), 'time': t, 'speed': speed})
def Pose(t):
    """the displacement of the platform from its position at rest: x, y and the rotation"""
    (s, a) = (Phase(t), motion['amplitude'])
    return [a*0.3*np.sin(s), a*0.15*np.sin(2*s), a*0.3*np.sin(s)]

#the legs drawn from the bearings to the corners of the platform, coloured by the sign of the force
def DrawLegs(mbs, itemNumber):
    graphicsList = [graphics.CheckerBoard(point=[0, 0.7, -0.1], size=3.2, nTiles=16)]
    loads = mbs.sys.get('actuatorLoads', {'actuatorLoads': [0, 0, 0]})['actuatorLoads']
    for (bearing, marker, load) in zip(bearings, markerCorners, loads):
        pA = np.array([bearing[0], bearing[1], 0])
        pB = np.array(mbs.GetMarkerOutput(marker, exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Visualization))
        color = graphics.color.red if load > 0 else graphics.color.blue
        graphicsList += [graphics.Cylinder(pAxis=pA, vAxis=0.5*(pB - pA), radius=0.04, color=color, nTiles=16),
                         graphics.Cylinder(pAxis=pA, vAxis=pB - pA, radius=0.02, color=graphics.color.lightgrey, nTiles=16),
                         graphics.Sphere(point=pA, radius=0.05, color=graphics.color.darkgrey, nTiles=16)]
    return graphicsList
oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsDataUserFunction=DrawLegs)))

nPlatform = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[center0[0], center0[1], 0]))
platformGraphics = graphics.SolidExtrusion(vertices=[list(c) for c in corners], segments=[[0, 1], [1, 2], [2, 0]],
                                           height=0.05, pOff=[0, 0, -0.025], color=graphics.color.steelblue)
oPlatform = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nPlatform, mass=platform['mass'], inertia=platform['mass']*radius**2/4,
                                            visualization=VObjectRigidBody2D(graphicsData=[platformGraphics])))
mCenter = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oPlatform))
mbs.AddLoad(LoadForceVector(markerNumber=mCenter, loadVector=[0, -1, 0], #the weight, for the mass of the slider
                            loadVectorUserFunction=lambda mbs, t, loadVector: [0, -platform['mass']*g, 0]))

#the legs: forces on the corners along the axes from the bearings; the magnitude is the first component of the load
#vector (positive pushes), so that the force is linear in the load vector
markerCorners = [mbs.AddMarker(MarkerBodyPosition(bodyNumber=oPlatform, localPosition=[c[0], c[1], 0])) for c in corners]
def LegAxis(mbs, i):
    d = np.array(mbs.GetMarkerOutput(markerCorners[i], exu.OutputVariableType.Position))[0:2] - bearings[i]
    return d/np.linalg.norm(d)
legs = [mbs.AddLoad(LoadForceVector(markerNumber=markerCorners[i], loadVector=[1, 0, 0],
                                    loadVectorUserFunction=lambda mbs, t, loadVector, i=i: list(loadVector[0]*LegAxis(mbs, i)) + [0]))
        for i in range(3)]

#the servo constraints: the coordinates of the platform follow the prescribed motion
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
servos = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPlatform, coordinate=k))],
                                             offsetUserFunction=lambda mbs, t, itemNumber, offset, k=k: Pose(t)[k],
                                             visualization=VCoordinateConstraint(show=False)))
          for k in range(3)]

#sensors: the leg forces of the current time point (mbs.sys['actuatorLoads'], set by SolveKinematic before the sensors
#are written) and the leg lengths
sForces = mbs.AddSensor(SensorUserFunction(storeInternal=True, name='leg forces',
    sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration:
                       list(mbs.sys.get('actuatorLoads', {'actuatorLoads': [0, 0, 0]})['actuatorLoads'])))
def LegLengths(mbs, t, sensorNumbers, factors, configuration):
    return [np.linalg.norm(np.array(mbs.GetMarkerOutput(m, exu.OutputVariableType.Position, configuration=configuration))[0:2] - b)
            for (m, b) in zip(markerCorners, bearings)]
sLengths = mbs.AddSensor(SensorUserFunction(sensorUserFunction=LegLengths, storeInternal=True, name='leg lengths'))
sCenter = mbs.AddSensor(SensorMarker(markerNumber=mCenter, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
mbs.Assemble()

#sliders, in a column at the left side of the window
controls = WindowControls(SC, columnWidth=0.3, rowHeight=0.07, top=0.3)
sSpeed = controls.Slider('speed', minMax=[0., 6.], value=motion['speed'], format='= {:.2f} rad/s', function=SetSpeed)
sAmplitude = controls.Slider('amplitude', minMax=[0., 1.5], value=motion['amplitude'], format='= {:.2f}',
                             function=lambda value: motion.update({'amplitude': value}))
def SetMass(mass):
    platform['mass'] = mass
    mbs.SetObjectParameter(oPlatform, 'mass', mass)
    mbs.SetObjectParameter(oPlatform, 'inertia', mass*radius**2/4)
sMass = controls.Slider('platform mass', minMax=[1., 50.], value=platform['mass'], format='= {:.1f} kg', function=SetMass)

window = SC.visualizationSettings.view0.window
window.showScopes = True
window.scope0.sensors = [[sForces, 0], [sForces, 1], [sForces, 2]]
window.scope0.timeHistory = 8
window.scope0.yLabel = 'leg forces (N)'
window.scope1.sensors = [[sLengths, 0], [sLengths, 1], [sLengths, 2]]
window.scope1.timeHistory = 8
window.scope1.yLabel = 'leg lengths (m)'
SC.visualizationSettings.sensors.traces.showPositionTrace = True
SC.visualizationSettings.sensors.traces.listOfPositionSensors = [sCenter]
SC.visualizationSettings.sensors.traces.timeSpan = 5
SC.visualizationSettings.general.graphicsUpdateInterval = 0.02
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.markers.show = False

withWindow = not exu.special.userInterface.suppressRenderer
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = 120 if withWindow else 3
settings.kinematicSolver.numberOfSteps = int(settings.kinematicSolver.endTime*100)
settings.kinematicSolver.verboseMode = 1
settings.solution.sensors.writePeriod = 0 #every time point
settings.solution.file.write = False

#real time with the window: each time point waits for the clock
clockStart = [None]
def PostStep(mbs, t):
    if withWindow:
        if clockStart[0] is None:
            clockStart[0] = time.time() - t
        delay = t - (time.time() - clockStart[0])
        if delay > 0:
            time.sleep(delay)
    return True
mbs.SetPostStepUserFunction(PostStep)

#without a window (the test of the examples), the functions are called as a slider would call them
if not withWindow:
    controls.SetState(sMass, 20., callFunction=True)
    controls.SetState(sSpeed, 3., callFunction=True)

SC.renderer.Start()
SC.renderer.DoIdleTasks()
result = mbs.SolveKinematic(settings, actuators=legs, servoConstraints=servos)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

forces = result['actuatorLoads']
exu.Print('leg forces between', np.min(forces), 'and', np.max(forces), 'N; largest residual', max(result['actuatorResidual']))
