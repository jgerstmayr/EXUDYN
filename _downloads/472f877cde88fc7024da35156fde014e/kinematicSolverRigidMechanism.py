#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The kinematic solver on a planar four-bar linkage of rigid bodies, driven at its crank: mbs.SolveKinematic
#           computes positions, velocities, accelerations and the drive torque at each time point, without time
#           integration, and paces itself to real time while the render window is open. Sliders change the crank speed,
#           the mass of the coupler and the stiffness of a torsional spring at the rocker; the scopes show the angular
#           velocity and acceleration of the rocker, the drive torque - the inverse dynamics, which follows the slider
#           values at once - and the path of the coupler point, which is also drawn as a trace.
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

#a crank-rocker (Grashof): crank a, coupler b, rocker c, the ground pivots A = [0, 0] and D = [d, 0]
(a, b, c, d) = (0.15, 0.5, 0.35, 0.45)
(width, density, g) = (0.03, 2000., 9.81)
couplerPoint = [0.05, 0.2]  #the coupler point in the frame of the coupler, from its center

#the configuration at crank angle 0: B on the x-axis, C above the line B-D
pB = np.array([a, 0.])
pD = np.array([d, 0.])
distanceBD = np.linalg.norm(pD - pB)
along = (b**2 - c**2 + distanceBD**2)/(2*distanceBD)
pC = pB + along*(pD - pB)/distanceBD + np.sqrt(b**2 - along**2)*np.array([0., 1.]) #B-D lies on the x-axis

oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
    graphics.CheckerBoard(point=[0.2, 0.1, -0.05], size=1.4, nTiles=14),
    graphics.Cylinder(pAxis=[0, 0, -0.05], vAxis=[0, 0, 0.05], radius=0.02, color=graphics.color.darkgrey),
    graphics.Cylinder(pAxis=[d, 0, -0.05], vAxis=[0, 0, 0.05], radius=0.02, color=graphics.color.darkgrey)])))

def Link(p0, p1, color, extraGraphics=[]):
    """a bar from p0 to p1 as rigid body in the plane; its node is at the center, rotated along the bar"""
    length = np.linalg.norm(p1 - p0)
    mass = density*length*width**2
    center = 0.5*(p0 + p1)
    angle = np.arctan2(p1[1] - p0[1], p1[0] - p0[0])
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[center[0], center[1], angle]))
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=mass, inertia=mass*length**2/12,
        visualization=VObjectRigidBody2D(graphicsData=[graphics.Brick(size=[length, width, width], color=color)] + extraGraphics)))
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=[0, -g, 0]))
    return node, body, length

nCrank, oCrank, _ = Link(np.array([0., 0.]), pB, graphics.color.red)
couplerGraphics = [graphics.Cylinder(pAxis=[-0.5*b, 0, 0], vAxis=[couplerPoint[0] + 0.5*b, couplerPoint[1], 0], radius=0.008, color=graphics.color.steelblue),
                   graphics.Cylinder(pAxis=[0.5*b, 0, 0], vAxis=[couplerPoint[0] - 0.5*b, couplerPoint[1], 0], radius=0.008, color=graphics.color.steelblue),
                   graphics.Sphere(point=[couplerPoint[0], couplerPoint[1], 0], radius=0.02, color=graphics.color.orange, nTiles=16)]
nCoupler, oCoupler, _ = Link(pB, pC, graphics.color.steelblue, couplerGraphics)
nRocker, oRocker, _ = Link(pD, pC, graphics.color.green)
couplerMass = mbs.GetObjectParameter(oCoupler, 'mass')

#the four revolute joints
def Joint(body0, local0, body1, local1):
    mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=body0, localPosition=local0)),
                                                 mbs.AddMarker(MarkerBodyPosition(bodyNumber=body1, localPosition=local1))],
                                  visualization=VRevoluteJoint2D(drawSize=0.025)))
Joint(oGround, [0, 0, 0], oCrank, [-0.5*a, 0, 0])
Joint(oCrank, [0.5*a, 0, 0], oCoupler, [-0.5*b, 0, 0])
Joint(oCoupler, [0.5*b, 0, 0], oRocker, [0.5*c, 0, 0])
Joint(oRocker, [-0.5*c, 0, 0], oGround, [d, 0, 0])

#the drive: the rotation coordinate of the crank prescribed; the angle grows with the speed of the slider, without a jump
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
drive = {'speed': 2., 'time': 0., 'angle': 0.}
def CrankAngle(t):
    return drive['angle'] + drive['speed']*(t - drive['time'])
def SetSpeed(speed):
    t = mbs.systemData.GetTime()
    drive.update({'angle': CrankAngle(t), 'time': t, 'speed': speed})
oDrive = mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nCrank, coordinate=2))],
                                            offsetUserFunction=lambda mbs, t, itemNumber, offset: CrankAngle(t)))

#a torsional spring at the rocker, relaxed in the start configuration
mRocker = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nRocker, coordinate=2))
oSpring = mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mRocker], stiffness=0.,
                                               visualization=VCoordinateSpringDamper(show=False)))

#sensors: the rocker, the drive torque (minus the force of the drive constraint on its first marker), the coupler point
sOmega = mbs.AddSensor(SensorNode(nodeNumber=nRocker, outputVariableType=exu.OutputVariableType.Coordinates_t,
                                  storeInternal=True, name='rocker.omega'))
sAlpha = mbs.AddSensor(SensorNode(nodeNumber=nRocker, outputVariableType=exu.OutputVariableType.Coordinates_tt,
                                  storeInternal=True, name='rocker.alpha'))
sDriveForce = mbs.AddSensor(SensorObject(objectNumber=oDrive, outputVariableType=exu.OutputVariableType.Force))
sTorque = mbs.AddSensor(SensorUserFunction(sensorNumbers=[sDriveForce], storeInternal=True, name='drive torque',
                        sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration:
                                           [-mbs.GetSensorValues(sensorNumbers[0], configuration=configuration)]))
sCoupler = mbs.AddSensor(SensorBody(bodyNumber=oCoupler, localPosition=[couplerPoint[0], couplerPoint[1], 0],
                                    outputVariableType=exu.OutputVariableType.Position, storeInternal=True, name='coupler point'))
mbs.Assemble()

#sliders, in a column at the left side of the window
controls = WindowControls(SC, columnWidth=0.3, rowHeight=0.07, top=0.3)
sSpeed = controls.Slider('crank speed', minMax=[0., 8.], value=drive['speed'], format='= {:.2f} rad/s', function=SetSpeed)
def SetCouplerMass(mass):
    mbs.SetObjectParameter(oCoupler, 'mass', mass)
    mbs.SetObjectParameter(oCoupler, 'inertia', mass*b**2/12)
sMass = controls.Slider('coupler mass', minMax=[0.1, 5.], value=couplerMass, format='= {:.2f} kg', function=SetCouplerMass)
sStiffness = controls.Slider('rocker spring', minMax=[0., 20.], value=0., format='= {:.1f} Nm/rad',
                             function=lambda value: mbs.SetObjectParameter(oSpring, 'stiffness', value))

window = SC.visualizationSettings.view0.window
window.showScopes = True
window.scope0.sensors = [[sOmega, 2], [sAlpha, 2]]
window.scope0.timeHistory = 5
window.scope0.yLabel = 'rocker: rad/s, rad/s^2'
window.scope1.sensors = [[sTorque, 0]]
window.scope1.timeHistory = 5
window.scope1.yLabel = 'drive torque (Nm)'
window.scope2.sensors = [[sCoupler, 1, sCoupler, 0, 0]]
window.scope2.xLabel = 'x (m)'
window.scope2.yLabel = 'coupler point y (m)'
SC.visualizationSettings.sensors.traces.showPositionTrace = True
SC.visualizationSettings.sensors.traces.listOfPositionSensors = [sCoupler]
SC.visualizationSettings.sensors.traces.timeSpan = 5
SC.visualizationSettings.general.graphicsUpdateInterval = 0.02
SC.visualizationSettings.loads.show = False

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
    controls.SetState(sMass, 2., callFunction=True)
    controls.SetState(sStiffness, 10., callFunction=True)

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveKinematic(settings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

torque = mbs.GetSensorStoredData(sTorque)
exu.Print('drive torque between', min(torque[:, 1]), 'and', max(torque[:, 1]), 'Nm')
