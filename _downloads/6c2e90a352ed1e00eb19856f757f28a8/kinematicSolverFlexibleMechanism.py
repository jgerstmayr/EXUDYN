#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The kinematic solver on a mechanism with a flexible component: a planar slider-crank whose connecting rod
#           is a slender beam of ANCFCable2D elements, sagging under gravity, while a spring pushes the slider against
#           it, so that the rod is compressed and bends more. mbs.SolveKinematic computes the motion prescribed at the
#           crank; the beam follows the static equilibrium at each time point (quasi-static), its velocities and
#           accelerations are the time derivatives of that equilibrium, and the drive torque includes the inertia loads
#           (kineto-static). Sliders change the crank speed, the bending stiffness of the rod and the stiffness of the
#           spring; the scopes show the slider against a rigid rod, the drive torque and the deflection of the rod at
#           its middle. With the render window, the solver paces itself to real time.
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
from exudyn.beams import GenerateBeamElementsAlongLine
import exudyn.graphics as graphics
import numpy as np
import time

SC = exu.SystemContainer()
mbs = SC.AddSystem()

(r, L, g) = (0.2, 0.8, 9.81)         #crank radius, rod length, gravity
(massPerLength, EI, EA) = (1., 2., 1e5)
(sliderMass, springStiffness) = (0.5, 10.)
springLength = 0.5                   #the spring is relaxed at the slider position x = springLength

oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[
    graphics.CheckerBoard(point=[0.5, 0, -0.05], size=2.2, nTiles=22),
    graphics.Brick(centerPoint=[L, -0.05, 0], size=[2*r + 0.2, 0.02, 0.04], color=graphics.color.darkgrey)])))

#the crank, a rigid body in the plane, with its pivot at the origin
crankMass = 1.
nCrank = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5*r, 0, 0]))
oCrank = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nCrank, mass=crankMass, inertia=crankMass*r**2/12,
    visualization=VObjectRigidBody2D(graphicsData=[graphics.Brick(size=[r, 0.04, 0.03], color=graphics.color.red)])))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround)),
                                             mbs.AddMarker(MarkerBodyPosition(bodyNumber=oCrank, localPosition=[-0.5*r, 0, 0]))],
                              visualization=VRevoluteJoint2D(drawSize=0.03)))

#the connecting rod: 8 cable elements from the crank pin to the slider
rod = GenerateBeamElementsAlongLine(mbs, [r, 0, 0], [r + L, 0, 0], 8, gravity=[0, -g, 0],
                                    beamTemplate=ObjectANCFCable2D(massPerLength=massPerLength, bendingStiffness=EI,
                                                                   axialStiffness=EA,
                                                                   visualization=VObjectANCFCable2D(drawHeight=0.02)))
rodNodes = rod['nodes']
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oCrank, localPosition=[0.5*r, 0, 0])),
                                             mbs.AddMarker(MarkerNodePosition(nodeNumber=rodNodes[0]))],
                              visualization=VRevoluteJoint2D(drawSize=0.03)))

#the slider: a mass point on the x-axis, pinned to the end of the rod, pushed towards the crank by a spring
nSlider = mbs.AddNode(NodePoint2D(referenceCoordinates=[r + L, 0]))
mbs.AddObject(MassPoint2D(nodeNumber=nSlider, mass=sliderMass, visualization=VMassPoint2D(graphicsData=[
    graphics.Brick(size=[0.1, 0.06, 0.05], color=graphics.color.grey)])))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mbs.AddMarker(MarkerNodePosition(nodeNumber=rodNodes[-1])),
                                             mbs.AddMarker(MarkerNodePosition(nodeNumber=nSlider))],
                              visualization=VRevoluteJoint2D(drawSize=0.03)))
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
mSliderX = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nSlider, coordinate=0))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nSlider, coordinate=1))]))
oSpring = mbs.AddObject(CoordinateSpringDamper(markerNumbers=[mGround, mSliderX], stiffness=springStiffness,
                                               offset=springLength - (r + L), #relative to the reference position of the slider
                                               visualization=VCoordinateSpringDamper(show=False)))

#the drive: the rotation coordinate of the crank prescribed; the angle grows with the speed of the slider, without a jump
drive = {'speed': 1., 'time': 0., 'angle': 0.}
def CrankAngle(t):
    return drive['angle'] + drive['speed']*(t - drive['time'])
def SetSpeed(speed):
    t = mbs.systemData.GetTime()
    drive.update({'angle': CrankAngle(t), 'time': t, 'speed': speed})
oDrive = mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nCrank, coordinate=2))],
                                            offsetUserFunction=lambda mbs, t, itemNumber, offset: CrankAngle(t)))

#sensors: the slider and the slider of a rigid rod at the same crank angle, the drive torque (minus the force of the
#drive constraint on its first marker), the deflection of the middle of the rod from the line between its ends
sSlider = mbs.AddSensor(SensorNode(nodeNumber=nSlider, outputVariableType=exu.OutputVariableType.Position,
                                   storeInternal=True, name='slider'))
def RigidSlider(mbs, t, sensorNumbers, factors, configuration):
    phi = CrankAngle(t)
    return [r*np.cos(phi) + np.sqrt(L**2 - (r*np.sin(phi))**2)]
sRigid = mbs.AddSensor(SensorUserFunction(sensorUserFunction=RigidSlider, storeInternal=True, name='slider, rigid rod'))
sDriveForce = mbs.AddSensor(SensorObject(objectNumber=oDrive, outputVariableType=exu.OutputVariableType.Force))
sTorque = mbs.AddSensor(SensorUserFunction(sensorNumbers=[sDriveForce], storeInternal=True, name='drive torque',
                        sensorUserFunction=lambda mbs, t, sensorNumbers, factors, configuration:
                                           [-mbs.GetSensorValues(sensorNumbers[0], configuration=configuration)]))
def Deflection(mbs, t, sensorNumbers, factors, configuration):
    [p0, pMid, p1] = [np.array(mbs.GetNodeOutput(n, exu.OutputVariableType.Position, configuration=configuration))[0:2]
                      for n in [rodNodes[0], rodNodes[len(rodNodes)//2], rodNodes[-1]]]
    direction = (p1 - p0)/np.linalg.norm(p1 - p0)
    return [direction[0]*(pMid - p0)[1] - direction[1]*(pMid - p0)[0]] #positive to the left of the rod
sDeflection = mbs.AddSensor(SensorUserFunction(sensorUserFunction=Deflection, storeInternal=True, name='rod deflection'))
mbs.Assemble()

#sliders, in a column at the left side of the window
controls = WindowControls(SC, columnWidth=0.3, rowHeight=0.07, top=0.3)
sSpeed = controls.Slider('crank speed', minMax=[0., 4.], value=drive['speed'], format='= {:.2f} rad/s', function=SetSpeed)
def SetBendingStiffness(value):
    for element in rod['elements']:
        mbs.SetObjectParameter(element, 'bendingStiffness', value)
sEI = controls.Slider('rod EI', minMax=[1., 20.], value=EI, format='= {:.1f} Nm^2', function=SetBendingStiffness)
sSpring = controls.Slider('spring', minMax=[0., 20.], value=springStiffness, format='= {:.1f} N/m',
                          function=lambda value: mbs.SetObjectParameter(oSpring, 'stiffness', value))

window = SC.visualizationSettings.view0.window
window.showScopes = True
window.scope0.sensors = [[sSlider, 0], [sRigid, 0]]
window.scope0.timeHistory = 10
window.scope0.yLabel = 'slider x (m)'
window.scope1.sensors = [[sTorque, 0]]
window.scope1.timeHistory = 10
window.scope1.yLabel = 'drive torque (Nm)'
window.scope2.sensors = [[sDeflection, 0]]
window.scope2.timeHistory = 10
window.scope2.yLabel = 'deflection (m)'
SC.visualizationSettings.general.graphicsUpdateInterval = 0.02
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.nodes.show = False

withWindow = not exu.special.userInterface.suppressRenderer
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = 120 if withWindow else 3
settings.kinematicSolver.numberOfSteps = int(settings.kinematicSolver.endTime*50)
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
    controls.SetState(sEI, 1., callFunction=True)
    controls.SetState(sSpring, 20., callFunction=True)

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveKinematic(settings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

deflection = mbs.GetSensorStoredData(sDeflection)
exu.Print('rod deflection between', min(deflection[:, 1]), 'and', max(deflection[:, 1]), 'm')
