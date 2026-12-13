#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Three joints with the features of their axes, given by JointAxisFeatures to the Create function of the
#           joint: a door on a revolute joint, closed by a preloaded spring against a stop on one side only, which it
#           hits after it was pushed open; an arm on a revolute joint driven by a PD servo with backlash and
#           friction, its set value written into the connector of the axis, found in createInfo of the joint; a
#           pendulum hanging from a universal joint (CreateGenericJoint with two free rotations), with a spring on
#           each axis and a limit on one side of the second.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface, rigidBodyUtilities and JointAxisFeatures
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the functions of the C++ code, the same bits on every platform

SC = exu.SystemContainer()
mbs = SC.AddSystem()

gravity = [0, -9.81, 0]
gGround = graphics.CheckerBoard(point=[1.2, -0.3, 0], normal=[0, 1, 0], size=4, nTiles=16)
oGround = mbs.CreateGround(graphicsDataList=[gGround])

#1) the door: a hinge about the vertical axis; the spring closes it towards -0.2, the stop at 0 holds it closed and
#   there is no stop on the open side (limitsUpper=None); pushed open at the start, it swings back and hits the stop
door = [0.5, 0.6, 0.02]
oDoor = mbs.CreateRigidBody(inertia=InertiaCuboid(500, door), referencePosition=[0.5*door[0], 0.3, 0],
                            initialAngularVelocity=[0, 3, 0], initialVelocity=[0, 0, -1.5*door[0]], gravity=gravity,
                            graphicsDataList=[graphics.Brick(size=door, color=graphics.color.brown)])
doorAxis = JointAxisFeatures(stiffness=4, damping=0.1, offset=-0.2, limitsLower=0, limitsStiffness=1e4,
                             impactModel=exu.ContactImpactModel.HuntCrossley, restitutionCoefficient=0.5)
oHinge = mbs.CreateRevoluteJoint(name='door', itemNumbers=[oGround, oDoor], position=[0, 0.3, 0], axis=[0, 1, 0],
                                 axisFeatures=doorAxis, axisRadius=0.02, axisLength=0.7)

#2) the arm: a PD servo with backlash and friction; its set value is the offset of the connector of the axis
arm = [0.06, 0.5, 0.06]
oArm = mbs.CreateRigidBody(inertia=InertiaCuboid(2700, arm), referencePosition=[1.4, 0.65, 0], gravity=gravity,
                           graphicsDataList=[graphics.Brick(size=arm, color=graphics.color.dodgerblue)])
armAxis = JointAxisFeatures(stiffness=40, damping=1, backlash=0.08, backlashStiffness=2e3, backlashDamping=5,
                            dynamicFriction=0.3, stickingStiffness=1e4, stickingDamping=20)
oArmJoint = mbs.CreateRevoluteJoint(name='arm', itemNumbers=[oGround, oArm], position=[1.4, 0.9, 0], axis=[0, 0, 1],
                                    axisFeatures=armAxis, axisRadius=0.02, axisLength=0.1)
oArmServo = oArmJoint.createInfo.axisConnectorNumber #the connector of the axis, with the servo, backlash and friction

def PreStepUserFunction(mbs, t):
    mbs.SetObjectParameter(oArmServo, 'offset', 0.8*cMath.sin(2*t))         #the set angle
    mbs.SetObjectParameter(oArmServo, 'velocityOffset', 1.6*cMath.cos(2*t)) #its rate
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

#3) the pendulum on a universal joint: the rotation about x turns with the ground, the one about z with the pendulum;
#   a spring on each axis, and a limit of the second at -0.3 only
pendulum = [0.05, 0.6, 0.05]
pPendulum = np.array([2.4, 0.6, 0])
pJoint = np.array([2.4, 0.9, 0])
omega0 = np.array([1.5, 0, 1.2]) #about the two free axes
oPendulum = mbs.CreateRigidBody(inertia=InertiaCuboid(7800, pendulum), referencePosition=pPendulum, gravity=gravity,
                                initialAngularVelocity=omega0, initialVelocity=np.cross(omega0, pPendulum - pJoint),
                                graphicsDataList=[graphics.Brick(size=pendulum, color=graphics.color.orange),
                                                  graphics.Sphere(point=[0, -0.3, 0], radius=0.06, color=graphics.color.red)])
oCardan = mbs.CreateGenericJoint(name='cardan', itemNumbers=[oGround, oPendulum], position=pJoint,
                                 constrainedAxes=[1,1,1, 0,1,0], axesRadius=0.02, axesLength=0.12,
                                 axisFeatures={3: JointAxisFeatures(stiffness=2, damping=0.02),
                                               5: JointAxisFeatures(stiffness=2, damping=0.02, limitsLower=-0.3, limitsStiffness=1e4)})

#the joint coordinates of the axes: the angle of the door, of the arm, the two angles of the universal joint
sensors = [mbs.AddSensor(SensorMarker(markerNumber=marker, outputVariableType=exu.OutputVariableType.Coordinates,
                                      storeInternal=True, name=name))
           for (marker, name) in [(oHinge.createInfo.axisMarkerNumber, 'door angle'),
                                  (oArmJoint.createInfo.axisMarkerNumber, 'arm angle'),
                                  (oCardan.createInfo.axisMarkerNumber3, 'cardan angle x'),
                                  (oCardan.createInfo.axisMarkerNumber5, 'cardan angle z')]]

mbs.Assemble()

tEnd = 4
stepSize = 1e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = True #steps to the contacts of the stops
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.sensors.writePeriod = 2e-3

SC.visualizationSettings.view0.scene.drawWorldBasis = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.connectors.showJointAxes = True
SC.visualizationSettings.openGL.advanced.initialModelRotation = RotationMatrixX(-0.35) @ RotationMatrixY(-0.5) #from the front, above
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.position = [0.4, 2, 1.5, 0]
SC.visualizationSettings.openGL.light0.lightRadius = 0.1   #soft shadows in the raytracer
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]

mbs.SolveDynamic(simulationSettings)

for sensor in sensors:
    data = mbs.GetSensorStoredData(sensor)
    exu.Print(mbs.GetSensor(sensor)['name'], ': final', data[-1, 1], ', range', np.min(data[:, 1]), np.max(data[:, 1]))

mbs.SolutionViewer()

mbs.PlotSensor(sensors, closeAll=True)
