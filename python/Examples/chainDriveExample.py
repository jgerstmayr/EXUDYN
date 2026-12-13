#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A roller chain drive of chain 08B: a driver of 17 teeth, a driven sprocket of 25 teeth with a viscous
#           load, and a tensioner sprocket of 12 teeth on a spring-loaded arm in the slack span; the sprockets with
#           the tooth form of DIN 8196 (exudyn.machines.RollerChainSprocket), the chain initialized by
#           exudyn.machines.RollerChainDrive with its rollers in the seats, the contacts by ObjectContactCurveCircles
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2024-11-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
#a local run must not open a plot window when windows are suppressed (#2477)
if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.machines import RollerChain, RollerChainSprocket, RollerChainDrive
from exudyn.cMath import norm, pi, cos, sin
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

chain = RollerChain.FromStandard('08B')
p = chain.pitch
#the sprockets in the order around the chain, which turns clockwise about each ('L'): the driver, the driven sprocket
#and the tensioner inside the lower span, which it presses outwards
sprocketDriver = RollerChainSprocket(chain, 17)
sprocketDriven = RollerChainSprocket(chain, 25)
sprocketTensioner = RollerChainSprocket(chain, 12)
centers = [[0, 0], [0.32, 0], [0.16, -0.028]]
def Drive(centers, nLinks=None):
    return RollerChainDrive(chain, [[sprocketDriver, centers[0], 'L'], [sprocketDriven, centers[1], 'L'],
                                    [sprocketTensioner, centers[2], 'L']], nLinks=nLinks,
                            slackSpan=2, slackSide=[0, -1]) #the slack between the tensioner and the driver, hanging
#the tensioner turns on an arm about a pivot beside it; it starts as low as the chain of the upper position allows, so
#that the chain is nearly taut and does not swing at the start
pivot = [centers[2][0] - 0.08, centers[2][1]]
armLength = norm(np.array(centers[2]) - pivot)
nLinks = Drive(centers).nLinks
armAngle = 0.
for i in range(1, 200):
    angle = -0.005*i #lower, clockwise about the pivot
    try:
        Drive(centers[0:2] + [[pivot[0] + armLength*cos(angle), pivot[1] + armLength*sin(angle)]], nLinks)
        armAngle = angle
    except ValueError: #the chain is too short
        break
centers[2] = [pivot[0] + armLength*cos(armAngle), pivot[1] + armLength*sin(armAngle)]
drive = Drive(centers, nLinks)
exu.Print('chain 08B:', drive.nLinks, 'links; the slack span of', drive.slackLinks, 'links for a chord of',
          round(drive.slackChord/p, 3), 'pitches; the tensioner arm at', round(armAngle*180/pi, 1), 'degrees')

tEnd = 2
stepSize = 5e-5 #the stiff contact: with 1e7 the rollers sink into the teeth and are thrown out
omegaDriver = 2*pi #rad/s after a ramp, counterclockwise (the constraint gives the negative offset to the coordinate): the driver pulls the upper span and leaves the slack below
g = [0, -9.81, 0]

ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.16, -0.12, -0.03], size=0.6)])
markers = []
bodies = []
for (k, sprocket) in enumerate(drive.sprockets):
    center = drive.centers[k]
    width = chain.toothWidth
    gList = [graphics.RollerChainSprocket(sprocket, boreRadius=0.008, color=graphics.color.lightgrey, addEdges=True),
             graphics.Brick(centerPoint=[0.5*sprocket.pitchRadius, 0, 0], size=[0.6*sprocket.pitchRadius, 0.004, 1.2*width],
                            color=graphics.color.red)]
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[center[0], center[1], drive.phases[k]]))
    radius = 0.5*sprocket.tipDiameter
    mass = 7850*pi*radius**2*width
    body = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=mass, inertia=0.5*mass*radius**2,
                                           visualization=VObjectRigidBody2D(graphicsData=gList)))
    bodies.append(body)
    markers.append(mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)))

#the driver and the driven sprocket turn about their centers
for k in [0, 1]:
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=centers[k] + [0])))
    mbs.AddObject(RevoluteJoint2D(markerNumbers=[mGround, markers[k]], visualization=VRevoluteJoint2D(drawSize=0.01)))
    if k == 0: #the driver: its speed with a ramp
        nGround = mbs.AddNode(NodePointGround())
        mCoordinates = [mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                        mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.GetObject(bodies[0])['nodeNumber'], coordinate=2))]
        mbs.AddObject(CoordinateConstraint(markerNumbers=mCoordinates, velocityLevel=True,
                      offsetUserFunction_t=lambda mbs, t, itemNumber, lOffset: SmoothStep(t, 0, 0.3, 0, -omegaDriver),
                      visualization=VCoordinateConstraint(show=False)))
    else: #the load: a viscous torque
        mbs.AddObject(TorsionalSpringDamper(markerNumbers=[mGround, markers[k]], damping=0.05,
                                            visualization=VTorsionalSpringDamper(show=False)))

#the arm of the tensioner, pressed against the chain by a torsional spring
nArm = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[pivot[0], pivot[1], armAngle]))
arm = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nArm, mass=0.1, inertia=0.1*armLength**2/3,
                    visualization=VObjectRigidBody2D(graphicsData=[graphics.Brick(centerPoint=[0.5*armLength, 0, -0.012],
                                                                   size=[armLength, 0.008, 0.004], color=graphics.color.steelblue)])))
mPivotGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=pivot + [0])))
mPivotArm = mbs.AddMarker(MarkerBodyRigid(bodyNumber=arm))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mPivotGround, mPivotArm], visualization=VRevoluteJoint2D(drawSize=0.01)))
mArmEnd = mbs.AddMarker(MarkerBodyRigid(bodyNumber=arm, localHT=exu.HT(translation=[armLength, 0, 0])))
mbs.AddObject(RevoluteJoint2D(markerNumbers=[mArmEnd, markers[2]], visualization=VRevoluteJoint2D(drawSize=0.01)))
mbs.AddObject(TorsionalSpringDamper(markerNumbers=[mPivotGround, mPivotArm], stiffness=40, damping=1,
                                    offset=armAngle - 0.25*pi, #the spring turns the arm clockwise, the tensioner into the chain
                                    visualization=VTorsionalSpringDamper(show=False)))

items = drive.CreateItems(mbs, markers, contactStiffness=1e8, contactDamping=1e4, dynamicFriction=0.1,
                          frictionProportionalZone=1e-2, gravity=g)

sensors = [mbs.AddSensor(SensorBody(bodyNumber=b, storeInternal=True, outputVariableType=exu.OutputVariableType.AngularVelocity))
           for b in bodies[0:2]]
sensorTensioner = mbs.AddSensor(SensorBody(bodyNumber=arm, storeInternal=True, outputVariableType=exu.OutputVariableType.Rotation))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.write = True
simulationSettings.solution.file.writePeriod = 0.005
simulationSettings.solution.sensors.writePeriod = 1e-3
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.newton.useModifiedNewton = False #the analytic Jacobian of the contacts is cheap
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.show.statistics = True

SC.visualizationSettings.view0.window.renderWindowSize = [1600, 1000]
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.view0.scene.drawWorldBasis = False

SC.renderer.Start()
SC.renderer.DoIdleTasks()

mbs.SolveDynamic(simulationSettings)

SC.renderer.DoIdleTasks()
SC.renderer.Stop()

#the driven sprocket turns with 17/25 of the driver's speed
data = [mbs.GetSensorStoredData(s) for s in sensors]
half = data[0][:, 0] > 0.5*tEnd
exu.Print('mean speed ratio', np.mean(data[1][half, 3])/np.mean(data[0][half, 3]), ', z1/z2 =', 17/25)
mbs.PlotSensor(sensors, components=[2, 2], labels=['driver', 'driven'], closeAll=True)

mbs.SolutionViewer()
