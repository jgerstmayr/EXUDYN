#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  two legged robots of a foot, a leg, a femoral and a body, side by side, bending and stretching their leg
#           and moving forward on their round foot: the foot of the first one a rolling disc in contact with the ground
#           (ObjectConnectorRollingDiscPenalty), the foot of the second one a cylinder of the width of the foot on the
#           plane of the ground (ObjectContactCylinderTriangle); their knee and hip joints follow desired angles by a PD
#           control of torsional spring-dampers, whose offsets the PreStepUserFunction sets; the sensors of the feet
#           show the differences of the two contact laws; the cylinder, with the impact models and the bristle friction
#           of the primitive contacts, is the recommended one. The friction of both is that of the pressing normal force
#           only, see the section on the cylinder and the rolling disc in the theory of contact. A robot on a round foot
#           without an ankle is an inverted pendulum: the control of the desired angles does not balance it, it topples
#           about 0.6 s after the end of this simulation, and a hop that lifts the foot off the ground makes it fall
#
# Author:   Johannes Gerstmayr
# Date:     2021-05-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


import exudyn as exu
#a local run must not open a plot window when windows are suppressed (#2477)
if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

from math import sin, cos, pi
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

g = [0,0,-9.81]     #gravity in m/s^2

#dimensions and masses
rFoot = 0.1
lLeg = 0.4
lFemoral = 0.4
dFoot = 0.05
dLeg = 0.04
dFemoral = 0.05
dBody = 0.2

massFoot = 0.1
massLeg = 0.3
massFemoral = 0.5
massBody = 4

inertiaFoot = InertiaCylinder(density=massFoot/(dFoot*rFoot**2*pi), length=dFoot, outerRadius=rFoot, axis=0)
inertiaLeg = InertiaCuboid(density=massLeg/(lLeg*dLeg**2), sideLengths=[dLeg, dLeg, lLeg])
inertiaFemoral = InertiaCuboid(density=massFemoral/(lFemoral*dFemoral**2), sideLengths=[dFemoral, dFemoral, lFemoral])
inertiaBody = InertiaCuboid(density=massBody/(dBody**3), sideLengths=[dBody,dBody,dBody])

#the contact of the foot with the ground, the same stiffness, damping and friction for both
cStiffness = 5e4 #spring stiffness: 50N==>F/k = u = 0.001m (penetration)
cDamping = cStiffness*0.05 #think on a one-mass spring damper
friction = 0.8
frictionZone = 1e-2

#the ground, and the plane of the cylinder contact
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0,0,0], size=4)])
markerGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=[0,0,0]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the PD control of the joints and the desired angles, the same for both robots
pControl = 300
dControl = 5
t0Leg = 1.5
t1Leg = 0.5+t0Leg
t0Leg2 = 2
t1Leg2 = 0.15+t0Leg2

ang = 20 #the bending of the knee; from about 30 the foot leaves the ground, and the robot falls
phiEnd = 2*ang*pi/180
phiEnd2 = -2*ang*pi/180

f=1
dt0=0.05*f
dt1=0.2*f+dt0
dt2=0.1*f+dt1

def SmoothStepDerivative(x, x0, x1, value0, value1):
    loadValue = 0
    if x > x0 and x < x1:
        dx = x1-x0
        loadValue = (value1-value0) * 0.5*(pi/dx*sin((x-x0)/dx*pi))
    return loadValue

#the leg angle: bending, stretching (the hop) and two short bendings in the air
legSteps = [(t0Leg, t1Leg, phiEnd), (t0Leg2, t1Leg2, phiEnd2),
            (t1Leg2+dt0, t1Leg2+dt1, phiEnd), (t1Leg2+dt1, t1Leg2+dt2, phiEnd2),
            (t1Leg2+dt0+dt2, t1Leg2+dt1+dt2, phiEnd), (t1Leg2+dt1+dt2, t1Leg2+dt2+dt2, phiEnd2)]
def PhiLeg(t):
    return sum(SmoothStep(t, t0, t1, 0, phi) for (t0, t1, phi) in legSteps)
def PhiLeg_t(t):
    return sum(SmoothStepDerivative(t, t0, t1, 0, phi) for (t0, t1, phi) in legSteps)

pControlFemoral = 300
dControlFemoral = 5
t0Femoral = 0
t1Femoral = 0.5+t0Femoral
phiEndFemoral = -5*pi/180 #the lean of the body at the start: backwards, so that the robot moves forward

def PhiFemoral(t):
    return (SmoothStep(t, t0Femoral, t1Femoral, 0, phiEndFemoral) + SmoothStep(t, 1.5, 2, 0, -2*phiEndFemoral) - 0.5*PhiLeg(t))
def PhiFemoral_t(t):
    return (SmoothStepDerivative(t, t0Femoral, t1Femoral, 0, phiEndFemoral) + SmoothStepDerivative(t, 1.5, 2, 0, -2*phiEndFemoral)
            - 0.5*PhiLeg_t(t))

#%%++++++++++++++++++++++++++++++++++++++++++++++++
def CreateRobot(mbs, footContact, x, color):
    """a robot at the position x (it hops in the y-z plane) with the foot contact 'rollingDisc' or 'cylinder'; returns a dict of its items"""
    zFoot = rFoot #the foot touches the ground
    bodies = []
    for (inertia, z, graphicsBody) in [
            (inertiaFoot, zFoot, graphics.Brick(size=[dFoot*1.1,0.7*rFoot,0.7*rFoot], color=graphics.color.lightred)),
            (inertiaLeg, zFoot+0.5*lLeg, graphics.Brick(size=[dLeg, dLeg, lLeg], color=graphics.color.steelblue)),
            (inertiaFemoral, zFoot+lLeg+0.5*lFemoral, graphics.Brick(size=[dFemoral, dFemoral, lFemoral], color=graphics.color.lightgrey)),
            (inertiaBody, zFoot+lLeg+lFemoral+0.5*dBody, graphics.Brick(size=[dBody,dBody,dBody], color=color))]:
        bodies += [mbs.CreateRigidBody(inertia=inertia, nodeType=exu.NodeType.RotationEulerParameters, referencePosition=[x,0,z],
                                       gravity=g, graphicsDataList=[graphicsBody])]
    [bFoot, bLeg, bFemoral, bBody] = bodies

    markerFoot = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFoot, localPosition=[0,0,0]))
    if footContact == 'rollingDisc':
        nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0,0,0], numberOfDataCoordinates=3))
        oContact = mbs.AddObject(ObjectConnectorRollingDiscPenalty(markerNumbers=[markerGround, markerFoot], nodeNumber=nData,
                                 discRadius=rFoot, dryFriction=[friction]*2, dryFrictionProportionalZone=frictionZone,
                                 rollingViscousFriction=0.2, contactStiffness=cStiffness, contactDamping=cDamping,
                                 visualization=VObjectConnectorRollingDiscPenalty(discWidth=dFoot, color=graphics.color.blue)))
    else:
        #the axis of the cylinder is the local z axis of its marker: turned to the x axis of the foot
        mFootCylinder = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFoot, localHT=HTrotateY(0.5*pi)))
        nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0]*12, numberOfDataCoordinates=12))
        oContact = mbs.AddObject(ObjectContactCylinderTriangle(markerNumbers=[mFootCylinder, markerGround], nodeNumber=nData,
                                 cylinderRadius=rFoot, cylinderLength=dFoot,
                                 trianglePoints=exu.Vector3DList([[0,0,0],[1,0,0],[0,1,0]]), infinitePlane=True,
                                 contactStiffness=cStiffness, contactDamping=cDamping,
                                 dynamicFriction=friction, frictionProportionalZone=frictionZone, rollingViscousFriction=0.2,
                                 visualization=VObjectContactCylinderTriangle(show=True)))

    #the joints: the foot fixed to the leg, the knee and the hip about the x axis
    aR = 0.02
    aL = 0.1
    mbs.AddObject(GenericJoint(markerNumbers=[markerFoot, mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localPosition=[0,0,-0.5*lLeg]))],
                               constrainedAxes=[1,1,1,1,1,1], visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localPosition=[0,0, 0.5*lLeg])),
                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localPosition=[0,0,-0.5*lFemoral]))],
                               constrainedAxes=[1,1,1,0,1,1], visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localPosition=[0,0, 0.5*lFemoral])),
                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=bBody, localPosition=[0,0,-0.5*dBody]))],
                               constrainedAxes=[1,1,1,0,1,1], visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))

    #the PD control as torsional spring-dampers about the x axes of the joints (the z axes of these markers), whose
    #offsets follow the desired angles: the solver has their Jacobian, which torques computed from sensors in a load
    #user function do not give, and the run is about 5 times faster
    def MarkerX(body, z):
        return mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=HomogeneousTransformation(RotationMatrixY(0.5*pi), [0,0,z])))
    oControlLeg = mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[MarkerX(bLeg, 0.5*lLeg), MarkerX(bFemoral, -0.5*lFemoral)],
                                stiffness=pControl, damping=dControl, visualization=VObjectConnectorTorsionalSpringDamper(show=False)))
    oControlFemoral = mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[MarkerX(bFemoral, 0.5*lFemoral), MarkerX(bBody, -0.5*dBody)],
                                    stiffness=pControlFemoral, damping=dControlFemoral, visualization=VObjectConnectorTorsionalSpringDamper(show=False)))

    #the sensors of the foot: its position and velocity, the force of the ground on it (by the contact item, in global
    #coordinates); the height of the body shows when the robot falls
    robot = {'oContact':oContact, 'oControlLeg':oControlLeg, 'oControlFemoral':oControlFemoral}
    robot['sFootPosition'] = mbs.AddSensor(SensorBody(bodyNumber=bFoot, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    robot['sFootVelocity'] = mbs.AddSensor(SensorBody(bodyNumber=bFoot, outputVariableType=exu.OutputVariableType.Velocity, storeInternal=True))
    robot['sBodyPosition'] = mbs.AddSensor(SensorBody(bodyNumber=bBody, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    if footContact == 'rollingDisc':
        #ForceLocal of the disc: lateral, longitudinal and normal in the frame of the contact point, the force on the disc
        robot['sContactForce'] = mbs.AddSensor(SensorObject(objectNumber=oContact, outputVariableType=exu.OutputVariableType.ForceLocal, storeInternal=True))
    else:
        #Force of the cylinder contact: the force on marker 0, the foot, in global coordinates
        robot['sContactForce'] = mbs.AddSensor(SensorObject(objectNumber=oContact, outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
    return robot

#the robot with the rolling disc (green) at x=-0.4, the one with the cylinder (orange) at x=0.4
robots = [CreateRobot(mbs, 'rollingDisc', -0.4, graphics.color.green),
          CreateRobot(mbs, 'cylinder', 0.4, graphics.color.orange)]

def PreStepControl(mbs, t):
    for robot in robots:
        mbs.SetObjectParameter(robot['oControlLeg'], 'offset', PhiLeg(t))
        mbs.SetObjectParameter(robot['oControlLeg'], 'velocityOffset', PhiLeg_t(t))
        mbs.SetObjectParameter(robot['oControlFemoral'], 'offset', PhiFemoral(t))
        mbs.SetObjectParameter(robot['oControlFemoral'], 'velocityOffset', PhiFemoral_t(t))
    return True
mbs.SetPreStepUserFunction(PreStepControl)

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#simulate:
mbs.Assemble()

simulationSettings = exu.SimulationSettings() #takes currently set values or default values

tEnd = 3
h=0.0002  #use small step size to detext contact switching

simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.write= False
simulationSettings.solution.storeInternal = True
simulationSettings.solution.sensors.writePeriod = 0.0005
simulationSettings.timeIntegration.verboseMode = 1

simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.6
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations=True

SC.visualizationSettings.nodes.show = True
SC.visualizationSettings.nodes.drawSimplified  = False
SC.visualizationSettings.nodes.showBasis = True
SC.visualizationSettings.nodes.basisSize = 0.015

SC.visualizationSettings.openGL.light0.shadow = 0.25
SC.visualizationSettings.openGL.advanced.initialModelRotation = (RotationMatrixX(-1.3)@RotationMatrixZ(-1.2)).T.tolist() #a view from the side
SC.visualizationSettings.contact.show.cylinders = True

useGraphics = True
if useGraphics:
    SC.renderer.Start()
    SC.renderer.RestoreSavedState()
    SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)

mbs.SolutionViewer()

if useGraphics:
    SC.renderer.Stop() #safely close rendering window!

    #the feet of both robots: the horizontal position, the force of the ground (the normal force of the disc is its
    #third local component, of the cylinder the global z component)
    [disc, cylinder] = robots
    mbs.PlotSensor(sensorNumbers=[disc['sFootPosition'], cylinder['sFootPosition']], components=[1,1],
                   labels=['foot y, rolling disc', 'foot y, cylinder'])
    mbs.PlotSensor(sensorNumbers=[disc['sContactForce'], cylinder['sContactForce']], components=[2,2],
                   labels=['normal force, rolling disc', 'normal force, cylinder'], newFigure=True)
    mbs.PlotSensor(sensorNumbers=[disc['sBodyPosition'], cylinder['sBodyPosition']], components=[2,2],
                   labels=['body z, rolling disc', 'body z, cylinder'], newFigure=True)
