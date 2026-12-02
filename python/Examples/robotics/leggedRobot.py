#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  a legged robot of a foot, a leg, a femoral and a body, standing and hopping on its foot, a rolling disc in contact
#           with the ground (ObjectConnectorRollingDiscPenalty); its knee and hip joints follow desired angles by a PD
#           control of torsional spring-dampers, whose offsets the PreStepUserFunction sets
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
from exudyn.itemInterface import *
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

from math import sin, cos, pi
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

phi0 = 0
g = [0,0,-9.81]     #gravity in m/s^2

# initialRotation = RotationMatrixY(phi0)
# omega0 = [40,0,0*1800/180*np.pi]                   #initial angular velocity around z-axis
# v0 = Skew(omega0) @ initialRotation @ [0,0,r]   #initial angular velocity of center point

#mass assumptions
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

#p0 = [0,0,rFoot] #origin of disc center point at reference, such that initial contact point is at [0,0,0]

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#inertia assumptions:
inertiaFoot = InertiaCylinder(density=massFoot/(dFoot*rFoot**2*pi), length=dFoot, outerRadius=rFoot, axis=0)
inertiaLeg = InertiaCuboid(density=massLeg/(lLeg*dLeg**2), sideLengths=[dLeg, dLeg, lLeg])
inertiaFemoral = InertiaCuboid(density=massFemoral/(lFemoral*dFemoral**2), sideLengths=[dFemoral, dFemoral, lFemoral])
inertiaBody = InertiaCuboid(density=massBody/(dBody**3), sideLengths=[dBody,dBody,dBody])

graphicsFoot = graphics.Brick(centerPoint=[0,0,0],size=[dFoot*1.1,0.7*rFoot,0.7*rFoot], color=graphics.color.lightred)
graphicsLeg = graphics.Brick(centerPoint=[0,0,0],size=[dLeg, dLeg, lLeg], color=graphics.color.steelblue)
graphicsFemoral = graphics.Brick(centerPoint=[0,0,0],size=[dFemoral, dFemoral, lFemoral], color=graphics.color.lightgrey)
graphicsBody = graphics.Brick(centerPoint=[0,0,0],size=[dBody,dBody,dBody], color=graphics.color.green)

z0 = 0*0.1 #initial offset
#foot, lower leg, femoral
dictFoot = mbs.CreateRigidBody(
              inertia=inertiaFoot, 
              nodeType=exu.NodeType.RotationEulerParameters, 
              referencePosition=[0,0,rFoot+z0],
              gravity=g, 
              graphicsDataList=[graphicsFoot],
              returnDict=True)
[nFoot, bFoot] = [dictFoot['nodeNumber'], dictFoot['bodyNumber']]

dictLeg = mbs.CreateRigidBody(
              inertia=inertiaLeg, 
              nodeType=exu.NodeType.RotationEulerParameters, 
              referencePosition=[0,0,0.5*lLeg+rFoot+z0], 
              gravity=g, 
              graphicsDataList=[graphicsLeg],
              returnDict=True)
[nLeg, bLeg] = [dictLeg['nodeNumber'], dictLeg['bodyNumber']]

dictFemoral = mbs.CreateRigidBody(
              inertia=inertiaFemoral, 
              nodeType=exu.NodeType.RotationEulerParameters, 
              referencePosition=[0,0,0.5*lFemoral + lLeg+rFoot+z0], 
              gravity=g, 
              graphicsDataList=[graphicsFemoral],
              returnDict=True)
[nFemoral, bFemoral] = [dictFemoral['nodeNumber'], dictFemoral['bodyNumber']]

dictBody = mbs.CreateRigidBody(
              inertia=inertiaBody, 
              nodeType=exu.NodeType.RotationEulerParameters, 
              referencePosition=[0,0,0.5*dBody + lFemoral + lLeg+rFoot+z0], 
              gravity=g, 
              graphicsDataList=[graphicsBody],
              returnDict=True)
[nBody, bBody] = [dictBody['nodeNumber'], dictBody['bodyNumber']]



#%%++++++++++++++++++++++++++++++++++++++++++++++++
#ground body and marker
gGround = graphics.CheckerBoard(point=[0,0,0], size=4)
oGround = mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[gGround])))
markerGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=[0,0,0]))

#markers for rigid bodies:
markerFoot = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFoot, localPosition=[0,0,0]))

markerLegA = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localPosition=[0,0,-0.5*lLeg]))
markerLegB = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localPosition=[0,0, 0.5*lLeg]))

markerFemoralA = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localPosition=[0,0,-0.5*lFemoral]))
markerFemoralB = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localPosition=[0,0, 0.5*lFemoral]))

markerBodyA = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bBody, localPosition=[0,0,-0.5*dBody]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the contact of the foot with the ground, two options: a rolling disc (ObjectConnectorRollingDiscPenalty), or a
#cylinder of the width of the foot on the plane of the ground (ObjectContactCylinderTriangle with infinitePlane), the
#contact of the primitives with their impact models; the cylinder follows the disc until the robot hops, then its foot
#slides back further at the take-off and the robot falls over - under investigation (#3846), so the disc is the default
footContact = 'rollingDisc' #or 'cylinder'
cStiffness = 5e4 #spring stiffness: 50N==>F/k = u = 0.001m (penetration)
cDamping = cStiffness*0.05 #think on a one-mass spring damper
if footContact == 'rollingDisc':
    nGeneric = mbs.AddNode(NodeGenericData(initialCoordinates=[0,0,0], numberOfDataCoordinates=3))
    oRolling=mbs.AddObject(ObjectConnectorRollingDiscPenalty(markerNumbers=[markerGround, markerFoot],
                                                             nodeNumber = nGeneric,
                                                             discRadius=rFoot,
                                                             dryFriction=[0.8,0.8],
                                                             dryFrictionProportionalZone=1e-2,
                                                             rollingViscousFriction=0.2,
                                                             contactStiffness=cStiffness,
                                                             contactDamping=cDamping,
                                                             visualization=VObjectConnectorRollingDiscPenalty(discWidth=dFoot, color=graphics.color.blue)))
else:
    #the axis of the cylinder is the local z axis of its marker: turned to the x axis of the foot
    mFootCylinder = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFoot, localHT=HTrotateY(0.5*pi)))
    nGeneric = mbs.AddNode(NodeGenericData(initialCoordinates=[0]*12, numberOfDataCoordinates=12))
    oRolling = mbs.AddObject(ObjectContactCylinderTriangle(markerNumbers=[mFootCylinder, markerGround], nodeNumber=nGeneric,
                                                           cylinderRadius=rFoot, cylinderLength=dFoot,
                                                           trianglePoints=exu.Vector3DList([[0,0,0],[1,0,0],[0,1,0]]), infinitePlane=True,
                                                           contactStiffness=cStiffness, contactDamping=cDamping,
                                                           dynamicFriction=0.8, frictionProportionalZone=1e-2, rollingViscousFriction=0.2,
                                                           visualization=VObjectContactCylinderTriangle(show=True)))

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#add joints to legs:
aR = 0.02 
aL = 0.1                                                                                                          
oJointLeg = mbs.AddObject(GenericJoint(markerNumbers=[markerFoot, markerLegA],
                                       constrainedAxes=[1,1,1,1,1,1],
                                       visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
oJointFemoral = mbs.AddObject(GenericJoint(markerNumbers=[markerLegB, markerFemoralA],
                                       constrainedAxes=[1,1,1,0,1,1],
                                       visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
oJointBody = mbs.AddObject(GenericJoint(markerNumbers=[markerFemoralB, markerBodyA],
                                        constrainedAxes=[1,1,1,1*0,1,1],
                                        visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))


def SmoothStepDerivative(x, x0, x1, value0, value1): 
    loadValue = 0

    if x > x0 and x < x1:
        dx = x1-x0
        loadValue = (value1-value0) * 0.5*(pi/dx*sin((x-x0)/dx*pi)) 
    return loadValue

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the PD control of the joints and the desired angles
pControl = 50*2
dControl = 5
t0Leg = 1.5
t1Leg = 0.5+t0Leg
t0Leg2 = 2
t1Leg2 = 0.15+t0Leg2

ang = 30
phiEnd = 2*ang*pi/180
phiEnd2 = -2*ang*pi/180

f=1
dt0=0.05*f
dt1=0.2*f+dt0
dt2=0.1*f+dt1

def phiLeg(t):
    return (SmoothStep(t, t0Leg, t1Leg, 0, phiEnd) + 
            SmoothStep(t, t0Leg2, t1Leg2, 0, phiEnd2) +
            SmoothStep(t, t1Leg2+dt0, t1Leg2+dt1, 0, phiEnd) +
            SmoothStep(t, t1Leg2+dt1, t1Leg2+dt2, 0, phiEnd2) +
            SmoothStep(t, t1Leg2+dt0+dt2, t1Leg2+dt1+dt2, 0, phiEnd) +
            SmoothStep(t, t1Leg2+dt1+dt2, t1Leg2+dt2+dt2, 0, phiEnd2)
            )
def phiLeg_t(t):
    return (SmoothStepDerivative(t, t0Leg, t1Leg, 0, phiEnd) + 
            SmoothStepDerivative(t, t0Leg2, t1Leg2, 0, phiEnd2) +
            SmoothStepDerivative(t, t1Leg2+dt0, t1Leg2+dt1, 0, phiEnd) +
            SmoothStepDerivative(t, t1Leg2+dt1, t1Leg2+dt2, 0, phiEnd2) +
            SmoothStepDerivative(t, t1Leg2+dt0+dt2, t1Leg2+dt1+dt2, 0, phiEnd) +
            SmoothStepDerivative(t, t1Leg2+dt1+dt2, t1Leg2+dt2+dt2, 0, phiEnd2)
            )

pControlFemoral = 50*2
dControlFemoral = 5
t0Femoral = 0
t1Femoral = 0.5+t0Femoral
phiEndFemoral = 9.5*pi/180
phiEndFemoral2 = -ang*pi/180-phiEndFemoral 

def PhiFemoral(t):
    return (SmoothStep(t, t0Femoral, t1Femoral, 0, phiEndFemoral) + SmoothStep(t, 1.5, 2, 0, -2*phiEndFemoral) - 0.5*phiLeg(t))
def PhiFemoral_t(t):
    return (SmoothStepDerivative(t, t0Femoral, t1Femoral, 0, phiEndFemoral) + SmoothStepDerivative(t, 1.5, 2, 0, -2*phiEndFemoral)
            - 0.5*phiLeg_t(t))

#the PD control as torsional spring-dampers about the x axes of the joints (the z axes of these markers), whose offsets
#follow the desired angles: the solver has their Jacobian, which torques computed from sensors in a load user function
#do not give, and the run is about 5 times faster
mLegX = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localHT=HomogeneousTransformation(RotationMatrixY(0.5*pi), [0,0, 0.5*lLeg])))
mFemoralAX = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localHT=HomogeneousTransformation(RotationMatrixY(0.5*pi), [0,0,-0.5*lFemoral])))
mFemoralBX = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localHT=HomogeneousTransformation(RotationMatrixY(0.5*pi), [0,0, 0.5*lFemoral])))
mBodyX = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bBody, localHT=HomogeneousTransformation(RotationMatrixY(0.5*pi), [0,0,-0.5*dBody])))
oControlLeg = mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[mLegX, mFemoralAX], stiffness=pControl, damping=dControl,
                                                                  visualization=VObjectConnectorTorsionalSpringDamper(show=False)))
oControlFemoral = mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[mFemoralBX, mBodyX], stiffness=pControlFemoral,
                                                                      damping=dControlFemoral, visualization=VObjectConnectorTorsionalSpringDamper(show=False)))

def PreStepControl(mbs, t):
    mbs.SetObjectParameter(oControlLeg, 'offset', phiLeg(t))
    mbs.SetObjectParameter(oControlLeg, 'velocityOffset', phiLeg_t(t))
    mbs.SetObjectParameter(oControlFemoral, 'offset', PhiFemoral(t))
    mbs.SetObjectParameter(oControlFemoral, 'velocityOffset', PhiFemoral_t(t))
    return True
mbs.SetPreStepUserFunction(PreStepControl)

#the torques of the control
sLeg = mbs.AddSensor(SensorObject(objectNumber=oControlLeg, outputVariableType=exu.OutputVariableType.TorqueLocal, storeInternal=True))
sFemoral = mbs.AddSensor(SensorObject(objectNumber=oControlFemoral, outputVariableType=exu.OutputVariableType.TorqueLocal, storeInternal=True))

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#simulate:
mbs.Assemble()

simulationSettings = exu.SimulationSettings() #takes currently set values or default values

tEnd = 2.8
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

useGraphics = True
if useGraphics:
    SC.renderer.Start()
    SC.renderer.RestoreSavedState()
    SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)

mbs.SolutionViewer()

if useGraphics:
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop() #safely close rendering window!

    ##++++++++++++++++++++++++++++++++++++++++++++++q+++++++
    #plot results
    
    mbs.PlotSensor(sensorNumbers=[sLeg,sFemoral], components=[0,0], labels=['leg', 'femoral'])
    
    
    if False:
        import matplotlib.pyplot as plt
        import matplotlib.ticker as ticker

        data = np.loadtxt(OutputFilePath('solution/rollingDiscPos.txt'), comments='#', delimiter=',') 
        plt.plot(data[:,0], data[:,1], 'r-',label='coin pos x') 
        plt.plot(data[:,0], data[:,2], 'g-',label='coin pos y') 
        plt.plot(data[:,0], data[:,3], 'b-',label='coin pos z') 

        ax=plt.gca() # get current axes
        ax.grid(True, 'major', 'both')
        ax.xaxis.set_major_locator(ticker.MaxNLocator(10)) #use maximum of 8 ticks on y-axis
        ax.yaxis.set_major_locator(ticker.MaxNLocator(10)) #use maximum of 8 ticks on y-axis
        plt.tight_layout()
        plt.legend()
        plt.show() 
    

