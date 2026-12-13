#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Lie group integration with RK1 and RK4 for multibody system using rotation vector formulation
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting), Stefan Holzinger (Original implementation)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-01-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.lieGroupIntegration import *

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

color = [0.1,0.1,0.8,1]
r = 0.2 #radius
L = 1   #length


background0 = graphics.Lines([[-L,-L,0], [L,-L,0], [L,L,0], [-L,L,0], [-L,-L,0]], color=color)
oGround=mbs.AddObject(ObjectGround(referencePosition= [0,0,0], visualization=VObjectGround(graphicsData= [background0])))

#heavy top is fixed at [0,0,0] (COM of simulated body), but force is applied at [0,1,0] (COM of real top)
m = 15
Jxx=0.234375
Jyy=0.46875
Jzz=0.234375
#yS = 1 #distance from 

#vector to COM, where force is applied
rp = [0.,1.,0.]
rpt = Skew(rp)
Fg = [0,0,-m*9.81]
#inertia tensor w.r.t. fixed point
JFP = np.diag([Jxx,Jyy,Jzz]) - m*np.dot(rpt,rpt)
#exu.Print(JFP)

#omega0 = [0,150,-4.61538] #arbitrary initial angular velocity
omega0 = [3*0,2*0,1*0] #arbitrary initial angular velocity
p0 = [0,0,0] #reference position
p1 = [0,L,0] #reference position
v0 = [0.,0.,0.] #initial translational velocity
#v0 = [1.,0.,1.] #for linear motion; initial translational velocity

#nodeType = exu.NodeType.RotationEulerParameters
#nodeType = exu.NodeType.RotationRxyz
nodeType = exu.NodeType.RotationRotationVector

useExplicitIntegrator = True

useBody2 = True

nRB = 0
nRB2 = 0
if nodeType == exu.NodeType.RotationEulerParameters:
    ep0 = eulerParameters0 #no rotation
    ep_t0 = AngularVelocity2EulerParameters_t(omega0, ep0)
    nRB = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=p0+ep0, initialVelocities=v0+list(ep_t0)))
    if useBody2:
        nRB2 = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=p1+ep0, initialVelocities=v0+list(ep_t0)))
elif nodeType == exu.NodeType.RotationRxyz:
    rot0 = [0,1*0,0]
    #omega0 = [10,0,0]
    rot_t0 = AngularVelocity2RotXYZ_t(omega0, rot0)
    rotMat = RotXYZ2RotationMatrix(rot0)
#    exu.Print('rotMat=',rotMat)
    #exu.Print('rot_t0=',rot_t0)
    nRB = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=p0+rot0, initialVelocities=v0+list(rot_t0)))
    if useBody2:
        nRB2 = mbs.AddNode(NodeRigidBodyRxyz(referenceCoordinates=p1+rot0, initialVelocities=v0+list(rot_t0)))
elif nodeType == exu.NodeType.RotationRotationVector:
    rot0 = [0,1*0,0]
    rotMat = RotationVector2RotationMatrix(rot0)
#    exu.Print('rotMat=',rotMat)
#    exu.Print('rot0b=',RotationMatrix2RotationVector(rotMat))


    rot_t0 = np.dot(rotMat.transpose(),omega0)
    exu.Print('rot_t0=',rot_t0)
    nRB = mbs.AddNode(NodeRigidBodyRotVecLG(referenceCoordinates=p0+[0,0,0], initialCoordinates=[0,0,0]+rot0, initialVelocities=v0+list(rot_t0)))
    if useBody2:
        nRB2 = mbs.AddNode(NodeRigidBodyRotVecLG(referenceCoordinates=p1+[0,0,0], initialCoordinates=[0,0,0]+rot0, initialVelocities=v0+list(rot_t0)))


oGraphics = graphics.Brick(centerPoint=[0, 0, 0], size=[r, L, r], color=[0.1,0.1,0.8,0.5])
oRB = mbs.AddObject(ObjectRigidBody(mass=m, inertia=[JFP[0][0], JFP[1][1], JFP[2][2], JFP[1][2], JFP[0][2], JFP[0][1]], 
                                    nodeNumber=nRB, visualization=VObjectRigidBody(graphicsData=[oGraphics])))

mMassRB = mbs.AddMarker(MarkerBodyPosition(bodyNumber = oRB, localPosition=[r/2,L/2,0])) #this is the real COM
#mMassRB = mbs.AddMarker(MarkerBodyPosition(bodyNumber = oRB, localPosition=[0,0,0])) #for linear motion
mbs.AddLoad(Force(markerNumber = mMassRB, loadVector=Fg)) 

nPG=mbs.AddNode(PointGround(referenceCoordinates=[0,0,0])) #for coordinate constraint
mCground = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber = nPG, coordinate=0)) #coordinate number does not matter

mC0 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber = nRB, coordinate=0)) #ux
mC1 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber = nRB, coordinate=1)) #uy
mC2 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber = nRB, coordinate=2)) #uz
mbs.AddObject(CoordinateConstraint(markerNumbers=[mCground, mC0]))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mCground, mC1]))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mCground, mC2]))

#++++++++++++++++++++++++++++++++++++

if useBody2:
    oGraphics2 = graphics.Brick(centerPoint=[0, 0, 0], size=[r, L, r], color=[0.8,0.1,0.1,0.5])
    oRB2 = mbs.AddObject(ObjectRigidBody(mass=m, inertia=[JFP[0][0], JFP[1][1], JFP[2][2], JFP[1][2], JFP[0][2], JFP[0][1]], 
                                        nodeNumber=nRB2, visualization=VObjectRigidBody(graphicsData=[oGraphics2])))
    
    mMassRB2 = mbs.AddMarker(MarkerBodyPosition(bodyNumber = oRB2, localPosition=[r/2,-L/2,0])) #this is the real COM
    mMassRB2F = mbs.AddMarker(MarkerBodyPosition(bodyNumber = oRB2, localPosition=[0,L,0])) #this is the real COM
    mbs.AddLoad(Force(markerNumber = mMassRB2F, loadVector=Fg)) 
    
    k=1e4
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mMassRB, mMassRB2], stiffness=[k,k,k]))


if not testIsActive:
    sAngVelLocal = mbs.AddSensor(SensorNode(nodeNumber=nRB, storeInternal=True, outputVariableType=exu.OutputVariableType.AngularVelocityLocal))
    sPosition = mbs.AddSensor(SensorBody(bodyNumber=oRB, storeInternal=True, localPosition=rp, outputVariableType=exu.OutputVariableType.Position))

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
mbs.Assemble()

simulationSettings = exu.SimulationSettings() #takes currently set values or default values
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer


#SC.visualizationSettings.bodies.showNumbers = False
SC.visualizationSettings.nodes.defaultSize = 0.025
dSize=0.01
SC.visualizationSettings.bodies.defaultSize = [dSize, dSize, dSize]


if not testIsActive: #only start graphics once, but after background is set
    SC.renderer.Start()
    #SC.renderer.DoIdleTasks()

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#compute data needed for Lie group integrator:
if useExplicitIntegrator:#nodeType == exu.NodeType.RotationRotationVector:
    LieGroupExplicitRKInitialize(mbs) #initialize Lie group nodes and coordinate constraints for explicit integration
    
    exu.Print("constrained to ground coords=",mbs.sys['constrainedToGroundCoordinatesList'] )
    exu.Print("lieGroupODE2indices=",mbs.sys['lieGroupODE2indices'] )
    

#STEP2000, t = 2 sec, timeToGo = 7.99602e-14 sec, Nit/step = 0
#solver finished after 1.46113 seconds.
#omegay= -106.16651966441937
#single body reference solution: omegay= -106.16651966441937

#two-body, 0.5sec:
#index3, a0=0
#20000: omegay= 3.4938334310636976
#40000: omegay= 3.4936345621186176
#80000: omegay= 3.4935351274251025
#index3:
#20000: omegay= 3.493390210631171
#40000: omegay= 3.493412945808683
#80000: omegay= 3.493424317747051
#160000:omegay= 3.4934300048200115
#index2:
#10000: omegay= 3.4934359503518673
#20000: omegay= 3.4934357159579665
#40000: omegay= 3.493435698477724
#80000: omegay= 3.49343569408307

#Rxyz:
#1000:  omegay= 3.49438947822092
#2000:  omegay= 3.493676264726853
#4000:  omegay= 3.4934947182154583
#8000:  omegay= 3.4934437605569335
#16000: omegay= 3.49343936041691
#32000: omegay= 3.49343670618681
#64000: omegay= 3.49343610818212

#Rotvec:
#6:     omegay= 2.702587408085803
#12:    omegay= 3.500994026725583
#25:    omegay= 3.494254676339284
#50:    omegay= 3.4934962239098266
#100:   omegay= 3.4934396559233964
#200:   omegay= 3.493435944205257
#400:   omegay= 3.4934357084409986
#1000:  omegay= 3.4934356930303623
#2000:  omegay= 3.4934356926497165
#4000:  omegay= 3.493435692625912
#8000:  omegay= 3.4934357574192836
#16000: omegay= 3.4934358339144076
    
ts=[6,12,25,50,100,200,400,1000,2000,8000,16000]
val=np.array([2.702587408085803,3.500994026725583,3.494254676339284,
3.4934962239098266,
3.4934396559233964,
3.493435944205257 ,
3.4934357084409986,
3.4934356930303623,
3.4934356926497165,3.4934357574192836,3.4934358339144076
]) - 3.493435692625912
val=abs(val)
exu.Print(val)


#linear motion:
#pos= -0.72625


dynamicSolver = exu.MainSolverImplicitSecondOrder()

#shortened from 1s/16000 steps to 0.1s/1600 steps when the
#model was added to the test suite. The STEP SIZE is unchanged, so the integrator is exercised
#exactly as before - only less simulated time. Reference value taken from the shortened model.
fact = 1600
simulationSettings.timeIntegration.numberOfSteps = fact
simulationSettings.timeIntegration.endTime = 0.1

simulationSettings.timeIntegration.generalizedAlpha.useNewmark = True
simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints = True
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
#simulationSettings.show.computationTime = True
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.solution.sensors.writePeriod = simulationSettings.timeIntegration.endTime/2000
if nodeType != exu.NodeType.RotationRotationVector:
    simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True
else:
    simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = False
    
if useExplicitIntegrator:#nodeType == exu.NodeType.RotationRotationVector:
    dynamicSolver.SetUserFunctionNewton(mbs, UserFunctionNewtonLieGroupRK4)

dynamicSolver.SolveSystem(mbs, simulationSettings)
#mbs.SolveDynamic(simulationSettings)

omegay=mbs.GetNodeOutput(nRB,exu.OutputVariableType.AngularVelocity)[1] #y-component of angular vel
exu.Print("omegay=", omegay)
#pos=mbs.GetNodeOutput(nRB,exu.OutputVariableType.Position)[2] #z-component of pos
#exu.Print("pos=", pos)
exu.sys['testResult'] = omegay

if not testIsActive: #only start graphics once, but after background is set
    #SC.renderer.DoIdleTasks()
    SC.renderer.Stop() #safely close rendering window!
    mbs.SolutionViewer()

if not testIsActive:
    mbs.PlotSensor(sAngVelLocal, components=[0,1,2], labels=['omega X','omega Y','omega Z'],
                   yLabel='angular velocity (rad/s)', closeAll=True)
    mbs.PlotSensor(sPosition, components=[0,1,2], yLabel='position (m)', newFigure=True)
    
