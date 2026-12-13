#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Test Example of a serial robot with redundant coordinates
#           NOTE: more efficient version in serialRobotTSD.py and serialRobotKinematicTree.py using TorsionalSpringDamper
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-02-16
# Revised:  2021-07-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.rigidBodyUtilities import *
from exudyn.robotics import *
from exudyn.robotics.motion import Trajectory, ProfileConstantAcceleration

import numpy as np
from numpy import linalg as LA

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()


jointWidth=0.1
jointRadius=0.06
linkWidth=0.1

graphicsBaseList = [graphics.Brick([0,0,-0.15], [0.4,0.4,0.1], graphics.color.grey)]
graphicsBaseList +=[graphics.Cylinder([0,0,0], [0.5,0,0], 0.0025, graphics.color.red)]
graphicsBaseList +=[graphics.Cylinder([0,0,0], [0,0.5,0], 0.0025, graphics.color.green)]
graphicsBaseList +=[graphics.Cylinder([0,0,0], [0,0,0.5], 0.0025, graphics.color.blue)]
graphicsBaseList +=[graphics.Cylinder([0,0,-jointWidth], [0,0,jointWidth], linkWidth*0.5, graphics.colorList[0])] #belongs to first body

ty = 0.03
tz = 0.04
zOff = -0.05
toolSize= [0.05,0.5*ty,0.06]
graphicsToolList = [graphics.Cylinder(pAxis=[0,0,zOff], vAxis= [0,0,tz], radius=ty*1.5, color=graphics.color.red)]
graphicsToolList+= [graphics.Brick([0,ty,1.5*tz+zOff], toolSize, graphics.color.grey)]
graphicsToolList+= [graphics.Brick([0,-ty,1.5*tz+zOff], toolSize, graphics.color.grey)]


#changed to new robot structure July 2021:
newRobot = Robot(gravity=[0,0,9.81],
                 base = RobotBase(visualization=VRobotBase(graphicsData=graphicsBaseList)),
                 tool = RobotTool(HT=exu.HT(translation=[0,0,0.1]), visualization=VRobotTool(graphicsData=graphicsToolList)),
                 referenceConfiguration = []) #referenceConfiguration created with 0s automatically

# illegal Ixx and Izz: newRobot.AddLink(RobotLink(mass=20, COM=[0,0,0], inertia=np.diag([1e-8,0.35,1e-8]), localHT = StdDH2HT([0,0,0,np.pi/2]), visualization=VRobotLink(linkColor=graphics.colorList[0])))
newRobot.AddLink(RobotLink(mass=20, COM=[0,0,0], inertia=np.diag([0.18,0.35,0.18]), localHT = StdDH2HT([0,0,0,np.pi/2]), visualization=VRobotLink(linkColor=graphics.colorList[0]))) #0.18 is assumed and has no influence
newRobot.AddLink(RobotLink(mass=17.4, COM=[-0.3638, 0.006, 0.2275], inertia=np.diag([0.13,0.524,0.539]), localHT = StdDH2HT([0,0,0.4318,0]), visualization=VRobotLink(linkColor=graphics.colorList[1])))
newRobot.AddLink(RobotLink(mass=4.8, COM=[-0.0203,-0.0141,0.07], inertia=np.diag([0.066,0.086,0.0125+0.0075]), localHT = StdDH2HT([0,0.15,0.0203,-np.pi/2]), visualization=VRobotLink(linkColor=graphics.colorList[2]))) #+0.0075 is added to make inertia parameters physically sound
newRobot.AddLink(RobotLink(mass=0.82, COM=[0,0.019,0], inertia=np.diag([0.0018,0.0013,0.0018]), localHT = StdDH2HT([0,0.4318,0,np.pi/2]), visualization=VRobotLink(linkColor=graphics.colorList[3])))
newRobot.AddLink(RobotLink(mass=0.34, COM=[0,0,0], inertia=np.diag([0.0003,0.0004,0.0003]), localHT = StdDH2HT([0,0,0,-np.pi/2]), visualization=VRobotLink(linkColor=graphics.colorList[4])))
newRobot.AddLink(RobotLink(mass=0.09, COM=[0,0,0.032], inertia=np.diag([0.00015,0.00015,4e-5]), localHT = StdDH2HT([0,0,0,0]), visualization=VRobotLink(linkColor=graphics.colorList[5])))


#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#configurations and trajectory
q0 = [0,0,0,0,0,0] #zero angle configuration

q1 = [0,       np.pi/8, np.pi*0.25, 0,np.pi/8,0] #configuration 1
q2 = [np.pi/2,-np.pi/8,-np.pi*0.125, 0,np.pi/4,0] #configuration 2
#q2 = [np.pi*0.45,-np.pi*0.35,-np.pi*0.25, np.pi*0.10,np.pi*0.2,np.pi*0.3] #configuration 2
#q2 = [pi/2,-pi/8,-pi*0.125,0,pi/4,pi/2] #configuration 2

trajectory=Trajectory(q0, 0)
if False: #tests for static torque compensation
    #trajectory.Add(ProfileConstantAcceleration(q0, 1)) #V1.2.37: torques at tEnd= 0.3773259482700045
    trajectory.Add(ProfileConstantAcceleration(q2, 0.25))
    trajectory.Add(ProfileConstantAcceleration(q2, 0.75))
else: #standard test case:
    trajectory.Add(ProfileConstantAcceleration(q1, 0.25))
    trajectory.Add(ProfileConstantAcceleration(q2, 0.25))
    trajectory.Add(ProfileConstantAcceleration(q0, 0.5 ))
    trajectory.Add(ProfileConstantAcceleration(q0, 1e6))

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#test robot model
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#control parameters, per joint:
Pcontrol = np.array([40000, 40000, 40000, 100, 100, 10])
Dcontrol = np.array([400,   400,   100,   1,   1,   0.05])  #last value 0.05 gives less oscillations as compared to earlier values of 0.1!
# Pcontrol = 0.01*Pcontrol #soft behavior


#++++++++++++++++++++++++++++++++++++++++++++++++
#base, graphics, object and marker:
graphicsBaseList = [graphics.Brick([0,0,-0.2], [0.4,0.4,0.1], graphics.color.grey)]
graphicsBaseList +=[graphics.Cylinder([0,0,0], [0.5,0,0], 0.0025, graphics.color.red)]
graphicsBaseList +=[graphics.Cylinder([0,0,0], [0,0.5,0], 0.0025, graphics.color.green)]
graphicsBaseList +=[graphics.Cylinder([0,0,0], [0,0,0.5], 0.0025, graphics.color.blue)]
#oGround = mbs.AddObject(ObjectGround(referencePosition=list(HT2translation(Tcurrent)), 
objectGround = mbs.AddObject(ObjectGround(referencePosition=newRobot.GetBaseHT().translation, 
                                     visualization=VObjectGround(graphicsData=graphicsBaseList)))

#baseMarker; could also be a moving base!
baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround))



#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#build mbs robot model, with the PD control of the links in the joints:
for (i, link) in enumerate(newRobot.links):
    link.SetPDcontrol(Pcontrol[i], Dcontrol[i])
newRobot.CreateRedundantCoordinateMBS(mbs, baseMarker=baseMarker)

#the control follows the trajectory, with the static torques compensated:
newRobot.SetControl(trajectory, compensation='static')
mbs.SetPreStepUserFunction(newRobot.PreStepControl)

#joint angles and joint torques, one sensor per quantity with the values of all joints:
sensors = newRobot.AddSensors(mbs, [exu.OutputVariableType.Coordinates, exu.OutputVariableType.Force])


mbs.Assemble()
#mbs.systemData.Info()

SC.visualizationSettings.connectors.showJointAxes = True
SC.visualizationSettings.connectors.jointAxesLength = 0.02
SC.visualizationSettings.connectors.jointAxesRadius = 0.002

SC.visualizationSettings.nodes.showBasis = True
SC.visualizationSettings.nodes.basisSize = 0.1
SC.visualizationSettings.loads.show = False

SC.visualizationSettings.openGL.multiSampling=4
    
tEnd = 0.2 #0.2 for testing
h = 0.001

if not testIsActive:
    tEnd = 0.2
    #tEnd = 1 #shows exactly static torques ComputeMBSstaticRobotTorques(newRobot) and desired angles (q2) at end

#SC.renderer.DoIdleTasks()
simulationSettings = exu.SimulationSettings() #takes currently set values or default values

simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.writePeriod = h
simulationSettings.solution.sensors.writePeriod = h
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
# simulationSettings.timeIntegration.realtime.active = True
# simulationSettings.timeIntegration.realtime.factor = 0.25

simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.show.computationTime = False
simulationSettings.show.statistics = False
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse

simulationSettings.timeIntegration.newton.useModifiedNewton = False #Just for the test; modified Newton is usually faster
simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints = False
simulationSettings.timeIntegration.generalizedAlpha.useNewmark = simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5 #0.6 works well 

simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations=True

mbs.SolveDynamic(simulationSettings)

if not testIsActive:
    SC.visualizationSettings.general.autoFitScene=False
    SC.renderer.Start()
    SC.renderer.RestoreSavedState()

    
    mbs.SolutionViewer()
    SC.renderer.Stop()

lastRenderState = SC.renderer.GetState() #store model view

#the torques at the end, scaled for the test:
measuredTorques = 1e-2*np.array(mbs.GetSensorValues(sensors[exu.OutputVariableType.Force]))
if not testIsActive:
    exu.Print('joint torques =', mbs.GetSensorValues(sensors[exu.OutputVariableType.Force]))
    exu.Print('joint angles =', mbs.GetSensorValues(sensors[exu.OutputVariableType.Coordinates]))

exu.Print("torques at tEnd=", 0.005*np.sum(measuredTorques))
exu.sys['testResult'] = 0.005*np.sum(measuredTorques)

if not testIsActive:
    mbs.PlotSensor(sensors[exu.OutputVariableType.Force], components=list(range(6)), closeAll=True, yLabel='joint torques (Nm)', title='joint torques')
    mbs.PlotSensor(sensors[exu.OutputVariableType.Coordinates], components=list(range(6)), yLabel='joint angles (rad)', title='joint angles')
