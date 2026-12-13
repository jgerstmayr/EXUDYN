#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  several tests for class Robot and kinematicTree; tests compare minimum coordinate and redundant coordinate formulations
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2022-05-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import *

import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)
#the result is too sensitive to small (1e-15) disturbances to be judged against the default
#tolerance: it differs on 32 bits and on linux. 5e-6 is a relative 2e-8 on a result of 264, which
#leaves room for the platform difference that is really there - the linux CI measured 6.2e-7
#(#2632, #2634)
exu.sys['testTolerance'] = 5e-6

from exudyn.cMath import pi, sin, cos#, sqrt
from copy import copy, deepcopy
from exudyn.rigidBodyUtilities import Skew, Skew2Vec
from exudyn.robotics import *

SC = exu.SystemContainer()
mbs = SC.AddSystem()

testIsActive = True
performTest = True

printSensors = True
#testIsActive = True
exu.sys['testResult'] = 0. #values added up

useMBS = True
useKinematicTree = True

# case = '3Dmechanism'
case = 'invertedPendulum'
#case = 'treeStructure'


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#this function is used to compare class Robot internal structures with ObjectKinematicTree sensor
compareKT = False
jacobian = np.eye(3)
def CompareKinematicTreeAndRobot(newRobot, locPos):
    #compare with Python class Robot functions for validation:
    #from exudyn.kinematicTree import *
    global jacobian
    #get coordinates (), INCLUDES reference values:
    q = mbs.GetObjectOutput(oKT,exu.OutputVariableType.Coordinates)
    q_t = mbs.GetObjectOutput(oKT,exu.OutputVariableType.Coordinates_t)
    #print('q=',q)

    baseHT = newRobot.GetBaseHT()
    allHT = newRobot.JointHT(q)
    
    print('compare solution for n links=', newRobot.NumberOfLinks())
    for i in range(newRobot.NumberOfLinks()):
        #link = newRobot.GetLink(i)
        #compare position; we need a sensor to access variables
        s=mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=i, localPosition=locPos,
                                            outputVariableType=exu.OutputVariableType.Position))
        mbs.systemIsConsistent = True #adding new sensor requires re-assemble, which is not done here
        pRobot = HT2translation(allHT[i]) + HT2rotationMatrix(allHT[i]) @ locPos
        pKT = mbs.GetSensorValues(s)
        # print('joint pos: Robot=', HT2translation(allHT[i]) + HT2rotationMatrix(allHT[i]) @ locPos, 
        #       ', KT=', mbs.GetSensorValues(s))
        print('position diff=', (pRobot-pKT).round(15))
        
        #compare velocity
        sVel=mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=i, localPosition=locPos,
                                            outputVariableType=exu.OutputVariableType.Velocity))
        sOmega=mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=i, localPosition=locPos,
                                            outputVariableType=exu.OutputVariableType.AngularVelocity))
        mbs.systemIsConsistent = True #adding new sensor requires re-assemble, which is not done here

        jacobian = newRobot.Jacobian(allHT[0:i+1], toolPosition=HT2translation(allHT[i]@exu.HT(translation=locPos)), mode='all')
        #print('jac=', jacobian.round(3))

        vOmegaRobot = jacobian @ q_t[0:i+1]
        vOmegaKT = list(mbs.GetSensorValues(sVel)) + list(mbs.GetSensorValues(sOmega))
        #print('vel: Robot=', vOmegaRobot, ', KT=', vOmegaKT)
        print('vel diff=', (vOmegaRobot-vOmegaKT).round(14))
        

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#some spatial mechanism with revolute and prismatic joints:

if case == '3Dmechanism' or performTest:
    mbs.Reset()
    gGround =  graphics.CheckerBoard(point= [0,0,-2], size = 4)
    objectGround = mbs.AddObject(ObjectGround(referencePosition = [0,0,0],
                                              visualization=VObjectGround(graphicsData=[gGround])))
    baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround))
    
    L = 0.5 #length
    w = 0.1 #width of links
    pControl = 200*0
    dControl = pControl*0.02
    
    # pControl=None
    # dControl=None
    
    gravity3D = [0,-9.81,0]
    #gravity3D = [0,-9.81,0] #note that this system is extremely sensitive to disturbances: adding 1e-15 will change solution by 1e-7
    graphicsBaseList = [graphics.Brick(size=[L*4, 0.8*w, 0.8*w], color=graphics.color.grey)] #rail
    
    newRobot = Robot(gravity=gravity3D,
                  base = RobotBase(visualization=VRobotBase(graphicsData=graphicsBaseList)),
                  tool = RobotTool(HT=exu.HT(translation=[0,0.5*L,0]), visualization=VRobotTool(graphicsData=[
                      graphics.Brick(size=[w, L, w], color=graphics.color.orange)])),
                  referenceConfiguration = []) #referenceConfiguration created with 0s automatically
    
    #cart:
    Jlink = InertiaCuboid(density=5000, sideLengths=[L,w,w]) #w.r.t. reference center of mass
    link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                     jointType='Px', preHT=exu.HT(), 
                     PDcontrol=(pControl, dControl),
                     visualization=VRobotLink(linkColor=graphics.color.lawngreen))
    newRobot.AddLink(link)
    
    if True:
        Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
        Jlink = Jlink.Translated([0,0.5*L,0])
        link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                         jointType='Rz', preHT=exu.HT(), 
                         PDcontrol=(pControl, dControl),
                         visualization=VRobotLink(linkColor=graphics.color.blue))
        newRobot.AddLink(link)
    
        
        if True:
            Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
            Jlink = Jlink.Translated([0,0.5*L,0])
            link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                             # jointType='Rz', preHT=HTtranslateY(L),
                             jointType='Rz', preHT=exu.HT(translation=[0,L,0])@exu.HT().SetRotationY(0.25*pi),
                             PDcontrol=(pControl, dControl), 
                             visualization=VRobotLink(linkColor=graphics.color.red))
            newRobot.AddLink(link)
            
        if False:
            Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
            Jlink = Jlink.Translated([0,0.5*L,0])
            link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                             jointType='Px', preHT=exu.HT(), 
                             PDcontrol=(pControl, dControl),
                             visualization=VRobotLink(linkColor=graphics.color.lawngreen))
            newRobot.AddLink(link)
    
        if True:
            Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
            Jlink = Jlink.Translated([0,0.5*L,0])
            link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                             jointType='Rz', preHT=exu.HT(translation=[0,L,0])@exu.HT().SetRotationZ(-0.5*pi),
                             PDcontrol=(pControl, dControl), 
                             #visualization=VRobotLink(linkColor=graphics.color.brown))
                             visualization=VRobotLink(linkColor=[-1,-1,-1,1]))
            newRobot.AddLink(link)
    
        if False:
            Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
            Jlink = Jlink.Translated([0,0.5*L,0])
            link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                             jointType='Rz', preHT=exu.HT(translation=[0,L,0])@exu.HT().SetRotationZ(-0.5*pi),
                             PDcontrol=(pControl, dControl), 
                             visualization=VRobotLink(linkColor=graphics.color.brown))
            newRobot.AddLink(link)
    
            Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
            Jlink = Jlink.Translated([0,0.5*L,0])
            link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                             jointType='Rz', preHT=exu.HT(translation=[0,L,0])@exu.HT().SetRotationZ(-0.5*pi),
                             PDcontrol=(pControl, dControl), 
                             visualization=VRobotLink(linkColor=graphics.color.brown))
            newRobot.AddLink(link)
    
            Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
            Jlink = Jlink.Translated([0,0.5*L,0])
            link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                             jointType='Rz', preHT=exu.HT(translation=[0,L,0])@exu.HT().SetRotationZ(-0.5*pi),
                             PDcontrol=(pControl, dControl), 
                             visualization=VRobotLink(linkColor=graphics.color.brown))
            newRobot.AddLink(link)
    
    sMBS = []
    locPos = [0.1,0.2,0.3]
    # locPos = [0,0,0]
    nLinks = newRobot.NumberOfLinks()
    if useMBS:
        robDict = newRobot.CreateRedundantCoordinateMBS(mbs=mbs, baseMarker=baseMarker)
        bodies = robDict['bodyList']
    
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[0], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[0], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[2], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
    
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Rotation))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Velocity))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.AngularVelocity))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.AngularVelocityLocal))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.AngularAcceleration))]
    
    sKT = []
    if useKinematicTree:
        dKT = newRobot.CreateKinematicTree(mbs)
        oKT = dKT['objectKinematicTree']
    
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=0, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=0, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=2, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
    
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Rotation))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Velocity))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.AngularVelocity))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.AngularVelocityLocal))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Acceleration))]
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.AngularAcceleration))]
    
    
    sTitles = [
    'Position link 0',
    'Acceleration link 0',
    'Acceleration link 1',
    'Acceleration link 2',
    'Tip Position',
    'Tip Rotation',
    'Tip Velocity',
    'Tip AngularVelocity',
    'Tip AngularVelocityLocal',
    'Tip Acceleration',
    'Tip AngularAcceleration',
    ]
    
    #exu.Print(mbs)
    mbs.Assemble()
    
    simulationSettings = exu.SimulationSettings()
    
    tEnd = 0.5
    if not performTest:
        tEnd = 2*0.5

    h = 1e-3 #0.1
    simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
    simulationSettings.timeIntegration.endTime = tEnd
    # simulationSettings.timeIntegration.numberOfSteps = 1#int(tEnd/h)
    # simulationSettings.timeIntegration.endTime = h*1#tEnd
    simulationSettings.solution.file.writePeriod = 0.01
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.sensors.writePeriod = 0.001
    simulationSettings.timeIntegration.verboseMode = 1
    #simulationSettings.solution.file.writePeriod = tEnd/steps
    simulationSettings.timeIntegration.newton.useModifiedNewton=True
    
    # simulationSettings.show.computationTime = True
    simulationSettings.show.statistics = True
    # simulationSettings.linearSolver.solverType=exu.LinearSolverType.EigenSparse
    
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.95 #SHOULD work with 0.9 as well
    
    SC.visualizationSettings.general.autoFitScene=False
    SC.visualizationSettings.view0.window.renderWindowSize = [1600,1200]
    SC.visualizationSettings.view0.scene.drawCoordinateSystem=True
    SC.visualizationSettings.view0.scene.drawWorldBasis=True
    SC.visualizationSettings.openGL.multiSampling=4
    SC.visualizationSettings.nodes.showBasis = True
    SC.visualizationSettings.nodes.basisSize = 0.5
    if not testIsActive:
        SC.renderer.Start()
        SC.renderer.RestoreSavedState() #load last model view
    
        SC.renderer.DoIdleTasks() #press space to continue

    # mbs.SolveDynamic(simulationSettings, solverType = exu.DynamicSolverType.ExplicitMidpoint)
    mbs.SolveDynamic(simulationSettings)
        
    if not testIsActive: #use this to reload the solution and use SolutionViewer
        #sol = LoadSolutionFile('coordinatesSolution.txt')
        
        mbs.SolutionViewer() #can also be entered in IPython ...
    
    if not testIsActive:
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop() #safely close rendering window!
    
    
    if len(sMBS) == len(sKT):
        if not testIsActive:
            
            mbs.PlotSensor(closeAll=True)
            
            for i in range(len(sMBS)):
                mbs.PlotSensor(sensorNumbers=[sMBS[i]]*3+[sKT[i]]*3, components=[0,1,2]*2, title=sTitles[i])
        else:
            u = 0.
            for i in range(len(sMBS)):
                v = mbs.GetSensorValues(sMBS[i])
                if printSensors:
                    exu.Print('sensor MBS '+str(i)+'=',list(v))
                u += cMath.norm(v)
                v = mbs.GetSensorValues(sKT[i])
                if printSensors:
                    exu.Print('sensor KT '+str(i)+' =',list(v))
                u += cMath.norm(v)

            exu.Print("solution of kinematicTreeAndMBStest 1=", u)
            exu.sys['testResult'] += u

        if compareKT:
            CompareKinematicTreeAndRobot(newRobot, [0.1,0.3,0.2])


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if case == 'invertedPendulum' or performTest:
    mbs.Reset()
    gGround =  graphics.CheckerBoard(point= [0,0,-2], size = 12)
    objectGround = mbs.AddObject(ObjectGround(referencePosition = [0,0,0],
                                              visualization=VObjectGround(graphicsData=[gGround])))
    baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround))
    
    L = 0.5 #length
    w = 0.1 #width of links
    pControl = 200*0
    dControl = pControl*0.02
    
    gravity3D = [10*0,-9.81,0]
    graphicsBaseList = [graphics.Brick(size=[L*4, 0.8*w, 0.8*w], color=graphics.color.grey)] #rail
    
    newRobot = Robot(gravity=gravity3D,
                  base = RobotBase(visualization=VRobotBase(graphicsData=graphicsBaseList)),
                  tool = RobotTool(HT=exu.HT(translation=[0,0.5*L,0]), visualization=VRobotTool(graphicsData=[
                      graphics.Brick(size=[w, L, w], color=graphics.color.orange)])),
                  referenceConfiguration = []) #referenceConfiguration created with 0s automatically
    
    #cart:
    Jlink = InertiaCuboid(density=5000, sideLengths=[L,w,w]) #w.r.t. reference center of mass
    link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                     jointType='Px', preHT=exu.HT(), 
                     PDcontrol=(pControl, dControl),
                     visualization=VRobotLink(linkColor=graphics.color.lawngreen))
    newRobot.AddLink(link)

    nChainLinks = 5
    
    for i in range(nChainLinks):
        Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
        Jlink = Jlink.Translated([0,0.5*L,0])
        preHT = exu.HT()
        if i > 0:
            preHT = exu.HT(translation=[0,L,0])

        link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                         jointType='Rz', preHT=preHT, 
                         PDcontrol=(pControl, dControl),
                         visualization=VRobotLink(linkColor=graphics.color.blue))
        newRobot.AddLink(link)
    
    newRobot.referenceConfiguration[0] = 0.5*0
    # for i in range(nChainLinks):
    #     newRobot.referenceConfiguration[i+1] = (2*pi/360) * 5 
    newRobot.referenceConfiguration[1] = -(2*pi/360) * 5 #-0.5*pi
    # newRobot.referenceConfiguration[2] = (2*pi/360) * 12 #-0.5*pi
        
    
    sMBS = []
    # locPos = [0.1,0.2,0.3]
    locPos = [0,0,0]
    nLinks = newRobot.NumberOfLinks()
    if useMBS:
        robDict = newRobot.CreateRedundantCoordinateMBS(mbs=mbs, baseMarker=baseMarker)
        bodies = robDict['bodyList']
    
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
    
    sKT = []
    if useKinematicTree:
        dKT = newRobot.CreateKinematicTree(mbs)
        oKT = dKT['objectKinematicTree']
        
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
        
    #exu.Print(mbs)
    mbs.Assemble()
    
    simulationSettings = exu.SimulationSettings()

    tEnd = 0.5
    if not performTest:
        tEnd = 0.5
    h = 1e-3 #0.1
    simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
    simulationSettings.timeIntegration.endTime = tEnd
    # simulationSettings.timeIntegration.numberOfSteps = 1#int(tEnd/h)
    # simulationSettings.timeIntegration.endTime = h*1#tEnd
    simulationSettings.solution.file.writePeriod = 0.01
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.sensors.writePeriod = 0.001*10
    simulationSettings.timeIntegration.verboseMode = 1
    #simulationSettings.solution.file.writePeriod = tEnd/steps
    simulationSettings.timeIntegration.newton.useModifiedNewton=True
    
    # simulationSettings.show.computationTime = True
    # simulationSettings.linearSolver.solverType=exu.LinearSolverType.EigenSparse
    
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.95 #SHOULD work with 0.9 as well
    
    SC.visualizationSettings.general.autoFitScene=False
    SC.visualizationSettings.view0.window.renderWindowSize = [1600,1200]
    SC.visualizationSettings.view0.scene.drawCoordinateSystem=True
    SC.visualizationSettings.view0.scene.drawWorldBasis=True
    SC.visualizationSettings.openGL.multiSampling=4
    SC.visualizationSettings.nodes.showBasis = True
    SC.visualizationSettings.nodes.basisSize = 0.5
    if not testIsActive:

        SC.renderer.Start()
        SC.renderer.RestoreSavedState() #load last model view
    
        SC.renderer.DoIdleTasks() #press space to continue

    # mbs.SolveDynamic(simulationSettings, solverType = exu.DynamicSolverType.ExplicitMidpoint)
    mbs.SolveDynamic(simulationSettings)
        
    if not testIsActive: #use this to reload the solution and use SolutionViewer
        #sol = LoadSolutionFile('coordinatesSolution.txt')
        
        mbs.SolutionViewer() #can also be entered in IPython ...
    
    if not testIsActive:
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop() #safely close rendering window!
    else:
        #check results for test suite:
        u = 0.
        for i in range(len(sMBS)):
            v = mbs.GetSensorValues(sMBS[i])
            if printSensors:
                exu.Print('sensor MBS '+str(i)+'=',v)
            u += cMath.norm(v)
            v = mbs.GetSensorValues(sKT[i])
            if printSensors:
                exu.Print('sensor KT '+str(i)+' =',v)
            u += cMath.norm(v)
    
        exu.Print("solution of kinematicTreeAndMBStest 2=", u)
        exu.sys['testResult'] += u

        if compareKT:
            # CompareKinematicTreeAndRobot(newRobot, [0.1,0.3,0.2])
            CompareKinematicTreeAndRobot(newRobot, [0.,0.,0.])


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if case == 'treeStructure' or performTest:
    mbs.Reset()
    gGround =  graphics.CheckerBoard(point= [0,0,-2], size = 12)
    objectGround = mbs.AddObject(ObjectGround(referencePosition = [0,0,0],
                                              visualization=VObjectGround(graphicsData=[gGround])))
    baseMarker = mbs.AddMarker(MarkerBodyRigid(bodyNumber=objectGround))
    
    L = 0.5 #length
    w = 0.1 #width of links
    pControl = 200*0
    dControl = pControl*0.02
    
    gravity3D = [10*0,-9.81,0]
    graphicsBaseList = [graphics.Brick(size=[L*4, 0.8*w, 0.8*w], color=graphics.color.grey)] #rail
    
    newRobot = Robot(gravity=gravity3D,
                  base = RobotBase(visualization=VRobotBase(graphicsData=graphicsBaseList)),
                  #tool = RobotTool(HT=HTtranslate([0,0.5*L,0]), visualization=VRobotTool(graphicsData=[graphics.Brick(size=[w, L, w], color=graphics.color.orange)])),
                  referenceConfiguration = []) #referenceConfiguration created with 0s automatically
    
    #cart:
    Jlink = InertiaCuboid(density=5000, sideLengths=[L,w,w]) #w.r.t. reference center of mass
    link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                     jointType='Px', preHT=exu.HT(),
                     parent = -1,
                     PDcontrol=(pControl, dControl),
                     visualization=VRobotLink(linkColor=graphics.color.lawngreen))
    rootLink = newRobot.AddLink(link)

    nChainLinks = 5
    
    parentLink = rootLink
    for i in range(nChainLinks):
        Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
        Jlink = Jlink.Translated([0,0.5*L,0])
        preHT = exu.HT(translation=[0.5*L,0,0])
        if i > 0:
            preHT = exu.HT(translation=[0,L,0])@exu.HT().SetRotationZ(-5*(2*pi/360))

        link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                         jointType='Rz', preHT=preHT, 
                         parent = parentLink,
                         PDcontrol=(pControl, dControl),
                         visualization=VRobotLink(linkColor=graphics.color.blue))
        parentLink = newRobot.AddLink(link)
    
    parentLink = rootLink
    for i in range(nChainLinks):
        Jlink = InertiaCuboid(density=1000, sideLengths=[w,L,w]) #w.r.t. reference center of mass
        Jlink = Jlink.Translated([0,0.5*L,0])
        preHT = exu.HT(translation=[-0.5*L,0,0])
        if i > 0:
            preHT = exu.HT(translation=[0,L,0])@exu.HT().SetRotationZ(5*(2*pi/360))

        link = RobotLink(Jlink.Mass(), Jlink.COM(), Jlink.InertiaCOM(), 
                         jointType='Rz', preHT=preHT, 
                         parent = parentLink,
                         PDcontrol=(pControl, dControl),
                         visualization=VRobotLink(linkColor=graphics.color.blue))
        parentLink = newRobot.AddLink(link)
    
    #newRobot.referenceConfiguration[0] = 0.5*0
    # for i in range(nChainLinks):
    #     newRobot.referenceConfiguration[i+1] = (2*pi/360) * 5 
    #newRobot.referenceConfiguration[1] = -(2*pi/360) * 5 #-0.5*pi
        
    
    sMBS = []
    # locPos = [0.1,0.2,0.3]
    locPos = [0,0,0]
    nLinks = newRobot.NumberOfLinks()
    if useMBS:
        robDict = newRobot.CreateRedundantCoordinateMBS(mbs=mbs, baseMarker=baseMarker)
        bodies = robDict['bodyList']
    
        sMBS+=[mbs.AddSensor(SensorBody(bodyNumber=bodies[nLinks-1], localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
    
    sKT = []
    if useKinematicTree:
        dKT = newRobot.CreateKinematicTree(mbs)
        oKT = dKT['objectKinematicTree']
        
        sKT+=[mbs.AddSensor(SensorKinematicTree(objectNumber=oKT, linkNumber=nLinks-1, localPosition=locPos, storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.Position))]
        
    #exu.Print(mbs)
    mbs.Assemble()
    
    simulationSettings = exu.SimulationSettings()
    
    tEnd = 0.25
    if not performTest:
        tEnd = 5
    h = 1e-3 #0.1
    simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
    simulationSettings.timeIntegration.endTime = tEnd
    # simulationSettings.timeIntegration.numberOfSteps = 1#int(tEnd/h)
    # simulationSettings.timeIntegration.endTime = h*1#tEnd
    simulationSettings.solution.file.writePeriod = 0.01
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.sensors.writePeriod = 0.001*10
    simulationSettings.timeIntegration.verboseMode = 1
    #simulationSettings.solution.file.writePeriod = tEnd/steps
    simulationSettings.timeIntegration.newton.useModifiedNewton=True
    
    # simulationSettings.show.computationTime = True
    # simulationSettings.linearSolver.solverType=exu.LinearSolverType.EigenSparse
    
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.95 #SHOULD work with 0.9 as well
    
    SC.visualizationSettings.general.autoFitScene=False
    SC.visualizationSettings.view0.window.renderWindowSize = [1600,1200]
    SC.visualizationSettings.view0.scene.drawCoordinateSystem=True
    SC.visualizationSettings.view0.scene.drawWorldBasis=True
    SC.visualizationSettings.openGL.multiSampling=4
    SC.visualizationSettings.nodes.showBasis = True
    SC.visualizationSettings.nodes.basisSize = 0.5
    if not testIsActive:

        SC.renderer.Start()
        SC.renderer.RestoreSavedState() #load last model view
    
        SC.renderer.DoIdleTasks() #press space to continue

    # mbs.SolveDynamic(simulationSettings, solverType = exu.DynamicSolverType.ExplicitMidpoint)
    mbs.SolveDynamic(simulationSettings)
        
    if not testIsActive: #use this to reload the solution and use SolutionViewer
        #sol = LoadSolutionFile('coordinatesSolution.txt')
        
        mbs.SolutionViewer() #can also be entered in IPython ...
    
    if not testIsActive:
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop() #safely close rendering window!
    else:
        #check results for test suite:
        u = 0.
        for i in range(len(sMBS)):
            v = mbs.GetSensorValues(sMBS[i])
            if printSensors:
                exu.Print('sensor MBS '+str(i)+'=',v)
            u += cMath.norm(v)
            v = mbs.GetSensorValues(sKT[i])
            if printSensors:
                exu.Print('sensor KT '+str(i)+' =',v)
            u += cMath.norm(v)
    
        exu.Print("solution of kinematicTreeAndMBStest 3=", u)
        exu.sys['testResult'] += u
        
            
        if compareKT:
            CompareKinematicTreeAndRobot(newRobot, [0.1,0.3,0.2])

exu.Print("solution of kinematicTreeAndMBStest all=", exu.sys['testResult'])
