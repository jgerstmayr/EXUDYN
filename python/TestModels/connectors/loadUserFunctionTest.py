#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The loadVectorUserFunction of a force (CreateForce) on a mass point with a spring-damper, in two cases:
#           1) a symbolic user function, which allows the multithreaded rendering and is faster,
#           2) a Python user function, which needs useMultiThreadedRendering=False in visualizationSettings.general
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2021-02-18
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import *
from exudyn.utilities import CreateSymbolicUserFunction
from math import pi
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)
#testIsActive = True

esym = exu.symbolic
import numpy as np

result = 0
cases = ['PythonUserFunction', 'SymbolicUserFunction']
for case in cases:
    exu.Print('CASE: '+case)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    
    useSymbolicUF = case == 'SymbolicUserFunction'
    
    #variable can be used to switch behavior
    #esym.variables.Set('flag',1)
    
    if useSymbolicUF:
        #scaling load with time
        def UFload(mbs, t, loadVector):
            return esym.cos(2*(2*pi)*t) * loadVector
    else:
        #general load changing over time (rotating)
        def UFload(mbs, t, loadVector):
            return [cMath.sin(2*(2*pi)*t) * loadVector[0], 
                    cMath.cos(2*(2*pi)*t) * loadVector[0], 
                    0]
    
    oGround = mbs.CreateGround()
    
    oMassPoint = mbs.CreateMassPoint(referencePosition=[1.+0.05,0,0], mass=1, drawSize=0.1)
    co = mbs.CreateSpringDamper(itemNumbers=[oGround, oMassPoint],
                                referenceLength = 1, stiffness = 100, damping = 1)
    sMass = mbs.AddSensor(SensorBody(bodyNumber=oMassPoint, 
                                     outputVariableType=exu.OutputVariableType.Position))
    
    load = mbs.CreateForce(itemNumber=oMassPoint, loadVector=[10,0,0], 
                           loadVectorUserFunction=UFload)
    
    if useSymbolicUF:
        #these steps have to be done to inject the symbolic user function into exudyn as C-function
        symFuncLoad = CreateSymbolicUserFunction(mbs, UFload, 'loadVectorUserFunction', load)
        mbs.SetLoadParameter(load, 'loadVectorUserFunction', symFuncLoad)
    
        #check function:
        exu.Print('load user function:  ',symFuncLoad)
    
    
    #assemble and solve system for default parameters
    mbs.Assemble()
    
    endTime = 10
    stepSize = 0.005
    
    SC.visualizationSettings.loads.drawSimplified = False
    SC.visualizationSettings.loads.drawWithUserFunction = True
    SC.visualizationSettings.loads.fixedLoadSize = False #otherwise only sign will be shown
    SC.visualizationSettings.loads.loadSizeFactor = 0.025
    SC.visualizationSettings.general.useMultiThreadedRendering = useSymbolicUF
    SC.visualizationSettings.nodes.drawSimplified = False
    SC.visualizationSettings.nodes.tiling = 32
    SC.visualizationSettings.general.graphicsUpdateInterval = 0.02
    SC.visualizationSettings.general.renderWindowString = 'Test case: '+case
    
    simulationSettings = exu.SimulationSettings()
    #simulationSettings.solution.file.writePeriod = 0.01
    simulationSettings.solution.file.write = False
    simulationSettings.timeIntegration.verboseMode = 1
    simulationSettings.timeIntegration.realtime.active = (not testIsActive) #for visualization to be viewed by user!
    
    simulationSettings.timeIntegration.numberOfSteps = int(endTime/stepSize)
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.newton.useModifiedNewton = True
    
    if not testIsActive:
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
    
    mbs.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.RK44)
    
    if not testIsActive:
        SC.renderer.Stop() #safely close rendering window!
    
    result += cMath.norm(mbs.GetSensorValues(sMass))



#evaluate final (=current) output values
exu.Print('result of loadUserFunctionTest=',result)

exu.sys['testResult'] = result  #1.8051173706570725


