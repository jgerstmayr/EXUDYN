#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Performance test with a simple mass point and coordinate spring-damper with explicit integration
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2019-11-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import testRunnerTools
from exudyn.itemInterface import *

import numpy as np #for postprocessing

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()


L=0.5
mass = 1.6          #mass in kg
spring = 4000       #stiffness of spring-damper in N/m
damper = 8          #damping constant in N/(m/s)

u0=-0.08            #initial displacement
v0=1                #initial velocity
f =80               #force on mass
x0=f/spring         #static displacement

#node for 3D mass point:
n1=mbs.AddNode(Point(referenceCoordinates = [L,0,0], 
                     initialCoordinates = [u0,0,0], 
                     initialVelocities= [v0,0,0]))

#ground node
nGround=mbs.AddNode(NodePointGround(referenceCoordinates = [0,0,0]))

#add mass point (this is a 3D object with 3 coordinates):
massPoint = mbs.AddObject(MassPoint(mass = mass, nodeNumber = n1))

#marker for ground (=fixed):
groundMarker=mbs.AddMarker(MarkerNodeCoordinate(nodeNumber= nGround, coordinate = 0))
#marker for springDamper for first (x-)coordinate:
nodeMarker  =mbs.AddMarker(MarkerNodeCoordinate(nodeNumber= n1, coordinate = 0))

#spring-damper between two marker coordinates
nC = mbs.AddObject(CoordinateSpringDamper(markerNumbers = [groundMarker, nodeMarker], 
                                          stiffness = spring, damping = damper)) 

#add load:
mbs.AddLoad(LoadCoordinate(markerNumber = nodeMarker, 
                                         load = f))

mbs.Assemble()

tEnd = 650     #end time of simulation; 2026-09-16: was 500, too short to measure (issue #2460)
h = 0.0001    #step size; leads to 1000 steps

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = tEnd/h
simulationSettings.timeIntegration.endTime = tEnd

simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.verboseMode = 1
# simulationSettings.show.statistics = True
# simulationSettings.show.computationTime = True

exu.Print("Run perfSpringDamperExplicit WITHOUT CPU timing:")
#Solve twice (with/without computation time!)
simulationSettings.timeIntegration.explicit.computeEndOfStepAccelerations = False #increase performance, accelerations less accurate
mbs.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.ExplicitEuler)

exu.Print("Run perfSpringDamperExplicit WITH CPU timing:")
simulationSettings.show.statistics = True
simulationSettings.show.computationTime = True
mbs.SolveDynamic(simulationSettings, solverType=exu.DynamicSolverType.ExplicitEuler)

#evaluate final (=current) output values
pos = mbs.GetNodeOutput(n1, exu.OutputVariableType.Position)
result = abs(pos).sum()
exu.Print('solution of perfSpringDamperExplicit=',result)

exu.sys['testResult'] = result
#one run per file; the summary of runPerformanceTests.py reports the SOLVER time of it,
#without model build and Python overhead (issue #2460)
testRunnerTools.AddTiming('perfSpringDamperExplicit.py', mbs, result)




