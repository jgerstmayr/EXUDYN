#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Mathematical pendulum with constraint;
#           Remark: update from pendulum.py example
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2019-12-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
#a local run must not open a plot window when windows are suppressed (#2477)
if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
import exudyn.graphics as graphics

SC = exu.SystemContainer()
mbs = SC.AddSystem()

L = 0.8 #distance
mass = 2.5
g = 9.81

r = 0.05 #just for graphics
graphicsBackground = graphics.Lines([[-1.2*L,-1.2*L,0], [1.2*L,-1.2*L,0], [1.2*L,0.2*L,0], [-1.2*L,0.2*L,0], [-1.2*L,-1.2*L,0]], color=[1,1,1,1]) #for appropriate zoom
graphicsSphere = graphics.Sphere(point=[0,0,0], radius=r, color=[1.,0.2,0.2,1], nTiles = 16)

#add ground object and mass point:
oGround = mbs.AddObject(ObjectGround(referencePosition = [0,0,0], 
                           visualization = VObjectGround(graphicsData = [graphicsBackground])))
nMass = mbs.AddNode(NodePoint2D(referenceCoordinates=[L,0], 
                                initialCoordinates=[0,0],
                                initialVelocities=[0,0]))
oMass = mbs.AddObject(MassPoint2D(mass = mass, nodeNumber = nMass, 
                                  visualization = VObjectMassPoint2D(graphicsData = [graphicsSphere])))

mMass = mbs.AddMarker(MarkerNodePosition(nodeNumber=nMass))
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition = [0,0,0]))
oDistance = mbs.AddObject(DistanceConstraint(markerNumbers = [mGround, mMass], distance = L))

#add loads:
mbs.AddLoad(Force(markerNumber = mMass, loadVector = [0, -mass*g, 0])) 

sDist = mbs.AddSensor(SensorObject(objectNumber=oDistance, storeInternal=True, 
                                   outputVariableType=exu.OutputVariableType.Distance))

#print(mbs)

mbs.Assemble()

simulationSettings = exu.SimulationSettings()

f = 1000000
simulationSettings.timeIntegration.numberOfSteps = int(1*f)
simulationSettings.timeIntegration.endTime = 0.001*f
simulationSettings.solution.file.writePeriod = simulationSettings.timeIntegration.endTime/5000
simulationSettings.solution.sensors.writePeriod = simulationSettings.timeIntegration.endTime/50000
#simulationSettings.show.computationTime = True
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.verboseModeFile = 0

#these Newton settings are slightly faster than full Newton:
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.newton.modifiedNewtonJacUpdatePerStep = True

simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.60 #0.62 is approx. the limit
simulationSettings.timeIntegration.adaptiveStep = False

simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations = True
simulationSettings.solution.file.name= "solution/coordinatesSolution.txt"

simulationSettings.show.statistics = True
#simulationSettings.solution.recordImagesInterval = 0.04

SC.visualizationSettings.nodes.defaultSize = 0.05
SC.renderer.Start()

#SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings, 
                 # solverType=exu.DynamicSolverType.TrapezoidalIndex2
                 )

SC.renderer.DoIdleTasks()
SC.renderer.Stop() #safely close rendering window!

nODE2 = len(mbs.systemData.GetODE2Coordinates())
print("ODE2=",nODE2)

#plot constraint error:

mbs.PlotSensor(sensorNumbers=sDist, offsets=[-L], closeAll=True)

#old way, better use PlotSensor:
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker

#plot y-acceleration:
data = np.loadtxt(OutputFilePath('solution/coordinatesSolution.txt'), comments='#', delimiter=',')
plt.figure()
plt.plot(data[:,0], data[:,1+2*nODE2+1], 'b-')

ax=plt.gca() # get current axes
ax.grid(True, 'major', 'both')
ax.xaxis.set_major_locator(ticker.MaxNLocator(10)) 
ax.yaxis.set_major_locator(ticker.MaxNLocator(10)) 
plt.tight_layout()
plt.show() 


