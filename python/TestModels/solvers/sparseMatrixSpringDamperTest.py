#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Spring damper model for test of sparse matrix and sparse solver
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2019-11-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu           #c++ bibliothek, liest Dictionaries
from exudyn.itemInterface import *     # conversion of data to exudyn dictionaries C interface
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()


sqrt2 = cMath.sqrt(2)
nBodies = 72
nBodies2 = 6

for j in range(nBodies2): 
    body = mbs.AddObject({'objectType': 'Ground', 'referencePosition': [0,j,0]})
    mbs.AddMarker({'markerType': 'BodyPosition',  'bodyNumber': body,  'localPosition': [0.0, 0.0, 0.0]})
    for i in range(nBodies-1): 
        #2D:
        node = mbs.AddNode(NodePoint2D(referenceCoordinates=[i+1, j], initialCoordinates=[0, 0]))
        body = mbs.AddObject(MassPoint2D(mass=10, nodeNumber=node))
        mBody = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0,0,0]))
        mbs.AddLoad({'loadType': 'ForceVector',  'markerNumber': mBody,  'loadVector': [0, -0.025, 0]})

#add spring-dampers:
for j in range(nBodies2-1): 
    for i in range(nBodies-1): 
        mbs.AddObject({'objectType': 'ConnectorSpringDamper', 'stiffness': 4000, 'damping': 10, 'force': 0,
                        'referenceLength':1, 'markerNumbers': [j*nBodies + i,j*nBodies + i+1]})
        mbs.AddObject({'objectType': 'ConnectorSpringDamper', 'stiffness': 4000, 'damping': 10, 'force': 0,
                        'referenceLength':1, 'markerNumbers': [j*nBodies + i,(j+1)*nBodies + i]})
        #diagonal spring: l*sqrt(2)
        mbs.AddObject({'objectType': 'ConnectorSpringDamper', 'stiffness': 4000, 'damping': 10, 'force': 0,
                        'referenceLength':sqrt2, 'markerNumbers': [j*nBodies + i,(j+1)*nBodies + i+1]})

for i in range(nBodies-1): 
    j = nBodies2-1
    mbs.AddObject({'objectType': 'ConnectorSpringDamper', 'stiffness': 4000, 'damping': 10, 'force': 0,
                    'referenceLength':1, 'markerNumbers': [j*nBodies + i,j*nBodies + i+1]})
for j in range(nBodies2-1): 
    i = nBodies-1
    mbs.AddObject({'objectType': 'ConnectorSpringDamper', 'stiffness': 4000, 'damping': 10, 'force': 0,
                    'referenceLength':1, 'markerNumbers': [j*nBodies + i,(j+1)*nBodies + i]})

#add constraints for testing:
nGround = mbs.AddNode(NodePointGround(referenceCoordinates=[-0.5,0,0])) #ground node for coordinate constraint
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber = nGround, coordinate=0)) #Ground node ==> no action

mNC1 = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber = 1, coordinate=1))
mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround,mNC1]))

mbs.Assemble()
#exu.Print(mbs)

#testIsActive = False
if not testIsActive: 
    SC.renderer.Start()

simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.write = False
#simulationSettings.show.statistics = True

SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.markers.show = False
#SC.visualizationSettings.nodes.defaultSize = 0.05


simulationSettings.staticSolver.newton.numericalDifferentiation.relativeEpsilon = 1e-5*0.01
#simulationSettings.staticSolver.newton.relativeTolerance = 1e-6#*1e5
#simulationSettings.staticSolver.newton.absoluteTolerance = 1e-1
#simulationSettings.staticSolver.numberOfLoadSteps = 10
#simulationSettings.staticSolver.loadStepGeometric = True
simulationSettings.staticSolver.verboseMode = 2

#dense solver:
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EXUdense
mbs.SolveStatic(simulationSettings)

u = mbs.GetNodeOutput(nBodies-2, exu.OutputVariableType.Position) #tip node
exu.Print('static tip displacement (y)=', u[1])
exu.sys['testResult'] = u[1]

#sparse solver:
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
mbs.SolveStatic(simulationSettings)

u = mbs.GetNodeOutput(nBodies-2, exu.OutputVariableType.Position) #tip node
exu.Print('static tip displacement (y)=', u[1])

#factor 1e-2: 32bit version shows 2.1e-12 error
exu.sys['testResult'] = 1e-2*u[1]

if not testIsActive: 
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop() 



