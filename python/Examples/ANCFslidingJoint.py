#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  a rigid body hanging on a 3D ANCF cable by a sliding joint: ObjectJointCurve on a MarkerBeamCurve over
#           the chain of cable elements, on the shape of the cable elements (elementShape)
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-03-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import ObjectANCFCable, VObjectANCFCable, InertiaCuboid, MarkerBodyRigid,\
                        NodeGenericData, ObjectJointCurve, MarkerBeamCurve
import exudyn.graphics as graphics
from exudyn.beams import GenerateBeamElementsAlongLine

import numpy as np

#create an environment for mini example
SC = exu.SystemContainer()
mbs = SC.AddSystem()

L = 2
hg = 1 #ground offset y
rCable = 0.01
oGround=mbs.CreateGround(referencePosition= [0,0,0],
                         graphicsDataList=[graphics.CheckerBoard([0.5*L,-hg,0], normal=[0,1,0],size=3),
                                           graphics.Cylinder([0,0,0],[0,-hg,0],radius=rCable*2, color=graphics.color.orange),
                                           graphics.Cylinder([L,0,0],[0,-hg,0],radius=rCable*2, color=graphics.color.orange)
                                           ])

rhoA = 7800*rCable**2*np.pi
EA = 0.25*100000.
EI = 1

nCables = 1
for i in range(nCables):
    p0 = np.array([0,0,i*0.1])
    p1 = p0 + [L,0,0]

    cable = ObjectANCFCable(massPerLength=rhoA, 
                  bendingStiffness = EI, 
                  bendingDamping = EI*0.02,
                  axialStiffness=EA,
                  axialDamping=EA*0.02,
                  visualization=VObjectANCFCable(radius = rCable),
                  )

    ancf=GenerateBeamElementsAlongLine(mbs=mbs,
                  positionStart=p0, positionEnd=p1,
                  numberOfElements=48, #converged to 4 digits
                  beamTemplate=cable, #this defines the beam element properties
                  gravity = [0,-9.81,0],
                  groundConstraintsStart = [1,1,1, 0,1,1], #add constraints for pos and rot (r'_y,r'_z)
                  groundConstraintsEnd = [1,1,1, 0,1,1], #add constraints for pos and rot (r'_y,r'_z)
                  )
    #ancf=[cableNodeList, cableObjectList, loadList, cableNodePositionList, cableCoordinateConstraintList]


slidingCoordinateInit = 0.1*L

hy = 0.4 #height of rigid body
sz = 5*rCable #z-displacement of rigid body
cubeLengths = [5*rCable,hy-2*rCable,10*rCable]
oRigid = mbs.CreateRigidBody(referencePosition=[slidingCoordinateInit, -0.5*hy,-sz],
                    inertia=InertiaCuboid(2*7800, cubeLengths),
                    gravity=[0,-9.81,0],
                    graphicsDataList=[graphics.Brick(size=cubeLengths, color=graphics.color.dodgerblue),
                                      graphics.Sphere([0,0.5*hy,sz], radius=2*rCable, color=graphics.color.red)]
                    )
mRigidTop = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRigid, localHT=exu.HT(translation=[0,0.5*hy,sz])))

addSlidingJoint = True
if addSlidingJoint:
    #one curve marker over the chain of cable elements; the curve parameter s is the arc length along the cable;
    #elementShape: the curve is the cable itself, the force of the joint acts on the nodes of its element only;
    #False gives the curvature continuous B-spline of the nodes
    mCable = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=ancf['elements'], elementShape=True))
    #the data node: the active segment (-1: the one that contains s) and the initial curve parameter s
    nodeDataSJ = mbs.AddNode(NodeGenericData(initialCoordinates=[-1, slidingCoordinateInit], numberOfDataCoordinates=2))
    slidingJoint = mbs.AddObject(ObjectJointCurve(markerNumbers=[mRigidTop, mCable], nodeNumber=nodeDataSJ))


#assemble and solve system for default parameters
mbs.Assemble()

endTime=10
stepSize = 0.5e-3

simulationSettings = exu.SimulationSettings()

#simulationSettings.solution.file.write = False
simulationSettings.solution.file.writePeriod = 0.02 #data not used
simulationSettings.solution.file.binary = True
simulationSettings.solution.precision = 6 #float
simulationSettings.solution.sensors.writePeriod = 0.002 #data not used
simulationSettings.timeIntegration.verboseMode = 1 #turn off, because of lots of output
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.parallel.numberOfThreads = 1
simulationSettings.show.computationTime = True
simulationSettings.show.statistics = True

simulationSettings.timeIntegration.numberOfSteps = int(endTime/stepSize)
simulationSettings.timeIntegration.endTime = endTime
simulationSettings.timeIntegration.newton.useModifiedNewton = True

#simulationSettings.timeIntegration.realtime.active = True
#simulationSettings.timeIntegration.realtime.factor = 0.5

SC.visualizationSettings.openGL.multiSampling = 4

SC.visualizationSettings.general.graphicsUpdateInterval = 0.02
SC.visualizationSettings.view0.window.renderWindowSize=[1200,1024]
SC.visualizationSettings.view0.camera.perspective = 0.5
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.light0.position = [2,10,2,1]
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.connectors.show = False
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++

SC.renderer.Start()
SC.renderer.SetModelView(zoom=1.335652,rotationVector=[0.7933899,0.5903195,0.2917689],centerPoint=[1.012,-0.349,0])
SC.renderer.DoIdleTasks()

mbs.SolveDynamic(simulationSettings)

SC.renderer.DoIdleTasks()
SC.renderer.Stop() #safely close rendering window!

mbs.SolutionViewer()
