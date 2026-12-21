#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactConvexConvex across the edge of a face: a box slides down a tilted plate, both polytopes of
#           graphics.Brick, over its edge and tips off it, without friction and with friction 0.35. While the box
#           overhangs the edge, the contact points include the crossings of the edges of the faces, and when it tips
#           about the edge those of the edge of the plate with the face of the box, so that the force changes
#           continuously: the implicit solver keeps its step except for a few steps at the contact switches. The
#           result is the sum of the checks and of the final positions.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-02
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

checks = []
u = 0
tilt = 0.6 #more than the angle of friction: the box slides towards the edge of the plate at local x = 2
boxSize = [0.8, 0.75, 0.7]
#the start of the box, RotationMatrixY(tilt) @ [-1, 0, 0.40001], without @: its BLAS kernel depends on the CPU
for friction in [0, 0.35]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    plate = graphics.Brick(size=[4, 2, 0.1], color=graphics.color.grey)
    box = graphics.Brick(size=boxSize, color=graphics.color.orange)
    oGround = mbs.CreateGround(graphicsDataList=[graphics.Move(plate, [0, 0, 0], RotationMatrixY(tilt)),
                                                 graphics.CheckerBoard(point=[3, 0, -8.9], size=12)])
    oBox = mbs.CreateRigidBody(inertia=InertiaCuboid(400, boxSize), referencePosition=[-cMath.cos(tilt) + 0.40001*cMath.sin(tilt), 0, cMath.sin(tilt) + 0.40001*cMath.cos(tilt)],
                               referenceRotationMatrix=RotationMatrixY(tilt), gravity=[0, 0, -9.81], graphicsDataList=[box])
    (points0, triangles0) = graphics.ToPointsAndTrigs(box)
    (points1, triangles1) = graphics.ToPointsAndTrigs(plate)
    m0 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBox))
    m1 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=HomogeneousTransformation(RotationMatrixY(tilt), [0, 0, 0])))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=24, initialCoordinates=[1, 0, 0]*8))
    mbs.AddObject(ObjectContactConvexConvex(markerNumbers=[m0, m1], nodeNumber=nData, points0=points0, triangles0=triangles0,
                                            points1=points1, triangles1=triangles1, contactStiffness=1e6, contactDamping=4e3,
                                            dynamicFriction=friction, frictionProportionalZone=0.01,
                                            visualization=VObjectContactConvexConvex(show=False)))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = 2
    simulationSettings.timeIntegration.numberOfSteps = 2000
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.file.writePeriod = 0.01
    SC.visualizationSettings.openGL.advanced.initialModelRotation = (RotationMatrixX(-1.3)@RotationMatrixZ(-0.3)).T.tolist()
    mbs.SolveDynamic(simulationSettings)
    steps = mbs.sys['dynamicSolver'].it.newtonStepsCount
    position = mbs.GetObjectOutputBody(oBox, exu.OutputVariableType.Position)
    exu.Print('friction', friction, ': the box at', position, ',', steps, 'Newton iterations')
    checks += [position[2] < -2, steps < 20000] #off the plate, falling; before the crossings 780000 iterations
    u += position[0] + position[2]

    if not testIsActive:
        SC.visualizationSettings.openGL.light0.shadow = 0.3
        SC.visualizationSettings.nodes.show = False
        SC.visualizationSettings.loads.show = False
        mbs.SolutionViewer()

u += sum(checks)
exu.Print('checks:', checks)
exu.Print('solution of convexEdgeContactTest=', u)
exu.sys['testResult'] = u
