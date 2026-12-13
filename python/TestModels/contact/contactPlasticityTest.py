#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The adhesive elasto-plastic model of the contact points (#3336), contactPlasticityRatio, adhesionCoefficient
#           and constantPullOffForce of ObjectContactConvexConvex as of ObjectContactSphereSphere: two cubes dropped
#           flat onto boxes; the elastic one rests on its 4 corners m g/(4k) deep; the plastic one keeps the plastic
#           overlap lambda_P delta_max of its deepest penetration during the impact (the fourth data coordinate of each
#           corner) and rests on the reloading branch with K2 = k/(1 - lambda_P), pulled down by the pull-off force f0
#           of each corner: delta = lambda_P delta_max + (m g/4 + f0)/K2. Run directly, the SolutionViewer shows both
#           cubes. The result is the sum of the checks and of the final penetrations in mm.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0.75, -0.103], size=2, size2=3, nTiles=8, nTiles2=12)]) #below the two plates

k, d, g, a = 1e5, 200., 9.81, 0.2
lambdaP, f0 = 0.5, 1.
checks = []

def Box(size):
    """the 8 corners and the 12 triangles, with outward normals, of a box centered at the origin"""
    points = [[sx*size[0]/2, sy*size[1]/2, sz*size[2]/2] for sz in [-1, 1] for sy in [-1, 1] for sx in [-1, 1]]
    triangles = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]
    return np.array(points), np.array(triangles)

def Cube(y, color, **law):
    inertia = InertiaCuboid(density=1000, sideLengths=[a]*3)
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, y, 0.1 + a/2 + 0.02] + eulerParameters0))
    body = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=inertia.Mass(), inertia=inertia.GetInertia6D(),
                                         visualization=VObjectRigidBody(graphicsData=[graphics.Brick(size=[a]*3, color=color, addEdges=True)])))
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=[0, 0, -g]))
    mbs.AddObject(ObjectGround(referencePosition=[0, y, 0], visualization=VObjectGround(graphicsData=[graphics.Brick(size=[1, 1, 0.2], color=graphics.color.lightgrey)])))
    points0, triangles0 = Box([a]*3)
    points1, triangles1 = Box([1, 1, 0.2])
    blocks = 4 if law.get('contactPlasticityRatio', 0) else 3
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=8*blocks, initialCoordinates=([1] + [0]*(blocks - 1))*8))
    contact = mbs.AddObject(ObjectContactConvexConvex(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=body)),
                                                                     mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0, y, 0])))],
                                                      nodeNumber=nData, points0=points0, triangles0=triangles0, points1=points1,
                                                      triangles1=triangles1, contactStiffness=k, contactDamping=d, **law))
    sensor = mbs.AddSensor(SensorObject(objectNumber=contact, outputVariableType=exu.OutputVariableType.Distance, storeInternal=True))
    return node, inertia.Mass(), contact, sensor

nElastic, m, cElastic, sElastic = Cube(0, graphics.color.steelblue)
nPlastic, _, cPlastic, sPlastic = Cube(1.5, graphics.color.orange, contactPlasticityRatio=lambdaP, constantPullOffForce=f0)
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 4000
simulationSettings.timeIntegration.endTime = 1
simulationSettings.solution.sensors.writePeriod = simulationSettings.timeIntegration.endTime/simulationSettings.timeIntegration.numberOfSteps
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(simulationSettings)

deltaElastic = -mbs.GetObjectOutput(cElastic, exu.OutputVariableType.Distance)
deltaPlastic = -mbs.GetObjectOutput(cPlastic, exu.OutputVariableType.Distance)
deltaMax = -min(mbs.GetSensorStoredData(sPlastic)[:, 1])
K2 = k/(1 - lambdaP)
#the plastic overlap of a corner, the fourth data coordinate of its block: lambda_P times the deepest penetration of
#all steps - the sensor, written at its period, may miss the deepest instant by a little
overlap = mbs.GetNodeOutput(mbs.GetObject(cPlastic)['nodeNumber'], exu.OutputVariableType.Coordinates)[3]
expected = overlap + (m*g/4 + f0)/K2
exu.Print('elastic: delta =', deltaElastic, 'against m g/(4k) =', m*g/(4*k))
exu.Print('plastic: plastic overlap', overlap, 'against lambda_P delta_max of the sensor', lambdaP*deltaMax, '; delta =', deltaPlastic, 'against', expected)
checks += [abs(deltaElastic - m*g/(4*k)) < 1e-9, abs(deltaPlastic - expected) < 1e-9, abs(overlap - lambdaP*deltaMax) < 1e-3*overlap,
           deltaPlastic > 2*deltaElastic]

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

u = sum(checks) + 1e3*(deltaElastic + deltaPlastic)
exu.Print('checks:', checks)
exu.Print('solution of contactPlasticityTest=', u)
exu.sys['testResult'] = u
