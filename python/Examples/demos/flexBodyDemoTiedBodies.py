#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A flexible pendulum of three parts tied at their interfaces: a box-section bar of TET10 elements in three
#           pieces, the upper two of aluminium as ObjectFFRFreducedOrder bodies with the interface modes FlexibleIE
#           (Hurty-Craig-Bampton modes whose interfaces deform with fields of degree 3), the lowest of a soft rubber as
#           geometrically nonlinear ObjectSolidFEM. The pieces are tied by ObjectJointInterface on
#           MarkerSuperElementInterface markers, which join the whole faces with their fields, not only a point and a
#           rotation. The upper piece is hinged at its end; released horizontally, the pendulum swings down and the
#           rubber end lags and bends far, while the reduced pieces move with large rotations and small deformations.
#           The SolutionViewer shows the von Mises stress (stress modes of the reduced bodies, the stresses of the solid);
#           the console prints the angle of the upper piece and the bending of the rubber end at the lowest point.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection, HCBframe
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
import numpy as np
from scipy import sparse

#the pieces along x, each of length L, the square box section of side a and wall t; the hinge at x = 0, height z0
(L, a, t) = (0.5, 0.06, 0.015)
cellsX = 10
z0 = 1.6
aluminium = MaterialSolidBasic(density=2700, youngsModulus=7e10, poissonsRatio=0.33)
rubber = MaterialSolidBasic(density=1100, youngsModulus=1e6, poissonsRatio=0.45)
nEigenModes = 8   #per reduced piece
fields = 3        #the degree of the interface fields of FlexibleIE
FlexibleIE = HCBstaticModeSelection.FlexibleIE
g = [0, 0, -9.81]
endTime = 1.2

SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=3.2),
                                            graphics.Brick(centerPoint=[0, -0.08, 0.5*z0], size=[0.08, 0.04, z0 + 0.1],
                                                           color=graphics.color.grey)])

def BoxPiece(x0):
    """a piece of the bar from x0 to x0 + L, the box section centered on the x axis: the block mesh of TET10 without
    the cells of the hollow; the reduced pieces have their frames at the hinge [0, 0, z0]"""
    n = int(round(a/t))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, a, a], divisions=[cellsX, n, n], elementType='Tet10', transformation=exu.HT(translation=[x0, -0.5*a, -0.5*a]))
    elements = fem.elements[0]['Tet10']
    positions = fem.GetNodePositionsAsArray()
    centers = np.mean(positions[elements[:, :4]], axis=1)
    (j, k) = (np.floor((centers[:, 1] + 0.5*a)/t), np.floor((centers[:, 2] + 0.5*a)/t))
    elements = elements[(j == 0) | (j == n - 1) | (k == 0) | (k == n - 1)]
    used = np.unique(elements)
    newIndex = -np.ones(len(positions), dtype=int)
    newIndex[used] = np.arange(len(used))
    fem.nodes = {'Position': positions[used]}
    fem.elements = [{'Name': 'box', 'Tet10': newIndex[elements]}]
    fem.surface = []
    fem.VolumeToSurfaceElements()
    return fem

def Face(fem, x):
    return fem.GetNodesInPlane([x, 0, 0], [1, 0, 0])

def InterfaceMarker(body, fem, nodes, rotationMode=exu.MarkerRotationMode.Alternative):
    interface = fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes), fields)
    return mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body, meshNodeNumbers=interface['nodes'], rotationMode=rotationMode,
                                                     weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                                                     interfaceFieldCoefficients=interface['coefficients'], interfaceAxes=interface['axes'],
                                                     interfaceLength=interface['length']))

def Reduced(x0, interfaces, color):
    """a reduced piece with FlexibleIE at the faces of interfaces; the face at x = 0 of the first piece rides on stiff
    springs with the frame, whose node is hinged"""
    fem = BoxPiece(x0)
    fem.ComputeMassAndStiffnessMatrices(aluminium)
    if x0 == 0:
        dofs = np.ravel([[3*i, 3*i + 1, 3*i + 2] for i in Face(fem, 0)])
        springs = np.zeros(fem.stiffnessMatrix.shape[0])
        springs[dofs] = 1e4*aluminium.youngsModulus*t
        fem.stiffnessMatrix = fem.stiffnessMatrix + sparse.diags(springs)
    faces = [Face(fem, x) for x in interfaces]
    fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(f, fem.GetNodeWeightsFromSurfaceAreas(f)) for f in faces], nEigenModes, computationMode=FlexibleIE, interfaceFields=fields,
                                      frame=HCBframe.firstInterface if x0 != 0 else HCBframe.none)
    fem.ComputePostProcessingModes(aluminium)
    body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, z0], gravity=g, color=color)
    return (body, fem)

#the upper piece, hinged about y at x = 0 through its frame; the middle piece; the rubber end
(bodyA, femA) = Reduced(0, [L], [0.3, 0.5, 0.8, 1])
mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground, localHT=exu.HT(translation=[0, 0, z0]))),
                                                mbs.AddMarker(MarkerNodeRigid(nodeNumber=bodyA['nRigidBody']))],
                                 constrainedAxes=[1, 1, 1, 1, 0, 1], visualization=VObjectJointGeneric(show=False)))
(bodyB, femB) = Reduced(L, [L, 2*L], [0.3, 0.6, 0.6, 1])
femC = BoxPiece(2*L)
femC.nodes['Position'] = femC.nodes['Position'] + [0, 0, z0] #the solid has its nodes in global coordinates
[oRubber, _] = CreateSolidFEM(mbs, femC, mbs.AddMaterial(rubber), color=[0.8, 0.4, 0.2, 1])
mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oRubber)), loadVector=g))

oA, oB = bodyA['oFFRFreducedOrder'], bodyB['oFFRFreducedOrder']
mbs.AddObject(ObjectJointInterface(markerNumbers=[InterfaceMarker(oA, femA, Face(femA, L)), InterfaceMarker(oB, femB, Face(femB, L))]))
mbs.AddObject(ObjectJointInterface(markerNumbers=[InterfaceMarker(oB, femB, Face(femB, 2*L)),
                                                  InterfaceMarker(oRubber, femC, Face(femC, 2*L), exu.MarkerRotationMode.BestFit)]))

#the angle of the upper piece; the end of the rubber relative to the line of the upper piece
mCut = InterfaceMarker(oB, femB, Face(femB, 2*L))
endFace = Face(femC, 3*L)
mTip = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oRubber, meshNodeNumbers=endFace,
                                                weightingFactors=femC.GetNodeWeightsFromSurfaceAreas(endFace)))
sAngle = mbs.AddSensor(SensorNode(nodeNumber=bodyA['nRigidBody'], outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
sCut = mbs.AddSensor(SensorMarker(markerNumber=mCut, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
sTip = mbs.AddSensor(SensorMarker(markerNumber=mTip, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
mbs.Assemble()

settings = exu.SimulationSettings()
settings.timeIntegration.endTime = endTime
settings.timeIntegration.numberOfSteps = 1200
settings.timeIntegration.verboseMode = 1
settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
settings.solution.file.writePeriod = endTime/100
settings.solution.sensors.writePeriod = endTime/600
mbs.SolveDynamic(settings)

#at the lowest point of the swing, the angle of the upper piece about y is pi/2: the rubber end against the straight line
angle = mbs.GetSensorStoredData(sAngle)[:, 2]
row = int(np.argmin(np.abs(angle - 0.5*np.pi)))
(cut, tip) = (mbs.GetSensorStoredData(sCut)[row, 1:4], mbs.GetSensorStoredData(sTip)[row, 1:4])
exu.Print('the pendulum hangs down at t = %.3f s; the rubber end there %.1f mm behind the line of the bar, the cut at %s'
          % (mbs.GetSensorStoredData(sAngle)[row, 0], 1000*(tip[0] - cut[0]), np.round(cut, 3)))

SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
SC.visualizationSettings.contour.outputVariableComponent = -1 #von Mises
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.loads.show = False
SC.visualizationSettings.openGL.light0.shadow = 0.3
SC.visualizationSettings.openGL.multiSampling = 4
mbs.SolutionViewer()
