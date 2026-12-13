#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A geometrically nonlinear reduced link between two joints at large deflection, against the full mesh: a
#           TET10 bar 1 x 0.1 x 0.1 of St. Venant-Kirchhoff material, its interfaces at both ends, in a chain of a
#           hub, the link and a guide: the hub turns by 90 degrees and is fixed to the first interface, the second
#           interface is fixed to the guide, whose position is free and whose rotation is prescribed, so that the link
#           is bent by 1 rad and twisted by 0.5 rad relative to the hub, with the strains of a bar bent to a radius
#           of its length. The link as ObjectFFRFreducedOrder of Hurty-Craig-Bampton modes of both interfaces,
#           enriched by modal derivatives and the nonlinear snapshots of the second interface moved, with the
#           hyper-reduced force of ObjectReducedSolidForces and the interface markers in BestFit mode
#           (CreateFFRFReducedOrderObject(hyperReduction=True)), against ObjectSolidFEM with the same joints; the
#           markers in Alternative mode give errors ten times larger. The result is the number of failed checks plus
#           the errors of the end position and of the joint torque against the full mesh.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ffrfHyperReducedLinkTest: FAILED: ' + message)
        failed += 1

material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3) #St. Venant-Kirchhoff
(L, h) = (1., 0.1)
(bending, torsion) = (1., 0.5) #the rotation of the second interface relative to the first, in rad
(endTime, numberOfSteps) = (2., 100) #the motion of the hub and the guide, about a third of the lowest bending period

#the link: Hurty-Craig-Bampton modes of both ends (rigid interfaces), the frame at the first; enriched by the modal
#derivatives of these modes and by the nonlinear static states of the second interface moved in all directions and
#pairs of them, up to 1 rad, the first one clamped; the elastic force sampled on the same states
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[10, 1, 1], elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(material)
interfaces = [fem.GetInterface(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])), fem.GetInterface(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))]
fem.ComputeHurtyCraigBamptonModes(interfaces, 4, frame='firstInterface', computationMode=HCBstaticModeSelection.RBE2)
nLinear = fem.modeBasis['matrix'].shape[1]
Theta = fem.ComputeModalDerivatives(tolerance=1e-2)
U = fem.ComputeNonlinearSnapshots(amplitudes=[0.05*L, bending], pairs=True)
fem.EnrichBasis(np.hstack([Theta, U]))
fem.TrainECSW(snapshotCoordinates=U, tolerance=1e-2)
nModes = fem.modeBasis['matrix'].shape[1]
nSampled = len(fem.hyperReduction['weights'])

def Ramp(t):
    """the smooth motion from 0 to 1 over endTime"""
    return 0.5*(1 - cMath.cos(np.pi*min(t/endTime, 1.)))

def Link(model, rotationMode=exu.MarkerRotationMode.BestFit):
    """the chain of the hub, the link and the guide, the link as 'solid' (ObjectSolidFEM) or 'reduced'; returns the
    position of the guide (the center of the second interface) and the torque of its joint, local, over time, and the
    system"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    nHub = mbs.AddNode(RigidRxyz(referenceCoordinates=[0]*6))
    mbs.AddObject(RigidBody(nodeNumber=nHub, mass=1, inertia=[0.01, 0.01, 0.01, 0, 0, 0],
                            visualization=VRigidBody(graphicsData=[graphics.Brick(size=[0.05, 0.3, 0.3], color=graphics.color.grey)])))
    nGuide = mbs.AddNode(RigidRxyz(referenceCoordinates=[L, 0, 0, 0, 0, 0]))
    mbs.AddObject(RigidBody(nodeNumber=nGuide, mass=1, inertia=[0.01, 0.01, 0.01, 0, 0, 0],
                            visualization=VRigidBody(graphicsData=[graphics.Brick(size=[0.05, 0.2, 0.2], color=graphics.color.orange)])))
    def UFhub(mbs, t, itemNumber, offset): #the hub turns by 90 degrees about z
        return 0.5*np.pi*Ramp(t)
    def UFguideTorsion(mbs, t, itemNumber, offset):
        return torsion*Ramp(t)
    def UFguideBending(mbs, t, itemNumber, offset):
        return (0.5*np.pi - bending)*Ramp(t)
    for k in range(6):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nHub, coordinate=k))],
                                           offsetUserFunction=UFhub if k == 5 else 0))
    for (k, function) in ((3, UFguideTorsion), (4, 0), (5, UFguideBending)): #the rotation of the guide, its position free
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGuide, coordinate=k))],
                                           offsetUserFunction=function))
    if model == 'solid':
        oLink = CreateSolidFEM(mbs, fem, material)[0]
    else:
        oLink = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=fem, rigidBodyNodeType=exu.NodeType.RotationRxyz,
                                                 hyperReduction=True)['FFRFReducedOrderObjectDict']['oFFRFreducedOrder']
    #the interface markers: BestFit as CreateFFRFReducedOrderObject sets them for interfaces of a hyper-reduced body
    [mLink0, mLink1] = [mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oLink, meshNodeNumbers=interface['nodes'],
                                                              weightingFactors=interface['weights'], rotationMode=rotationMode))
                        for interface in interfaces]
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerNodeRigid(nodeNumber=nHub)), mLink0], constrainedAxes=[1]*6))
    oJoint = mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerNodeRigid(nodeNumber=nGuide)), mLink1], constrainedAxes=[1]*6))
    sPosition = mbs.AddSensor(SensorNode(nodeNumber=nGuide, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    sTorque = mbs.AddSensor(SensorObject(objectNumber=oJoint, outputVariableType=exu.OutputVariableType.TorqueLocal, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.timeIntegration.newton.absoluteTolerance = 1e-8 #the stiff coordinates of the enriched basis
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.solution.file.write = not testIsActive and model == 'reduced' and rotationMode == exu.MarkerRotationMode.BestFit
    simulationSettings.solution.sensors.writePeriod = endTime/numberOfSteps
    mbs.SolveDynamic(simulationSettings)
    return (mbs.GetSensorStoredData(sPosition)[:, 1:], mbs.GetSensorStoredData(sTorque)[:, 1:], SC, mbs)

(positionSolid, torqueSolid) = Link('solid')[:2]
(positionReduced, torqueReduced, SC, mbs) = Link('reduced')
(positionAlternative, torqueAlternative) = Link('reduced', exu.MarkerRotationMode.Alternative)[:2]
def Errors(position, torque):
    """the largest errors of the position of the second interface, relative to L, and of the torque of its joint,
    relative to the largest torque, against the full mesh"""
    return (np.max(np.linalg.norm(position - positionSolid, axis=1))/L,
            np.max(np.linalg.norm(torque - torqueSolid, axis=1))/np.max(np.linalg.norm(torqueSolid, axis=1)))
(errorPosition, errorTorque) = Errors(positionReduced, torqueReduced)
(errorPositionAlternative, errorTorqueAlternative) = Errors(positionAlternative, torqueAlternative)
exu.Print('ffrfHyperReducedLinkTest: the basis', nLinear, '->', nModes, 'modes,', nSampled, 'of 60 elements sampled; the end of the link at',
          positionSolid[-1], 'ObjectSolidFEM,', positionReduced[-1], 'reduced; the torque', torqueSolid[-1], 'ObjectSolidFEM,',
          torqueReduced[-1], 'reduced; errors', errorPosition, errorTorque, '; with the markers in Alternative mode',
          errorPositionAlternative, errorTorqueAlternative)
Check(len(positionReduced) == numberOfSteps + 1 and positionSolid[-1][1] > 0.8 and positionSolid[-1][2] > 0.1,
      'the link bent and twisted: ' + str(positionSolid[-1]))
Check(nSampled < 60, 'elements sampled: ' + str(nSampled))
Check(errorPosition < 0.02 and errorTorque < 0.1, 'the reduced link against the full mesh: ' + str((errorPosition, errorTorque)))
Check(errorPositionAlternative > 5*errorPosition, 'the markers in Alternative mode: ' + str(errorPositionAlternative))

if not testIsActive:
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.markers.show = False
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.DisplacementLocal
    SC.visualizationSettings.contour.outputVariableComponent = -1
    mbs.SolutionViewer()

result = failed + errorPosition + errorTorque
exu.Print('solution of ffrfHyperReducedLinkTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #Newton's method of the static states and of the time integration
