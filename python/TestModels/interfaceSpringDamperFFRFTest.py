#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Two ObjectFFRFreducedOrder joined at a cut by ObjectConnectorInterfaceSpringDamper, a stiff layer at the
#           nodes of the cut, on MarkerSuperElementInterface: a
#           C profile of Tet10, clamped at x = 0 and twisted by an end moment, as one reduced body and cut at L/2 into
#           two reduced bodies with the interface modes FlexibleIE (fields of degree 3) or RBE3, and as the clamped half
#           reduced and tied to the loaded half as ObjectSolidFEM, against the mesh as geometrically nonlinear
#           ObjectSolidFEM. Static: a small moment (linear range) and a large one (a twist of
#           about 0.3 rad); dynamic: a moment step, the twist of the tied bodies against the one reduced body. The result
#           is the sum of the twists over that of the solid and of the dynamic differences plus the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMinterface, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath
from scipy import sparse

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('interfaceSpringDamperFFRFTest: FAILED: ' + message)
        failed += 1

(t, L, cells) = (0.05, 1.2, 4)        #wall thickness, length, cells along x
material = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
nEigenModes = 8                      #per reduced body
fields = 3                           #the degree of the interface fields of FlexibleIE

def CProfile(length, cellsX, x0=0.):
    """a C profile along x, open towards +y: the web y in [0, t], z in [0, 4t], the flanges z in [0, t] and [3t, 4t],
    y in [0, 3t]; the block mesh of Tet10 without the cells of the opening"""
    fem = FEMinterface()
    fem.CreateTetrahedralBlockMesh(size=[length, 3*t, 4*t], divisions=[cellsX, 3, 4], meshOrder=2, position=[x0, 0, 0])
    elements = fem.elements[0]['Tet10']
    positions = fem.GetNodePositionsAsArray()
    centers = np.mean(positions[elements[:, :4]], axis=1)
    (j, k) = (np.floor(centers[:, 1]/t), np.floor(centers[:, 2]/t))
    elements = elements[(j == 0) | (k == 0) | (k == 3)]
    used = np.unique(elements)
    newIndex = -np.ones(len(positions), dtype=int)
    newIndex[used] = np.arange(len(used))
    fem.nodes = {'Position': positions[used]}
    fem.elements = [{'Name': 'C', 'Tet10': newIndex[elements]}]
    fem.surface = []
    fem.VolumeToSurfaceElements()
    return fem

def Clamped(fem):
    """the mass and stiffness matrices with the nodes at x = 0 on stiff springs to the frame, which is fixed"""
    fem.ComputeMassAndStiffnessMatrices(material)
    dofs = np.ravel([[3*i, 3*i + 1, 3*i + 2] for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])])
    springs = np.zeros(fem.stiffnessMatrix.shape[0])
    springs[dofs] = 1e4*material.youngsModulus*t
    fem.stiffnessMatrix = fem.stiffnessMatrix + sparse.diags(springs)

def EndMarker(mbs, body, fem, x, rotationMode=exu.MarkerRotationMode.Alternative):
    nodes = fem.GetNodesInPlane([x, 0, 0], [1, 0, 0])
    return mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body, meshNodeNumbers=nodes, rotationMode=rotationMode,
                                                 weightingFactors=fem.GetNodeWeightsFromSurfaceAreas(nodes)))

def FixFrame(mbs, item):
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localPosition=[0, 0, 0]))
    mFrame = mbs.AddMarker(MarkerNodeRigid(nodeNumber=item['nRigidBody']))
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[mGround, mFrame], constrainedAxes=[1]*6))

def TwistAngle(mbs, marker):
    R = np.array(mbs.GetMarkerOutput(marker, exu.OutputVariableType.RotationMatrix)).reshape(3, 3)
    return cMath.atan2(R[2, 1], R[1, 1])

def Settings(endTime=1, steps=4):
    settings = exu.SimulationSettings()
    settings.staticSolver.numberOfLoadSteps = steps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = 50
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.show.statistics = False
    settings.solution.file.write = False
    settings.solution.sensors.writePeriod = endTime/200
    return settings

#the mesh as ObjectSolidFEM, the nodes at x = 0 on the same stiff springs to the ground; the end face by a BestFit marker
def Solid(moment):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = CProfile(L, cells)
    [oSolid, nodes] = CreateSolidFEM(mbs, fem, material)
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localPosition=[0, 0, 0]))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        mNode = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i]))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], stiffness=[1e4*material.youngsModulus*t]*3,
                                            offset=list(fem.GetNodePositionsAsArray()[i])))
    mEnd = EndMarker(mbs, oSolid, fem, L, exu.MarkerRotationMode.BestFit)
    mbs.AddLoad(LoadTorqueVector(markerNumber=mEnd, loadVector=[moment, 0, 0]))
    mbs.Assemble()
    mbs.SolveStatic(Settings(steps=2 if moment > 1e4 else 1))
    return TwistAngle(mbs, mEnd)

#the reduced bodies: the one body, or two bodies tied at the cut; the end marker carries the moment
def Reduced(moment, cut, mode=HCBstaticModeSelection.FlexibleIE, dynamic=False):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    interfaceFields = fields if mode == HCBstaticModeSelection.FlexibleIE else ()
    if not cut:
        fem = CProfile(L, cells)
        Clamped(fem)
        end = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
        fem.ComputeHurtyCraigBamptonModes([end], nEigenModes, computationMode=mode, excludeRigidBodyMotion=False,
                                          boundaryNodesWeights=[fem.GetNodeWeightsFromSurfaceAreas(end)], interfaceFields=interfaceFields)
        body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs)
        FixFrame(mbs, body)
        (femEnd, bodyEnd) = (fem, body)
    else:
        femA = CProfile(L/2, cells//2)
        Clamped(femA)
        cutA = femA.GetNodesInPlane([L/2, 0, 0], [1, 0, 0])
        femA.ComputeHurtyCraigBamptonModes([cutA], nEigenModes, computationMode=mode, excludeRigidBodyMotion=False,
                                           boundaryNodesWeights=[femA.GetNodeWeightsFromSurfaceAreas(cutA)], interfaceFields=interfaceFields)
        bodyA = ObjectFFRFreducedOrderInterface(femA).AddObjectFFRFreducedOrder(mbs)
        FixFrame(mbs, bodyA)
        femB = CProfile(L/2, cells//2, x0=L/2)
        femB.ComputeMassAndStiffnessMatrices(material)
        (cutB, endB) = (femB.GetNodesInPlane([L/2, 0, 0], [1, 0, 0]), femB.GetNodesInPlane([L, 0, 0], [1, 0, 0]))
        femB.ComputeHurtyCraigBamptonModes([cutB, endB], nEigenModes, computationMode=mode, interfaceFields=interfaceFields,
                                           boundaryNodesWeights=[femB.GetNodeWeightsFromSurfaceAreas(cutB), femB.GetNodeWeightsFromSurfaceAreas(endB)])
        bodyB = ObjectFFRFreducedOrderInterface(femB).AddObjectFFRFreducedOrder(mbs)
        markers = []
        for (fem, body, nodes) in [(femA, bodyA, cutA), (femB, bodyB, cutB)]:
            interface = fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes), interfaceFields)
            markers.append(mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=interface['nodes'],
                                                                     weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                                                                     interfaceFieldCoefficients=interface['coefficients'], interfaceAxes=interface['axes'],
                                                                     interfaceLength=interface['length'])))
        k = 1e3*material.youngsModulus*t #the layer at the nodes of the cut, stiff
        mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=markers, normalStiffness=k, tangentialStiffness=k,
                                                           normalDamping=1e-6*k, tangentialDamping=1e-6*k))
        (femEnd, bodyEnd) = (femB, bodyB)
    mEnd = EndMarker(mbs, bodyEnd['oFFRFreducedOrder'], femEnd, L)
    mbs.AddLoad(LoadTorqueVector(markerNumber=mEnd, loadVector=[moment, 0, 0]))
    mbs.Assemble()
    if not dynamic:
        mbs.SolveStatic(Settings(steps=2 if moment > 1e4 else 1))
        return TwistAngle(mbs, mEnd)
    sensor = mbs.AddSensor(SensorMarker(markerNumber=mEnd, outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(endTime=0.02))
    if not testIsActive and cut and mode == HCBstaticModeSelection.FlexibleIE: #the tied bodies, the deformation scaled
        SC.visualizationSettings.bodies.deformationScaleFactor = 100
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.DisplacementLocal
        SC.visualizationSettings.contour.outputVariableComponent = -1
        mbs.SolutionViewer()
    return mbs.GetSensorStoredData(sensor)[:, 1]

#a reduced body tied to a nonlinear solid: the clamped half reduced, the loaded half as ObjectSolidFEM
def ReducedAndSolid(moment):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    femA = CProfile(L/2, cells//2)
    Clamped(femA)
    cutA = femA.GetNodesInPlane([L/2, 0, 0], [1, 0, 0])
    femA.ComputeHurtyCraigBamptonModes([cutA], nEigenModes, computationMode=HCBstaticModeSelection.FlexibleIE, excludeRigidBodyMotion=False,
                                       boundaryNodesWeights=[femA.GetNodeWeightsFromSurfaceAreas(cutA)], interfaceFields=fields)
    bodyA = ObjectFFRFreducedOrderInterface(femA).AddObjectFFRFreducedOrder(mbs)
    FixFrame(mbs, bodyA)
    femB = CProfile(L/2, cells//2, x0=L/2)
    [oSolid, nodes] = CreateSolidFEM(mbs, femB, material)
    cutB = femB.GetNodesInPlane([L/2, 0, 0], [1, 0, 0])
    markers = []
    for (fem, body, nodes, rotationMode) in [(femA, bodyA['oFFRFreducedOrder'], cutA, exu.MarkerRotationMode.Alternative),
                                             (femB, oSolid, cutB, exu.MarkerRotationMode.BestFit)]:
        interface = fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes), fields)
        markers.append(mbs.AddMarker(MarkerSuperElementInterface(bodyNumber=body, meshNodeNumbers=interface['nodes'], rotationMode=rotationMode,
                                                                 weightingFactors=interface['weights'], interfaceFields=interface['fields'],
                                                                 interfaceFieldCoefficients=interface['coefficients'], interfaceAxes=interface['axes'],
                                                                 interfaceLength=interface['length'])))
    k = 1e3*material.youngsModulus*t
    mbs.AddObject(ObjectConnectorInterfaceSpringDamper(markerNumbers=markers, normalStiffness=k, tangentialStiffness=k))
    mEnd = EndMarker(mbs, oSolid, femB, L, exu.MarkerRotationMode.BestFit)
    mbs.AddLoad(LoadTorqueVector(markerNumber=mEnd, loadVector=[moment, 0, 0]))
    mbs.Assemble()
    mbs.SolveStatic(Settings(steps=2 if moment > 1e4 else 1))
    return TwistAngle(mbs, mEnd)

H = HCBstaticModeSelection
twists = {}
for moment in [1e3, 4e5]:
    reference = Solid(moment)
    exu.Print('moment %.0e: the twist of the nonlinear solid %.6f' % (moment, reference))
    for (name, cut, mode) in [('one reduced body', False, H.FlexibleIE), ('two tied, FlexibleIE', True, H.FlexibleIE),
                              ('two tied, RBE3', True, H.RBE3)]:
        twists[(moment, name)] = Reduced(moment, cut, mode)/reference
        exu.Print('  %-22s twist over the solid %.5f' % (name, twists[(moment, name)]))
    twists[(moment, 'reduced tied to solid')] = ReducedAndSolid(moment)/reference
    exu.Print('  %-22s twist over the solid %.5f' % ('reduced tied to solid', twists[(moment, 'reduced tied to solid')]))

#static checks: the reduced body against the linear solid, the tie against the one reduced body
Check(abs(twists[(1e3, 'one reduced body')] - 1) < 0.01, 'the one reduced body against the solid, linear range')
Check(abs(twists[(1e3, 'two tied, FlexibleIE')]/twists[(1e3, 'one reduced body')] - 1) < 0.01, 'the tied bodies, FlexibleIE')
Check(twists[(1e3, 'two tied, RBE3')] > twists[(1e3, 'two tied, FlexibleIE')], 'RBE3 softer than FlexibleIE')
for moment in [1e3, 4e5]: #the reduced body tied to the nonlinear solid
    Check(abs(twists[(moment, 'reduced tied to solid')] - 1) < 0.01, 'the reduced body tied to the solid, moment ' + str(moment))

#dynamic: a moment step, the twist of the tied bodies against the one reduced body
twistOne = Reduced(1e3, False, dynamic=True)
differences = {}
for (name, mode) in [('FlexibleIE', H.FlexibleIE), ('RBE3', H.RBE3)]:
    differences[name] = np.max(np.abs(Reduced(1e3, True, mode, dynamic=True) - twistOne))/np.max(np.abs(twistOne))
    exu.Print('dynamic: the twist of the two tied bodies, %-10s differs from the one body by %.4f of its largest twist' % (name, differences[name]))
Check(differences['FlexibleIE'] < 0.1 and differences['FlexibleIE'] < differences['RBE3']/3, 'the dynamic twist of the tied bodies')

exu.Print('failed checks:', failed)
u = sum(twists.values()) + sum(differences.values()) + failed
exu.Print('solution of interfaceSpringDamperFFRFTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-6 #penalty ties and stiff springs condition the solves: the result moves by up to 2e-7 with the models run before it in the same process
