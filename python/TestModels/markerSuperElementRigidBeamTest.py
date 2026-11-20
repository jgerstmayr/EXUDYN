#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  MarkerSuperElementRigid on beams of ObjectFFRFreducedOrder bodies under large deflection, against a mesh of
#           nonlinear tetrahedra (ObjectSolidFEM) as reference (#3606). A straight beam or an L shape of square,
#           closed cross section is cut into boxes; each box is an ObjectFFRFreducedOrder with Hurty-Craig-Bampton
#           modes (RBE3 interfaces on its two end faces), the boxes are connected by GenericJoint on
#           MarkerSuperElementRigid of their faces, the first face is clamped, and a force and a torque act on
#           the last face, rising within a tenth of the first period. The interfaces use useAlternativeApproach = 0 (standard), 1 (alternative) or 2 (best-fit
#           rotation); the reference is one conforming mesh of the whole shape with the same clamp and load on
#           best-fit markers. Run directly, it simulates the reference for a few oscillations and the reduced models
#           for 100 oscillations of the first bending mode, prints the differences and plots the tip displacement;
#           the test suite runs a coarse, short version. The best fit from the modal matrices of precomputeMarkerModes
#           (#3612) is checked against the one from the mesh nodes.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMinterface, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
import numpy as np
from exudyn import cMath
import time

testIsActive = exu.sys.get('testIsActive', False)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#parameters; run directly, change these
shape = 'straight'           #'straight' or 'L'
modes = [0, 1, 2]            #the values of useAlternativeApproach compared
(h, E, nu, rho) = (0.2, 1e7, 0.3, 1000.) #square cross section h x h
cellSize = 0.1               #the cells of the tetrahedral meshes, h/cellSize cells across
nEigenModes = 8              #eigen modes of each box in addition to the 6 static modes of its second interface
loadFactor = 1.              #1: about 0.4 rad of static bending and 0.15 rad of torsion at the tip of the straight beam
periodsReference = 4         #the reference over a few oscillations (about 1 minute each)
periodsReduced = 100         #the reduced models over many
stepsPerPeriod = 100
spectralRadius = 0.8         #of the generalized-alpha method
if testIsActive:
    (cellSize, nEigenModes, periodsReference, periodsReduced, stepsPerPeriod) = (0.2, 4, 0.1, 0.1, 100)

if shape == 'straight':
    (L, nBoxes) = (2., 2)
    boxes = [[i*L/nBoxes, (i+1)*L/nBoxes, -h/2, h/2, -h/2, h/2] for i in range(nBoxes)]
    (clampNormal, tipNormal) = ([1, 0, 0], [1, 0, 0])
    I = h**4/12
    force = [0, 0.4*2*E*I/L**2, 0]                                 #tip rotation F L^2/(2 E I) = 0.4 (linear)
    torque = [0.15*(E/(2*(1 + nu)))*0.1406*h**4/L, 0, 0]          #twist T L/(G J) = 0.15
    period = 2*np.pi/(1.875**2*np.sqrt(E*I/(rho*h**2*L**4)))
else: #L shape: leg 1 along x, leg 2 along y from the end of leg 1
    (L1, L2) = (1.2, 1.2)
    boxes = [[0., L1, -h/2, h/2, -h/2, h/2], [L1 - h, L1, h/2, h/2 + L2, -h/2, h/2]]
    (clampNormal, tipNormal) = ([1, 0, 0], [0, 1, 0])
    I = h**4/12
    force = [0, 0, 0.1*2*E*I/L2**2]                                #out of plane: bends leg 2, twists and bends leg 1
    torque = [0, 0, 0]
    period = 2*np.pi/(1.875**2*np.sqrt(E*I/(rho*h**2*(L1 + L2)**4)))
force = list(loadFactor*np.array(force))
torque = list(loadFactor*np.array(torque))
stepSize = period/stepsPerPeriod
rampTime = 0.1*period

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#meshes and faces
def BoxMesh(box, keepBoxes=None):
    """a TET10 mesh of the box; with keepBoxes, the box is the bounding box and only the cells inside one of keepBoxes
    are kept, so that the union of the boxes is one conforming mesh"""
    fem = FEMinterface()
    size = [box[1] - box[0], box[3] - box[2], box[5] - box[4]]
    fem.CreateTetrahedralBlockMesh(size=size, divisions=[int(round(s/cellSize)) for s in size], meshOrder=2,
                                   position=[box[0], box[2], box[4]])
    if keepBoxes is not None:
        nodes = fem.nodes['Position']
        elements = fem.elements[0]['Tet10']
        centers = nodes[elements[:, :4]].mean(axis=1)
        inside = np.zeros(len(elements), dtype=bool)
        for b in keepBoxes:
            inside |= np.all((centers >= np.array(b[0::2])) & (centers <= np.array(b[1::2])), axis=1)
        elements = elements[inside]
        used = np.unique(elements)
        newIndex = -np.ones(len(nodes), dtype=int)
        newIndex[used] = np.arange(len(used))
        fem.nodes = {'Position': nodes[used]}
        fem.elements = [{'Name': 'block', 'Tet10': newIndex[elements]}]
        fem.VolumeToSurfaceElements()
    return fem

def FaceNodes(fem, rectangle):
    """the mesh nodes in the rectangle [xmin, xmax, ymin, ymax, zmin, zmax], one of its extents zero, and their
    weights from the surface areas"""
    p = fem.nodes['Position']
    tol = 1e-6
    inside = np.all((p >= np.array(rectangle[0::2]) - tol) & (p <= np.array(rectangle[1::2]) + tol), axis=1)
    nodes = list(np.nonzero(inside)[0])
    return nodes, list(fem.GetNodeWeightsFromSurfaceAreas(nodes))

def Contact(a, b):
    """the face where the boxes a and b touch"""
    lower = np.maximum(np.array(a[0::2]), np.array(b[0::2]))
    upper = np.minimum(np.array(a[1::2]), np.array(b[1::2]))
    return [lower[0], upper[0], lower[1], upper[1], lower[2], upper[2]]

def EndFace(box, normal, atEnd):
    """the end face of the box normal to the axis of normal, at its upper end if atEnd"""
    k = int(np.argmax(np.abs(normal)))
    face = list(box)
    face[2*k + (0 if atEnd else 1)] = box[2*k + (1 if atEnd else 0)]
    return face

clampFace = EndFace(boxes[0], clampNormal, False)
tipFace = EndFace(boxes[-1], tipNormal, True)
clampCenter = [0.5*(clampFace[0] + clampFace[1]), 0.5*(clampFace[2] + clampFace[3]), 0.5*(clampFace[4] + clampFace[5])]

def Settings(tEnd):
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = max(1, int(round(tEnd/stepSize)))
    settings.timeIntegration.generalizedAlpha.spectralRadius = spectralRadius
    settings.timeIntegration.generalizedAlpha.computeInitialAccelerations = False #the load starts from zero
    settings.timeIntegration.newton.relativeTolerance = 1e-8
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = not testIsActive #for the SolutionViewer of the last model
    settings.solution.file.writePeriod = period/20
    settings.solution.sensors.writePeriod = stepSize
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def LoadRamp(mbs, t, load):
    """the load rises smoothly within rampTime and stays, so that the meshes are not excited at their highest
    frequencies"""
    factor = 1. if t >= rampTime else 0.5*(1 - cMath.cos(np.pi*t/rampTime))
    return list(factor*np.array(load))

def AddClampLoadSensor(mbs, markerClamp, markerTip):
    oGround = mbs.AddObject(ObjectGround())
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=clampCenter))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, markerClamp], constrainedAxes=[1]*6,
                               visualization=VGenericJoint(axesRadius=0.02*h, axesLength=0.2*h)))
    mbs.AddLoad(LoadForceVector(markerNumber=markerTip, loadVector=force, loadVectorUserFunction=LoadRamp))
    mbs.AddLoad(LoadTorqueVector(markerNumber=markerTip, loadVector=torque, loadVectorUserFunction=LoadRamp))
    return [mbs.AddSensor(SensorMarker(markerNumber=markerTip, outputVariableType=variable, storeInternal=True))
            for variable in [exu.OutputVariableType.Position, exu.OutputVariableType.RotationMatrix]]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Reference(tEnd):
    """one mesh of nonlinear tetrahedra; clamp and load on best-fit markers"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    bounds = [min(b[0] for b in boxes), max(b[1] for b in boxes), min(b[2] for b in boxes), max(b[3] for b in boxes),
              min(b[4] for b in boxes), max(b[5] for b in boxes)]
    fem = BoxMesh(bounds, boxes)
    material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    [oMesh, nodes] = fem.CreateSolidFEM(mbs, material)
    markers = []
    for face in [clampFace, tipFace]:
        (faceNodes, weights) = FaceNodes(fem, face)
        markers.append(mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=faceNodes,
                                                             weightingFactors=weights, useAlternativeApproach=2)))
    sensors = AddClampLoadSensor(mbs, markers[0], markers[1])
    mbs.Assemble()
    mbs.SolveDynamic(Settings(tEnd))
    return mbs, [mbs.GetSensorStoredData(s) for s in sensors]

def MassStiffness(fem):
    """the linear mass and stiffness matrices of the mesh, from an ObjectSolidFEM in its reference configuration"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    fem.CreateSolidFEM(mbs, material)
    mbs.Assemble()
    [M, K, D] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
    fem.massMatrix = M
    fem.stiffnessMatrix = K

reducedBodies = [] #the meshes, interfaces and modes of the boxes, computed once
for (i, box) in enumerate(boxes):
    fem = BoxMesh(box)
    MassStiffness(fem)
    previousFace = clampFace if i == 0 else Contact(boxes[i - 1], box)
    nextFace = tipFace if i == len(boxes) - 1 else Contact(box, boxes[i + 1])
    faces = [FaceNodes(fem, previousFace), FaceNodes(fem, nextFace)]
    fem.ComputeHurtyCraigBamptonModes(boundaryNodesList=[f[0] for f in faces], nEigenModes=nEigenModes, useSparseSolver=True,
                                      computationMode=HCBstaticModeSelection.RBE3, boundaryNodesWeights=[f[1] for f in faces])
    reducedBodies.append([ObjectFFRFreducedOrderInterface(fem), faces])

def Reduced(mode, tEnd, precomputeMarkerModes=True):
    """the boxes as ObjectFFRFreducedOrder, connected by GenericJoint on MarkerSuperElementRigid with
    useAlternativeApproach = mode"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    markers = []
    for (cms, faces) in reducedBodies:
        oBody = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0])['oFFRFreducedOrder']
        mbs.SetObjectParameter(oBody, 'precomputeMarkerModes', precomputeMarkerModes)
        markers.append([mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=nodes, weightingFactors=weights,
                                                              useAlternativeApproach=mode)) for (nodes, weights) in faces])
    for i in range(len(markers) - 1):
        mbs.AddObject(GenericJoint(markerNumbers=[markers[i][1], markers[i + 1][0]], constrainedAxes=[1]*6,
                                   visualization=VGenericJoint(axesRadius=0.02*h, axesLength=0.2*h)))
    sensors = AddClampLoadSensor(mbs, markers[0][0], markers[-1][1])
    mbs.Assemble()
    try:
        mbs.SolveDynamic(Settings(tEnd))
    except exu.SolverError:
        exu.Print('useAlternativeApproach =', mode, ': the solver FAILED at t =', round(mbs.systemData.GetTime(), 4), 's')
    return mbs, [mbs.GetSensorStoredData(s) for s in sensors]

def RotationAngle(R0, R1):
    """the angle of the relative rotation of two rotation matrices, given as rows of 9 values"""
    R = np.array(R0).reshape(3, 3).T @ np.array(R1).reshape(3, 3)
    return cMath.acos(float(np.clip(0.5*(np.trace(R) - 1), -1, 1)))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
exu.Print('shape', shape, ': period of the first bending mode', round(period, 4), 's, step', round(stepSize, 5), 's')
timer = time.time()
(mbsReference, reference) = Reference(periodsReference*period)
exu.Print('reference:', round(time.time() - timer, 1), 's, tip at the end', np.round(reference[0][-1, 1:], 5))

results = {}
testResult = np.sum(reference[0][-1, 1:])
nReference = len(reference[0])
for mode in modes:
    timer = time.time()
    (mbsReduced, data) = Reduced(mode, periodsReduced*period)
    results[mode] = data
    n = min(nReference, len(data[0]))
    position = data[0][:n, 1:]
    rotation = data[1][:n, 1:]
    differences = np.linalg.norm(position - reference[0][:n, 1:], axis=1)
    difference = differences.max()
    differenceFirst = differences[:min(n, stepsPerPeriod + 1)].max() #before a drift of the phase adds up
    angle = max(RotationAngle(rotation[k], reference[1][k, 1:]) for k in range(n))
    amplitude = np.linalg.norm(data[0][:, 1:] - data[0][0, 1:], axis=1)
    n10 = max(1, min(len(amplitude)//2, stepsPerPeriod)) #one period
    exu.Print('useAlternativeApproach =', mode, ':', round(time.time() - timer, 1), 's; the tip differs from the reference by',
              round(differenceFirst, 5), 'm in the first period,', round(difference, 5), 'm and', round(angle, 5), 'rad over its time; largest tip displacement in the first and the last period',
              round(amplitude[:n10].max(), 5), round(amplitude[-n10:].max(), 5))
    testResult += np.sum(data[0][-1, 1:])

if 2 in modes: #the best fit from the modal matrices against the one from the mesh nodes, over one period (#3612)
    (mbsNodes, dataNodes) = Reduced(2, min(1, periodsReduced)*period, precomputeMarkerModes=False)
    n = min(len(dataNodes[0]), len(results[2][0]))
    differenceNodes = np.max(np.abs(dataNodes[0][:n, 1:] - results[2][0][:n, 1:]))
    exu.Print('best fit from the modal matrices against the mesh nodes: largest difference', differenceNodes)
    testResult += float(differenceNodes < 1e-10)

if not testIsActive:
    import matplotlib.pyplot as plt
    labels = {0: 'standard (0)', 1: 'alternative (1)', 2: 'best fit (2)'}
    (figure, axes) = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    for (k, name) in enumerate(['x', 'y', 'z']):
        axes[k].plot(reference[0][:, 0], reference[0][:, 1 + k], 'k', linewidth=2.5, label='tetrahedra (reference)')
        for mode in modes:
            n = min(nReference, len(results[mode][0]))
            axes[k].plot(results[mode][0][:n, 0], results[mode][0][:n, 1 + k], label=labels[mode])
        axes[k].set_ylabel('tip ' + name + ' (m)')
        axes[k].grid(True)
    axes[0].legend()
    axes[-1].set_xlabel('time (s)')
    figure.suptitle(shape + ': the tip against the reference')

    (figure, axes) = plt.subplots(len(modes), 1, sharex=True, figsize=(10, 8))
    for (k, mode) in enumerate(modes):
        data = results[mode][0]
        axes[k].plot(data[:, 0], np.linalg.norm(data[:, 1:] - data[0, 1:], axis=1), label=labels[mode])
        axes[k].set_ylabel('tip displacement (m)')
        axes[k].legend()
        axes[k].grid(True)
    axes[-1].set_xlabel('time (s)')
    figure.suptitle(shape + ': the reduced models over ' + str(periodsReduced) + ' oscillations')
    plt.show()

    mbsReduced.SolutionViewer() #the last of the reduced models

exu.Print('solution of markerSuperElementRigidBeamTest=', testResult)
exu.sys['testResult'] = testResult
