#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Which rotationMode of MarkerSuperElementRigid fits bodies of ObjectFFRFreducedOrder (#3606, #3611, #3613):
#           a straight beam or an L shape of square, closed cross section is cut into boxes; each box is an
#           ObjectFFRFreducedOrder with Hurty-Craig-Bampton modes (RBE3 or RBE2 interfaces on its two end faces), the
#           boxes are connected by GenericJoint on MarkerSuperElementRigid of their faces, the first face is clamped,
#           and a force and a couple of forces (a torque that does no work of its own) act on the last face, rising
#           within a tenth of the first period. The reference are the same boxes as meshes of nonlinear tetrahedra
#           (ObjectSolidFEM) with the same joints: on BestFit markers for RBE3, on a light rigid body that holds each
#           node of the face by a spherical joint for RBE2. Each rotationMode is compared with the reference over
#           a few oscillations and run for 100 oscillations:
#           - Alternative (the default): the closest to the reference and stable - the mode for these bodies;
#           - BestFit: stable, but 2 to 4 times the error of Alternative once a face turns by more than about 0.1 rad
#             relative to the frame of its body - the mode for superelements without a frame
#             (markerSuperElementRigidSolidTest.py);
#           - Standard (deprecated): half the bending rotation of a flat face - the beam is too stiff.
#           Run directly, it runs the setups below with the full meshes, prints the comparison, plots the tip and
#           shows the default model in the renderer; the test suite runs a coarse, short version. The best fit from
#           the modal matrices of precomputeMarkerModes (#3612) is checked against the one from the mesh nodes.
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
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath
import time

testIsActive = exu.sys.get('testIsActive', False)
RM = exu.MarkerRotationMode

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#parameters; run directly, change these
setups = ['straight', 'straightRBE2', 'L'] #straight beam with RBE3 or RBE2 interfaces, L shape with RBE3
modes = [RM.Alternative, RM.BestFit, RM.Standard]
(h, E, nu, rho) = (0.2, 1e7, 0.3, 1000.) #square cross section h x h
cellSize = 0.1               #the cells of the tetrahedral meshes, h/cellSize cells across
nEigenModes = 8              #eigen modes of each box in addition to the 6 static modes of its second interface
periodsReference = 2         #the reference over a few oscillations
periodsReduced = 100         #the reduced models over many
stepsPerPeriod = 100
spectralRadius = 0.8         #of the generalized-alpha method
coupleArm = 0.1              #the distance of the two forces of the couple
if testIsActive:
    (setups, cellSize, nEigenModes, periodsReference, periodsReduced) = (['straight', 'straightRBE2', 'L'], 0.2, 4, 0.1, 0.1)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#meshes and faces
def BoxMesh(box):
    """a TET10 mesh of the box [x0, x1, y0, y1, z0, z1]"""
    fem = FEMinterface()
    size = [box[1] - box[0], box[3] - box[2], box[5] - box[4]]
    fem.CreateTetrahedralBlockMesh(size=size, divisions=[max(1, int(round(s/cellSize))) for s in size], meshOrder=2,
                                   position=[box[0], box[2], box[4]])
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

def Setup(name):
    """the boxes, the faces, the loads and the period of a setup"""
    s = {'name': name, 'rbe': 'RBE2' if name.endswith('RBE2') else 'RBE3'}
    I = h**4/12
    if name.startswith('straight'):
        (L, nBoxes) = (2., 2)
        s['boxes'] = [[i*L/nBoxes, (i+1)*L/nBoxes, -h/2, h/2, -h/2, h/2] for i in range(nBoxes)]
        (clampNormal, tipNormal) = ([1, 0, 0], [1, 0, 0])
        s['force'] = [0, 0.4*2*E*I/L**2, 0]                       #tip rotation F L^2/(2 E I) = 0.4 (linear)
        s['torque'] = [0.15*(E/(2*(1 + nu)))*0.1406*h**4/L, 0, 0] #twist T L/(G J) = 0.15
        s['period'] = 2*np.pi/(1.875**2*np.sqrt(E*I/(rho*h**2*L**4)))
    else: #L shape: leg 1 along x, leg 2 along y from the end of leg 1
        (L1, L2) = (1.2, 1.2)
        s['boxes'] = [[0., L1, -h/2, h/2, -h/2, h/2], [L1 - h, L1, h/2, h/2 + L2, -h/2, h/2]]
        (clampNormal, tipNormal) = ([1, 0, 0], [0, 1, 0])
        GJ = E/(2*(1 + nu))*0.1406*h**4
        s['force'] = [0, 0, 0.3/(L2**2/(2*E*I) + L1*L2/GJ + L1**2/(2*E*I))] #out of plane, tip rotation 0.3 (linear): bends leg 2, twists and bends leg 1
        s['torque'] = [0, 0, 0]
        s['period'] = 2*np.pi/(1.875**2*np.sqrt(E*I/(rho*h**2*(L1 + L2)**4)))
    boxes = s['boxes']
    s['clampFace'] = EndFace(boxes[0], clampNormal, False)
    s['tipFace'] = EndFace(boxes[-1], tipNormal, True)
    s['faces'] = [[s['clampFace'] if i == 0 else Contact(boxes[i - 1], box),
                   s['tipFace'] if i == len(boxes) - 1 else Contact(box, boxes[i + 1])] for (i, box) in enumerate(boxes)]
    #the couple: two forces of constant direction at +-coupleArm/2 from the tip marker, normal to the torque
    T = np.array(s['torque'])
    s['couple'] = None
    if cMath.norm(T) > 0:
        t = T/cMath.norm(T)
        n1 = np.cross(t, [0, 1, 0] if abs(t[1]) < 0.9 else [1, 0, 0])
        n1 /= cMath.norm(n1)
        s['couple'] = (list(0.5*coupleArm*n1), list(-0.5*coupleArm*n1), list(cMath.norm(T)/coupleArm*np.cross(t, n1)))
    return s

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def Settings(setup, tEnd, storeSolution=False):
    stepSize = setup['period']/stepsPerPeriod
    settings = exu.SimulationSettings()
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = max(1, int(round(tEnd/stepSize)))
    settings.timeIntegration.generalizedAlpha.spectralRadius = spectralRadius
    settings.timeIntegration.generalizedAlpha.computeInitialAccelerations = False #the load starts from zero
    settings.timeIntegration.newton.relativeTolerance = 1e-8
    settings.timeIntegration.verboseMode = 0
    settings.solution.file.write = False
    settings.solution.storeInternal = storeSolution #for the SolutionViewer
    settings.solution.file.writePeriod = setup['period']/20
    settings.solution.sensors.writePeriod = stepSize
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def Build(mbs, setup, markers, tipMarkers):
    """clamp, joints between the boxes, the load on the tip and its sensors; markers[i] are the two face markers of
    box i, tipMarkers the tip marker and the two markers of the couple"""
    rampTime = 0.1*setup['period']
    def LoadRamp(mbs, t, load):
        factor = 1. if t >= rampTime else 0.5*(1 - cMath.cos(np.pi*t/rampTime))
        return list(factor*np.array(load))
    face = setup['clampFace']
    clampCenter = [0.5*(face[0] + face[1]), 0.5*(face[2] + face[3]), 0.5*(face[4] + face[5])]
    oGround = mbs.AddObject(ObjectGround())
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=clampCenter))
    mbs.AddObject(GenericJoint(markerNumbers=[mGround, markers[0][0]], constrainedAxes=[1]*6,
                               visualization=VGenericJoint(axesRadius=0.02*h, axesLength=0.2*h)))
    for i in range(len(markers) - 1):
        mbs.AddObject(GenericJoint(markerNumbers=[markers[i][1], markers[i + 1][0]], constrainedAxes=[1]*6,
                                   visualization=VGenericJoint(axesRadius=0.02*h, axesLength=0.2*h)))
    mbs.AddLoad(LoadForceVector(markerNumber=tipMarkers[0], loadVector=setup['force'], loadVectorUserFunction=LoadRamp))
    if setup['couple'] is not None:
        for (marker, sign) in [(tipMarkers[1], 1), (tipMarkers[2], -1)]:
            mbs.AddLoad(LoadForceVector(markerNumber=marker, loadVector=list(sign*np.array(setup['couple'][2])),
                                        loadVectorUserFunction=LoadRamp))
    return [mbs.AddSensor(SensorMarker(markerNumber=tipMarkers[0], outputVariableType=variable, storeInternal=True))
            for variable in [exu.OutputVariableType.Position, exu.OutputVariableType.RotationMatrix]]

def Solve(mbs, settings):
    mbs.Assemble()
    failed = None
    try:
        mbs.SolveDynamic(settings, storeSolver=True)
    except exu.SolverError:
        failed = mbs.systemData.GetTime()
    newtonPerStep = mbs.sys['dynamicSolver'].it.newtonStepsCount/max(1, settings.timeIntegration.numberOfSteps)
    return failed, newtonPerStep

def Reference(setup):
    """the boxes as meshes of nonlinear tetrahedra with the same joints: RBE3 faces on BestFit markers, RBE2 faces on
    a light rigid body that holds each node of the face by a spherical joint"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    markers = []
    tipMarkers = []
    for (box, faces) in zip(setup['boxes'], setup['faces']):
        fem = BoxMesh(box)
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
        positions = fem.nodes['Position']
        boxMarkers = []
        for face in faces:
            (faceNodes, weights) = FaceNodes(fem, face)
            offsets = [[0, 0, 0]] + ([setup['couple'][0], setup['couple'][1]] if face is setup['tipFace'] and setup['couple'] else [])
            if setup['rbe'] == 'RBE2':
                center = np.array(weights) @ positions[faceNodes]
                oRigid = mbs.CreateRigidBody(inertia=InertiaCuboid(rho, [0.25*h]*3), referencePosition=list(center),
                                             graphicsDataList=[])
                for k in faceNodes:
                    mbs.AddObject(SphericalJoint(markerNumbers=[mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[k])),
                                                                mbs.AddMarker(MarkerBodyPosition(bodyNumber=oRigid, localPosition=list(positions[k] - center)))],
                                                 visualization=VSphericalJoint(show=False)))
                faceMarkers = [mbs.AddMarker(MarkerBodyRigid(bodyNumber=oRigid, localPosition=o)) for o in offsets]
            else:
                faceMarkers = [mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=faceNodes, weightingFactors=weights,
                                                                     localHT=HTtranslate(o), rotationMode=RM.BestFit)) for o in offsets]
            boxMarkers.append(faceMarkers[0])
            if face is setup['tipFace']:
                tipMarkers = faceMarkers
        markers.append(boxMarkers)
    sensors = Build(mbs, setup, markers, tipMarkers + [None]*(3 - len(tipMarkers)))
    timer = time.time()
    (failed, newtonPerStep) = Solve(mbs, Settings(setup, periodsReference*setup['period'], storeSolution=False))
    return mbs, [mbs.GetSensorStoredData(s) for s in sensors], failed, time.time() - timer

def MassStiffness(fem):
    """the linear mass and stiffness matrices of the mesh, from an ObjectSolidFEM in its reference configuration"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
    CreateSolidFEM(mbs, fem, material)
    mbs.Assemble()
    [M, K, D] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
    fem.massMatrix = M
    fem.stiffnessMatrix = K

def ReducedBodies(setup):
    """the meshes, interfaces and modes of the boxes, computed once per setup"""
    bodies = []
    for (box, faces) in zip(setup['boxes'], setup['faces']):
        fem = BoxMesh(box)
        MassStiffness(fem)
        faceNodes = [FaceNodes(fem, face) for face in faces]
        fem.ComputeHurtyCraigBamptonModes(boundaryNodesList=[f[0] for f in faceNodes], nEigenModes=nEigenModes, useSparseSolver=True,
                                          computationMode=HCBstaticModeSelection.RBE2 if setup['rbe'] == 'RBE2' else HCBstaticModeSelection.RBE3,
                                          boundaryNodesWeights=[f[1] for f in faceNodes])
        bodies.append([ObjectFFRFreducedOrderInterface(fem), faceNodes])
    return bodies

def Reduced(setup, bodies, mode, tEnd, precomputeMarkerModes=True, storeSolution=False):
    """the boxes as ObjectFFRFreducedOrder, connected by GenericJoint on MarkerSuperElementRigid with rotationMode = mode"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    markers = []
    tipMarkers = []
    for (i, (cms, faceNodes)) in enumerate(bodies):
        oBody = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0])['oFFRFreducedOrder']
        mbs.SetObjectParameter(oBody, 'precomputeMarkerModes', precomputeMarkerModes)
        boxMarkers = []
        for (k, (nodes, weights)) in enumerate(faceNodes):
            isTip = (i == len(bodies) - 1 and k == 1)
            offsets = [[0, 0, 0]] + ([setup['couple'][0], setup['couple'][1]] if isTip and setup['couple'] else [])
            faceMarkers = [mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=nodes, weightingFactors=weights,
                                                                 localHT=HTtranslate(o), rotationMode=mode)) for o in offsets]
            boxMarkers.append(faceMarkers[0])
            if isTip:
                tipMarkers = faceMarkers
        markers.append(boxMarkers)
    sensors = Build(mbs, setup, markers, tipMarkers + [None]*(3 - len(tipMarkers)))
    timer = time.time()
    (failed, newtonPerStep) = Solve(mbs, Settings(setup, tEnd, storeSolution))
    return mbs, [mbs.GetSensorStoredData(s) for s in sensors], failed, newtonPerStep, time.time() - timer

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
testResult = 0.
plots = {}
for name in setups:
    setup = Setup(name)
    period = setup['period']
    (mbsReference, reference, failedReference, timeReference) = Reference(setup)
    exu.Print('\n' + name + ': period', round(period, 4), 's; reference', round(timeReference, 1), 's',
              '' if failedReference is None else ', FAILED at ' + str(round(failedReference/period, 2)) + ' periods')
    testResult += np.sum(reference[0][-1, 1:])
    amplitudeReference = max(1e-12, np.max(np.linalg.norm(reference[0][:, 1:] - reference[0][0, 1:], axis=1)))
    bodies = ReducedBodies(setup)
    results = {}
    errors = {}
    for mode in modes:
        (mbsReduced, data, failed, newtonPerStep, cpu) = Reduced(setup, bodies, mode, periodsReduced*period)
        results[mode] = data
        n = min(len(reference[0]), len(data[0]))
        errors[mode] = np.max(np.linalg.norm(data[0][:n, 1:] - reference[0][:n, 1:], axis=1))/amplitudeReference
        amplitude = np.linalg.norm(data[0][:, 1:] - data[0][0, 1:], axis=1)
        m = max(1, min(len(amplitude)//2, stepsPerPeriod)) #one period
        exu.Print('  ' + str(mode).split('.')[-1].ljust(11), ': error against the reference %.4f of its amplitude;' % errors[mode],
                  ('amplitude in the last over the first period %.3f;' % (amplitude[-m:].max()/max(1e-12, amplitude[:m].max()))
                   if periodsReduced >= 2 else ''),
                  'Newton iterations per step %.2f; %.1f s' % (newtonPerStep, cpu),
                  '' if failed is None else '; the solver FAILED at ' + str(round(failed/period, 1)) + ' periods')
        testResult += np.sum(data[0][-1, 1:])
        if failed is not None:
            errors[mode] = np.inf
    best = min(errors, key=errors.get)
    exu.Print('  the closest to the reference:', str(best).split('.')[-1])
    plots[name] = (reference, results)

    if name == setups[0] and RM.BestFit in modes: #the best fit from the modal matrices against the mesh nodes (#3612)
        (mbsNodes, dataNodes, failed, newtonPerStep, cpu) = Reduced(setup, bodies, RM.BestFit, min(1, periodsReduced)*period,
                                                                    precomputeMarkerModes=False)
        n = min(len(dataNodes[0]), len(results[RM.BestFit][0]))
        differenceNodes = np.max(np.abs(dataNodes[0][:n, 1:] - results[RM.BestFit][0][:n, 1:]))
        exu.Print('  the best fit from the modal matrices against the mesh nodes: largest difference', differenceNodes)
        testResult += float(differenceNodes < 1e-10)

if not testIsActive:
    import matplotlib.pyplot as plt
    for (name, (reference, results)) in plots.items():
        (figure, axes) = plt.subplots(2, 1, figsize=(10, 8))
        n = len(reference[0])
        axes[0].plot(reference[0][:, 0], np.linalg.norm(reference[0][:, 1:] - reference[0][0, 1:], axis=1), 'k', linewidth=2.5,
                     label='tetrahedra (reference)')
        for (mode, data) in results.items():
            axes[0].plot(data[0][:n, 0], np.linalg.norm(data[0][:n, 1:] - data[0][0, 1:], axis=1), label=str(mode).split('.')[-1])
            axes[1].plot(data[0][:, 0], np.linalg.norm(data[0][:, 1:] - data[0][0, 1:], axis=1), label=str(mode).split('.')[-1])
        axes[0].set_title(name + ': the tip displacement against the reference')
        axes[1].set_title(name + ': the reduced models over ' + str(periodsReduced) + ' oscillations')
        for ax in axes:
            ax.set_xlabel('time (s)')
            ax.set_ylabel('tip displacement (m)')
            ax.legend()
            ax.grid(True)
    plt.show()

    #the default in the renderer: the first setup, a few oscillations
    setup = Setup(setups[0])
    (mbsShow, data, failed, newtonPerStep, cpu) = Reduced(setup, ReducedBodies(setup), RM.Alternative, 4*setup['period'],
                                                          storeSolution=True)
    mbsShow.SolutionViewer()

exu.Print('solution of markerSuperElementRigidBeamTest=', testResult)
exu.sys['testResult'] = testResult
