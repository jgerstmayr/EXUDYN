#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The three-bladed rotor with a damaged bearing of Holzinger, Zwoelfer, Trainotti and Gerstmayr, "The floating
#           frame of reference formulation for rotordynamics applications: limitations and practical solutions",
#           Multibody System Dynamics 68 (2026), Section 4.3: a steel shaft with an aluminum hub and three thin blades
#           of fiber glass, on two bearings, the one next to the hub damaged (soft in y), gravity in -x and an unbalance
#           mass at the hub, turning with a constant speed. The mesh is that of the paper, an Ansys text export of Hex8
#           elements from the repository CommonData_git beside this one (FEM/rotors), read by
#           ReadNodalCoordinatesFromAnsys and ReadElementsFromAnsys and converted to Hex20, as Exudyn's Hex8 of the
#           blades, one element thick, are far too stiff in bending; without CommonData_git a mesh of the same geometry
#           (CreateRotorMesh, the blades by QuadMeshBetweenLines and CreateExtrudedMesh, Hex20). Positions, bearings,
#           unbalance, sensors and speeds are those of the paper's scripts, in the coordinates of the mesh: the shaft
#           from z = -0.08 to 0.0135 (0.0935 m), the bearings at z = -0.08 and, the damaged one, at z = -0.02, the
#           blades in the plane z = 0. Three models of the same mesh:
#           (1) the full mesh, ObjectSolidFEM with nonlinear kinematics in the frame turning with the speed, its
#               centrifugal and Coriolis forces by an ObjectGenericODE2 of the mass matrix, the bearings and gravity
#               fixed in space seen from that frame;
#           (2) the conventional reduced body, ObjectFFRFreducedOrder of 20 Hurty-Craig-Bampton modes (6 static and
#               14 eigenmodes, with the argument 'eigenModes20' 20 eigenmodes) with rigid bearing rings (RBE2), its
#               speed held by a constraint on the velocity;
#           (3) the proposed approach of the paper: the same body with the stiffening of the centrifugal prestress,
#               the secant of the tangent stiffness at 40 Hz, the speed of the paper's tangent stiffness
#               (ComputeParametricStiffeningMatrices with one speed, degree 1).
#           Shown are the eigenfrequencies (Table 3 of the paper), the displacement of the end of the shaft in y and of
#           a blade tip in z at two speeds (Figs. 11 and 12) and the largest steady deflection of the end of the shaft
#           over the speed (Fig. 13) of the reduced bodies; with the argument 'full' the time spans, the steps and the
#           speeds of the paper and the full mesh over the first 0.1 s of the transients (hours); the default is a
#           short version, which starts the renderer and prints the progress of the simulations.
#           The references are the results of the paper's scripts and Ansys data, computed with a newer Exudyn on the
#           original files (the paper's own results are not available). The mesh weighs 0.622 kg as the Ansys matrices
#           (the paper's 0.788 kg is not that of the mesh); Young's modulus of the blades is scaled so that the first
#           free-free mode is that of the Ansys matrices, 18.05 Hz (by 1.12; the value of the paper gives 17.05 Hz in
#           this mesh). Free-free 18.0, 26.6, 110.1, 112.3, 192.4 Hz (Ansys 18.05, 26.6, 110.0, 112.7, 194.5 Hz), on the
#           bearings 14.1, 17.4, 24.3, 108.8 Hz (paper 14.1, 17.4, 24.2, 108.7 Hz); the critical speeds of the proposed
#           approach 10 and 24 Hz (Ansys 9.6 and 24.0 Hz), of the conventional reduced body 8 and 20 Hz, which diverges
#           from 26 Hz; with the steps of the paper, the proposed approach at 5 Hz: the end of the shaft 3.43e-5 m, the
#           blade tip 1.25e-4 m (Ansys 3.31e-5 and 1.26e-4 m, the scripts 3.49e-5 and 1.25e-4 m), at 20 Hz 1.25e-3 and
#           2.36e-3 m (Ansys 1.18e-3 and 2.37e-3 m, the scripts 1.16e-3 and 2.35e-3 m); the conventional reduced body
#           at 20 Hz 1.77e-3 and 1.08e-3 m. 20 and 26 modes (argument 'eigenModes20') give the same results within 0.2
#           percent, in the scripts and here. The short version runs about a minute.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, QuadMeshBetweenLines, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
import scipy.sparse as sparse
import matplotlib.pyplot as plt
import copy
import os
import sys
import time

fullCurves = 'full' in sys.argv #the time spans, steps and speeds of the paper, and the full mesh at the start of the transients
nEigenModes = 20 if 'eigenModes20' in sys.argv else 14

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the rotor along z in the coordinates of the mesh: the shaft from z0 to z0 + LS, the bearings at z0 and z0 + LK, the hub
#from zH to zH + tH, the blades in its middle plane zB
(rS, LS, LK, z0) = (0.015, 0.0935, 0.06, -0.08)
(rH, zH, tH) = (0.025, -0.0075, 0.015)
(LB, wB, tB) = (0.25, 0.04, 0.001)
zB = zH + tH/2
(k1, d1, k2, d2) = (5e7, 10., 1e4, 18.)
bearings = [(z0, [k1, k1, k1], [d1, d1, d1]), (z0 + LK, [k1, k2, 0.], [d1, d2, 0.])] #position, stiffness and damping in x, y, z
gravity = [-9.80665, 0, 0]
(mUnbalance, pUnbalance) = (5e-3, [rH, 0, zH + tH]) #on +x, the rim of the hub at its face towards the free end of the shaft
(pHub, pTip) = ([0, 0, z0 + LS], [LB, 0, zB + tB/2]) #the sensors: the center of the free end of the shaft, the blade tip on +x
ansysFirstFreeFreeHz = 18.05 #the first free-free mode of the Ansys matrices of the paper
referenceSpeedHz = 40
paperFreeFree = [18.0, 26.5, 26.5, 110.0, 112.6, 112.6, 194.5, 195.1, 195.1] #Table 3, FEM, without the zeros
paperBearings = [14.1, 17.4, 17.4, 24.2, 108.7, 108.7, 109.6, 194.5, 194.6, 306.1, 306.1, 306.6, 602.8]
transientSpeedsHz = [5, 20]
transientTimes = [1., 0.5]
(steadyTime, steadyWindow, stepSize) = (0.5, 0.1, 2e-5)
reducedSpeedsHz = [1, 3, 5, 7, 8, 9, 9.5, 10, 10.5, 11, 12, 14, 16, 18, 19, 20, 21, 22, 23, 24, 25, 26, 28, 30, 35, 40]
fullMeshTime = 0.1 #the full mesh in time, the first part of the transients (20 minutes or more per speed)
if not fullCurves:
    (steadyTime, steadyWindow, stepSize) = (0.3, 0.1, 1e-4)
    reducedSpeedsHz = [2, 5, 8, 9, 10, 11, 14, 18, 20, 22, 24, 26, 30, 40]
    transientTimes = [0.5, 0.3]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mesh of the paper, with the bearing seats, the nodes on the circles of the shaft, found before the conversion
meshFile = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'CommonData_git', 'data', 'Exudyn',
                        'FEM', 'rotors', 'threeBladedRotor')
fem = FEMmodel()
if os.path.isfile(meshFile + 'Nodes.txt'):
    fem.ReadNodalCoordinatesFromAnsys(meshFile + 'Nodes.txt')
    fem.ReadElementsFromAnsys(meshFile + 'Elements.txt')
    rings = [fem.GetNodesOnCircle([0, 0, z], [0, 0, 1], rS, tolerance=5e-4) for (z, _, _) in bearings]
    fem.ConvertToQuadraticElements()
else: #without the repository CommonData_git: the shaft and the hub of revolution, its middle layer as thick as the
    #blades; each blade between the arc of the hub from -60 to 60 degrees about its axis and its tip
    exu.Print('the mesh of the paper is not found; a mesh of its geometry by CreateRotorMesh instead')
    fem.CreateRotorMesh([[z0, z0 + LK, rS], [z0 + LK, zH, rS], [zH, zB - tB/2, rH],
                         {'axialRange': [zB - tB/2, zB + tB/2], 'radius': rH, 'axialDivisions': 1},
                         [zB + tB/2, zH + tH, rH], [zH + tH, z0 + LS, rS]],
                        circumferentialDivisions=12, elementSize=0.012, elementType='Hex20')
    angles = np.linspace(-np.pi/3, np.pi/3, 9) #the corners and the mid nodes of the hub
    for k in range(3):
        blade = FEMmodel()
        profile = QuadMeshBetweenLines([[rH*np.cos(a), rH*np.sin(a)] for a in angles],
                                       [[LB, y] for y in np.linspace(-wB/2, wB/2, len(angles))], divisions=12, quadratic=True)
        blade.CreateExtrudedMesh(profile, layers=1, height=tB, elementType='Hex20', setPrefix='blade' + str(k) + '.',
                                 transformation=exu.HT(rotation=RotationMatrixZ(2*np.pi/3*k), translation=[0, 0, zB - tB/2]))
        fem.Merge(blade, tolerance=1e-8)
    rings = [fem.GetNodesOnCircle([0, 0, z], [0, 0, 1], rS) for (z, _, _) in bearings]

#the materials by the centers of the elements; Young's modulus of the blades fitted to the Ansys matrices
positions = fem.GetNodePositionsAsArray()
centers = np.mean(positions[fem.GetSolidElements()], axis=1)
radii = np.linalg.norm(centers[:, 0:2], axis=1)
inBlades = radii > rH*(1 + 1e-8)
inHub = ~inBlades & (radii > rS) & (centers[:, 2] > zH) & (centers[:, 2] < zH + tH)
materials = [('blades', inBlades, (2600., 6.8947573e10)), ('hub', inHub, (2700., 7.2e10)), ('shaft', ~inBlades & ~inHub, (7850., 2.1e11))]
for (name, selected, _) in materials:
    fem.AddElementSet(name, np.nonzero(selected)[0])
def SetMaterials(scaleBlades):
    for (name, _, (density, E)) in materials:
        fem.SetMaterial(MaterialSolidBasic(density=density, youngsModulus=E*(scaleBlades if name == 'blades' else 1.),
                                           poissonsRatio=0.3), name)
    fem.ComputeMassAndStiffnessMatrices()
SetMaterials(1.)
fem.ComputeEigenmodes(1, excludeRigidBodyModes=6)
scaleBlades = (ansysFirstFreeFreeHz/fem.GetEigenFrequenciesHz()[0])**2
SetMaterials(scaleBlades)

def NodeAt(point):
    """the mesh node next to point"""
    return int(np.argmin(np.linalg.norm(positions - point, axis=1)))
(nUnbalance, nHub, nTip) = (NodeAt(pUnbalance), NodeAt(pHub), NodeAt(pTip))
exu.Print('bladed rotor:', fem.NumberOfNodes(), 'nodes,', len(fem.GetSolidElements()), 'elements, mass',
          round(np.sum(fem.GetMassMatrix())/3 + mUnbalance, 4), "kg; Young's modulus of the blades scaled by", round(scaleBlades, 4))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the eigenfrequencies with the unbalance mass, free-free and on the bearings (on the averages of the seat nodes)
femIdle = copy.deepcopy(fem)
femIdle.AddNodeMass(nUnbalance, mUnbalance)
femIdle.ComputeEigenmodes(len(paperFreeFree), excludeRigidBodyModes=6)
freeFree = femIdle.GetEigenFrequenciesHz()

def RingAverage(ring):
    """the 3 x 3n matrix of the average displacement of the nodes of ring"""
    W = sparse.lil_matrix((3, 3*fem.NumberOfNodes()))
    for node in ring:
        for i in range(3):
            W[i, 3*node + i] = 1/len(ring)
    return W.tocsr()
averages = [RingAverage(ring) for ring in rings]
K = femIdle.GetStiffnessMatrix(sparse=True)
for (W, (_, stiffness, _)) in zip(averages, bearings):
    K = K + W.T @ sparse.diags(stiffness) @ W
femIdle.stiffnessMatrix = K
femIdle.ComputeEigenmodes(len(paperBearings), excludeRigidBodyModes=1)
withBearings = femIdle.GetEigenFrequenciesHz()
exu.Print('eigenfrequencies in Hz, free-free, of the mesh and (paper):')
exu.Print('  ' + ', '.join([str(round(f, 1)) + ' (' + str(p) + ')' for (f, p) in zip(freeFree, paperFreeFree)]))
exu.Print('on the bearings:')
exu.Print('  ' + ', '.join([str(round(f, 1)) + ' (' + str(p) + ')' for (f, p) in zip(withBearings, paperBearings)]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the reduced bodies: Hurty-Craig-Bampton modes, the bearing seats as rigid interfaces (RBE2), the frame at the first;
#the proposed approach with the secant stiffness of the reference speed
femConventional = copy.deepcopy(fem)
femConventional.AddNodeMass(nUnbalance, mUnbalance)
femConventional.ComputeHurtyCraigBamptonModes([fem.GetInterface(ring, weights=np.ones(len(ring))) for ring in rings], nEigenModes,
                                              computationMode=HCBstaticModeSelection.RBE2) #6 static modes of the second seat
femProposed = copy.deepcopy(femConventional)
femProposed.ComputeParametricStiffeningMatrices([2*np.pi*referenceSpeedHz], degree=1) #the first seat clamped

#one system for all models, shown in the render window while the simulations run
SC = exu.SystemContainer()
mbs = SC.AddSystem()
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.loads.show = False

def Settings(endTime, stepSize):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = max(1, int(round(endTime/stepSize)))
    simulationSettings.timeIntegration.verboseMode = 1
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = stepSize
    return simulationSettings

def ReducedRotor(model, Omega):
    """the reduced body ('conventional' or 'proposed') turning about z with the constant speed Omega on its bearings;
    returns the sensors of the position of the end of the shaft and of the blade tip"""
    mbs.Reset()
    body = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=femProposed if model == 'proposed' else femConventional,
                                            initialAngularVelocity=[0, 0, Omega], gravity=gravity, showMarkers=False,
                                            rigidBodyNodeType=exu.NodeType.RotationRxyz,
                                            parametricStiffening=(model == 'proposed'))['FFRFReducedOrderObjectDict']
    oBody = body['oFFRFreducedOrder']
    ground = mbs.AddObject(ObjectGround())
    for (ring, (z, stiffness, damping)) in zip(rings, bearings):
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=[0, 0, z])),
                                                           mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=ring,
                                                                                                    weightingFactors=[1/len(ring)]*len(ring)))],
                                            stiffness=stiffness, damping=damping))
    #the speed held by the rate of the angle about z
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0)),
                                                      mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=5))],
                                       velocityLevel=True, offset=Omega))
    sensors = [mbs.AddSensor(SensorMarker(markerNumber=mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[node],
                                                                                                weightingFactors=[1.])),
                                          storeInternal=True, outputVariableType=exu.OutputVariableType.Position)) for node in [nHub, nTip]]
    mbs.Assemble()
    return sensors

def Rotation(angle):
    (c, s) = (np.cos(angle), np.sin(angle))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def FullRotor(Omega):
    """the full mesh, ObjectSolidFEM with nonlinear kinematics, in the frame turning with the constant speed Omega
    about z; returns the sensors as in ReducedRotor in the turning frame"""
    mbs.Reset()
    [_, nodes] = CreateSolidFEM(mbs, fem)
    n = fem.NumberOfNodes()
    #the inertia forces of the turning frame, -M (Omega^2 Z Z (x0 + u) + 2 Omega Z u') with Z = e_z x, and gravity fixed in
    #space, for the mesh and the unbalance mass, whose mass is in this object
    unbalance = sparse.csr_matrix((np.full(3, mUnbalance), (3*nUnbalance + np.arange(3), 3*nUnbalance + np.arange(3))), shape=(3*n, 3*n))
    M = sparse.csr_matrix(fem.GetMassMatrix(sparse=True)) + unbalance
    Z = sparse.kron(sparse.eye(n), sparse.csr_matrix([[0, -1, 0], [1, 0, 0], [0, 0, 0]]), format='csr')
    x0 = positions.flatten()
    centrifugal = -Omega**2*(Z @ (Z @ (M @ x0)))
    gravityForces = [M @ np.tile(e, n) for e in np.eye(3)] #the forces of a unit acceleration along x, y, z
    def Container(A):
        container = exu.MatrixContainer()
        container.SetWithSparseMatrix(sparse.csr_matrix(A), 3*n, 3*n, useDenseMatrix=False)
        return container
    oInertia = mbs.AddObject(ObjectGenericODE2(nodeNumbers=nodes, massMatrix=Container(unbalance),
                                               stiffnessMatrix=Container(Omega**2*(Z @ Z @ M)), dampingMatrix=Container(2*Omega*(Z @ M)),
                                               forceVector=centrifugal, visualization={'show': False}))
    #the bearings, fixed in space, on the averages of the seat nodes: K and D of the fixed frame turned into the frame,
    #with the circulatory part of the damper, D (u' + Omega e_z x u)
    seatNodes = sorted(set(rings[0]) | set(rings[1]))
    W = [sparse.csr_matrix(RingAverage(ring)[:, np.concatenate([[3*k, 3*k + 1, 3*k + 2] for k in seatNodes])]) for ring in rings]
    Z3 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 0]])
    def BearingMatrices(angle):
        (K, D) = (0, 0)
        R = Rotation(angle)
        for (Wi, (_, stiffness, damping)) in zip(W, bearings):
            Df = R.T @ np.diag(damping) @ R
            K = K + Wi.T @ (R.T @ np.diag(stiffness) @ R + Omega*Df @ Z3) @ Wi
            D = D + Wi.T @ Df @ Wi
        return (np.array(K.todense() if sparse.issparse(K) else K), np.array(D.todense() if sparse.issparse(D) else D))
    (K, D) = BearingMatrices(0.)
    oBearings = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nodes[k] for k in seatNodes], massMatrix=0*K, stiffnessMatrix=K, dampingMatrix=D))
    #the angle about the axis held by two opposite nodes of the seat at the end of the shaft, their tangential
    #displacements equal, which leaves the lateral motion free (a single node held in the turning frame would tie its
    #lateral motion to the angle, an anisotropic rotor, unstable in time)
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[NodeAt([rS, 0, z0])], coordinate=1)),
                                                      mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[NodeAt([-rS, 0, z0])], coordinate=1))]))
    def PreStep(mbs, t): #the bearings and gravity at the end of the step, where the implicit integrator fulfills the equations
        angle = Omega*(t + mbs.variables['stepSize'])
        (K, D) = BearingMatrices(angle)
        mbs.SetObjectParameter(oBearings, 'stiffnessMatrix', K)
        mbs.SetObjectParameter(oBearings, 'dampingMatrix', D)
        g = Rotation(angle).T @ gravity
        mbs.SetObjectParameter(oInertia, 'forceVector', centrifugal + g[0]*gravityForces[0] + g[1]*gravityForces[1])
        return True
    mbs.SetPreStepUserFunction(PreStep)
    mbs.variables['stepSize'] = 0.
    sensors = [mbs.AddSensor(SensorNode(nodeNumber=nodes[node], storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
               for node in [nHub, nTip]]
    mbs.Assemble()
    return sensors

def SimulateFull(Omega, endTime, stepSize):
    sensors = FullRotor(Omega)
    mbs.variables['stepSize'] = stepSize
    simulationSettings = Settings(endTime, stepSize)
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    simulationSettings.parallel.numberOfThreads = 8
    mbs.SolveDynamic(simulationSettings)
    #the positions in the fixed frame
    results = []
    for sensor in sensors:
        data = mbs.GetSensorStoredData(sensor)
        results.append(np.column_stack([data[:, 0], np.einsum('kij,kj->ki', np.array([Rotation(Omega*t) for t in data[:, 0]]), data[:, 1:4])]))
    return results

def SimulateReduced(model, Omega, endTime, stepSize):
    sensors = ReducedRotor(model, Omega)
    mbs.SolveDynamic(Settings(endTime, stepSize))
    return [mbs.GetSensorStoredData(sensor) for sensor in sensors]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the end of the shaft in y and the blade tip in z over time at two speeds; the full mesh with 'full'
ReducedRotor('proposed', 2*np.pi*transientSpeedsHz[0])
SC.renderer.Start()
SC.renderer.ZoomAll()
transients = {}
for (f, endTime) in zip(transientSpeedsHz, transientTimes):
    for model in ['conventional', 'proposed']:
        transients[(model, f)] = SimulateReduced(model, 2*np.pi*f, endTime, stepSize)
        (hub, tip) = transients[(model, f)]
        exu.Print('at', f, 'Hz,', model, ': the largest displacement of the end of the shaft in y', '%.3e' % np.max(np.abs(hub[:, 2])),
                  'm, of the blade tip in z', '%.3e' % np.max(np.abs(tip[:, 3] - pTip[2])), 'm')
    if fullCurves:
        timer = time.time()
        transients[('full', f)] = SimulateFull(2*np.pi*f, fullMeshTime, 1e-4)
        exu.Print('the full mesh in time at', f, 'Hz:', round(time.time() - timer, 1), 's')

#the largest deflection of the end of the shaft in y in the last part of the time span, over the speed
def SteadyDeflection(results):
    data = results[0]
    return np.max(np.abs(data[data[:, 0] >= data[-1, 0] - steadyWindow, 2]))
steady = {'conventional': [], 'proposed': []}
for model in ['conventional', 'proposed']:
    timer = time.time()
    for f in reducedSpeedsHz:
        try:
            steady[model].append(SteadyDeflection(SimulateReduced(model, 2*np.pi*f, steadyTime, stepSize)))
        except exu.SolverError: #where the conventional body misses the stiffening
            steady[model].append(np.nan)
    exu.Print('the steady state of the', model, 'reduced body at', len(reducedSpeedsHz), 'speeds:', round(time.time() - timer, 1), 's')
SC.renderer.Stop()

exu.Print('speed in Hz, the steady deflection of the conventional and of the proposed reduced body:')
for (i, f) in enumerate(reducedSpeedsHz):
    exu.Print('  ', f, '%.3e %.3e' % (steady['conventional'][i], steady['proposed'][i]))
def Peaks(speeds, values):
    """the speeds of the local maxima"""
    values = np.nan_to_num(np.array(values), nan=0.)
    return [speeds[i] for i in range(1, len(values) - 1) if values[i] > values[i-1] and values[i] > values[i+1]]
exu.Print('the critical speeds (the local maxima of the steady deflection): proposed approach', Peaks(reducedSpeedsHz, steady['proposed']),
          'Hz, conventional', Peaks(reducedSpeedsHz, steady['conventional']), 'Hz; Ansys: 9.6 and 24.0 Hz')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
styles = {'full': ('k-', 'full mesh'), 'conventional': ('r:', 'reduced, conventional'),
          'proposed': ('g--', 'reduced, proposed approach')}
(figure, axes) = plt.subplots(2, len(transientSpeedsHz), figsize=(12, 8))
for (column, f) in enumerate(transientSpeedsHz):
    for model in ['full', 'conventional', 'proposed']:
        if (model, f) in transients:
            (hub, tip) = transients[(model, f)]
            axes[0, column].plot(hub[:, 0], hub[:, 2], styles[model][0], label=styles[model][1])
            axes[1, column].plot(tip[:, 0], tip[:, 3] - pTip[2], styles[model][0], label=styles[model][1])
    for (row, text) in enumerate(['the end of the shaft, y', 'the blade tip, z']):
        axes[row, column].set_title(text + ' at ' + str(f) + ' Hz')
        axes[row, column].set_xlabel('time in s')
        axes[row, column].set_ylabel('displacement in m')
        axes[row, column].grid(True)
        axes[row, column].legend()
plt.tight_layout()

plt.figure(figsize=(7, 4.5))
for model in ['conventional', 'proposed']:
    plt.plot(reducedSpeedsHz, steady[model], styles[model][0] + 'o', label=styles[model][1])
plt.title('bladed rotor: the steady deflection of the end of the shaft in y')
plt.xlabel('speed in Hz')
plt.ylabel('deflection in m')
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()
