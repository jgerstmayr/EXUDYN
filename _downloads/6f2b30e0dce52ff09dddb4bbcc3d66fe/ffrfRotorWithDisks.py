#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The two rotors with disks of Holzinger, Zwoelfer, Trainotti and Gerstmayr, "The floating frame of reference
#           formulation for rotordynamics applications: limitations and practical solutions", Multibody System
#           Dynamics 68 (2026): the high-speed rotor with two disks on soft bearings (default) and the single-disk rotor
#           with a thick disk (argument 'thickDisk'), each with an unbalance mass at its disk and spinning freely with
#           an initial speed; the meshes are those of the paper, Ansys text exports of Hex8 elements read by
#           ReadNodalCoordinatesFromAnsys and ReadElementsFromAnsys: the two-disk rotor from TestModels/testData/ansys,
#           the rotor with the thick disk from the repository CommonData_git beside this one (FEM/rotors), else a mesh
#           of the same geometry by CreateRotorMesh. Positions, bearings, unbalance, sensors and speeds are those of the
#           paper's scripts, in the coordinates of the meshes. Three models of the same mesh:
#           (1) the full mesh, ObjectSolidFEM with nonlinear kinematics in the frame turning with the speed
#               (LoadDistributed FrameMotion), the bearings fixed in space seen from that frame, its angle about the
#               axis held by two opposite nodes of the shaft end;
#           (2) the conventional reduced body, ObjectFFRFreducedOrder of free-free modes (12 and 13 as in the scripts);
#           (3) the proposed approach of the paper: the same body with the stiffening of the centrifugal prestress,
#               the secant of the tangent stiffness at the speed of the paper's tangent stiffness, 1200 Hz and
#               10000 rpm (ComputeParametricStiffeningMatrices with one speed, degree 1).
#           Shown are the eigenfrequencies (Tables 1 and 2 of the paper), the displacement of the left bearing point at
#           two speeds (Figs. 3, 4 and 7, 8) and the largest deflection of the middle of the rotor in the steady state
#           over the speed (Figs. 5 and 9), for the full mesh the static solution in the turning frame, i.e. the steady
#           whirl, for the reduced bodies by time integration as in the paper. With the argument 'full' the curves
#           have the time spans, the steps and the speeds of the paper (much longer); the default is a short version.
#           The time histories of the full mesh in the turning frame, its first 0.1 s, only with 'full'.
#           The references are the results of the paper's scripts and Ansys data, computed with a newer Exudyn on the
#           original files (the paper's own results are not available).
#           - two disks: Exudyn's Hex8 of the mesh with the materials of the paper give the mass of the Ansys matrices,
#             0.1077 kg, and 866.6 Hz in bending, as the Ansys matrices (866.9 Hz); their torsion mode is 1807 Hz
#             against 1842 Hz of Ansys, which would need Young's modulus scaled by 1.038, but that would move the
#             bending modes 1.9 percent above Ansys: Young's modulus is that of the paper, not scaled. Free-free 866.6,
#             1807.1, 2317.8, 4171.8 Hz (Ansys 866.9, 1841.7, 2312.0, 4127.4 Hz), on the bearings 21.6, 21.7, 35.7,
#             867.7 Hz (paper 21.6, 21.7, 35.6, 868.0 Hz); the critical speed of the full mesh 935 Hz, of the proposed
#             approach 940 Hz, of the conventional reduced body 900 Hz (Ansys 937 Hz, the scripts 937 and 900 Hz), the
#             largest steady deflection of the full mesh 5.8e-5 m (Ansys and the scripts 6.1e-5 and 6.0e-5 m); the left
#             bearing point at 900 Hz with the steps of the paper: proposed approach 9.5e-5 m, at most 4.0e-6 m from
#             Ansys (9.9e-5 m; the scripts 9.8e-5 m, 7.3e-6 m from Ansys), conventional 1.18e-4 m (scripts 1.18e-4 m);
#             the full mesh (with 'full') in its first 0.02 s 9.8e-5 m at 900 Hz and 3.83e-5 m at 500 Hz, on
#             the curve of the proposed approach (3.82e-5 m);
#           - thick disk: the Hex8 of Exudyn are stiff in bending in this mesh (148.6 Hz against 136.6 Hz of Ansys),
#             the mesh is converted to Hex20: free-free 137.2, 618.4, 656.3, 1524.5 Hz (Ansys 136.6, 618.0, 659.3,
#             1508.1 Hz), on the bearings 28.6, 33.2, 102.5, 259.2 Hz (paper 28.5, 33.2, 102.3, 259.4 Hz); the
#             critical speeds at 38 Hz and at 415 Hz (full mesh, 1.8e-3 m) or 425 Hz (proposed approach, 3.3e-3 m;
#             paper 37 and 422 Hz, Ansys 1.9e-3 m at 420 Hz, the scripts 1.7e-3 m at 420 Hz), the conventional reduced
#             body diverges from 300 Hz; at 10000 rpm with the steps of the paper the proposed approach gives 3.96e-5 m at the left bearing
#             point and 3.51e-4 m in the middle (Ansys 4.04e-5 and 3.53e-4 m, the scripts 3.96e-5 and 3.53e-4 m); the
#             full mesh (with 'full') in its first 0.02 s follows the reduced bodies at 30 Hz and at 10000 rpm
#             up to 0.01 s, then reaches 4.04e-5 m at the left bearing point at 0.016 s, where the reduced bodies reach
#             about 3e-5 m.
#           The short version runs 2 minutes (two disks) and 6 minutes (thick disk); it starts the renderer and prints
#           the progress of the simulations.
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
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
import matplotlib.pyplot as plt
import copy
import os
import sys
import time

rotor = 'thickDisk' if 'thickDisk' in sys.argv else 'twoDisks'
fullCurves = 'full' in sys.argv #the time spans, steps and speeds of the paper

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the rotors along z in the coordinates of the meshes of the paper; the bearings at the centers of the end faces
steel = {'density': 7850., 'youngsModulus': 2.1e11, 'poissonsRatio': 0.3}
aluminum = {'density': 2700., 'youngsModulus': 7.2e10, 'poissonsRatio': 0.3}
exampleFolder = os.path.dirname(os.path.abspath(__file__))
if rotor == 'twoDisks': #Section 4.1 of the paper
    meshFile = os.path.join(exampleFolder, '..', 'TestModels', 'testData', 'ansys', 'asmeTwoDiskRotor')
    (zShaft, rShaft) = ([-0.1, 0.1], 0.004)
    disks = [([-0.064, -0.06], 0.016, steel), ([0.072, 0.076], 0.02, aluminum)] #axial range, radius, material
    shaftMaterial = steel
    unbalance = (1e-5, [0.02, 0, 0.072]) #the mass and its point, the rim of the aluminum disk on +x
    bearings = [(-0.1, [1000., 1000., 1000.], 2.), (0.1, [1000., 1000., 1000.], 2.)] #z, stiffness in x, y, z, damping
    (zLeft, zMiddle) = (-0.1, 0.) #the left bearing point, at the steel disk, and the middle, the sensors of the paper
    (elementType, meshParameters) = ('Hex8', {'circumferentialDivisions': 8, 'elementSize': 0.004})
    nModes = 12
    paperFreeFree = [866.9, 866.9, 1841.0, 2312.0, 2312.2, 4127.7, 4128.0, 6545.5, 6546.7] #Table 1, without the zeros
    paperBearings = [21.6, 21.6, 21.7, 35.6, 35.6, 868.0, 868.1, 1841.0, 2312.6, 2312.8, 4128.0, 4128.3, 6545.7, 6546.8]
    referenceSpeedHz = 1200 #the speed of the Ansys tangent stiffness of the paper, the largest speed of the diagram
    transientSpeedsHz = [500, 900] #Figs. 3 and 4
    (transientTime, steadyTime, steadyWindow, stepSize) = (0.2, 0.5, 0.1, 1e-5)
    fullSpeedsHz = [50, 200, 400, 500, 600, 700, 750, 800, 825, 850, 870, 880, 890, 895, 900, 905, 910, 915, 920, 925,
                    930, 935, 940, 945, 950, 960, 970, 980, 1000, 1025, 1050, 1100, 1150, 1200]
    if not fullCurves:
        fullSpeedsHz = [50, 200, 400, 600, 800, 850, 880, 900, 910, 920, 930, 935, 940, 950, 960, 1000, 1100, 1200]
    reducedSpeedsHz = fullSpeedsHz if fullCurves else [200, 600, 850, 900, 920, 930, 940, 1000, 1200]
    paperCriticalSpeeds = 'Ansys 937 Hz, the scripts with 12 modes: proposed approach 937 Hz, conventional 900 Hz'
else: #Section 4.2 of the paper
    meshFile = os.path.join(exampleFolder, '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'FEM', 'rotors', 'midSpanRotor')
    (zShaft, rShaft) = ([-0.56, 0.24], 0.02)
    disks = [([-0.04, 0.04], 0.175, aluminum)]
    shaftMaterial = aluminum
    unbalance = (1e-2, [0, 0.175, 0.04]) #on +y, at the face of the disk towards the floating bearing
    bearings = [(-0.56, [1e6, 1e6, 1e6], 2e4), (0.24, [1e6, 1e6, 0.], 2e4)] #the fixed and the floating bearing
    (zLeft, zMiddle) = (0.24, -0.16)
    (elementType, meshParameters) = ('Hex20', {'circumferentialDivisions': 12, 'elementSize': 0.04})
    nModes = 13
    paperFreeFree = [136.5, 136.6, 618.0, 618.0, 659.2, 659.2, 1508.1, 1672.1, 1672.1] #Table 2
    paperBearings = [28.5, 28.5, 33.2, 102.3, 102.4, 259.4, 259.4, 672.3, 672.3, 762.5, 762.5, 1508.1, 1690.3, 1690.3]
    referenceSpeedHz = 10000/60
    transientSpeedsHz = [30, 10000/60] #Figs. 7 and 8: 1800 and 10000 rpm
    (transientTime, steadyTime, steadyWindow, stepSize) = (0.5, 0.5, 0.1, 1e-5)
    fullSpeedsHz = [5, 10, 20, 25, 30, 33, 35, 37, 39, 41, 45, 50, 75, 100, 150, 200, 250, 300, 350, 380, 400,
                    410, 420, 430, 440, 460, 480, 500]
    if not fullCurves:
        fullSpeedsHz = [5, 10, 20, 30, 37, 41, 45, 50, 75, 100, 200, 300, 400, 420, 430, 440, 460, 500]
    reducedSpeedsHz = fullSpeedsHz if fullCurves else [10, 30, 37, 45, 100, 200, 300, 400, 420, 440, 500]
    paperCriticalSpeeds = 'Ansys above 416 Hz (4 speeds only), the paper 37 Hz and 422 Hz'
if not fullCurves: #the short version: shorter time spans and larger steps
    (transientTime, steadyTime, steadyWindow, stepSize) = (min(transientTime, 0.2), 0.5, 0.1, 2e-5)
fullMeshTime = 0.1 #the full mesh in time, the first part of the transients, only with 'full'

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mesh of the paper; Exudyn's Hex8 are too stiff in bending in the mesh of the thick disk, which is converted to Hex20
fem = FEMmodel()
if os.path.isfile(meshFile + 'Nodes.txt'):
    fem.ReadNodalCoordinatesFromAnsys(meshFile + 'Nodes.txt')
    fem.ReadElementsFromAnsys(meshFile + 'Elements.txt')
    if elementType == 'Hex20':
        fem.ConvertToQuadraticElements()
else: #without the repository CommonData_git: a mesh of the same geometry
    exu.Print('the mesh of the paper is not found; a mesh of its geometry by CreateRotorMesh instead')
    contour = []
    z = zShaft[0]
    for (zDisk, rDisk, material) in disks:
        contour += [[z, zDisk[0], rShaft], [zDisk[0], zDisk[1], rDisk]]
        z = zDisk[1]
    fem.CreateRotorMesh(contour + [[z, zShaft[1], rShaft]], elementType=elementType, **meshParameters)

#the materials by the centers of the elements: the disks outside the shaft
positions = fem.GetNodePositionsAsArray()
centers = np.mean(positions[fem.GetSolidElements()], axis=1)
inShaft = np.ones(len(centers), dtype=bool)
for (k, (zDisk, rDisk, material)) in enumerate(disks):
    inDisk = (centers[:, 2] > zDisk[0]) & (centers[:, 2] < zDisk[1]) & (np.linalg.norm(centers[:, 0:2], axis=1) > rShaft)
    fem.AddElementSet('disk' + str(k), np.nonzero(inDisk)[0])
    inShaft &= ~inDisk
fem.AddElementSet('shaft', np.nonzero(inShaft)[0])

for (name, material) in [('shaft', shaftMaterial)] + [('disk' + str(k), disk[2]) for (k, disk) in enumerate(disks)]:
    fem.SetMaterial(MaterialSolidBasic(density=material['density'], youngsModulus=material['youngsModulus'],
                                       poissonsRatio=material['poissonsRatio']), name)
fem.ComputeMassAndStiffnessMatrices()

def NodeAt(point):
    """the mesh node next to point"""
    return int(np.argmin(np.linalg.norm(positions - point, axis=1)))
nUnbalance = NodeAt(unbalance[1])
bearingNodes = [NodeAt([0, 0, zBearing]) for (zBearing, _, _) in bearings]
(nLeft, nMiddle) = (NodeAt([0, 0, zLeft]), NodeAt([0, 0, zMiddle]))
exu.Print(rotor + ':', fem.NumberOfNodes(), 'nodes, mass', round(np.sum(fem.GetMassMatrix())/3 + unbalance[0], 4), 'kg')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the eigenfrequencies of the idle rotor with the unbalance mass, free-free and on the bearings
femIdle = copy.deepcopy(fem)
femIdle.AddNodeMass(nUnbalance, unbalance[0])
femIdle.ComputeEigenmodes(len(paperFreeFree), excludeRigidBodyModes=6)
freeFree = femIdle.GetEigenFrequenciesHz()
for (node, (_, stiffness, _)) in zip(bearingNodes, bearings):
    femIdle.AddElasticSupportAtNode(node, stiffness)
femIdle.ComputeEigenmodes(len(paperBearings), excludeRigidBodyModes=1) #the rotation about the axis is free
withBearings = femIdle.GetEigenFrequenciesHz()
exu.Print('eigenfrequencies in Hz, free-free, of the mesh and (paper):')
exu.Print('  ' + ', '.join([str(round(f, 1)) + ' (' + str(p) + ')' for (f, p) in zip(freeFree, paperFreeFree)]))
exu.Print('on the bearings:')
exu.Print('  ' + ', '.join([str(round(f, 1)) + ' (' + str(p) + ')' for (f, p) in zip(withBearings, paperBearings)]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the reduced bodies: free-free modes; the proposed approach with the secant stiffness of the reference speed
femConventional = copy.deepcopy(fem)
femConventional.AddNodeMass(nUnbalance, unbalance[0])
femConventional.ComputeEigenmodes(nModes, excludeRigidBodyModes=6)
femProposed = copy.deepcopy(femConventional)
femProposed.ComputeParametricStiffeningMatrices([2*np.pi*referenceSpeedHz], degree=1) #the centrifugal state added to the modes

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
    """the reduced body ('conventional' or 'proposed') spinning about z with Omega, on its bearings; returns the
    sensors of the displacements of the left bearing point and of the middle of the rotor"""
    mbs.Reset()
    body = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=femProposed if model == 'proposed' else femConventional,
                                            initialAngularVelocity=[0, 0, Omega], showMarkers=False,
                                            parametricStiffening=(model == 'proposed'))['FFRFReducedOrderObjectDict']
    oBody = body['oFFRFreducedOrder']
    ground = mbs.AddObject(ObjectGround())
    for (node, (_, stiffness, damping)) in zip(bearingNodes, bearings):
        mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=positions[node]))
        mBearing = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[node], weightingFactors=[1.]))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mBearing], stiffness=stiffness,
                                            damping=[damping if k > 0 else 0. for k in stiffness]))
    sensors = [mbs.AddSensor(SensorSuperElement(bodyNumber=oBody, meshNodeNumber=node, storeInternal=True,
                                                outputVariableType=exu.OutputVariableType.Displacement)) for node in [nLeft, nMiddle]]
    mbs.Assemble()
    return sensors

def FullRotor(Omega):
    """the full mesh, ObjectSolidFEM with nonlinear kinematics, in the frame turning with Omega about z; returns the
    sensors as in ReducedRotor in the turning frame, the nodes and the function SetSpeed(Omega)"""
    mbs.Reset()
    [oSolid, nodes] = CreateSolidFEM(mbs, fem)
    mbs.AddObject(MassPoint(mass=unbalance[0], nodeNumber=nodes[nUnbalance]))
    frameMotion = lambda Omega: [0,0,0, 0,0,Omega, 0,0,0, 0,0,0] #the inertia forces of the turning frame
    loads = [mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oSolid)),
                                         distributedLoadType=exu.DistributedLoadType.FrameMotion, parameters=frameMotion(Omega))),
             mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[nUnbalance])),
                                         pointWeight=unbalance[0], distributedLoadType=exu.DistributedLoadType.FrameMotion,
                                         parameters=frameMotion(Omega)))]
    #the bearings, fixed in space and isotropic normal to the axis: in the turning frame the damper acts on the velocity
    #of the fixed frame, -d (u' + Omega e_z x u), a circulatory stiffness d Omega
    def BearingMatrices(Omega):
        (K, D) = (np.zeros((3*len(bearings), 3*len(bearings))), np.zeros((3*len(bearings), 3*len(bearings))))
        for (i, (_, k, d)) in enumerate(bearings):
            K[3*i:3*i+3, 3*i:3*i+3] = [[k[0], -d*Omega, 0], [d*Omega, k[1], 0], [0, 0, k[2]]]
            D[3*i:3*i+3, 3*i:3*i+3] = np.diag([d, d, d if k[2] > 0 else 0.])
        return (K, D)
    (K, D) = BearingMatrices(Omega)
    oBearings = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nodes[node] for node in bearingNodes], massMatrix=0*K,
                                                stiffnessMatrix=K, dampingMatrix=D))
    #the angle about the axis held by two opposite nodes of the rim of the shaft end, their tangential displacements
    #equal, which leaves the lateral motion free (a single node held in the turning frame would tie its lateral motion
    #to the angle, an anisotropic rotor, unstable in time); the torque on them vanishes in the steady state
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[NodeAt([rShaft, 0, zShaft[0]])], coordinate=1)),
                                                      mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[NodeAt([-rShaft, 0, zShaft[0]])], coordinate=1))]))
    sensors = [mbs.AddSensor(SensorNode(nodeNumber=nodes[node], storeInternal=True, outputVariableType=exu.OutputVariableType.Displacement))
               for node in [nLeft, nMiddle]]
    mbs.Assemble()
    def SetSpeed(Omega):
        for load in loads:
            mbs.SetLoadParameter(load, 'parameters', frameMotion(Omega))
        mbs.SetObjectParameter(oBearings, 'stiffnessMatrix', BearingMatrices(Omega)[0])
    return (sensors, nodes, SetSpeed)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the steady state over the speed: the full mesh by the static solution in the turning frame from speed to speed
timer = time.time()
(sensorsFull, nodesFull, SetSpeed) = FullRotor(0.)
SC.renderer.Start()
SC.renderer.ZoomAll()
simulationSettings = Settings(1, 1)
simulationSettings.staticSolver.verboseMode = 1
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
steadyFull = []
for f in fullSpeedsHz:
    SetSpeed(2*np.pi*f)
    mbs.SolveStatic(simulationSettings)
    mbs.systemData.SetODE2Coordinates(mbs.systemData.GetODE2Coordinates(), configuration=exu.ConfigurationType.Initial)
    steadyFull.append(np.linalg.norm(mbs.GetNodeOutput(nodesFull[nMiddle], exu.OutputVariableType.Displacement)[0:2]))
exu.Print('the steady state of the full mesh at', len(fullSpeedsHz), 'speeds:', round(time.time() - timer, 1), 's')

#the reduced bodies by time integration: the largest deflection in the last part of the time span
steadyReduced = {}
for model in ['conventional', 'proposed']:
    timer = time.time()
    steadyReduced[model] = []
    for f in reducedSpeedsHz:
        sensors = ReducedRotor(model, 2*np.pi*f)
        try:
            mbs.SolveDynamic(Settings(steadyTime, min(stepSize, 1/(60*f)))) #at most 6 degrees of the turn per step
            data = mbs.GetSensorStoredData(sensors[1])
            steadyReduced[model].append(np.max(np.linalg.norm(data[data[:, 0] >= data[-1, 0] - steadyWindow, 1:3], axis=1)))
        except exu.SolverError: #the conventional body diverges where it misses the stiffening
            steadyReduced[model].append(np.nan)
    exu.Print('the steady state of the', model, 'reduced body at', len(reducedSpeedsHz), 'speeds:', round(time.time() - timer, 1), 's')

exu.Print('speed in Hz, the steady deflection of the full mesh, of the conventional and of the proposed reduced body:')
for (i, f) in enumerate(reducedSpeedsHz):
    full = steadyFull[fullSpeedsHz.index(f)] if f in fullSpeedsHz else np.nan
    exu.Print('  ', f, '%.3e %.3e %.3e' % (full, steadyReduced['conventional'][i], steadyReduced['proposed'][i]))

def Peaks(speeds, values):
    """the speeds of the local maxima"""
    values = np.nan_to_num(np.array(values), nan=0.)
    return [speeds[i] for i in range(1, len(values) - 1) if values[i] > values[i-1] and values[i] > values[i+1]]
exu.Print('the critical speeds (the local maxima of the steady deflection): full mesh', Peaks(fullSpeedsHz, steadyFull),
          'Hz, proposed approach', Peaks(reducedSpeedsHz, steadyReduced['proposed']), 'Hz, conventional',
          Peaks(reducedSpeedsHz, steadyReduced['conventional']), 'Hz; references:', paperCriticalSpeeds)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the displacement in y of the left bearing point over time at two speeds
transients = {}
for f in transientSpeedsHz:
    for model in ['conventional', 'proposed']:
        sensors = ReducedRotor(model, 2*np.pi*f)
        try:
            mbs.SolveDynamic(Settings(transientTime, min(stepSize, 1/(60*f))))
            transients[(model, f)] = mbs.GetSensorStoredData(sensors[0])
            exu.Print('the largest displacement in y of the left bearing point at', round(f, 1), 'Hz,', model, ':',
                      '%.3e' % np.max(np.abs(transients[(model, f)][:, 2])), 'm')
        except exu.SolverError:
            pass
#the full mesh in the turning frame from the undeformed state, the displacement turned into the fixed frame; only with
#'full', as it takes 150-200 s per speed for the thick disk
for f in (transientSpeedsHz if fullCurves else []):
    timer = time.time()
    Omega = 2*np.pi*f
    (sensorsFull, nodesFull, SetSpeed) = FullRotor(Omega)
    simulationSettings = Settings(fullMeshTime, min(stepSize, 1/(60*f)))
    simulationSettings.timeIntegration.computeLoadsJacobian = 2 #the centrifugal stiffness and the Coriolis matrix
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveDynamic(simulationSettings)
    data = mbs.GetSensorStoredData(sensorsFull[0])
    (c, s) = (np.cos(Omega*data[:, 0]), np.sin(Omega*data[:, 0]))
    transients[('full', f)] = np.column_stack([data[:, 0], c*data[:, 1] - s*data[:, 2], s*data[:, 1] + c*data[:, 2], data[:, 3]])
    exu.Print('the largest displacement in y of the left bearing point at', round(f, 1), 'Hz, full mesh, until',
              fullMeshTime, 's:', '%.3e' % np.max(np.abs(transients[('full', f)][:, 2])), 'm,', round(time.time() - timer, 1), 's')
SC.renderer.Stop()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
styles = {'full': ('k-', 'full mesh'), 'conventional': ('r:', 'reduced, conventional'),
          'proposed': ('g--', 'reduced, proposed approach')}
(figure, axes) = plt.subplots(1, len(transientSpeedsHz), figsize=(12, 4.5))
for (ax, f) in zip(axes, transientSpeedsHz):
    for model in ['conventional', 'proposed', 'full']:
        if (model, f) in transients:
            ax.plot(transients[(model, f)][:, 0], transients[(model, f)][:, 2], styles[model][0], label=styles[model][1])
    ax.set_title(rotor + ': the left bearing point at ' + str(round(f, 1)) + ' Hz')
    ax.set_xlabel('time in s')
    ax.set_ylabel('displacement in y in m')
    ax.grid(True)
    ax.legend()
plt.tight_layout()

plt.figure(figsize=(7, 4.5))
plt.plot(fullSpeedsHz, steadyFull, 'k.-', label=styles['full'][1])
for model in ['conventional', 'proposed']:
    plt.plot(reducedSpeedsHz, steadyReduced[model], styles[model][0] + 'o', label=styles[model][1])
if rotor == 'thickDisk':
    plt.yscale('log')
plt.title(rotor + ': the steady deflection of the middle of the rotor')
plt.xlabel('speed in Hz')
plt.ylabel('deflection in m')
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()
