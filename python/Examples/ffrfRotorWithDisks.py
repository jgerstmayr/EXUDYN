#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The two rotors with disks of Holzinger, Zwoelfer, Trainotti and Gerstmayr, "The floating frame of reference
#           formulation for rotordynamics applications: limitations and practical solutions" (2025): the high-speed
#           rotor with two disks on soft bearings (default) and the single-disk rotor with a thick disk (argument
#           'thickDisk'), each with an unbalance mass at its disk and spinning freely with an initial speed; the
#           meshes are built from the geometry given in the paper (CreateRotorMesh, TET10), so they differ from those
#           of the paper. Three models of the same mesh:
#           (1) the full mesh, ObjectSolidFEM with nonlinear kinematics in the frame turning with the speed
#               (LoadDistributed FrameMotion), the bearings fixed in space seen from that frame;
#           (2) the conventional reduced body, ObjectFFRFreducedOrder of 12 free-free modes;
#           (3) the proposed approach of the paper: the same body with the stiffening of the centrifugal prestress,
#               the secant of the tangent stiffness at the largest speed of the diagram (ComputeParametricStiffeningMatrices
#               with one speed, degree 1).
#           Shown are the eigenfrequencies (Tables 1 and 2 of the paper), the displacement of the left bearing point at
#           two speeds (Figs. 3, 4 and 7, 8) and the largest deflection of the middle of the rotor in the steady state
#           over the speed (Figs. 5 and 9), for the full mesh the static solution in the turning frame, i.e. the steady
#           whirl, for the reduced bodies by time integration as in the paper. With the argument 'full' the curves
#           have the time spans, the steps and the speeds of the paper (several minutes); the default is a short
#           version. The time histories are those of the reduced bodies: the full mesh in the turning frame fails
#           to converge in the time integration from the undeformed state (within a few ms at 500 Hz).
#           Results (default meshes), against the paper:
#           - two disks: free-free 866.8 Hz (scaled to 866.9 Hz as in the paper), torsion 2062 Hz (paper 1841 Hz),
#             2nd and 3rd bending 2343 and 4234 Hz (2312 and 4128 Hz); the critical speed of the full mesh 930 Hz (paper
#             937 Hz), proposed approach 930 Hz (937 Hz), conventional reduced body 900 Hz (901 Hz); the largest
#             steady deflection 6.8e-5 m (paper 6.1e-5 m)
#           - thick disk: free-free 149.4 Hz (paper 136.5 Hz; a finer mesh gives 146.9 Hz, the mesh of the paper is
#             softer), on the bearings 30.4, 33.0, 106.4, 259.7 Hz (28.5, 33.2, 102.3, 259.4 Hz); the critical speeds
#             of the full mesh 41 and 440 Hz, of the proposed approach 45 and 440 Hz (paper 37 and 422 Hz); the
#             steady deflections of both within 10 percent except at the resonance at 440 Hz (4.4e-4 against
#             6.5e-4 m in the short version); the conventional reduced body twice the full mesh at 200 Hz and diverging
#             from 300 Hz (paper: above 230 Hz)
#           The short version runs about 2 minutes (two disks) and 3.5 minutes (thick disk).
#
# Author:   Johannes Gerstmayr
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
import sys
import time

rotor = 'thickDisk' if 'thickDisk' in sys.argv else 'twoDisks'
fullCurves = 'full' in sys.argv #the time spans, steps and speeds of the paper

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the rotors along z, from the right end at z = 0 to the left end at z = L; the bearings at the centers of the end faces
steel = {'density': 7850., 'youngsModulus': 2.1e11, 'poissonsRatio': 0.3}
aluminum = {'density': 2700., 'youngsModulus': 7.2e10, 'poissonsRatio': 0.3}
if rotor == 'twoDisks': #Section 4.1 of the paper
    (L, rShaft) = (0.2, 0.004)
    disks = [(0.036, 0.016, 0.004, steel), (0.172, 0.02, 0.004, aluminum)] #position of the center, radius, thickness, material
    shaftMaterial = steel
    unbalance = (1e-5, 1) #the mass and the disk at whose rim it sits, on +y
    bearings = [(0., [1000., 1000., 1000.], 2.), (L, [1000., 1000., 1000.], 2.)] #position, stiffness in x, y, z, damping
    meshParameters = {'circumferentialDivisions': 8, 'elementSize': 0.012}
    firstBendingHz = 866.9 #the paper scales Young's modulus so that the mesh has this free-free bending frequency
    paperFreeFree = [866.9, 866.9, 1841.0, 2312.0, 2312.2, 4127.7, 4128.0, 6545.5, 6546.7] #Table 1, without the zeros
    paperBearings = [21.6, 21.6, 21.7, 35.6, 35.6, 868.0, 868.1, 1841.0, 2312.6, 2312.8, 4128.0, 4128.3, 6545.7, 6546.8]
    referenceSpeedHz = 1200 #the largest speed of the diagram, the speed of the tangent stiffness
    transientSpeedsHz = [500, 900] #Figs. 3 and 4
    (transientTime, steadyTime, steadyWindow, stepSize) = (0.2, 0.5, 0.1, 1e-5)
    fullSpeedsHz = [50, 200, 400, 500, 600, 700, 750, 800, 825, 850, 870, 880, 890, 895, 900, 905, 910, 915, 920, 925,
                    930, 935, 940, 945, 950, 960, 970, 980, 1000, 1025, 1050, 1100, 1150, 1200]
    if not fullCurves:
        fullSpeedsHz = [50, 200, 400, 600, 800, 850, 880, 900, 910, 920, 930, 935, 940, 950, 960, 1000, 1100, 1200]
    reducedSpeedsHz = fullSpeedsHz if fullCurves else [200, 600, 850, 900, 920, 930, 940, 1000, 1200]
    paperCriticalSpeeds = 'full mesh 937 Hz, proposed approach 937 Hz, conventional 901 Hz'
else: #Section 4.2 of the paper
    (L, rShaft) = (0.8, 0.02)
    disks = [(0.8 - 0.24, 0.175, 0.08, aluminum)]
    shaftMaterial = aluminum
    unbalance = (1e-2, 0)
    bearings = [(0., [1e6, 1e6, 0.], 2e4), (L, [1e6, 1e6, 1e6], 2e4)] #the floating and the fixed bearing
    meshParameters = {'circumferentialDivisions': 12, 'elementSize': 0.06}
    firstBendingHz = None
    paperFreeFree = [136.5, 136.6, 618.0, 618.0, 659.2, 659.2, 1508.1, 1672.1, 1672.1] #Table 2
    paperBearings = [28.5, 28.5, 33.2, 102.3, 102.4, 259.4, 259.4, 672.3, 672.3, 762.5, 762.5, 1508.1, 1690.3, 1690.3]
    referenceSpeedHz = 500
    transientSpeedsHz = [30, 166.6] #Figs. 7 and 8
    (transientTime, steadyTime, steadyWindow, stepSize) = (0.5, 0.5, 0.1, 1e-5)
    fullSpeedsHz = [5, 10, 20, 25, 30, 33, 35, 37, 39, 41, 45, 50, 75, 100, 150, 200, 250, 300, 350, 380, 400,
                    410, 420, 430, 440, 460, 480, 500]
    if not fullCurves:
        fullSpeedsHz = [5, 10, 20, 30, 37, 41, 45, 50, 75, 100, 200, 300, 400, 420, 430, 440, 460, 500]
    reducedSpeedsHz = fullSpeedsHz if fullCurves else [10, 30, 37, 45, 100, 200, 300, 400, 420, 440, 500]
    paperCriticalSpeeds = 'full mesh and proposed approach 37 Hz and 422 Hz; the conventional reduced body diverges above 230 Hz'
if not fullCurves: #the short version: shorter time spans and larger steps
    (transientTime, steadyTime, steadyWindow, stepSize) = (min(transientTime, 0.2), 0.5, 0.1, 2e-5)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the mesh: the shaft and the disks as segments of CreateRotorMesh
contour = []
z = 0.
for (k, (zDisk, rDisk, thickness, material)) in enumerate(disks):
    contour += [{'axialRange': [z, zDisk - thickness/2], 'radius': rShaft, 'name': 'shaft' + str(k)},
                {'axialRange': [zDisk - thickness/2, zDisk + thickness/2], 'radius': rDisk, 'name': 'disk' + str(k)}]
    z = zDisk + thickness/2
contour += [{'axialRange': [z, L], 'radius': rShaft, 'name': 'shaft' + str(len(disks))}]
fem = FEMmodel()
fem.CreateRotorMesh(contour, elementType='Tet10', **meshParameters)

def SetMaterials(scale):
    """the materials of the shaft and the disks, Young's modulus scaled"""
    for segment in contour:
        material = shaftMaterial if segment['name'].startswith('shaft') else disks[int(segment['name'][4:])][3]
        fem.SetMaterial(MaterialSolidBasic(density=material['density'], youngsModulus=material['youngsModulus']*scale,
                                           poissonsRatio=material['poissonsRatio']), segment['name'])
    fem.ComputeMassAndStiffnessMatrices()
SetMaterials(1.)
if firstBendingHz is not None:
    fem.ComputeEigenmodes(1, excludeRigidBodyModes=6)
    SetMaterials((firstBendingHz/fem.GetEigenFrequenciesHz()[0])**2)

positions = fem.GetNodePositionsAsArray()
(zDisk, rDisk) = disks[unbalance[1]][0:2]
nUnbalance = fem.GetNodeAtPoint([0, rDisk, zDisk])
bearingNodes = [fem.GetNodeAtPoint([0, 0, zBearing]) for (zBearing, _, _) in bearings]
nLeft = bearingNodes[-1] #the left bearing point of the figures of the paper
nMiddle = int(np.argmin(np.linalg.norm(positions - [0, 0, L/2], axis=1))) #the node on the axis next to the middle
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
#the reduced bodies: 12 free-free modes; the proposed approach with the secant stiffness of the largest speed
femConventional = copy.deepcopy(fem)
femConventional.AddNodeMass(nUnbalance, unbalance[0])
femConventional.ComputeEigenmodes(12, excludeRigidBodyModes=6)
femProposed = copy.deepcopy(femConventional)
femProposed.ComputeParametricStiffeningMatrices([2*np.pi*referenceSpeedHz], degree=1) #the centrifugal state added to the modes

def Settings(endTime, stepSize):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = max(1, int(round(endTime/stepSize)))
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = stepSize
    return simulationSettings

def ReducedRotor(model, Omega):
    """the reduced body ('conventional' or 'proposed') spinning about z with Omega, on its bearings; returns mbs and
    the sensors of the displacements of the left bearing point and of the middle of the rotor"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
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
    return (mbs, sensors)

def FullRotor(Omega):
    """the full mesh, ObjectSolidFEM with nonlinear kinematics, in the frame turning with Omega about z; returns mbs,
    the sensors as in ReducedRotor in the turning frame and the function SetSpeed(Omega)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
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
    #the angle about the axis held at a node of the rim of the shaft end; the torque on it vanishes in the steady state
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0)),
                                                      mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[fem.GetNodeAtPoint([rShaft, 0, 0])], coordinate=1))]))
    sensors = [mbs.AddSensor(SensorNode(nodeNumber=nodes[node], storeInternal=True, outputVariableType=exu.OutputVariableType.Displacement))
               for node in [nLeft, nMiddle]]
    mbs.Assemble()
    def SetSpeed(Omega):
        for load in loads:
            mbs.SetLoadParameter(load, 'parameters', frameMotion(Omega))
        mbs.SetObjectParameter(oBearings, 'stiffnessMatrix', BearingMatrices(Omega)[0])
    return (mbs, sensors, nodes, SetSpeed)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the steady state over the speed: the full mesh by the static solution in the turning frame from speed to speed
timer = time.time()
(mbsFull, sensorsFull, nodesFull, SetSpeed) = FullRotor(0.)
simulationSettings = Settings(1, 1)
simulationSettings.staticSolver.verboseMode = 0
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
steadyFull = []
for f in fullSpeedsHz:
    SetSpeed(2*np.pi*f)
    mbsFull.SolveStatic(simulationSettings)
    mbsFull.systemData.SetODE2Coordinates(mbsFull.systemData.GetODE2Coordinates(), configuration=exu.ConfigurationType.Initial)
    steadyFull.append(np.linalg.norm(mbsFull.GetNodeOutput(nodesFull[nMiddle], exu.OutputVariableType.Displacement)[0:2]))
exu.Print('the steady state of the full mesh at', len(fullSpeedsHz), 'speeds:', round(time.time() - timer, 1), 's')

#the reduced bodies by time integration: the largest deflection in the last part of the time span
steadyReduced = {}
for model in ['conventional', 'proposed']:
    timer = time.time()
    steadyReduced[model] = []
    for f in reducedSpeedsHz:
        (mbs, sensors) = ReducedRotor(model, 2*np.pi*f)
        try:
            mbs.SolveDynamic(Settings(steadyTime, min(stepSize, 1/(60*f)))) #at most 6 degrees of the turn per step
            data = mbs.GetSensorStoredData(sensors[1])
            steadyReduced[model].append(np.max(np.linalg.norm(data[data[:, 0] >= steadyTime - steadyWindow, 1:3], axis=1)))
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
          Peaks(reducedSpeedsHz, steadyReduced['conventional']), 'Hz; the paper:', paperCriticalSpeeds)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the displacement in y of the left bearing point over time at two speeds
transients = {}
for f in transientSpeedsHz:
    for model in ['conventional', 'proposed']:
        (mbs, sensors) = ReducedRotor(model, 2*np.pi*f)
        try:
            mbs.SolveDynamic(Settings(transientTime, min(stepSize, 1/(60*f))))
            transients[(model, f)] = mbs.GetSensorStoredData(sensors[0])
        except exu.SolverError:
            pass

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
styles = {'full': ('k-', 'full mesh'), 'conventional': ('r:', 'reduced, conventional'),
          'proposed': ('g--', 'reduced, proposed approach')}
(figure, axes) = plt.subplots(1, len(transientSpeedsHz), figsize=(12, 4.5))
for (ax, f) in zip(axes, transientSpeedsHz):
    for model in ['conventional', 'proposed']:
        if (model, f) in transients:
            ax.plot(transients[(model, f)][:, 0], transients[(model, f)][:, 2], styles[model][0], label=styles[model][1])
    ax.set_title(rotor + ': the left bearing point at ' + str(f) + ' Hz')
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
