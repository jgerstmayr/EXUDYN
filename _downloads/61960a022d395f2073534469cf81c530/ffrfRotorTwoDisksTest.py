#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The high-speed rotor with two disks of Holzinger et al. (2026) on soft bearings, unbalanced, a coarse mesh of
#           TET10: the steady whirl of the reduced body with the secant stiffness of the centrifugal prestress
#           (ComputeParametricStiffeningMatrices with one speed, the proposed approach of the paper), by time
#           integration of ObjectFFRFreducedOrder spinning freely, against the full mesh, ObjectSolidFEM with
#           nonlinear kinematics in the frame turning with the speed (LoadDistributed FrameMotion), whose steady whirl
#           is its static solution there; near the critical speed of the full mesh the reduced body without the
#           stiffening is far off. The full curves are in Examples/ffrfRotorWithDisks.py.
#           The result is the number of failed checks plus the steady deflection of the reduced body over 1e-4 m.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
import copy

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ffrfRotorTwoDisksTest: FAILED: ' + message)
        failed += 1

#the rotor along z, a steel shaft with a steel and an aluminum disk, spring bearings at the centers of the end faces
(L, rShaft, thickness) = (0.2, 0.004, 0.004)
(z1, r1, z2, r2) = (0.036, 0.016, 0.172, 0.02)
(kB, dB, mUnbalance) = (1000., 2., 1e-5)
fem = FEMmodel()
fem.CreateRotorMesh([[0, z1 - thickness/2, rShaft], {'axialRange': [z1 - thickness/2, z1 + thickness/2], 'radius': r1, 'name': 'disk1'},
                     [z1 + thickness/2, z2 - thickness/2, rShaft], {'axialRange': [z2 - thickness/2, z2 + thickness/2], 'radius': r2, 'name': 'disk2'},
                     [z2 + thickness/2, L, rShaft]], circumferentialDivisions=8, elementSize=0.02, elementType='Tet10')
for name in ['segment0', 'disk1', 'segment2', 'segment4']:
    fem.SetMaterial(MaterialSolidBasic(density=7850., youngsModulus=2.1e11, poissonsRatio=0.3), name)
fem.SetMaterial(MaterialSolidBasic(density=2700., youngsModulus=7.2e10, poissonsRatio=0.3), 'disk2')
fem.ComputeMassAndStiffnessMatrices()
nUnbalance = fem.GetNodeAtPoint([0, r2, z2])
bearingNodes = [fem.GetNodeAtPoint([0, 0, 0]), fem.GetNodeAtPoint([0, 0, L])]
positions = fem.GetNodePositionsAsArray()
nMiddle = int(np.argmin(np.linalg.norm(positions - [0, 0, L/2], axis=1)))

#the reduced bodies of 12 free-free modes, with and without the stiffening of the largest speed of the paper, 1200 Hz
femLinear = copy.deepcopy(fem)
femLinear.AddNodeMass(nUnbalance, mUnbalance)
femLinear.ComputeEigenmodes(12, excludeRigidBodyModes=6)
femStiffened = copy.deepcopy(femLinear)
femStiffened.ComputeParametricStiffeningMatrices([2*np.pi*1200], degree=1)
firstBendingHz = femLinear.GetEigenFrequenciesHz()[0]

def ReducedSteadyState(femModel, stiffening, Omega, endTime=0.3, stepSize=2e-5, show=False):
    """the largest deflection of the middle of the shaft in the last 0.05 s; near the critical speed the whirl outgrows
    the start; show: the solution viewer after the simulation"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oBody = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=femModel, initialAngularVelocity=[0, 0, Omega],
                                             parametricStiffening=stiffening)['FFRFReducedOrderObjectDict']['oFFRFreducedOrder']
    ground = mbs.AddObject(ObjectGround())
    for node in bearingNodes:
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=positions[node])),
                                                           mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBody, meshNodeNumbers=[node], weightingFactors=[1.]))],
                                            stiffness=[kB]*3, damping=[dB]*3))
    sensor = mbs.AddSensor(SensorSuperElement(bodyNumber=oBody, meshNodeNumber=nMiddle, storeInternal=True,
                                              outputVariableType=exu.OutputVariableType.Displacement))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = show
    simulationSettings.solution.file.writePeriod = 5*stepSize
    simulationSettings.solution.sensors.writePeriod = stepSize
    mbs.SolveDynamic(simulationSettings)
    if show:
        SC.visualizationSettings.bodies.deformationScaleFactor = 100 #the bending of the shaft, 0.1 mm
        mbs.SolutionViewer()
    data = mbs.GetSensorStoredData(sensor)
    return np.max(np.linalg.norm(data[data[:, 0] >= endTime - 0.05, 1:3], axis=1))

#the full mesh in the frame turning with Omega: the bearings fixed in space seen from there, the damper on the velocity
#of the fixed frame, -d (u' + Omega e_z x u); its static solution is the steady whirl
SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oSolid, nodes] = CreateSolidFEM(mbs, fem)
mbs.AddObject(MassPoint(mass=mUnbalance, nodeNumber=nodes[nUnbalance]))
loads = [mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oSolid)), parameters=[0]*12,
                                     distributedLoadType=exu.DistributedLoadType.FrameMotion)),
         mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[nUnbalance])), pointWeight=mUnbalance,
                                     distributedLoadType=exu.DistributedLoadType.FrameMotion, parameters=[0]*12))]
def BearingStiffness(Omega):
    return np.kron(np.eye(2), [[kB, -dB*Omega, 0], [dB*Omega, kB, 0], [0, 0, kB]])
oBearings = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nodes[node] for node in bearingNodes], massMatrix=np.zeros((6, 6)),
                                            stiffnessMatrix=BearingStiffness(0.), dampingMatrix=dB*np.eye(6)))
#the angle about the axis held by two opposite rim nodes of the shaft end, their tangential displacements equal, which
#leaves the lateral motion free (a single rim node held would make the rotor anisotropic, unstable in time integration)
mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[fem.GetNodeAtPoint([rShaft, 0, 0])], coordinate=1)),
                                                  mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[fem.GetNodeAtPoint([-rShaft, 0, 0])], coordinate=1))]))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.staticSolver.verboseMode = 0
simulationSettings.solution.file.write = False
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
def FullSteadyState(Omega):
    for load in loads:
        mbs.SetLoadParameter(load, 'parameters', [0, 0, 0, 0, 0, Omega, 0, 0, 0, 0, 0, 0])
    mbs.SetObjectParameter(oBearings, 'stiffnessMatrix', BearingStiffness(Omega))
    mbs.SolveStatic(simulationSettings)
    mbs.systemData.SetODE2Coordinates(mbs.systemData.GetODE2Coordinates(), configuration=exu.ConfigurationType.Initial)
    return cMath.norm(mbs.GetNodeOutput(nodes[nMiddle], exu.OutputVariableType.Displacement)[0:2])

#near the critical speed of the full mesh: its static solution from speed to speed
for fHz in [0.9*firstBendingHz, firstBendingHz]:
    FullSteadyState(2*np.pi*fHz)
Omega = 2*np.pi*1.07*firstBendingHz
full = FullSteadyState(Omega)
stiffened = ReducedSteadyState(femStiffened, True, Omega, show=not testIsActive)
linear = ReducedSteadyState(femLinear, False, Omega)
exu.Print('ffrfRotorTwoDisksTest: at', round(Omega/(2*np.pi), 1), 'Hz the steady deflection of the full mesh', full,
          ', of the reduced body with the stiffening', stiffened, ', without', linear)
Check(abs(stiffened - full) < 0.15*full, 'the reduced body with the stiffening against the full mesh')
Check(abs(linear - full) > 0.5*full, 'the reduced body without the stiffening near the critical speed')

result = failed + stiffened/1e-4
exu.Print('solution of ffrfRotorTwoDisksTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #the modes by the sparse eigensolver, whose BLAS kernels depend on the CPU: 5e-10
