#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The transient of a rotor in the frame turning with its speed, LoadDistributed with the FrameMotion field,
#           against the same rotor turning in the fixed frame. (1) A mass point on an isotropic spring fixed in space,
#           seen from a frame turning with three times its eigenfrequency, against the analytic solution: the
#           gyroscopic stabilization of the negative stiffness k - m Omega^2 by the Coriolis force in the time
#           integration. (2) A rotor with a disk, ObjectSolidFEM with nonlinear kinematics, on soft bearings fixed in
#           space, above its rigid-body critical speeds, an unbalance mass at the disk, starting from the undeformed
#           state: the full mesh in the turning frame against the full mesh turning in the fixed frame, the deflection
#           of the middle of the shaft. The angle about the axis is held by two opposite nodes of the shaft end whose
#           tangential displacements are equal, which leaves the lateral motion free. (3) Holding the angle instead at a
#           single node, its tangential displacement fixed in the turning frame, ties the lateral motion of that node
#           to the angle: the polar inertia acts in one lateral direction only, an anisotropic rotor, which is unstable
#           in this speed range; the complex eigenvalues at the static equilibrium have a positive real part, which the
#           time integration grows with. The steady state, the static solution, is the same with both. The result is
#           the number of failed checks plus a combination of the errors.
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
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the longer time span, the growing rotor shown, the deflections plotted

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMRotorTurningFrameTest: FAILED: ' + message)
        failed += 1

def Settings(endTime, stepSize):
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.staticSolver.verboseMode = 0
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.timeIntegration.computeLoadsJacobian = 2 #the centrifugal stiffness and the Coriolis matrix
    simulationSettings.solution.file.write = not testIsActive
    simulationSettings.solution.sensors.writePeriod = stepSize
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return simulationSettings

def FrameMotion(Omega):
    return [0,0,0, 0,0,Omega, 0,0,0, 0,0,0] #the frame turning about z with Omega

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) a mass point on an isotropic spring fixed in space, in the frame turning with Omega = 3 omega0: at rest in the
#fixed frame at x = a at the start, it oscillates along x there, x = a cos(omega0 t)
(m, k, a) = (2., 800., 0.01)
omega0 = np.sqrt(k/m)
Omega = 3*omega0
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nPoint = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0], initialCoordinates=[a, 0, 0],
                               initialVelocities=[0, -Omega*a, 0])) #the relative velocity -Omega x r
mbs.AddObject(MassPoint(mass=m, nodeNumber=nPoint))
mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint)), pointWeight=m,
                            distributedLoadType=exu.DistributedLoadType.FrameMotion, parameters=FrameMotion(Omega)))
mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nPoint], massMatrix=np.zeros((3, 3)), stiffnessMatrix=k*np.eye(3)))
sPoint = mbs.AddSensor(SensorNode(nodeNumber=nPoint, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
mbs.Assemble()
period = 2*np.pi/omega0
stepSize = period/1000
mbs.SolveDynamic(Settings(3*period, stepSize))
data = mbs.GetSensorStoredData(sPoint)
t = data[:, 0]
exact = np.column_stack([a*cMath.cos(omega0*t)*cMath.cos(Omega*t), -a*cMath.cos(omega0*t)*cMath.sin(Omega*t)]) #seen from the frame
massPointError = np.max(np.linalg.norm(data[:, 1:3] - exact, axis=1))/a
exu.Print('solidFEMRotorTurningFrameTest: the mass point in the turning frame against the analytic solution over 3 periods,',
          'relative error', massPointError)
Check(massPointError < 5e-3, 'the mass point in the turning frame')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a steel rotor with a disk on soft bearings, the full mesh turning with Omega in the fixed frame and in the
#turning frame; rigid-body critical speeds about 41 and 47 Hz, Omega = 64 Hz
(rShaft, rDisk, zEnd) = (0.01, 0.06, 0.2)
fem = FEMmodel()
fem.CreateRotorMesh([[-zEnd, -0.01, rShaft], [-0.01, 0.01, rDisk], [0.01, zEnd, rShaft]], circumferentialDivisions=8,
                    elementSize=0.1, elementType='Hex8')
fem.SetMaterial(MaterialSolidBasic(density=7850., youngsModulus=2.1e11, poissonsRatio=0.3))
positions = fem.GetNodePositionsAsArray()
def NodeAt(point):
    """the mesh node next to point"""
    return int(np.argmin(np.linalg.norm(positions - point, axis=1)))
(kB, dB) = (1e5, 20.) #the bearings, isotropic, at the centers of the end faces
bearingNodes = [NodeAt([0, 0, -zEnd]), NodeAt([0, 0, zEnd])]
nMiddle = NodeAt([0, 0, 0])
(mUnbalance, nUnbalance) = (1e-3, NodeAt([rDisk, 0, 0.01]))
(nRim, nRimOpposite) = (NodeAt([rShaft, 0, -zEnd]), NodeAt([-rShaft, 0, -zEnd]))
Omega = 400.

def Rotor(frame):
    """the rotor turning with Omega: frame='fixed' in the fixed frame, 'pair' or 'single' in the turning frame with the
    angle held by two opposite nodes or by a single node; returns the sensor of the middle of the shaft"""
    global mbs
    SC.Reset()
    mbs = SC.AddSystem()
    [oSolid, nodes] = CreateSolidFEM(mbs, fem)
    mbs.AddObject(MassPoint(mass=mUnbalance, nodeNumber=nodes[nUnbalance]))
    if frame == 'fixed':
        ground = mbs.AddObject(ObjectGround())
        for node in bearingNodes:
            mbs.AddObject(CartesianSpringDamper(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=positions[node])),
                                                               mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[node]))],
                                                stiffness=[kB]*3, damping=[dB]*3))
    else:
        mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oSolid)), parameters=FrameMotion(Omega),
                                    distributedLoadType=exu.DistributedLoadType.FrameMotion))
        mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[nUnbalance])), pointWeight=mUnbalance,
                                    parameters=FrameMotion(Omega), distributedLoadType=exu.DistributedLoadType.FrameMotion))
        #the bearings fixed in space seen from the turning frame: the damper on the velocity of the fixed frame,
        #-d (u' + Omega e_z x u), a circulatory stiffness d Omega
        K = np.kron(np.eye(2), [[kB, -dB*Omega, 0], [dB*Omega, kB, 0], [0, 0, kB]])
        mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nodes[node] for node in bearingNodes], massMatrix=np.zeros((6, 6)),
                                        stiffnessMatrix=K, dampingMatrix=dB*np.eye(6)))
        mRim = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[nRim], coordinate=1))
        if frame == 'pair': #the tangential displacements of two opposite nodes equal: the angle held, the lateral motion free
            mOpposite = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[nRimOpposite], coordinate=1))
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mRim, mOpposite]))
        else: #the tangential displacement of one node held, which ties the lateral motion of the node to the angle
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()),
                                                                                                 coordinate=0)), mRim]))
    sensor = mbs.AddSensor(SensorNode(nodeNumber=nodes[nMiddle], storeInternal=True, outputVariableType=exu.OutputVariableType.Displacement))
    mbs.Assemble()
    if frame == 'fixed': #the rigid rotation with Omega about z from the start
        velocities = np.zeros(mbs.systemData.ODE2Size())
        for (i, node) in enumerate(nodes):
            index = mbs.GetNodeODE2Index(node)
            velocities[index:index+3] = np.cross([0, 0, Omega], positions[i])
        mbs.systemData.SetODE2Coordinates_t(velocities, configuration=exu.ConfigurationType.Initial)
    return sensor

endTime = 0.15 if not testIsActive else 0.01
stepSize = 1e-4 if not testIsActive else 2e-4
histories = {}
for frame in ['fixed', 'pair']:
    sensor = Rotor(frame)
    mbs.SolveDynamic(Settings(endTime, stepSize))
    histories[frame] = mbs.GetSensorStoredData(sensor)
(t, fixed) = (histories['fixed'][:, 0], histories['fixed'][:, 1:3])
fixedInFrame = np.column_stack([cMath.cos(Omega*t)*fixed[:, 0] + cMath.sin(Omega*t)*fixed[:, 1],
                                -cMath.sin(Omega*t)*fixed[:, 0] + cMath.cos(Omega*t)*fixed[:, 1]]) #turned into the turning frame
largest = np.max(np.linalg.norm(fixedInFrame, axis=1))
rotorError = np.max(np.linalg.norm(histories['pair'][:, 1:3] - fixedInFrame, axis=1))/largest
exu.Print('solidFEMRotorTurningFrameTest: the middle of the shaft, largest deflection', largest, 'm in the fixed frame,',
          np.max(np.linalg.norm(histories['pair'][:, 1:3], axis=1)), 'm in the turning frame, the difference relative',
          'to the largest', rotorError)
Check(rotorError < (0.03 if not testIsActive else 0.02), 'the rotor in the turning frame against the fixed frame')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the complex eigenvalues at the static equilibrium (the centrifugal prestress) of the two ways to hold the angle
largestRealParts = {}
for frame in ['pair', 'single']:
    Rotor(frame)
    simulationSettings = Settings(1, 1)
    simulationSettings.linearSolver.solverType = exu.LinearSolverType.EXUdense
    [eigenvalues, _] = mbs.ComputeODE2Eigenvalues(simulationSettings, computeComplexEigenvalues=True, useAbsoluteValues=False,
                                                  convert2Frequencies=False, computeAtStaticEquilibrium=True)
    largestRealParts[frame] = np.max(np.real(eigenvalues))
exu.Print('solidFEMRotorTurningFrameTest: the largest real part of the eigenvalues, the angle held by two opposite nodes',
          largestRealParts['pair'], ', by a single node', largestRealParts['single'])
Check(largestRealParts['pair'] < 1e-4, 'no growing eigenvalue with the angle held by two nodes')
Check(largestRealParts['single'] > 10, 'the growing eigenvalue with the angle held by a single node')

if not testIsActive: #the single node in time: the deflection grows
    sensor = Rotor('single')
    mbs.SolveDynamic(Settings(endTime, stepSize))
    histories['single'] = mbs.GetSensorStoredData(sensor)
    mbs.SolutionViewer() #the rotor held by a single node, its deflection growing
    if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.figure(figsize=(8, 4.5))
    plt.semilogy(t, np.linalg.norm(fixedInFrame, axis=1), 'k-', label='fixed frame')
    plt.semilogy(t, np.linalg.norm(histories['pair'][:, 1:3], axis=1), 'g--', label='turning frame, angle held by two nodes')
    plt.semilogy(t, np.linalg.norm(histories['single'][:, 1:3], axis=1), 'r:', label='turning frame, angle held by one node')
    plt.xlabel('time in s')
    plt.ylabel('deflection of the middle of the shaft in m')
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.show()

exu.Print('solidFEMRotorTurningFrameTest: failed checks =', failed)
#the growth rate rounded to 0.01/s: the dense eigenvalue solver gives it to about 1e-8/s, depending on the threads of the BLAS
result = failed + massPointError + rotorError + round(largestRealParts['single'], 2)/100
exu.Print('solution of solidFEMRotorTurningFrameTest=', result)
exu.sys['testResult'] = result
