#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The spin-up beam of Kane, Ryan and Banerjee (1987) as a reduced body with geometric stiffening against
#           the full mesh: a steel beam of TET10 clamped at a hub, spun up beyond its first bending frequency (in the
#           ratios of Kane et al.); (1) ObjectFFRFreducedOrder of Hurty-Craig-Bampton modes with the root clamped
#           and the stretch, with geometricStiffnessMatrices, its frame turning with the hub; (2) ObjectSolidFEM of
#           the same mesh with nonlinear kinematics in the frame of the hub, the inertia forces of the frame by
#           LoadDistributed FrameMotion; (3) ObjectBeamGeometricallyExact2D in the fixed frame. The tip deflection
#           in the rotating frame of the reduced body follows the full mesh within 0.5 percent of the largest
#           deflection, both follow the beam, and the linear reduced body diverges; (4) the reduced body with the
#           hyper-reduced elastic force of ObjectReducedSolidForces instead of the stiffening matrices, its basis
#           enriched by modal derivatives and the static states of centrifugal and tip loads, follows the full mesh
#           as closely. The result is the number of failed checks plus the errors of the reduced body against the
#           full mesh and the beam and of the hyper-reduced body against the full mesh.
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
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the tip deflections plotted

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('ffrfSpinUpSolidTest: FAILED: ' + message)
        failed += 1

(rho, E, nu) = (7800., 2.1e11, 0.3)
steel = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu) #St. Venant-Kirchhoff
(L, h) = (1., 0.02)
(A, I) = (h**2, h**4/12)
base = np.sqrt(E*I/(rho*A*L**4)) #omega_1 = 3.516 base

#the mesh of both bodies: the beam along x, clamped at x = 0, 10 cells of TET10
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[10, 1, 1], elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(steel)
root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tip = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(root)], 6, frame='firstInterface', computationMode=HCBstaticModeSelection.RBE2)
fem.ComputeStaticResponseModes(fem.GetInertiaLoadVectors()[:, 2], root) #the stretch of a rotation about z
fem.ComputeGeometricStiffeningMatrices() #the root clamped, stored in fem

#the hub: Kane et al. spin their beam (omega_1 = 3.80 rad/s) up to 6 rad/s within 15 s; here in their ratios
omegaKane = 1.8751**2*np.sqrt(7e10*2e-7/(3000*4e-4*10**4))
(OmegaS, TS) = (6/omegaKane*3.516*base, 15*omegaKane/(3.516*base))
def Angle(t):
    """the angle of the hub, whose speed rises as Omega_s/T_s (t - T_s/(2 pi) sin(2 pi t/T_s)) up to T_s"""
    if t < TS:
        return OmegaS/TS*(t**2/2 + (TS/(2*np.pi))**2*(cMath.cos(2*np.pi*t/TS) - 1))
    return OmegaS*(t - TS/2)
def Speed(t):
    return OmegaS/TS*(t - TS/(2*np.pi)*cMath.sin(2*np.pi*t/TS)) if t < TS else OmegaS
def AngularAcceleration(t):
    return OmegaS/TS*(1 - cMath.cos(2*np.pi*t/TS)) if t < TS else 0.
def UFangle(mbs, t, itemNumber, offset):
    return Angle(t)

def SpinUp(model, endTime, numberOfSteps):
    """the times and the tip deflection in the rotating frame of the hub: 'reduced' (with stiffening), 'linear' (the
    reduced body without it), 'hyper' (the reduced body of femHyper with ObjectReducedSolidForces), 'solid'
    (ObjectSolidFEM in the frame of the hub) or 'beam' (ObjectBeamGeometricallyExact2D)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    if model == 'beam':
        nElements = 20
        nodes = [mbs.AddNode(Rigid2D(referenceCoordinates=[i*L/nElements, 0, 0])) for i in range(nElements + 1)]
        for i in range(nElements):
            mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[nodes[i], nodes[i + 1]], length=L/nElements,
                                                         massPerLength=rho*A, crossSectionInertia=rho*I, bendingStiffness=E*I,
                                                         axialStiffness=E*A, shearStiffness=5/6*E/(2*(1 + nu))*A))
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=k))],
                                               offsetUserFunction=UFangle if k == 2 else 0))
        mTip = mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1]))
    elif model == 'solid':
        [oBeam, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(steel), linearKinematics=False)
        for i in root:
            for k in range(3):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
        load = mbs.AddLoad(LoadDistributed(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oBeam)),
                                           distributedLoadType=exu.DistributedLoadType.FrameMotion, parameters=[0]*12))
        mTip = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBeam, meshNodeNumbers=tip, weightingFactors=[1/len(tip)]*len(tip)))
        stepSize = endTime/numberOfSteps
        def PreStep(mbs, t): #the frame motion at the end of the step, where the implicit integrator fulfills the equations
            mbs.SetLoadParameter(load, 'parameters', [0, 0, 0, 0, 0, Speed(t + stepSize), 0, 0, AngularAcceleration(t + stepSize), 0, 0, 0])
            return True
        mbs.SetPreStepUserFunction(PreStep)
    else:
        #the frame with Tait-Bryan angles turning about z only, held otherwise
        body = mbs.CreateFFRFReducedOrderObject(name=None, femInterface=femHyper if model == 'hyper' else fem,
                                                rigidBodyNodeType=exu.NodeType.RotationRxyz, geometricStiffening=(model == 'reduced'),
                                                hyperReduction=(model == 'hyper'))['FFRFReducedOrderObjectDict']
        for k in range(6):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=k))],
                                               offsetUserFunction=UFangle if k == 5 else 0))
        mTip = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=tip,
                                                        weightingFactors=[1/len(tip)]*len(tip)))
    sTip = mbs.AddSensor(SensorMarker(markerNumber=mTip, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = numberOfSteps
    simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
    simulationSettings.timeIntegration.verboseMode = 0
    if model == 'solid':
        simulationSettings.timeIntegration.computeLoadsJacobian = 2 #the centrifugal and Euler stiffness, the Coriolis matrix
        simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    if model == 'hyper': #the stiff coordinates of the stretch: the default 1e-10 lies at the round-off of the residual
        simulationSettings.timeIntegration.newton.absoluteTolerance = 1e-6
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = endTime/numberOfSteps
    mbs.SolveDynamic(simulationSettings)
    data = mbs.GetSensorStoredData(sTip)
    if model == 'solid':
        return (data[:, 0], data[:, 2])
    angles = np.array([Angle(t) for t in data[:, 0]])
    return (data[:, 0], np.array([-cMath.sin(a)*x + cMath.cos(a)*y for (a, x, y) in zip(angles, data[:, 1], data[:, 2])]))

#the hyper-reduced body: the basis enriched by the modal derivatives of the lowest two modes and the static states of the
#centrifugal load at the final speed and of tip loads of the largest deflection, its elements trained on these states
femHyper = FEMmodel()
femHyper.CreateBlockMesh(size=[L, h, h], divisions=[10, 1, 1], elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
femHyper.ComputeMassAndStiffnessMatrices(steel)
femHyper.ComputeHurtyCraigBamptonModes([femHyper.GetInterface(root)], 6, frame='firstInterface', computationMode=HCBstaticModeSelection.RBE2)
centrifugal = femHyper.GetInertiaLoadVectors()[:, 2]
femHyper.ComputeStaticResponseModes(centrifugal, root)
tipLoad = np.zeros(femHyper.NumberOfCoordinates())
tipLoad[3*np.array(tip) + 1] = 3*E*I/L**3*0.06*L/len(tip) #the linear tip deflection 0.06 L
loads = np.column_stack([OmegaS**2*centrifugal, tipLoad, -tipLoad, OmegaS**2*centrifugal + tipLoad, OmegaS**2*centrifugal - tipLoad,
                         0.25*OmegaS**2*centrifugal + tipLoad])
U = femHyper.ComputeNonlinearSnapshots(loadVectors=loads, loadSteps=4) #the root clamped, the default interface
femHyper.EnrichBasis(np.hstack([femHyper.ComputeModalDerivatives(modeIndices=[0, 1], tolerance=0), U]), tolerance=1e-4)
femHyper.TrainECSW(snapshotCoordinates=U, tolerance=1e-4)

endTime = 4/3*TS #20 s of Kane et al.
(times, solid) = SpinUp('solid', endTime, 1000)
reduced = SpinUp('reduced', endTime, 1000)[1]
beam = SpinUp('beam', endTime, 1000)[1]
hyper = SpinUp('hyper', endTime, 1000)[1]
linear = SpinUp('linear', 0.7*TS, 525)[1]
errorSolid = np.max(np.abs(reduced - solid))/np.max(np.abs(solid))
errorBeam = np.max(np.abs(reduced - beam))/np.max(np.abs(beam))
errorHyper = np.max(np.abs(hyper - solid))/np.max(np.abs(solid))
exu.Print('ffrfSpinUpSolidTest: the largest tip deflection', np.min(reduced)/L, 'L of the reduced body,', np.min(solid)/L,
          'L of the full mesh,', np.min(beam)/L, 'L of the beam; the reduced body against the full mesh', errorSolid,
          ', against the beam', errorBeam, '; the linear reduced body', np.max(np.abs(linear))/L, 'L at 0.7 T_s')
Check(errorSolid < 0.01, 'the reduced body against the full mesh: ' + str(errorSolid))
Check(errorBeam < 0.05 and 0.05 < -np.min(reduced)/L < 0.065, 'the reduced body against the beam: ' + str(errorBeam))
Check(np.max(np.abs(linear)) > 0.5*L, 'the linear reduced body diverges')
exu.Print('ffrfSpinUpSolidTest: the hyper-reduced body,', len(femHyper.hyperReduction['weights']), 'of 60 elements sampled, m =',
          femHyper.modeBasis['matrix'].shape[1], ', against the full mesh', errorHyper, ', against the reduced body',
          np.max(np.abs(hyper - reduced))/np.max(np.abs(solid)))
Check(errorHyper < 0.01, 'the hyper-reduced body against the full mesh: ' + str(errorHyper))

if not testIsActive:
    import matplotlib.pyplot as plt
    plt.figure('spin-up beam')
    for (y, label) in ((solid, 'ObjectSolidFEM, FrameMotion'), (reduced, 'reduced, geometric stiffening'), (hyper, 'reduced, ObjectReducedSolidForces'),
                       (beam, 'ObjectBeamGeometricallyExact2D')):
        plt.plot(times/TS, y/L, label=label)
    plt.xlabel('t/T_s')
    plt.ylabel('tip deflection in the rotating frame / L')
    plt.grid()
    plt.legend()
    from exudyn.basicUtilities import UIWindowSuppressed
    if not UIWindowSuppressed('Plots', 'ffrfSpinUpSolidTest'):
        plt.show()

result = failed + errorSolid + errorBeam + errorHyper
exu.Print('solution of ffrfSpinUpSolidTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #the derivative of the tangent by a central difference
