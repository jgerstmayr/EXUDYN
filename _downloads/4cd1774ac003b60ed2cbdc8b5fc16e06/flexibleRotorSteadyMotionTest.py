#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A reduced flexible body spinning about a hinge, exudyn.analysis.ComputeSteadyMotion and the Campbell
#           diagram about the steady motion: a radial bar (Tet4, Hurty-Craig-Bampton modes, a node RotationRxyz) on a
#           revolute joint about z at its root spins with omega; its undeformed state is no steady motion, as the
#           centrifugal loads stretch it; (1) the steady motion: the stretch of the tip against the analytic bar
#           u(L) = sin(k L)/(k cos(k L)) - L, k = omega sqrt(rho/E), and the residual of the accelerations after it;
#           (2) a simulation from the steady motion keeps the modal coordinates; (3) ComputeCampbellDiagram with
#           steadyMotion=True linearizes about the steady motion at each speed (no warning), equal to steadyMotion=False
#           at speed 0. The result is the stretch of the tip (in mm), the first eigenfrequency at the largest speed
#           (in kHz) and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn.analysis import ComputeSteadyMotion, ComputeCampbellDiagram
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('flexibleRotorSteadyMotionTest: FAILED: ' + message)
        failed += 1

(L, h, rho, E) = (1., 0.1, 7800., 2.1e11)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[10, 2, 2], elementType='Tet4', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=0.)) #a bar without lateral contraction
root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tipNodes = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
fem.ComputeHurtyCraigBamptonModes([root], 12, computationMode=HCBstaticModeSelection.RBE2) #with the first axial mode

SC = exu.SystemContainer()
mbs = SC.AddSystem()
cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz) #Tait-Bryan angles for the linearization
body = cms.AddObjectFFRFreducedOrder(mbs)
oBody = body['oFFRFreducedOrder']
mRoot = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=np.array(root),
                                              weightingFactors=np.ones(len(root))/len(root)))
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localHT=exu.HT(translation=[0, 0, 0])))
mbs.AddObject(GenericJoint(markerNumbers=[mGround, mRoot], constrainedAxes=[1, 1, 1, 1, 1, 0])) #the hinge about z
mbs.Assemble()
angularVelocityZ = mbs.GetNodeODE2Index(body['nRigidBody']) + 5

def SetSpeed(mbs, speed):
    v = mbs.systemData.GetODE2Coordinates_t(configuration=exu.ConfigurationType.Initial)
    v[angularVelocityZ] = speed
    mbs.systemData.SetODE2Coordinates_t(v, configuration=exu.ConfigurationType.Initial)

def TipStretch(configuration):
    return np.mean([mbs.GetObjectOutputSuperElement(oBody, exu.OutputVariableType.DisplacementLocal, int(node),
                                                    configuration=configuration)[0] for node in tipNodes])

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the steady motion at omega against the analytic stretch of the bar
omega = 300.
SetSpeed(mbs, omega)
steady = ComputeSteadyMotion(mbs)
k = omega*np.sqrt(rho/E)
analytic = exu.cMath.sin(k*L)/(k*exu.cMath.cos(k*L)) - L
stretch = TipStretch(exu.ConfigurationType.Initial)
exu.Print('flexibleRotorSteadyMotionTest: tip stretch', stretch, ', analytic', analytic, ', in', steady['iterations'], 'Newton steps')
Check(abs(stretch/analytic - 1) < 5e-3, 'the tip stretch against the analytic bar: ' + str(stretch/analytic - 1))
[values, data] = mbs.ComputeLinearizedMotion()
Check(data['steadyResidual'] < 1e-12*steady['residuals'][0], 'the residual of the accelerations of the steady motion: '
      + str(data['steadyResidual']) + ', undeformed ' + str(steady['residuals'][0]))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a simulation from the steady motion keeps the modal coordinates (the frame turns)
modal = np.arange(mbs.GetNodeODE2Index(body['nGenericODE2']), mbs.systemData.ODE2Size())
q0 = np.array(mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Initial))[modal]
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 0.005
simulationSettings.timeIntegration.numberOfSteps = 50
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)
q1 = np.array(mbs.systemData.GetODE2Coordinates())[modal]
Check(np.max(np.abs(q1 - q0)) < 1e-6*np.max(np.abs(q0)), 'the modal coordinates kept in the simulation: ' + str(np.max(np.abs(q1 - q0))))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the Campbell diagram about the steady motion
mbs.systemData.SetODE2Coordinates(0*mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Initial), configuration=exu.ConfigurationType.Initial)
speeds = [0., 300., 600.]
steadyDiagram = ComputeCampbellDiagram(mbs, SetSpeed, speeds, numberOfModes=4, steadyMotion=True)
undeformed = ComputeCampbellDiagram(mbs, SetSpeed, [0.], numberOfModes=4)
Check(np.allclose(steadyDiagram['frequenciesHz'][0], undeformed['frequenciesHz'][0], rtol=1e-10), 'steady and undeformed alike at speed 0')
exu.Print('flexibleRotorSteadyMotionTest: Campbell diagram about the steady motion (Hz):\n', steadyDiagram['frequenciesHz'])

u = 1e3*stretch + 1e-3*steadyDiagram['frequenciesHz'][-1, 0] + failed
exu.Print('solution of flexibleRotorSteadyMotionTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-9 #the eigenvalues by central differences of ComputeLinearizedMotion
