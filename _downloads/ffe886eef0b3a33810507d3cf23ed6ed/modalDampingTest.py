#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Rayleigh damping with a modal correction (dampingRatios with massProportionalDamping and
#           stiffnessProportionalDamping of AddObjectFFRFreducedOrder, exudyn.analysis.ComputeModalDampingMatrix) on a
#           reduced beam of Tet4, free and clamped: the damping ratios of the eigenvalues of mbs.ComputeLinearizedMotion
#           are the given ratios zeta_i in the modes that have one, and the ratios of the Rayleigh damping
#           zeta_R,i = alpha/(2 omega_i) + beta omega_i/2 in the others; (3) a chain of masses with a rigid body
#           motion in an ObjectGenericODE2: its velocity decays by the mass-proportional damping alone.
#           The result is the first eigenfrequency (in kHz) of the clamped beam and the number of failed checks.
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
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface
from exudyn.analysis import ComputeModalDampingMatrix
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('modalDampingTest: FAILED: ' + message)
        failed += 1

(alpha, beta) = (20., 2e-6) #Rayleigh damping: zeta_R = alpha/(2 omega) + beta omega/2
zetaGiven = [0.05, None, 0.002, None, 0.01, None] #mode 0, 2 and 4 corrected, the others keep the Rayleigh damping

def RayleighRatio(omega):
    return alpha/(2*omega) + beta*omega/2

#the eigenvalues of mbs, sorted by frequency, without the zero ones of the rigid body motions
def OscillatingEigenvalues(mbs):
    [values, data] = mbs.ComputeLinearizedMotion()
    values = values[values.imag > 1]
    return values[np.argsort(np.abs(values))]

#check the damping ratios -Re(lambda)/|lambda| against the given ones and the Rayleigh ratios at omega = |lambda|
def CheckRatios(values, case):
    omegas = np.abs(values)
    ratios = -values.real/omegas
    expected = np.array([RayleighRatio(omega) if zeta is None else zeta for (zeta, omega) in zip(zetaGiven, omegas)])
    exu.Print('modalDampingTest:', case, 'damping ratios', ratios.round(6), 'expected', expected.round(6))
    Check(len(values) == len(zetaGiven) and np.max(np.abs(ratios - expected)) < 1e-6,
          'the damping ratios of the ' + case + ' beam: ' + str(ratios) + ' against ' + str(expected))

#a beam with a rectangular section, so that the bending modes about the two axes have different frequencies
(L, h, b) = (1., 0.1, 0.06)
steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
fem = FEMmodel()
fem.CreateBlockMesh(size=[b, h, L], divisions=[1, 2, 8], elementType='Tet4', transformation=exu.HT(translation=[-b/2, -h/2, 0]))
fem.ComputeMassAndStiffnessMatrices(steel)
left = fem.GetNodesInPlane([0, 0, 0], [0, 0, 1])

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the free beam: the 6 lowest elastic eigenmodes as reduced coordinates; the floating frame is not damped
fem.ComputeEigenmodes(len(zetaGiven), excludeRigidBodyModes=6, useSparseSolver=False)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
cms.AddObjectFFRFreducedOrder(mbs, massProportionalDamping=alpha, stiffnessProportionalDamping=beta, dampingRatios=zetaGiven,
                              dampingModes='reduced')
mbs.Assemble()
CheckRatios(OscillatingEigenvalues(mbs), 'free')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the beam clamped at its left end by a joint
fem.ComputeEigenmodesWithBoundaryNodes(left, len(zetaGiven), useSparseSolver=False)
mbs.Reset()
cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
body = cms.AddObjectFFRFreducedOrder(mbs, massProportionalDamping=alpha, stiffnessProportionalDamping=beta, dampingRatios=zetaGiven,
                                     dampingModes='reduced')
mLeft = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=np.array(left),
                                              weightingFactors=np.ones(len(left))/len(left)))
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localHT=exu.HT(translation=[0, 0, 0])))
mbs.AddObject(GenericJoint(markerNumbers=[mGround, mLeft], constrainedAxes=[1, 1, 1, 1, 1, 1]))
mbs.Assemble()
values = OscillatingEigenvalues(mbs)
CheckRatios(values, 'clamped')
firstFrequency = np.abs(values[0])/(2*np.pi)
exu.Print('modalDampingTest: first eigenfrequency of the clamped beam (Hz):', firstFrequency)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a free chain of three masses on two springs in an ObjectGenericODE2: its rigid body motion is not corrected and
#    keeps the mass-proportional damping, its velocity decays with exp(-alpha t)
M = np.diag([1., 2., 1.])
K = 1e4*np.array([[1., -1., 0.], [-1., 2., -1.], [0., -1., 1.]])
D = ComputeModalDampingMatrix(M, K, 0.03, massProportionalDamping=alpha)
mbs.Reset()
nodes = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0]*3, initialCoordinates=[0]*3, initialCoordinates_t=[0]*3,
                                    numberOfODE2Coordinates=3))
mbs.AddObject(ObjectGenericODE2(nodeNumbers=[nodes], massMatrix=M, stiffnessMatrix=K, dampingMatrix=D))
mbs.Assemble()
[values, data] = mbs.ComputeLinearizedMotion()
values = values[np.argsort(np.abs(values))] #the zero eigenvalue of the position of the chain is left out
Check(len(values) == 5 and abs(values[0] + alpha) < 1e-8, 'the rigid body motion of the chain decays by alpha: ' + str(values))
oscillating = values[values.imag > 1]
Check(np.max(np.abs(-oscillating.real/np.abs(oscillating) - 0.03)) < 1e-10, 'the elastic modes of the chain: ' + str(oscillating))

u = 1e-3*firstFrequency + failed
exu.Print('solution of modalDampingTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues by central differences of ComputeLinearizedMotion
