#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Damping ratios measured on the free body applied to a reduced body of Hurty-Craig-Bampton modes
#           (FEMmodel.ComputeFreeFreeDampingRatios, dampingModes='freeFree' of AddObjectFFRFreducedOrder): a free beam
#           of Tet4 as ObjectSolidFEM with Rayleigh damping is the measured body, the damping ratios of the eigenvalues
#           of mbs.ComputeLinearizedMotion its measurement; (1) the reduced free body has the measured ratios in its
#           first flexible modes, the Rayleigh ratio in the others, and the decay per mode of the full body within
#           the accuracy of its frequencies; the same ratios on the eigenmodes of the reduced matrices, the body held at
#           its first interface, miss them; (2) measured mode shapes in another order and with a frequency error are
#           paired by the MAC, where the frequencies alone pair them wrongly; (3) a basis with few eigenmodes warns
#           for the measured modes above its accurate range; (4) a basis of static modes only estimates its accurate
#           range from the residuals of the free-free modes in the full matrices, up to the frequency error given by
#           accuracyTolerance.
#           The result is the first free-free eigenfrequency (in kHz) of the reduced body and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn.FEM.nonlinear import CreateSolidFEM
from exudyn.analysis import PairModes
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('freeFreeDampingTest: FAILED: ' + message)
        failed += 1

#the oscillating eigenvalues of mbs, sorted by frequency, without the zero ones of the rigid body motions
def OscillatingEigenvalues(mbs):
    [values, data] = mbs.ComputeLinearizedMotion()
    values = values[values.imag > 1]
    return values[np.argsort(np.abs(values))]

nMeasured = 4 #the measured flexible modes
(betaMeasured, betaRest) = (2e-6, 1e-6) #the damping of the measured body; the Rayleigh damping of the modes not measured

#a beam with a rectangular section, so that the bending modes about the two axes have different frequencies
(L, h, b) = (1., 0.1, 0.06)
steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3, damping=LawDampingRayleigh(beta=betaMeasured))
fem = FEMmodel()
fem.CreateBlockMesh(size=[b, h, L], divisions=[1, 2, 8], elementType='Tet4', transformation=exu.HT(translation=[-b/2, -h/2, 0]))
fem.ComputeMassAndStiffnessMatrices(steel)
left = fem.GetNodesInPlane([0, 0, 0], [0, 0, 1])
right = fem.GetNodesInPlane([0, 0, L], [0, 0, 1])

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the measurement: the free beam as ObjectSolidFEM, its frequencies, damping ratios and decay rates -Re(lambda)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
CreateSolidFEM(mbs, fem, steel)
mbs.Assemble()
values = OscillatingEigenvalues(mbs)[0:nMeasured]
measuredHz = np.abs(values)/(2*np.pi)
measuredZeta = -values.real/np.abs(values)
measuredDecay = -values.real
exu.Print('freeFreeDampingTest: measured frequencies (Hz)', measuredHz.round(3), 'damping ratios', measuredZeta.round(6))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the reduced body of Hurty-Craig-Bampton modes, both ends as interfaces, the frame at the left one
fem.ComputeHurtyCraigBamptonModes([left, right], 8, computationMode=HCBstaticModeSelection.RBE2, useSparseSolver=False)
warnings0 = exu.diagnostics.warnings.counts.get('FEM.measuredModesBeyondAccurateRange', 0)
damping = fem.ComputeFreeFreeDampingRatios(measuredHz, measuredZeta, verbose=not testIsActive)
nModes = fem.modeBasis['matrix'].shape[1]
Check(list(damping['order']) == list(range(nMeasured)) and damping['dampingRatios'][nMeasured:] == [None]*(nModes - nMeasured),
      'the measured modes paired with the first free-free modes: ' + str(damping['order']))
Check(not np.any(damping['beyondAccurateRange']) and exu.diagnostics.warnings.counts.get('FEM.measuredModesBeyondAccurateRange', 0) == warnings0,
      'the measured modes within the accurate range, no warning')
#the rigid end faces of the RBE2 interfaces stiffen the higher modes of the coarse mesh
Check(np.max(np.abs(damping['frequencyDeviations'])) < 0.03, 'the free-free frequencies of the basis against the measured ones: '
      + str(damping['frequencyDeviations']))
#half the square of the residual in the full matrices estimates the relative frequency error of a free-free mode
estimatedErrors = damping['residuals'][0:nMeasured]**2/2
Check(np.max(np.abs(estimatedErrors/damping['frequencyDeviations'] - 1)) < 0.25, 'the frequency errors estimated from the '
      'residuals: ' + str(estimatedErrors) + ' against ' + str(damping['frequencyDeviations']))

def ReducedBody(dampingModes):
    mbs.Reset()
    cms = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
    cms.AddObjectFFRFreducedOrder(mbs, stiffnessProportionalDamping=betaRest, dampingRatios=damping['dampingRatios'],
                                  dampingModes=dampingModes)
    mbs.Assemble()
    return OscillatingEigenvalues(mbs)

values = ReducedBody('freeFree')
omegas = np.abs(values)
ratios = -values.real/omegas
Check(len(values) == nModes and np.max(np.abs(omegas/(2*np.pi)/damping['eigenFrequenciesHz'] - 1)) < 1e-6,
      'the eigenfrequencies of the reduced free body are the free-free ones: ' + str(omegas/(2*np.pi)))
Check(np.max(np.abs(ratios[0:nMeasured] - measuredZeta)) < 1e-6, 'the measured damping ratios: ' + str(ratios[0:nMeasured]))
Check(np.max(np.abs(ratios[nMeasured:] - betaRest*omegas[nMeasured:]/2)) < 1e-6, 'the Rayleigh ratios of the other modes: ' + str(ratios))
decayErrors = -values.real[0:nMeasured]/measuredDecay - 1
exu.Print('freeFreeDampingTest: decay rates of the reduced body against the full body, relative errors', decayErrors.round(5))
Check(np.max(np.abs(decayErrors - damping['frequencyDeviations'])) < 1e-5, 'the decay rates within the frequency errors: ' + str(decayErrors))

#the same ratios on the eigenmodes of the reduced matrices, those of the body held at its left end
values = ReducedBody('reduced')
reducedErrors = -values.real[0:nMeasured]/np.abs(values[0:nMeasured])/measuredZeta - 1
exu.Print('freeFreeDampingTest: damping ratios on the eigenmodes of the reduced matrices, relative errors', reducedErrors.round(4))
Check(np.max(np.abs(reducedErrors)) > 0.05, 'the eigenmodes of the reduced matrices are not the free-free modes: ' + str(reducedErrors))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) measured mode shapes at the nodes of one edge, in another order, the y-direction not measured at every other node;
#    the frequencies of the first two modes measured 12 percent off, so that the frequencies alone pair them wrongly
edge = [node for (node, p) in enumerate(fem.GetNodePositionsAsArray()) if p[0] < -b/2 + 1e-8 and p[1] < -h/2 + 1e-8]
full = FEMmodel()
full.CreateBlockMesh(size=[b, h, L], divisions=[1, 2, 8], elementType='Tet4', transformation=exu.HT(translation=[-b/2, -h/2, 0]))
full.ComputeMassAndStiffnessMatrices(steel)
full.ComputeEigenmodes(nMeasured, excludeRigidBodyModes=6, useSparseSolver=False)
rows = (3*np.array(edge)[:, None] + np.arange(3)).ravel()
shapes = full.modeBasis['matrix'][rows]
shapes[3*np.arange(0, len(edge), 2) + 1] = np.nan
permutation = [2, 0, 3, 1]
offHz = measuredHz*np.array([1.12, 0.88, 1., 1.])
byFrequency = PairModes(damping['eigenFrequenciesHz'], offHz[permutation])
paired = fem.ComputeFreeFreeDampingRatios(offHz[permutation], measuredZeta[permutation], measuredNodes=edge,
                                          measuredModes=shapes[:, permutation], verbose=not testIsActive)
Check(list(paired['order']) == permutation and np.min(paired['MAC']) > 0.9, 'paired by the MAC: ' + str(paired['order'])
      + ', MAC ' + str(paired['MAC']))
Check(paired['dampingRatios'][0:nMeasured] == list(measuredZeta), 'the measured damping ratios in the order of the free-free modes')
Check(list(byFrequency['order'][[1, 3]]) == [1, 0], 'the frequencies alone pair the first two modes wrongly: ' + str(byFrequency['order']))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) two eigenmodes in the basis: the free-free modes above their highest eigenfrequency are paired with a warning
fem.ComputeHurtyCraigBamptonModes([left, right], 2, computationMode=HCBstaticModeSelection.RBE2, useSparseSolver=False)
suppressWarnings = exu.config.suppressWarnings #the expected warning is counted, and printed only outside the test suite
exu.config.suppressWarnings = suppressWarnings or testIsActive
few = fem.ComputeFreeFreeDampingRatios(measuredHz, measuredZeta, verbose=not testIsActive)
exu.config.suppressWarnings = suppressWarnings
Check(list(few['beyondAccurateRange']) == [False, True, True, True] and few['accurateFrequencyHz'] < measuredHz[1],
      'the accurate range of two eigenmodes, up to ' + str(few['accurateFrequencyHz']) + ' Hz')
Check(exu.diagnostics.warnings.counts.get('FEM.measuredModesBeyondAccurateRange', 0) == warnings0 + 1, 'the warning beyond the accurate range')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) static modes only, of three interfaces: the accurate range is estimated from the residuals of the free-free modes,
#    up to the last of the lowest modes with an estimated frequency error of at most 5 percent
middle = fem.GetNodesInPlane([0, 0, L/2], [0, 0, 1])
fem.ComputeHurtyCraigBamptonModes([left, middle, right], 0, computationMode=HCBstaticModeSelection.RBE2, useSparseSolver=False)
exu.config.suppressWarnings = suppressWarnings or testIsActive
static = fem.ComputeFreeFreeDampingRatios(measuredHz, measuredZeta, verbose=not testIsActive)
exu.config.suppressWarnings = suppressWarnings
staticErrors = static['residuals']**2/2
Check(len(fem.eigenValues) == 0 and list(staticErrors[0:3] <= 0.05) == [True, True, False]
      and static['accurateFrequencyHz'] == static['eigenFrequenciesHz'][1],
      'the accurate range of the static modes, up to ' + str(static['accurateFrequencyHz']) + ' Hz, estimated errors '
      + str(staticErrors))
Check(list(static['beyondAccurateRange']) == [False, False, True, True]
      and exu.diagnostics.warnings.counts.get('FEM.measuredModesBeyondAccurateRange', 0) == warnings0 + 2,
      'the measured modes beyond the accurate range of the static modes: ' + str(static['beyondAccurateRange']))
#    a larger accuracyTolerance accepts larger estimated errors: here the lowest four modes, up to 26 percent
wide = fem.ComputeFreeFreeDampingRatios(measuredHz, measuredZeta, accuracyTolerance=0.27)
Check(wide['accurateFrequencyHz'] == wide['eigenFrequenciesHz'][3] and not np.any(wide['beyondAccurateRange'])
      and exu.diagnostics.warnings.counts.get('FEM.measuredModesBeyondAccurateRange', 0) == warnings0 + 2,
      'the accurate range with accuracyTolerance=0.27, up to ' + str(wide['accurateFrequencyHz']) + ' Hz')

firstFrequency = damping['eigenFrequenciesHz'][0]
exu.Print('freeFreeDampingTest: first free-free eigenfrequency of the reduced body (Hz):', firstFrequency)

u = 1e-3*firstFrequency + failed
exu.Print('solution of freeFreeDampingTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the dense eigenvalues of the free-free modes
