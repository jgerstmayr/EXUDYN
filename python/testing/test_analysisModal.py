#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The modal tools of exudyn.analysis.modal on small matrices with known results - the MAC of an
#           orthogonal, a permuted and a sign-flipped basis, TrackModes recovering the order, the effective masses of
#           a 3-mass chain (summing to the total mass for the complete basis), the check of the mass
#           orthogonality, the modal damping matrix whose modal projection is 2 zeta_i omega_i, the pairing of
#           measured with computed modes by frequency and by MAC; and the names of the
#           package exudyn.analysis, imported at their first use, against the __all__ of its modules.
#
# Usage:    pytest python/testing/test_analysisModal.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import importlib

import numpy as np
import pytest

pytest.importorskip('scipy')
import scipy.linalg                                                         # noqa: E402
import exudyn.analysis as analysis                                          # noqa: E402
from exudyn.analysis.modal import (ComputeMAC, ComputeModalMasses, CheckMassOrthogonality,  # noqa: E402
                                   ComputeModalDampingMatrix, TrackModes, PairModes)

#a chain of three masses on springs, fixed at one end
M = np.diag([1., 2., 3.])
K = np.array([[300., -100., 0.], [-100., 300., -200.], [0., -200., 200.]])
(eigenvalues, modes) = scipy.linalg.eigh(K, M)


def test_MAC():
    assert np.allclose(ComputeMAC(modes, massMatrix=M), np.eye(3))
    permuted = -2.*modes[:, [2, 0, 1]] #permuted, scaled and sign-flipped
    assert np.allclose(ComputeMAC(modes, permuted, massMatrix=M), np.eye(3)[:, [2, 0, 1]])
    complexModes = modes*np.exp(0.3j) #a complex scale does not change the MAC
    assert np.allclose(ComputeMAC(modes, complexModes, massMatrix=M), np.eye(3))
    with pytest.raises(ValueError):
        ComputeMAC(modes, np.zeros((4, 3)))


def test_TrackModes():
    permuted = -modes[:, [2, 0, 1]]
    result = TrackModes(modes, permuted, massMatrix=M)
    assert list(result['order']) == [1, 2, 0]
    assert np.allclose(result['MAC'], 1.) and result['unmatched'] == []
    #a mode that does not continue any previous one stays unmatched
    result = TrackModes(modes[:, :2], np.column_stack([modes[:, 1], modes[:, 2]]), massMatrix=M)
    assert list(result['order']) == [-1, 0] and result['unmatched'] == [1]


def test_ModalMasses():
    r = np.ones((3, 1)) #the translation of all masses
    result = ComputeModalMasses(M, modes, r)
    assert np.isclose(result['referenceMasses'][0], 6.)
    assert np.isclose(np.sum(result['effectiveMasses']), 6.)       #complete basis: the total mass
    assert np.isclose(result['effectiveMassRatios'][-1, 0], 1.)
    assert np.allclose(result['generalizedMasses'], 1.)             #eigh normalizes by the mass
    assert np.allclose(result['participationFactors'][:, 0], modes.T @ M @ r[:, 0])


def test_MassOrthogonality():
    assert CheckMassOrthogonality(M, modes)['orthogonal']
    skewed = modes.copy()
    skewed[:, 1] += 0.1*modes[:, 0]
    result = CheckMassOrthogonality(M, skewed)
    assert not result['orthogonal'] and result['pair'] == (0, 1)


def test_ModalDampingMatrix():
    zeta = [0.01, 0.02, 0.05]
    D = ComputeModalDampingMatrix(M, K, zeta)
    omegas = np.sqrt(eigenvalues)
    assert np.allclose(modes.T @ D @ modes, np.diag(2*np.array(zeta)*omegas))
    #the same with the modes and their frequencies given; only the given modes are damped
    D1 = ComputeModalDampingMatrix(M, K, 0.03, modes=modes[:, :1], eigenFrequenciesHz=omegas[:1]/(2*np.pi))
    assert np.allclose(modes.T @ D1 @ modes, np.diag([2*0.03*omegas[0], 0., 0.]))
    with pytest.raises(ValueError):
        ComputeModalDampingMatrix(M, K, [0.01, 0.02])


def test_RayleighDampingWithModalCorrection():
    (alpha, beta) = (0.5, 1e-3)
    omegas = np.sqrt(eigenvalues)
    rayleigh = alpha + beta*omegas**2 #the modal coefficients 2 zeta_R,i omega_i of the Rayleigh damping
    #the given modes get their ratio, a mode with None keeps the Rayleigh damping
    D = ComputeModalDampingMatrix(M, K, [0.01, None, 0.05], massProportionalDamping=alpha, stiffnessProportionalDamping=beta)
    assert np.allclose(modes.T @ D @ modes, np.diag([2*0.01*omegas[0], rayleigh[1], 2*0.05*omegas[2]]))
    #None: the Rayleigh damping only
    assert np.allclose(ComputeModalDampingMatrix(M, K, None, massProportionalDamping=alpha, stiffnessProportionalDamping=beta),
                       alpha*M + beta*K)
    #with fewer modes given, the others keep the Rayleigh damping
    D1 = ComputeModalDampingMatrix(M, K, 0.03, modes=modes[:, 1:2], massProportionalDamping=alpha, stiffnessProportionalDamping=beta)
    assert np.allclose(modes.T @ D1 @ modes, np.diag([rayleigh[0], 2*0.03*omegas[1], rayleigh[2]]))
    #a free chain: its rigid-body mode is not corrected and keeps alpha
    Kfree = np.array([[100., -100., 0.], [-100., 300., -200.], [0., -200., 200.]])
    (valuesFree, modesFree) = scipy.linalg.eigh(Kfree, M)
    Dfree = ComputeModalDampingMatrix(M, Kfree, 0.02, massProportionalDamping=alpha)
    expected = np.diag([alpha] + list(2*0.02*np.sqrt(valuesFree[1:])))
    assert np.allclose(modesFree.T @ Dfree @ modesFree, expected)


def test_PairModes():
    computedHz = np.sqrt(eigenvalues)/(2*np.pi)
    #by the frequency: the nearest, within the tolerance; a measured mode far from all stays unpaired
    measuredHz = [computedHz[2]*1.05, computedHz[0]*0.97, 3*computedHz[2]]
    result = PairModes(computedHz, measuredHz)
    assert list(result['order']) == [2, 0, -1] and result['unpaired'] == [1]
    assert np.allclose(result['frequencyDeviations'][:2], [1/1.05 - 1, 1/0.97 - 1]) and np.isnan(result['frequencyDeviations'][2])
    assert np.all(np.isnan(result['MAC']))
    #by the MAC: the shapes decide, also against the frequencies; a row with nan is left out
    measuredModes = -modes[:, [1, 0]]
    measuredModes[2, 1] = np.nan
    result = PairModes(computedHz, [computedHz[0], computedHz[1]], modes, measuredModes)
    assert list(result['order']) == [1, 0] and np.allclose(result['MAC'], 1.) and result['unpaired'] == [2]
    with pytest.raises(ValueError):
        PairModes(computedHz, measuredHz, modes=modes)


def test_PackageNames():
    #the names imported at their first use are those of the modules
    for (module, names) in analysis._scipyModules.items():
        assert names == importlib.import_module('exudyn.analysis.' + module).__all__
        for name in names:
            assert callable(getattr(analysis, name))
    assert set(analysis.__all__) >= set(analysis.nonlinear.__all__)
    with pytest.raises(AttributeError):
        getattr(analysis, 'NoSuchFunction')
