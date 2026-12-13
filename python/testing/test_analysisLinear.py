#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  exudyn.analysis.linear on a state space given as a dict, and exudyn.plot.PlotFrequencyResponse: the
#           frequency response of a diagonal (modal) second-order system against its analytic values, the outputs
#           with derivatives, the refused inputs of ComputePSDResponse and the Bode plot written to a file on Agg.
#           The state space of a model is tested by the test model linearStateSpaceTest.py.
#
# Usage:    pytest python/testing/test_analysisLinear.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

pytest.importorskip('scipy')
from exudyn.analysis.linear import ComputeFrequencyResponse, ComputePSDResponse     # noqa: E402

#two uncoupled oscillators, one input acting on both, the outputs: the first coordinate, the velocity of the second
#and the acceleration of the first
omegas = np.array([10., 40.])
zeta = np.array([0.02, 0.05])
stateSpace = {'massMatrix': np.eye(2), 'stiffnessMatrix': np.diag(omegas**2), 'dampingMatrix': np.diag(2*zeta*omegas),
              'inputMatrix': np.array([[1.], [2.]]),
              'outputMatrices': [np.array([[1., 0.], [0., 0.], [1., 0.]]), np.array([[0., 0.], [0., 1.], [0., 0.]])],
              'outputDerivatives': np.array([0, 0, 2]), 'inputNames': ['u'], 'outputNames': ['x0', 'v1', 'a0']}


def test_FrequencyResponse():
    f = np.array([0.5, 1.59, 6.4, 20.])
    s = 2j*np.pi*f
    G = [b/(omega**2 + 2*z*omega*s + s**2) for (b, omega, z) in zip([1., 2.], omegas, zeta)]
    result = ComputeFrequencyResponse(stateSpace, f)
    assert result['H'].shape == (4, 3, 1)
    assert np.allclose(result['H'][:, :, 0], np.array([G[0], s*G[1], s**2*G[0]]).T, rtol=1e-12, atol=0)
    assert np.allclose(result['magnitude'], np.abs(result['H']))
    assert result['outputNames'] == ['x0', 'v1', 'a0']


def test_PSDResponse():
    response = ComputeFrequencyResponse(stateSpace, np.linspace(0, 10, 101))
    psd = ComputePSDResponse(response, np.ones(101), frequencyRange=[2, 5])
    inRange = (response['frequenciesHz'] >= 2) & (response['frequenciesHz'] <= 5)
    expected = np.sqrt(np.trapezoid(response['magnitude'][inRange, :, 0]**2, response['frequenciesHz'][inRange], axis=0))
    assert np.allclose(psd['rms'], expected)
    with pytest.raises(ValueError):
        ComputePSDResponse(response, np.ones(100))


def test_PlotFrequencyResponse(tmp_path):
    matplotlib = pytest.importorskip('matplotlib')
    matplotlib.use('Agg')
    import exudyn.plot
    response = ComputeFrequencyResponse(stateSpace, np.linspace(0.1, 20, 200))
    fileName = str(tmp_path / 'bode.png')
    plt = exudyn.plot.PlotFrequencyResponse(response, outputIndex=[0, 2], dB=True, fileName=fileName, closeAll=True)
    figure = plt.gcf()
    assert len(figure.axes) == 2 and len(figure.axes[0].lines) == 2
    assert (tmp_path / 'bode.png').stat().st_size > 0
    plt.close('all')
    with pytest.raises(ValueError):
        exudyn.plot.PlotFrequencyResponse(response, outputIndex=[0, 1], inputIndex=[0, 0, 0])
