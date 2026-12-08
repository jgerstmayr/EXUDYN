#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The module linear of exudyn.analysis: the linear state-space model of an mbs, from loads (inputs) to
#           sensors or marker outputs (outputs), linearized at the initial state or at the static equilibrium, with the
#           constraints eliminated by their null space, in the coordinates or in the lowest modes; its frequency
#           response (transfer functions over the frequency, plotted by exudyn.plot.PlotFrequencyResponse) and the
#           response to stationary random inputs given by their power spectral densities (PSD), with the RMS values.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn
try:
    import scipy.linalg
except ImportError:
    raise ImportError('exudyn.analysis.linear needs SciPy, which is not installed: pip install scipy') from None
from exudyn.solver import _KinematicOutputChannels, _EvaluationSolver, _AtStaticEquilibrium

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ComputeLinearStateSpace', 'ComputeFrequencyResponse', 'ComputePSDResponse',
    ]


def _InputChannels(mbs, inputs, functionName):
    """the inputs as (load, key of its vector, the vector, name)"""
    channels = []
    for entry in inputs:
        if isinstance(entry, (int, np.integer)) or type(entry).__name__ == 'LoadIndex':
            entry = {'load': entry}
        if not isinstance(entry, dict) or 'load' not in entry or set(entry) - {'load', 'name'}:
            raise ValueError(functionName + ": an input is a load number or a dict with 'load' and optionally 'name', but received " + str(entry))
        load = entry['load']
        parameters = mbs.GetLoad(load)
        key = 'loadVector' if 'loadVector' in parameters else ('load' if 'load' in parameters else None)
        if key is None:
            raise ValueError(functionName + ': the input ' + str(load) + ' of type ' + str(parameters['loadType']) +
                             " has no parameter 'loadVector' or 'load'")
        value = parameters[key]
        if not np.any(np.atleast_1d(value)):
            raise ValueError(functionName + ': the input ' + str(load) + ' has a zero ' + key +
                             '; its vector gives the direction and the unit of the input')
        channels.append((load, key, value, entry.get('name', parameters['name'])))
    return channels

def _SetLoad(mbs, channel, factor):
    (load, key, value, name) = channel
    mbs.SetLoadParameter(load, key, factor*np.array(value) if key == 'loadVector' else factor*value)

def _OutputChannels(mbs, outputs, functionName):
    """the outputs as the channels of SolveKinematic and the derivative of each output"""
    (channels, derivatives) = ([], [])
    for output in outputs:
        derivative = 0
        if isinstance(output, dict) and 'derivative' in output:
            derivative = output['derivative']
            if derivative not in [0, 1, 2]:
                raise ValueError(functionName + ": 'derivative' must be 0, 1 or 2, but received " + str(derivative))
            output = {key: value for (key, value) in output.items() if key != 'derivative'}
        channels += _KinematicOutputChannels(mbs, [output], functionName)
        derivatives.append(derivative)
    return (channels, derivatives)

def _OutputValues(channels):
    return np.concatenate([np.atleast_1d(np.array(Value(), dtype=float)).flatten()[components]
                           for (Value, components, names, isVelocity) in channels])


def _Linearize(mbs, simulationSettings, inputChannels, outputChannels, singularValuesTolerance, relativeEpsilon):
    """M, K, D projected into the null space N of the constraints, B_z = N B_q and the output matrices C_p, C_v by
    central differences along the rows of N, at the initial state, which is the current one afterwards"""
    matrices = mbs.ComputeLinearizedSystem(simulationSettings, projectIntoConstraintNullspace=True,
                                           returnConstraintNullspace=True, singularValuesTolerance=singularValuesTolerance,
                                           autoAssemble=False)
    (M, K, D) = (np.asarray(matrices[0]), np.asarray(matrices[1]), np.asarray(matrices[2]))
    solver = _EvaluationSolver(mbs, simulationSettings)[0] #the current state is the initial one, set by ComputeLinearizedSystem
    n2 = solver.GetODE2size()
    N = np.asarray(matrices[4]) if len(matrices) > 3 else np.eye(n2)

    def RHS():
        solver.ComputeODE2RHS(mbs)
        return np.array(solver.GetSystemResidual())[:n2]
    f0 = RHS()
    columns = []
    for channel in inputChannels:
        _SetLoad(mbs, channel, 1.)
        columns.append(RHS() - f0)
        _SetLoad(mbs, channel, 0.)
    Bq = np.array(columns).T.reshape(n2, len(inputChannels))

    current = exudyn.ConfigurationType.Current
    q0 = np.array(mbs.systemData.GetODE2Coordinates(current))
    v0 = np.array(mbs.systemData.GetODE2Coordinates_t(current))
    nOut = len(_OutputValues(outputChannels))
    (Cp, Cv) = (np.zeros((nOut, len(N))), np.zeros((nOut, len(N))))
    try:
        for (C, x0, Set) in [(Cp, q0, lambda x: mbs.systemData.SetODE2Coordinates(x, current)),
                             (Cv, v0, lambda x: mbs.systemData.SetODE2Coordinates_t(x, current))]:
            h = relativeEpsilon*max(1., np.max(np.abs(x0), initial=0.))
            for k in range(len(N)):
                Set(x0 + h*N[k])
                plus = _OutputValues(outputChannels)
                Set(x0 - h*N[k])
                C[:, k] = (plus - _OutputValues(outputChannels))/(2*h)
            Set(x0)
    finally:
        mbs.systemData.SetODE2Coordinates(q0, current)
        mbs.systemData.SetODE2Coordinates_t(v0, current)
    return (M, K, D, N @ Bq, Cp, Cv, N, q0)


def ComputeLinearStateSpace(mbs, inputs, outputs, simulationSettings=None, computeAtStaticEquilibrium=False,
                            numberOfModes=0, modalDampingRatios=None, singularValuesTolerance=1e-12,
                            relativeEpsilon=1e-7, autoAssemble=True):
    """the linear state-space model x_t = A x + B u, y = C x + D u of mbs, from loads (inputs u) to sensors or marker
    outputs (outputs y), linearized at the initial state or at the static equilibrium: M_z z_tt + D_z z_t + K_z z = B_z u
    in the coordinates z of the null space N of the constraints, q = q0 + N^T z (N = I without constraints), and the
    states x = [z, z_t]; with numberOfModes > 0 the states are the amplitudes of the lowest undamped modes instead,
    mass-normalized. The basis N is not unique, but the transfer functions are. The inputs are loads whose vector
    ('loadVector', or 'load' of a LoadCoordinate) gives the direction and the unit of the input; they are zero at the
    linearization point - also in the static equilibrium - and restored afterwards; a load user function must be linear
    in the load vector it receives. The outputs are differentiated numerically by the coordinates and by the
    velocities; an output with 'derivative' 1 or 2 is its first or second time derivative in the linear model, which
    gives e.g. the acceleration of a position (with the feedthrough D of the inputs). Position-level constraints and
    ODE2 coordinates only, dense matrices; the initial state of mbs and its current state are restored

    Args:
        mbs: the MainSystem; it is assembled if needed (autoAssemble)
        inputs: a list of load numbers, or of dicts {'load': n, 'name': ...}; each is one input channel
        outputs: a list of sensor numbers, or of dicts with 'sensor', or with 'marker' and 'variableType' (an exu.OutputVariableType), and optionally 'components' (a list; all by default), 'derivative' (0, 1 or 2; 0 by default) and 'name'; each selected component is one output channel
        simulationSettings: the settings of mbs.ComputeLinearizedSystem and of the static solve; None: exu.SimulationSettings()
        computeAtStaticEquilibrium: if True, linearize at the static equilibrium of the loads (without the inputs), with the stiffness of all loads and of the reaction forces, as mbs.ComputeLinearizedSystem
        numberOfModes: 0: the states are the (projected) coordinates; m > 0: the m lowest undamped modes of K_z, M_z, mass-normalized
        modalDampingRatios: with numberOfModes > 0, one damping ratio for all modes or one per mode, replacing the projected damping matrix by diag(2 zeta_i omega_i); None: Phi^T D_z Phi
        singularValuesTolerance: the tolerance of the singular values of the constraint Jacobian, as in mbs.ComputeLinearizedSystem
        relativeEpsilon: the step of the central differences of the outputs, relative to the largest coordinate (at least 1)
        autoAssemble: if True and mbs.systemIsConsistent is False, mbs.Assemble() is called first

    Returns:
        :dict: the state-space matrices 'A', 'B', 'C', 'D'; the second-order form 'massMatrix', 'stiffnessMatrix', 'dampingMatrix', 'inputMatrix' (B_z) and 'outputMatrices' ([C_p, C_v], the outputs by the coordinates and the velocities, before the derivatives), projected or modal; 'outputDerivatives' (one per output channel); 'transformation' T with q = q0 + T x[:n] (N^T, or N^T Phi with modes); 'referenceCoordinates' q0, the ODE2 coordinates of the linearization point; 'inputNames', 'outputNames'; with modes 'eigenFrequenciesHz'

    Example:
        #a mass on a spring: from the force to the position and the acceleration of the mass
        stateSpace = ComputeLinearStateSpace(mbs, inputs=[lForce], outputs=[sPosition,
                                             {'sensor': sPosition, 'derivative': 2, 'name': 'acceleration'}])
        response = ComputeFrequencyResponse(stateSpace, frequenciesHz=np.linspace(0.1, 10, 200))
    """
    functionName = 'ComputeLinearStateSpace'
    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', functionName + ': mbs.systemIsConsistent=False, therefore calling mbs.Assemble(); to avoid this, set autoAssemble=False')
        mbs.Assemble()
    if numberOfModes < 0 or (numberOfModes == 0 and modalDampingRatios is not None):
        raise ValueError(functionName + ': numberOfModes must be 0 or positive, and modalDampingRatios needs numberOfModes > 0')
    settings = exudyn.SimulationSettings() if simulationSettings is None else simulationSettings
    inputChannels = _InputChannels(mbs, inputs, functionName)
    (outputChannels, channelDerivatives) = _OutputChannels(mbs, outputs, functionName)

    current = exudyn.ConfigurationType.Current
    (state, time) = (mbs.systemData.GetSystemState(current), mbs.systemData.GetTime(current))
    try:
        for channel in inputChannels:
            _SetLoad(mbs, channel, 0.)
        Linearize = lambda simulationSettings: _Linearize(mbs, simulationSettings, inputChannels, outputChannels,
                                                          singularValuesTolerance, relativeEpsilon)
        if computeAtStaticEquilibrium:
            (M, K, D, Bz, Cp, Cv, N, q0) = _AtStaticEquilibrium(mbs, settings, Linearize)
        else:
            (M, K, D, Bz, Cp, Cv, N, q0) = Linearize(settings)
    finally:
        for channel in inputChannels:
            _SetLoad(mbs, channel, 1.)
        mbs.systemData.SetSystemState(state, current)
        mbs.systemData.SetTime(time, current)

    transformation = N.T
    result = {}
    if numberOfModes > 0:
        nz = len(M)
        if numberOfModes > nz:
            raise ValueError(functionName + ': numberOfModes (' + str(numberOfModes) + ') is larger than the number of coordinates (' + str(nz) + ')')
        if np.max(np.abs(K - K.T), initial=0.) > 1e-8*np.max(np.abs(K), initial=0.):
            raise ValueError(functionName + ': the modes need a symmetric stiffness matrix; use numberOfModes=0')
        (values, Phi) = scipy.linalg.eigh(0.5*(K + K.T), M)
        (values, Phi) = (values[:numberOfModes], Phi[:, :numberOfModes])
        omegas = np.sqrt(np.maximum(values, 0.))
        if modalDampingRatios is None:
            D = Phi.T @ D @ Phi
        else:
            zeta = np.full(numberOfModes, float(modalDampingRatios)) if np.isscalar(modalDampingRatios) else np.asarray(modalDampingRatios, dtype=float)
            if len(zeta) != numberOfModes:
                raise ValueError(functionName + ': modalDampingRatios needs one value or one per mode (' + str(numberOfModes) + ')')
            D = np.diag(2*zeta*omegas)
        (M, K, Bz, Cp, Cv) = (np.eye(numberOfModes), np.diag(values), Phi.T @ Bz, Cp @ Phi, Cv @ Phi)
        transformation = transformation @ Phi
        result['eigenFrequenciesHz'] = omegas/(2*np.pi)

    n = len(M)
    try:
        (MinvK, MinvD, MinvB) = np.split(np.linalg.solve(M, np.hstack([K, D, Bz])), [n, 2*n], axis=1)
    except np.linalg.LinAlgError:
        raise ValueError(functionName + ': the mass matrix is singular (coordinates without mass); the state space needs a regular mass matrix') from None
    A = np.block([[np.zeros((n, n)), np.eye(n)], [-MinvK, -MinvD]])
    B = np.vstack([np.zeros((n, len(inputChannels))), MinvB])
    C0 = np.hstack([Cp, Cv])
    derivatives = np.concatenate([[d]*len(channel[1]) for (d, channel) in zip(channelDerivatives, outputChannels)]).astype(int)
    (C, Dfeed) = (C0.copy(), np.zeros((len(C0), len(inputChannels))))
    for (i, d) in enumerate(derivatives):
        if d == 2 and np.any(Cv[i] != 0):
            raise ValueError(functionName + ': the output ' + str(i) + ' depends on the velocities; its second derivative would need the derivative of the inputs')
        if d >= 1:
            (C[i], Dfeed[i]) = (C0[i] @ A, C0[i] @ B)
        if d == 2:
            (C[i], Dfeed[i]) = (C0[i] @ A @ A, C0[i] @ A @ B)
    result.update({'A': A, 'B': B, 'C': C, 'D': Dfeed,
                   'massMatrix': M, 'stiffnessMatrix': K, 'dampingMatrix': D, 'inputMatrix': Bz,
                   'outputMatrices': [Cp, Cv], 'outputDerivatives': derivatives,
                   'transformation': transformation, 'referenceCoordinates': q0,
                   'inputNames': [channel[3] for channel in inputChannels],
                   'outputNames': [name for channel in outputChannels for name in channel[2]]})
    return result


def ComputeFrequencyResponse(stateSpace, frequenciesHz):
    """the complex frequency response H(f) = C (j omega I - A)^-1 B + D, omega = 2 pi f, from the inputs to the outputs
    of a state-space model of ComputeLinearStateSpace; computed in its second-order form, one solve of
    (K - omega^2 M + j omega D) Z = B_z per frequency, the outputs (j omega)^d (C_p + j omega C_v) Z for the derivative d

    Args:
        stateSpace: the dict of ComputeLinearStateSpace
        frequenciesHz: the frequencies in Hz, a 1D array

    Returns:
        :dict: 'frequenciesHz' [nF], 'H' (complex, [nF, nOut, nIn]), 'magnitude' |H|, 'phaseDeg' (the phase in degrees, unwrapped along the frequency), 'inputNames', 'outputNames'

    Example:
        response = ComputeFrequencyResponse(stateSpace, np.linspace(0.1, 100, 1000))
        exudyn.plot.PlotFrequencyResponse(response)
    """
    frequenciesHz = np.atleast_1d(np.asarray(frequenciesHz, dtype=float))
    if frequenciesHz.ndim != 1:
        raise ValueError('ComputeFrequencyResponse: frequenciesHz must be a 1D array')
    (M, K, D, Bz) = (stateSpace['massMatrix'], stateSpace['stiffnessMatrix'], stateSpace['dampingMatrix'], stateSpace['inputMatrix'])
    (Cp, Cv) = stateSpace['outputMatrices']
    derivatives = np.asarray(stateSpace['outputDerivatives'])
    H = np.zeros((len(frequenciesHz), len(Cp), Bz.shape[1]), dtype=complex)
    for (i, f) in enumerate(frequenciesHz):
        s = 2j*np.pi*f
        try:
            Z = np.linalg.solve(K + s*D + s**2*M, Bz)
        except np.linalg.LinAlgError:
            raise ValueError('ComputeFrequencyResponse: the system is singular at ' + str(f) + ' Hz, e.g. a rigid body motion at 0 Hz') from None
        H[i] = (s**derivatives)[:, None]*((Cp + s*Cv) @ Z)
    phase = np.unwrap(np.angle(H), axis=0) if len(frequenciesHz) else np.angle(H)
    return {'frequenciesHz': frequenciesHz, 'H': H, 'magnitude': np.abs(H), 'phaseDeg': np.degrees(phase),
            'inputNames': list(stateSpace['inputNames']), 'outputNames': list(stateSpace['outputNames'])}


def ComputePSDResponse(frequencyResponse, inputPSD, frequencyRange=None):
    """the power spectral densities (PSD) of the outputs and their RMS values for stationary random inputs:
    S_yy(f) = H(f) S_uu(f) H(f)^H, the RMS value of an output sqrt(int S_yy,ii df) by the trapezoidal rule over the
    frequencies of the frequency response; all PSDs one-sided, in units^2/Hz

    Args:
        frequencyResponse: the dict of ComputeFrequencyResponse
        inputPSD: (a) an array [nF], the same PSD for every input, the inputs uncorrelated; (b) [nF, nIn], one PSD per input, uncorrelated; (c) [nF, nIn, nIn], the cross-spectral matrix of the inputs; (d) a function of the frequencies in Hz that returns one of (a)-(c)
        frequencyRange: [fMin, fMax] in Hz, the frequencies of the RMS integration; None: all frequencies

    Returns:
        :dict: 'frequenciesHz' [nF], 'Syy' (complex, [nF, nOut, nOut]), 'autoPSD' (the real PSD of each output, [nF, nOut]), 'rms' [nOut], 'outputNames'

    Example:
        #white noise of 1e-2 N^2/Hz on every input
        psd = ComputePSDResponse(response, inputPSD=np.full(len(response['frequenciesHz']), 1e-2))
        exu.Print('RMS:', psd['rms'])
    """
    frequencies = frequencyResponse['frequenciesHz']
    H = frequencyResponse['H']
    (nF, nOut, nIn) = H.shape
    S = inputPSD(frequencies) if callable(inputPSD) else inputPSD
    S = np.asarray(S)
    if S.shape == (nF,):
        S = S[:, None, None]*np.eye(nIn)[None, :, :]
    elif S.shape == (nF, nIn):
        S = S[:, :, None]*np.eye(nIn)[None, :, :]
    elif S.shape != (nF, nIn, nIn):
        raise ValueError('ComputePSDResponse: inputPSD must have the shape [nF], [nF, nIn] or [nF, nIn, nIn] with nF = ' +
                         str(nF) + ' and nIn = ' + str(nIn) + ', but has ' + str(S.shape))
    Syy = np.einsum('fij,fjk,flk->fil', H, S, H.conj())
    autoPSD = np.real(np.einsum('fii->fi', Syy))
    inRange = np.ones(nF, dtype=bool) if frequencyRange is None else (frequencies >= frequencyRange[0]) & (frequencies <= frequencyRange[1])
    Trapezoid = np.trapezoid if hasattr(np, 'trapezoid') else np.trapz #numpy < 2
    rms = np.sqrt(np.maximum(Trapezoid(autoPSD[inRange], frequencies[inRange], axis=0), 0.)) if np.sum(inRange) > 1 else np.zeros(nOut)
    return {'frequenciesHz': frequencies, 'Syy': Syy, 'autoPSD': autoPSD, 'rms': rms,
            'outputNames': list(frequencyResponse['outputNames'])}
