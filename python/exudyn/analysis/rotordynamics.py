#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The module rotordynamics of exudyn.analysis: the analyses of a rotor modelled in an mbs (rigid bodies, beams,
#           reduced flexible bodies, on joints, bearings or spring-dampers) over its speed - the Campbell diagram with
#           mode tracking and the whirl direction, the critical speeds where an eigenfrequency crosses an order line,
#           and the stability threshold of the steady rotation; each speed is linearized about the steady rotation by
#           mbs.ComputeLinearizedMotion, so the rotations of the rotor are given by nodes with Tait-Bryan angles
#           (RotationRxyz) or rotation vectors; the rotor models themselves are not part of the module.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn
try:
    import scipy.linalg                                                          # noqa: F401 - the check of the dependency
except ImportError:
    raise ImportError('exudyn.analysis.rotordynamics needs SciPy, which is not installed: pip install scipy') from None
from exudyn.analysis.modal import ComputeMAC, TrackModes

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ComputeCampbellDiagram', 'ComputeCriticalSpeeds', 'ComputeStabilityThreshold',
    ]


def _LinearizedMotion(mbs, SetSpeed, speed, simulationSettings, computeEigenvectors):
    """the eigenvalues (and eigenvectors) of mbs linearized about its steady rotation at speed"""
    SetSpeed(mbs, speed)
    return mbs.ComputeLinearizedMotion(simulationSettings=simulationSettings, computeEigenvectors=computeEigenvectors)


def _OscillatingModes(values, vectors, numberOfModes):
    """the eigenvalues with a positive imaginary part (one of each complex pair) and their vectors, the lowest
    numberOfModes by frequency"""
    scale = max(np.max(np.abs(values), initial=0.), 1e-300)
    keep = np.nonzero(values.imag > 1e-10*scale)[0]
    keep = keep[np.argsort(values.imag[keep], kind='stable')][:numberOfModes]
    return (values[keep], None if vectors is None else vectors[:, keep])


def _OrbitJacobian(mbs, marker, rotationAxis):
    """the derivatives of the position of marker in the two directions normal to rotationAxis by the ODE2
    coordinates, by central differences about the initial state"""
    current = exudyn.ConfigurationType.Current
    q0 = np.array(mbs.systemData.GetODE2Coordinates(exudyn.ConfigurationType.Initial))
    v0 = np.array(mbs.systemData.GetODE2Coordinates_t(exudyn.ConfigurationType.Initial))
    directions = [(rotationAxis + 1) % 3, (rotationAxis + 2) % 3]
    step = 1e-6
    J = np.zeros((2, len(q0)))
    try:
        for i in range(len(q0)):
            positions = []
            for sign in (1., -1.):
                q = q0.copy()
                q[i] += sign*step
                mbs.systemData.SetODE2Coordinates(q, configuration=current)
                positions.append(np.array(mbs.GetMarkerOutput(marker, exudyn.OutputVariableType.Position, configuration=current)))
            J[:, i] = (positions[0] - positions[1])[directions]/(2*step)
    finally:
        mbs.systemData.SetODE2Coordinates(q0, configuration=current)
        mbs.systemData.SetODE2Coordinates_t(v0, configuration=current)
    return J


def ComputeCampbellDiagram(mbs, SetSpeed, speeds, numberOfModes=10, trackModes=True, whirlOutput=None,
                           rotationAxis=2, simulationSettings=None):
    """the Campbell diagram of a rotor: the eigenfrequencies and damping ratios of the steadily rotating mbs over its
    speed, from mbs.ComputeLinearizedMotion at each speed (gyroscopic and circulatory terms included); the rotation
    angle of the rotor is a cyclic coordinate and left out, so the rotations are given by nodes with Tait-Bryan angles
    (RotationRxyz) or rotation vectors

    Args:
        mbs: the assembled MainSystem of the rotor; its initial state at a speed is the steady rotation
        SetSpeed: a function SetSpeed(mbs, speed) that sets the speed in rad/s: the initial angular velocities of the
            rotor and of everything that moves with it, e.g. by mbs.systemData.SetODE2Coordinates_t(...,
            configuration=exu.ConfigurationType.Initial), or by node parameters followed by mbs.Assemble(), and the
            values of user functions that depend on the speed
        speeds: the speeds in rad/s, a 1D array
        numberOfModes: the number of modes kept, the lowest by frequency (one of each complex pair, with a positive
            imaginary part)
        trackModes: if True, the modes at a speed are ordered by TrackModes of exudyn.analysis.modal to continue those of
            the previous speed, so that a column follows one mode where frequencies cross; if False, by frequency
        whirlOutput: None, or a marker on the axis of the rotor (e.g. of a disk): its orbit in the plane normal to the
            axis gives the whirl direction of each mode
        rotationAxis: the axis of the rotor in global coordinates, 0, 1 or 2; the whirl is forward if the orbit turns
            in the positive sense about it, as a rotor with a positive speed
        simulationSettings: the settings for the evaluation of the residuals; None: the default settings

    Returns:
        :dict: 'speeds' [nS]; 'eigenvalues' complex [nS, m]; 'frequenciesHz' [nS, m] = Im(lambda)/(2 pi);
            'dampingRatios' [nS, m] = -Re(lambda)/|lambda|; 'whirl' [nS, m], +1 forward, -1 backward, 0 not given or
            undecided; 'MAC' [nS, m], the MAC of each mode to its predecessor in the tracking (1 at the first speed);
            a mode that is not found at a speed has nan there

    Example:
        def SetSpeed(mbs, speed):
            v = mbs.systemData.GetODE2Coordinates_t(configuration=exu.ConfigurationType.Initial)
            v[5] = speed #the angular velocity about z of the disk node
            mbs.systemData.SetODE2Coordinates_t(v, configuration=exu.ConfigurationType.Initial)
        campbell = ComputeCampbellDiagram(mbs, SetSpeed, np.linspace(0, 1000, 21), numberOfModes=4, whirlOutput=mDisk)
        PlotCampbellDiagram(campbell)
    """
    if rotationAxis not in (0, 1, 2):
        raise ValueError('ComputeCampbellDiagram: rotationAxis must be 0, 1 or 2')
    speeds = np.asarray(speeds, dtype=float)
    if speeds.ndim != 1 or len(speeds) == 0:
        raise ValueError('ComputeCampbellDiagram: speeds must be a non-empty 1D array')
    if not mbs.systemIsConsistent:
        raise ValueError('ComputeCampbellDiagram: mbs is not assembled; call mbs.Assemble() first')

    initialState = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
    m = numberOfModes
    eigenvalues = np.full((len(speeds), m), np.nan + 1j*np.nan)
    whirl = np.zeros((len(speeds), m), dtype=int)
    MAC = np.full((len(speeds), m), np.nan)
    previous = None
    try:
        for (k, speed) in enumerate(speeds):
            [values, data] = _LinearizedMotion(mbs, SetSpeed, speed, simulationSettings, True)
            (values, vectors) = _OscillatingModes(values, data['eigenvectors'], m)
            order = np.arange(len(values))
            if trackModes and previous is not None and len(values):
                tracked = TrackModes(previous, vectors, minimumMAC=0.)['order']
                order = np.array([j for j in tracked if j >= 0] + [j for j in range(len(values)) if j not in set(tracked)])
            (values, vectors) = (values[order], vectors[:, order])
            n = len(values)
            eigenvalues[k, :n] = values
            for j in range(n): #the MAC of each mode to the mode of its column at the previous speed
                MAC[k, j] = 1. if previous is None else (ComputeMAC(previous[:, j], vectors[:, j])[0, 0]
                                                         if j < previous.shape[1] else np.nan)
            if whirlOutput is not None and n:
                J = _OrbitJacobian(mbs, whirlOutput, rotationAxis)
                orbit = J @ vectors #the complex amplitudes of the two directions normal to the axis
                sense = np.imag(np.conj(orbit[0])*orbit[1]) #negative for an orbit that turns positively
                size = np.sum(np.abs(orbit)**2, axis=0)
                decided = np.abs(sense) > 1e-6*np.maximum(size, 1e-300)
                whirl[k, :n] = np.where(decided, -np.sign(sense), 0).astype(int)
            previous = vectors if n else previous
    finally:
        mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)

    return {'speeds': speeds, 'eigenvalues': eigenvalues,
            'frequenciesHz': np.abs(eigenvalues.imag)/(2*np.pi),
            'dampingRatios': -eigenvalues.real/np.abs(eigenvalues),
            'whirl': whirl, 'MAC': MAC}


def ComputeCriticalSpeeds(campbellDiagram, orders=(1,), whirl='forward'):
    """the critical speeds of a Campbell diagram: the speeds at which an eigenfrequency crosses an order line
    f = order*speed/(2 pi), by linear interpolation between the speeds of the diagram

    Args:
        campbellDiagram: the dict of ComputeCampbellDiagram
        orders: the orders of the excitation, e.g. [1] for the unbalance, [1, 2] for a misalignment
        whirl: 'forward', 'backward' or 'all': the modes whose whirl is taken; the unbalance excites the forward whirl
            of order 1; modes without a whirl (no whirlOutput) count for 'all' only

    Returns:
        :dict: one entry per crossing, ordered by speed: 'speeds' (rad/s), 'frequenciesHz', 'modeIndices' (the column
            of the diagram) and 'orders'
    """
    if whirl not in ('forward', 'backward', 'all'):
        raise ValueError("ComputeCriticalSpeeds: whirl must be 'forward', 'backward' or 'all'")
    speeds = campbellDiagram['speeds']
    frequencies = campbellDiagram['frequenciesHz']
    whirls = campbellDiagram['whirl']
    wanted = {'forward': 1, 'backward': -1}.get(whirl)
    found = []
    for order in orders:
        line = order*speeds/(2*np.pi)
        for i in range(frequencies.shape[1]):
            d = frequencies[:, i] - line
            for k in range(len(speeds) - 1):
                if np.isnan(d[k]) or np.isnan(d[k+1]) or d[k]*d[k+1] > 0 or (d[k] == 0 and k > 0):
                    continue
                if wanted is not None and not (whirls[k, i] == wanted or whirls[k+1, i] == wanted):
                    continue
                s = 0. if d[k] == d[k+1] else d[k]/(d[k] - d[k+1])
                speed = speeds[k] + s*(speeds[k+1] - speeds[k])
                found.append((speed, order*speed/(2*np.pi), i, order))
    found.sort()
    return {'speeds': np.array([f[0] for f in found]), 'frequenciesHz': np.array([f[1] for f in found]),
            'modeIndices': np.array([f[2] for f in found], dtype=int), 'orders': np.array([f[3] for f in found])}


def ComputeStabilityThreshold(mbs, SetSpeed, speedStart, speedEnd, numberOfSteps=20, tolerance=1e-6,
                              simulationSettings=None):
    """the lowest speed between speedStart and speedEnd at which the steady rotation of a rotor becomes unstable, e.g.
    by internal (rotating) damping or by the cross-coupled stiffness of fluid bearings: the largest real part of the
    eigenvalues of mbs.ComputeLinearizedMotion is scanned over numberOfSteps speeds, and its first change of sign is
    refined by the secant method; there a complex pair crosses the imaginary axis (a Hopf bifurcation)

    Args:
        mbs: the assembled MainSystem of the rotor, as in ComputeCampbellDiagram
        SetSpeed: the function SetSpeed(mbs, speed) of ComputeCampbellDiagram
        speedStart: the speed in rad/s where the scan starts, usually a stable one
        speedEnd: the speed in rad/s where it ends
        numberOfSteps: the number of intervals of the scan
        tolerance: the tolerance of the threshold, relative to the speed
        simulationSettings: the settings for the evaluation of the residuals; None: the default settings

    Returns:
        :dict: 'speed' the threshold in rad/s, None if the largest real part does not change its sign in the range;
            'frequencyHz' and 'eigenvalue' of the pair that crosses there; 'scan' a dict of the 'speeds' and the
            'maxRealPart' of the scan

    Example:
        threshold = ComputeStabilityThreshold(mbs, SetSpeed, 0, 2000)
        print('unstable above', threshold['speed'], 'rad/s')
    """
    if not mbs.systemIsConsistent:
        raise ValueError('ComputeStabilityThreshold: mbs is not assembled; call mbs.Assemble() first')
    if numberOfSteps < 1:
        raise ValueError('ComputeStabilityThreshold: numberOfSteps must be at least 1')
    initialState = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)

    def LargestRealPart(speed):
        [values, _] = _LinearizedMotion(mbs, SetSpeed, speed, simulationSettings, False)
        if len(values) == 0:
            raise ValueError('ComputeStabilityThreshold: the linearized motion has no eigenvalues')
        i = int(np.argmax(values.real))
        return (values.real[i], values[i])

    speeds = np.linspace(speedStart, speedEnd, numberOfSteps + 1)
    result = {'speed': None, 'frequencyHz': None, 'eigenvalue': None}
    try:
        maxRealPart = []
        for speed in speeds:
            maxRealPart.append(LargestRealPart(speed)[0])
            k = len(maxRealPart) - 1
            if k > 0 and maxRealPart[k-1] < 0 <= maxRealPart[k]:
                (a, fa, b, fb) = (speeds[k-1], maxRealPart[k-1], speed, maxRealPart[k])
                for _ in range(100): #the secant method, kept in the bracket [a, b] (Illinois)
                    c = b - fb*(b - a)/(fb - fa)
                    (fc, value) = LargestRealPart(c)
                    if fc < 0:
                        (a, fa) = (c, fc)
                        fb *= 0.5
                    else:
                        (b, fb) = (c, fc)
                        fa *= 0.5
                    if abs(b - a) <= tolerance*max(abs(c), 1e-300):
                        break
                result = {'speed': c, 'frequencyHz': abs(value.imag)/(2*np.pi), 'eigenvalue': value}
                break
    finally:
        mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)
    result['scan'] = {'speeds': speeds[:len(maxRealPart)], 'maxRealPart': np.array(maxRealPart)}
    return result
