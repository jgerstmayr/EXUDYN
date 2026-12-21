#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The module rotordynamics of exudyn.analysis: the analyses of a rotor modelled in an mbs (rigid bodies, beams,
#           reduced flexible bodies, on joints, bearings or spring-dampers) over its speed - the Campbell diagram with
#           mode tracking and the whirl direction, the critical speeds where an eigenfrequency crosses an order line,
#           the stability threshold of the steady rotation, and the unbalance response by harmonic balance, also of
#           nonlinear rotors, and the steady motion of a rotor deformed by its centrifugal loads; for the first three each
#           speed is linearized about the steady rotation by
#           mbs.ComputeLinearizedMotion, so the rotations of the rotor are given by nodes with Tait-Bryan angles
#           (RotationRxyz) or rotation vectors; the rotor models themselves are not part of the module.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform
try:
    import scipy.linalg                                                          # noqa: F401 - the check of the dependency
except ImportError:
    raise ImportError('exudyn.analysis.rotordynamics needs SciPy, which is not installed: pip install scipy') from None
from exudyn.analysis.modal import ComputeMAC, TrackModes

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ComputeSteadyMotion', 'ComputeCampbellDiagram', 'ComputeCampbellDiagramFromMatrices', 'ComputeCriticalSpeeds', 'ComputeStabilityThreshold',
    'ComputeUnbalanceResponse',
    ]


def ComputeSteadyMotion(mbs, tolerance=1e-10, maxIterations=20, simulationSettings=None):
    """the steady motion of mbs near its initial state: the coordinates at which the accelerations vanish with the
    initial velocities kept, e.g. a spinning flexible rotor deformed by its centrifugal loads, whose undeformed state
    is no steady motion; by Newton on the matrices of mbs.ComputeLinearizedMotion, with the cyclic coordinates (the
    angle of rotation) unchanged; the initial coordinates of mbs are set to the steady motion

    Args:
        mbs: the assembled MainSystem; its initial coordinates are the first guess, its initial velocities the motion,
            e.g. the angular velocity of a rotor
        tolerance: Newton converged if the step is below tolerance times the largest coordinate (1 at least)
        maxIterations: the most Newton steps; ValueError if not converged
        simulationSettings: the settings for the evaluation of the residuals; None: the default settings

    Returns:
        :dict: 'coordinates', the ODE2 coordinates of the steady motion (also the initial coordinates of mbs now);
            'iterations'; 'residuals', the largest residual of the accelerations and of the constraints at the start
            of each step (the first one that of the initial state)

    Example:
        SetSpeed(mbs, 2000.)                 #the angular velocity of the rotor, in the initial velocities
        ComputeSteadyMotion(mbs)             #the rotor deformed by its centrifugal loads
        [values, data] = mbs.ComputeLinearizedMotion() #linearized about the steady motion
    """
    from exudyn.solver import _LinearizedMotionMatrices, _CyclicDirections
    if not mbs.systemIsConsistent:
        raise ValueError('ComputeSteadyMotion: mbs is not assembled; call mbs.Assemble() first')
    initial = exudyn.ConfigurationType.Initial
    q = np.array(mbs.systemData.GetODE2Coordinates(initial))
    residuals = []
    for iteration in range(1, maxIterations + 1):
        (data, F0) = _LinearizedMotionMatrices(mbs, simulationSettings, 1e-6)
        (K, CT, Gq) = (data['K'], data['CT'], data['Gq'])
        (n, m) = (K.shape[0], CT.shape[1])
        S = _CyclicDirections(K, CT, Gq, 1e-8)
        T = scipy.linalg.null_space(S.T) if S.shape[1] else np.eye(n) #the coordinates that change
        #K dq + C^T dlambda = F - C^T lambda0, Gq dq = -g; in the coordinates dq = T y
        A = np.block([[K @ T, CT], [Gq @ T, np.zeros((m, m))]])
        b = np.concatenate([data['residual'], -data['constraintValues']])
        x = np.linalg.lstsq(A, b, rcond=None)[0]
        dq = T @ x[:T.shape[1]]
        residuals.append(max(data['steadyResidual'], data['constraintResidual']))
        q = q + dq
        mbs.systemData.SetODE2Coordinates(q, configuration=initial)
        if cMath.norm(dq) <= tolerance*max(1., cMath.norm(q)):
            return {'coordinates': q, 'iterations': iteration, 'residuals': residuals}
    raise ValueError('ComputeSteadyMotion: no steady motion found in ' + str(maxIterations) + ' Newton steps (last step '
                     + str(cMath.norm(dq)) + '); a closer initial state or a smaller speed')


def _LinearizedMotion(mbs, SetSpeed, speed, simulationSettings, computeEigenvectors, steadyMotion=False):
    """the eigenvalues (and eigenvectors) of mbs linearized about its steady rotation at speed; with steadyMotion
    the coordinates of the steady motion first"""
    SetSpeed(mbs, speed)
    if steadyMotion:
        ComputeSteadyMotion(mbs, simulationSettings=simulationSettings)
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


def _ReducedBodyHarmonics(mbs, objectNumber, rotationAxis):
    """Harmonics(vectors): the circumferential harmonics and turning senses of the mesh displacements Psi zeta of the
    ObjectFFRFreducedOrder objectNumber in the modes, the columns of vectors of the ODE2 coordinates of mbs"""
    where = 'ComputeCampbellDiagram(rotatingFrameBody=' + str(objectNumber) + ')'
    try:
        item = mbs.GetObject(objectNumber)
    except Exception:
        raise ValueError(where + ': no object of this number') from None
    if item['objectType'] != 'FFRFreducedOrder':
        raise ValueError(where + ': needs an ObjectFFRFreducedOrder, not Object' + item['objectType'])
    Psi = np.asarray(item['modeBasis'], dtype=float)
    positions = np.asarray(item['referencePositions'], dtype=float)
    iModal = mbs.GetNodeODE2Index(item['nodeNumbers'][1])
    _CircumferentialHarmonics(positions, np.zeros(Psi.shape[0]), rotationAxis, 3, where) #a mesh of revolution
    def Harmonics(vectors):
        return _CircumferentialHarmonics(positions, Psi @ vectors[iModal:iModal + Psi.shape[1]], rotationAxis, 3, where)
    return Harmonics


def ComputeCampbellDiagram(mbs, SetSpeed, speeds, numberOfModes=10, trackModes=True, whirlOutput=None,
                           rotationAxis=2, simulationSettings=None, steadyMotion=False, rotatingFrameBody=None):
    """the Campbell diagram of a rotor: the eigenfrequencies and damping ratios of the steadily rotating mbs over its
    speed, from mbs.ComputeLinearizedMotion at each speed (gyroscopic and circulatory terms included); the rotation
    angle of the rotor is a cyclic coordinate and left out, so the rotations are given by nodes with Tait-Bryan angles
    (RotationRxyz) or rotation vectors; a reduced flexible body whose frame turns with the rotor has the frequencies
    of the turning frame, which rotatingFrameBody maps to the fixed frame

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
        steadyMotion: if True, each speed is linearized about the steady motion of ComputeSteadyMotion, the rotor
            deformed by its centrifugal loads (from the state of the previous speed), e.g. for a spinning reduced
            flexible body, whose undeformed state is no steady motion; if False, about the initial state
        rotatingFrameBody: None, or the object number of an ObjectFFRFreducedOrder of a mesh of revolution about
            rotationAxis (e.g. of FEMmodel.CreateRotorMesh), whose frame turns with the speed about that axis and is
            held otherwise, so that the system is constant in time: the frequencies of the fixed frame instead of those
            of the turning frame - each mode, of the circumferential harmonic n and the turning sense s of its mesh
            displacements (FEMmodel.GetCircumferentialHarmonics), at |f + s n speed/(2 pi)| - with the whirl in the fixed
            frame and the entry 'harmonics'; the mesh axis is rotationAxis of the body frame, through its origin; not
            together with whirlOutput

    Returns:
        :dict: 'speeds' [nS]; 'eigenvalues' complex [nS, m]; 'frequenciesHz' [nS, m] = Im(lambda)/(2 pi);
            'dampingRatios' [nS, m] = -Re(lambda)/|lambda|; 'whirl' [nS, m], +1 forward, -1 backward, 0 not given or
            undecided (and for n = 0); 'MAC' [nS, m], the MAC of each mode to its predecessor in the tracking (1 at the
            first speed); with rotatingFrameBody 'harmonics' [nS, m], the circumferential harmonic n of each mode;
            a mode that is not found at a speed has nan there (harmonic -1)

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
    if rotatingFrameBody is not None and whirlOutput is not None:
        raise ValueError('ComputeCampbellDiagram: rotatingFrameBody gives the whirl in the fixed frame; whirlOutput must be None')

    initialState = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
    def Modes(speed):
        [values, data] = _LinearizedMotion(mbs, SetSpeed, speed, simulationSettings, True, steadyMotion)
        return _OscillatingModes(values, data['eigenvectors'], numberOfModes)
    if rotatingFrameBody is not None:
        Harmonics = _ReducedBodyHarmonics(mbs, rotatingFrameBody, rotationAxis)
        def RotatingModes(speed): #all of them: the order changes in the fixed frame
            [values, data] = _LinearizedMotion(mbs, SetSpeed, speed, simulationSettings, True, steadyMotion)
            return _OscillatingModes(values, data['eigenvectors'], len(values))
        Modes = _FixedFrameModes(RotatingModes, Harmonics, numberOfModes)
    def Orbit(vectors): #the complex amplitudes of the two directions normal to the axis
        orbit = _OrbitJacobian(mbs, whirlOutput, rotationAxis) @ vectors
        return (np.imag(np.conj(orbit[0])*orbit[1]), np.sum(np.abs(orbit)**2, axis=0))
    try:
        result = _CampbellDiagram(speeds, Modes, numberOfModes, trackModes, None if whirlOutput is None else Orbit)
    finally:
        mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)
    return result


def _CampbellDiagram(speeds, Modes, numberOfModes, trackModes, Orbit):
    """the dict of a Campbell diagram from Modes(speed), the oscillating eigenvalues and their vectors at a speed,
    tracked between the speeds; Modes may return a third item, a dict of 'whirl' and 'harmonics' per mode (of
    _FixedFrameModes), which gives the whirl and the entry 'harmonics'; Orbit(vectors): None, or (sense, size) of the
    modes, the sense Im(conj(x) y) of the amplitudes x, y normal to the axis negative for an orbit that turns positively"""
    m = numberOfModes
    eigenvalues = np.full((len(speeds), m), np.nan + 1j*np.nan)
    whirl = np.zeros((len(speeds), m), dtype=int)
    harmonics = None
    MAC = np.full((len(speeds), m), np.nan)
    previous = None
    for (k, speed) in enumerate(speeds):
        (values, vectors, *perMode) = Modes(speed)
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
        if perMode:
            if harmonics is None:
                harmonics = np.full((len(speeds), m), -1, dtype=int)
            whirl[k, :n] = perMode[0]['whirl'][order]
            harmonics[k, :n] = perMode[0]['harmonics'][order]
        elif Orbit is not None and n:
            (sense, size) = Orbit(vectors)
            decided = np.abs(sense) > 1e-6*np.maximum(size, 1e-300)
            whirl[k, :n] = np.where(decided, -np.sign(sense), 0).astype(int)
        previous = vectors if n else previous
    diagram = {'speeds': speeds, 'eigenvalues': eigenvalues,
               'frequenciesHz': np.abs(eigenvalues.imag)/(2*np.pi),
               'dampingRatios': -eigenvalues.real/np.abs(eigenvalues),
               'whirl': whirl, 'MAC': MAC}
    if harmonics is not None:
        diagram['harmonics'] = harmonics
    return diagram


def _CircumferentialHarmonics(positions, displacements, rotationAxis, maxHarmonic, where):
    """the circumferential harmonic n and the turning sense s of the modes of a mesh of revolution, the columns of
    displacements (3 rows per node), about the axis rotationAxis through the origin of the node positions; see
    FEMmodel.GetCircumferentialHarmonics; where: the name of the calling function in the errors"""
    X = np.array(positions, dtype=float).reshape((-1, 3))
    U = np.asarray(displacements)
    if U.ndim == 1:
        U = U.reshape((-1, 1))
    if rotationAxis not in (0, 1, 2) or U.shape[0] != 3*len(X):
        raise ValueError(where + ': displacements need 3 rows per node, rotationAxis 0, 1 or 2')
    (i1, i2) = ((rotationAxis + 1) % 3, (rotationAxis + 2) % 3)
    size = max(np.max(np.abs(X)), 1e-300)
    (radius, theta) = (np.sqrt(X[:, i1]**2 + X[:, i2]**2), cMath.atan2(X[:, i2], X[:, i1]))
    onRing = radius > 1e-9*size #the nodes off the axis, on the rings (r, axial position) of the revolved mesh
    ring = np.unique(np.round(np.c_[radius, X[:, rotationAxis]][onRing]/size, 9), axis=0, return_inverse=True)[1].ravel()
    #the largest ring decides: on a smaller one the higher harmonics alias, with less weight in the sums
    kMax = min(maxHarmonic, (np.max(np.bincount(ring)) - 1)//2) if len(ring) else 0
    if kMax < 1:
        raise ValueError(where + ': the mesh is no mesh of revolution about the axis: it needs rings of at least 3 '
                         'nodes about it')
    (cosT, sinT) = (cMath.cos(theta[onRing]), cMath.sin(theta[onRing]))
    kTheta = np.outer(np.arange(-kMax, kMax + 1), theta[onRing])
    phase = cMath.cos(kTheta) - 1j*cMath.sin(kTheta) #exp(-i k theta)
    (n, s) = ([], [])
    for u in U.T:
        u = u.reshape((-1, 3))[onRing]
        energy = np.zeros(len(phase))
        for c in (cosT*u[:, i1] + sinT*u[:, i2], -sinT*u[:, i1] + cosT*u[:, i2], u[:, rotationAxis]):
            for (j, p) in enumerate(phase):
                energy[j] += np.sum(np.abs(np.bincount(ring, (c*p).real) + 1j*np.bincount(ring, (c*p).imag))**2)
        k = int(np.argmax(energy)) - kMax
        (n, s) = (n + [abs(k)], s + [-int(np.sign(k))])
    return (np.array(n, dtype=int), np.array(s, dtype=int))


def _FixedFrameModes(RotatingModes, Harmonics, numberOfModes):
    """Modes(speed) of the fixed frame from RotatingModes(speed), the oscillating modes of a frame turning with the
    speed: a mode of the circumferential harmonic n and the turning sense s of Harmonics(vectors) at |omega + s n speed|,
    the lowest numberOfModes, with the whirl in the fixed frame (0 for n = 0) and n per mode"""
    def Modes(speed):
        (values, vectors) = RotatingModes(speed)
        (n, s) = Harmonics(vectors)
        signed = values.imag + s*n*speed
        omega = np.abs(signed)
        #a rigid translation normal to the axis turns at the speed: zero in the fixed frame
        keep = np.nonzero(omega > 1e-6*np.max(np.abs(values.imag), initial=1.))[0]
        keep = keep[np.argsort(omega[keep], kind='stable')][:numberOfModes]
        whirl = np.where(n == 0, 0, s*np.sign(signed)).astype(int)
        return (values.real[keep] + 1j*omega[keep], vectors[:, keep], {'whirl': whirl[keep], 'harmonics': n[keep]})
    return Modes


def _MatrixModes(massMatrix, stiffnessMatrix, gyroscopicMatrix, numberOfModes, dampingMatrix=None,
                 speedSquaredStiffnessMatrix=None, useSparseSolver=False, nodalFrequency=None,
                 speedPowerStiffnessMatrices=()):
    """Modes(speed): the oscillating eigenvalues and their vectors (the displacements) of
    M q'' + (D + Omega G) q' + (K + Omega^2 K2 + Omega^4 K4 + Omega^6 K6 + ...) q = 0, [K4, K6, ...] the
    speedPowerStiffnessMatrices, the lowest numberOfModes, without the zeros of rigid body motions;
    nodalFrequency, the scale of these zeros, is that of the matrices if None; matrices projected on a basis pass the
    one of the mesh, whose round-off they carry"""
    from scipy import sparse
    (M, K, G) = (sparse.csr_matrix(massMatrix), sparse.csr_matrix(stiffnessMatrix), sparse.csr_matrix(gyroscopicMatrix))
    D = sparse.csr_matrix(M.shape) if dampingMatrix is None else sparse.csr_matrix(dampingMatrix)
    K2 = None if speedSquaredStiffnessMatrix is None else sparse.csr_matrix(speedSquaredStiffnessMatrix)
    higher = [sparse.csr_matrix(A) for A in speedPowerStiffnessMatrices]
    n = M.shape[0]
    #the frequency of a node: the scale of the shift of shift-invert and of the zero eigenvalues of rigid body motions
    nodal = np.sqrt(np.max(np.abs(K.diagonal()))/np.max(np.abs(M.diagonal())))
    zeroScale = nodal if nodalFrequency is None else nodalFrequency
    Mfactor = None if useSparseSolver else scipy.linalg.cho_factor(M.toarray())

    def Modes(speed): #the first-order system E x' = A x, x = [q, q']
        Ks = K if K2 is None else K + speed**2*K2
        for (k, A) in enumerate(higher):
            Ks = Ks + speed**(2*k + 4)*A
        Dt = D + speed*G
        if useSparseSolver:
            from scipy.sparse.linalg import eigs, splu, LinearOperator
            from exudyn.advancedUtilities import _ArpackStartVector
            k = min(2*numberOfModes + 12, 2*n - 2) #with the zeros of up to 6 rigid body motions
            #shift-invert on the negative real axis: a free system is singular at 0, its eigenvalues i omega keep their
            #order of distance to a real shift; (A - sigma E) x = E y of x = [q, q'] needs only the n x n factorization
            #of the quadratic pencil P = Ks + sigma Dt + sigma^2 M: q = -P^-1 (M y2 + (Dt + sigma M) y1), q' = y1 + sigma q
            sigma = -1e-3*nodal
            factorization = splu(sparse.csc_matrix(Ks + sigma*Dt + sigma**2*M))
            Ds = sparse.csr_matrix(Dt + sigma*M)
            def ShiftInvert(y):
                q = -factorization.solve(M @ y[n:] + Ds @ y[:n])
                return np.concatenate([q, y[:n] + sigma*q])
            operator = LinearOperator((2*n, 2*n), matvec=ShiftInvert, dtype=float)
            #a Lanczos basis well above k: the Jordan block of a free rotation at standstill needs thousands of
            #iterations with the default 2k + 1
            [mu, vectors] = eigs(operator, k=k, ncv=min(2*k + 20, 2*n), v0=_ArpackStartVector(2*n))
            values = sigma + 1/mu
        else:
            #the standard problem of E^-1 A, E = diag(I, M): faster than the generalized one
            MinvA = sparse.bmat([[None, sparse.identity(n)], [-Ks, -Dt]]).toarray()
            MinvA[n:] = scipy.linalg.cho_solve(Mfactor, MinvA[n:])
            [values, vectors] = scipy.linalg.eig(MinvA)
        keep = np.isfinite(values)
        (values, q) = (values[keep], vectors[:n, keep])
        #each eigenvalue refined as the root next to it of the quadratic Rayleigh quotient of its vector,
        #lambda^2 q^H M q + lambda q^H Dt q + q^H K q = 0: the Jordan blocks of rigid body motions leave their zero
        #eigenvalues at 1e-7 of the nodal frequency, the quotient at 1e-8, below the zeros left out
        (mq, dq, kq) = [np.sum(np.conj(q)*(X @ q), axis=0) for X in (M, Dt, Ks)]
        root = np.sqrt(dq**2 - 4*mq*kq + 0j)
        roots = np.array([(-dq + root)/(2*mq), (-dq - root)/(2*mq)])
        values = roots[np.argmin(np.abs(roots - values), axis=0), np.arange(len(values))]
        keep = np.abs(values) > 1e-7*zeroScale
        return _OscillatingModes(values[keep], q[:, keep], numberOfModes)
    return Modes


def ComputeCampbellDiagramFromMatrices(massMatrix, stiffnessMatrix, gyroscopicMatrix, speeds, numberOfModes=10,
                                       trackModes=True, dampingMatrix=None, whirlCoordinates=None, useSparseSolver=False,
                                       speedSquaredStiffnessMatrix=None):
    """the Campbell diagram of the linear system M q'' + (D + Omega G) q' + (K + Omega^2 K2) q = 0 over the speed
    Omega, e.g. of the mesh of a FEMmodel with its gyroscopic matrix (FEMmodel.ComputeCampbellDiagram calls it); the
    modes are those of the state space, tracked between the speeds as in ComputeCampbellDiagram; the zero eigenvalues
    of rigid body motions are left out

    Args:
        massMatrix: M, n x n, dense or SciPy sparse
        stiffnessMatrix: K, n x n, dense or SciPy sparse
        gyroscopicMatrix: G, n x n, dense or SciPy sparse
        speeds: the speeds Omega in rad/s, a 1D array
        numberOfModes: the number of modes kept, the lowest by frequency (one of each complex pair)
        trackModes: if True, the columns follow the modes by TrackModes between the speeds; if False, by frequency
        dampingMatrix: D, n x n, or None
        whirlCoordinates: None, or two index arrays of the coordinates along the two directions normal to the axis
            (e.g. x and y of all nodes): the whirl of each mode from the sum of their orbits
        useSparseSolver: if True, for large systems, scipy.sparse.linalg.eigs by shift-invert of the first-order
            system with one sparse LU factorization of the n x n quadratic pencil per speed (from a fixed start vector);
            it finds the eigenvalues next to a small negative real shift, so a strongly overdamped mode of a small
            imaginary part may be missing; if False, the dense eigenvalue problem
        speedSquaredStiffnessMatrix: K2, n x n, or None: the stiffness that grows with the square of the speed, e.g.
            the spin softening -M_perp of a rotating frame

    Returns:
        :dict: as ComputeCampbellDiagram: 'speeds', 'eigenvalues', 'frequenciesHz', 'dampingRatios', 'whirl', 'MAC'
    """
    speeds = np.asarray(speeds, dtype=float)
    if speeds.ndim != 1 or len(speeds) == 0:
        raise ValueError('ComputeCampbellDiagramFromMatrices: speeds must be a non-empty 1D array')
    Modes = _MatrixModes(massMatrix, stiffnessMatrix, gyroscopicMatrix, numberOfModes, dampingMatrix,
                         speedSquaredStiffnessMatrix, useSparseSolver)
    Orbit = None
    if whirlCoordinates is not None: #the orbits of many points: the sums of the sense and of the size over them
        (i1, i2) = (np.asarray(whirlCoordinates[0], dtype=int), np.asarray(whirlCoordinates[1], dtype=int))
        def Orbit(vectors):
            return (np.sum(np.imag(np.conj(vectors[i1])*vectors[i2]), axis=0),
                    np.sum(np.abs(vectors[i1])**2 + np.abs(vectors[i2])**2, axis=0))
    return _CampbellDiagram(speeds, Modes, numberOfModes, trackModes, Orbit)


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


def ComputeUnbalanceResponse(mbs, SetSpeed, speeds, unbalances, outputs, rotationAxis=2, numberOfHarmonics=3,
                             computeStability=True, maxSteps=1000, coordinateScale=None, simulationSettings=None):
    """the response of a rotor to its unbalances over the speed by harmonic balance, also with nonlinear bearings,
    stops or clearances: the branch of periodic solutions of the speed Omega, followed by the pseudo arc length through
    its fold points (the jumps of a nonlinear rotor), by exudyn.analysis.nonlinear.ContinuationOfHarmonicBalance with the
    frequency Omega

    Each unbalance is a force of the size m e Omega^2 that turns with the rotor in the plane normal to rotationAxis,
    F = m e Omega^2 (cos(Omega t + phase) e1 + sin(Omega t + phase) e2), (e1, e2, rotationAxis) right-handed; it is added
    as a LoadForceVector for the run and deleted afterwards (mbs is assembled again). Harmonic balance needs coordinates
    that are periodic over a turn: the rotor is modelled without its angle of rotation, e.g. the disks as mass points
    or rigid bodies that do not spin, the gyroscopic and the speed-dependent terms by SetSpeed (e.g. in user functions
    that read mbs.variables).

    Args:
        mbs: the assembled MainSystem of the rotor; its initial values give the initial guess at the first speed
        SetSpeed: a function SetSpeed(mbs, speed) that sets the speed in rad/s in the model, as in ComputeCampbellDiagram
        speeds: the speeds in rad/s from speeds[0] to speeds[-1]; their smallest spacing is the first step of the arc length and ten
            times it the largest; the points of the branch are returned, not these speeds
        unbalances: a list of dicts {'marker': m, 'massEccentricity': me, 'phase': 0.}: a marker with a position on
            the rotor (e.g. on a disk), the product of unbalance mass and eccentricity in kg m, and the angle in the
            plane normal to the axis
        outputs: a list of sensor numbers or of dicts with 'sensor', or 'marker' and 'variableType', and optionally
            'components' and 'name', as the outputs of mbs.SolveKinematic
        rotationAxis: the axis of the rotor in global coordinates, 0, 1 or 2
        numberOfHarmonics: the harmonics of the speed in the series of the coordinates, 3 or more for a nonlinear rotor
        computeStability: if True, the Floquet multipliers along the branch (one simulation of a period per state
            coordinate and point); not for models with constraints
        maxSteps: the most points of the branch
        coordinateScale: the norm of the coefficients that counts like 1 rad/s in the arc length, as in
            ContinuationOfHarmonicBalance; None: from the slope at the first speed
        simulationSettings: the settings for the static solver functions and the simulations; None: the default settings

    Returns:
        :dict: 'speeds' [nP], the speeds of the points of the branch; 'amplitudes' [nP, nC], the amplitude of the first
            harmonic of each output channel; 'peaks' [nP, nC], the largest deviation of each channel from its mean over
            a turn (sampled at 64 points per harmonic); 'outputNames' [nC]; 'stable' [nP] (None without computeStability); 'specialPoints': the fold
            points and the other special points of ContinuationOfHarmonicBalance; 'branch': its full result

    Example:
        def SetSpeed(mbs, speed):
            mbs.variables['speed'] = speed
        result = ComputeUnbalanceResponse(mbs, SetSpeed, np.linspace(50, 300, 51),
                                          unbalances=[{'marker': mDisk, 'massEccentricity': 1e-4}],
                                          outputs=[{'marker': mDisk, 'variableType': exu.OutputVariableType.Displacement,
                                                    'components': [0]}])
        plt.plot(result['speeds'], result['amplitudes'][:, 0])
    """
    from exudyn.analysis.nonlinear import ContinuationOfHarmonicBalance
    from exudyn.solver import _KinematicOutputChannels
    from exudyn.itemInterface import LoadForceVector
    name = 'ComputeUnbalanceResponse'
    if not mbs.systemIsConsistent:
        raise ValueError(name + ': mbs is not assembled; call mbs.Assemble() first')
    if rotationAxis not in (0, 1, 2):
        raise ValueError(name + ': rotationAxis must be 0, 1 or 2')
    speeds = np.array(speeds, dtype=float).flatten()
    if len(speeds) < 2 or np.any(np.diff(speeds) <= 0):
        raise ValueError(name + ': speeds must be at least two increasing values')
    if len(unbalances) == 0:
        raise ValueError(name + ': no unbalances given')
    (e1, e2) = (np.eye(3)[(rotationAxis + 1) % 3], np.eye(3)[(rotationAxis + 2) % 3])
    state = {'speed': speeds[0]}

    def UnbalanceForce(massEccentricity, phase):
        def Force(mbs, t, load):
            Omega = state['speed']
            angle = Omega*t + phase
            return list(massEccentricity*Omega**2*(cMath.cos(angle)*e1 + cMath.sin(angle)*e2))
        return Force

    def SetParameter(mbs, speed):
        state['speed'] = speed
        SetSpeed(mbs, speed)

    initialState = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
    loads = []
    try:
        for unbalance in unbalances:
            unknown = set(unbalance) - {'marker', 'massEccentricity', 'phase'}
            if unknown or 'marker' not in unbalance or 'massEccentricity' not in unbalance:
                raise ValueError(name + ": an unbalance is a dict with 'marker', 'massEccentricity' and optionally "
                                 "'phase', but received " + str(unbalance))
            loads.append(mbs.AddLoad(LoadForceVector(markerNumber=unbalance['marker'], loadVector=[0, 0, 0],
                                                     loadVectorUserFunction=UnbalanceForce(float(unbalance['massEccentricity']),
                                                                                           float(unbalance.get('phase', 0.))))))
        mbs.Assemble()
        mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)
        channels = _KinematicOutputChannels(mbs, outputs, name)
        step = float(np.min(np.diff(speeds)))
        branch = ContinuationOfHarmonicBalance(mbs, SetParameter, speeds[0], speeds[-1], stepSize=step,
                                               frequency=lambda Omega: Omega, numberOfHarmonics=numberOfHarmonics,
                                               maxSteps=maxSteps, maxStepSize=10*step, coordinateScale=coordinateScale, computeStability=computeStability,
                                               simulationSettings=simulationSettings)

        #the output channels over a turn of each point, from the series of the coordinates
        nSamples = 64*numberOfHarmonics #the peaks to 1e-3 of a harmonic
        theta = 2*np.pi*np.arange(nSamples)/nSamples
        k = np.arange(1, numberOfHarmonics + 1)
        (C, S) = (cMath.cos(np.outer(theta, k)), cMath.sin(np.outer(theta, k)))
        current = exudyn.ConfigurationType.Current
        q0 = mbs.systemData.GetODE2Coordinates(current)
        amplitudes = []
        peaks = []
        try:
            for Y in branch['coefficients']:
                Q = Y[0] + C @ Y[1::2] + S @ Y[2::2] #the coordinates at the samples of a turn
                values = []
                for q in Q:
                    mbs.systemData.SetODE2Coordinates(q, configuration=current)
                    values.append(np.concatenate([np.atleast_1d(np.array(Value(), dtype=float)).flatten()[components]
                                                  for (Value, components, _, _) in channels]))
                values = np.array(values)
                (a1, b1) = (2/nSamples*cMath.cos(theta) @ values, 2/nSamples*cMath.sin(theta) @ values)
                amplitudes.append(np.sqrt(a1**2 + b1**2))
                peaks.append(np.max(np.abs(values - np.mean(values, axis=0)), axis=0))
        finally:
            mbs.systemData.SetODE2Coordinates(q0, configuration=current)
    finally:
        for load in reversed(loads):
            mbs.DeleteLoad(load, deleteDependentMarkers=False)
        mbs.Assemble()
        mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)
        SetSpeed(mbs, speeds[0])
    unstable = branch['unstableDirections']
    return {'speeds': branch['parameter'], 'amplitudes': np.array(amplitudes), 'peaks': np.array(peaks),
            'outputNames': [n for (_, _, names, _) in channels for n in names],
            'stable': None if not computeStability else np.array(unstable) == 0,
            'specialPoints': branch['specialPoints'], 'branch': branch}
