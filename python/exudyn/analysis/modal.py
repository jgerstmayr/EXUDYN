#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The module modal of exudyn.analysis: tools on the matrices and modes of a linear system - the modal
#           assurance criterion (MAC), participation factors and effective modal masses, the check of the mass
#           orthogonality, the modal damping matrix, the tracking of modes between neighbouring parameter values and
#           the pairing of computed with measured modes;
#           the matrices come from mbs.ComputeLinearizedSystem, from a FEMmodel or from elsewhere, dense or SciPy
#           sparse, the modes are the columns of an array, real or complex.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
try:
    import scipy.linalg
except ImportError:
    raise ImportError('exudyn.analysis.modal needs SciPy, which is not installed: pip install scipy') from None

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ComputeMAC', 'ComputeModalMasses', 'CheckMassOrthogonality', 'ComputeModalDampingMatrix', 'TrackModes',
    'PairModes',
    ]


def _Weighted(matrix, modes):
    """matrix @ modes, the identity for matrix None"""
    return modes if matrix is None else matrix @ modes

def _Columns(modes, name, caller):
    modes = np.asarray(modes)
    if modes.ndim == 1:
        modes = modes.reshape(-1, 1)
    if modes.ndim != 2:
        raise ValueError(caller + ': ' + name + ' must be an array with one mode per column')
    return modes


def ComputeMAC(modesA, modesB=None, massMatrix=None):
    """the modal assurance criterion (MAC) between the columns of modesA and of modesB: 1 for modes of the same shape,
    0 for orthogonal ones; mass-weighted with massMatrix

    Args:
        modesA: array n x mA, one mode per column, real or complex
        modesB: array n x mB; None: the auto-MAC of modesA
        massMatrix: the weight W, n x n, dense or SciPy sparse; None: the identity

    Returns:
        :ArrayLike: the MAC, an array mA x mB, MAC[i, j] = |a_i^H W b_j|^2 / ((a_i^H W a_i) (b_j^H W b_j))

    Example:
        MAC = ComputeMAC(modes, modesOfTheReducedModel, massMatrix=M)
    """
    A = _Columns(modesA, 'modesA', 'ComputeMAC')
    B = A if modesB is None else _Columns(modesB, 'modesB', 'ComputeMAC')
    if A.shape[0] != B.shape[0]:
        raise ValueError('ComputeMAC: modesA and modesB must have the same number of rows')
    WB = _Weighted(massMatrix, B)
    WA = WB if modesB is None else _Weighted(massMatrix, A)
    cross = A.conj().T @ WB
    normsA = np.real(np.sum(A.conj()*WA, axis=0))
    normsB = np.real(np.sum(B.conj()*WB, axis=0))
    return np.abs(cross)**2/np.outer(normsA, normsB)


def ComputeModalMasses(massMatrix, modes, directions):
    """the participation factors, the effective modal masses and their cumulative ratios of modes for rigid-body
    directions, e.g. the translations along x, y, z: how much of the mass each mode moves in a base excitation

    Args:
        massMatrix: the mass matrix M, n x n, dense or SciPy sparse
        modes: array n x m, one mode per column, any normalization
        directions: array n x d, the coordinates r_k of unit rigid-body motions (a translation, a small rotation)

    Returns:
        :dict: 'generalizedMasses' [m] mu_i = phi_i^T M phi_i, 'participationFactors' [m, d] phi_i^T M r_k / mu_i,
            'effectiveMasses' [m, d] (phi_i^T M r_k)^2 / mu_i, 'referenceMasses' [d] r_k^T M r_k and
            'effectiveMassRatios' [m, d], the effective masses summed over the modes up to mode i over the reference
            mass - 1 at the last mode for a complete basis
    """
    Phi = _Columns(modes, 'modes', 'ComputeModalMasses')
    R = _Columns(directions, 'directions', 'ComputeModalMasses')
    MPhi = massMatrix @ Phi
    mu = np.real(np.sum(Phi.conj()*MPhi, axis=0))
    coupling = MPhi.conj().T @ R #phi_i^T M r_k
    referenceMasses = np.real(np.sum(R*(massMatrix @ R), axis=0))
    effective = np.abs(coupling)**2/mu[:, None]
    return {'generalizedMasses': mu,
            'participationFactors': coupling/mu[:, None],
            'effectiveMasses': effective,
            'referenceMasses': referenceMasses,
            'effectiveMassRatios': np.cumsum(effective, axis=0)/referenceMasses[None, :]}


def CheckMassOrthogonality(massMatrix, modes, tolerance=1e-8):
    """the largest normalized off-diagonal entry of the modal mass matrix Phi^T M Phi, e.g. to check modes that were
    computed, reduced or imported

    Args:
        massMatrix: the mass matrix M, n x n, dense or SciPy sparse
        modes: array n x m, one mode per column
        tolerance: the bound of 'orthogonal'

    Returns:
        :dict: 'maxOffDiagonal' max |mu_ij|/sqrt(mu_ii mu_jj) over i != j, 'pair' (i, j) where it occurs, and
            'orthogonal' = maxOffDiagonal <= tolerance
    """
    Phi = _Columns(modes, 'modes', 'CheckMassOrthogonality')
    mu = Phi.conj().T @ (massMatrix @ Phi)
    d = np.sqrt(np.abs(np.diag(mu)))
    normalized = np.abs(mu)/np.outer(d, d)
    np.fill_diagonal(normalized, 0.)
    if normalized.size == 0 or len(normalized) < 2:
        return {'maxOffDiagonal': 0., 'pair': None, 'orthogonal': True}
    (i, j) = np.unravel_index(np.argmax(normalized), normalized.shape)
    value = float(normalized[i, j])
    return {'maxOffDiagonal': value, 'pair': (int(min(i, j)), int(max(i, j))), 'orthogonal': value <= tolerance}


def ComputeModalDampingMatrix(massMatrix, stiffnessMatrix, dampingRatios, modes=None, eigenFrequenciesHz=None,
                              massProportionalDamping=0., stiffnessProportionalDamping=0.):
    """the damping matrix of Rayleigh damping alpha M + beta K, corrected in the given modes so that mode i has the
    damping ratio dampingRatios[i] (modal damping): every mode is damped, and the given ones exactly as wanted

    D = alpha M + beta K + M Phi diag(2 (zeta_i - zeta_R,i) omega_i / mu_i) Phi^T M, with the generalized masses
    mu_i = phi_i^T M phi_i and the damping ratios of the Rayleigh damping zeta_R,i = alpha/(2 omega_i) + beta omega_i/2;
    a mode without a given ratio keeps zeta_R,i - with m < n modes the modes not given, and those with None in
    dampingRatios; rigid-body modes (omega_i = 0, below 1e-6 of the largest omega_i) are not corrected and keep alpha M
    of the Rayleigh damping; without alpha and beta this is the plain modal damping M Phi diag(2 zeta_i omega_i / mu_i) Phi^T M

    Args:
        massMatrix: the mass matrix M, n x n (dense, or SciPy sparse with modes given)
        stiffnessMatrix: the stiffness matrix K, n x n; used for the modes if they are not given
        dampingRatios: one damping ratio for all modes, a list with one value (or None) per mode, or None for the
            Rayleigh damping only
        modes: array n x m, one mode per column; None: all modes of the dense problem K phi = omega^2 M phi
        eigenFrequenciesHz: the eigenfrequencies of modes in Hz; None: from the Rayleigh quotients of the modes
        massProportionalDamping: alpha of the Rayleigh damping, in 1/s
        stiffnessProportionalDamping: beta of the Rayleigh damping, in s

    Returns:
        :ArrayLike: the damping matrix D, n x n, dense

    Example:
        D = ComputeModalDampingMatrix(M, K, dampingRatios=0.02) #2 percent in every mode
        #1 percent in the first two modes and the Rayleigh damping in the others
        D = ComputeModalDampingMatrix(M, K, [0.01, 0.01] + [None]*(len(M)-2), massProportionalDamping=0.5,
                                      stiffnessProportionalDamping=1e-4)
    """
    (alpha, beta) = (float(massProportionalDamping), float(stiffnessProportionalDamping))
    if modes is None:
        M = massMatrix.toarray() if hasattr(massMatrix, 'toarray') else np.asarray(massMatrix, dtype=float)
        K = stiffnessMatrix.toarray() if hasattr(stiffnessMatrix, 'toarray') else np.asarray(stiffnessMatrix, dtype=float)
        [values, Phi] = scipy.linalg.eigh(K, M)
        omegas = np.sqrt(np.maximum(values, 0.))
    else:
        Phi = _Columns(modes, 'modes', 'ComputeModalDampingMatrix')
        if eigenFrequenciesHz is None:
            mu = np.real(np.sum(Phi.conj()*(massMatrix @ Phi), axis=0))
            kappa = np.real(np.sum(Phi.conj()*(stiffnessMatrix @ Phi), axis=0))
            omegas = np.sqrt(np.maximum(kappa/mu, 0.))
        else:
            omegas = 2*np.pi*np.asarray(eigenFrequenciesHz, dtype=float)
    m = Phi.shape[1]
    if dampingRatios is None:
        zeta = np.full(m, np.nan)
    elif np.isscalar(dampingRatios):
        zeta = np.full(m, float(dampingRatios))
    else:
        zeta = np.array([np.nan if value is None else float(value) for value in dampingRatios])
    if len(zeta) != m or len(omegas) != m:
        raise ValueError('ComputeModalDampingMatrix: dampingRatios and eigenFrequenciesHz need one value per mode (' + str(m) + ')')
    #the modal damping coefficient c_i = phi_i^T D phi_i / mu_i is 2 zeta_i omega_i; the Rayleigh damping gives
    #alpha + beta omega_i^2 = 2 zeta_R,i omega_i, so the correction is the difference, without a division by omega_i
    rigid = omegas <= 1e-6*np.max(omegas, initial=0.)
    corrected = ~np.isnan(zeta) & ~rigid
    coefficients = np.where(corrected, 2*np.nan_to_num(zeta)*omegas - alpha - beta*omegas**2, 0.)
    D = np.zeros(Phi.shape[0:1]*2)
    if alpha != 0:
        D += alpha*(massMatrix.toarray() if hasattr(massMatrix, 'toarray') else np.asarray(massMatrix, dtype=float))
    if beta != 0:
        D += beta*(stiffnessMatrix.toarray() if hasattr(stiffnessMatrix, 'toarray') else np.asarray(stiffnessMatrix, dtype=float))
    if np.any(corrected):
        MPhi = np.asarray(massMatrix @ Phi[:, corrected])
        mu = np.real(np.sum(Phi[:, corrected].conj()*MPhi, axis=0))
        D += np.real((MPhi*(coefficients[corrected]/mu)) @ MPhi.conj().T)
    return D


def TrackModes(previousModes, modes, massMatrix=None, minimumMAC=0.5):
    """the order of the columns of modes that continues the columns of previousModes, by the largest MAC: for the modes
    of neighbouring values of a parameter, e.g. the speeds of a Campbell diagram, whose order by frequency changes where
    two eigenfrequencies cross; the pairs are taken greedily by the largest remaining MAC

    Args:
        previousModes: array n x m, the modes at the previous value
        modes: array n x k, the modes at the current value
        massMatrix: the weight of the MAC; None: the identity
        minimumMAC: a previous mode whose largest MAC to the remaining modes is below this value stays unmatched
            (veering, or a mode that leaves the range)

    Returns:
        :dict: 'order' [m], the column of modes per previous mode, -1 if unmatched; 'MAC' [m], the MAC of the
            assigned pairs (0 if unmatched); 'unmatched', the columns of modes that are not assigned
    """
    MAC = ComputeMAC(previousModes, modes, massMatrix)
    (m, k) = MAC.shape
    order = -np.ones(m, dtype=int)
    values = np.zeros(m)
    remaining = MAC.copy()
    for _ in range(min(m, k)):
        (i, j) = np.unravel_index(np.argmax(remaining), remaining.shape)
        if remaining[i, j] < minimumMAC:
            break
        order[i] = j
        values[i] = MAC[i, j]
        remaining[i, :] = -1.
        remaining[:, j] = -1.
    unmatched = [j for j in range(k) if j not in set(order.tolist())]
    return {'order': order, 'MAC': values, 'unmatched': unmatched}


def PairModes(eigenFrequenciesHz, measuredFrequenciesHz, modes=None, measuredModes=None, minimumMAC=0.5,
              frequencyTolerance=0.2):
    """the pairs of computed and measured modes, e.g. of a model and of a modal test: by the MAC of the mode shapes if
    modes and measuredModes are given, so that the measured modes may come in any order, else by the frequency; the
    pairs are taken greedily by the largest remaining MAC or by the smallest remaining relative frequency deviation

    Args:
        eigenFrequenciesHz: the computed eigenfrequencies in Hz, m values
        measuredFrequenciesHz: the measured eigenfrequencies in Hz, k values, in any order
        modes: the computed mode shapes at the measured coordinates, array c x m, one mode per column; None: pairs by
            the frequency
        measuredModes: the measured mode shapes, array c x k, in the order of measuredFrequenciesHz; a row with nan
            (a coordinate not measured in every mode) is left out
        minimumMAC: a measured mode whose largest MAC to the remaining computed modes is below this value stays unpaired
        frequencyTolerance: by the frequency, a measured mode whose relative deviation to every remaining computed
            frequency is above this value stays unpaired

    Returns:
        :dict: 'order' [k], the computed mode per measured mode, -1 if unpaired; 'MAC' [k] of the pairs (0 if
            unpaired, nan without mode shapes); 'frequencyDeviations' [k], f_computed/f_measured - 1 of the pairs (nan
            if unpaired); 'unpaired', the computed modes without a measured one

    Example:
        pairs = PairModes(computedHz, measuredHz, modes=computedAtSensors, measuredModes=measuredAtSensors)
    """
    computed = np.asarray(eigenFrequenciesHz, dtype=float).ravel()
    measured = np.asarray(measuredFrequenciesHz, dtype=float).ravel()
    (k, m) = (len(measured), len(computed))
    if (modes is None) != (measuredModes is None):
        raise ValueError('PairModes: modes and measuredModes must be given both or none of them')
    if modes is not None:
        A = _Columns(measuredModes, 'measuredModes', 'PairModes')
        B = _Columns(modes, 'modes', 'PairModes')
        if A.shape != (B.shape[0], k) or B.shape[1] != m:
            raise ValueError('PairModes: measuredModes must be c x ' + str(k) + ' and modes c x ' + str(m))
        rows = ~np.any(np.isnan(A), axis=1)
        tracked = TrackModes(A[rows], B[rows], minimumMAC=minimumMAC)
        (order, MAC) = (tracked['order'], tracked['MAC'])
    else:
        deviations = np.abs(computed[None, :]/measured[:, None] - 1.)
        order = -np.ones(k, dtype=int)
        for _ in range(min(k, m)):
            (i, j) = np.unravel_index(np.argmin(deviations), deviations.shape)
            if deviations[i, j] > frequencyTolerance:
                break
            order[i] = j
            deviations[i, :] = np.inf
            deviations[:, j] = np.inf
        MAC = np.full(k, np.nan)
    paired = order >= 0
    frequencyDeviations = np.full(k, np.nan)
    frequencyDeviations[paired] = computed[order[paired]]/measured[paired] - 1.
    return {'order': order, 'MAC': MAC, 'frequencyDeviations': frequencyDeviations,
            'unpaired': [j for j in range(m) if j not in set(order.tolist())]}
