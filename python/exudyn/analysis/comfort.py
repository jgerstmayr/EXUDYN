#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The module comfort of exudyn.analysis: the evaluation of whole-body vibration by ISO 2631-1 - the frequency
#           weightings of its Annex A and, from the accelerations at the seat over time, the frequency-weighted RMS
#           values, their total value, the vibration dose value (VDV), the maximum transient vibration value (MTVV)
#           and the crest factor, for health, comfort and motion sickness; numpy only.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'ISO2631Weighting', 'ComputeISO2631Comfort',
    ]

#the parameters of the frequency weightings of ISO 2631-1:1997, Annex A, Table A.1, in Hz: the band limits f1 (high
#pass) and f2 (low pass), the acceleration-velocity transition f3, f4, Q4 and the upward step f5, Q5, f6, Q6;
#None stands for infinity, i.e. the part of the filter is left out
_weightingParameters = {
    #       f1,    f2,   f3,   f4,   Q4,   f5,     Q5,   f6,   Q6
    'Wk': (0.4,  100., 12.5, 12.5, 0.63, 2.37,   0.91, 3.35, 0.91), #vertical (z), seat surface, health and comfort
    'Wd': (0.4,  100., 2.0,  2.0,  0.63, None,   None, None, None), #horizontal (x, y), seat surface
    'Wf': (0.08, 0.63, None, 0.25, 0.86, 0.0625, 0.80, 0.1,  0.80), #vertical (z), motion sickness
    'Wc': (0.4,  100., 8.0,  8.0,  0.63, None,   None, None, None), #x of the seat-back
    'We': (0.4,  100., 1.0,  1.0,  0.63, None,   None, None, None), #rotational vibration
    'Wj': (0.4,  100., None, None, None, 3.75,   0.91, 5.32, 0.91), #vertical (x) of the head, recumbent
    }

#per evaluation: the weighting and the factor k per direction, and the frequency band of the standard in Hz
_evaluations = {
    'health':         {'x': ('Wd', 1.4), 'y': ('Wd', 1.4), 'z': ('Wk', 1.)},
    'comfort':        {'x': ('Wd', 1.),  'y': ('Wd', 1.),  'z': ('Wk', 1.)},
    'motionSickness': {'z': ('Wf', 1.)},
    }


def ISO2631Weighting(frequenciesHz, weighting='Wk'):
    """the complex frequency weighting W(f) of ISO 2631-1 (Annex A), the product of the band-limiting high-pass and
    low-pass filters, the acceleration-velocity transition and the upward step, at the frequencies in Hz; |W(f)| is
    the weighting factor of an acceleration at f. Applied to the PSD S_aa(f) of an acceleration, e.g. of
    ComputePSDResponse of exudyn.analysis.linear, it gives the weighted RMS value without a time signal,
    a_w = sqrt(int |W(f)|^2 S_aa(f) df)

    Args:
        frequenciesHz: the frequencies in Hz, a float or an array
        weighting: the name of the weighting: 'Wk' (vertical, seat), 'Wd' (horizontal, seat), 'Wf' (motion sickness), 'Wc' (seat-back), 'We' (rotational), 'Wj' (head, recumbent)

    Returns:
        :ArrayLike: the complex weighting W(f), in the shape of frequenciesHz; 0 at f = 0

    Example:
        psd = ComputePSDResponse(response, inputPSD) #with an acceleration as output 0
        f = psd['frequenciesHz']
        aw = np.sqrt(np.trapezoid(np.abs(ISO2631Weighting(f, 'Wk'))**2*psd['autoPSD'][:, 0], f))
    """
    if weighting not in _weightingParameters:
        raise ValueError('ISO2631Weighting: unknown weighting ' + str(weighting) + '; it is one of ' + str(list(_weightingParameters)))
    (f1, f2, f3, f4, Q4, f5, Q5, f6, Q6) = _weightingParameters[weighting]
    f = np.asarray(frequenciesHz, dtype=float)
    zero = (f == 0)
    p = 2j*np.pi*np.where(zero, 1., f) #s = j omega; f = 0 replaced, W(0) = 0 by the high pass
    def w(frequency):
        return 2*np.pi*frequency
    W = 1/(1 + np.sqrt(2)*w(f1)/p + (w(f1)/p)**2)  #high pass, Q = 1/sqrt(2)
    W = W/(1 + np.sqrt(2)*p/w(f2) + (p/w(f2))**2)  #low pass, Q = 1/sqrt(2)
    if f4 is not None:                             #acceleration-velocity transition
        W = W*(1 + (0 if f3 is None else p/w(f3)))/(1 + p/(Q4*w(f4)) + (p/w(f4))**2)
    if f5 is not None:                             #upward step
        W = W*(1 + p/(Q5*w(f5)) + (p/w(f5))**2)/(1 + p/(Q6*w(f6)) + (p/w(f6))**2)*(f5/f6)**2
    return np.where(zero, 0., W)


def ComputeISO2631Comfort(acceleration, timeStep=None, directions=None, evaluation='comfort', weightings=None,
                          frequencyRange=None):
    """the evaluation of a whole-body vibration by ISO 2631-1 from the accelerations of a seated person over time,
    e.g. of a sensor at the seat: each column is frequency weighted (the FFT of the signal, zero-padded to avoid
    wrapping around, times the weighting W(f) of ISO2631Weighting, and the inverse FFT - as an analogue filter
    starting at rest), and from the weighted signal a_w(t) follow the weighted RMS value a_w, the total value
    a_v = sqrt(sum_i (k_i a_w,i)^2) with the factors k_i of the evaluation, the vibration dose value
    VDV = (int a_w^4 dt)^(1/4), the maximum transient vibration value MTVV (the largest running RMS value over 1 s)
    and the crest factor max|a_w|/a_w; above a crest factor of 9 the standard asks for VDV or MTVV in addition. For
    the health, the standard assesses the axis with the largest k_i a_w,i. The equidistant samples should cover the
    lowest frequency of interest several times; numpy only

    Args:
        acceleration: the accelerations in m/s^2, an array [n] or [n, k] with timeStep given, or sensor data [n, 1+k] with the time in the first column (as of mbs.GetSensorStoredData or PlotSensor) with timeStep=None
        timeStep: the time step of the samples in s; None: from the time column of sensor data, which must be equidistant
        directions: one letter per column, 'x' (back to chest), 'y' (right to left) or 'z' (buttocks to head) of the seated person, e.g. 'xyz'; None: 'z' for one column, 'xyz' for three
        evaluation: 'health', 'comfort' or 'motionSickness'; gives the weighting and the factor k of each direction: health Wd (k = 1.4) for x, y and Wk (k = 1) for z; comfort Wd for x, y and Wk for z (k = 1); motion sickness Wf for z (k = 1)
        weightings: a list with the name of the weighting per column ('Wk', 'Wd', 'Wf', 'Wc', 'We', 'Wj'), instead of those of the evaluation
        frequencyRange: [fMin, fMax] in Hz: the weighting is set to zero outside, in addition to the band limits of the weighting filters; None: the weighting filters only

    Returns:
        :dict: per column 'aw' [k], 'VDV' [k], 'MTVV' [k] (nan if the signal is shorter than 1 s), 'crestFactor' [k] and 'crestFactorAbove9' [k] (bool); 'av' (the total value), 'weightedSignal' [n, k], 'weightings' (the names used), 'factors' (k_i), 'directions'

    Example:
        #the accelerations x, y, z of a sensor at the seat, stored over a simulation
        data = mbs.GetSensorStoredData(sSeatAcceleration)
        result = ComputeISO2631Comfort(data, directions='xyz', evaluation='comfort')
        exu.Print('total value a_v =', result['av'], 'm/s^2')
    """
    functionName = 'ComputeISO2631Comfort'
    data = np.asarray(acceleration, dtype=float)
    if data.ndim == 1:
        data = data.reshape(-1, 1)
    if data.ndim != 2:
        raise ValueError(functionName + ': acceleration must be an array [n], [n, k] or sensor data [n, 1+k]')
    if timeStep is None:
        if data.shape[1] < 2:
            raise ValueError(functionName + ': without timeStep, acceleration must be sensor data with the time in the first column')
        steps = np.diff(data[:, 0])
        timeStep = float(np.mean(steps)) if len(steps) else 0.
        if len(steps) == 0 or timeStep <= 0 or np.max(np.abs(steps - timeStep)) > 1e-6*timeStep:
            raise ValueError(functionName + ': the times in the first column must increase with a constant step')
        data = data[:, 1:]
    elif timeStep <= 0:
        raise ValueError(functionName + ': timeStep must be positive')
    (n, k) = data.shape
    if directions is None:
        if k not in [1, 3]:
            raise ValueError(functionName + ': directions must be given for ' + str(k) + ' columns')
        directions = 'z' if k == 1 else 'xyz'
    directions = list(directions)
    if len(directions) != k or not set(directions) <= {'x', 'y', 'z'}:
        raise ValueError(functionName + ": directions needs one of 'x', 'y', 'z' per column (" + str(k) + '), but received ' + str(directions))
    if evaluation not in _evaluations:
        raise ValueError(functionName + ': evaluation must be one of ' + str(list(_evaluations)) + ', but received ' + str(evaluation))
    table = _evaluations[evaluation]
    if weightings is None:
        if not set(directions) <= set(table):
            raise ValueError(functionName + ': the evaluation ' + evaluation + ' has no weighting for the directions ' +
                             str(sorted(set(directions) - set(table))) + '; give weightings')
        weightings = [table[direction][0] for direction in directions]
    weightings = list(weightings)
    if len(weightings) != k:
        raise ValueError(functionName + ': weightings needs one name per column (' + str(k) + ')')
    factors = np.array([table[direction][1] if direction in table else 1. for direction in directions])

    nPadded = 1 << int(np.ceil(np.log2(2*max(n, 1)))) #at least twice the length: no wrapping around of the response
    frequencies = np.fft.rfftfreq(nPadded, timeStep)
    spectrum = np.fft.rfft(data, nPadded, axis=0)
    weighted = np.zeros((n, k))
    for i in range(k):
        W = ISO2631Weighting(frequencies, weightings[i])
        if frequencyRange is not None:
            W = np.where((frequencies >= frequencyRange[0]) & (frequencies <= frequencyRange[1]), W, 0.)
        weighted[:, i] = np.fft.irfft(spectrum[:, i]*W, nPadded)[:n]

    aw = np.sqrt(np.mean(weighted**2, axis=0))
    VDV = np.sqrt(np.sqrt(np.sum(weighted**4, axis=0)*timeStep)) #the fourth root
    window = int(round(1./timeStep)) #the integration time of the MTVV, 1 s
    if 1 <= window <= n:
        cumulative = np.vstack([np.zeros((1, k)), np.cumsum(weighted**2, axis=0)])
        MTVV = np.sqrt(np.max(cumulative[window:] - cumulative[:-window], axis=0)/window)
    else:
        MTVV = np.full(k, np.nan)
    with np.errstate(divide='ignore', invalid='ignore'):
        crestFactor = np.max(np.abs(weighted), axis=0)/aw
    return {'aw': aw, 'av': float(np.sqrt(np.sum((factors*aw)**2))), 'VDV': VDV, 'MTVV': MTVV,
            'crestFactor': crestFactor, 'crestFactorAbove9': crestFactor > 9, 'weightedSignal': weighted,
            'weightings': weightings, 'factors': factors, 'directions': directions}
