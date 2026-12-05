#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The analysis of nonlinear dynamics by simulation: bifurcation diagrams over a parameter, and the largest
#           Lyapunov exponent of a model; the 0-1 test for chaos on one signal is in exudyn.signalProcessing.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn
from exudyn.misc.docmeta import docmeta
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

#public API of this module; kept complete by tools/checkAll.py
__all__ = [
    'BifurcationDiagram', 'LargestLyapunovExponent',
    ]


def _Simulate(mbs, simulationSettings, solverType, t0, t1, stepSize):
    """simulate mbs from t0 to t1 with about stepSize, starting from its initial values, and write the end state into
    the initial values; the time settings of simulationSettings are set back afterwards"""
    it = simulationSettings.timeIntegration
    stored = (it.startTime, it.endTime, it.numberOfSteps)
    it.startTime = t0
    it.endTime = t1
    it.numberOfSteps = max(1, int(round((t1 - t0)/stepSize)))
    try:
        mbs.SolveDynamic(simulationSettings, solverType=solverType, updateInitialValues=True)
    finally:
        (it.startTime, it.endTime, it.numberOfSteps) = stored


def _SectionValues(data, component, tRecord0, sectionPeriod, crossingComponent, crossingValue):
    """the values of a component of stored sensor data (rows [t, values...]) in the Poincare section, for t >= tRecord0"""
    t = data[:, 0]
    y = data[:, 1 + component]
    keep = t >= tRecord0 - 1e-12*max(1., abs(tRecord0))
    (t, y) = (t[keep], y[keep])
    if len(t) < 3:
        return np.zeros(0)
    if sectionPeriod is not None: #stroboscopic: at the multiples of the period
        k0 = int(np.ceil(t[0]/sectionPeriod - 1e-9))
        k1 = int(np.floor(t[-1]/sectionPeriod + 1e-9))
        times = np.arange(k0, k1 + 1)*sectionPeriod
        return np.interp(times, t, y)
    if crossingComponent is not None: #where a component crosses a value upwards
        c = data[keep, 1 + crossingComponent] - crossingValue
        i = np.nonzero((c[:-1] < 0) & (c[1:] >= 0))[0]
        s = -c[i]/(c[i+1] - c[i])
        return y[i] + s*(y[i+1] - y[i])
    #the local maxima, refined by the parabola through three points
    i = np.nonzero((y[1:-1] > y[:-2]) & (y[1:-1] >= y[2:]))[0] + 1
    (ym, y0, yp) = (y[i-1], y[i], y[i+1])
    denominator = ym - 2*y0 + yp
    safe = np.where(denominator != 0, denominator, 1.)
    return np.where(denominator != 0, y0 - 0.125*(yp - ym)**2/safe, y0)


@docmeta(author='Johannes Gerstmayr', date='2026-12-05')
def BifurcationDiagram(mbs, SetParameter, values, sensorNumber, tTransient, tRecord, stepSize,
                       simulationSettings=None, solverType=None, component=0, sectionPeriod=None,
                       crossingComponent=None, crossingValue=0., carryState=False):
    """the bifurcation diagram of a model over a parameter, by simulation: for each value of the parameter the model
    is simulated over tTransient, which is skipped, and tRecord, in which the values of a sensor in a Poincare section
    are collected; works with every item, also with friction, impacts and other nonsmooth behaviour

    The section is one of three: with sectionPeriod, the values at the multiples of this period in time (the
    stroboscopic section of a periodically excited system, period 2*pi/omega); with crossingComponent, the values where
    this component of the sensor crosses crossingValue upwards (e.g. the velocity through zero for an autonomous
    system); otherwise the local maxima of the component. A periodic motion gives as many points as the multiple of
    the period, a chaotic one a cloud. For a parallel computation, ParameterVariation of exudyn.processing calls a
    function that builds the model for one parameter value and calls this function with values=[value]; the states
    are then not carried over.

    Args:
        mbs: the assembled MainSystem; its initial values are the start of every simulation, unless carryState, and
            are set back at the end
        SetParameter: a function SetParameter(mbs, value) that sets the parameter in the model, e.g. by
            mbs.SetLoadParameter or by a value that a user function reads from mbs.variables
        values: the values of the parameter, in the order in which they are simulated
        sensorNumber: a sensor with storeInternal=True; its stored values are evaluated
        tTransient: the time skipped after the start of each simulation
        tRecord: the time recorded after the transient
        stepSize: the step size of the simulations; with sectionPeriod it is made a divisor of the period, so that the
            section falls on the steps
        simulationSettings: exu.SimulationSettings for the solver (accuracy, Newton); the start time, end time and
            number of steps are set here and set back afterwards; None: default settings, no solution file
        solverType: an exudyn.DynamicSolverType, or None for the one of simulationSettings
        component: the component of the sensor values that is collected
        sectionPeriod: None, or the period of the stroboscopic section
        crossingComponent: None, or the component of the sensor whose upward crossing of crossingValue defines the
            section
        crossingValue: the value of that crossing
        carryState: if True, each simulation continues from the end state and the end time of the previous one, so
            that a branch is followed as the parameter rises (or falls, with the values in falling order) and a
            hysteresis shows; if False, each starts from the initial values at time 0

    Returns:
        :tuple: (parameterValues, sectionValues), two numpy arrays of the same length: each point of the diagram;
            plotted e.g. by plt.plot(parameterValues, sectionValues, '.', markersize=2)

    Example:
        #a Duffing oscillator whose load amplitude a user function reads from mbs.variables['F']
        def SetForce(mbs, value):
            mbs.variables['F'] = value
        T = 2*np.pi/1.2 #the period of the excitation
        (F, x) = exudyn.nonlinearDynamics.BifurcationDiagram(mbs, SetForce, np.linspace(0.2, 0.5, 31), sensorNumber,
                                                             tTransient=100*T, tRecord=30*T, stepSize=T/100,
                                                             sectionPeriod=T)
    """
    if simulationSettings is None:
        simulationSettings = exudyn.SimulationSettings()
        simulationSettings.solution.file.write = False
        simulationSettings.timeIntegration.verboseMode = 0
    if sectionPeriod is not None:
        if sectionPeriod <= 0:
            raise ValueError('BifurcationDiagram: sectionPeriod must be positive')
        stepSize = sectionPeriod/max(1, int(np.ceil(sectionPeriod/stepSize - 1e-9)))
    if crossingComponent is not None and sectionPeriod is not None:
        raise ValueError('BifurcationDiagram: give either sectionPeriod or crossingComponent, not both')

    initialState = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
    parameterValues = []
    sectionValues = []
    t0 = 0.
    for value in values:
        SetParameter(mbs, value)
        if not carryState:
            mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)
            t0 = 0.
        _Simulate(mbs, simulationSettings, solverType, t0, t0 + tTransient + tRecord, stepSize)
        points = _SectionValues(mbs.GetSensorStoredData(sensorNumber), component, t0 + tTransient,
                                sectionPeriod, crossingComponent, crossingValue)
        parameterValues += [value]*len(points)
        sectionValues += list(points)
        t0 += tTransient + tRecord
    mbs.systemData.SetSystemState(initialState, exudyn.ConfigurationType.Initial)
    return (np.array(parameterValues, dtype=float), np.array(sectionValues, dtype=float))


def _StateVector(mbs):
    """the state [ODE2, ODE2_t, ODE1] of the current configuration as one vector, and the full state list"""
    state = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Current)
    return (np.concatenate([state[0], state[1], state[2]]), state)


def _SetStateVector(mbs, x, state):
    """set the initial values of mbs to the vector x [ODE2, ODE2_t, ODE1], the other coordinates from state"""
    (n2, n1) = (len(state[0]), len(state[2]))
    newState = [x[:n2], x[n2:2*n2], x[2*n2:2*n2 + n1], state[3], state[4]]
    mbs.systemData.SetSystemState([list(v) for v in newState], exudyn.ConfigurationType.Initial)


@docmeta(author='Johannes Gerstmayr', date='2026-12-05')
def LargestLyapunovExponent(CreateModel, tEnd, interval, stepSize, tTransient=0., delta0=1e-8, weights=None,
                            simulationSettings=None, solverType=exudyn.DynamicSolverType.RK44):
    """the largest Lyapunov exponent of a model by two neighbouring trajectories (Benettin): the model and a copy
    whose state differs by delta0 are simulated over intervals; after each interval the distance of the states is
    measured and the neighbour set back to the distance delta0 along their difference; the exponent is the mean
    logarithmic growth per time; positive: chaotic, about zero: periodic or quasi-periodic, negative: a stable
    equilibrium

    The model is built twice by CreateModel, as two MainSystems of one SystemContainer. The state is
    [ODE2, ODE2_t, ODE1], the algebraic and data coordinates are taken from the model. The neighbour of a constrained
    system satisfies the constraints only to the order of delta0, which the implicit solver corrects in its first
    step; its check of the initial constraints is switched off for this run.

    Args:
        CreateModel: a function CreateModel(mbs) that adds the items of the model to the empty MainSystem mbs
        tEnd: the end time
        interval: the time between two measurements of the distance; about the time in which the distance grows
            by a few orders of magnitude at most
        stepSize: the step size of the simulations
        tTransient: the time simulated before the neighbour is added, so that the model is on its attractor
        delta0: the distance of the neighbour, in the (weighted) norm of the state
        weights: None, or a weight per state coordinate for the norm, e.g. to scale positions and velocities of
            different units; None: all 1
        simulationSettings: exu.SimulationSettings for the solver; the start time, end time and number of steps are
            set here and set back afterwards; None: default settings, no solution file
        solverType: an exudyn.DynamicSolverType; default RK44, which has no numerical damping; for stiff or
            constrained models GeneralizedAlpha, with a spectral radius below 1 for constraints (e.g. 0.9)

    Returns:
        :tuple: (exponent, times, estimates): the largest Lyapunov exponent, and the running estimate after each
            interval at its end time, to judge the convergence

    Example:
        def CreateModel(mbs):
            ...  #items of the model
        (exponent, times, estimates) = exudyn.nonlinearDynamics.LargestLyapunovExponent(CreateModel, tEnd=200,
                                                                        interval=0.5, stepSize=0.005, tTransient=10)
    """
    if simulationSettings is None:
        simulationSettings = exudyn.SimulationSettings()
        simulationSettings.solution.file.write = False
        simulationSettings.timeIntegration.verboseMode = 0
    if interval <= 0 or tEnd - tTransient < interval:
        raise ValueError('LargestLyapunovExponent: the interval must be positive and fit between tTransient and tEnd')

    SC = exudyn.SystemContainer()
    systems = [SC.AddSystem(), SC.AddSystem()]
    for mbs in systems:
        CreateModel(mbs)
        mbs.Assemble()
    (reference, neighbour) = systems
    alpha = simulationSettings.timeIntegration.generalizedAlpha
    storedCheck = alpha.checkInitialConstraints
    alpha.checkInitialConstraints = False
    try:
        return _BenettinIntervals(systems, tEnd, interval, stepSize, tTransient, delta0, weights, simulationSettings,
                                  solverType)
    finally:
        alpha.checkInitialConstraints = storedCheck


def _BenettinIntervals(systems, tEnd, interval, stepSize, tTransient, delta0, weights, simulationSettings, solverType):
    """the intervals of LargestLyapunovExponent, for the reference and the neighbour in systems"""
    (reference, neighbour) = systems
    if tTransient > 0:
        _Simulate(reference, simulationSettings, solverType, 0., tTransient, stepSize)
    (x, state) = _StateVector(reference)
    w = np.ones(len(x)) if weights is None else np.array(weights, dtype=float)
    if len(w) != len(x):
        raise ValueError('LargestLyapunovExponent: weights needs ' + str(len(x)) + ' values, one per coordinate of '
                         '[ODE2, ODE2_t, ODE1]')
    if len(x) == 0:
        raise ValueError('LargestLyapunovExponent: the model has no ODE2 or ODE1 coordinates')
    direction = np.random.default_rng(0).uniform(-1., 1., len(x)) #a fixed direction, for repeatable results
    _SetStateVector(reference, x, state)
    _SetStateVector(neighbour, x + delta0*direction/cMath.norm(w*direction), state)

    numberOfIntervals = int(np.floor((tEnd - tTransient)/interval + 1e-9))
    times = np.zeros(numberOfIntervals)
    estimates = np.zeros(numberOfIntervals)
    sumLog = 0.
    for i in range(numberOfIntervals):
        t0 = tTransient + i*interval
        for mbs in systems:
            _Simulate(mbs, simulationSettings, solverType, t0, t0 + interval, stepSize)
        (x, state) = _StateVector(reference)
        (xNeighbour, stateNeighbour) = _StateVector(neighbour)
        difference = xNeighbour - x
        distance = cMath.norm(w*difference)
        if not distance > 0:
            raise ValueError('LargestLyapunovExponent: the neighbour has reached the trajectory (distance '
                             + str(distance) + '); a larger delta0 or a shorter interval')
        sumLog += cMath.log(distance/delta0)
        _SetStateVector(neighbour, x + (delta0/distance)*difference, stateNeighbour)
        times[i] = t0 + interval
        estimates[i] = sumLog/((i + 1)*interval)
    return (estimates[-1], times, estimates)
