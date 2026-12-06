#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The analysis of nonlinear dynamics: bifurcation diagrams over a parameter by simulation, the largest
#           Lyapunov exponent of a model, the continuation of static equilibria by the pseudo arc length, periodic
#           solutions by shooting with their Floquet multipliers and their continuation; the 0-1 test for chaos on one
#           signal is in exudyn.signalProcessing.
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

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'BifurcationDiagram', 'LargestLyapunovExponent', 'ContinuationOfEquilibria', 'PeriodicSolution',
    'ContinuationOfPeriodicSolutions',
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


def _ConstraintJacobians(mbs, x, state):
    """the Jacobians of the algebraic equations of mbs at the state x [ODE2, ODE2_t, ODE1]: (Cq, Cv), by the
    coordinates [ODE2, ODE1] and by the velocities ODE2_t; the initial values of mbs are set to x"""
    (n2, n1) = (len(state[0]), len(state[2]))
    _SetStateVector(mbs, x, state)
    settings = exudyn.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.sensors.active = False
    settings.staticSolver.verboseMode = 0
    solver = exudyn.MainSolverStatic()
    solver.InitializeSolver(mbs, settings)
    matrices = []
    for factors in [(1., 0., 1.), (0., 1., 0.)]:
        solver.ComputeJacobianODE2RHS(mbs, 0., 0., 0.) #sets the Jacobian to zero
        solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=factors[0], scalarFactor_ODE2_t=factors[1],
                                 scalarFactor_ODE1=factors[2])
        matrices += [solver.GetSystemJacobian()[n2 + n1:, :n2 + n1]]
    solver.FinalizeSolver(mbs, settings)
    return (matrices[0], matrices[1][:, :n2])


def _Project(C, z, target=None):
    """z changed by the least correction so that C z = target (default 0)"""
    if len(C) == 0:
        return z
    residual = C @ z - (0. if target is None else target)
    return z - C.T @ np.linalg.lstsq(C @ C.T, residual, rcond=None)[0]


def _ConsistentNeighbour(mbs, x, state, direction, delta0, w):
    """the state of the neighbour at about the distance delta0 from x along direction, which keeps the constraints:
    the coordinates move in the null space of the constraints on the position level, and the velocities are
    corrected at the new coordinates so that the constraints on the velocity level have the values of x"""
    (n2, n1) = (len(state[0]), len(state[2]))
    if len(state[3]) == 0:
        return x + delta0*direction/cMath.norm(w*direction)
    (Cq, Cv) = _ConstraintJacobians(mbs, x, state)
    velocityRows = np.any(Cv != 0., axis=1) #the constraints on the velocity level, e.g. rolling
    coordinates = np.r_[0:n2, 2*n2:2*n2 + n1]
    d = np.array(direction, dtype=float)
    d[coordinates] = _Project(Cq[~velocityRows], d[coordinates])
    xNew = x + delta0*d/cMath.norm(w*d)
    G0 = np.where(velocityRows[:, None], Cv, Cq[:, :n2]) #the velocity Jacobian: C_q for the others
    (Cq, Cv) = _ConstraintJacobians(mbs, xNew, state)
    G1 = np.where(velocityRows[:, None], Cv, Cq[:, :n2])
    xNew[n2:2*n2] = _Project(G1, xNew[n2:2*n2], G0 @ x[n2:2*n2])
    return xNew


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
    system starts in the null space of the constraint Jacobian, with the velocities corrected so that it keeps the
    constraints on the velocity level, so that every solver for constraints can be used; the intervals are
    simulated with constant steps, automaticStepSize is switched off for this run, as the two trajectories must take
    the same steps for their errors to cancel.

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
        solverType: an exudyn.DynamicSolverType; default RK44, which has no numerical damping; for constrained
            models a solver that keeps the constraints on the velocity level, TrapezoidalGGL, LobattoIIIC4GGL or
            Radau5, or GeneralizedAlpha with a spectral radius below 1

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
    it = simulationSettings.timeIntegration
    stored = it.automaticStepSize
    it.automaticStepSize = False #the same steps for both trajectories, so that the errors of the steps cancel
    try:
        return _BenettinIntervals(systems, tEnd, interval, stepSize, tTransient, delta0, weights, simulationSettings,
                                  solverType)
    finally:
        it.automaticStepSize = stored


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
    xNeighbour = _ConsistentNeighbour(neighbour, x, state, direction, delta0, w)
    _SetStateVector(reference, x, state)
    _SetStateVector(neighbour, xNeighbour, state)
    distance0 = cMath.norm(w*(xNeighbour - x)) #delta0 up to the correction of the velocities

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
        sumLog += cMath.log(distance/distance0)
        distance0 = delta0
        _SetStateVector(neighbour, x + (delta0/distance)*difference, stateNeighbour)
        times[i] = t0 + interval
        estimates[i] = sumLog/((i + 1)*interval)
    return (estimates[-1], times, estimates)


class _StaticSystem:
    """the static residual R(x, parameter) and its Jacobian of an assembled mbs, x = [ODE2, ODE1, AE] of the current
    configuration, computed by a MainSolverStatic; the load factor is 1 and the constraints are not scaled; the
    interface of a system for _ArcLength"""
    name = 'ContinuationOfEquilibria'

    def __init__(self, mbs, SetParameter, simulationSettings, sensorNumbers):
        self.mbs = mbs
        self.SetParameter = SetParameter
        self.settings = simulationSettings
        self.sensorNumbers = sensorNumbers
        self.sensorValues = [] #per accepted point, a list of the values of the sensors
        self.solver = exudyn.MainSolverStatic()
        self.solver.InitializeSolver(mbs, simulationSettings)
        self.n2 = self.solver.GetODE2size()
        self.n1 = self.solver.GetODE1size()
        self.nAE = self.solver.GetAEsize()
        self.metric = np.r_[np.ones(self.n2 + self.n1), np.zeros(self.nAE)] #the unknowns in the arc length

    def InitialGuess(self):
        initial = self.mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
        return np.concatenate([initial[0], initial[2], initial[3]]).astype(float)

    def Set(self, x, parameter):
        (n2, n1) = (self.n2, self.n1)
        self.SetParameter(self.mbs, parameter)
        current = exudyn.ConfigurationType.Current
        self.mbs.systemData.SetODE2Coordinates(list(x[:n2]), configuration=current)
        if n1 > 0:
            self.mbs.systemData.SetODE1Coordinates(list(x[n2:n2 + n1]), configuration=current)
        if self.nAE > 0:
            self.mbs.systemData.SetAECoordinates(list(x[n2 + n1:]), configuration=current)

    def Residual(self, x, parameter):
        self.Set(x, parameter)
        self.solver.ComputeNewtonResidual(self.mbs, self.settings)
        return np.array(self.solver.GetSystemResidual())

    def Jacobian(self, x, parameter):
        """the Jacobian R_x, and R_parameter by a finite difference"""
        self.Set(x, parameter)
        self.solver.ComputeNewtonJacobian(self.mbs, self.settings)
        J = np.array(self.solver.GetSystemJacobian())
        h = 1e-7*max(1., abs(parameter))
        Rp = (self.Residual(x, parameter + h) - self.Residual(x, parameter - h))/(2*h)
        return (J, Rp)

    def Stability(self, J):
        """the number of eigenvalues with negative real part of the stiffness matrix, in the null space of the
        constraint Jacobian, and the eigenvalues sorted by their real parts"""
        (n2, n1) = (self.n2, self.n1)
        K = J[:n2, :n2]
        if self.nAE > 0:
            C = J[n2 + n1:, :n2]
            (U, S, Vt) = np.linalg.svd(C)
            rank = int(np.sum(S > 1e-12*max(1., S[0]))) if len(S) else 0
            N = Vt[rank:].T
            K = N.T @ K @ N
        values = np.linalg.eigvals(K)
        values = np.sort(values.real)
        return (int(np.sum(values < 0.)), values)

    def SpecialType(self, kind, z):
        return kind

    def PointAccepted(self, z):
        self.Set(z[:-1], z[-1])
        self.sensorValues.append([np.array(self.mbs.GetSensorValues(s, configuration=exudyn.ConfigurationType.Current),
                                           dtype=float).flatten() for s in self.sensorNumbers])


@docmeta(author='Johannes Gerstmayr', date='2026-12-05')
def ContinuationOfEquilibria(mbs, SetParameter, parameterStart, parameterEnd, stepSize, maxSteps=1000,
                             minStepSize=None, maxStepSize=None, coordinateScale=None, tolerance=1e-10,
                             maxIterations=12, computeStability=True, sensorNumbers=[], simulationSettings=None):
    """the branch of static equilibria R(q, p) = 0 of a model over a parameter p, followed by the pseudo arc length
    method, also around limit points (folds), where the load passes a maximum and the branch turns back, as in a
    snap-through; along the branch the stability, and the limit and branch points where it changes

    Each step predicts along the tangent of the branch and corrects by Newton on the residual of the static solver
    together with the arc-length condition; the step size follows the number of Newton iterations. The residual, the
    Jacobian (the tangent stiffness) and the constraints are those of SolveStatic, at the load factor 1, the derivative
    by the parameter is taken by a central difference. The arc length is measured in units of the parameter,
    ds^2 = dp^2 + |dq|^2/coordinateScale^2, with q the ODE2 and ODE1 coordinates. Stability: the number of negative
    eigenvalues of the tangent stiffness in the null space of the constraint Jacobian, which is the number of unstable
    directions of a conservative system; a limit point is where it changes and the parameter turns back, a branch
    point (a bifurcation, e.g. buckling) where it changes and the parameter goes on. Both are located on the branch
    between two steps, a limit point where dp/ds and a branch point where the eigenvalue passes zero. The matrices are dense: for models up to some hundred coordinates. The branch that starts at a branch point is not
    followed; an imperfection, e.g. a small transverse load, turns the branch point into a limit point or a smooth
    branch.

    Args:
        mbs: the assembled MainSystem; the initial values are the start of the Newton iteration of the first point;
            the initial values are not changed
        SetParameter: a function SetParameter(mbs, value) that sets the parameter in the model, e.g. by
            mbs.SetLoadParameter(load, 'loadVector', [0, -value, 0]) or a value that a user function reads from
            mbs.variables
        parameterStart: the parameter of the first point, an equilibrium found by Newton from the initial values
        parameterEnd: the branch is followed until the parameter passes this value (at its side of parameterStart)
        stepSize: the first step of the arc length, in units of the parameter
        maxSteps: the most steps
        minStepSize: the smallest step; None: stepSize*1e-4; the continuation stops with a warning below it
        maxStepSize: the largest step; None: 10*stepSize
        coordinateScale: the norm of the coordinates that counts like a unit of the parameter in the arc length; None:
            the norm of dq/dp at the first point, so that the first steps change the parameter and the coordinates
            alike; 1 if this is zero
        tolerance: Newton converged if the step of the coordinates and the parameter, in the norm of the arc length,
            is below tolerance times the norm of the point (1 at least)
        maxIterations: the most Newton iterations of a step before it is halved
        computeStability: if True, the eigenvalues of the reduced tangent stiffness at every point (dense), giving the
            unstable directions and the limit and branch points
        sensorNumbers: sensors that are evaluated at every point (in the current configuration)
        simulationSettings: exu.SimulationSettings for the static solver (Newton numerical differentiation, the loads
            Jacobian); staticSolver.useLoadFactor, stabilizerODE2term and linearSolver.scaleConstraints are set here
            and set back; None: default settings

    Returns:
        :dict: 'parameter': the parameter at the points (numpy array); 'coordinates': the ODE2 coordinates (one row per
            point); 'algebraicCoordinates': the Lagrange multipliers; 'sensorValues': for each sensor of
            sensorNumbers an array with a row per point; 'unstableDirections': the number per point (-1 without
            computeStability); 'specialPoints': a list of dicts with 'type' ('limit' or 'branch'), 'parameter',
            'coordinates' and 'index' (the point after it); 'arcLength': the arc length at the points

    Example:
        #a load F on the apex of a shallow truss, by mbs.SetLoadParameter
        def SetForce(mbs, value):
            mbs.SetLoadParameter(load, 'loadVector', [0, -value, 0])
        result = exudyn.nonlinearDynamics.ContinuationOfEquilibria(mbs, SetForce, 0., 2000., stepSize=50.)
        print(result['specialPoints'])  #the limit points of the snap-through
        plt.plot(-result['coordinates'][:, 1], result['parameter'])
    """
    if simulationSettings is None:
        simulationSettings = exudyn.SimulationSettings()
    if stepSize <= 0:
        raise ValueError('ContinuationOfEquilibria: stepSize must be positive')
    if minStepSize is None:
        minStepSize = 1e-4*stepSize
    if maxStepSize is None:
        maxStepSize = 10*stepSize
    if not mbs.systemIsConsistent:
        raise ValueError('ContinuationOfEquilibria: mbs is not assembled; call mbs.Assemble() first')

    stored = (simulationSettings.staticSolver.useLoadFactor, simulationSettings.staticSolver.stabilizerODE2term,
              simulationSettings.linearSolver.scaleConstraints, simulationSettings.staticSolver.verboseMode,
              simulationSettings.solution.file.write, simulationSettings.solution.sensors.active)
    simulationSettings.staticSolver.useLoadFactor = False #the parameter is the load
    simulationSettings.staticSolver.stabilizerODE2term = 0.
    simulationSettings.linearSolver.scaleConstraints = False #the AE rows of the Jacobian as those of the residual
    simulationSettings.staticSolver.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.active = False
    try:
        system = _StaticSystem(mbs, SetParameter, simulationSettings, sensorNumbers)
        branch = _ArcLength(system, parameterStart, parameterEnd, stepSize, maxSteps, minStepSize, maxStepSize,
                            coordinateScale, tolerance, maxIterations, computeStability)
    finally:
        (simulationSettings.staticSolver.useLoadFactor, simulationSettings.staticSolver.stabilizerODE2term,
         simulationSettings.linearSolver.scaleConstraints, simulationSettings.staticSolver.verboseMode,
         simulationSettings.solution.file.write, simulationSettings.solution.sensors.active) = stored
        SetParameter(mbs, parameterStart)
    (points, n2, nq) = (branch['points'], system.n2, system.n2 + system.n1)
    return {'parameter': points[:, -1], 'coordinates': points[:, :n2], 'algebraicCoordinates': points[:, nq:-1],
            'sensorValues': [np.array(v) for v in zip(*system.sensorValues)] if sensorNumbers else [],
            'unstableDirections': branch['unstableDirections'], 'arcLength': branch['arcLength'],
            'specialPoints': [{'type': p['type'], 'parameter': p['z'][-1], 'coordinates': p['z'][:n2],
                               'index': p['index']} for p in branch['specialPoints']]}


def _Newton(system, x, p, tolerance, maxIterations):
    """Newton at the fixed parameter p from x; (x, iterations), or (None, maxIterations) without convergence"""
    x = np.array(x, dtype=float)
    mask = system.metric > 0
    for i in range(maxIterations):
        (J, Rp) = system.Jacobian(x, p)
        try:
            dx = np.linalg.solve(J, system.Residual(x, p))
        except np.linalg.LinAlgError:
            break
        x -= dx
        if cMath.norm(dx[mask]) <= tolerance*max(1., cMath.norm(x[mask])):
            return (x, i + 1)
    return (None, maxIterations)


def _ArcLength(system, parameterStart, parameterEnd, stepSize, maxSteps, minStepSize, maxStepSize, coordinateScale,
               tolerance, maxIterations, computeStability):
    """the pseudo arc-length continuation of the solutions x of system.Residual(x, p) = 0 over p, with the special
    points where system.Stability changes its count; system is a _StaticSystem or a _ShootingSystem; returns the points
    z = [x, p], the counts, the arc lengths and the special points with their z"""
    p = float(parameterStart)
    direction = 1. if parameterEnd >= parameterStart else -1.
    (x, iterations) = _Newton(system, system.InitialGuess(), p, tolerance, maxIterations)
    if x is None:
        raise ValueError(system.name + ': no solution at parameterStart = ' + str(p) + ' found by Newton from the '
                         'initial values')
    (J, Rp) = system.Jacobian(x, p)
    dxdp = -np.linalg.solve(J, Rp)
    mask = system.metric > 0
    if coordinateScale is None:
        coordinateScale = cMath.norm(dxdp[mask])
        if not coordinateScale > 0:
            coordinateScale = 1.
    weights = np.r_[system.metric/coordinateScale**2, 1.] #ds^2 = z^T W z, z = [x, p]

    def Normalized(t):
        return t/np.sqrt(t @ (weights*t))

    def Corrector(z, t, h):
        """the point at the arc length h from z along the tangent t: predictor and Newton; (point, iterations) or
        (None, iterations) if Newton fails"""
        zNew = z + h*t
        for i in range(maxIterations):
            (J, Rp) = system.Jacobian(zNew[:-1], zNew[-1])
            A = np.block([[J, Rp[:, None]], [(weights*t)[None, :]]])
            b = np.concatenate([system.Residual(zNew[:-1], zNew[-1]), [(weights*t) @ (zNew - z) - h]])
            try:
                dz = np.linalg.solve(A, b)
            except np.linalg.LinAlgError:
                return (None, i + 1)
            zNew -= dz
            if np.sqrt(dz @ (weights*dz)) <= tolerance*max(1., np.sqrt(zNew @ (weights*zNew))):
                return (zNew, i + 1)
        return (None, maxIterations)

    def PointData(z, tPrevious):
        """the tangent [dx, dp]/ds at the point z, oriented as tPrevious, and the stability"""
        (J, Rp) = system.Jacobian(z[:-1], z[-1])
        A = np.block([[J, Rp[:, None]], [(weights*tPrevious)[None, :]]])
        b = np.zeros(len(z)); b[-1] = 1.
        t = Normalized(np.linalg.solve(A, b))
        (count, values) = system.Stability(J) if computeStability else (-1, None)
        return (t, count, values)

    z = np.concatenate([x, [p]])
    t = Normalized(direction*np.concatenate([dxdp, [1.]]))
    (t, count, values) = PointData(z, t)
    system.PointAccepted(z)
    (points, tangents, arcLengths, counts, eigenvalues) = ([z], [t], [0.], [count], [values])

    h = stepSize
    for step in range(maxSteps):
        if direction*(z[-1] - parameterEnd) > 0:
            break
        (zNew, iterations) = Corrector(z, t, h)
        while zNew is None and h >= 2*minStepSize:
            h *= 0.5
            (zNew, iterations) = Corrector(z, t, h)
        if zNew is None:
            exudyn.diagnostics.Warn('nonlinearDynamics.continuation', system.name + ': Newton failed down to '
                                    'the step size minStepSize at parameter = ' + str(z[-1]) + '; the branch ends here')
            break
        (t, count, values) = PointData(zNew, t)
        z = zNew
        system.PointAccepted(z)
        (points, tangents, arcLengths, counts, eigenvalues) = (points + [z], tangents + [t], arcLengths + [arcLengths[-1] + h],
                                                              counts + [count], eigenvalues + [values])
        h = min(maxStepSize, max(minStepSize, h*min(2., max(0.5, 4./iterations)))) #4 iterations as the aim

    #the limit and branch points, where the count of unstable directions changes, by the regula falsi on the arc length
    #from the point before: for a limit point the zero of dp/ds, for a branch point that of the eigenvalue that changes
    special = []
    for k in range(1, len(points) if computeStability else 0):
        (a, b) = (counts[k-1], counts[k])
        if a == b:
            continue
        kind = 'limit' if tangents[k-1][-1]*tangents[k][-1] < 0 else 'branch'
        def Indicator(t, values):
            return t[-1] if kind == 'limit' else values[min(a, b)]
        (s0, s1) = (0., arcLengths[k] - arcLengths[k-1])
        (g0, g1) = (Indicator(tangents[k-1], eigenvalues[k-1]), Indicator(tangents[k], eigenvalues[k]))
        #without convergence (e.g. a step that jumped to another branch), the linear interpolation between the points
        f = g0/(g0 - g1) if g0 != g1 else 0.5
        zLinear = points[k-1] + f*(points[k] - points[k-1])
        side = 0
        for i in range(30):
            s = s0 + (s1 - s0)*g0/(g0 - g1) if g0 != g1 else 0.5*(s0 + s1)
            (zs, iterations) = Corrector(points[k-1], tangents[k-1], s)
            if zs is None:
                zs = zLinear
                break
            (ts, count, values) = PointData(zs, tangents[k-1])
            g = Indicator(ts, values)
            if g*g0 > 0:
                (s0, g0) = (s, g)
                g1 *= 0.5 if side == -1 else 1. #Illinois: the end that stays twice is halved
                side = -1
            else:
                (s1, g1) = (s, g)
                g0 *= 0.5 if side == 1 else 1.
                side = 1
            if s1 - s0 <= 1e-10*(arcLengths[k] - arcLengths[k-1]) or g == 0.:
                break
        special.append({'type': system.SpecialType(kind, zs), 'z': zs, 'index': k})

    return {'points': np.array(points), 'unstableDirections': np.array(counts), 'arcLength': np.array(arcLengths),
            'specialPoints': special}


class _ShootingSystem:
    """the shooting residual Phi_T(x0) - x0 of an assembled mbs without constraints: x0 = [ODE2, ODE2_t, ODE1] the
    state at t = 0, Phi_T the simulation over the period T in numberOfSteps constant steps; for an autonomous system T
    is an unknown and the component phaseComponent of x0 is held at its initial value, so that the unknowns are
    y = [x0 without that component, T]; the monodromy matrix dPhi_T/dx0 by central differences; the interface of a
    system for _ArcLength"""
    def __init__(self, name, mbs, SetParameter, period, autonomous, phaseComponent, numberOfSteps, simulationSettings,
                 solverType, sensorNumbers):
        self.name = name
        self.mbs = mbs
        self.SetParameter = SetParameter
        self.period = period
        self.autonomous = autonomous
        self.numberOfSteps = numberOfSteps
        self.settings = simulationSettings
        self.solverType = solverType
        self.sensorNumbers = sensorNumbers
        self.state = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
        if len(self.state[3]) > 0:
            raise ValueError(name + ': the model has algebraic equations (constraints), which shooting does not '
                             'support; a model in minimal coordinates, e.g. by ObjectKinematicTree')
        self.x0 = np.concatenate([self.state[0], self.state[1], self.state[2]]).astype(float)
        n = len(self.x0)
        if n == 0:
            raise ValueError(name + ': the model has no ODE2 or ODE1 coordinates')
        self.free = np.ones(n, dtype=bool)
        if autonomous:
            if phaseComponent is None:
                phaseComponent = len(self.state[0]) if len(self.state[0]) > 0 else 0 #the first velocity
            if not 0 <= phaseComponent < n:
                raise ValueError(name + ': phaseComponent must be in the range 0 to ' + str(n - 1))
            self.free[phaseComponent] = False
        self.metric = np.ones(int(np.sum(self.free)) + int(autonomous))
        self.lastPoint = None #the point (y, p) of the last Jacobian, with its monodromy matrix and sensor data
        self.points = [] #per accepted point: (x0, T, multipliers, sensor data)

    def InitialGuess(self):
        y = self.x0[self.free]
        return np.r_[y, self.period] if self.autonomous else y

    def Split(self, y, p):
        """the full state x0 and the period of the unknowns y"""
        x = self.x0.copy()
        if self.autonomous:
            x[self.free] = y[:-1]
            return (x, y[-1])
        x[self.free] = y
        return (x, self.period(p) if callable(self.period) else self.period)

    def Flow(self, x, T, p, record=False):
        """the state after the period T from x at t = 0"""
        if not T > 0:
            raise ValueError(self.name + ': the period became ' + str(T) + '; a better initial guess of it')
        self.SetParameter(self.mbs, p)
        _SetStateVector(self.mbs, x, self.state)
        _Simulate(self.mbs, self.settings, self.solverType, 0., T, T/self.numberOfSteps)
        if record:
            self.sensorData = [np.array(self.mbs.GetSensorStoredData(s)) for s in self.sensorNumbers]
        return _StateVector(self.mbs)[0]

    def Residual(self, y, p):
        (x, T) = self.Split(y, p)
        return self.Flow(x, T, p) - x

    def Jacobian(self, y, p):
        (x, T) = self.Split(y, p)
        end = self.Flow(x, T, p, record=True)
        n = len(x)
        M = np.zeros((n, n))
        for i in range(n):
            h = 1e-6*max(1., abs(x[i]))
            (xPlus, xMinus) = (x.copy(), x.copy())
            xPlus[i] += h
            xMinus[i] -= h
            M[:, i] = (self.Flow(xPlus, T, p) - self.Flow(xMinus, T, p))/(2*h)
        J = (M - np.eye(n))[:, self.free]
        if self.autonomous:
            h = 1e-6*T
            J = np.c_[J, (self.Flow(x, T + h, p) - self.Flow(x, T - h, p))/(2*h)]
        h = 1e-7*max(1., abs(p))
        Rp = (self.Residual(y, p + h) - (end - x))/h
        multipliers = np.linalg.eigvals(M)
        self.lastPoint = (np.array(y), p, multipliers, self.sensorData)
        return (J, Rp)

    def Multipliers(self, z):
        """the Floquet multipliers and the sensor data of the point z = [y, p]"""
        if self.lastPoint is None or not (np.array_equal(self.lastPoint[0], z[:-1]) and self.lastPoint[1] == z[-1]):
            self.Jacobian(z[:-1], z[-1])
        return self.lastPoint[2:]

    def Nontrivial(self, multipliers):
        """the multipliers without the one at 1 of an autonomous system, which belongs to the shift along the orbit"""
        if not self.autonomous:
            return multipliers
        return np.delete(multipliers, np.argmin(abs(multipliers - 1.)))

    def Stability(self, J):
        """the number of multipliers outside the unit circle, and 1 - |multiplier| sorted"""
        values = np.sort(1. - abs(self.Nontrivial(self.lastPoint[2])))
        return (int(np.sum(values < 0.)), values)

    def SpecialType(self, kind, z):
        """limit: a multiplier through +1 where the parameter turns back; otherwise by the multiplier on the unit
        circle: branch at +1, periodDoubling at -1, NeimarkSacker for a complex pair"""
        if kind == 'limit':
            return kind
        multipliers = self.Nontrivial(self.Multipliers(z)[0])
        angle = abs(np.angle(multipliers[np.argmin(abs(abs(multipliers) - 1.))]))
        if angle < 0.1:
            return 'branch'
        return 'periodDoubling' if angle > np.pi - 0.1 else 'NeimarkSacker'

    def PointAccepted(self, z):
        (multipliers, sensorData) = self.Multipliers(z)
        (x, T) = self.Split(z[:-1], z[-1])
        self.points.append((x, T, multipliers, sensorData))

    def Result(self, z):
        """the dict of one point z = [y, p]"""
        (multipliers, sensorData) = self.Multipliers(z)
        (x, T) = self.Split(z[:-1], z[-1])
        return {'parameter': z[-1], 'state': x, 'period': T, 'multipliers': multipliers}


def _ShootingSettings(simulationSettings):
    """the settings for the simulations of shooting, and the function that sets back the changed ones"""
    if simulationSettings is None:
        simulationSettings = exudyn.SimulationSettings()
        simulationSettings.solution.file.write = False
        simulationSettings.timeIntegration.verboseMode = 0
    (it, solution) = (simulationSettings.timeIntegration, simulationSettings.solution)
    stored = (it.automaticStepSize, solution.sensors.writePeriod)
    it.automaticStepSize = False #a smooth map Phi_T: the same steps for every simulation
    solution.sensors.writePeriod = 0. #the sensors at every step
    def Restore():
        (it.automaticStepSize, solution.sensors.writePeriod) = stored
    return (simulationSettings, Restore)


@docmeta(author='Johannes Gerstmayr', date='2026-12-06')
def PeriodicSolution(mbs, period, numberOfSteps=200, autonomous=False, phaseComponent=None, tolerance=1e-10,
                     maxIterations=20, sensorNumbers=[], simulationSettings=None,
                     solverType=exudyn.DynamicSolverType.RK44):
    """a periodic solution of a model by shooting, and its stability by the Floquet multipliers: the state x0 at t = 0
    for which the simulation over one period T ends in x0 again, found by Newton on Phi_T(x0) - x0 = 0; Phi_T is the
    simulation of numberOfSteps constant steps, its Jacobian by x0, the monodromy matrix, is computed by central
    differences, two simulations per state coordinate

    The state is [ODE2, ODE2_t, ODE1]; models with algebraic equations (constraints) are not supported. A periodically
    excited model (the excitation in time starts at t = 0) has the period of its excitation, or a multiple of it for a
    subharmonic solution. For an autonomous system (a self-excited oscillation, a limit cycle) the period is an
    unknown, and the component phaseComponent of the state is held at its value in the initial values (the phase
    condition), so that the orbit must pass this value, e.g. the velocity 0 at a maximum of the position. The Floquet
    multipliers are the eigenvalues of the monodromy matrix: the solution is stable if all lie inside the unit circle;
    an autonomous system has one multiplier at 1, which is not counted. The matrices are dense and every Newton step
    costs two simulations per state coordinate: for models up to some tens of states. Nonsmooth models (impacts,
    friction with sticking) give a monodromy matrix only with care at the switching points.

    Args:
        mbs: the assembled MainSystem; its initial values are the initial guess of x0; they are set back at the end
        period: the period, or for autonomous=True its initial guess
        numberOfSteps: the steps per period; Phi_T is a map of these steps, so the solution has the error of the
            integrator with this step size
        autonomous: True for a system without excitation in time: the period is an unknown
        phaseComponent: for autonomous=True, the index of the state component held fixed; None: the first ODE2
            velocity, or the first ODE1 coordinate without ODE2 coordinates
        tolerance: Newton converged if its step is below tolerance times the norm of the unknowns (1 at least)
        maxIterations: the most Newton iterations
        sensorNumbers: sensors with storeInternal=True; their stored data over the period of the solution is returned
        simulationSettings: exu.SimulationSettings for the solver; the start time, end time, number of steps,
            automaticStepSize and solution.sensors.writePeriod (0, every step) are set here and set back afterwards;
            None: default settings, no solution file
        solverType: an exudyn.DynamicSolverType; default RK44, accurate for smooth models

    Returns:
        :dict: 'state': x0, the state [ODE2, ODE2_t, ODE1] at t = 0; 'period': T; 'multipliers': the Floquet
            multipliers (complex numpy array); 'stable': True if all multipliers (without the one at 1 of an autonomous
            system) lie inside the unit circle; 'iterations': the Newton iterations; 'sensorValues': for each sensor of
            sensorNumbers its stored data over the period, rows [t, values...]

    Example:
        #the limit cycle of a van der Pol oscillator; the initial values near the cycle, with the velocity 0
        result = exudyn.nonlinearDynamics.PeriodicSolution(mbs, period=6.5, numberOfSteps=500, autonomous=True)
        print(result['period'], result['multipliers'])
    """
    if not mbs.systemIsConsistent:
        raise ValueError('PeriodicSolution: mbs is not assembled; call mbs.Assemble() first')
    (simulationSettings, Restore) = _ShootingSettings(simulationSettings)
    initial = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
    try:
        system = _ShootingSystem('PeriodicSolution', mbs, lambda mbs, p: None, period, autonomous, phaseComponent,
                                 numberOfSteps, simulationSettings, solverType, sensorNumbers)
        (y, iterations) = _Newton(system, system.InitialGuess(), 0., tolerance, maxIterations)
        if y is None:
            raise ValueError('PeriodicSolution: Newton did not converge in ' + str(maxIterations) + ' iterations; a '
                             'better initial guess of the state (initial values) or of the period')
        z = np.r_[y, 0.]
        result = system.Result(z)
        (multipliers, sensorData) = system.Multipliers(z)
    finally:
        Restore()
        mbs.systemData.SetSystemState(initial, exudyn.ConfigurationType.Initial)
    result.pop('parameter')
    result['stable'] = bool(np.all(abs(system.Nontrivial(multipliers)) < 1.))
    result['iterations'] = iterations
    result['sensorValues'] = sensorData
    return result


@docmeta(author='Johannes Gerstmayr', date='2026-12-06')
def ContinuationOfPeriodicSolutions(mbs, SetParameter, parameterStart, parameterEnd, stepSize, period,
                                    numberOfSteps=200, autonomous=False, phaseComponent=None, maxSteps=1000,
                                    minStepSize=None, maxStepSize=None, coordinateScale=None, tolerance=1e-10,
                                    maxIterations=12, sensorNumbers=[], simulationSettings=None,
                                    solverType=exudyn.DynamicSolverType.RK44):
    """the branch of periodic solutions of a model over a parameter, by shooting (see PeriodicSolution) and the pseudo
    arc length (see ContinuationOfEquilibria), e.g. the frequency response of a nonlinear oscillator through its fold
    points; along the branch the Floquet multipliers, and the special points where one of them crosses the unit circle

    The unknowns are the state x0 at t = 0, for an autonomous system also the period. The special points are located
    between two points of the branch as in ContinuationOfEquilibria and are of the types: 'limit', a multiplier
    through +1 where the parameter turns back (the jump of a frequency response); 'branch', a multiplier through +1
    where it goes on (a symmetry breaking); 'periodDoubling', a multiplier through -1, where a solution of twice the
    period branches off; 'NeimarkSacker', a complex pair through the unit circle, where a quasi-periodic motion starts.
    The branches that start at these points are not followed.

    Args:
        mbs: the assembled MainSystem; its initial values are the initial guess of the first periodic solution; they
            are set back at the end
        SetParameter: a function SetParameter(mbs, value) that sets the parameter in the model, e.g. by
            mbs.symbolicVariables.Set('Omega', value) for a symbolic user function, or a value that a Python user
            function reads from mbs.variables
        parameterStart: the parameter of the first point, a periodic solution found by Newton from the initial values
        parameterEnd: the branch is followed until the parameter passes this value (at its side of parameterStart)
        stepSize: the first step of the arc length, in units of the parameter
        period: the period: a number, or a function period(parameter) if the parameter changes it, e.g.
            lambda Omega: 2*np.pi/Omega for the excitation frequency; for autonomous=True the initial guess
        numberOfSteps: the steps per period
        autonomous: True for a system without excitation in time: the period is an unknown
        phaseComponent: for autonomous=True, the index of the state component held at its initial value, see
            PeriodicSolution
        maxSteps, minStepSize, maxStepSize, coordinateScale, tolerance, maxIterations: as in ContinuationOfEquilibria;
            the coordinates in the arc length are x0 and, for an autonomous system, the period
        sensorNumbers: sensors with storeInternal=True; their stored data over the period at each point is returned
        simulationSettings: exu.SimulationSettings for the solver; the start time, end time, number of steps,
            automaticStepSize and solution.sensors.writePeriod (0, every step) are set here and set back afterwards;
            None: default settings, no solution file
        solverType: an exudyn.DynamicSolverType; default RK44

    Returns:
        :dict: 'parameter': the parameter at the points (numpy array); 'states': the state x0 [ODE2, ODE2_t, ODE1],
            one row per point; 'period': the period per point; 'multipliers': the Floquet multipliers, one row per
            point; 'unstableDirections': the number of multipliers outside the unit circle per point; 'specialPoints':
            a list of dicts with 'type', 'parameter', 'state', 'period', 'multipliers' and 'index' (the point after
            it); 'arcLength': the arc length at the points; 'sensorValues': for each sensor of sensorNumbers a list
            with its stored data over the period per point, rows [t, values...]

    Example:
        #the frequency response of a Duffing oscillator, the excitation frequency a symbolic variable 'Omega'
        def SetOmega(mbs, value):
            mbs.symbolicVariables.Set('Omega', value)
        result = exudyn.nonlinearDynamics.ContinuationOfPeriodicSolutions(mbs, SetOmega, 0.5, 2., stepSize=0.05,
                                        period=lambda Omega: 2*np.pi/Omega, sensorNumbers=[sensor])
        amplitude = [np.max(abs(data[:, 1])) for data in result['sensorValues'][0]]
        plt.plot(result['parameter'], amplitude)
    """
    if stepSize <= 0:
        raise ValueError('ContinuationOfPeriodicSolutions: stepSize must be positive')
    if minStepSize is None:
        minStepSize = 1e-4*stepSize
    if maxStepSize is None:
        maxStepSize = 10*stepSize
    if not mbs.systemIsConsistent:
        raise ValueError('ContinuationOfPeriodicSolutions: mbs is not assembled; call mbs.Assemble() first')
    (simulationSettings, Restore) = _ShootingSettings(simulationSettings)
    initial = mbs.systemData.GetSystemState(exudyn.ConfigurationType.Initial)
    try:
        system = _ShootingSystem('ContinuationOfPeriodicSolutions', mbs, SetParameter, period, autonomous,
                                 phaseComponent, numberOfSteps, simulationSettings, solverType, sensorNumbers)
        branch = _ArcLength(system, parameterStart, parameterEnd, stepSize, maxSteps, minStepSize, maxStepSize,
                            coordinateScale, tolerance, maxIterations, True)
        special = []
        for p in branch['specialPoints']:
            point = system.Result(p['z'])
            point.update({'type': p['type'], 'index': p['index']})
            special.append(point)
    finally:
        Restore()
        mbs.systemData.SetSystemState(initial, exudyn.ConfigurationType.Initial)
        SetParameter(mbs, parameterStart)
    return {'parameter': branch['points'][:, -1], 'states': np.array([p[0] for p in system.points]),
            'period': np.array([p[1] for p in system.points]),
            'multipliers': np.array([p[2] for p in system.points]),
            'unstableDirections': branch['unstableDirections'], 'specialPoints': special,
            'arcLength': branch['arcLength'],
            'sensorValues': [[p[3][k] for p in system.points] for k in range(len(sensorNumbers))]}
