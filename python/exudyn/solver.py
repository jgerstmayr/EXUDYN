#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The solver module provides interfaces to static, dynamic and eigenvalue solvers.
#           Most of the solvers are implemented inside the C++ core.
#
# Author:   Johannes Gerstmayr 
# Date:     2020-12-02
# Notes:    Solver functions are included directly in exudyn and can be used with mbs.SolveStatic(...)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#import is necessary, otherwise the solvers cannot be called
from exudyn.misc.docmeta import docmeta
import numpy as np
import exudyn
import exudyn.cMath as cMath
from exudyn.misc.extensionRegistry import extends

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'solverCheckMemoryAllocations', 'solverCheckMemoryAllocationsThreshold', 'SolverErrorMessage',
    'SolveStatic', 'SolveKinematic', 'SolveDynamic', 'SolverSuccess', 'DeactivateWritingOfSolvers',
    'RestoreSimulationSettings', 'UseSparseLinearSolver', 'SparseFactorization', 'ComputeActuatorLoads', 'ComputeLinearizedSystem',
    'ComputeODE2Eigenvalues', 'ComputeLinearizedMotion', 'ComputeSystemDegreeOfFreedom',
    'CheckSolverInfoStatistics',
    ]

solverCheckMemoryAllocations = True #False: no warning solver.memoryAllocations after SolveDynamic
solverCheckMemoryAllocationsThreshold = 100000 #threshold for the warning on too many allocations during solving

def SolverErrorMessage(solver, mbs, isStatic=False, 
                       showCausingObjects=True, showCausingNodes=True, showHints=True):
    """(internal) helper function for unique error and helper messages
    """
    s = ''
    s += '\n******************************\n'
    if isStatic:
        s += 'STATIC SOLVER FAILED:\n'
    else:        
        s += 'DYNAMIC SOLVER FAILED:\n'

    massMatrixNotInvertible = solver.conv.massMatrixNotInvertible
    linearSolverFailed = solver.conv.linearSolverFailed
    causingRow = solver.conv.linearSolverCausingRow
    newtonFailed = solver.conv.stepReductionFailed or solver.conv.newtonSolutionDiverged

    if showHints:
        s += '  POSSIBLE REASONS for solver abort:\n'
        if linearSolverFailed:
            s += '  * unused node or no equations supplied for node\n'
            s += '  * redundant definition of constraints\n'
        if (solver.conv.stepReductionFailed and (not solver.conv.newtonSolutionDiverged)
            and solver.conv.residual < 1e-3): #indicates that solution is not very wrong
            s += '  * your tolerances (in newton) may be too tight, see solutions below\n'
            
        s += '  * inconsistent or inappropriate initial conditions\n'
        s += '  * system is nearly singular due to high (penalty) stiffness or singularities in your system\n'
        if isStatic:
            s += '  * static problem has unconstrained coordinates (that can move freely)\n'
            if newtonFailed:
                s += '  * the system is very nonlinear and thus requires smaller (load) steps\n'
        else:
            if newtonFailed:
                s += '  * too large step size, which prevents Newton to converge\n'
            if linearSolverFailed:
                s += '  * singular mass matrix (no mass/inertia assigned?)\n'

        s += '  -------------------\n'
        s += '  POSSIBLE SOLUTIONS:\n'
        s += '  * check your Python model!\n'
        s += '  * check the causing nodes, objects, connectors, etc.\n'
        s += '  * check your nodes, objects, connectors, and markers\n'
        s += '  * change solver and solver settings (e.g. change index 3/index 2 solver)\n'
        s += '  * try linearSolver.ignoreSingularJacobian and EigenDense solver type in case of redundant constraints\n'
        s += '  * for small systems (<1000 coordinates), try mbs. ComputeSystemDegreeOfFreedom() to check system\n'
        s += '  * step-by-step remove constraints, until you find the causing item\n'
        s += '  * step-by-step remove objects and nodes, until you find the causing item\n'
        s += '  * check joint axes (using visualization), which may be incompatible\n'
        s += '  * use lower (penalty) stiffness factors\n'
        if newtonFailed:
            if isStatic:
                s += '  * adjust your tolerances: the newton solver may not be able to reach the relative or absolute tolerance, so increase them, e.g., staticSolver.newton.absoluteTolerance; if no loads are applied, usually absolute tolerances should be around 1e-5 to 1e-2\n'
            else:
                s += '  * adjust your tolerances: the newton solver may not be able to reach the relative or absolute tolerance, so increase them, e.g., timeIntegration.newton.absoluteTolerance; if no loads are applied, usually absolute tolerances should be around 1e-5 to 1e-2\n'
            s += '  * use smaller step size or load steps\n'
            s += '  * use adaptiveStep to reduce step size in static or dynamic simulation\n'
            s += '  * adjust the way you initialize your model and how to apply loads, etc.\n'
        s += '  * report error, clearly describing (a minimal description) of your problem, at reply.exudyn@gmail.com\n'
    else:
        s += "  use showHints=True to show helpful information\n"
    s += '******************************\n'
    
    nODE2 = solver.GetODE2size()
    nODE1 = solver.GetODE1size()
    nAE = solver.GetAEsize()
    nSys = nODE2+nODE1+nAE

    causingObjects = []
    if linearSolverFailed and causingRow >=0 and causingRow < nSys:
        s+="The causing system equation "+str(causingRow)+" belongs to a "
        if causingRow < nODE2:
            s+="ODE2 coordinate"
        elif causingRow < nODE2+nODE1:
            s+="ODE1 coordinate"
        else:
            s+="algebraic variable (Lagrange multiplier)"
        s+='\n'

        if showCausingObjects:
            for objectIndex in range(mbs.systemData.NumberOfObjects()):
                ltg = mbs.systemData.GetObjectLTGODE2(objectIndex)
                addObject = False
                if causingRow in ltg:
                    addObject = True
                ltg = mbs.systemData.GetObjectLTGODE1(objectIndex)
                if causingRow - (nODE2) in ltg:
                    addObject = True
                ltg = mbs.systemData.GetObjectLTGAE(objectIndex)
                if causingRow - (nODE2+nODE1) in ltg:
                    addObject = True

                if addObject and (objectIndex not in causingObjects):
                    causingObjects += [objectIndex]
            s+="Potential object number(s) causing linear solver to fail: "+str(causingObjects)+"\n"
            for i in causingObjects:
                oDict = mbs.GetObject(i)
                s += "    object "+str(i)+", name='"+oDict['name']+"', type="+ str(oDict['objectType']) +"\n"

    if massMatrixNotInvertible:
        s+='The mass matrix is not to invertable; check that every node/coordinate has appropriate mass!'

    return s


def _SolverFailed(solver, mbs, functionName, isStatic, showCausingItems, showHints, exception=None):
    """(internal) a failed solve: without an exception, raise SolverError with what the solver reports and the
    reasons and remedies of SolverErrorMessage; with one, add them to it as a note, which the traceback shows, and
    let the caller raise it - so the exception carries the whole message and nothing is printed (#1977);
    a KeyboardInterrupt is CTRL-C, not a failure, and gets no note"""
    if isinstance(exception, KeyboardInterrupt): #(#3628)
        return
    message = SolverErrorMessage(solver, mbs, isStatic=isStatic, showCausingObjects=showCausingItems,
                                 showCausingNodes=showCausingItems, showHints=showHints)
    if exception is None:
        report = solver.GetErrorString().strip()
        raise exudyn.SolverError(functionName + ' terminated' + (': ' + report if report else '') + message)
    if hasattr(exception, 'add_note'): #Python 3.11 and later
        exception.add_note(message)
    else:
        exudyn.Print(message)


@extends(exudyn.MainSystem)
def SolveStatic(mbs, simulationSettings = None, 
                updateInitialValues = False,
                storeSolver = True,
                showHints = False,
                showCausingItems = True,
                autoAssemble = True,
                ) -> bool:
    """solves the static mbs problem using simulationSettings; see MainSolverStatic, [Section](#sec:MainSolverStatic), for further details of the static solver; mbs.SolveStatic(...) calls this function

    Args:
        mbs: the MainSystem containing the assembled system; note that mbs may be changed upon several runs of this function
        simulationSettings: specific simulation settings out of exu.SimulationSettings(), as described in [Section](#sec:SolutionSettings); use options for newton, discontinuous settings, etc., from staticSolver sub-items
        updateInitialValues: if True, the results are written to initial values, such at a consecutive simulation uses the results of this simulation as the initial values of the next simulation
        storeSolver: if True, the staticSolver object is stored in the mbs.sys dictionary as mbs.sys['staticSolver'], and simulationSettings are stored as mbs.sys['simulationSettings']
        showHints: show additional hints, if solver fails
        showCausingItems: if linear solver fails, this option helps to identify objects, etc. which are related to a singularity in the linearized system matrix
        autoAssemble: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls

    Returns:
        :bool: returns True, if successful, False if fails; if storeSolver = True, mbs.sys contains staticSolver, which allows to investigate solver problems (see [Section](#sec:solverSubstructures) and the items described in [Section](#sec:MainSolverStatic))

    Example:
        import exudyn as exu
        from exudyn.itemInterface import *
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #create simple system:
        ground = mbs.AddObject(ObjectGround())
        mbs.AddNode(NodePoint())
        body = mbs.AddObject(MassPoint(mass=1, nodeNumber=0))
        m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground))
        m1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[m0,m1], stiffness=[100,100,100]))
        mbs.AddLoad(LoadForceVector(markerNumber=m1, loadVector=[10,10,10]))
        mbs.Assemble()
        simulationSettings = exu.SimulationSettings()
        simulationSettings.timeIntegration.endTime = 10
        success = mbs.SolveStatic(simulationSettings, storeSolver = True)
        exu.Print("success =", success)
        exu.Print("iterations = ", mbs.sys['staticSolver'].it)
        exu.Print("pos=", mbs.GetObjectOutputBody(body,localPosition=[0,0,0],
              variableType=exu.OutputVariableType.Position))
    """
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'SolveStatic: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    staticSolver = exudyn.MainSolverStatic()
    if storeSolver:
        mbs.sys['staticSolver'] = staticSolver #copy solver structure to sys variable
        mbs.sys['simulationSettings'] = simulationSettings #link to last simulation settings
    success = False
    try:
        success = staticSolver.SolveSystem(mbs, simulationSettings)
    except BaseException as exception:
        #the exception that reaches here EXPLAINS the failure: an ExudynModelError, an
        #ExudynSolverError for a singular matrix, or the user's own error from a user function (#2534)
        _SolverFailed(staticSolver, mbs, 'SolveStatic', True, showCausingItems, showHints, exception)
        raise
    else:
        if not success:
            #the solver stopped without an exception: no Newton convergence, step size below the
            #minimum. Nothing was raised, so this is the one place that has to name a type
            _SolverFailed(staticSolver, mbs, 'SolveStatic', True, showCausingItems, showHints)

        if updateInitialValues:
            currentState = mbs.systemData.GetSystemState() #get current values
            mbs.systemData.SetSystemState(systemStateList=currentState, configuration = exudyn.ConfigurationType.Initial)


    return success


def _KinematicOutputChannels(mbs, outputs, functionName):
    """(internal) the channels of the outputs of SolveKinematic: per output a function of the current state, the
    selected components, their names and whether the output is a velocity (for the transmission ratios)"""
    velocityTypes = ['Velocity', 'AngularVelocity', 'AngularVelocityLocal', 'Coordinates_t']
    channels = []
    for output in outputs:
        if isinstance(output, (int, np.integer)) or type(output).__name__ == 'SensorIndex':
            output = {'sensor': output}
        if not isinstance(output, dict):
            raise ValueError(functionName + ': an output is a sensor number or a dict, but received ' + str(output))
        unknown = set(output) - {'sensor', 'marker', 'variableType', 'components', 'name'}
        if unknown:
            raise ValueError(functionName + ': unknown keys ' + str(sorted(unknown)) + ' in output ' + str(output) +
                             "; the keys are 'sensor', or 'marker' and 'variableType', and 'components', 'name'")
        if 'sensor' in output:
            sensor = output['sensor']
            Value = lambda sensor=sensor: mbs.GetSensorValues(sensor)
            name = output.get('name', mbs.GetSensor(sensor)['name'])
            variableType = mbs.GetSensor(sensor).get('outputVariableType', None)
        elif 'marker' in output and 'variableType' in output:
            marker, variableType = output['marker'], output['variableType']
            Value = lambda marker=marker, variableType=variableType: mbs.GetMarkerOutput(marker, variableType)
            name = output.get('name', mbs.GetMarker(marker)['name'] + '.' + str(variableType).split('.')[-1])
        else:
            raise ValueError(functionName + ": an output needs 'sensor', or 'marker' and 'variableType': " + str(output))
        value = np.atleast_1d(np.array(Value(), dtype=float)).flatten()
        components = output.get('components', list(range(len(value))))
        for k in components:
            if not 0 <= k < len(value):
                raise ValueError(functionName + ': component ' + str(k) + ' of output ' + str(output) + ' does not exist; it has ' +
                                 str(len(value)) + ' components')
        if len(value) == 1:
            names = [name]
        else:
            names = [name + '.' + ('xyz'[k] if len(value) == 3 else str(k)) for k in components]
        isVelocity = variableType is not None and str(variableType).split('.')[-1] in velocityTypes
        channels.append((Value, list(components), names, isVelocity))
    return channels


@extends(exudyn.MainSystem)
def SolveKinematic(mbs, simulationSettings=None,
                   outputs=None,
                   drives=None,
                   actuators=None, servoConstraints=None,
                   checkDegreeOfFreedom=True,
                   updateInitialValues=False,
                   storeSolver=True,
                   showHints=False,
                   showCausingItems=True,
                   autoAssemble=True,
                   ) -> dict:
    """the motion of mbs prescribed by its constraints with time functions (drives), by the kinematic solver
    MainSolverKinematic: at the time points of simulationSettings.kinematicSolver the positions, the velocities,
    the accelerations and the forces of the constraints - in the state, so that sensors, the solution file and the
    renderer show them, and for the outputs as arrays; see [Section](#sec:KinematicSolverSettings) and the section
    kinematic solver of the manual (solver.md); coordinates that no drive prescribes follow the static equilibrium of
    their springs (flexible components); a coordinate held by neither a constraint nor a stiffness stops the solver

    Args:
        mbs: the MainSystem; it is assembled if needed (autoAssemble)
        simulationSettings: exu.SimulationSettings(); its kinematicSolver sets the time points (startTime, endTime, numberOfSteps), the accelerations (computeAccelerations), the Newton method and the difference step; its solution the files
        outputs: None or a list of the measured quantities: sensor numbers, or dicts with 'sensor', or 'marker' and 'variableType' (an exu.OutputVariableType of mbs.GetMarkerOutput), and optionally 'components' (a list of the components) and 'name' (the name of the channel)
        drives: None or a list of the drives for the transmission ratios: constraint numbers with a time function, or dicts with 'constraint' and 'component' (the row among the algebraic equations of the constraint, default 0)
        actuators: None or a list of load numbers whose magnitudes are computed at each time point, as in mbs.ComputeActuatorLoads; needs servoConstraints
        servoConstraints: None or a list of the constraint numbers whose motion is prescribed but whose forces are not applied (as in mbs.ComputeActuatorLoads); needs actuators
        checkDegreeOfFreedom: if True, mbs.ComputeSystemDegreeOfFreedom checks the model before the run - redundant constraints raise exudyn.ModelError -, and a failed run names the degree of freedom; the check uses dense matrices: set False for large models
        updateInitialValues: if True, the state of the last time point becomes the initial state of mbs
        storeSolver: if True, the solver is stored in mbs.sys['kinematicSolver'] and the settings in mbs.sys['simulationSettings']
        showHints: show additional hints, if the solver fails
        showCausingItems: name the items of a singular Jacobian, if the solver fails
        autoAssemble: if True and mbs.systemIsConsistent is False, mbs.Assemble() is called first

    Returns:
        :dict: 'time' (the time points, $n+1$ values), and with outputs 'outputs' (an array with one row per time point and one column per channel, a channel being one component of an output) and 'outputNames' (the names of the channels, e.g. 'slider.Position.x'), with drives 'transmissionRatios' (an array of the time points x the channels x the drives: the velocity of a channel per unit rate of the offset of a drive, NaN for channels that are no velocity - Velocity, AngularVelocity, AngularVelocityLocal, Coordinates_t) and 'driveNames', and with actuators 'actuatorLoads' (one row per time point, one column per actuator) and 'actuatorResidual' (per time point the residual of mbs.ComputeActuatorLoads; zero when the actuators produce the motion); during the run, mbs.sys['actuatorLoads'] holds the dict of mbs.ComputeActuatorLoads of the current time point, e.g. for a SensorUserFunction; a failed run raises exudyn.SolverError with the time, the solution file and the sensors hold the time points before

    Example:
        import exudyn as exu
        from exudyn.utilities import *
        import numpy as np
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #a mass point on a rod of length 1, its x-coordinate driven
        oGround = mbs.AddObject(ObjectGround())
        nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, -1]))
        mbs.AddObject(MassPoint2D(mass=1, nodeNumber=nPoint))
        mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
        mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
        mbs.AddObject(DistanceConstraint(markerNumbers=[mGround, mPoint], distance=1))
        nGround = mbs.AddNode(NodePointGround())
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                          mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=0))],
                                           offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.5*np.sin(t)))
        mbs.Assemble()
        simulationSettings = exu.SimulationSettings()
        simulationSettings.kinematicSolver.endTime = 2
        simulationSettings.kinematicSolver.numberOfSteps = 20
        result = mbs.SolveKinematic(simulationSettings, outputs=[{'marker': mPoint, 'variableType': exu.OutputVariableType.Velocity}])
        exu.Print(result['outputNames'], result['outputs'][-1])
    """
    functionName = 'SolveKinematic'
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'SolveKinematic: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    channels = _KinematicOutputChannels(mbs, outputs if outputs is not None else [], functionName)
    if (actuators is None) != (servoConstraints is None):
        raise ValueError(functionName + ': actuators and servoConstraints are given together')

    degreeOfFreedom = None
    if checkDegreeOfFreedom:
        dof = mbs.ComputeSystemDegreeOfFreedom(simulationSettings, autoAssemble=False)
        degreeOfFreedom = int(dof['degreeOfFreedom'])
        if dof['redundantConstraints'] > 0:
            raise exudyn.ModelError(functionName + ': the model has ' + str(int(dof['redundantConstraints'])) +
                                    ' redundant constraint(s), whose forces are not determined; remove them, or replace '
                                    'joints by joints that constrain fewer axes (e.g. a spherical instead of a revolute joint)')

    times = []
    rows = []
    previousPostStep = mbs.GetPostStepUserFunction() #0 or a dict with the function and its type
    PreviousFunction = previousPostStep.get('function') if isinstance(previousPostStep, dict) else None
    if PreviousFunction is not None and not callable(PreviousFunction):
        raise exudyn.ModelError(functionName + ': the post-step user function of mbs is not a Python function; '
                                'SolveKinematic calls it from Python at each time point')
    transmission = None
    if drives is not None:
        transmission = _TransmissionRatios(mbs, drives, channels, simulationSettings, functionName)
    ratioRows = []
    actuatorLoads = None
    if actuators is not None or servoConstraints is not None:
        actuatorLoads = _ActuatorLoads(mbs, actuators, servoConstraints, simulationSettings, functionName)
    (loadRows, residualRows) = ([], [])
    def PostStep(mbs, t):
        returnValue = True
        if actuatorLoads is not None:
            loads = actuatorLoads.Evaluate()
            mbs.sys['actuatorLoads'] = loads
            loadRows.append(loads['actuatorLoads'])
            residualRows.append(loads['residual'])
        if transmission is not None:
            ratioRows.append(transmission.Evaluate())
        if PreviousFunction is not None:
            returnValue = PreviousFunction(mbs, t)
        times.append(t)
        if channels:
            row = []
            for Value, components, names, isVelocity in channels:
                value = np.atleast_1d(np.array(Value(), dtype=float)).flatten()
                row += [value[k] for k in components]
            rows.append(row)
        return returnValue

    kinematicSolver = exudyn.MainSolverKinematic()
    if storeSolver:
        mbs.sys['kinematicSolver'] = kinematicSolver
        mbs.sys['simulationSettings'] = simulationSettings
    mbs.SetPostStepUserFunction(PostStep)
    try:
        success = kinematicSolver.SolveSystem(mbs, simulationSettings)
    except BaseException as exception:
        if degreeOfFreedom and hasattr(exception, 'add_note'):
            exception.add_note(functionName + ': the model has the degree of freedom ' + str(degreeOfFreedom) +
                               ': each coordinate that no drive prescribes needs a stiffness that holds it')
        _SolverFailed(kinematicSolver, mbs, functionName, True, showCausingItems, showHints, exception)
        raise
    finally:
        mbs.SetPostStepUserFunction(previousPostStep)
    if not success:
        _SolverFailed(kinematicSolver, mbs, functionName, True, showCausingItems, showHints)

    if updateInitialValues:
        currentState = mbs.systemData.GetSystemState()
        mbs.systemData.SetSystemState(systemStateList=currentState, configuration=exudyn.ConfigurationType.Initial)

    result = {'time': np.array(times)}
    if channels:
        result['outputs'] = np.array(rows)
        result['outputNames'] = [name for channel in channels for name in channel[2]]
    if transmission is not None:
        result['transmissionRatios'] = np.array(ratioRows).reshape(len(times), -1, len(transmission.rows))
        result['driveNames'] = transmission.names
    if actuatorLoads is not None:
        result['actuatorLoads'] = np.array(loadRows).reshape(len(times), len(actuatorLoads.actuators))
        result['actuatorResidual'] = np.array(residualRows)
    return result


def _EvaluationSolver(mbs, simulationSettings):
    """(internal) a MainSolverStatic for evaluations (mass matrix, forces, Jacobians) at the current state, and its
    settings: its initialization copies the initial state to the current one, so the current state, the time and the
    accelerations are restored; it writes no files and no sensors (a solver with storeInternal clears the stored
    solution)"""
    settings = exudyn.SimulationSettings()
    if simulationSettings is not None:
        settings.parallel.numberOfThreads = simulationSettings.parallel.numberOfThreads
    settings.solution.file.write = False
    settings.solution.sensors.active = False
    settings.staticSolver.verboseMode = 0
    current = exudyn.ConfigurationType.Current
    (state, time, accelerations) = (mbs.systemData.GetSystemState(current), mbs.systemData.GetTime(current),
                                    mbs.systemData.GetODE2Coordinates_tt(current))
    solver = exudyn.MainSolverStatic()
    solver.InitializeSolver(mbs, settings)
    mbs.systemData.SetSystemState(state, current)
    mbs.systemData.SetTime(time, current)
    mbs.systemData.SetODE2Coordinates_tt(accelerations, current)
    return (solver, settings)


class _TransmissionRatios:
    """(internal) the transmission ratios of the velocity outputs to the rates of the drives at the current state:
    J_S [qDot_k; lambdaDot_k] = [0; -c_k e_k] with the static Jacobian J_S, the unit vector e_k at the algebraic
    equation g_k of drive k and c_k = dg_k/ds_k by the offset s_k of the drive (the constraints write it with either
    sign), then the outputs at the velocities qDot_k, as every velocity output is linear in the velocities"""
    def __init__(self, mbs, drives, channels, simulationSettings, functionName):
        self.mbs = mbs
        self.channels = channels
        (self.rows, self.names, self.drives) = ([], [], [])
        for drive in drives:
            if isinstance(drive, dict):
                if set(drive) - {'constraint', 'component'} or 'constraint' not in drive:
                    raise ValueError(functionName + ": a drive is a constraint number or a dict with 'constraint' and optionally 'component', but received " + str(drive))
                (constraint, component) = (drive['constraint'], drive.get('component', 0))
            else:
                (constraint, component) = (drive, 0)
            ltgAE = mbs.systemData.GetObjectLTGAE(constraint)
            if not 0 <= component < len(ltgAE):
                raise ValueError(functionName + ': the drive ' + str(drive) + ' has no algebraic equation ' + str(component) +
                                 '; the object has ' + str(len(ltgAE)))
            uf = mbs.GetObjectParameter(constraint, 'offsetUserFunction') if 'offsetUserFunction' in mbs.GetObject(constraint) else 0
            if isinstance(uf, dict) and uf.get('type') != 'Python':
                raise ValueError(functionName + ': the drive ' + str(drive) + ' has a symbolic offsetUserFunction; the transmission ratios need a Python function')
            if uf == 0 and not isinstance(mbs.GetObject(constraint).get('offset', None), float):
                raise ValueError(functionName + ': the drive ' + str(drive) + ' has no offsetUserFunction and no scalar offset, whose rate the ratios refer to')
            self.drives.append((constraint, component, uf))
            self.rows.append(ltgAE[component])
            name = mbs.GetObject(constraint)['name']
            self.names.append(name if len(ltgAE) == 1 else name + '.' + str(component))
        (self.solver, self.settings) = _EvaluationSolver(mbs, simulationSettings)
        (self.n2, self.n1) = (self.solver.GetODE2size(), self.solver.GetODE1size())

    def OffsetDerivative(self, k):
        """dg_k/ds_k: the change of the algebraic equation of drive k with its offset, by a central difference"""
        (mbs, (constraint, component, uf), h) = (self.mbs, self.drives[k], 1e-6)
        residuals = []
        try:
            for delta in [h, -h]:
                if uf == 0:
                    mbs.SetObjectParameter(constraint, 'offset', mbs.GetObject(constraint)['offset'] + delta)
                else:
                    def Shifted(mbs, t, itemNumber, offset, F=uf['function'], delta=delta):
                        value = np.array(F(mbs, t, itemNumber, offset), dtype=float)
                        if value.ndim == 0:
                            return float(value) + delta
                        value[component] += delta
                        return list(value)
                    mbs.SetObjectParameter(constraint, 'offsetUserFunction', Shifted)
                self.solver.ComputeAlgebraicEquations(mbs)
                residuals.append(np.array(self.solver.GetSystemResidual())[self.n2 + self.n1 + self.rows[k]])
                if uf == 0:
                    mbs.SetObjectParameter(constraint, 'offset', mbs.GetObject(constraint)['offset'] - delta)
        finally:
            if uf != 0:
                mbs.SetObjectParameter(constraint, 'offsetUserFunction', uf['function'])
        return (residuals[0] - residuals[1])/(2*h)

    def Evaluate(self):
        """the ratios at the current state: one row per channel, one column per drive"""
        (mbs, n2, n1) = (self.mbs, self.n2, self.n1)
        self.solver.ComputeJacobianODE2RHS(mbs, 0., 0., 0.) #sets the Jacobian to zero
        self.solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1.)
        Cq = np.array(self.solver.GetSystemJacobian())[n2 + n1:, :n2]
        self.solver.ComputeNewtonJacobian(mbs, self.settings)
        J = np.array(self.solver.GetSystemJacobian())
        #the static Jacobian has the constraints scaled by the stiffness (one factor for all), which the unit rates get too
        scaling = cMath.norm(J[n2 + n1:, :n2].flatten())/cMath.norm(Cq.flatten())
        unitRates = np.zeros((J.shape[0], len(self.rows)))
        for k, row in enumerate(self.rows):
            unitRates[n2 + n1 + row, k] = -scaling*self.OffsetDerivative(k)
        x = np.linalg.solve(J, unitRates)
        velocities = mbs.systemData.GetODE2Coordinates_t()
        ratios = np.full((sum(len(channel[1]) for channel in self.channels), len(self.rows)), np.nan)
        try:
            for k in range(len(self.rows)):
                mbs.systemData.SetODE2Coordinates_t(x[:n2, k])
                i = 0
                for (Value, components, names, isVelocity) in self.channels:
                    if isVelocity:
                        ratios[i:i + len(components), k] = np.atleast_1d(np.array(Value(), dtype=float)).flatten()[components]
                    i += len(components)
        finally:
            mbs.systemData.SetODE2Coordinates_t(velocities)
        return ratios


def _LoadChannels(mbs, loads, functionName, what):
    """(internal) the loads that are the inputs of a linear model or the actuators of the kinematic solver, as
    (load, key of its vector, the vector, name): a load number or a dict with 'load' and optionally 'name'; the
    vector at the call, not zero, gives the direction and the unit; what names the entries in the errors"""
    channels = []
    for entry in loads:
        if not isinstance(entry, dict):
            entry = {'load': entry}
        if 'load' not in entry or set(entry) - {'load', 'name'}:
            raise ValueError(functionName + ': an ' + what + " is a load number or a dict with 'load' and optionally 'name', but received " + str(entry))
        load = entry['load']
        parameters = mbs.GetLoad(load)
        key = 'loadVector' if 'loadVector' in parameters else ('load' if 'load' in parameters else None)
        if key is None:
            raise ValueError(functionName + ': the ' + what + ' ' + str(load) + ' of type ' + str(parameters['loadType']) +
                             " has no parameter 'loadVector' or 'load'")
        value = parameters[key]
        if not np.any(np.atleast_1d(value)):
            raise ValueError(functionName + ': the ' + what + ' ' + str(load) + ' has a zero ' + key +
                             '; its vector gives the direction and the unit of the ' + what)
        channels.append((load, key, value, entry.get('name', parameters['name'])))
    return channels

class _ActuatorLoads:
    """(internal) the actuator loads at the current state: M, f and the constraint Jacobian from a MainSolverStatic,
    which is initialized once, here, as its initialization sets the current state to the initial state"""
    notMultipliers = ['JointSliding2D', 'JointALEMoving2D'] #constraints with AE coordinates that are no multipliers

    def __init__(self, mbs, actuators, servoConstraints, simulationSettings, functionName):
        self.mbs = mbs
        self.functionName = functionName
        self.servoConstraints = list(servoConstraints) if servoConstraints is not None else []
        if actuators is None or len(actuators) == 0:
            raise ValueError(functionName + ': actuators needs at least one load number')
        channels = _LoadChannels(mbs, actuators, functionName, 'actuator')
        self.actuators = [channel[0] for channel in channels]
        self.loadKeys = [channel[1] for channel in channels]
        servoRows = []
        for constraint in self.servoConstraints:
            ltgAE = mbs.systemData.GetObjectLTGAE(constraint)
            if len(ltgAE) == 0:
                raise ValueError(functionName + ': the servo constraint ' + str(constraint) + ' is no constraint (it has no algebraic equations)')
            servoRows += list(ltgAE)
        for objectNumber in range(mbs.systemData.NumberOfObjects()):
            if mbs.GetObject(objectNumber)['objectType'] in _ActuatorLoads.notMultipliers:
                raise ValueError(functionName + ': object ' + str(objectNumber) + ' (' + mbs.GetObject(objectNumber)['objectType'] +
                                 ') has algebraic coordinates that are no multipliers; actuator loads cannot be computed with it')

        self.solver = _EvaluationSolver(mbs, simulationSettings)[0]
        (self.n2, self.n1, self.nAE) = (self.solver.GetODE2size(), self.solver.GetODE1size(), self.solver.GetAEsize())
        self.structuralRows = [i for i in range(self.nAE) if i not in set(servoRows)]

    def RHS(self):
        self.solver.ComputeODE2RHS(self.mbs)
        return np.array(self.solver.GetSystemResidual())[:self.n2]

    def Evaluate(self):
        """the dict of ComputeActuatorLoads at the current state"""
        (mbs, n2, n1) = (self.mbs, self.n2, self.n1)
        values = [mbs.GetLoadParameter(load, key) for load, key in zip(self.actuators, self.loadKeys)]
        try:
            for load, key, value in zip(self.actuators, self.loadKeys, values):
                mbs.SetLoadParameter(load, key, 0*np.array(value) if key == 'loadVector' else 0.)
            f = self.RHS()
            columns = []
            for load, key, value in zip(self.actuators, self.loadKeys, values):
                mbs.SetLoadParameter(load, key, value)
                columns.append(self.RHS() - f)
                mbs.SetLoadParameter(load, key, 0*np.array(value) if key == 'loadVector' else 0.)
        finally:
            for load, key, value in zip(self.actuators, self.loadKeys, values):
                mbs.SetLoadParameter(load, key, value)
        self.solver.ComputeMassMatrix(mbs)
        M = np.array(self.solver.GetSystemMassMatrix())[:n2, :n2]
        if self.nAE > 0:
            self.solver.ComputeJacobianODE2RHS(mbs, 0., 0., 0.) #sets the Jacobian to zero
            self.solver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1.)
            Cq = np.array(self.solver.GetSystemJacobian())[n2 + n1:, :n2][self.structuralRows]
        else:
            Cq = np.zeros((0, n2))
        A = np.hstack([Cq.T, -np.array(columns).T])
        rhs = f - M @ np.array(mbs.systemData.GetODE2Coordinates_tt())
        (x, _, rank, _) = np.linalg.lstsq(A, rhs, rcond=None)
        multipliers = np.zeros(self.nAE)
        multipliers[self.structuralRows] = x[:len(self.structuralRows)]
        return {'actuatorLoads': x[len(self.structuralRows):], 'multipliers': multipliers,
                'residual': float(cMath.norm(A @ x - rhs)), 'rank': int(rank)}


@extends(exudyn.MainSystem)
def ComputeActuatorLoads(mbs, actuators, servoConstraints=None, simulationSettings=None, autoAssemble=True) -> dict:
    """the magnitudes of actuator loads that produce the motion of the current state (inverse dynamics with actuators
    that act elsewhere than the prescribed motion): the motion is prescribed by servo constraints - constraints with
    time functions, e.g. on the position of a crane load -, whose multipliers are no forces of the model; the actuators
    are loads whose magnitudes are unknown. The equations of motion
    M q_tt + C_s,q^T lambda_s = f + B u
    are solved by least squares for the actuator magnitudes u and the multipliers lambda_s of the other
    (structural) constraints, at the positions, velocities and accelerations of the current state, e.g. after
    mbs.SolveKinematic, which computes them at each time point with its arguments actuators and servoConstraints.
    The columns of B are the changes of the forces when the load vector of an actuator goes from zero to its value:
    a load user function must be linear in the load vector it receives (e.g. its first component times a direction);
    dense matrices, the ODE2 coordinates only; constraints whose algebraic coordinates are no multipliers
    (JointSliding2D, JointALEMoving2D) raise a ValueError

    Args:
        mbs: the MainSystem; it is assembled if needed (autoAssemble)
        actuators: a list of load numbers (or dicts {'load': n}); the load vector ('loadVector', or 'load' of a LoadCoordinate) gives the direction and the unit of the actuator, whose magnitude is computed
        servoConstraints: a list of constraint numbers whose motion is prescribed but whose forces are not applied; their rows are left out
        simulationSettings: exu.SimulationSettings(); its parallel.numberOfThreads is used
        autoAssemble: if True and mbs.systemIsConsistent is False, mbs.Assemble() is called first

    Returns:
        :dict: 'actuatorLoads' (the magnitudes, one per actuator, in units of its load vector), 'multipliers' (the vector of the algebraic coordinates with the multipliers of the structural constraints and zero in the rows of the servo constraints), 'residual' (the norm of the residual of the least-squares solve: zero if the actuators produce the motion), 'rank' (of the matrix [C_s,q^T, -B]; smaller than its number of columns for redundant actuators, which get the loads of least norm)

    Example:
        import exudyn as exu
        from exudyn.utilities import *
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #a mass point moved along x by a prescribed motion; a force in x is the actuator
        nGround = mbs.AddNode(NodePointGround())
        nPoint = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0]))
        mbs.AddObject(MassPoint(mass=2, nodeNumber=nPoint))
        mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
        lForce = mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[1, 0, 0]))
        oServo = mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                                   mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=0))],
                                                    offsetUserFunction=lambda mbs, t, itemNumber, offset: t**2))
        for k in [1, 2]:
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                              mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=k))]))
        mbs.Assemble()
        simulationSettings = exu.SimulationSettings()
        simulationSettings.kinematicSolver.endTime = 1
        result = mbs.SolveKinematic(simulationSettings, actuators=[lForce], servoConstraints=[oServo])
        exu.Print(result['actuatorLoads'][-1]) #mass 2 times acceleration 2: 4
    """
    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'ComputeActuatorLoads: mbs.systemIsConsistent=False, therefore calling mbs.Assemble(); to avoid this, set autoAssemble=False')
        mbs.Assemble()
    return _ActuatorLoads(mbs, actuators, servoConstraints, simulationSettings, 'ComputeActuatorLoads').Evaluate()


@extends(exudyn.MainSystem)
def SolveDynamic(mbs,
                simulationSettings = None, 
                solverType = None,
                updateInitialValues = False,
                storeSolver = True,
                showHints = False,
                showCausingItems = True,
                autoAssemble = True,
                index2CheckConstraints = True,
                ) -> bool:
    """solves the dynamic mbs problem using simulationSettings and solver type; see MainSolverImplicitSecondOrder, [Section](#sec:MainSolverImplicitSecondOrder), for further details of the dynamic solver; mbs.SolveDynamic(...) calls this function

    Args:
        mbs: the MainSystem containing the assembled system; note that mbs may be changed upon several runs of this function
        simulationSettings: specific simulation settings out of exu.SimulationSettings(), as described in [Section](#sec:SolutionSettings); use options for newton, discontinuous settings, etc., from timeIntegration; therein, implicit second order solvers use settings from generalizedAlpha and explict solvers from explicit; be careful with settings, as the influence accuracy (step size!), convergence and performance (see special [Section](#sec:overview:basics:speedup))
        solverType: an exudyn.DynamicSolverType for this run, which takes the place of simulationSettings.timeIntegration.solverType while the solver runs and is set back afterwards; None (default): the solver given by simulationSettings.timeIntegration.solverType (default GeneralizedAlpha)
        updateInitialValues: if True, the results are written to initial values, such at a consecutive simulation uses the results of this simulation as the initial values of the next simulation
        storeSolver: if True, the dynamicSolver object is stored in the mbs.sys dictionary as mbs.sys['dynamicSolver'], and simulationSettings are stored as mbs.sys['simulationSettings']
        showHints: show additional hints, if solver fails
        showCausingItems: if linear solver fails, this option helps to identify objects, etc. which are related to a singularity in the linearized system matrix
        autoAssemble: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
        index2CheckConstraints: if True, the solver TrapezoidalIndex2, whose velocity-level (index 2) constraints let the
            positions drift, checks the drift of the position-level constraints during this run, as
            timeIntegration.generalizedAlpha.checkConstraintDrift = True does, and stops above constraintDriftTolerance (#565)

    Returns:
        :bool: returns True, if successful, False if fails; if storeSolver = True, mbs.sys contains dynamicSolver, which allows to investigate solver problems (see [Section](#sec:solverSubstructures) and the items described in [Section](#sec:MainSolverImplicitSecondOrder))

    Example:
        import exudyn as exu
        from exudyn.itemInterface import *
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #create simple system:
        ground = mbs.AddObject(ObjectGround())
        mbs.AddNode(NodePoint())
        body = mbs.AddObject(MassPoint(mass=1, nodeNumber=0))
        m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground))
        m1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[m0,m1], stiffness=[100,100,100]))
        mbs.AddLoad(LoadForceVector(markerNumber=m1, loadVector=[10,10,10]))
        #
        mbs.Assemble()
        simulationSettings = exu.SimulationSettings()
        simulationSettings.timeIntegration.endTime = 10
        success = mbs.SolveDynamic(simulationSettings, storeSolver = True)
        exu.Print("success =", success)
        exu.Print("iterations = ", mbs.sys['dynamicSolver'].it)
        exu.Print("pos=", mbs.GetObjectOutputBody(body,localPosition=[0,0,0],
              variableType=exu.OutputVariableType.Position))
    """
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    #the solver is a setting (#2813); a solverType given here takes its place for this run only
    solverTypeStored = simulationSettings.timeIntegration.solverType
    if solverType is None:
        solverType = solverTypeStored
    simulationSettings.timeIntegration.solverType = solverType
    try:
        return _SolveDynamic(mbs, simulationSettings, solverType, updateInitialValues, storeSolver, showHints,
                             showCausingItems, autoAssemble, index2CheckConstraints)
    finally:
        simulationSettings.timeIntegration.solverType = solverTypeStored


def _SolveDynamic(mbs, simulationSettings, solverType, updateInitialValues, storeSolver, showHints, showCausingItems,
                  autoAssemble, index2CheckConstraints):
    """SolveDynamic with the solver type decided and set in the settings"""
    success = False
    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'SolveDynamic: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    if solverType in [exudyn.DynamicSolverType.TrapezoidalIndex2, exudyn.DynamicSolverType.GeneralizedAlpha,
                      exudyn.DynamicSolverType.TrapezoidalGGL, exudyn.DynamicSolverType.LobattoIIIA4,
                      exudyn.DynamicSolverType.LobattoIIIC4GGL, exudyn.DynamicSolverType.Radau3,
                      exudyn.DynamicSolverType.Radau5]: #the implicit Runge-Kutta methods in the implicit solver (#3261)
    
        dynamicSolver = exudyn.MainSolverImplicitSecondOrder()
        if storeSolver:
            mbs.sys['dynamicSolver'] = dynamicSolver #copy solver structure to sys variable
            mbs.sys['simulationSettings'] = simulationSettings #link to last simulation settings
        #if (experimentalNewSolver or #solver flag
        #    ('experimentalNewSolver' in exudyn.sys)): #flag set in test suite
        #    dynamicSolver.experimentalUseSolverNew = True #must be set at the very beginning when MainSolverImplicitSecondOrder() is initialized
    
        #store old settings:
        newmarkOld = simulationSettings.timeIntegration.generalizedAlpha.useNewmark
        index2Old = simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints
        checkDriftOld = simulationSettings.timeIntegration.generalizedAlpha.checkConstraintDrift

        if solverType == exudyn.DynamicSolverType.TrapezoidalIndex2:
            #manually override settings for integrator
            simulationSettings.timeIntegration.generalizedAlpha.useNewmark = True
            simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints = True
            #with velocity-level constraints, the positions drift (#565)
            if index2CheckConstraints:
                simulationSettings.timeIntegration.generalizedAlpha.checkConstraintDrift = True
    
        stat = exudyn.special.InfoStat(False)
        success = False
        try:
            success = dynamicSolver.SolveSystem(mbs, simulationSettings)
        except BaseException as exception:
            _SolverFailed(dynamicSolver, mbs, 'SolveDynamic', False, showCausingItems, showHints, exception)
            raise                       #what actually failed, with its traceback (#2534)
        else:
            if not success:
                _SolverFailed(dynamicSolver, mbs, 'SolveDynamic', False, showCausingItems, showHints)

            CheckSolverInfoStatistics(dynamicSolver.GetSolverName(), stat, dynamicSolver.it.newtonStepsCount) #now check if these statistics are ok
        finally:
            #THE RESTORE BELONGS HERE (#2535). TrapezoidalIndex2 overrides these two settings above,
            #and the raise used to sit in the same block ABOVE the restore - so a failed solve left
            #the user's simulationSettings with useNewmark=True and the NEXT solve in the same
            #script silently used a different integrator
            simulationSettings.timeIntegration.generalizedAlpha.useNewmark = newmarkOld
            simulationSettings.timeIntegration.generalizedAlpha.useIndex2Constraints = index2Old
            simulationSettings.timeIntegration.generalizedAlpha.checkConstraintDrift = checkDriftOld
    elif (solverType == exudyn.DynamicSolverType.ExplicitEuler or 
            solverType == exudyn.DynamicSolverType.ExplicitMidpoint or
            solverType == exudyn.DynamicSolverType.RK33 or
            solverType == exudyn.DynamicSolverType.RK44 or
            solverType == exudyn.DynamicSolverType.RK67 or
            solverType == exudyn.DynamicSolverType.ODE23 or
            solverType == exudyn.DynamicSolverType.DOPRI5 or
            solverType == exudyn.DynamicSolverType.VelocityVerlet
            ):
        dynamicSolver = exudyn.MainSolverExplicit()
        if storeSolver:
            mbs.sys['dynamicSolver'] = dynamicSolver #copy solver structure to sys variable
            mbs.sys['simulationSettings'] = simulationSettings #link to last simulation settings

        stat = exudyn.special.InfoStat(False)
        try:
            success = dynamicSolver.SolveSystem(mbs, simulationSettings)
        except BaseException as exception:
            _SolverFailed(dynamicSolver, mbs, 'SolveDynamic', False, showCausingItems, showHints, exception)
            raise
        #this branch used to return False in silence while the implicit branch raised, so the same
        #call aborted or continued depending on solverType (#2536)
        if not success:
            _SolverFailed(dynamicSolver, mbs, 'SolveDynamic', False, showCausingItems, showHints)

        CheckSolverInfoStatistics(dynamicSolver.GetSolverName(), stat, dynamicSolver.it.currentStepIndex*dynamicSolver.GetNumberOfStages()) #now check if these statistics are ok
    else:
        raise exudyn.NotImplementedFeatureError("SolveDynamic: solver type not implemented: "
                                                + str(solverType))
    
    if updateInitialValues:
        currentState = mbs.systemData.GetSystemState() #get current values
        mbs.systemData.SetSystemState(systemStateList=currentState, 
                                        configuration = exudyn.ConfigurationType.Initial)
        mbs.systemData.SetODE2Coordinates_tt(coordinates = mbs.systemData.GetODE2Coordinates_tt(), 
                                                configuration = exudyn.ConfigurationType.Initial)

    return success

def SolverSuccess(solverStructure):
    """return success (True/False) and error message of solver after SolveSteps(...), SolveSystem(...), SolveDynamic(...) or SolveStatic(...) have been called. May also be set if other higher level functions called e.g. SolveSystem(...)

    Args:
        solverStructure: solver structure, as stored in mbs.sys or as created e.g. by exudyn.MainSolverExplicit()

    Returns:
        :List[bool, str]: returns list [success,errorString], in which success=True or False and in case of no success, information is provided in errorString

    Example:
        #assume MainSystem mbs, exu library and simulationSettings:
        try:
            mbs.SolveDynamic(simulationSettings)
        except exu.ExudynError:
            [success, msg] = exu.SolverSuccess(mbs.sys['dynamicSolver'])
            exu.Print('success=',success)
            exu.Print('error message=',msg)
        #alternative:
        solver=exu.MainSolverImplicitSecondOrder()
        ...
        [success, msg] = exu.SolverSuccess(solver)
    """
    return [solverStructure.output.finishedSuccessfully, solverStructure.GetErrorString()]

#internal function: uniquely turn off all output and file writing - this would potentially erase user's output files ...
def DeactivateWritingOfSolvers(simulationSettings):
    store = {}
    store['verboseModeOld'] = simulationSettings.staticSolver.verboseMode
    simulationSettings.staticSolver.verboseMode = 0
    store['writeSolutionToFileOld'] = simulationSettings.solution.file.write
    simulationSettings.solution.file.write = False
    store['sensorsStoreAndWriteFilesOld'] = simulationSettings.solution.sensors.active
    simulationSettings.solution.sensors.active = False
    return store

#internal function for special solver functions; uniquely restores some settings
def RestoreSimulationSettings(simulationSettings, store):
    simulationSettings.staticSolver.verboseMode = store['verboseModeOld']
    simulationSettings.solution.file.write = store['writeSolutionToFileOld']
    simulationSettings.solution.sensors.active = store['sensorsStoreAndWriteFilesOld']
    

def UseSparseLinearSolver(simulationSettings, sparse):
    """with sparse, set simulationSettings.linearSolver.solverType to EigenSparse, so that the solver computes sparse system
    matrices (#1529); returns the type before, which the caller restores"""
    stored = simulationSettings.linearSolver.solverType
    if sparse and stored not in [exudyn.LinearSolverType.EigenSparse, exudyn.LinearSolverType.EigenSparseSymmetric]:
        simulationSettings.linearSolver.solverType = exudyn.LinearSolverType.EigenSparse
    return stored


class SparseFactorization:
    """the sparse direct factorization of a square matrix A by a linear solver of Exudyn, for many solves A X = B
    with one factorization, e.g. the static modes of a mesh and the shift-invert of an eigensolver (scipy's eigsh with
    OPinv); exudyn.FEM uses it with linearSolver='pardiso'. The only solverType is PardisoMKL, Intel MKL PARDISO, which
    the user installs into the Python environment (pip install mkl, or conda install mkl; x86-64 only) and which
    Exudyn loads at run time (exudyn.special.solver.PardisoInfo()); without MKL, a ValueError says how to install it.
    PARDISO orders by the nested dissection of METIS here, faster for meshes than the minimum degree ordering that the
    solvers of Exudyn take for the Jacobians of multibody systems (simulationSettings.linearSolver.pardiso), and
    factorizes on the threads of MKL

    Args:
        A: the square matrix, sparse (scipy.sparse) or dense
        solverType: exudyn.LinearSolverType.PardisoMKL
        symmetric: True: A is symmetric, and only its upper triangle is read (PARDISO's symmetric types, about half the
            memory and time of the unsymmetric factorization); False: A is factorized as unsymmetric (type 11)
        positiveDefinite: with symmetric: True: A is positive definite, factorized by Cholesky (type 2), which raises a
            ValueError if A is not; False: symmetric indefinite (type -2, with Bunch-Kaufman pivoting), e.g. a matrix
            K - sigma M of shift-invert about a shift sigma between eigenvalues; Info() then gives the numbers of the
            positive and the negative eigenvalues of A
        parameters: dict {index: value} of PARDISO's iparm, written after the defaults: those of
            simulationSettings.linearSolver.pardiso (iparm[23] = 0, the one-level factorization) with the ordering
            of METIS, iparm[1] = 2, and iterative refinement only after perturbed pivots, iparm[7] = 0 (MKL refines
            every solve twice by default, which makes a single solve three times slower), for type -2 the minimum degree
            ordering, iparm[1] = 0, and the scaling and weighted matching, iparm[10] = iparm[12] = 1, without which
            perturbed pivots spoiled the counts of the eigenvalues; e.g. {1: 0} for the minimum degree ordering
        numberOfThreads: the threads of MKL; 0: as MKL is set, which is all cores unless a solver of Exudyn set
            simulationSettings.linearSolver.numberOfThreads

    Example:
        from exudyn.solver import SparseFactorization
        F = SparseFactorization(K, symmetric=True, positiveDefinite=True) #K: scipy.sparse, e.g. of FEMmodel
        X = F.Solve(B)  #B: n x m, the m right-hand sides as columns
    """
    def __init__(self, A, solverType=exudyn.LinearSolverType.PardisoMKL, symmetric=False, positiveDefinite=False,
                 parameters={}, numberOfThreads=0):
        if solverType != exudyn.LinearSolverType.PardisoMKL:
            raise ValueError('SparseFactorization: solverType must be exudyn.LinearSolverType.PardisoMKL, not ' + str(solverType))
        if positiveDefinite and not symmetric:
            raise ValueError('SparseFactorization: positiveDefinite needs symmetric=True')
        info = exudyn.special.solver.PardisoInfo()
        if not info['available']:
            raise ValueError('SparseFactorization: ' + info['message'])
        matrixType = (2 if positiveDefinite else -2) if symmetric else 11
        allParameters = {1: 2, 7: 0} #the nested dissection of METIS; refinement only after perturbed pivots
        if matrixType == -2:
            #the minimum degree ordering, scaling and weighted matching: with METIS, PARDISO perturbed pivots of K - sigma M on one
            #thread (pivoting only within its supernodes), and the counts of the eigenvalues were wrong
            allParameters.update({1: 0, 10: 1, 12: 1})
        allParameters.update(parameters)
        self.symmetric = symmetric
        self.positiveDefinite = positiveDefinite
        self._factorization = exudyn._compiledModule._PardisoFactorization(matrixType, allParameters, numberOfThreads)
        self.shape = (0, 0)
        self.Factorize(A)

    def Factorize(self, A):
        """factorize a new matrix A of the size and kind given at the start, e.g. a matrix K - sigma M of another shift;
        the analysis of the pattern (the ordering) is reused while the pattern of A stays within the pattern
        analyzed before"""
        from scipy import sparse
        if not sparse.issparse(A):
            A = sparse.csc_matrix(np.asarray(A, dtype=float))
        if len(A.shape) != 2 or A.shape[0] != A.shape[1] or A.shape[0] == 0:
            raise ValueError('SparseFactorization: A must be a square matrix, got shape ' + str(A.shape))
        if self.shape[0] and A.shape != self.shape:
            raise ValueError('SparseFactorization.Factorize: A must have the shape ' + str(self.shape) + ', got ' + str(A.shape))
        n = A.shape[0]
        if self.symmetric: #the lower triangle in compressed columns, which are the rows of the upper triangle, with every diagonal entry
            U = sparse.triu(A, format='coo')
            A = sparse.coo_matrix((np.concatenate((U.data, np.zeros(n))), (np.concatenate((U.col, np.arange(n))),
                                   np.concatenate((U.row, np.arange(n))))), shape=(n, n)).tocsc() #sums the duplicates, keeps the zeros
        else:
            A = sparse.csc_matrix(A)
        A.sum_duplicates() #sorted indices
        self._factorization.Factorize(A.indptr.astype(np.int32), A.indices.astype(np.int32), A.data.astype(float))
        self.shape = (n, n)

    def Solve(self, B):
        """the solution X of A X = B, B a vector of n values or a matrix of n rows, the right-hand sides as columns
        (dense or sparse); X has the shape of B"""
        from scipy import sparse
        B = B.toarray() if sparse.issparse(B) else np.asarray(B, dtype=float)
        return self._factorization.Solve(B)

    def Info(self):
        """what PARDISO reports of the last factorization, as a dict: 'size', 'matrixType' (11, 2 or -2),
        'perturbedPivots', 'nonzerosInFactors', 'peakMemoryKB', 'refinementSteps' (of the last solve), and for
        symmetric indefinite A 'positiveEigenvalues' and 'negativeEigenvalues', the inertia of A"""
        return self._factorization.Info()

_allLoadsInLinearization = False #True while _AtStaticEquilibrium linearizes at the static equilibrium (#3800)


#the loads in the linearization (#3789, #3800)
def _LoadsJacobian(simulationSettings, velocities):
    """computeLoadsJacobian of ComputeJacobianODE2RHS for the linearization: at the initial state the
    loads with a user function, the couplings, by the coordinates of their markers and of AddODE2LoadDependencies; at the
    static equilibrium all loads; if staticSolver.computeLoadsJacobian; for the damping matrix also by the velocities"""
    if not simulationSettings.staticSolver.computeLoadsJacobian:
        return 0
    base = 2 if velocities else 1
    return base if _allLoadsInLinearization else base + 2


def _InitialReactionForces(mbs, simulationSettings):
    """the Lagrange multipliers that balance the ODE2 forces of the initial state best, F = C_q^T lambda by least
    squares; a multiplier whose column of C_q^T is zero (e.g. an algebraic variable) keeps its initial value"""
    lambda0 = np.array(mbs.systemData.GetAECoordinates(exudyn.ConfigurationType.Initial))
    store = DeactivateWritingOfSolvers(simulationSettings)
    solver = exudyn.MainSolverStatic() #only to evaluate the forces; nothing is solved
    try:
        solver.InitializeSolver(mbs, simulationSettings)
        n = solver.GetODE2size()
        solver.ComputeODE2RHS(mbs)
        F = np.array(solver.GetSystemResidual()[:n])
        solver.ComputeJacobianODE2RHS(mbs, 0., 0., 0.) #sets the Jacobian to zero
        solver.ComputeJacobianAE(mbs, 1., 0., 0.)
        CT = np.array(solver.GetSystemJacobian())[:n, n+solver.GetODE1size():]
    finally:
        solver.FinalizeSolver(mbs, simulationSettings)
        RestoreSimulationSettings(simulationSettings, store)
    acting = np.any(CT != 0., axis=0)
    if acting.any():
        lambda0[acting] = np.linalg.lstsq(CT[:, acting], F, rcond=None)[0]
    return lambda0


def _AtStaticEquilibrium(mbs, simulationSettings, Linearize):
    """Linearize(simulationSettings) at the static equilibrium: SolveStatic, its solution as the initial state,
    the Jacobian of all loads and the derivative of the reaction forces of the constraints; the initial state of mbs
    is restored afterwards"""
    global _allLoadsInLinearization                                           # noqa: PLW0603
    if not mbs.systemIsConsistent:
        mbs.Assemble()
    initialState = mbs.systemData.GetSystemState(configuration=exudyn.ConfigurationType.Initial)
    numericalDifferentiation = simulationSettings.staticSolver.newton.numericalDifferentiation
    reactionDerivativeStored = numericalDifferentiation.constraintReactionDerivative
    try:
        numericalDifferentiation.constraintReactionDerivative = True #also in the static solve: a mechanism gets its stiffness from the reaction forces
        if len(initialState[3]) != 0: #the static solve starts with the reaction forces of the initial state, so that a mechanism has this stiffness already in its first Jacobian
            mbs.systemData.SetAECoordinates(_InitialReactionForces(mbs, simulationSettings), configuration=exudyn.ConfigurationType.Initial)
        SolveStatic(mbs, simulationSettings, updateInitialValues=True, storeSolver=False)
        _allLoadsInLinearization = True
        return Linearize(simulationSettings)
    finally:
        _allLoadsInLinearization = False
        numericalDifferentiation.constraintReactionDerivative = reactionDerivativeStored
        mbs.systemData.SetSystemState(systemStateList=initialState, configuration=exudyn.ConfigurationType.Initial)


@extends(exudyn.MainSystem)
def ComputeLinearizedSystem(mbs, 
                            simulationSettings = None,
                            projectIntoConstraintNullspace = False,
                            singularValuesTolerance = 1e-12,
                            returnConstraintJacobian = False,
                            returnConstraintNullspace = False,
                            autoAssemble = True,
                            useSparseMatrices = False,
                            computeAtStaticEquilibrium = False,
                            ) -> list:
    r"""compute the linearized equations M ddq + D dq_t + K dq = 0 of the ODE2 part of mbs; the constraints are included on request: returnConstraintJacobian gives C = C_q^T (nODE2 x nAE), returnConstraintNullspace the basis N (nDOF x nODE2) of the motions the constraints allow, q = N^T z, and projectIntoConstraintNullspace the reduced matrices N M N^T, N K N^T, N D N^T - the reduced coordinates z are not unique (any orthonormal basis of the null space), so they are meaningful only together with N; without these flags a system with constraints gives a warning; position-level constraints only, for velocity-level (nonholonomic) constraints see ComputeLinearizedMotion; for the eigenvalues see ComputeODE2Eigenvalues; the linearization is done at the initial state of the mbs, where the loads are not applied: with staticSolver.computeLoadsJacobian (default True) the matrices contain the Jacobian of the loads with a user function, the couplings they add - by the coordinates of their markers and those added by mbs.systemData.AddODE2LoadDependencies, e.g. a controller -, while constant loads such as gravity give no stiffness; with computeAtStaticEquilibrium=True, the static equilibrium of the loads is computed first (SolveStatic) and the linearization is done there, with the Jacobian of all loads and the derivative of the reaction forces of the constraints - at the initial state the reaction forces are those of the initial state, usually 0, so K lacks the stiffness of the reaction forces (e.g. of a pendulum); the initial state of mbs is not changed

    Args:
        mbs: the MainSystem containing the assembled system
        simulationSettings: specific simulation settings used for computation of jacobian (e.g., sparse mode in static solver enables sparse computation)
        projectIntoConstraintNullspace: if False, algebraic equations (and constraint jacobian) are not considered for the linearized system; if True, the equations are projected into the nullspace of the constraints in the current configuration, using singular value decomposition; in the latter case, the returned list contains [M, K, D, C, N] where C is the constraint jacobian and N is the nullspace matrix (C and N may be an empty list, depending on the following flags)
        singularValuesTolerance: tolerance used to distinguish between zero and nonzero singular values for algebraic constraints projection
        returnConstraintJacobian: if True, the returned list contains [M, K, D, C, N] where C is the constraint jacobian and N is the nullspace matrix (may be empty)
        returnConstraintNullspace: if True, the returned list contains [M, K, D, C, N] where C is the constraint jacobian (may be empty) and N is the nullspace matrix
        autoAssemble: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
        useSparseMatrices: if True, the matrices are computed with the sparse solver and returned as scipy.sparse.csr_matrix, without dense matrices on the way - for large systems; needs scipy; not together with projectIntoConstraintNullspace or returnConstraintNullspace, which need a dense singular value decomposition
        computeAtStaticEquilibrium: if True, the linearization is done at the static equilibrium of the loads, which SolveStatic computes first with simulationSettings, including the stiffness of all loads (e.g. gravity on a pendulum) and of the reaction forces; the initial state of mbs is restored afterwards

    Returns:
        :[ArrayLike, ArrayLike, ArrayLike]: [M, K, D]; list containing numpy mass matrix M, stiffness matrix K and damping matrix D (scipy.sparse.csr_matrix with useSparseMatrices=True); for constraints, see options with arguments above, return values may change to [M, K, D, C, N]

    Note:
        consider paper of Agundez, Vallejo, Freire, Mikkola, "The dependent coordinates in the linearization of constrained multibody systems: Handling and elimination", https://www.sciencedirect.com/science/article/pii/S0020740324000791

    Example:
        import exudyn as exu
        from exudyn.utilities import *
        import numpy as np
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #
        b0 = mbs.CreateMassPoint(referencePosition = [2,0,0],
                                 initialVelocity = [2*0,5,0],
                                 mass = 1, gravity = [0,-9.81,0],
                                 drawSize = 0.5, color=graphics.color.blue)
        #
        oGround = mbs.AddObject(ObjectGround())
        #add vertical spring
        oSD = mbs.CreateSpringDamper(itemNumbers=[oGround, b0],
                                     localPosition0=[2,1,0],
                                     localPosition1=[0,0,0],
                                     stiffness=1e4, damping=1e2,
                                     drawSize=0.2)
        #
        mbs.Assemble()
        [M,K,D] = mbs.ComputeLinearizedSystem()
        exu.Print('M=\n',M,'\nK=\n',K,'\nD=\n',D)
    """
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    if computeAtStaticEquilibrium:
        return _AtStaticEquilibrium(mbs, simulationSettings, lambda settings: ComputeLinearizedSystem(mbs, settings,
            projectIntoConstraintNullspace=projectIntoConstraintNullspace, singularValuesTolerance=singularValuesTolerance,
            returnConstraintJacobian=returnConstraintJacobian, returnConstraintNullspace=returnConstraintNullspace,
            autoAssemble=autoAssemble, useSparseMatrices=useSparseMatrices))
    if useSparseMatrices and (projectIntoConstraintNullspace or returnConstraintNullspace):
        raise ValueError('ComputeLinearizedSystem: useSparseMatrices=True cannot be combined with projectIntoConstraintNullspace '
                         'or returnConstraintNullspace, which need a dense singular value decomposition')

    #do not overide sensor files or solution files ...
    store = DeactivateWritingOfSolvers(simulationSettings)
    linearSolverTypeStored = UseSparseLinearSolver(simulationSettings, useSparseMatrices)

    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'ComputeLinearizedSystem: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    #use static solver, as it does not include factors from time integration (and no velocity derivatives) in the jacobian
    staticSolver = exudyn.MainSolverStatic()

    #initialize solver with initial values
    staticSolver.InitializeSolver(mbs, simulationSettings)

    nODE2 = staticSolver.GetODE2size()
    nODE1 = staticSolver.GetODE1size()
    nAE = staticSolver.GetAEsize()
    if nODE1 != 0:
        exudyn.diagnostics.Warn('solver.ODE1notSupported', 'ComputeLinearizedSystem: not implemented for ODE1 coordinates; results may be wrong')
    if nAE != 0 and not (projectIntoConstraintNullspace or returnConstraintJacobian or returnConstraintNullspace): #(#3821)
        exudyn.diagnostics.Warn('solver.constraintsIgnored', 'ComputeLinearizedSystem: the system has ' + str(nAE) + ' algebraic equations, '
                                'which M, K, D do not contain; returnConstraintJacobian, returnConstraintNullspace or '
                                'projectIntoConstraintNullspace include them')

    staticSolver.ComputeMassMatrix(mbs)
    Mode2 = staticSolver.GetSystemMassMatrix(sparse=useSparseMatrices)[0:nODE2,0:nODE2]

    staticSolver.ComputeJacobianODE2RHS(mbs,scalarFactor_ODE2=-1,
                                        scalarFactor_ODE2_t=0, 
                                        scalarFactor_ODE1=0,
                                        computeLoadsJacobian=_LoadsJacobian(simulationSettings, False)) #ODE2 part of jacobian ==> stored internally in solver

    if nAE != 0 and (projectIntoConstraintNullspace or returnConstraintJacobian or returnConstraintNullspace):
        #compute AE part of jacobian if needed for constraint projection
        staticSolver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., 
                                       scalarFactor_ODE1=0., #could be 1 to include ODE1 part
                                       velocityLevel=False)          

    jacobian = staticSolver.GetSystemJacobian(sparse=useSparseMatrices) #read out stored jacobian

    Kode2 = jacobian[0:nODE2,0:nODE2]    #obtain ODE2 part from jacobian == stiffness matrix

    staticSolver.ComputeJacobianODE2RHS(mbs,scalarFactor_ODE2=0,
                                        scalarFactor_ODE2_t=-1, 
                                        scalarFactor_ODE1=0,
                                        computeLoadsJacobian=_LoadsJacobian(simulationSettings, True)) #reset jacobian
    jacobian_t = staticSolver.GetSystemJacobian(sparse=useSparseMatrices) #read out stored jacobian
    
    Dode2 = jacobian_t[0:nODE2,0:nODE2] #obtain ODE2_t part from jacobian == damping matrix

    staticSolver.FinalizeSolver(mbs, simulationSettings) #close files, etc.
    RestoreSimulationSettings(simulationSettings, store)
    simulationSettings.linearSolver.solverType = linearSolverTypeStored

    #include constraints:
    listCN = []
    if nAE != 0 and (projectIntoConstraintNullspace or returnConstraintJacobian or returnConstraintNullspace):
        try:
            from scipy.linalg import svd
        except ImportError:
            raise ValueError('ComputeLinearizedSystem: missing scipy package; install with: pip install scipy')
        #use SVD to project equations into nullspace
        #constraint jacobian:
        C = jacobian[0:nODE2,nODE2+nODE1:]
        if returnConstraintJacobian:
            listCN = [C]
        else: listCN.append([])
        
        if projectIntoConstraintNullspace or returnConstraintNullspace:
            #compute SVD; D includes singular values
            [U,D,V] = svd(C)
            
            nnz = (abs(D) > singularValuesTolerance).sum() #size of constraints, often number of cols of C
    
            nullspace = U[:,nnz:].T 

            if returnConstraintNullspace:
                listCN.append(nullspace)
            else: listCN.append([])

    if nAE != 0 and projectIntoConstraintNullspace:
        Knullspace = nullspace @ Kode2 @ nullspace.T
        Mnullspace = nullspace @ Mode2 @ nullspace.T
        Dnullspace = nullspace @ Dode2 @ nullspace.T
            
        return [Mnullspace, Knullspace, Dnullspace] + listCN
    else:
        return [Mode2, Kode2, Dode2] + listCN

def _CoordinatesWithoutMass(mbs, M, indices):
    """the coordinates (of the full ODE2 vector) whose diagonal of the mass matrix is not positive, with their nodes"""
    diagonal = np.asarray(M.diagonal()).ravel()
    zero = [int(indices[i]) for i in range(len(diagonal)) if not diagonal[i] > 0.]
    nodes = []
    for n in range(mbs.systemData.NumberOfNodes()):
        ltg = list(mbs.systemData.GetNodeLTGODE2(n))
        local = [ltg.index(c) for c in zero if c in ltg]
        if local:
            nodes.append('node ' + str(n) + ' (' + mbs.GetNode(n)['nodeType'] + ', its coordinates ' + str(local) + ')')
    return zero, nodes


def _IsSymmetric(K):
    """True if the dense or sparse matrix K is symmetric to 1e-10 of its largest entry"""
    asymmetry = abs(K - K.T).max() if K.shape[0] else 0.
    return asymmetry <= 1e-10*(abs(K).max() if K.shape[0] else 0.)


def _WarnNonsymmetricStiffness(functionName, eigenSolver):
    exudyn.diagnostics.Warn('solver.nonsymmetricStiffness', functionName + ': the stiffness matrix is not symmetric '
                            '(e.g. by a controller, a follower load or friction); the eigenvalues are computed by '
                            + eigenSolver + ' and may be complex')


def _RealIfReal(values, vectors):
    """the real parts of eigenvalues and eigenvectors of a non-symmetric problem whose eigenvalues are real"""
    if np.abs(values.imag).max() <= 1e-10*max(1., np.abs(values).max()):
        return values.real, vectors.real
    return values, vectors


def _MassMatrixError(mbs, M, indices, functionName, error, projection=None):
    """the error of a mass matrix that is not positive definite, with the coordinates without mass; indices maps the rows
    of M to the ODE2 coordinates, None for a mass matrix projected into the nullspace of the constraints, for which
    projection = (the ODE2 mass matrix, the nullspace) gives the coordinates without mass that the nullspace moves"""
    if indices is None:
        text = functionName + ': the mass matrix projected into the nullspace of the constraints is not positive definite (' + str(error) + ')'
        if projection is not None: #(#3820)
            (Mfull, nullspace) = projection
            moved = np.abs(nullspace).max(axis=0) > 1e-12 if nullspace.shape[0] else np.zeros(Mfull.shape[0], dtype=bool)
            diagonal = np.asarray(Mfull.diagonal()).ravel()
            zero = [c for c in range(len(diagonal)) if not diagonal[c] > 0. and moved[c]]
            if zero:
                (zero, nodes) = _CoordinatesWithoutMass(mbs, Mfull[np.ix_(zero, zero)], zero)
                text += ('; no mass on the ODE2 coordinates ' + str(zero[:20]) + (' ...' if len(zero) > 20 else '')
                         + ', of ' + ', '.join(nodes[:10]) + ', which the constraints leave free - e.g. a body with mass 0 '
                         'or a beam with crossSectionInertia=0; constrain them or give them mass')
        return exudyn.ModelError(text)
    (zero, nodes) = _CoordinatesWithoutMass(mbs, M, indices)
    text = functionName + ': the mass matrix is not positive definite (' + str(error) + ')'
    if zero:
        text += ('; no mass on the ODE2 coordinates ' + str(zero[:20]) + (' ...' if len(zero) > 20 else '')
                 + ', of ' + ', '.join(nodes[:10]) + ' - e.g. a beam with crossSectionInertia=0 or a node without '
                 'a body; constrain them (constrainedCoordinates) or give them mass')
    return exudyn.ModelError(text)


#the eigenvalues of a non-symmetric stiffness (#3788); a mass matrix without mass on some coordinates (#3790)
def _GeneralizedEigenvalues(mbs, K, M, functionName, indices, projection=None):
    """[eigenvalues, eigenvectors] of K v = lambda M v, dense: eigh for a symmetric K, eig with a warning otherwise; a mass
    matrix that is not positive definite raises an error that names the coordinates without mass; indices maps the
    rows of M to the ODE2 coordinates, None for matrices projected into the nullspace of the constraints, then with
    projection as in _MassMatrixError"""
    from scipy.linalg import eigh, eig, LinAlgError                         # noqa: PLC0415
    try:
        if _IsSymmetric(K):
            return eigh(K, M)
        _WarnNonsymmetricStiffness(functionName, 'scipy.linalg.eig')
        [values, vectors] = eig(K, M)
    except LinAlgError as error:
        raise _MassMatrixError(mbs, M, indices, functionName, error, projection) from None
    if not np.isfinite(values).all():
        raise _MassMatrixError(mbs, M, indices, functionName, 'singular', projection)
    return list(_RealIfReal(values, vectors))


@docmeta(author='Johannes Gerstmayr, Michael Pieber')
@extends(exudyn.MainSystem)
def ComputeODE2Eigenvalues(mbs, 
                           simulationSettings = None,
                           useSparseSolver = False, numberOfEigenvalues = 0, constrainedCoordinates=[],
                           convert2Frequencies = False, useAbsoluteValues = True, 
                           computeComplexEigenvalues = False,
                           ignoreAlgebraicEquations=False, singularValuesTolerance=1e-12,
                           autoAssemble = True,
                           computeAtStaticEquilibrium = False,
                           ) -> list:
    r"""compute eigenvalues for unconstrained ODE2 part of mbs, which represent the square of the eigenfrequencies (in radiant) of the undamped system; the computation may include constraints in case that ignoreAlgebraicEquations=False (however, this currently does not generally work with non-holonomic systems); for algebraic constraints, however, a dense singular value decomposition of the constraint jacobian is used for the nullspace projection; the computation is done for the initial values of the mbs, independently of previous computations. If you would like to use the current state for the eigenvalue computation, you need to copy the current state to the initial state (using GetSystemState, SetSystemState, see [Section](#sec:mbs:systemData)); with useSparseSolver=True, mass and stiffness matrices are computed and exported as sparse matrices (unless computeComplexEigenvalues or the projection of algebraic equations needs them dense); the stiffness matrix contains the Jacobian of the loads with a user function as in ComputeLinearizedSystem, or with computeAtStaticEquilibrium=True the stiffness of all loads and of the reaction forces at the static equilibrium; a stiffness matrix that is not symmetric (a controller, a follower load) is solved by scipy.linalg.eig (scipy.sparse.linalg.eigs), with a warning, and may give complex eigenvalues; a mass matrix that is not positive definite raises an error naming the coordinates without mass

    Args:
        mbs: the MainSystem containing the assembled system
        simulationSettings: specific simulation settings used for computation of jacobian (e.g., sparse mode in static solver enables sparse computation)
        useSparseSolver: if False (only for small systems), all eigenvalues are computed in dense mode (slow for large systems!); if True, only the numberOfEigenvalues are computed (numberOfEigenvalues must be set!), and mass and stiffness matrices are computed with the sparse solver and exported as scipy sparse matrices, without dense matrices on the way; NOTE that the sparsesolver accuracy is much less than the dense solver
        numberOfEigenvalues: number of eigenvalues and eivenvectors to be computed; if numberOfEigenvalues==0, all eigenvalues will be computed (may be impossible for larger or sparse problems!)
        constrainedCoordinates: if this list is non-empty (and there are no algebraic equations or ignoreAlgebraicEquations=True), the integer indices represent constrained coordinates of the system, which are fixed during eigenvalue/vector computation; according rows/columns of mass and stiffness matrices are erased; in this case, algebraic equations of the system are ignored
        convert2Frequencies: if True, the square root is computed for eigenvalues, they are converted into frequencies (Hz), and the output is [eigenFrequencies, eigenVectors]
        useAbsoluteValues: if True, abs(eigenvalues) is used, which avoids problems for small (close to zero) eigenvalues; needed, when converting to frequencies
        computeComplexEigenvalues: if True, the system is converted into a system of first order differential equations, including damping terms; returned eigenvalues are complex and contain the 'damping' (=real) part and the eigenfrequency (=complex) part; for this case, set useAbsoluteValues=False (otherwise you will not get the complex values; values are unsorted, however!); also, convert2Frequencies must be False in this case! only implemented for dense solver
        ignoreAlgebraicEquations: if True, algebraic equations (and constraint jacobian) are not considered for eigenvalue computation; otherwise, the solver tries to automatically project the system into the nullspace kernel of the constraint jacobian using a SVD; this gives eigenvalues of the constrained system; eigenvectors are not computed
        singularValuesTolerance: tolerance used to distinguish between zero and nonzero singular values for algebraic constraints projection
        autoAssemble: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
        computeAtStaticEquilibrium: if True, the eigenvalues are computed at the static equilibrium of the loads, which SolveStatic computes first with simulationSettings, including the stiffness of all loads (e.g. gravity on a pendulum) and of the reaction forces; the initial state of mbs is restored afterwards

    Returns:
        :[ArrayLike, ArrayLike]: [eigenValues, eigenVectors]; eigenValues being a numpy array of eigen values ($\omega_i^2$, being the squared eigen frequencies in ($\omega_i$ in rad/s)!), eigenVectors a numpy array containing the eigenvectors in every column

    Example:
         #take any example from the Examples or TestModels folder, e.g., 'cartesianSpringDamper.py' and run it
         #specific example:
        import exudyn as exu
        from exudyn.utilities import *
        import numpy as np
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #
        b0 = mbs.CreateMassPoint(referencePosition = [2,0,0],
                                 mass = 1, gravity = [0,-9.81,0],
                                 drawSize = 0.5, color=graphics.color.blue)
        #
        oGround = mbs.AddObject(ObjectGround())
        #add vertical spring
        oSD = mbs.CreateSpringDamper(itemNumbers=[oGround, b0],
                                     localPosition0=[2,1,0],
                                     localPosition1=[0,0,0],
                                     stiffness=1e4, damping=1e2,
                                     drawSize=0.2)
        #
        mbs.Assemble()
        #
        [eigenvalues, eigenvectors] = mbs.ComputeODE2Eigenvalues()
        #==>eigenvalues contain the eigenvalues of the ODE2 part of the system in the current configuration
        #
        #compute eigenfrequencies in Hz (analytical: 100/2/pi Hz for y-direction):
        [eigenvaluesHz, ev] = mbs.ComputeODE2Eigenvalues(convert2Frequencies=True)
        #
        #compute complex eigenvalues:
        [eigenvaluesComplex, ev] = mbs.ComputeODE2Eigenvalues(computeComplexEigenvalues=True,
                                                              useAbsoluteValues=False)
    """
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    if computeAtStaticEquilibrium:
        return _AtStaticEquilibrium(mbs, simulationSettings, lambda settings: ComputeODE2Eigenvalues(mbs, settings,
            useSparseSolver=useSparseSolver, numberOfEigenvalues=numberOfEigenvalues, constrainedCoordinates=constrainedCoordinates,
            convert2Frequencies=convert2Frequencies, useAbsoluteValues=useAbsoluteValues,
            computeComplexEigenvalues=computeComplexEigenvalues, ignoreAlgebraicEquations=ignoreAlgebraicEquations,
            singularValuesTolerance=singularValuesTolerance, autoAssemble=autoAssemble))

    store = DeactivateWritingOfSolvers(simulationSettings)

    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'ComputeODE2Eigenvalues: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    #sparse matrices where the eigenvalues are computed with eigsh (#1529); the projection into the nullspace of the
    #constraints and the complex eigenvalues work on dense matrices
    sparseMatrices = (useSparseSolver and not computeComplexEigenvalues
                      and (constrainedCoordinates != [] or ignoreAlgebraicEquations or mbs.systemData.AEsize() == 0))
    linearSolverTypeStored = UseSparseLinearSolver(simulationSettings, sparseMatrices)

    try:
        from scipy.linalg import eig, svd  #eig for standard eigen value problems; the generalized ones by _GeneralizedEigenvalues
        from scipy.sparse.linalg import eigsh #eigh for symmetric matrices, positive definite
        from scipy.sparse import csr_matrix
    except ImportError:
        raise ValueError('ComputeODE2Eigenvalues: missing scipy package; install with: pip install scipy')

    #use static solver, as it does not include factors from time integration (and no velocity derivatives) in the jacobian
    staticSolver = exudyn.MainSolverStatic()

    #initialize solver with initial values
    staticSolver.InitializeSolver(mbs, simulationSettings)

    nODE2 = staticSolver.GetODE2size()
    nODE1 = staticSolver.GetODE1size()
    nAE = staticSolver.GetAEsize()
    if nODE1 != 0:
        exudyn.diagnostics.Warn('solver.ODE1notSupported', 'ComputeODE2Eigenvalues: not implemented for ODE1 coordinates; results may be wrong')

    staticSolver.ComputeMassMatrix(mbs)
    Mode2 = staticSolver.GetSystemMassMatrix(sparse=sparseMatrices)[0:nODE2,0:nODE2]

    #compute ODE2 part of jacobian ==> stored internally in solver
    staticSolver.ComputeJacobianODE2RHS(mbs,scalarFactor_ODE2=-1,
                                        scalarFactor_ODE2_t=0, 
                                        scalarFactor_ODE1=0,    #could be 1 to include ODE1 part
                                        computeLoadsJacobian=_LoadsJacobian(simulationSettings, False))
    if nAE != 0:
        #compute AE part of jacobian if needed for constraint projection
        staticSolver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., 
                                       scalarFactor_ODE1=0., #could be 1 to include ODE1 part
                                       velocityLevel=False)          
    
    jacobian = staticSolver.GetSystemJacobian(sparse=sparseMatrices) #read out stored jacobian; includes ODE2, ODE1 and nAE part

    #obtain ODE2 part from jacobian == stiffness matrix
    Kode2 = jacobian[0:nODE2,0:nODE2]

    if computeComplexEigenvalues:
        if convert2Frequencies:
            raise ValueError('ComputeODE2Eigenvalues: In case of computeComplexEigenvalues=True, you must set convert2Frequencies=False !')
            
        #compute damping matrix
        staticSolver.ComputeJacobianODE2RHS(mbs,scalarFactor_ODE2=0,
                                                scalarFactor_ODE2_t=-1, 
                                                scalarFactor_ODE1=0,    #could be 1 to include ODE1 part
                                                computeLoadsJacobian=_LoadsJacobian(simulationSettings, True))
        jacobianD = staticSolver.GetSystemJacobian() #read out stored jacobian; includes ODE2, ODE1 and nAE part
        Dode2 = jacobianD[0:nODE2,0:nODE2]

    remappingIndices = np.arange(nODE2) #maps new coordinates to original (full) ones
    if constrainedCoordinates != [] and sparseMatrices:
        remappingIndices = np.delete(remappingIndices, constrainedCoordinates)
        Mode2 = Mode2[remappingIndices][:, remappingIndices]
        Kode2 = Kode2[remappingIndices][:, remappingIndices]
    elif constrainedCoordinates != []:
        Mode2 = np.delete(np.delete(Mode2, constrainedCoordinates, 0), constrainedCoordinates, 1)
        Kode2 = np.delete(np.delete(Kode2, constrainedCoordinates, 0), constrainedCoordinates, 1)
        if computeComplexEigenvalues:
            Dode2 = np.delete(np.delete(Dode2, constrainedCoordinates, 0), constrainedCoordinates, 1)
        
        remappingIndices = np.delete(remappingIndices, constrainedCoordinates)

    staticSolver.FinalizeSolver(mbs, simulationSettings) #close files, etc.
    RestoreSimulationSettings(simulationSettings, store)
    simulationSettings.linearSolver.solverType = linearSolverTypeStored

    if nAE != 0 and not ignoreAlgebraicEquations and constrainedCoordinates != []:
        raise ValueError('ComputeODE2Eigenvalues: in case of algebraic equations, either ignoreAlgebraicEquations=True or constrainedCoordinates=[]')


    if constrainedCoordinates != [] or nAE == 0 or ignoreAlgebraicEquations:
        if not useSparseSolver:
            if not computeComplexEigenvalues:
                [eigenValuesUnsorted, eigenVectors] = _GeneralizedEigenvalues(mbs, Kode2, Mode2, 'ComputeODE2Eigenvalues', remappingIndices) #omega^2 ... squared eigen frequencies (rad/s)
            else:
                #complex eigenvalues
                B = np.block([[                  Kode2, Dode2     ],
                              [np.zeros((nODE2,nODE2)),-Mode2     ]])
            
                A = np.block([[np.zeros((nODE2,nODE2)), Mode2                    ],
                              [                  Mode2, np.zeros((nODE2,nODE2))]])                
                Amod = -np.dot(np.linalg.inv(A),B)
                [eigenValuesUnsorted, eigenVectors] = eig(Amod)
            
            if useAbsoluteValues:
                sortIndices = np.argsort(abs(eigenValuesUnsorted)) #get resorting index
                eigenValues = np.sort(a=abs(eigenValuesUnsorted)) #eigh returns unsorted eigenvalues...
            else:
                sortIndices = np.argsort(eigenValuesUnsorted) #get resorting index
                eigenValues = np.sort(a=eigenValuesUnsorted) #eigh returns unsorted eigenvalues...
            if numberOfEigenvalues > 0:
                eigenValues = eigenValues[0:numberOfEigenvalues]
                sortIndices = sortIndices[0:numberOfEigenvalues]
            eigenVectors = eigenVectors[:,sortIndices] #eigenvectors are given in columns!
        else:
            if computeComplexEigenvalues:
                raise ValueError('ComputeODE2Eigenvalues: computeComplexEigenvalues must be False with sparse solvers')
            if numberOfEigenvalues == 0: #compute all eigenvalues
                numberOfEigenvalues = nODE2
    
            Kcsr = csr_matrix(Kode2)
            Mcsr = csr_matrix(Mode2)
    
            #use "LM" (largest magnitude), but shift-inverted mode with sigma=0, to find the zero-eigenvalues:
            #see https://docs.scipy.org/doc/scipy/reference/tutorial/arpack.html
            from exudyn.advancedUtilities import _ArpackStartVector # noqa: PLC0415
            try:
                if _IsSymmetric(Kcsr):
                    [eigenValues, eigenVectors] = eigsh(A=Kcsr, k=numberOfEigenvalues, M=Mcsr, v0=_ArpackStartVector(Kcsr.shape[0]),
                                                        which='LM', sigma=0, mode='normal')
                else: #a non-symmetric stiffness matrix (#3788)
                    from scipy.sparse.linalg import eigs #noqa: PLC0415
                    _WarnNonsymmetricStiffness('ComputeODE2Eigenvalues', 'scipy.sparse.linalg.eigs')
                    [eigenValues, eigenVectors] = _RealIfReal(*eigs(A=Kcsr, k=min(numberOfEigenvalues, nODE2-2), M=Mcsr, v0=_ArpackStartVector(Kcsr.shape[0]),
                                                                    which='LM', sigma=0))
            except (RuntimeError, ValueError) as error: #ARPACK or the factorization: a mass matrix without mass (#3790)
                if (np.asarray(Mcsr.diagonal()) > 0).all():
                    raise
                raise _MassMatrixError(mbs, Mcsr, remappingIndices, 'ComputeODE2Eigenvalues', error) from None
    
            #sort eigenvalues
            if useAbsoluteValues:
                sortIndices = np.argsort(abs(eigenValues)) #get resorting index
                eigenValues = np.sort(a=abs(eigenValues))
            else:
                sortIndices = np.argsort(eigenValues) #get resorting index
                eigenValues = np.sort(a=eigenValues)
            eigenVectors = eigenVectors[:,sortIndices] #eigenvectors are given in columns!

        eigenVectorsNew = np.zeros((nODE2,numberOfEigenvalues))
        if constrainedCoordinates != []:
            for i in range(numberOfEigenvalues):
                eigenVectorsNew[remappingIndices,i] = eigenVectors[:,i]
            eigenVectors = eigenVectorsNew
    else: #this includes general constraints and requires different solvers
                             
        if useSparseSolver:
            raise ValueError('ComputeODE2Eigenvalues: in case of algebraic equations and ignoreAlgebraicEquations=False, useSparseSolver must be False')
        #use SVD to project equations into nullspace
        #constraint jacobian:
        C = jacobian[0:nODE2,nODE2+nODE1:]
        
        #compute SVD; D includes singular values
        [U,D,V] = svd(C)
        
        nnz = (abs(D) > singularValuesTolerance).sum() #size of constraints, often number of cols of C
        
        nullspace = U[:,nnz:].T #U[nnz:]
        Knullspace = nullspace@Kode2@nullspace.T
        Mnullspace = nullspace@Mode2@nullspace.T
        nODE2ns = Knullspace.shape[0]
            
        if computeComplexEigenvalues:
            Dnullspace = nullspace@Dode2@nullspace.T
            #A*q_t + B*q=0 => q=[x,v]
            #[0  M] [x_t]   [K  D] [x]
            #[    ]*[   ] + [    ]*[ ] = 0
            #[I  0] [v_t]   [0 -I] [v]
            #complex eigenvalues
            B = np.block([[                 Knullspace,  Dnullspace                   ],
                          [np.zeros((nODE2ns,nODE2ns)), -Mnullspace                   ]])
        
            A = np.block([[np.zeros((nODE2ns,nODE2ns)), Mnullspace                 ],
                          [                 Mnullspace, np.zeros((nODE2ns,nODE2ns))]])                
            Amod = -np.dot(np.linalg.inv(A),B)
            [eigenValuesUnsorted, eigenVectorsReduced] = eig(Amod)
        else:
            [eigenValuesUnsorted, eigenVectorsReduced] = _GeneralizedEigenvalues(mbs, Knullspace, Mnullspace, 'ComputeODE2Eigenvalues', None,
                                                                                 projection=(Mode2, nullspace))
            
        if useAbsoluteValues:
            sortIndices = np.argsort(abs(eigenValuesUnsorted)) #get resorting index
            eigenValues = np.sort(a=abs(eigenValuesUnsorted)) #eigh returns unsorted eigenvalues...
        else:
            sortIndices = np.argsort(eigenValuesUnsorted) #get resorting index
            eigenValues = np.sort(a=eigenValuesUnsorted) #eigh returns unsorted eigenvalues...

        if numberOfEigenvalues > 0:
            eigenValues = eigenValues[0:numberOfEigenvalues]
            sortIndices = sortIndices[0:numberOfEigenvalues]
        eigenVectorsReduced = eigenVectorsReduced[:,sortIndices] #eigenvectors are given in columns!

        if computeComplexEigenvalues:
            eigenVectors = np.block([nullspace.T, nullspace.T]) @ eigenVectorsReduced
        else:
            eigenVectors = nullspace.T @ eigenVectorsReduced



    if convert2Frequencies: #not possible for computeComplexEigenvalues !
        if np.iscomplexobj(eigenValues) and not useAbsoluteValues:
            raise ValueError('ComputeODE2Eigenvalues: the eigenvalues are complex (a stiffness matrix that is not symmetric); '
                             'use convert2Frequencies=False, or computeComplexEigenvalues=True for the damped system')
        eigenFrequencies = np.sqrt(eigenValues)/(2*np.pi)
        return [eigenFrequencies, eigenVectors]
    else:
        return [eigenValues, eigenVectors]


def _LinearizedMotionMatrices(mbs, simulationSettings, differentiationStep):
    """the matrices of ComputeLinearizedMotion about the initial state of the assembled mbs, by central differences of
    the residuals: the dict data of its Returns without the eigenvectors and the cyclic directions, with the residual
    F - C^T lambda0 'residual' and the constraints 'constraintValues' as vectors, and the right-hand side F0"""
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    store = DeactivateWritingOfSolvers(simulationSettings)
    solver = exudyn.MainSolverStatic() #only to evaluate the residuals; nothing is solved
    solver.InitializeSolver(mbs, simulationSettings)
    (n, m) = (solver.GetODE2size(), solver.GetAEsize())
    if solver.GetODE1size() != 0:
        solver.FinalizeSolver(mbs, simulationSettings)
        RestoreSimulationSettings(simulationSettings, store)
        raise ValueError('ComputeLinearizedMotion: not implemented for ODE1 coordinates')
    current = exudyn.ConfigurationType.Current
    q0 = np.array(mbs.systemData.GetODE2Coordinates(exudyn.ConfigurationType.Initial))
    v0 = np.array(mbs.systemData.GetODE2Coordinates_t(exudyn.ConfigurationType.Initial))

    def SetState(q, v):
        mbs.systemData.SetODE2Coordinates(q, configuration=current)
        mbs.systemData.SetODE2Coordinates_t(v, configuration=current)
    def F(q, v): #the ODE2 right hand side
        SetState(q, v)
        solver.ComputeODE2RHS(mbs)
        return np.array(solver.GetSystemResidual()[:n])
    def G(q, v): #the constraints, each at its own level
        SetState(q, v)
        solver.ComputeAlgebraicEquations(mbs)
        return np.array(solver.GetSystemResidual()[n:])
    def CT(q, v):
        SetState(q, v)
        solver.ComputeJacobianODE2RHS(mbs, 0., 0., 0.) #sets the Jacobian to zero
        solver.ComputeJacobianAE(mbs, 1., 0., 0.)
        return np.array(solver.GetSystemJacobian())[:n, n:]
    def Derivative(function, ofVelocity):
        columns = []
        for i in range(n):
            d = np.zeros(n)
            d[i] = differentiationStep
            if ofVelocity: columns += [(function(q0, v0 + d) - function(q0, v0 - d))/(2*differentiationStep)]
            else:          columns += [(function(q0 + d, v0) - function(q0 - d, v0))/(2*differentiationStep)]
        return np.array(columns).T.reshape((-1, n))

    try:
        SetState(q0, v0)
        solver.ComputeMassMatrix(mbs)
        M = np.array(solver.GetSystemMassMatrix())[:n, :n]
        (F0, G0) = (F(q0, v0), G(q0, v0))
        CT0 = CT(q0, v0) if m else np.zeros((n, 0))
        lambda0 = np.linalg.lstsq(CT0, F0, rcond=None)[0] if m else np.zeros(0)
        data = {'M': M, 'CT': CT0, 'lambda0': lambda0,
                'residual': F0 - CT0 @ lambda0, 'constraintValues': G0,
                'steadyResidual': np.max(np.abs(F0 - CT0 @ lambda0), initial=0.),
                'constraintResidual': np.max(np.abs(G0), initial=0.),
                'K': -Derivative(F, False) + (Derivative(lambda q, v: CT(q, v) @ lambda0, False) if m else 0.),
                'D': -Derivative(F, True),
                'Gq': Derivative(G, False), 'Gv': Derivative(G, True)}
    finally:
        SetState(q0, v0)
        solver.FinalizeSolver(mbs, simulationSettings)
        RestoreSimulationSettings(simulationSettings, store)

    return (data, F0)


def _BlockScaling(A, sizes):
    """the scaling dl A dr of the rows and the columns by blocks of the given sizes, so that the largest entries of the
    blocks are near 1 (equilibration of Ruiz by powers of 2); the ranks of ComputeLinearizedMotion are decided on it, as
    the blocks of stiffness, mass and constraints differ by many orders of magnitude, and the entries of a block keep
    their relation, which leaves its noise of the differentiation small"""
    ends = np.cumsum(sizes)
    blocks = [slice(e - s, e) for (s, e) in zip(sizes, ends)]
    norms = np.array([[np.max(np.abs(A[i, j]), initial=0.) for j in blocks] for i in blocks])
    (bl, br) = (np.ones(len(sizes)), np.ones(len(sizes)))
    for _ in range(20):
        for axis in [1, 0]:
            largest = np.max(bl[:, None]*norms*br, axis=axis)
            factor = np.where(largest > 0, 2.**np.round(-0.5*np.log2(np.where(largest > 0, largest, 1.))), 1.)
            if axis == 1: bl *= factor
            else:         br *= factor
    return (np.repeat(bl, sizes), np.repeat(br, sizes))


def _CyclicDirections(K, CT, Gq, tolerance):
    """the cyclic coordinates of ComputeLinearizedMotion: the position directions s without stiffness, K s + C^T mu = 0
    and Gq s = 0, as orthonormal columns"""
    import scipy.linalg                                                         # noqa: PLC0415
    (n, m) = (K.shape[0], CT.shape[1])
    B = np.block([[K, CT], [Gq, np.zeros((m, m))]])
    (dl, dr) = _BlockScaling(B, [n, m])
    (U, sv, Vh) = np.linalg.svd(dl[:, None]*B*dr)
    return scipy.linalg.orth((dr[:, None]*Vh[(sv > tolerance*sv[0]).sum():].T)[:n]) if sv[0] > 0 else np.eye(n)


@extends(exudyn.MainSystem)
def ComputeLinearizedMotion(mbs,
                            simulationSettings = None,
                            leaveOutCyclicCoordinates = True,
                            leaveOutSteadyMotions = True,
                            tolerance = 1e-8,
                            differentiationStep = 1e-6,
                            autoAssemble = True,
                            computeEigenvectors = False,
                            ) -> list:
    r"""compute the eigenvalues of the motion given by the initial state of mbs, linearized about it - a steady motion, e.g. a vehicle, a bicycle or a rolling disc at constant speed, also with constraints on velocity level (nonholonomic, e.g. ObjectJointRollingDisc), which ComputeLinearizedSystem and ComputeODE2Eigenvalues cannot linearize; the motion must have constant coordinate velocities and no accelerations, so rotations are given by nodes with Tait-Bryan angles (RotationRxyz) or rotation vectors rather than Euler parameters; the linearized equations follow from central differences of the residuals the solver evaluates: M ddq + D dq_t + K dq + C^T dlambda = 0 with K = -dF/dq + d(C^T lambda0)/dq including the reaction forces lambda0 of the motion, D = -dF/dq_t (gyroscopic terms), and the constraints dg/dq dq + dg/dq_t dq_t = 0 of each constraint at its own level; the reaction forces lambda0 follow by least squares from F = C^T lambda0, and a warning is given if the initial state is not a steady motion (accelerations) or does not fulfill the constraints; dense matrices with 4n evaluations of the residuals and 2n of the constraint Jacobian for n ODE2 coordinates, for small systems; needs scipy; the initial state of mbs is not changed

    Args:
        mbs: the MainSystem containing the system; the motion is its initial state (initial coordinates and velocities)
        simulationSettings: the settings for the evaluation of the residuals (no solve is done)
        leaveOutCyclicCoordinates: if True, the cyclic coordinates are left out - the position directions without stiffness K s + C^T mu = 0 that fulfill the constraints, e.g. the translation of a vehicle and the rotation of its wheels; they would give zero eigenvalues
        leaveOutSteadyMotions: if True, the neighbouring steady motions are left out - the zero eigenvalues of the reduced system, e.g. a slightly different speed or heading; otherwise their zero eigenvalues are returned
        tolerance: relative tolerance of the singular values that decide the cyclic coordinates, of the matrices scaled by blocks (stiffness, mass, constraints), so that a stiff system keeps its constraints; directions that neither the system matrix nor the mass matrix sees (e.g. the multiplier of a free axis of a joint) are left out; 1e-4*tolerance for the zero eigenvalues of the steady motions; an eigenvalue larger than norm(A)/(sqrt(tolerance) norm(E)) of the system matrices A, E is counted as infinite (those of the constraints, which the central differences only approximate) and left out
        differentiationStep: the step of the central differences, absolute, in the units of the coordinates and velocities
        autoAssemble: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() first
        computeEigenvectors: if True, data also holds 'eigenvectors', the eigenvectors of the ODE2 coordinates (complex, one column of unit norm per eigenvalue, in its order), e.g. for the mode tracking and the whirl of a Campbell diagram

    Returns:
        :[ArrayLike, dict]: [eigenvalues, data]: the eigenvalues, a complex numpy array sorted by real part, then by imaginary part, and a dictionary data of the mass matrix 'M', stiffness 'K', damping 'D', the transposed constraint Jacobian 'CT', the derivatives 'Gq', 'Gv' of the constraints by the coordinates and the velocities, the reaction forces 'lambda0', the largest residuals 'steadyResidual' (of F - C^T lambda0) and 'constraintResidual' and these residuals as vectors 'residual' and 'constraintValues', the cyclic directions 'cyclicDirections' (orthonormal columns), and 'eigenvectors' with computeEigenvectors

    Note:
        the eigenvalues of the benchmark bicycle of Meijaard et al. 2007 over its speed are computed in the test model bicycleLinearizationTest; the cyclic coordinates of a holonomic system are those of a mechanism without stiffness; with leaveOutCyclicCoordinates=False they remain as zero eigenvalues

    Example:
        import exudyn as exu
        from exudyn.utilities import *
        import numpy as np
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #a mass on a spring, moving with constant velocity along x: the x-direction is cyclic
        b0 = mbs.CreateMassPoint(referencePosition=[0,0,0], initialVelocity=[2,0,0], mass=2)
        mbs.CreateCartesianSpringDamper(itemNumbers=[mbs.CreateGround(), b0], stiffness=[0,8,8], damping=[0,0,0.4])
        mbs.Assemble()
        [values, data] = mbs.ComputeLinearizedMotion()
        exu.Print('eigenvalues:', values) #+-2i in y, -0.1+-1.997i in z
    """
    import scipy.linalg                                                         # noqa: PLC0415
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()
    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'ComputeLinearizedMotion: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    (data, F0) = _LinearizedMotionMatrices(mbs, simulationSettings, differentiationStep)
    (n, m) = (data['M'].shape[0], len(data['lambda0']))
    CT0 = data['CT']

    level = 1e-6*max(1., np.max(np.abs(F0), initial=0.))
    if data['steadyResidual'] > level:
        exudyn.diagnostics.Warn('solver.notSteadyMotion', 'ComputeLinearizedMotion: the initial state is not a steady motion, '
                                'its accelerations do not vanish (largest residual ' + str(data['steadyResidual']) + '); the '
                                'eigenvalues are those of a linearization about a state, not about a motion')
    if data['constraintResidual'] > level:
        exudyn.diagnostics.Warn('solver.notSteadyMotion', 'ComputeLinearizedMotion: the initial state does not fulfill the '
                                'constraints (largest residual ' + str(data['constraintResidual']) + ')')

    (M, K, D, Gq, Gv) = (data['M'], data['K'], data['D'], data['Gq'], data['Gv'])
    #1. the cyclic coordinates: the position directions s without stiffness, K s + C^T mu = 0 and Gq s = 0
    S = _CyclicDirections(K, CT0, Gq, tolerance) if leaveOutCyclicCoordinates else np.zeros((n, 0))
    data['cyclicDirections'] = S
    T = scipy.linalg.null_space(S.T) if S.shape[1] else np.eye(n) #the other coordinates dq = T y; y' = T^T dv
    nr = T.shape[1]
    #the descriptor system in (y, dv, dlambda): E x' = A x
    E = scipy.linalg.block_diag(np.eye(nr), M, np.zeros((m, m)))
    A = np.block([[np.zeros((nr, nr)), T.T, np.zeros((nr, m))], [-K @ T, -D, -CT0], [Gq @ T, Gv, np.zeros((m, m))]])
    #2. the null spaces of A: the directions that E does not see either, Ys^T E = 0 and E Xs = 0, make the pencil
    #singular (e.g. the multiplier of a free axis of a joint, which acts on no coordinate) and are left out; the
    #others are the neighbouring steady motions, the zero eigenvalues; the other eigenvectors fulfill Y0^T E x = 0
    #with the left null space Y0, and the pencil is restricted to them; the ranks are decided on the scaled pencil
    N = A.shape[0]
    (dl, dr) = _BlockScaling(A, [nr, n, m])
    (Ab, Eb) = (dl[:, None]*A*dr, dl[:, None]*E*dr)
    def Split(N, B): #the columns of N = [the part with B N = 0, the rest], by the singular values of B N
        (u, s, vh) = np.linalg.svd(B @ N)
        r = (s > tolerance*np.linalg.norm(Eb, 2)).sum()
        return (N @ vh[r:].conj().T, N @ vh[:r].conj().T)
    (W, Q) = (np.eye(N), np.eye(N))
    (U, sv, Vh) = np.linalg.svd(Ab)
    k = (sv < 1e-4*tolerance*sv[0]).sum()
    if k:
        (Ys, Yr) = Split(U[:, N-k:], Eb.T)
        (Xs, Xr) = Split(Vh[N-k:].conj().T, Eb)
        if leaveOutSteadyMotions:
            W = scipy.linalg.null_space(U[:, N-k:].T)
            Q = scipy.linalg.null_space(np.vstack([Yr.T @ Eb, Xs.T]))
        else:
            W = scipy.linalg.null_space(Ys.T) if Ys.shape[1] else W
            Q = scipy.linalg.null_space(Xs.T) if Xs.shape[1] else Q
        (W, Q) = (dl[:, None]*W, dr[:, None]*Q) #W^T A Q of the pencil not scaled
        if W.shape[1] != Q.shape[1]:
            raise ValueError('ComputeLinearizedMotion: the linearized equations are singular in ' + str(Ys.shape[1]) +
                             ' equations and ' + str(Xs.shape[1]) + ' unknowns, which do not match; check the system '
                             'for redundant constraints (ComputeSystemDegreeOfFreedom)')
    if computeEigenvectors:
        [[alpha, beta], vectors] = scipy.linalg.eig(W.T @ A @ Q, W.T @ E @ Q, homogeneous_eigvals=True)
    else:
        [alpha, beta] = scipy.linalg.eigvals(W.T @ A @ Q, W.T @ E @ Q, homogeneous_eigvals=True)
    largest = np.linalg.norm(A, 2)/(np.sqrt(tolerance)*np.linalg.norm(E, 2))
    finite = np.abs(beta)*largest > np.abs(alpha)
    values = alpha[finite]/beta[finite]
    scale = max(np.max(np.abs(values), initial=0.), 1e-300) #the real parts of a complex pair differ in the last digits
    order = np.lexsort((values.imag, np.round(values.real/scale, 8)))
    if computeEigenvectors: #the coordinates dq = T y of the states x = (y, dv, dlambda) = Q z
        modes = T @ (Q @ vectors[:, finite][:, order])[:nr]
        data['eigenvectors'] = modes/np.maximum(np.linalg.norm(modes, axis=0), 1e-300)
    return [values[order], data]


@extends(exudyn.MainSystem)
def ComputeSystemDegreeOfFreedom(mbs,
                simulationSettings = None,
                threshold = 1e-12, verbose=False, useSVD=False,
                autoAssemble = True,
                ) -> dict:
    """compute system DOF numerically, considering Grübler-Kutzbach formula as well as redundant constraints; uses numpy matrix rank or singular value decomposition of scipy (useSVD=True)

    Args:
        mbs: MainSystem for which DOF shall be computed
        simulationSettings: used e.g. for settings regarding numerical differentiation; default settings may be used in most cases
        threshold: threshold factor for singular values which estimate the redundant constraints
        useSVD: use singular value decomposition directly, also showing SVD values if verbose=True
        verbose: if True, it will show the singular values and one may decide if the threshold shall be adapted
        autoAssemble: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls

    Returns:
        :dict: returns dictionary with key words 'degreeOfFreedom', 'redundantConstraints', 'nODE2', 'nODE1', 'nAE', 'nPureAE', where: degreeOfFreedom = the system degree of freedom computed numerically, redundantConstraints=the number of redundant constraints, nODE2=number of ODE2 coordinates, nODE1=number of ODE1 coordinates, nAE=total number of constraints, nPureAE=number of constraints on algebraic variables (e.g., lambda=0) that are not coupled to ODE2 coordinates

    Note:
        this approach could possibly fail with special constraints! Currently only works with dense matrices, thus it will be slow for larger systems

    Example:
        import exudyn as exu
        from exudyn.utilities import *
        import numpy as np
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        #
        b0 = mbs.CreateRigidBody(inertia = InertiaCuboid(density=5000,
                                                         sideLengths=[1,0.1,0.1]),
                                 referencePosition = [6,0,0],
                                 initialAngularVelocity = [0,8,0],
                                 gravity = [0,-9.81,0],
                                 graphicsDataList = [exu.graphics.Brick(size=[1,0.1,0.1],
                                                                              color=graphics.color.orange)])
        oGround = mbs.AddObject(ObjectGround())
        mbs.CreateGenericJoint(itemNumbers=[oGround, b0], position=[5.5,0,0],
                               constrainedAxes=[1,1,1, 1,0,0],
                               rotationMatrixAxes=RotationMatrixX(0.125*pi), #tilt axes
                               useGlobalFrame=True, axesRadius=0.02, axesLength=0.2)
        #
        mbs.Assemble()
        dof = mbs.ComputeSystemDegreeOfFreedom(verbose=1)['degreeOfFreedom'] #print out details
    """
    if simulationSettings is None: simulationSettings = exudyn.SimulationSettings()

    #use static solver, as it does not include factors from time integration (and no velocity derivatives) in the jacobian
    store = DeactivateWritingOfSolvers(simulationSettings)

    if not mbs.systemIsConsistent and autoAssemble:
        exudyn.diagnostics.Warn('solver.autoAssemble', 'ComputeSystemDegreeOfFreedom: mbs.systemIsConsistent=False, therefore calling mbs.Assemble() before solving; to avoid this, set autoAssemble=False')
        mbs.Assemble()

    staticSolver = exudyn.MainSolverStatic()
    #initialize solver with initial values
    staticSolver.InitializeSolver(mbs, simulationSettings)

    nODE2 = staticSolver.GetODE2size()
    nODE1 = staticSolver.GetODE1size()
    if nODE1 != 0:
        exudyn.diagnostics.Warn('solver.ODE1notSupported', 'ComputeSystemDegreeOfFreedom(...) not suitable in case of ODE1 coordinates; ODE1 coordinates will not count as additional DOF!')
    nODE12 = nODE2+nODE1
    nAE = staticSolver.GetAEsize()

    #reset jacobian    
    staticSolver.ComputeJacobianODE2RHS(mbs,scalarFactor_ODE2=-1,
                                        scalarFactor_ODE2_t=0, 
                                        scalarFactor_ODE1=0)    #compute ODE2 part of jacobian ==> stored internally in solver
    staticSolver.ComputeJacobianAE(mbs, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., velocityLevel=False)
    jacobian = staticSolver.GetSystemJacobian()#.round(20) #read out stored jacobian

    Code2 = jacobian[0:nODE2, nODE12:]    #C_q: constraint jacobian
    Cae = jacobian[nODE12:,nODE12:]       #C_lambda
    Call =  jacobian[:, nODE12:]
    
    staticSolver.FinalizeSolver(mbs, simulationSettings) #close files, etc.
    #restore old settings:
    RestoreSimulationSettings(simulationSettings, store)
    
    if verbose == 2:
        exudyn.Print('Code2=\n', Code2, sep='')
        exudyn.Print('Cae  =\n', Cae, sep='')

    if useSVD:
        try:
            from scipy.linalg import svdvals#, svd
        except ImportError:
            raise ValueError('ComputeSystemDegreeOfFreedom: missing scipy package; install with: pip install scipy')

    
    nRedundant = 0
    nPureAE = 0
    if nAE != 0:

        if useSVD:
            #s = svd(Call, compute_uv=False, full_matrices=False)#, lapack_driver='gesvd')
            s = svdvals(Call)
    
            if verbose:
                exudyn.Print('singular values ODE2+AE='+str(s))
    
            sAE = svdvals(Cae)
            #sAE = svd(Cae, compute_uv=False, full_matrices=False)#, lapack_driver='gesvd')
    
            if verbose:
                exudyn.Print('singular values pure AE='+str(sAE))
            
            nRedundant = (abs(s) <= threshold).sum() #counts True=1, False=0
            #these are constraints on AE coordinates, which do not count as constraints!
            nPureAE = (abs(sAE) > threshold).sum() #counts True=1, False=0
        else:
            nRedundant = nAE - np.linalg.matrix_rank(Call)
            nPureAE = np.linalg.matrix_rank(Cae)

    dof = nODE2-(nAE-nPureAE)+nRedundant
    if verbose:
        exudyn.Print('ODE2 coordinates          = '+str(nODE2))
        exudyn.Print('total constraints         = '+str(nAE))
        exudyn.Print('redundant constraints     = '+str(nRedundant))
        exudyn.Print('pure algebraic constraints= '+str(nPureAE))
        exudyn.Print('degree of freedom         = '+str(dof))

    #return [dof, nRedundant, nODE2, nODE1, nAE, nPureAE] #old mode
    return {'degreeOfFreedom':dof, 
            'redundantConstraints':nRedundant, 
            'nODE2':nODE2, 'nODE1':nODE1, 
            'nAE':nAE, 'nPureAE':nPureAE}


    
def CheckSolverInfoStatistics(solverName, infoStat, numberOfEvaluations):
    """helper function for solvers to check e.g. if high number of memory allocations happened during simulation
    This can happen, if large amount of sensors are attached and output is written in every time step; nothing is
    checked if solverCheckMemoryAllocations is False

    Args:
        stat=exudyn.special.InfoStat() from previous step, numberOfEvaluations is a counter which is proportional to number of RHS evaluations in method
    """
    if not solverCheckMemoryAllocations:
        return
    stat = np.array(exudyn.special.InfoStat(False)) - np.array(infoStat)

    newCnt = max(stat[0],stat[2],stat[4]) #array, vector, matrix new counts

    if newCnt > solverCheckMemoryAllocationsThreshold and newCnt >= numberOfEvaluations:
        exudyn.diagnostics.Warn('solver.memoryAllocations', solverName+" detected large amount ("+str(newCnt)+") of memory allocations, which seem to occur in every time step; this may be due to user functions; solver may be slow; exudyn.solver.solverCheckMemoryAllocations = False switches this check off")


#%%+++++++++++++++++++
if __name__ == '__main__':
    import exudyn.demos as demos
    if True:
        [mbs, SC] = demos.Demo1(False)
        res = exudyn.ComputeSystemDegreeOfFreedom(mbs, verbose=True)
        exudyn.Print('Demo1 dof=',res['degreeOfFreedom'],'\n') #2 DOF (2D mass point freely moving)

    #takes some seconds to compute:
    if True:
        [mbs, SC] = demos.Demo2(False)
        res = exudyn.ComputeSystemDegreeOfFreedom(mbs)
        exudyn.Print('Demo2=',res,'\n') #12*3=36 (12 bodies with 12 spherical joints)
    
        res = exudyn.ComputeSystemDegreeOfFreedom(mbs, verbose=True, useSVD=True)
        exudyn.Print('Demo2 using SVD=',res) #12*3=36 (12 bodies with 12 spherical joints)


    #3D rigid-body with revolute joint and spring, same as in TestModels/ComputeODE2AEeigenvaluesTest.py
    #compared to analytical solution
    if True:
        from exudyn.utilities import ObjectGround, InertiaCuboid, MarkerBodyRigid,\
            CartesianSpringDamper, VObjectConnectorCartesianSpringDamper
            
        import exudyn.graphics as graphics 
        import numpy as np

        SC = exudyn.SystemContainer()
        mbs = SC.AddSystem()

        beamL=0.1 #in m
        beamW=0.01
        beamH=0.001
        rho=5000 #kg/m**3
        springL=0.02 #in m
        springK=1e1 #in N/m
    
        oGround = mbs.AddObject(ObjectGround())
    
        inertiaCuboid=InertiaCuboid(density=rho,
                                sideLengths=[beamL,beamH,beamW])
    
        bBeam = mbs.CreateRigidBody(inertia = inertiaCuboid,
                                referencePosition = [beamL*0.5,0,0],
                                gravity = [0,-9.81*0,0],
                                graphicsDataList = [exudyn.graphics.Brick(size=[beamL,beamH,beamW],
                                color=graphics.color.orange)])
        mBeamRight = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bBeam, localHT=exudyn.HT(translation=[beamL*0.5,0,0])))

        mbs.CreateGenericJoint(itemNumbers= [oGround,bBeam], position= [0.,0.,0.], 
                                      rotationMatrixAxes= np.eye(3), constrainedAxes= [1,1,1,1,1,0], 
                                      axesRadius=0.001, axesLength= 0.01, color= exudyn.graphics.color.default)
    
        markerToConnect = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exudyn.HT(translation=[beamL,-springL,0]))) 
    
        mbs.AddObject(CartesianSpringDamper(markerNumbers=[markerToConnect,mBeamRight],
                                            stiffness=[0,springK,0],
                                            damping=[0,0,0],
                                            offset=[0,springL,0],
                                            visualization=VObjectConnectorCartesianSpringDamper(show=True,drawSize=0.01)
                                            ))    
        mbs.Assemble()
        [ew, ev] = mbs.ComputeODE2Eigenvalues()

        evNumerical = np.sqrt(ew[0]) / (2*np.pi)
        
        thetaZZ=inertiaCuboid.Translated([-beamL/2,0,0]).Inertia()[2,2]
        evAnalytical = np.sqrt( springK*beamL**2/thetaZZ ) / (2*np.pi)

        exudyn.Print('numerical eigenvalues in Hz:',evNumerical)
        exudyn.Print('analytical eigenvalues in Hz:',evAnalytical)
        exudyn.Print('error eigenvalues:', (evAnalytical-evNumerical)/evAnalytical)

