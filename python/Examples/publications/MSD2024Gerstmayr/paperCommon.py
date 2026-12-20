#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  common helpers of the scripts that re-run the performance tests of the Exudyn paper (#3503):
#           command line, choice of the C++ module before 'import exudyn', no windows,
#           machine information, timed solve and the JSON results file
#
# Usage:    every paper*.py script calls, BEFORE importing exudyn:
#               args = paperCommon.ParseArguments(parser)
#           and then imports exudyn and uses Machine(), TimedSolve(), WriteResults()
#
# Study:    the performance section of
#           J. Gerstmayr, Exudyn - a C++-based Python package for flexible multibody systems, Multibody System
#           Dynamics 60, 533-561 (2024), https://doi.org/10.1007/s11044-023-09937-1
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys, os, time, json, platform, argparse, datetime

scriptDir = os.path.dirname(os.path.abspath(__file__))
baseDir = os.path.join(scriptDir, 'solution', 'paperPerformance') #results, run directories and FE data
resultsDir = os.path.join(baseDir, 'results')
runDir = os.path.join(baseDir, 'run')

def IntList(s):
    """'1,2,4' -> [1,2,4]"""
    return [int(x) for x in str(s).split(',') if x.strip() != '']

def StrList(s):
    return [x.strip() for x in str(s).split(',') if x.strip() != '']

def AddCommonArguments(parser):
    parser.add_argument('--threads', type=str, default='1',
                        help='comma separated list of numbers of threads, e.g. 1,2,4,8 (simulationSettings.parallel.numberOfThreads)')
    parser.add_argument('--repeat', type=int, default=1, help='repetitions of every (size, threads) run')
    parser.add_argument('--quick', action='store_true', help='smallest size, few steps: checks that the script runs')
    parser.add_argument('--fast', action='store_true',
                        help='load exudynCPPfast (no range checks, AVX2), as sys.exudynFast=True did in the paper; default: exudynCPP')
    parser.add_argument('--loadBalancing', type=int, default=1, help='simulationSettings.parallel.useLoadBalancing (1/0)')
    parser.add_argument('--out', type=str, default='', help='results JSON file; default: results/<script>_<label>.json')
    parser.add_argument('--label', type=str, default='', help='label added to the results file name')
    parser.add_argument('--verbose', type=int, default=0, help='timeIntegration.verboseMode')

def ParseArguments(parser, scriptName):
    """parse, then prepare the environment for exudyn: no window, output directory, module choice;
    MUST be called before 'import exudyn'"""
    AddCommonArguments(parser)
    args = parser.parse_args()
    args.threadsList = IntList(args.threads)
    args.scriptName = scriptName
    #no window opens; set before the import, which reads them
    os.environ.setdefault('EXUDYN_SUPPRESS_UI_WINDOW_OPEN', '1')
    os.environ.setdefault('EXUDYN_OUTPUTDIRECTORY', os.path.join(runDir, scriptName))
    os.makedirs(os.environ['EXUDYN_OUTPUTDIRECTORY'], exist_ok=True)
    if args.fast:
        sys.exudynFast = True #read by exudyn/__init__.py at the first import
    else:
        sys.exudynFast = False #an explicit False also overrides EXUDYN_MODULE=fast
    if args.out == '':
        label = ('_' + args.label) if args.label else ''
        if args.quick: label += '_quick'
        args.out = os.path.join(resultsDir, scriptName + label + '.json')
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    return args

def CPUName():
    """the processor's name on Windows, Linux (also WSL) and macOS; platform.processor() gives only 'x86_64' there"""
    try:
        if sys.platform == 'win32':
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r'HARDWARE\DESCRIPTION\System\CentralProcessor\0')
            return winreg.QueryValueEx(key, 'ProcessorNameString')[0].strip()
        if sys.platform == 'darwin':
            import subprocess
            return subprocess.check_output(['sysctl', '-n', 'machdep.cpu.brand_string'], text=True).strip()
        with open('/proc/cpuinfo') as f:
            for line in f:
                if line.startswith('model name'):
                    return line.split(':', 1)[1].strip()
    except Exception:
        pass
    return platform.processor()

def PhysicalCores():
    """the number of cores without psutil (Linux, macOS), or None"""
    try:
        if sys.platform == 'darwin':
            import subprocess
            return int(subprocess.check_output(['sysctl', '-n', 'hw.physicalcpu'], text=True))
        cores = set()
        physicalId = ''
        with open('/proc/cpuinfo') as f:
            for line in f:
                if line.startswith('physical id'):
                    physicalId = line.split(':', 1)[1].strip()
                elif line.startswith('core id'):
                    cores.add((physicalId, line.split(':', 1)[1].strip()))
        return len(cores) if cores else None
    except Exception:
        return None

def Machine(exu):
    info = {'date': datetime.datetime.now().isoformat(timespec='seconds'),
            'cpu': CPUName(),
            'logicalProcessors': os.cpu_count(),
            'platform': platform.platform(),
            'python': platform.python_version(),
            'command': ' '.join(sys.argv),
            }
    cores = PhysicalCores()
    if cores is not None:
        info['physicalCores'] = cores
    try:
        import psutil
        info['physicalCores'] = psutil.cpu_count(logical=False)
        info['memoryGB'] = round(psutil.virtual_memory().total/1e9, 1)
        info['cpuLoadPercentAtStart'] = psutil.cpu_percent(interval=0.5) #a busy machine falsifies timings
    except Exception:
        pass
    try:
        info['exudyn'] = exu.config.Version(True)
    except Exception:
        info['exudyn'] = exu.__version__
    info['exudynFastModule'] = bool(getattr(sys, 'exudynFast', False))
    try:
        info['pinThreadsToCores'] = exu.special.solver.multithreading.pinThreadsToCores
    except Exception:
        pass
    return info

timerNames = ['total', 'factorization', 'newtonIncrement', 'integrationFormula', 'ODE2RHS', 'ODE1RHS', 'AERHS',
              'totalJacobian', 'jacobianODE2', 'jacobianAE', 'massMatrix', 'reactionForces', 'postNewton',
              'python', 'writeSolution', 'overhead', 'visualization']

def SetThreads(simulationSettings, numberOfThreads, args):
    simulationSettings.parallel.numberOfThreads = numberOfThreads
    simulationSettings.parallel.useLoadBalancing = bool(args.loadBalancing)

def SetLowerLimits(simulationSettings):
    """the paper sets all lower limits to 1, "needed to activate multithreading for all sizes" """
    simulationSettings.parallel.multithreadedLowerLimitResiduals = 1
    simulationSettings.parallel.multithreadedLowerLimitMassMatrices = 1
    simulationSettings.parallel.multithreadedLowerLimitJacobians = 1
    simulationSettings.parallel.multithreadedLowerLimitLoads = 1

explicitSolvers = ['ExplicitEuler', 'ExplicitMidpoint', 'RK33', 'RK44', 'RK67', 'ODE23', 'DOPRI5']

def SolverName(simulationSettings, solverType=None, static=False):
    """a short name of the time integration and the linear solver, e.g. 'GeneralizedAlpha, EigenSparse'"""
    ti = simulationSettings.timeIntegration
    if static:
        name = 'static'
    elif solverType is not None:
        name = str(solverType).split('.')[-1]
    else:
        name = 'Newmark' if ti.generalizedAlpha.useNewmark else 'GeneralizedAlpha'
        if ti.generalizedAlpha.useIndex2Constraints:
            name += ' (index 2)'
    if name in explicitSolvers:
        return name
    if ti.newton.useModifiedNewton:
        name += ', modified Newton'
    return name + ', ' + str(simulationSettings.linearSolver.solverType).split('.')[-1]

def TimedSolve(mbs, simulationSettings, solverType=None, static=False):
    """solve and return a dict with wall clock time, the solver's own total timer (the number the paper reports),
    the timer breakdown (non-zero only with show.computationTime and the regular module), the iteration counts,
    the end time and the solver"""
    t0 = time.perf_counter()
    if static:
        ok = mbs.SolveStatic(simulationSettings)
    elif solverType is None:
        ok = mbs.SolveDynamic(simulationSettings)
    else:
        ok = mbs.SolveDynamic(simulationSettings, solverType=solverType)
    wall = time.perf_counter() - t0
    solver = mbs.sys['staticSolver' if static else 'dynamicSolver']
    res = {'success': bool(ok), 'wallTime': wall, 'timerTotal': solver.timer.total,
           'numberOfSteps': int(simulationSettings.timeIntegration.numberOfSteps),
           'tEnd': simulationSettings.timeIntegration.endTime, 'solver': SolverName(simulationSettings, solverType, static)}
    res['timers'] = {name: getattr(solver.timer, name) for name in timerNames if hasattr(solver.timer, name)}
    it = solver.it
    res['steps'] = int(it.currentStepIndex) if hasattr(it, 'currentStepIndex') else None
    res['newtonIterations'] = int(it.newtonStepsCount)
    res['newtonJacobians'] = int(it.newtonJacobiCount)
    res['discontinuousIterations'] = int(it.discontinuousIterationsCount)
    try:
        res['numberOfThreadsUsed'] = int(solver.output.numberOfThreadsUsed)
    except Exception:
        pass
    return res

#the object types that are bodies; a KinematicTree counts its links
bodyTypes = ['MassPoint', 'MassPoint2D', 'Mass1D', 'RigidBody', 'RigidBody2D', 'ANCFCable2D', 'ANCFCable',
             'ANCFBeam', 'BeamGeometricallyExact', 'BeamGeometricallyExact2D', 'FFRF', 'FFRFreducedOrder',
             'SolidFEM', 'GenericODE2']

def NumberOfBodies(mbs):
    n = 0
    for i in range(mbs.systemData.NumberOfObjects()):
        item = mbs.GetObject(i)
        if item['objectType'] == 'KinematicTree':
            n += len(item['jointTypes'])
        elif item['objectType'] in bodyTypes:
            n += 1
    return n

def SystemSize(mbs):
    sd = mbs.systemData
    return {'nODE2': sd.ODE2Size(), 'nODE1': sd.ODE1Size(), 'nAE': sd.AEsize(), 'nBodies': NumberOfBodies(mbs),
            'nObjects': sd.NumberOfObjects(), 'nNodes': sd.NumberOfNodes(), 'nMarkers': sd.NumberOfMarkers(),
            'nLoads': sd.NumberOfLoads()}

_machine = None #computed once per script call

def WriteResults(args, exu, experiment, runs, extra=None):
    """write all runs of this script call into one JSON file (written after every run, so that an
    interrupted series keeps what it has)"""
    global _machine
    if _machine is None:
        _machine = Machine(exu)
    data = {'experiment': experiment, 'script': args.scriptName, 'quick': args.quick,
            'machine': _machine,'arguments': {k: v for k, v in vars(args).items() if k != 'threadsList'},
            'runs': runs}
    if extra is not None:
        data.update(extra)
    with open(args.out, 'w') as f:
        json.dump(data, f, indent=1, default=str)
    return data

def PrintRun(r):
    print('  size={:>8} threads={:>3} rep={} timerTotal={:9.4f}s wall={:9.4f}s Newton={} Jac={}'.format(
        str(r.get('size')), r.get('threads'), r.get('repetition'), r['timerTotal'], r['wallTime'],
        r.get('newtonIterations'), r.get('newtonJacobians')), flush=True)
