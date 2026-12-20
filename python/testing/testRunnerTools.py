#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test infrastructure file
#
# Details:  Shared helpers for runTestSuite.py, runTestExamples.py and runPerformanceTests.py:
#           protecting committed log files from being overwritten, reporting the installed
#           package versions the results depend on, and formatting the per-test overview.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-10 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or
#           modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys
import platform
import time

#%%******************************************************************************************************
#The directories the runners work in. (#2513) the runners live in
#python/testing/ and the models they run live in sibling directories next to it. The models
#write their output relative to the working directory - 'solution/...' - so every runner CHANGES INTO the
#directory of the models it drives (WorkInModelsDirectory below); the test models are in subfolders of it (#4019)
#and find their data from their own file, os.path.dirname(os.path.abspath(__file__)).
#sys.path[0] is python/testing/ for a runner started here, which is what keeps the models'
#'import testRunnerTools' and 'from modelUnitTests import ...' working unchanged.
testingDir = os.path.dirname(os.path.abspath(__file__))
pythonDir = os.path.dirname(testingDir)
testModelsDir = os.path.join(pythonDir, 'TestModels')
performanceModelsDir = os.path.join(pythonDir, 'PerformanceModels')
miniExamplesDir = os.path.join(pythonDir, 'MiniExamples')
examplesDir = os.path.join(pythonDir, 'Examples')


def WorkInModelsDirectory(directory):
    """
    Change into the models directory and make python/ importable, so that relative paths inside
    the models resolve as they always did and 'from MiniExamples.miniExamplesFileList import ...'
    finds the generated list one level up. Call this once, before anything reads or writes a
    relative path. Returns the absolute directory (#2513).
    """
    if pythonDir not in sys.path:
        sys.path.append(pythonDir)          #append: must not shadow the runners' own modules
    if testingDir not in sys.path:
        sys.path.insert(0, testingDir)      #a runner started from elsewhere still finds them
    os.chdir(directory)
    return directory


#shared temporary log directory for all runners; a single directory is easy to delete.
#relative to the runner's working directory, which is the models directory
tmpLogDir = '../logs/tmp/'

#packages whose version can change test results; taken from what the TestModels and Examples
#import, plus the optional extras documented in docs/howTo/condaEnvironments.md
relevantPackages = ['numpy', 'scipy', 'matplotlib', 'ngsolve', 'h5py',
                    'numpy-stl', 'numba', 'torch', 'stable-baselines3', 'mpi4py',
                    'pybind11', 'setuptools']


#%%******************************************************************************************************
def ModuleUsesAVX2():
    """
    True if the loaded C++ module carries the AVX2 (or AVX-512) vector extensions, which move
    results in the last digits and therefore need their own reference values
    (AVX2ReferenceSolutionUpdate()). Since #2466 only
    exudynCPPfast is built with them, but ASK THE MODULE rather than its name: a build with
    --no-avx2 has a fast module without them, and one with --avx512 reports AVX512.

    Returns:
        bool: the module was compiled with vector extensions
    """
    import exudyn as exu
    try:
        platformText = exu.config.Version(True) #e.g. '1.11.106.dev1; Python3.13.15; Windows AVX2 FLOAT64[FAST]'
    except Exception:
        return False
    return ('AVX2' in platformText) or ('AVX512' in platformText)


#%%******************************************************************************************************
def LoadedCppModule():
    """
    The C++ module that exudyn actually imported, as (name, module).

    Do NOT import exudyn.exudynCPP to find this out: __init__.py may have selected exudynCPPfast,
    and naming the default module would load a SECOND C++ binary into the process and then report
    the wrong one as the module under test. Two candidates (#2466).

    Returns:
        tuple: (name, module), e.g. ('exudynCPPfast', <module>); ('', None) if neither is loaded,
        which happens when exudyn was imported from a Visual Studio build directory
    """
    for moduleName in ['exudynCPP', 'exudynCPPfast', 'exudynCPPfastmath']:
        module = sys.modules.get('exudyn.' + moduleName, None)
        if module is not None:
            return (moduleName, module)
    return ('', None)


#%%******************************************************************************************************
def RequireFastModule(optionName='--fast-module'):
    """
    Stop the run if the fast module was asked for but is not what got loaded.

    Asking is not getting: __init__.py declines a fast request when the CPU reports no AVX2 or the
    import fails, and then prints a line and carries on with the regular module. For a release run
    that is the worst outcome - the log looks like a fast-module log and is not - so the runners
    check what they really have.

    The question here is "is this the fast module", answered by ModuleIsRegular(), NOT "does it
    have AVX2". The two are not the same: setup.py compiles exudynCPPfast with
    __FAST_EXUDYN_LINALG always, but adds the vector extensions only when useAVX2 is set AND the
    platform is not macOS - so a perfectly good fast module reports no AVX2 on macOS and in any
    --no-avx2 build (#2496). ModuleUsesAVX2() answers a different question, which reference values
    to use, and the drift it is about comes from the vector extensions, not from the range checks.

    Args:
        optionName (str): the option the user passed, for the message
    """
    if not ModuleIsRegular(): #'[FAST]' is in the version string of exudynCPPfast, always
        return

    (moduleName, _) = LoadedCppModule()
    raise SystemExit(optionName + ' was requested, but the loaded module is "'
                     + (moduleName if moduleName != '' else 'unknown')
                     + '", which has range checks and is therefore not the fast module.\n'
                     '  EXUDYN_MODULE=fast is declined when the CPU reports no AVX2 or when\n'
                     '  exudynCPPfast is not in the installed package - see the message printed\n'
                     '  by the exudyn import above. Nothing was run: a log that claims to be a\n'
                     '  fast-module log but is not would be worse than no log.')


#%%******************************************************************************************************
def ModuleIsRegular():
    """
    True for the regular module exudynCPP, False for exudynCPPfast, which reports '[FAST]' in its
    version string. A few models can only be judged by the regular module - see
    NotJudgedOutsideRegularModule() - either because their result counts rejected inputs, or
    because they load pickled data carrying the C++ types of one specific module.

    Returns:
        bool: the loaded module is the regular one
    """
    import exudyn as exu
    try:
        return '[FAST]' not in exu.config.Version(True)
    except Exception:
        return True


#%%******************************************************************************************************
def BaseTolerance(otherCompiler=False):
    """
    The tolerance a test result is compared against, before the per-test factor of
    TestExamplesToleranceFactors(). It depends on the platform, because the reference values were
    computed on 64 bit Windows, with the compiler of the maintainer's machine.

    Args:
        otherCompiler: True if the module was built by another compiler than the reference values,
            e.g. the wheels of GitHub CI (runTestSuite.py --other-compiler): Windows then gets the
            tolerance of a different compilation, as Linux and macOS (#3495)

    Returns:
        float: the base tolerance for this platform
    """
    isWindows = (sys.platform == 'win32')
    isMacOS = (sys.platform == 'darwin')
    if platform.architecture()[0] == '32bit' and isWindows:
        #2022-03-17: 2e-12 instead of 2e-13 to complete all tests; the reference values come from
        #the 64 bit version
        return 2e-12
    if isMacOS or not isWindows or otherCompiler:
        #different compilation: heavy top gives an error > 2.2e-11, on linux > 2.5e-11; on GitHub's
        #windows-2025 with MSVC 14.51, modelLibraryTest 3.6e-13 and userTetrahedronTest 1 ulp (#3495)
        return 3e-11
    return 5e-14 #windows 64 bit


#%%******************************************************************************************************
def ResolveLogFile(logFileName, allowOverwrite=False, overwriteFlagName='--overwrite-log'):
    """
    Decide where a runner should write its log, and never destroy an existing one by accident.

    The runners truncate their log at startup, before any test runs, so an interrupted run
    would leave a committed release log half-written. Existence - not git tracking - is the
    test: it needs no git and it also covers the case of another machine having produced the
    committed log for the same platform and Python version.

    Returns the file name to write to. If the target exists and allowOverwrite is False, the
    log is diverted into tmpLogDir and a message naming overwriteFlagName is printed.
    """
    if allowOverwrite or not os.path.isfile(logFileName):
        return logFileName

    if not os.path.exists(tmpLogDir):
        os.makedirs(tmpLogDir, exist_ok=True)

    divertedName = tmpLogDir + os.path.basename(logFileName)

    print('', flush=True)
    print('*** LOG NOT OVERWRITTEN ***', flush=True)
    print('  existing:   ' + logFileName, flush=True)
    print('  writing to: ' + divertedName, flush=True)
    print('  This log already exists - from a release run, or from another machine with the', flush=True)
    print('  same platform and Python version. To replace it deliberately, re-run with', flush=True)
    print('  ' + overwriteFlagName, flush=True)
    print('', flush=True)

    return divertedName


#%%******************************************************************************************************
def WithoutHomeDirectory(text):
    """
    The text with the home directory of this account written as %USERPROFILE% (Windows) or ~ (#2923).

    The logs are committed, and a path under the home directory - the first module location, a
    traceback - carries the account name, which the pre-commit hook refuses. The same rule as
    'python -m exudyn info' (#2695); on Windows also with forward slashes and in any case.
    """
    import re
    home = os.path.expanduser('~')
    if home in ('', os.sep, '~'):
        return text
    if sys.platform == 'win32':
        pattern = re.escape(home.replace('\\', '/')).replace('/', r'[\\/]')
        return re.sub(pattern + r'(?![A-Za-z0-9_.-])', '%USERPROFILE%', text, flags=re.IGNORECASE)
    return re.sub(re.escape(home.rstrip('/')) + r'(?![A-Za-z0-9_.-])', '~', text)


def HideHomeDirectoryInLog(logFileName):
    """write the home directory in the closed log file as %USERPROFILE% or ~ (WithoutHomeDirectory, #2923)"""
    if not os.path.isfile(logFileName):
        return
    with open(logFileName, encoding='utf-8', errors='surrogateescape', newline='') as f:
        text = f.read()
    hidden = WithoutHomeDirectory(text)
    if hidden != text:
        with open(logFileName, 'w', encoding='utf-8', errors='surrogateescape', newline='') as f:
            f.write(hidden)


#%%******************************************************************************************************
def PackageVersionReport(packages=None):
    """
    Multi-line report of the installed versions of the packages the tests depend on.

    Uses importlib.metadata so that nothing is imported - asking torch for its version must
    not pull torch into the test process. Packages which are absent are listed as
    'not installed', which is itself information when comparing runs across machines.
    """
    if packages is None:
        packages = relevantPackages

    try:
        from importlib.metadata import version as PackageVersion, PackageNotFoundError
    except ImportError: #python < 3.8
        return 'installed packages  = (importlib.metadata not available)'

    lines = []
    for name in packages:
        try:
            lines += [name + ' ' + PackageVersion(name)]
        except PackageNotFoundError:
            lines += [name + ' (not installed)']
        except Exception as e: #a broken distribution should not stop the test suite
            lines += [name + ' (version unavailable: ' + str(e) + ')']

    #wrap into lines of reasonable length rather than one per package, to keep the header short
    report = ''
    currentLine = ''
    for entry in lines:
        if currentLine != '' and len(currentLine) + len(entry) + 2 > 88:
            report += 'packages            = ' + currentLine + '\n'
            currentLine = ''
        currentLine += ('' if currentLine == '' else ', ') + entry
    if currentLine != '':
        report += 'packages            = ' + currentLine

    return report


#%%******************************************************************************************************
def CpuInfoString():
    """Best-effort CPU description; platform.processor() is empty on some Linux distributions."""
    cpuName = platform.processor()
    if cpuName is None or cpuName.strip() == '':
        cpuName = platform.machine() #at least the architecture

    #NOTE: cpu_count() reports LOGICAL processors (threads), not physical cores - a 16-core
    #machine with SMT reports 32. Label it as threads, so a log is not misread as a core count
    #when build times from different machines are compared.
    try:
        import multiprocessing
        threads = str(multiprocessing.cpu_count())
    except Exception:
        threads = '?'

    return cpuName.strip() + ' (' + threads + ' threads)'


#%%******************************************************************************************************


#%%******************************************************************************************************
def AddTiming(name, mbs, result, solverName='dynamicSolver'):
    """
    Record one simulation run of a performance model (issue #2460).

    A performance model may solve the same system at several sizes or with several thread counts,
    and every one of those runs is a measurement in its own right. The model calls this after each
    mbs.SolveDynamic/SolveStatic; runPerformanceTests.py prints the collected runs as a table and
    judges each result against its own reference value.

    The time reported is the SOLVER time (solver.timer.total), not the wall-clock time of the file:
    it excludes building the model, assembling and the Python overhead around it. timer.total is
    filled unconditionally in the solver, so the value is also valid in the exudynFast build, where
    the sub-timers are compiled away. With simulationSettings.show.computationTime = True, which the
    performance models set, the regular module also fills the sub-timers - ODE2RHS, massMatrix,
    jacobianODE2, factorization, ... -, and the run records those that are not zero (#3078).

    Args:
        name (str): what distinguishes this run, e.g. 'perfLargeMassSpringChain:rigid-n5000-implicit'
        mbs: the MainSystem that was solved; the solver is taken from mbs.sys[solverName]
        result (float): the test result of this run, compared against its reference value
        solverName (str): the key in mbs.sys, 'dynamicSolver' or 'staticSolver'
    """
    #exu.sys['testTimings'] is the list the runner puts there; a model started on its own has
    #none, and then nothing is recorded. exudyn is imported here
    #rather than at module scope, as everything else in this file does it: importing it costs a
    #second and the module is also used by tools that never touch exudyn
    import exudyn as exu

    timings = exu.sys.get('testTimings', None)
    if timings is None:
        return

    solverTime = -1.0       #says 'not measured', never silently a wrong time
    timers = {}
    try:
        timer = mbs.sys[solverName].timer
        solverTime = timer.total
        if timer.useTimer:
            for timerName in solverSubTimerNames:
                value = getattr(timer, timerName, 0.)   #an older version may lack one
                if value > 0.:
                    timers[timerName] = value
    except Exception:
        pass

    timings.append({'name': name, 'time': solverTime, 'result': float(result), 'timers': timers})

#the sub-timers of the solver (CSolverTimer), in the order the solver prints them; total, the idle time of
#the realtime mode and the flag useTimer are not among them (#3078)
solverSubTimerNames = ['factorization', 'newtonIncrement', 'integrationFormula', 'ODE2RHS', 'ODE1RHS', 'AERHS',
                       'totalJacobian', 'jacobianODE2', 'jacobianODE2_t', 'jacobianODE1', 'jacobianAE',
                       'massMatrix', 'reactionForces', 'postNewton', 'errorEstimator', 'writeSolution',
                       'overhead', 'python', 'userFunctions', 'visualization']


#%%******************************************************************************************************
#the folders below a models directory that hold no models
foldersWithoutModels = {'testData', 'solution', 'tmp', '__pycache__'}


def ModelPaths(modelsDir):
    """
    The models of modelsDir and of its subfolders: the bare file name -> the path relative to modelsDir, with '/'.

    The test models are sorted into subfolders by the feature they test (#4019); the reference lists, the logs and
    the markers address a model by its bare file name, so a name must be unique over all folders - a second file of
    the same name raises.
    """
    paths = {}
    for (current, subDirectories, fileNames) in os.walk(modelsDir):
        subDirectories[:] = sorted(d for d in subDirectories if d not in foldersWithoutModels)
        for fileName in sorted(fileNames):
            if not fileName.endswith('.py'):
                continue
            path = os.path.relpath(os.path.join(current, fileName), modelsDir).replace(chr(92), '/')
            if fileName in paths:
                raise ValueError('ModelPaths: ' + fileName + ' is in ' + paths[fileName] + ' and in ' + path
                                 + '; the runners address a model by its file name, which must be unique')
            paths[fileName] = path
    return paths


def CheckTestCoverage(modelsDir, refSolNames, deliberatelyNotRun):
    """
    Verify that the reference lists and the files on disk still describe the same set of tests.

    runTestSuite.py builds its run list purely from the keys of TestExamplesReferenceSolution():
    there is no listdir anywhere in the suite. A model which exists but is in no list is
    therefore never executed, and is indistinguishable from a file which does not exist. That
    is how models can be silently unrun, and why this check exists.

    modelsDir and its subfolders hold MODELS ONLY (#2513), so every .py in them is a
    test; modelsDir/testData and the output folders are not searched (ModelPaths). The list of files which are not tests - needed while the runners and the performance
    models lived in the same directory as the test models - is gone with them.

    Four checks, covering every direction in which the two can drift apart:

      1. UNCOVERED   - a .py in the folder which is in no reference list and on no exclusion
                       list. Fails: this is the rot the check exists to stop.
      2. STALE KEY   - a name in a reference list with no file on disk. Fails. The suite would
                       catch this too, but only as a confusing 'raised exception' mid-run.
      3. DEAD EXCLUSION - a name in deliberatelyNotRun with no file on disk. Reported only:
                       deleting a test must not break the suite for whoever deleted it.
      4. BOTH        - a name which is in a reference list AND on an exclusion list. Reported:
                       it runs, so nothing breaks, but the exclusion and its reason are stale
                       and the next reader is told two contradictory things.

    Returns (message, isFailure). The message is always printed; isFailure is what a caller
    with --exit-code folds into the process exit code - report prominently, fail selectively,
    as with SensitiveTests().
    """
    onDisk = set(ModelPaths(modelsDir).keys())

    covered = set(refSolNames)
    excluded = set(deliberatelyNotRun)

    uncovered = sorted(onDisk - covered - excluded)
    staleKeys = sorted(covered - onDisk)
    deadExclusions = sorted(set(deliberatelyNotRun) - onDisk)
    listedTwice = sorted(covered & excluded)

    isFailure = (len(uncovered) != 0) or (len(staleKeys) != 0)

    s = '\n+++++ TEST COVERAGE +++++\n'
    s += ('{:d} .py files in {:s}: {:d} referenced, {:d} deliberately not run\n').format(
          len(onDisk), modelsDir, len(covered & onDisk),
          len(set(deliberatelyNotRun) & onDisk))

    if len(uncovered) != 0:
        s += '\nUNCOVERED - in no reference list and on no exclusion list:\n'
        for name in uncovered:
            s += '    ' + name + '\n'
        s += ('  These are never executed. Add each to a reference list with a reference value,\n'
              '  or to DeliberatelyNotRun() in runTestSuiteRefSol.py with a reason.\n')

    if len(staleKeys) != 0:
        s += '\nSTALE KEY - named in a reference list, but no such file:\n'
        for name in staleKeys:
            s += '    ' + name + '\n'
        s += '  Remove the entry, or restore the file.\n'

    if len(deadExclusions) != 0:
        s += '\nnote: dead exclusion(s) - listed in DeliberatelyNotRun() but no such file:\n'
        for name in deadExclusions:
            s += '    ' + name + '\n'

    if len(listedTwice) != 0:
        s += '\nnote: listed twice - referenced AND excluded; the exclusion is stale:\n'
        for name in listedTwice:
            s += '    ' + name + '\n'

    if not isFailure and len(deadExclusions) == 0 and len(listedTwice) == 0:
        s += 'OK: every .py in the folder is either referenced or explicitly excluded\n'

    return s, isFailure


#%%******************************************************************************************************
def FormatTestOverview(title, names, results, errors, tolerances=None, times=None,
                       failedNames=None, sensitiveNames=None, unresolvedNames=None,
                       statistics=None, referenceStatistics=None):
    """
    One fixed-width line per test: value, error, effective tolerance and runtime; with statistics also the Newton
    iterations / Jacobians of the model and of its reference (StatisticsText, #4306).

    Fixed width so that the table greps and diffs cleanly across machines - comparing per-test
    errors between platforms is how the sensitive-test list in runTestSuiteRefSol.py has to be
    populated, and that is impractical while the numbers are only
    embedded in prose.
    """
    failedNames = failedNames if failedNames is not None else set()
    sensitiveNames = sensitiveNames if sensitiveNames is not None else set()
    unresolvedNames = unresolvedNames if unresolvedNames is not None else set()

    withStatistics = statistics is not None
    referenceStatistics = referenceStatistics if referenceStatistics is not None else {}
    s = '\n+++++ ' + title + ' +++++\n'
    s += '{:<44s}{:<9s}{:<28s}{:<13s}{:<13s}{:>9s}'.format(
         'name', 'status', 'result', 'error', 'tol', 'time[s]')
    s += '{:>17s}{:>17s}\n'.format('it / jac', 'reference') if withStatistics else '\n'

    for name in names:
        status = 'FAILED' if name in failedNames else 'ok'
        if name in sensitiveNames:
            status += '*'   #sensitive: reported, but excluded from the exit code
        elif name in unresolvedNames:
            status += 'L'   #known Windows/Linux difference, excluded on Linux only

        result = results.get(name, None)
        error = errors.get(name, None)
        tol = tolerances.get(name, None) if tolerances is not None else None
        t = times.get(name, None) if times is not None else None

        s += '{:<44s}{:<9s}{:<28s}{:<13s}{:<13s}{:>9s}\n'.format(
             name[:43],
             status,
             ('' if result is None else '{:.16g}'.format(result))[:27],
             ('' if error is None else '{:.3e}'.format(error)),
             ('' if tol is None else '{:.1e}'.format(tol)),
             ('' if t is None else '{:.2f}'.format(t)))
        if withStatistics:
            s = s[:-1] + '{:>17s}{:>17s}\n'.format(StatisticsText(statistics.get(name)),
                                                  StatisticsText(referenceStatistics.get(name)))

    if withStatistics:
        total = [sum(c.get(k, 0) for c in statistics.values()) for k in ('newtonIterations', 'jacobians')]
        reference = [sum(r[k] for (name, r) in referenceStatistics.items() if name in names) for k in (0, 1)]
        s += 'it / jac: the Newton iterations / Jacobians of exudyn.diagnostics.solverStatistics; total %d / %d, reference %d / %d\n' % (
            total[0], total[1], reference[0], reference[1])
    if len(sensitiveNames) != 0:
        s += '* marked SENSITIVE in runTestSuiteRefSol.py: chaotic or unseeded, so a failure is\n'
        s += '  reported but does not set the exit code\n'
    if len(unresolvedNames) != 0:
        s += 'L marked UnresolvedOnLinux in runTestSuiteRefSol.py: a known, reproducible\n'
        s += '  Windows/Linux difference awaiting investigation (revision plan phase R10).\n'
        s += '  Excluded from the exit code on Linux only - on Windows these must pass.\n'

    return s


#%%******************************************************************************************************
#examples that cannot be tested at all, with the reason. An example is a script written for a human,
#not a test, so some of them can only fail here: they wait for input, need a service (ROS, MATLAB)
#or a package that is not part of the test environment, or are incompatible with being exec'd.
#Moved here from runTestExamples.py, so that the runner and the worker
#process apply exactly the same rules.
#the optional packages an Example may import, as import name -> distribution name. The examples run
#in whatever environment the maintainer has, and that environment legitimately differs from the next
#one: venvP312 has numpy-stl and pymeshlab, venvExuP313 has neither. An example that needs one of
#them must therefore be SKIPPED where it is absent and RUN where it is present - deciding by file
#name instead would either hide a real failure or invent one (#2507).
#
#Only OPTIONAL packages belong here. numpy is mandatory, and a missing scipy or matplotlib is a
#broken environment rather than a skip reason - those are in the [tests] extra of pyproject.toml.
optionalPackageDistributions = {
    'stl':               'numpy-stl',
    'pymeshlab':         'pymeshlab',
    'ngsolve':           'ngsolve',
    'netgen':            'ngsolve',
    'roboticstoolbox':   'roboticstoolbox-python',
    'spatialmath':       'spatialmath-python',
    'numba':             'numba',
    'dispy':             'dispy',
    'mpi4py':            'mpi4py',
    'tqdm':              'tqdm',
    'ffmpeg':            'ffmpeg-python',
    'networkx':          'networkx',
    'open3d':            'open3d',
    'pyansys':           'ansys-mapdl-reader',
    'torch':             'torch',
    'gymnasium':         'gymnasium',
    'gym':               'gym',
    'tensorboard':       'tensorboard',
    'rclpy':             'ROS 2 (rclpy, by a ROS 2 installation or RoboStack)',
    }

availablePackages = None            #filled once by AvailablePackages()


#%%******************************************************************************************************
def AvailablePackages():
    """
    Which of the optional packages this environment has, as {import name: True/False}.

    Probed ONCE with importlib.util.find_spec, which does not execute the package: importing torch
    or ngsolve to find out whether they exist would cost seconds and could have side effects.

    Returns:
        dict: import name -> availability
    """
    global availablePackages
    if availablePackages is not None:
        return availablePackages

    import importlib.util
    availablePackages = {}
    for importName in optionalPackageDistributions:
        try:
            availablePackages[importName] = (importlib.util.find_spec(importName) is not None)
        except Exception:
            #a broken installation can make find_spec itself raise; that is "not available" from
            #the point of view of an example that wants to import it
            availablePackages[importName] = False

    return availablePackages


#%%******************************************************************************************************
def ImportedTopLevelNames(fileString):
    """
    The top-level module names a source imports, from its syntax tree: 'import a.b' and
    'from a import c' both give 'a'; relative imports are skipped.

    Args:
        fileString (str): the source

    Returns:
        set: the top-level names
    """
    import ast
    names = set()
    try:
        tree = ast.parse(fileString)
    except SyntaxError:
        return names

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                names.add(alias.name.split('.')[0])
        elif isinstance(node, ast.ImportFrom):
            if node.level == 0 and node.module:
                names.add(node.module.split('.')[0])

    return names


#%%******************************************************************************************************
def MissingPackagesOfSource(fileString):
    """
    The optional packages a source imports and this environment does not have.

    Args:
        fileString (str): the source of the example

    Returns:
        list: distribution names, sorted
    """
    available = AvailablePackages()
    missing = set()
    for importName in ImportedTopLevelNames(fileString):
        if importName in optionalPackageDistributions and not available[importName]:
            missing.add(optionalPackageDistributions[importName])

    return sorted(missing)


#an example can need a package WITHOUT importing it: exudyn imports it lazily inside the function
#the example calls, so the syntax tree of the example shows nothing. graphics.FromPyMeshlabFile()
#does 'import pymeshlab' at graphics.py:2703, which is why pymeshlabFileImport.py never names the
#package outside a comment. Such a need cannot be inferred and is listed here - but it is still
#decided by AVAILABILITY, so the example runs where the package is installed (#2507).
#Measured 2026-09-18: it runs and passes in venvP312, which has pymeshlab, and raises ImportError
#in venvExuP313, which does not.
indirectPackageNeeds = {
    'pymeshlabFileImport': 'pymeshlab',     #graphics.FromPyMeshlabFile()
    'robotics/ROS2':       'rclpy',         #robotics.rosInterface
    }


#the packages of the [tests] extra of pyproject.toml, as import name -> distribution name: the test
#models are written for an environment that has them. A test model that needs one which is missing
#is skipped and listed, with the hint to install the extra, instead of failing with an ImportError -
#a user checking a fresh installation should learn what to install, not read a traceback (#2832)
testsExtraPackages = {
    'matplotlib': 'matplotlib',
    'scipy':      'scipy',
    'h5py':       'h5py',
    'networkx':   'networkx',
    'psutil':     'psutil',
    'ngsolve':    'ngsolve',
    'netgen':     'ngsolve',
    }

#%%******************************************************************************************************
def MissingTestsExtraPackage(errorText):
    """
    The package of the [tests] extra whose absence made a test model fail, read from its error: an
    ImportError of the package itself, or the message of an exudyn function that needs it (PlotSensor,
    the results monitor). Deciding by the error, not by the source, keeps a model that imports a package
    only in a branch it does not run (an 'if useGraphics:' block) from being skipped (#2832).

    Args:
        errorText (str): the exception text or the output of the model

    Returns:
        str: the distribution name, or '' if the error is something else
    """
    import re
    for match in re.finditer(r"No module named '([\w.]+)'", errorText):
        name = match.group(1).split('.')[0]
        if name in testsExtraPackages:
            return testsExtraPackages[name]
    for name in testsExtraPackages:
        if (name + ' is not installed') in errorText or ('needs ' + name + ', which is not installed') in errorText:
            return testsExtraPackages[name]
    return ''


#%%******************************************************************************************************
def ExampleSkipReason(exampleFileName, fileString):
    """
    Decide whether an example can be run at all.

    Args:
        exampleFileName (str): the plain file name, e.g. 'fourBarMechanism.py'
        fileString (str): the source of the example

    Returns:
        str: the reason to skip it, or '' if it can run
    """
    byName = {
        'nMassOscillatorEigenmodes': 'interactive',
        'testData/ROS2/': 'a ROS 2 node, which runs until it is stopped',
        'multiprocessingTest': 'uses multiprocessing directly, incompatible with exec(...)',
        'netgenSTLtest': 'netgen specific error under exec(...), not when run directly',
        'massSpringFrictionInteractive': 'interactive dialog',
        'nMassOscillatorInteractive': 'interactive dialog',
        'performanceMultiThreadingNG': 'needs NGsolve and a long run to say anything',
        'URDF': 'needs URDF model files that are not in the repository',
        #these two read solution/paramVarDisplacementRef.txt, which parameterVariationExample.py
        #writes: they only ever worked because that file was left over in the shared solution
        #directory from an earlier run (found)
        'minimizeExample': 'needs the output of parameterVariationExample.py',
        'dispyParameterVariationExample': 'needs the output of parameterVariationExample.py',
        #the same class - a file that is not in the repository and that no run produces
        #(maintainer, 2026-09-18; #2507)
        'stlFileImport': 'reads solution/stlImport.stl, which it only WRITES when its '
                         'if-False branch is switched on by hand',
        'fixedFixedANCFALEdiscreteMassesPostprocessing': 'reads the results of the parameter variations '
                                                         'of allTests*.py, which run for hours (#2757)',
        'MSD2024Gerstmayr/': 'the performance tests of the Exudyn paper: command line scripts, an hour in all (#3505)',
        }
    for key, reason in byName.items():
        if key in exampleFileName:
            return reason
    if 'humanRobotInteraction' in exampleFileName: #its robot is in the repository beside this one (#3353)
        dummy = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'robotics', 'RobotHDF5', 'articulatedDummy.h5')
        if not os.path.isfile(dummy):
            return 'needs articulatedDummy.h5 of the repository CommonData_git'

    #NOT availability questions, so these stay unconditional: the first would start a training run
    #even where stable-baselines3 is installed, and the other needs something no package provides
    byContent = {
        'stable_baselines3': 'needs stable-baselines3 and a training run',
        'TCPIP': 'needs a MATLAB client on the other end',
        }
    for key, reason in byContent.items():
        if key in fileString:
            return reason

    #everything else is decided by what this environment HAS rather than by a list of file names:
    #the same example is skipped where the package is missing and runs where it is installed (#2507)
    available = AvailablePackages()
    for key, importName in indirectPackageNeeds.items():
        if key in exampleFileName and not available.get(importName, False):
            return ('needs ' + optionalPackageDistributions.get(importName, importName)
                    + ', not installed here (used indirectly, through exudyn)')

    missing = MissingPackagesOfSource(fileString)
    if missing:
        return 'needs ' + ', '.join(missing) + ', not installed here'

    return ''


#%%******************************************************************************************************
def KnownExampleFailures():
    """
    Examples that fail today for a known reason, excluded from the exit code of runTestExamples.py.

    This is to the example runner what UnresolvedOnLinux() is to the test suite: without it
    '--exit-code' would be red on every run and would say nothing. The list must SHRINK; an entry
    that starts passing is reported as a dead exclusion, exactly as the suite reports one.

    Measured 2026-09-18 on Windows, Python 3.13 (log of 1.11.119.dev1, 5 of 171):

    Returns:
        dict: file name -> the measured reason
    """
    return {
        #the three package/file cases that used to sit here are gone: ExampleSkipReason() now
        #decides them by what the environment HAS (#2507), so pymeshlabFileImport.py
        #is skipped where pymeshlab is missing and RUNS where it is installed, and the two that
        #need files nothing produces are permanent skips by name.
        #NGsolveGeometry.py, listed here as failing inside NGsolve, called AddEdgesAndSmoothenNormals
        #without graphics (#2714); rendererNOGLFWexample.py wrote its image into a directory 'images' that
        #did not exist, and writes it into the output directory now (#3009)
        }


#%%******************************************************************************************************
def PrepareExampleSource(fileString, quietMode=True):
    """
    Turn an example into something that can run unattended.

    The examples are written to be looked at: they open the renderer, show plots, wait in dialogs
    and print progress. This removes exactly that, and nothing else - what is left is the model and
    the solver call, which is what the run checks.

    Moved out of runTestExamples.py unchanged, so that the worker process transforms the source the
    same way the old in-process runner did.

    Args:
        fileString (str): the source of the example
        quietMode (bool): also switch off the verbose output of the example itself

    Returns:
        str: the source to execute
    """
    #everything after the first PlotSensor is presentation, not model
    fPlot = fileString.find('mbs.PlotSensor(')
    if fPlot != -1:
        fileString = fileString[:fPlot]+'pass\n'

    #NOTE: the six substitutions that used to neutralise the renderer, the solution viewer, the
    #dialogs and plt.show() are gone: exudyn.special.userInterface, set once in the bootstrap, does
    #that from inside Exudyn now (#2477). What is left here cuts WORK or
    #output, which no flag can do.
    for old, new in [
        ('useRenderer=True', 'useRenderer=False'),
        ('useGraphics = True', 'useGraphics = False'),
        ('netgen.Redraw()', ''),
        ('import netgen.gui ', 'pass #'),
        ('plt.tight_layout()', ''),
        ('ClearWorkspace()', ''),
        ('(verbose=True)', '(verbose=False)'),     #ComputeSystemDegreeOfFreedom
        ('sys.exit()', 'pass'),
        ('AnimateModes(', 'import sys;sys.exit();AnimateModes('), #builds the modes before the dialog
        ('print(', 'exu.Print('),                  #may fail ...
        ]:
        fileString = fileString.replace(old, new)

    if quietMode:
        fileString = fileString.replace('verbose = True', 'verbose = False')
        fileString = fileString.replace('showProgress = True', 'showProgress = False')

    #multiprocessing inside an exec'd script does not work on Windows
    if 'exudyn.processing' in fileString and ('useMultiProcessing = True' in fileString or
                                              'useMultiProcessing=True' in fileString):
        fileString = fileString.replace('useMultiProcessing=True', 'useMultiProcessing=False')
        fileString = fileString.replace('useMultiProcessing = True', 'useMultiProcessing=False')

    #an optimisation run would take minutes and says nothing about the API
    if 'GeneticOptimization' in fileString:
        fileString = fileString.replace('numberOfGenerations', 'numberOfGenerations=1,#')
        fileString = fileString.replace('populationSize ', 'populationSize = 10,#')

    return fileString


#%%******************************************************************************************************
#the marker the example bootstrap prints as soon as a solver is entered. From that moment on, the
#example has built its model, assembled it and reached the solver, which is what the examples run
#checks; a timeout after it therefore counts as a PASS.
exampleSolvingMarker = '#__EXUDYN_EXAMPLE_SOLVING__'

runExampleBootstrap = """
import sys, time
sys.argv = [{exampleFileName!r}]
#the runners and modelUnitTests live in python/testing/, while the
#worker runs with the models directory as its working directory (#2513)
sys.path.insert(0, {testingDirectory!r})
import matplotlib
matplotlib.use('Agg')  #a worker must never open a window
import exudyn as exu
#no renderer, no solution viewer, no dialog: a window that waits for a human would hang the worker
#. This replaces six source substitutions that did the same by rewriting.
exu.special.userInterface.SuppressAll(True)
#the serial runner exec'd all examples into ONE namespace, so an example could use a name that an
#earlier one had star-imported; several do. The worker provides the same namespace explicitly,
#so that this rework does not turn those into failures - it is the API check that matters here.
from exudyn.utilities import *
import exudyn.graphics as graphics
#every example writes into its OWN directory, so that the 13 examples writing
#'solution/coordinatesSolution.txt' cannot overwrite each other while running in parallel. An
#example that reads its own output back says so with OutputFilePath(...), which follows the same
#setting - by the rule a plain user path is never redirected.
import os
os.makedirs({outputDirectory!r}+'/solution', exist_ok=True)
exu.config.outputDirectory = {outputDirectory!r}
#the solvers stop themselves after this many seconds; an example is an API check, and the first
#time steps are what it has to survive
exu.special.solver.timeout = {solverTimeout!r}

#report reaching the solver, once; the parent needs it to judge a timeout
_reachedSolver = [False]
def _Announce():
    if not _reachedSolver[0]:
        _reachedSolver[0] = True
        print({marker!r}, flush=True)

for _name in ['SolveDynamic', 'SolveStatic', 'SolveSystem']:
    _original = getattr(exu.MainSystem, _name, None)
    if _original is not None:
        def _Wrapped(*args, _original=_original, **kwargs):
            _Announce()
            return _original(*args, **kwargs)
        setattr(exu.MainSystem, _name, _Wrapped)

import testRunnerTools
import atexit
atexit.register(testRunnerTools.PrintDiagnosticsCounts) #also when the example ends by sys.exit
#an example finds its data beside it by __file__, as when it is run directly (#3284)
__file__ = os.path.abspath({examplePath!r})
_source = open({examplePath!r}, encoding='utf8').read()
exec(testRunnerTools.PrepareExampleSource(_source, {quietMode!r}), globals())
"""


#%%******************************************************************************************************
def RunExampleInProcess(exampleFileName, examplesDirectory, outputDirectory='', timeout=60,
                        solverTimeout=1, quietMode=True, pythonExecutable=None, environment=None):
    """
    Run ONE example in a fresh interpreter.

    An example is an API check, not a numerical one: it has served its purpose once it has built
    its model and reached the solver - the solver itself stops after solverTimeout seconds. The
    process timeout is therefore short on purpose, and a timeout AFTER the solver was reached is a
    pass; a timeout before it is a failure, because then the example hung while building.

    An example in a subfolder of the examples ('robotics/quadrupedsFloatingBase.py') runs in its own folder,
    as a user runs it: it reads its data files beside it (#2757).

    Args:
        exampleFileName (str): the file name of the example, with its subfolder if it is in one
        examplesDirectory (str): where the examples are, relative to the working directory
        outputDirectory (str): exudyn.config.outputDirectory for this example; '' (the default)
            lets it write where a user would, which an example that names its files needs
        timeout (float): seconds after which the process is killed
        solverTimeout (float): seconds after which the solvers inside the example stop
        quietMode (bool): switch off verbose output of the example
        pythonExecutable (str): interpreter to use; default sys.executable
        environment (dict): the environment of the process; default None, the one of the runner

    Returns:
        dict with 'seconds', 'output', 'failed', 'timedOut', 'reachedSolver' and 'diagnostics', the counts of
        DiagnosticsCounts() ({} if the process was killed)
    """
    import subprocess

    subfolder = os.path.dirname(exampleFileName)
    workingDirectory = os.path.abspath(examplesDirectory + subfolder) if subfolder != '' else None
    source = runExampleBootstrap.format(exampleFileName=exampleFileName,
                                        testingDirectory=testingDir,
                                        examplePath=os.path.abspath(examplesDirectory + exampleFileName),
                                        outputDirectory=os.path.abspath(outputDirectory) if outputDirectory != '' else '',
                                        solverTimeout=solverTimeout,
                                        quietMode=quietMode,
                                        marker=exampleSolvingMarker)
    start = time.perf_counter()
    timedOut = False
    try:
        completed = subprocess.run([pythonExecutable or sys.executable, '-c', source],
                                   capture_output=True, text=True, errors='replace',
                                   timeout=timeout, cwd=workingDirectory, env=environment)
        output = completed.stdout + completed.stderr
        failed = completed.returncode != 0
    except subprocess.TimeoutExpired as e:
        timedOut = True
        output = ((e.stdout or '') if isinstance(e.stdout, str) else (e.stdout or b'').decode(
                  'utf8', 'replace'))
        output += ((e.stderr or '') if isinstance(e.stderr, str) else (e.stderr or b'').decode(
                   'utf8', 'replace'))
        failed = True

    output, diagnostics = SplitDiagnosticsCounts(output)
    reachedSolver = (exampleSolvingMarker in output)
    if timedOut and reachedSolver:
        #the example built its model and was solving; that is all this run can tell us
        failed = False

    return {'seconds': time.perf_counter()-start,
            'output': '\n'.join([line for line in output.split('\n')
                                 if not line.startswith(exampleSolvingMarker)]).rstrip(),
            'failed': failed, 'timedOut': timedOut, 'reachedSolver': reachedSolver, 'diagnostics': diagnostics}


#%%******************************************************************************************************
#the libraries that start a thread per core and reserve memory per thread: OpenMP and MKL (loaded by NGsolve, 8 GB
#on 32 threads at the import), OpenBLAS (numpy, scipy) and the TaskManager of NGsolve (100 MB per thread); several
#such processes at once exceeded the memory Windows can commit (#3019)
threadEnvironmentVariables = ['OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'NGS_NUM_THREADS']

def ParallelProcessEnvironment(numberOfProcesses, cores=None, threads=None, names=None):
    """
    The environment of a child process when numberOfProcesses run at once: the thread variables are the cores
    divided by the processes, or threads, unless the environment sets them already.
    Only the child processes get it; the environment of the runner is not changed.

    Args:
        numberOfProcesses (int): the processes that run at the same time
        cores (int): the number of cores; default os.cpu_count()
        threads (int): the threads per process instead of the cores divided by the processes
        names (list): the thread variables to set; default threadEnvironmentVariables

    Returns:
        dict: a copy of os.environ with the thread variables
    """
    environment = dict(os.environ)
    if threads is None:
        threads = (cores or os.cpu_count() or 4)//max(1, numberOfProcesses)
    for name in (threadEnvironmentVariables if names is None else names):
        environment.setdefault(name, str(max(1, threads)))
    return environment


#%%******************************************************************************************************
def RunExamplesInParallel(exampleFileNames, examplesDirectory, outputDirectory,
                          numberOfProcesses=0, printProgress=True, timeout=60, solverTimeout=1,
                          quietMode=True, compactProgress=False):
    """
    Run the examples in parallel, each in its own interpreter.

    Args:
        exampleFileNames (list): the examples, in the order the log should report them
        examplesDirectory (str): where the examples are
        outputDirectory (str): root of the per-example output directories
        numberOfProcesses (int): parallel interpreters; 0 uses os.cpu_count()//2, 2 to 8
        printProgress (bool): one line per finished example on the real console
        timeout (float): seconds per example
        solverTimeout (float): seconds per solver call inside an example

    Returns:
        dict: example file name -> dict as returned by RunExampleInProcess
    """
    from concurrent.futures import ThreadPoolExecutor

    if numberOfProcesses <= 0:
        numberOfProcesses = min(8, max(2, (os.cpu_count() or 4)//2))

    results = {}
    finished = [0]
    environment = ParallelProcessEnvironment(numberOfProcesses) #the threads of the libraries per process (#3019)

    def Run(exampleFileName):
        r = RunExampleInProcess(exampleFileName, examplesDirectory,
                                outputDirectory=outputDirectory + '/' + exampleFileName[:-3],
                                timeout=timeout, solverTimeout=solverTimeout,
                                quietMode=quietMode, environment=environment)
        finished[0] += 1
        if printProgress and compactProgress:
            ProgressLine(finished[0], len(exampleFileNames), 'example ' + exampleFileName
                         + (' *FAILED*' if r['failed'] else ''))
        elif printProgress:
            print('  finished {:3d}/{:3d}: {:<46s}{:6.2f}s{}'.format(
                  finished[0], len(exampleFileNames), exampleFileName, r['seconds'],
                  ' (timeout, was solving)' if r['timedOut'] and not r['failed'] else
                  (' *FAILED*' if r['failed'] else '')), flush=True)
        return r

    #threads only start and wait for processes, so the GIL is irrelevant here
    with ThreadPoolExecutor(max_workers=numberOfProcesses) as pool:
        for exampleFileName, r in zip(exampleFileNames, pool.map(Run, exampleFileNames)):
            results[exampleFileName] = r

    return results


#%%******************************************************************************************************
#the counts of exudyn.diagnostics per model, in the logs of both runners: one line per model with the totals per
#category, at the end the totals per event and the models with the most events, and the events that are new or grew
#against python/testing/diagnosticsBaseline.json - a remark, not a failure
diagnosticsMarker = '#__EXUDYN_DIAGNOSTICS__'
diagnosticsBaselineFile = os.path.join(testingDir, 'diagnosticsBaseline.json')

def DiagnosticsCounts():
    """the counts of exudyn.diagnostics since its last Reset() as a flat dict 'category.event' -> count"""
    import exudyn as exu                                                       # noqa: PLC0415
    return {category + '.' + event: count for (category, counts) in exu.diagnostics.Summary().items()
            for (event, count) in counts.items()}

def PrintDiagnosticsCounts():
    """print the counts of exudyn.diagnostics behind diagnosticsMarker, for the runner of a worker process"""
    import json                                                                # noqa: PLC0415
    print(diagnosticsMarker, json.dumps(DiagnosticsCounts()), flush=True)

def SplitDiagnosticsCounts(output, marker=diagnosticsMarker):
    """the output of a worker without the line of PrintDiagnosticsCounts (or of another marker, as
    solverStatisticsMarker), and the counts of that line ({} if none)"""
    import json                                                                # noqa: PLC0415
    counts, kept = {}, []
    for line in output.split('\n'):
        if line.startswith(marker):
            try:
                counts = json.loads(line[len(marker):])
            except ValueError:
                pass
        else:
            kept += [line]
    return '\n'.join(kept), counts

def DiagnosticsLine(counts):
    """the totals per category of one model's counts, as 'diagnostics: warnings 3, solver 1'; '' if there are none"""
    totals = {}
    for (name, count) in counts.items():
        category = name.split('.')[0]
        totals[category] = totals.get(category, 0) + count
    return ('diagnostics: ' + ', '.join(c + ' ' + str(n) for (c, n) in sorted(totals.items()))) if totals else ''

def DiagnosticsReport(countsPerModel, runner, writeBaseline=False):
    """
    The diagnostics of a run for its log: the totals per category and per event, the models with the most events,
    and the events that are new or grew by more than a factor 2 and at least 10 against the baseline of the runner.

    Args:
        countsPerModel (dict): model name -> dict 'category.event' -> count
        runner (str): the key of the runner in the baseline, 'runTestSuite' or 'runTestExamples'
        writeBaseline (bool): write the totals of this run as the baseline of the runner

    Returns:
        str: the text for the log
    """
    import json                                                                # noqa: PLC0415
    totals = {}
    for counts in countsPerModel.values():
        for (name, count) in counts.items():
            totals[name] = totals.get(name, 0) + count
    perCategory = {}
    for (name, count) in totals.items():
        perCategory[name.split('.')[0]] = perCategory.get(name.split('.')[0], 0) + count

    lines = ['', 'DIAGNOSTICS (exudyn.diagnostics, the events of all models): ' +
             (', '.join(c + ' ' + str(n) for (c, n) in sorted(perCategory.items())) if perCategory else 'none')]
    for (name, count) in sorted(totals.items()):
        lines += ['  %-70s %6d' % (name, count)]
    ranked = sorted(((sum(c.values()), m) for (m, c) in countsPerModel.items() if c), reverse=True)[:10]
    if ranked:
        lines += ['models with the most events:']
        lines += ['  %-60s %6d' % (m, n) for (n, m) in ranked]

    baseline = {}
    if os.path.isfile(diagnosticsBaselineFile):
        with open(diagnosticsBaselineFile, encoding='utf-8') as file:
            baseline = json.load(file)
    if writeBaseline:
        baseline[runner] = dict(sorted(totals.items()))
        with open(diagnosticsBaselineFile, 'w', encoding='utf-8') as file:
            json.dump(baseline, file, indent=1)
            file.write('\n')
        lines += ['the diagnostics baseline of ' + runner + ' written: ' + diagnosticsBaselineFile]
    elif runner in baseline:
        reference = baseline[runner]
        grown = [(name, reference.get(name, 0), count) for (name, count) in sorted(totals.items())
                 if count > 2*reference.get(name, 0) and count - reference.get(name, 0) >= (10 if name in reference else 1)]
        lines += ['events new or grown against the baseline (more than twice and at least 10 more; a remark, not a failure): '
                  + str(len(grown))]
        lines += ['  %-70s %6d -> %d' % (name, before, after) for (name, before, after) in grown]
    return '\n'.join(lines)


#%%******************************************************************************************************
#the counts of exudyn.diagnostics.solverStatistics per model (#4306): runTestSuite.py writes the Newton iterations and
#Jacobians of each model into the overview tables of its log, next to the reference counts of
#runTestSuiteRefStatistics.py (--record-statistics writes them), and all counts into a JSON file on request
#(--statistics-json=FILE); --compare-statistics A B lists the models whose counts changed between two such files
solverStatisticsMarker = '#__EXUDYN_SOLVER_STATISTICS__'
refStatisticsFile = os.path.join(testingDir, 'runTestSuiteRefStatistics.py')

def SolverStatistics():
    """the counts of exudyn.diagnostics.solverStatistics since its last Reset(), as a dict"""
    import exudyn as exu                                                       # noqa: PLC0415
    return dict(exu.diagnostics.solverStatistics.counts)

def PrintSolverStatistics():
    """print the counts of SolverStatistics() behind solverStatisticsMarker, for the runner of a worker process"""
    import json                                                                # noqa: PLC0415
    print(solverStatisticsMarker, json.dumps(SolverStatistics()), flush=True)

def StatisticsText(counts):
    """'iterations / Jacobians' of a dict of SolverStatistics() or of a reference tuple; '' for None"""
    if counts is None:
        return ''
    if isinstance(counts, dict):
        counts = (counts.get('newtonIterations', 0), counts.get('jacobians', 0))
    return '%d / %d' % tuple(counts)

def ReferenceStatistics():
    """the reference counts (iterations, Jacobians) per model of runTestSuiteRefStatistics.py; {} if there are none"""
    if not os.path.isfile(refStatisticsFile):
        return {}
    import importlib.util                                                      # noqa: PLC0415
    spec = importlib.util.spec_from_file_location('runTestSuiteRefStatistics', refStatisticsFile)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.ReferenceStatistics()

def WriteReferenceStatistics(statisticsPerModel, header):
    """write the iterations and Jacobians of statisticsPerModel (name -> SolverStatistics()) into
    runTestSuiteRefStatistics.py; the models of the file that did not run keep their values"""
    reference = ReferenceStatistics()
    for (name, counts) in statisticsPerModel.items():
        reference[name] = (counts.get('newtonIterations', 0), counts.get('jacobians', 0))
    lines = ['#this file is written by python/testing/runTestSuite.py --record-statistics; do not edit',
             '#the Newton iterations and Jacobians of exudyn.diagnostics.solverStatistics per test model and mini example,',
             '#the reference counts in the overview tables of the log of runTestSuite.py (#4306)',
             '#' + header,
             '#',
             '#Author:   Johannes Gerstmayr (Maintainer / Prompting)',
             '#AI-use:   Implemented by Anthropic Claude Code',
             '', '', 'def ReferenceStatistics():', '    return {']
    for name in sorted(reference, key=lambda name: (name.startswith('MiniExamples/'), name.lower())):
        lines += ['        %r: (%d, %d),' % (name, reference[name][0], reference[name][1])]
    lines += ['    }', '']
    with open(refStatisticsFile, 'w', encoding='utf-8') as file:
        file.write('\n'.join(lines))
    return refStatisticsFile

def LoadSolverStatistics(fileName):
    """the counts per model of a JSON file of --statistics-json, or of runTestSuiteRefStatistics.py (a .py file),
    as name -> dict of counts"""
    if fileName.endswith('.py'):
        import importlib.util                                                  # noqa: PLC0415
        spec = importlib.util.spec_from_file_location('statisticsReference', fileName)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return {name: {'newtonIterations': it, 'jacobians': jac}
                for (name, (it, jac)) in module.ReferenceStatistics().items()}
    import json                                                                # noqa: PLC0415
    with open(fileName, encoding='utf-8') as file:
        return json.load(file)

def CompareSolverStatistics(countsA, countsB, threshold=0.1, minimumDifference=5):
    """
    The models whose Newton iterations or Jacobians differ between two runs by more than the relative threshold
    and at least minimumDifference, as a text table with the totals of the models in both runs.

    Args:
        countsA (dict): name -> dict of counts (SolverStatistics()), e.g. by LoadSolverStatistics
        countsB (dict): the same for the run compared against A
        threshold (float): the relative change, of the larger of both counts, that is listed
        minimumDifference (int): the absolute change below which a model is not listed

    Returns:
        str: the table
    """
    def Changed(a, b):
        return abs(a - b) >= minimumDifference and abs(a - b) > threshold*max(a, b)

    names = [name for name in countsA if name in countsB]
    lines = ['%-58s %19s %19s' % ('model (A -> B)', 'iterations', 'Jacobians')]
    totals = [0, 0, 0, 0]
    for name in sorted(names, key=lambda name: (name.startswith('MiniExamples/'), name.lower())):
        a, b = countsA[name], countsB[name]
        itA, itB = a.get('newtonIterations', 0), b.get('newtonIterations', 0)
        jacA, jacB = a.get('jacobians', 0), b.get('jacobians', 0)
        totals = [totals[0] + itA, totals[1] + itB, totals[2] + jacA, totals[3] + jacB]
        if Changed(itA, itB) or Changed(jacA, jacB):
            lines += ['%-58s %19s %19s' % (name[:58], '%d -> %d' % (itA, itB), '%d -> %d' % (jacA, jacB))]
    lines += ['%d of %d models changed by more than %g and at least %d; totals: iterations %d -> %d, Jacobians %d -> %d'
              % (len(lines) - 1, len(names), threshold, minimumDifference, totals[0], totals[1], totals[2], totals[3])]
    onlyOne = sorted(set(countsA) ^ set(countsB))
    if onlyOne:
        lines += ['in one of the runs only: ' + ', '.join(onlyOne)]
    return '\n'.join(lines)


#%%******************************************************************************************************
#the marker the bootstrap below prints, so that the result survives the process boundary
resultMarker = '#__EXUDYN_TEST_RESULT__'

#bootstrap executed by 'python -c' in the worker process: one model, one fresh interpreter.
#It must set the same globals the in-process runner sets before exec'ing a model, and it must set
#exudyn.config.outputDirectory BEFORE the model runs, so that the model writes into its own
#directory (#2418) and two models cannot collide on a file name.
runModelBootstrap = """
import sys, time
sys.argv = [{fileName!r}]
#see runExampleBootstrap above (#2513)
sys.path.insert(0, {testingDirectory!r})
import matplotlib
matplotlib.use('Agg')  #a worker must never open a window
import exudyn as exu
exu.special.userInterface.SuppressAll(True)  #no window may wait for a human
exu.config.outputDirectory = {outputDirectory!r}
exu.sys['testIsActive'] = True          #the channel between model and runner is exu.sys
exu.sys['testResult'] = {invalidResult!r}
start = time.perf_counter()
try:
    import testRunnerTools
    testRunnerTools.ExecModel({fileName!r}) #as when it runs alone (#2875)
finally:
    try: #models return numpy scalars; the parent parses plain text, so convert here
        _testResult = float(exu.sys.get('testResult', {invalidResult!r}))
    except Exception:
        _testResult = float('nan')
    #a model may state a tolerance of its own; 0 means it did not; the last number counts the time integrations whose
    #initial conditions did not fulfill the constraints (#2234)
    print({resultMarker!r}, repr(_testResult), repr(time.perf_counter()-start),
          repr(float(exu.sys.get('testTolerance', 0.))), repr(exu.diagnostics.solver.counts.get('initialConstraintsViolations', 0)))
    testRunnerTools.PrintDiagnosticsCounts()
    testRunnerTools.PrintSolverStatistics()
"""


#%%******************************************************************************************************
class PrintToLog:
    """sys.stdout of a model in a quiet run: what it prints goes where exu.Print goes - into the log, and to the
    console only if exudyn.config.printToConsole is set (#2895). exu.Print writes to sys.stdout then, which is this
    object again: what arrives while it writes goes to the stream it replaced (#3066)"""
    def __init__(self):
        self.console = sys.stdout   #the stream that redirect_stdout replaces with this object
        self.writing = False

    def write(self, text):
        if self.writing:
            return self.console.write(text)
        import exudyn as exu                                                   # noqa: PLC0415
        self.writing = True
        try:
            exu.Print(text, end='')
        finally:
            self.writing = False
        return len(text)

    def flush(self):
        pass


def ExecModel(fileName, quiet=False):
    """execute a test model as when it runs alone (#2875): in a fresh module that is __main__ while it runs - so a name
    the model uses without importing it raises instead of being found among the names of the runner or of an earlier
    model, and pickle finds the model's functions in __main__; quiet: its print() goes into the log (#2895)"""
    import contextlib
    import types
    module = types.ModuleType('__main__')
    module.__file__ = fileName
    previous = sys.modules.get('__main__')
    sys.modules['__main__'] = module
    try:
        with contextlib.redirect_stdout(PrintToLog()) if quiet else contextlib.nullcontext():
            exec(open(fileName, encoding='utf8').read(), module.__dict__)
    finally:
        sys.modules['__main__'] = previous


#%%******************************************************************************************************
def RunModelInProcess(fileName, solutionDirectory, invalidResult, timeout=1800,
                      pythonExecutable=None, environment=None, modelPath=None):
    """
    Run ONE test model in a fresh interpreter and return what the suite needs to judge it.

    A separate process is what makes parallel runs safe: the models share module state, global
    settings (exudyn.config), the renderer and the system container when they are exec'd into one
    interpreter, and several of them rely on that state being fresh.

    Args:
        fileName: name of the model file, relative to the models directory
        solutionDirectory: root for the output; the model writes into solutionDirectory/<model>
        invalidResult: the value the suite uses for 'no result was set'
        timeout: seconds after which the model is killed and counted as failed
        pythonExecutable: interpreter to use; default sys.executable
        environment: the environment variables of the process; default those of this one
        modelPath: the file to run, relative to the models directory, if not fileName - a model in a subfolder,
            whose output goes to solutionDirectory/<fileName without .py> as that of the others

    Returns:
        dict with 'result', 'seconds', 'output' (everything the model printed), 'failed', 'tolerance',
        'initialConstraintsViolations' (#2234), 'diagnostics', the counts of DiagnosticsCounts(), and 'solverStatistics',
        those of SolverStatistics() (#4306)
    """
    import subprocess

    #a model addressed through a sibling directory must not write its output back into that
    #directory (#2513)
    outputName = fileName[:-3].replace(chr(92), '/').replace('../', '')

    source = runModelBootstrap.format(fileName=modelPath or fileName,
                                      testingDirectory=testingDir,
                                      outputDirectory=solutionDirectory + '/' + outputName,
                                      invalidResult=invalidResult,
                                      resultMarker=resultMarker)
    start = time.perf_counter()
    try:
        completed = subprocess.run([pythonExecutable or sys.executable, '-c', source],
                                   capture_output=True, text=True, errors='replace',
                                   timeout=timeout, env=environment)
        output = completed.stdout + completed.stderr
        failed = completed.returncode != 0
    except subprocess.TimeoutExpired:
        return {'result': invalidResult, 'seconds': time.perf_counter()-start,
                'output': 'TIMEOUT after ' + str(timeout) + ' seconds', 'failed': True, 'diagnostics': {},
                'solverStatistics': {}}
    output, diagnostics = SplitDiagnosticsCounts(output)
    output, solverStatistics = SplitDiagnosticsCounts(output, solverStatisticsMarker)

    result = invalidResult
    tolerance = 0.       #a tolerance the model asked for; 0 means it asked for none
    initialConstraintsViolations = 0
    seconds = time.perf_counter() - start
    keptLines = []
    for line in output.split('\n'):
        if line.startswith(resultMarker):
            parts = line[len(resultMarker):].split(' ')
            try: #the model may have printed something odd; never let parsing kill the suite
                result = float(parts[1])
                seconds = float(parts[2])
                tolerance = float(parts[3])
                initialConstraintsViolations = int(parts[4])
            except (IndexError, ValueError):
                pass
        else:
            keptLines += [line]

    return {'result': result, 'seconds': seconds, 'output': '\n'.join(keptLines).rstrip(),
            'failed': failed, 'tolerance': tolerance, 'initialConstraintsViolations': initialConstraintsViolations,
            'diagnostics': diagnostics, 'solverStatistics': solverStatistics}


#%%******************************************************************************************************
def ProgressLine(count, total, text):
    """one console line rewritten in place, '[ 23/170  13%] text', for the quiet runs; the line
    of the last one ends with a line feed (#2895)

    Args:
        count: how many are done
        total: how many there are
        text: what was done last
    """
    line = '[{:3d}/{:3d} {:3d}%] {}'.format(count, total, int(100*count/max(1, total)), text)
    print('\r' + line[:78].ljust(78), end='\n' if count >= total else '', flush=True)


#%%******************************************************************************************************
def RunModelsInParallel(fileNames, solutionDirectory, invalidResult, numberOfProcesses=0,
                        printProgress=True, timeout=1800, compactProgress=False, startFirst=None, modelPaths=None):
    """
    Run the test models in parallel, each in its own interpreter.

    The models write into separate directories (#2492), which is what makes this safe; the
    order of the RESULTS is the order of fileNames, independent of the order they finish in, so the
    log and the exit code do not depend on the scheduling.

    Args:
        fileNames: list of model file names, in the order the log should report them
        solutionDirectory: root for the model output directories
        invalidResult: the value the suite uses for 'no result was set'
        numberOfProcesses: number of parallel interpreters; 0 (default) uses os.cpu_count()//2,
            at least 2, at most 8 - the models themselves use threads, so more processes than that
            mostly compete for the same cores
        printProgress: write one line per finished model to the real console
        timeout: seconds per model
        compactProgress: with printProgress, one line rewritten in place instead (quiet runs)
        startFirst: dict file name -> expected seconds; these models start first, the longest first, so
            that a long model does not run alone at the end (#3497)
        modelPaths: dict file name -> the path of the file relative to the models directory, see ModelPaths

    Returns:
        dict: file name -> dict as returned by RunModelInProcess
    """
    from concurrent.futures import ThreadPoolExecutor

    if numberOfProcesses <= 0:
        numberOfProcesses = min(8, max(2, (os.cpu_count() or 4)//2))

    results = {}
    finished = [0]
    #one thread for numpy's and scipy's BLAS in each model: with many processes, every model starting threads on all
    #cores made abaqusImportTest take 21 s instead of 1 s (#3497); a value set by the caller is kept
    environment = ParallelProcessEnvironment(numberOfProcesses, threads=1,
                                             names=['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'])
    startFirst = startFirst or {}
    order = sorted([f for f in fileNames if f in startFirst], key=lambda f: -startFirst[f])             + [f for f in fileNames if f not in startFirst]

    def Run(fileName):
        r = RunModelInProcess(fileName, solutionDirectory, invalidResult, timeout=timeout, environment=environment,
                              modelPath=(modelPaths or {}).get(fileName))
        finished[0] += 1
        if printProgress and compactProgress:
            ProgressLine(finished[0], len(fileNames), 'test model ' + fileName)
        elif printProgress:
            print('  finished {:3d}/{:3d}: {:<46s}{:6.2f}s'.format(
                  finished[0], len(fileNames), fileName, r['seconds']), flush=True)
        return r

    #threads only start and wait for processes, so the GIL is irrelevant here
    with ThreadPoolExecutor(max_workers=numberOfProcesses) as pool:
        finishedResults = dict(zip(order, pool.map(Run, order)))
    for fileName in fileNames: #the results in the order of fileNames
        results[fileName] = finishedResults[fileName]

    return results
