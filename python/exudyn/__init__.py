#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Main Python library file for import of C++ module
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-08-14
# Update:   2022-12-26
#
# Notes:    see https://github.com/jgerstmayr/EXUDYN for first steps
#           see the documentation for instructions, tutorials, etc.: https://exudyn.readthedocs.io/
# Example (without visualization):
#    import exudyn as exu
#    from exudyn.itemInterface import * #conversion of data to exudyn dictionaries
#    SC = exu.SystemContainer()
#    mbs = SC.AddSystem()
#    #add a new system to work with
#    nMP = mbs.AddNode(NodePoint2D(referenceCoordinates=[0,0]))
#    mbs.AddObject(ObjectMassPoint2D(mass=10, nodeNumber=nMP ))
#    mMP = mbs.AddMarker(MarkerNodePosition(nodeNumber = nMP))
#    mbs.AddLoad(Force(markerNumber = mMP, loadVector=[0.001,0,0]))
#    mbs.Assemble() #assemble system and solve
#    mbs.SolveDynamic(exu.SimulationSettings())
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#  Use the following workaround to define the 'fast' track, avoiding range checks in exudyn (speedup may be 30% and more);
#  to activate the __FAST_EXUDYN_LINALG compiled version, use the following lines (must be done befor first import of exudyn):
#import sys
#sys.exudynFast = True
#import exudyn #now exudyn loads with fast mode

import sys
__useExudynFast = hasattr(sys, 'exudynFast')
__useExudynFastMath = False #EXUDYN_MODULE=fastmath: exudynCPPfastmath, the fast module with fast floating point
if __useExudynFast:
    __useExudynFast = sys.exudynFast #could also be False!
else:
    #EXUDYN_MODULE=fast selects the same module as sys.exudynFast, but through the environment,
    #which CHILD PROCESSES INHERIT - that is the point: the test suite runs every model in its own
    #interpreter (runTestSuite.py --parallel, pytest -n), and a sys attribute does not survive
    #that while a variable does. Release testing uses it to cover exudynCPPfast, which otherwise
    #ships untested. An explicit sys.exudynFast always wins, including
    #sys.exudynFast=False; the variable only decides when nothing was said in code.
    #Read here and not in _ApplyEnvironmentSettings() below: THAT runs after the C++ module has
    #been imported, which is too late to choose which one.
    try:
        import os
        __requestedModule = os.environ.get('EXUDYN_MODULE', '').strip().lower()
        __useExudynFast = (__requestedModule in ('fast', 'fastmath'))
        __useExudynFastMath = (__requestedModule == 'fastmath')
        if __useExudynFastMath:
            print('NOTE: EXUDYN_MODULE=fastmath is set; loading exudynCPPfastmath (no range checks, fast floating '
                  'point: results differ from the regular module and must be checked)')
        elif __useExudynFast:
            print('NOTE: EXUDYN_MODULE=fast is set; loading exudynCPPfast (no range checks)')
    except Exception:
        __useExudynFast = False #a failed environment read must never stop the import
        __useExudynFastMath = False

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(#2466) there are exactly TWO modules, with the same meaning on
#every platform: exudynCPP is built for the BASELINE instruction set and runs on any 64-bit CPU,
#and exudynCPPfast has no range checks and carries the vector extensions (AVX2). The third module
#exudynCPPnoAVX is gone, together with the sys.exudynCPUhasAVX2 switch that selected it: the
#default module IS the safe one now, so nothing has to be detected in order to import exudyn.
#
#The AVX2 check below therefore decides ONE thing only - whether a user's sys.exudynFast request
#can be honoured. A wrong answer costs speed, never a crash, which is why it may be this simple.
#It replaces a read of numpy.core._multiarray_umath.__cpu_features__, which no longer exists in
#numpy >= 2.0 (where the old code simply ASSUMED AVX2) and was skipped altogether on Linux.
def _CpuHasAVX2():
    """True if this CPU *and* the operating system support AVX2; False whenever that cannot be
    established, so that the safe module is used."""
    try:
        if sys.platform == 'win32':
            import ctypes
            #IsProcessorFeaturePresent also covers the OS XSAVE/YMM state, which CPUID alone
            #does not: a CPU may have AVX2 while the OS does not preserve the YMM registers
            PF_AVX2_INSTRUCTIONS_AVAILABLE = 40
            return bool(ctypes.windll.kernel32.IsProcessorFeaturePresent(
                PF_AVX2_INSTRUCTIONS_AVAILABLE))
        if sys.platform.startswith('linux'):
            with open('/proc/cpuinfo') as cpuInfoFile:
                for line in cpuInfoFile:
                    if line.startswith('flags'):
                        return 'avx2' in line.split()
            return False
        if sys.platform == 'darwin': #Apple silicon has no AVX at all; Intel Macs may
            import subprocess
            return subprocess.run(['sysctl', '-n', 'hw.optional.avx2_0'],
                                  capture_output=True, text=True).stdout.strip() == '1'
    except Exception:
        pass
    return False #unknown platform or a failed check: use the module that always works

#ONE FUNCTION DECIDES AND IMPORTS (#2540). It used to be a nest of four
#try/except blocks whose failure message named neither what was tried nor why, and whose decisions
#were printed unconditionally or not at all. Two properties matter here and are the reason this is
#a function and not a script:
#  - it is TESTABLE: it returns the log of what it tried, which python/testing/test_import.py reads;
#  - a total failure raises ONE ImportError that lists every candidate and the reason each was
#    skipped or failed, instead of the last error or a sentence about 32/64 bits.
#This is a hard prerequisite for phase R9: a plugin is bound to the module it was built against, so
#which one was loaded, and why, has to be answerable.
def _ImportCompiledModule(useExudynFast, useExudynFastMath=False):
    """Import the compiled module: exudynCPPfastmath or exudynCPPfast if it was asked for AND this CPU reports
    AVX2 (not asked on macOS, where the fast modules have no vector extensions, nor of exudynCPPfastmath on ARM),
    otherwise exudynCPP.
    Each candidate is tried as a package module first and then as a top-level module, which is the Visual Studio
    layout (exudynCPP lies in Release or Debug).

    Returns (moduleName, module, attempts), where attempts is a list of (what, outcome) in the
    order they happened. Raises ImportError naming every attempt if none of them worked."""
    import importlib

    attempts = []
    candidates = []
    fastName = 'exudynCPPfastmath' if useExudynFastMath else 'exudynCPPfast'
    if useExudynFast:
        import platform
        import sys as _sys #exudyn.sys, the dict of the module, replaces the name sys once the module is loaded
        #the fast modules have no vector extensions on macOS (#3813), nor exudynCPPfastmath on ARM: no AVX2 needed there
        if (_CpuHasAVX2() or _sys.platform == 'darwin'
            or (useExudynFastMath and platform.machine().lower() not in ('x86_64', 'amd64'))):
            candidates.append(fastName)
        else:
            attempts.append((fastName, 'skipped: this CPU does not report AVX2'))
    candidates.append('exudynCPP')

    for name in candidates:
        for relative in (True, False):
            try:
                module = importlib.import_module('.' + name if relative else name,
                                                 __name__ if relative else None)
                attempts.append((('.' if relative else '') + name, 'imported'))

                return (name, module, attempts)
            except ImportError as importError:
                attempts.append((('.' if relative else '') + name, str(importError)))

    raise ImportError('Exudyn could not import its compiled module. Tried, in order:\n  '
                      + '\n  '.join(what + '  ->  ' + outcome for (what, outcome) in attempts)
                      + '\nCheck that the wheel matches this Python version and platform, restart '
                        'the console (a partially imported module stays cached), or reinstall.')


(_compiledModuleName, _compiledModule, _importAttempts) = _ImportCompiledModule(__useExudynFast, __useExudynFastMath)

#the star import, done by hand because the module name is a variable; __all__ if the module has
#one, otherwise every public name - which is exactly what 'from X import *' would take
_exportedNames = getattr(_compiledModule, '__all__', None)
if _exportedNames is None:
    _exportedNames = [__name for __name in vars(_compiledModule) if not __name.startswith('_')]
globals().update({__name: getattr(_compiledModule, __name) for __name in _exportedNames})

#the two the rest of this file uses, written out so that a reader and a static checker can see
#where they come from. The star import above used to make them invisible to both (#2540).
config = _compiledModule.config       #exudyn.config: the run-time settings object
special = _compiledModule.special     #exudyn.special: the rarely needed corners

if _compiledModuleName in ('exudynCPPfast', 'exudynCPPfastmath'):
    #not behind the switch below: running without range checks is worth saying every time
    print('Imported exudyn fast' + ('math' if _compiledModuleName == 'exudynCPPfastmath' else '')
          + ' version without range checks')
    #a pickle names the types of the regular module, e.g. exudyn.exudynCPP.OutputVariableType in a stored FEM mesh; the
    #two cannot be loaded together, as pybind11 registers each type once, so the name resolves to this module (#3293)
    import sys as _sys #exudyn.sys, the dict of the module, has replaced the name sys here
    _sys.modules.setdefault(__name__ + '.exudynCPP', _compiledModule)
elif __useExudynFast:
    #the user ASKED for the fast module and did not get it; say so, and say why. Falling back
    #in silence is how someone spends an afternoon wondering where the speed went
    print('NOTE: exudyn fast version was requested but not loaded; using the regular version.'
          ' Reason: ' + _importAttempts[0][1]
          + '  (set EXUDYN_IMPORT_VERBOSE=1 for everything that was tried)')
__useExudynFast = (_compiledModuleName in ('exudynCPPfast', 'exudynCPPfastmath'))

#EXUDYN_IMPORT_VERBOSE=1 prints what was tried and what came of it. For a user who reports "it
#imports the wrong one" or "it does not import at all", this is the whole answer in four lines.
try:
    import os as __os
    if __os.environ.get('EXUDYN_IMPORT_VERBOSE', '').strip().lower() in ('1', 'true', 'yes'):
        print('NOTE: exudyn module selection:')
        for (__what, __outcome) in _importAttempts:
            print('  ' + __what + '  ->  ' + __outcome)
except Exception:
    pass #a failed environment read must never stop the import

#import very useful solver functionality into exudyn module (==> available as exu.SolveStatic, etc.)
try:
    from .solver import SolveStatic, SolveDynamic, SolverSuccess, ComputeLinearizedSystem, ComputeSystemDegreeOfFreedom, ComputeODE2Eigenvalues
except ImportError:
    #for run inside Visual Studio (exudynCPP lies in Release or Debug folders):
    from solver import SolveStatic, SolveDynamic, SolverSuccess, ComputeLinearizedSystem, ComputeSystemDegreeOfFreedom, ComputeODE2Eigenvalues #noqa: F401 - re-export, available as exu.SolveDynamic etc.

#exudyn.SolveStatic, SolveDynamic and ComputeODE2Eigenvalues are deprecated (definitions/pybindModule.py): each use warns;
#source and name are written out, as tools/checkDeprecations.py finds the warning of a declaration by them
def _DeprecatedSolverFunction(function, source, name):
    import functools
    message = (name + '() is deprecated since 1.11.0 and removed in 2029; use mbs.' + function.__name__
               + '(...), or exudyn.solver.' + function.__name__ + '(mbs, ...)')
    @functools.wraps(function)
    def DeprecatedFunction(*args, **kwargs):
        special.deprecations.Warn(source, name, message, 2) #names the line that called it
        return function(*args, **kwargs)
    return DeprecatedFunction

SolveStatic = _DeprecatedSolverFunction(SolveStatic, 'functions', 'exudyn.SolveStatic')
SolveDynamic = _DeprecatedSolverFunction(SolveDynamic, 'functions', 'exudyn.SolveDynamic')
ComputeODE2Eigenvalues = _DeprecatedSolverFunction(ComputeODE2Eigenvalues, 'functions', 'exudyn.ComputeODE2Eigenvalues')

#exudyn.cMath and exudyn.cUtilities: the math and kinematics functions of the C++ code, the same bits on every platform
#(#2958, #2960); exudyn.cFEM: the solid elements on meshes (#4060)
try:
    from . import cMath, cUtilities, cFEM #noqa: F401 - re-export, available as exudyn.cMath, exudyn.cUtilities, exudyn.cFEM
except ImportError:
    #for run inside Visual Studio (exudynCPP lies in Release or Debug folders):
    import cMath #noqa: F401
    import cUtilities #noqa: F401
    import cFEM #noqa: F401

#exudyn.HT and exudyn.Twist of symbolic parts give the classes of exudyn.symbolics.kinematics, which hold them, as
#exudyn.cMath gives symbolic functions for symbolic arguments (#3186); a value of numbers is not looked into further
#than its components, and the classes of numbers are created as before
_numericTypes = (float, int, type(None))
_symbolicTypes = (_compiledModule.symbolic.Real, _compiledModule.symbolic.Vector, _compiledModule.symbolic.Matrix)

def _HasSymbolicPart(value):
    if isinstance(value, _numericTypes):
        return False
    if isinstance(value, _symbolicTypes):
        return True
    if isinstance(value, (list, tuple)):
        for item in value:
            if _HasSymbolicPart(item):
                return True
        return False
    return type(value).__module__ == 'exudyn.symbolics.kinematics'

def _InstallSymbolicConstructor(cls, kinematicsName):
    numericNew = cls.__new__
    def __new__(cls, *args, **kwargs):
        for values in (args, kwargs.values()):
            for value in values:
                if _HasSymbolicPart(value):
                    from .symbolics import kinematics
                    return getattr(kinematics, kinematicsName).FromSymbolicArguments(*args, **kwargs)
        return numericNew(cls)
    cls.__new__ = staticmethod(__new__)

try:
    _InstallSymbolicConstructor(_compiledModule.HT, 'HT')
    _InstallSymbolicConstructor(_compiledModule.Twist, 'Twist')
except Exception as e: #a failed patch must never stop 'import exudyn'
    _compiledModule.diagnostics.Warn('import.symbolicConstructorsUnavailable', 'exudyn.HT and exudyn.Twist take no symbolic arguments: ' + str(e))

#a setting name that a settings structure does not have: an AttributeError naming the current name of a former
#setting or the closest names (#3787)
try:
    from .misc import settingsNames as _settingsNames
    _settingsNames.Install(_compiledModule)
except Exception as e: #a failed patch must never stop 'import exudyn'
    _compiledModule.diagnostics.Warn('import.settingsNamesUnavailable', 'the settings give the plain AttributeError of an unknown name: ' + str(e))

#use exudyn.demos.Demo1() from 1.9.137 onwards!
try:
    from . import demos #noqa: F401 - re-export, available as exudyn.demos
except ImportError:
    #for run inside Visual Studio (exudynCPP lies in Release or Debug folders):
    pass
    #import exudyn.demos as demos

try:
    from .misc.mainSystemExtensions import JointPreCheckCalcBodyMarkers #import just some function, will assign MainSystem patches
except ImportError:
    #for run inside Visual Studio (exudynCPP lies in Release or Debug folders):
    from misc.mainSystemExtensions import JointPreCheckCalcBodyMarkers #noqa: F401 - importing the module assigns the MainSystem patches


#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#two environment variables, read ONCE at import (#2477). They exist for automated runs - test
#runners, CI, AI-assisted development - where a window that waits for a human stops everything and
#output written next to the model clutters the working tree. NOT recommended for users: a setting
#that lives outside the script makes a run behave differently than it reads, which is why both are
#announced on import. A failure here never stops the import.
def _ApplyEnvironmentSettings():
    import os

    outputDirectory = os.environ.get('EXUDYN_OUTPUTDIRECTORY', '')
    if outputDirectory != '':
        config.outputDirectory = outputDirectory
        print('NOTE: EXUDYN_OUTPUTDIRECTORY is set; exudyn.config.outputDirectory="'
              + outputDirectory + '"')

    if os.environ.get('EXUDYN_SUPPRESS_UI_WINDOW_OPEN', '') not in ['', '0', 'False', 'false']:
        special.userInterface.SuppressAll(True)
        print('NOTE: EXUDYN_SUPPRESS_UI_WINDOW_OPEN is set; Exudyn opens no renderer, solution '
              'viewer, plot or dialog window')
        try: #a script may call plt.show() itself, which no flag inside Exudyn can intercept; the
             #non-interactive backend is the only thing that reaches those
            import matplotlib
            matplotlib.use('Agg')
        except Exception: #matplotlib is optional, and a backend may be fixed already
            pass

try:
    _ApplyEnvironmentSettings()
except Exception as e: #an environment that cannot be read must never stop 'import exudyn'
    _compiledModule.diagnostics.Warn('settings.environmentNotApplied', 'exudyn could not apply its environment settings: ' + str(e))


#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the override settings of ~/.exudyn/config.json, read ONCE here and kept in
#exudyn.special.overrideSettings, which is where both Python and the C++ core read them
#(#2666, #2679). A stored setting makes a run behave
#differently than it reads, so every one of them is named in one note here,
#EXUDYN_NO_USER_SETTINGS=1 ignores the file, and exudyn.misc.overrideSettings.Applied() answers
#"what is not in my script" afterwards. Nothing writes the file by itself.
#the constructors are wrapped ONCE per process, and a reload may be what wraps them: a file that
#had no visualizationSettings at import can have them after it was edited (#2687)
_visualizationSettingsWrapped = False


def _ApplyUserSettings(reload=False):
    """read ~/.exudyn/config.json into exudyn.special.overrideSettings and apply what can be applied

    reload=True is exudyn.misc.overrideSettings.Reload(): the store is emptied first, so a section
    that was removed from the file is gone from it as well. What was already APPLIED is not undone -
    a setting that reached exudyn.config stays where it is, and a structure that exists keeps what it
    was given.
    """
    from .misc import overrideSettings as _settings
    global _visualizationSettingsWrapped                                     # noqa: PLW0603

    stored = special.overrideSettings   #the one store; filled here and by nothing else
    if reload:
        stored.clear()
    stored.update(_settings.Load())
    if len(stored) == 0 and not reload:
        return

    _settings.ApplyConfig(config, stored)

    #A STORED visualizationSetting IS APPLIED WHENEVER SUCH A STRUCTURE IS CREATED (#2684), which
    #is the two ways a user gets one: the structure a SystemContainer
    #builds in its constructor, and exu.VisualizationSettings() - which got nothing before, so a
    #script that edited one before creating a container saw the defaults.
    #
    #THE CONSTRUCTOR IS WRAPPED IN PLACE, NOT SUBCLASSED (#2691). A
    #Python subclass installed as exudyn.SystemContainer changes what that NAME is, and three things
    #broke on it in two days: DefaultSettingsDictionary constructed the subclass and reported the
    #overrides as the defaults, an isinstance() of mine in the settings dialog stopped recognising
    #SC.visualizationSettings, and - the one a user meets - GetRendererSystemContainer() does
    #"isinstance(guiSC, exudyn.SystemContainer)" on the object the C++ side stores as a POINTER,
    #which is of the COMPILED class, so it found nothing and the V key opened no dialog at all.
    #Wrapping __init__ on the class itself leaves every name and every isinstance as they were.
    if (stored.get('visualizationSettings') or {}) != {} and not _visualizationSettingsWrapped:

        def _Apply(visualizationSettings):
            try:
                _settings.ApplyVisualizationSettings(visualizationSettings, stored)
            except Exception as error: #a stored setting must never stop a model from starting
                _compiledModule.diagnostics.Warn('settings.applyFailed', 'exudyn could not apply the stored visualizationSettings: '
                                                                         + str(error))

        def _ApplyingConstructor(theClass, GetSettings):
            """wrap theClass.__init__ so that it applies the stored settings afterwards"""
            originalInit = theClass.__init__

            def Initialize(self, *arguments, **keywordArguments):
                originalInit(self, *arguments, **keywordArguments)
                _Apply(GetSettings(self))

            theClass.__init__ = Initialize

        try:
            #WHILE CONSTRUCTING ONE STILL GIVES THE DEFAULTS: afterwards it gives the overrides,
            #and everything that shows a difference to the default needs them (the dialog's
            #marking, its differences to the defaults, ChangedSettings, Store(SC))
            _settings.structureDefaults['VisualizationSettings'] = \
                _compiledModule.VisualizationSettings().GetDictionaryWithTypeInfo()

            _ApplyingConstructor(_compiledModule.SystemContainer,
                                 lambda container: container.visualizationSettings)
            _ApplyingConstructor(_compiledModule.VisualizationSettings, lambda structure: structure)
            _visualizationSettingsWrapped = True
        except (TypeError, AttributeError) as error:
            #a build whose classes refuse it: say so rather than fall back to a subclass, which is
            #what broke the dialogs
            _compiledModule.diagnostics.Warn('settings.applyFailed', 'exudyn cannot apply the stored visualizationSettings on this build ('
                                                                     + str(error) + '); apply them with exudyn.misc.overrideSettings.ApplyVisualizationSettings(...)')

    #the visualizationSettings are applied when such a structure is created, so they are counted
    #here as what WILL happen rather than as what has happened
    applied = _settings.Applied()
    later = len(stored.get('visualizationSettings') or {})
    ignored = _settings.Ignored()
    #ONE SHORT LINE, and only what is there (#2705): a count that is 0 is not printed, and the file
    #can switch the note off with "suppressOverrideSettingsWarning": true
    counts = []
    if len(applied) != 0:
        counts.append(str(len(applied)) + ' config settings')
    if later != 0:
        counts.append(str(later) + ' visualizationSettings')
    if len(counts) != 0 and not _settings.NoteSuppressed():
        print('NOTE: ' + ' and '.join(counts) + ' read from ' + _settings.ShownFileName())
    for (path, reason) in ignored:
        _compiledModule.diagnostics.Warn('settings.notApplied', path + ' from ' + _settings.ShownFileName() + ' was not applied - '
                                                                + reason)


try:
    _ApplyUserSettings()
except Exception as e: #a settings file that cannot be read must never stop 'import exudyn'
    _compiledModule.diagnostics.Warn('settings.applyFailed', 'exudyn could not apply its override settings: ' + str(e))


#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#an Exudyn error that reaches the top level of a script closes the render window; one the script catches does not
#(#4096, #4082). python.exe reports such an error through sys.excepthook; IPython, Jupyter and Spyder do not call it,
#but show every error of a cell or of runfile through the showtraceback() of their shell (Spyder's runfile catches the
#error itself, so IPython's set_custom_exc would miss it). Both are chained: the hook stops the renderer and then calls
#the one it replaced, which shows the traceback as before
def _StopRendererOnUncaughtError(exceptionType):
    """stop the renderer if exceptionType is an Exudyn error; called by the hooks below, never raises"""
    try:
        if not (isinstance(exceptionType, type) and issubclass(exceptionType, _compiledModule.ExudynError)):
            return
        systemContainer = special.currentRendererSystemContainer
        if systemContainer is not None and systemContainer.renderer.IsActive():
            systemContainer.renderer.Stop() #closes the window and keeps its view in exudyn.sys['renderState']
        special.exceptions.stopRendererFlag = True #a render loop that Stop() did not reach ends as well
    except Exception: #a hook that fails would hide the error it reports
        pass

def _InstallUncaughtErrorHooks():
    import sys as _sys #exudyn.sys, the dict of the module, has replaced the name sys here
    previousExcepthook = _sys.excepthook
    if not getattr(previousExcepthook, '_exudynHook', False): #a second import (Spyder's module reloader) chains once
        def ExudynExcepthook(exceptionType, value, traceback):
            _StopRendererOnUncaughtError(exceptionType)
            previousExcepthook(exceptionType, value, traceback)
        ExudynExcepthook._exudynHook = True
        _sys.excepthook = ExudynExcepthook

    IPython = _sys.modules.get('IPython') #only if loaded already: a plain python.exe does not import it
    shell = IPython.get_ipython() if IPython is not None and hasattr(IPython, 'get_ipython') else None
    if shell is not None and not getattr(shell.showtraceback, '_exudynHook', False):
        previousShowtraceback = shell.showtraceback #bound: the method of the shell's class or an earlier wrapper
        def ShowTraceback(*args, **kwargs):
            exceptionTuple = args[0] if len(args) != 0 else kwargs.get('exc_tuple', None)
            _StopRendererOnUncaughtError(exceptionTuple[0] if isinstance(exceptionTuple, tuple) and len(exceptionTuple) != 0
                                         else _sys.exc_info()[0])
            return previousShowtraceback(*args, **kwargs)
        ShowTraceback._exudynHook = True
        shell.showtraceback = ShowTraceback

try:
    _InstallUncaughtErrorHooks()
except Exception as e: #must never stop 'import exudyn'
    _compiledModule.diagnostics.Warn('import.uncaughtErrorHook', 'exudyn could not install the hook that closes the '
                                     'render window after an uncaught error: ' + str(e))


__version__ = config.Version() #add __version__ to exudyn module ...


#add a functionality to check the current version
def RequireVersion(requiredVersionString):
    """
    Parameters
    ----------
    requiredVersionString : string
        Checks if the installed version is according to the required version.
        Major, micro and minor version must agree the required level.
    Returns
    -------
    None. But will raise RuntimeError, if required version is not met.

    Example
    ----------
    RequireVersion("1.10.0")

    """
    vExudyn = config.Version().split('.')
    vRequired = requiredVersionString.split('.')
    isOk = True
    if int(vExudyn[0]) < int(vRequired[0]):
        isOk = False
    elif int(vExudyn[0]) == int(vRequired[0]): #only for equal major versions
        if int(vExudyn[1]) < int(vRequired[1]): #check minor version
            isOk = False
        elif int(vExudyn[1]) == int(vRequired[1]): #only for equal minor versions
            if int(vExudyn[2]) < int(vRequired[2]): #check micro version
                isOk = False
    if not isOk:
        raise RuntimeError("EXUDYN version "+requiredVersionString+" required, but only " + config.Version() +
                           " available!\nYou can install the latest development version with:\npip install -U exudyn --pre\n\n")
    



