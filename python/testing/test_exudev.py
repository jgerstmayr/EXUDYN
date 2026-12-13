#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  tools/exudev, the maintainer driver, on the three platforms. It is needed on linux and
#           macOS as well as on Windows (maintainer, 2026-09-24), and most of it was already
#           portable - the conda lookup tries bin/conda, the wheel lookup carries no platform tag,
#           the stale package copy is found through build/lib.*. Three places were not (#2644),
#           and they are what this file pins: the build directories
#           that "clean" removes, the program that opens the documentation, and the shell that
#           runs the manylinux container.
#
#           The driver plans its steps before it runs them, and a step carries its argv - so the
#           planning can be checked on every platform from any platform, which is the only way
#           this can be tested at all here.
#
# Usage:    pytest python/testing/test_exudev.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-24
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import importlib
import importlib.util
import os
import sys

import pytest

#the driver is not a package on sys.path - it is tools/exudev, which its own modules import by
#bare name (import runner). The directory goes on sys.path and the two modules are loaded through
#importlib, so that no 'import commands' in this file looks like a PyPI package to checkExtras
repositoryRoot = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
driverDirectory = os.path.join(repositoryRoot, 'tools', 'exudev')
if driverDirectory not in sys.path:
    sys.path.insert(0, driverDirectory)

runner = importlib.import_module('runner')
commands = importlib.import_module('commands')


class Options:
    """the parsed command line, as the driver passes it on"""

    def __init__(self, **values):
        for (name, value) in values.items():
            setattr(self, name, value)


@pytest.fixture
def onPlatform(monkeypatch):
    """pretend to be one of the three platforms, for the planning only"""
    def Set(platform):
        monkeypatch.setattr(sys, 'platform', platform)
        monkeypatch.setattr(runner, 'onWindows', platform == 'win32')
    return Set


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@pytest.mark.parametrize('platform, expected', [('win32', 'build/lib.win'),
                                                ('linux', 'build/lib.linux'),
                                                ('darwin', 'build/lib.macosx')])
def testCleanRemovesTheBuildDirectoriesOfThisPlatform(onPlatform, platform, expected, monkeypatch):
    """#2644: the patterns named win-amd64, so clean removed nothing on linux and macOS"""
    onPlatform(platform)
    seen = []
    monkeypatch.setattr(commands.glob, 'glob', lambda pattern: seen.append(pattern) or [])

    commands.Clean(Options(linux=False, dist=False, vs=False, all=False))
    patterns = [pattern.replace(os.sep, '/') for pattern in seen]
    assert any(pattern.endswith(expected + '*') for pattern in patterns), patterns
    assert not any('win-amd64' in pattern for pattern in patterns) or platform == 'win32'


def testCleanNamesEachDirectoryOnce(onPlatform, monkeypatch):
    """on linux the platform glob and --linux find the same directories"""
    onPlatform('linux')
    monkeypatch.setattr(commands.glob, 'glob',
                        lambda pattern: [os.path.join(repositoryRoot, 'build', 'lib.linux-x86_64')]
                        if 'linux' in pattern else [])
    monkeypatch.setattr(os.path, 'isdir', lambda path: True)

    steps = commands.Clean(Options(linux=True, dist=False, vs=False, all=False))
    assert steps[0].note.count('build') == 1, steps[0].note


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
@pytest.mark.parametrize('platform, program', [('win32', 'cmd'), ('linux', 'xdg-open'),
                                               ('darwin', 'open')])
def testTheDocumentationIsOpenedByTheProgramOfThePlatform(onPlatform, platform, program):
    """macOS has no xdg-open (#2644)"""
    onPlatform(platform)
    steps = commands.Docs(Options(env=None, open=True, pdf=False, keep_cache=True,
                                  no_strict=False, verbose=False, noConda=True, dryRun=True))
    openers = [step for step in steps if step.label == 'open the documentation']
    assert len(openers) == 1
    assert openers[0].argv[0] == program


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testTheManylinuxContainerRunsThroughWslOnlyOnWindows(onPlatform, monkeypatch):
    """on linux there is no wsl to go through (#2644)"""
    #the Windows path asks WSL for the path of the repository; this test is about the argv
    monkeypatch.setattr(commands, 'WslRepositoryRoot', lambda: '/mnt/c/repository')
    onPlatform('win32')
    steps = commands.Linux(Options(wsl_conda=False, fast=False))
    assert steps[0].resolve()[:2] == ['wsl', '-e']

    onPlatform('linux')
    steps = commands.Linux(Options(wsl_conda=False, fast=False))
    assert steps[0].resolve()[:2] == ['bash', '-lc']
    assert 'wsl' not in steps[0].note


def testWslIsAskedForThePathWithoutItsShell(monkeypatch):
    """#2868: 'wsl wslpath -a C:\\DATA\\...' goes through the login shell of WSL, which ate the backslashes"""
    import subprocess
    calls = []

    class Completed:
        returncode = 0
        stdout = b'/mnt/c/DATA/repository\n'

    def Run(argv, **arguments):
        calls.append(argv)
        return Completed()
    monkeypatch.setattr(subprocess, 'run', Run)
    monkeypatch.setattr(runner, 'RepositoryRoot', lambda: 'C:\\DATA\\repository')
    assert commands.WslRepositoryRoot() == '/mnt/c/DATA/repository'
    assert calls == [['wsl', '--exec', 'wslpath', '-a', 'C:/DATA/repository']]


def testTheManylinuxWheelsAreRefusedOnMacOS(onPlatform):
    """the image is x86_64; an ARM Mac would emulate it, which is not what a release is built with"""
    onPlatform('darwin')
    with pytest.raises(SystemExit) as raised:
        commands.Linux(Options(wsl_conda=False, fast=False))
    assert 'macOS' in str(raised.value)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the pytest files and the MiniExample performance run (#2760)
def PytestOptions(**values):
    defaults = dict(env=None, processes=None, keyword=None, graphics=False, gate=False, record=False,
                    extra=[], verbose=False, noConda=True)
    defaults.update(values)
    return Options(**defaults)


def testPytestRunsTheTestingDirectoryInEightProcesses():
    [step] = commands.Pytest(PytestOptions())
    assert step.argv[1:4] == ['-m', 'pytest', commands.ModelsDirectory()]
    #the test models once more only with --models or -k (#3798)
    assert step.argv[4:6] == ['--ignore', os.path.join(commands.ModelsDirectory(), 'test_testModels.py')]
    assert step.argv[6:8] == ['-n', '8'] and step.env['PYTHONPATH'] == ''
    assert step.check


def testPytestGraphicsSelectsTheGraphicsFilesAndTheyExist():
    [step] = commands.Pytest(PytestOptions(graphics=True, processes=1, keyword='MassPoint'))
    files = [a for a in step.argv if a.endswith('.py')]
    assert [os.path.basename(f) for f in files] == commands.graphicsTestFiles
    assert all(os.path.isfile(f) for f in files)
    assert '-n' not in step.argv and step.argv[-3:] == ['-k', 'MassPoint', '-q']


def testPytestRecordSetsTheVariableAndListsTheChanges():
    steps = commands.Pytest(PytestOptions(record=True))
    assert steps[0].env['EXUDYN_RECORD_GRAPHICS_REFERENCES'] == '1' and not steps[0].check
    assert steps[1].action is not None and 'graphicsReferences' in steps[1].note


def testPerfMiniRunsTheMiniExamplePerformance():
    options = Options(mini=True, fast=False, full=True, processes=1, only='ObjectMassPoint', compare=None,
                      extra=[], verbose=False, noConda=True, env='venvExuP313', py=None)
    [step] = commands.Performance(options)
    assert step.argv[1:] == ['runMiniExamplePerformance.py', '--full', '--processes', '1', '--only', 'ObjectMassPoint']
    options.fast = True
    with pytest.raises(SystemExit):
        commands.Performance(options)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testEveryCommandThatReadsEnvHasTheOption():
    """#2865: 'exudev notebooks' read options.env, which its parser did not declare, and stopped"""
    import argparse
    import inspect
    spec = importlib.util.spec_from_file_location('exudevMain', os.path.join(driverDirectory, '__main__.py'))
    main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(main)
    parser = main.BuildParsers()
    [subParsers] = [action for action in parser._actions if isinstance(action, argparse._SubParsersAction)]
    for (name, subParser) in subParsers.choices.items():
        function = subParser.get_default('function')
        if function is not None and 'options.env' in inspect.getsource(function):
            assert any(action.dest == 'env' for action in subParser._actions), name
    options = parser.parse_args(['notebooks', '--env', 'venvP313', 'solving'])
    options.noConda = True #the label names the environment; the command itself needs no conda here
    [step] = options.function(options)
    assert '(venvP313)' in step.label and step.argv[-1] == 'solving'


def testEveryCommandWithPyReadsIt():
    """#3809: 'exudev linux --py 315' built every version, and generate and docs ignored --py; a command
    that declares --py reads it, and the others refuse it"""
    import argparse
    import inspect
    spec = importlib.util.spec_from_file_location('exudevMain', os.path.join(driverDirectory, '__main__.py'))
    main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(main)
    parser = main.BuildParsers()
    [subParsers] = [action for action in parser._actions if isinstance(action, argparse._SubParsersAction)]
    readers = ['options.py', 'SelectedVersions(', 'TargetEnvironments(', 'Complete(']
    for (name, subParser) in subParsers.choices.items():
        function = subParser.get_default('function')
        if function is not None and any(action.dest == 'py' for action in subParser._actions):
            assert any(reader in inspect.getsource(function) for reader in readers), name
    with pytest.raises(SystemExit):
        parser.parse_args(['docs', '--py', '313'])


def testLinuxBuildsOnlyTheVersionsOfPy(onPlatform):
    """#3809: the tags of --py reach manylinuxBuild.sh; without --py the script builds all"""
    onPlatform('linux')
    [_, build] = commands.Linux(Options(wsl_conda=False, fast=False, py='315,3.13'))
    assert build.resolve()[-1].endswith('manylinuxBuild.sh cp315 cp313')
    assert build.note.endswith('manylinuxBuild.sh cp315 cp313"')
    [_, build] = commands.Linux(Options(wsl_conda=False, fast=False, py=None))
    assert build.resolve()[-1].endswith('manylinuxBuild.sh')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testNoCondaBuildsAndInstallsForTheRunningInterpreter():
    """#3911: build --no-conda from venvP312 named the step venvP313 and looked for no cp313 wheel to install"""
    tag = 'P' + str(sys.version_info[0]) + str(sys.version_info[1])
    environment = os.path.basename(sys.prefix)
    spec = importlib.util.spec_from_file_location('exudevMain', os.path.join(driverDirectory, '__main__.py'))
    main = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(main)
    options = main.BuildParsers().parse_args(['build', '-n'])
    (options.noConda, options.dryRun) = (True, True)
    labels = [step.label for step in commands.Build(options)]
    assert 'build the wheel of Exudyn ' + runner.RepositoryVersion() + ' for ' + environment in labels
    assert 'install the wheel into ' + environment in labels
    assert commands.TargetEnvironments(options, 'P313') == [(tag, environment)]
    options.py = tag[1:]                 #the version of the running interpreter is accepted
    assert commands.TargetEnvironments(options, 'P313') == [(tag, environment)]
    options.py = '310' if tag != 'P310' else '311'
    with pytest.raises(SystemExit):
        commands.Build(options)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testEnvListsOnlyTheEnvironmentsThatExist(monkeypatch):
    """#2833: 'exudev env' stopped at the first environment of the version matrix that a developer does not
    have; the matrix is needed only for 'build --complete', so the missing ones are named and skipped"""
    monkeypatch.setattr(runner, 'knownEnvironments', ['base', runner.generatorEnvironment])
    monkeypatch.setattr(runner, 'CondaExecutable', lambda: 'conda')
    steps = commands.Environments(Options(env=None, py=None, noConda=False))
    labels = [step.label for step in steps]
    assert runner.generatorEnvironment in labels
    assert labels[0] == 'environments of the version matrix that do not exist'
    assert 'venvP311' in steps[0].note and 'build --complete' in steps[0].note
    assert len(labels) == 2


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testIssueHtmlWritesTheOverviewAlone(tmp_path, monkeypatch):
    """#2885: trackerlog.html is ignored by git, so a fresh checkout has none; 'exudev issue html'
    writes it, and nothing else - here into a temporary directory; it reads the real store, which nothing
    changes, instead of a copy of its 1300 files (#3023)"""
    import shutil
    tracker = commands.IssueTracker()
    shutil.copy(os.path.join(repositoryRoot, 'tools', 'issueTracker', 'releases.json'), str(tmp_path))
    monkeypatch.setattr(tracker, 'releasesCache', None)
    monkeypatch.setattr(tracker, 'trackerDirectory', str(tmp_path))
    monkeypatch.setattr(tracker.issueStore, 'storeDirectory', os.path.join(repositoryRoot, 'tools', 'issueTracker', 'issues'))
    for name in ['ConvertToMarkdown', 'ConvertToChangelog', 'UpdateFiles', 'UpdateDateAndVersion']:
        monkeypatch.setattr(tracker, name, lambda *args, **kwargs: pytest.fail(name + ' called'))
    [step] = commands.Issue(Options(issueVerb='html'))
    assert step.action() == 0
    page = (tmp_path / (tracker.trackerFile + '.html')).read_text(encoding='utf-8')
    assert '<h2>ISSUE Tracker</h2>' in page and '<td>2885</td>' in page


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testNewerPythonsAreAcceptedWhenNamedButNotInAll():
    """#2891: --py 316 selects venvP316; 'all' is the version matrix 3.11-3.15 (#2928, #3799)"""
    assert runner.NormalizePythonVersions('315') == ['P315']
    assert runner.NormalizePythonVersions('3.16,P313') == ['P316', 'P313']
    assert runner.EnvironmentName('P315') == 'venvP315'
    assert runner.NormalizePythonVersions('all') == ['P311', 'P312', 'P313', 'P314', 'P315']
    with pytest.raises(SystemExit):
        runner.NormalizePythonVersions('317')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testTheQuietBuildCountsTheFilesOfEachModule():
    """#2895: the counter of setup.py becomes one line per module; errors and the wheel are shown"""
    progress = commands.BuildProgress()
    assert progress.Line('Building wheel for exudyn (pyproject.toml): started') is None
    assert 'exudynCPP:   1/134' in progress.Line('compile 001/134: ')
    assert 'exudynCPP:  13/134' in progress.Line('completed 013/134: CObject.cpp')
    assert 'exudynCPP:  13/134' in progress.Line('compile 012/134: '), 'a counter printed late does not go back'
    assert ', linking' in progress.Line('compile 134/134: ')
    assert 'exudynCPPfast:   1/134' in progress.Line('compile 001/134: ')
    assert 'error C2065' in progress.Line('src/x.cpp(3): error C2065: undeclared identifier')
    assert progress.Line('src/x.cpp(3): warning C4100: unreferenced parameter') is None
    assert 'Created wheel' in progress.Line('  Created wheel for exudyn: filename=exudyn-1.whl')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testTheQuietBuildShowsPipsConflictsAsANote():
    """#2901: pip's message on conflicting packages is a note with the conflicts it lists, not an error"""
    progress = commands.BuildProgress()
    note = progress.Line("ERROR: pip's dependency resolver does not currently take into account all the packages that are installed.")
    assert note.startswith('note') and 'not an error' in note
    assert 'sip 6.12.0 requires setuptools>=75.8.1' in progress.Line('sip 6.12.0 requires setuptools>=75.8.1, but you have setuptools 72.1.0 which is incompatible.')
    assert progress.Line('Building wheel for exudyn (pyproject.toml): started') is None
    assert 'exudynCPP:   1/134' in progress.Line('compile 001/134: ')


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testTheBuildTakesTheNewestCompleteWindowsSdk(onPlatform, monkeypatch, tmp_path):
    """the newest SDK without gdi32.lib is passed over for the newest complete one, a complete newest
    SDK changes nothing (#3059); --dry-run runs no vcvarsall.bat"""
    onPlatform('win32')
    monkeypatch.setenv('ProgramFiles(x86)', str(tmp_path))
    monkeypatch.delenv('DISTUTILS_USE_SDK', raising=False)
    kits = tmp_path / 'Windows Kits' / '10' / 'Lib'
    for (version, libraries) in [('10.0.22621.0', commands.windowsSdkLibraries),
                                 ('10.0.26100.0', ['kernel32.lib', 'User32.Lib'])]:
        directory = kits / version / 'um' / 'x64'
        directory.mkdir(parents=True)
        for library in libraries:
            (directory / library).write_text('')
    options = Options(dryRun=True)
    assert commands.WindowsSdkEnvironment(options) == {'DISTUTILS_USE_SDK': '1', 'MSSdk': '1'}

    for library in commands.windowsSdkLibraries:
        (kits / '10.0.26100.0' / 'um' / 'x64' / library.upper()).write_text('')
    assert commands.WindowsSdkEnvironment(options) == {}

    onPlatform('linux')
    assert commands.WindowsSdkEnvironment(options) == {}


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testMinimalBuildsInAScratchCopyAndReleaseRunsIt():
    """#4140: the minimal build failed to link and nothing noticed; 'exudev minimal' builds the minimal list
    in tmp/minimalBuild, without the fast module and without installing, and 'exudev release' runs it"""
    options = Options(env=None, verbose=False, dryRun=True, noConda=True)
    [copy, build, remove] = commands.Minimal(options)
    assert copy.action is not None and remove.action is not None
    assert build.cwd == commands.MinimalBuildDirectory() and build.argv[1:4] == ['-m', 'pip', 'wheel']
    assert build.env['EXUDYN_MINIMAL_CPP_FILES'] == '1' and build.env['EXUDYN_COMPILE_EXUDYN_FAST'] == '0'
    assert all(os.path.exists(os.path.join(repositoryRoot, name)) for name in commands.minimalBuildSources)
    assert all('install' not in step.label for step in [copy, build, remove])
    import inspect
    assert 'Minimal(' in inspect.getsource(commands.Release)


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def testGenerateWithNoCondaNamesTheRunningEnvironment():
    """#4150: generate --no-conda labelled its step with the generator environment, while it runs in the current one"""
    options = Options(env=None, verbose=False, dryRun=True, noConda=True, check=False, no_run=False, all_checks=False)
    [regenerate] = commands.Generate(options)
    assert regenerate.label == 'regenerate (' + os.path.basename(sys.prefix) + ')'
    assert regenerate.argv[0] == sys.executable


def testTheDriverReplacesWhatTheCodePageCannotEncode():
    """#4149: a linker message with a character the code page of a redirected output cannot encode stopped the driver"""
    import subprocess
    script = ('import sys, io, importlib.util; sys.stdout = io.TextIOWrapper(io.BytesIO(), encoding="cp1252"); '
              'sys.argv = ["exudev"]; spec = importlib.util.spec_from_file_location("exudevMain", '
              + repr(os.path.join(driverDirectory, '__main__.py')) + '); main = importlib.util.module_from_spec(spec); '
              'spec.loader.exec_module(main); main.Main(); print("aufgel" + chr(0xfffd) + "st"); sys.stdout.flush()')
    result = subprocess.run([sys.executable, '-c', script], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
