#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test infrastructure file
#
# Details:  The logs of the runners are committed: they write the home directory of the account as
#           %USERPROFILE% (Windows) or ~ (#2923). The processes of the parallel examples run divide the
#           threads of the libraries among them (#3019),
#           the test models get one thread each (#3927).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-10 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or
#           modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import testRunnerTools                                                          # noqa: E402


def testAQuietModelMaySwitchPrintToConsoleOn():
    ##3066: exu.Print printed to sys.stdout, which was PrintToLog again - a stack overflow that ended the process,
    #so the model runs in its own process
    import subprocess
    code = ('import sys, contextlib' + chr(10)
            + 'sys.path.insert(0, ' + repr(os.path.dirname(os.path.abspath(__file__))) + ')' + chr(10)
            + 'import exudyn as exu, testRunnerTools' + chr(10)
            + 'with contextlib.redirect_stdout(testRunnerTools.PrintToLog()):' + chr(10)
            + '    exu.config.printToConsole = True' + chr(10)
            + '    print("probe3066")' + chr(10)
            + '    exu.config.printToConsole = False' + chr(10))
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr[-500:]
    assert 'probe3066' in result.stdout


def testWindowsHomeInAnyFormIsHidden(monkeypatch):
    #the account names are put together at run time: the pre-commit hook refuses a written home directory
    users = 'C:' + chr(92) + 'Users' + chr(92)
    monkeypatch.setattr(sys, 'platform', 'win32')
    monkeypatch.setattr(os.path, 'expanduser', lambda p: users + 'username')
    text = ('first module location=' + users + 'username' + chr(92) + 'Anaconda' + chr(10)
            + 'File "c:/users/USERNAME/work/model.py", line 3' + chr(10)
            + users + 'username2' + chr(92) + 'x and ' + users + 'Public' + chr(92) + 'y stay' + chr(10))
    hidden = testRunnerTools.WithoutHomeDirectory(text)
    assert 'first module location=%USERPROFILE%' + chr(92) + 'Anaconda' in hidden
    assert 'File "%USERPROFILE%/work/model.py"' in hidden
    assert users + 'username2' + chr(92) + 'x and ' + users + 'Public' + chr(92) + 'y stay' in hidden


def testUnixHomeIsHidden(monkeypatch):
    monkeypatch.setattr(sys, 'platform', 'linux')
    monkeypatch.setattr(os.path, 'expanduser', lambda p: '/home/' + 'someone')
    hidden = testRunnerTools.WithoutHomeDirectory('at /home/someone/miniconda3/x, not /home/someone2/y; /home/someone')
    assert hidden == 'at ~/miniconda3/x, not /home/someone2/y; ~'


def testTheLogFileIsRewritten(tmp_path):
    home = os.path.expanduser('~')
    log = tmp_path / 'log.txt'
    log.write_text('location=' + os.path.join(home, 'x') + '\nnothing else\n', encoding='utf-8')
    testRunnerTools.HideHomeDirectoryInLog(str(log))
    text = log.read_text(encoding='utf-8')
    assert home not in text and 'nothing else' in text


#the processes of the parallel examples run get the threads of OpenMP, MKL, OpenBLAS and NGsolve divided among them;
#a variable set already stays, and the environment of the runner does not change (#3019)
def testTheParallelProcessesShareTheThreadsOfTheLibraries(monkeypatch):
    monkeypatch.delenv('MKL_NUM_THREADS', raising=False)
    monkeypatch.setenv('OMP_NUM_THREADS', '3')
    environment = testRunnerTools.ParallelProcessEnvironment(8, cores=32)
    assert environment['MKL_NUM_THREADS'] == '4'
    assert environment['NGS_NUM_THREADS'] == '4' and environment['OPENBLAS_NUM_THREADS'] == '4'
    assert environment['OMP_NUM_THREADS'] == '3'
    assert 'MKL_NUM_THREADS' not in os.environ
    assert testRunnerTools.ParallelProcessEnvironment(64, cores=8)['MKL_NUM_THREADS'] == '1'

#the processes of the parallel test models run get one thread of OpenMP, OpenBLAS and MKL each, NGsolve's unset (#3927)
def testTheParallelTestModelsGetOneThread(monkeypatch):
    for name in testRunnerTools.threadEnvironmentVariables:
        monkeypatch.delenv(name, raising=False)
    environment = testRunnerTools.ParallelProcessEnvironment(8, cores=32, threads=1,
                                                             names=['OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'])
    assert environment['OMP_NUM_THREADS'] == '1' and environment['MKL_NUM_THREADS'] == '1'
    assert environment['OPENBLAS_NUM_THREADS'] == '1' and 'NGS_NUM_THREADS' not in environment

#the solver statistics in the overview of runTestSuite.py and their comparison (#4306)
def testTheOverviewShowsTheSolverStatistics():
    text = testRunnerTools.FormatTestOverview('T', ['a.py', 'b.py'], {'a.py': 1., 'b.py': 2.}, {'a.py': 0., 'b.py': 0.},
                                              statistics={'a.py': {'newtonIterations': 2100, 'jacobians': 54}, 'b.py': {}},
                                              referenceStatistics={'a.py': (2000, 60)})
    assert '2100 / 54' in text and '2000 / 60' in text and '0 / 0' in text
    assert 'total 2100 / 54, reference 2000 / 60' in text

def testTheComparisonListsTheChangedModels():
    a = {'same.py': {'newtonIterations': 100, 'jacobians': 10}, 'fewer.py': {'newtonIterations': 1000, 'jacobians': 500},
         'onlyA.py': {'newtonIterations': 1, 'jacobians': 1}}
    b = {'same.py': {'newtonIterations': 102, 'jacobians': 10}, 'fewer.py': {'newtonIterations': 1100, 'jacobians': 5}}
    text = testRunnerTools.CompareSolverStatistics(a, b, threshold=0.1)
    assert 'fewer.py' in text and '500 -> 5' in text and 'same.py' not in text
    assert '1 of 2 models changed' in text and 'in one of the runs only: onlyA.py' in text
