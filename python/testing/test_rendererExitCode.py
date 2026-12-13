#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  A script that ends with the render window open - without SC.renderer.Stop(), by an uncaught Exudyn error,
#           by sys.exit - ends the process with the exit code of Python (#4094). The render thread left joinable
#           aborted the process at its exit (0xC0000409, 127 in a bash), so a caller could not tell a correct end from
#           a failure. Each case runs in a process of its own. Under pytest the window is suppressed, so this checks
#           the exit codes of the scripts; the render thread itself needs a window: run this file directly, it runs
#           the same scripts with a render window (each open for 0.3 s) and prints the exit codes.
#
# Usage:    pytest python/testing/test_rendererExitCode.py
#           python python/testing/test_rendererExitCode.py      (with render windows)
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import subprocess
import sys

import pytest

script = r'''
import sys
import exudyn as exu
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1)
mbs.Assemble()
SC.renderer.Start()
SC.renderer.DoIdleTasks(waitSeconds=0.3)
ending = sys.argv[1]
if ending == 'error':
    mbs.GetObject(99) #an uncaught exudyn.ExudynError
elif ending == 'exit':
    sys.exit(3)
'''

#the way the script ends and the exit code of the process
cases = [('end', 0), ('error', 1), ('exit', 3)]


def RunScript(ending, environment):
    environment = dict(environment)
    environment.pop('PYTHONPATH', None)
    return subprocess.run([sys.executable, '-c', script, ending], env=environment, capture_output=True, text=True,
                          timeout=120)


@pytest.mark.parametrize('ending,exitCode', cases)
def testTheExitCodeOfAScriptWithTheRendererStarted(ending, exitCode, tmp_path):
    result = RunScript(ending, dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1', EXUDYN_OUTPUTDIRECTORY=str(tmp_path)))
    assert result.returncode == exitCode, (hex(result.returncode & 0xffffffff), result.stdout + result.stderr)


if __name__ == '__main__': #with render windows: the render thread runs when the script ends
    environment = dict(os.environ)
    environment.pop('EXUDYN_SUPPRESS_UI_WINDOW_OPEN', None)
    for ending, exitCode in cases:
        result = RunScript(ending, environment)
        print(ending + ': exit code', hex(result.returncode & 0xffffffff), '(expected ' + str(exitCode) + ')',
              'ok' if result.returncode == exitCode else 'FAILED')
