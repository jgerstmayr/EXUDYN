#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The handshake between the render thread and the main thread for a graphicsDataUserFunction: the render
#           thread builds the graphics data, and the Python user functions of the build are evaluated by the main
#           thread, which the render thread waits for. The wait ends when the main thread has served the request,
#           so a simulation with the multi-threaded renderer builds once per frame: the user function is called
#           about as often as frames are drawn. A wait in steps of a sleep rounded to the timer tick of the
#           platform (15.6 ms on Windows) and halved the rate (#4208).
#
#           The renderer runs in a hidden window (exudyn.special.userInterface.hiddenRenderWindow) in a process of
#           its own, as test_rendererImages.py does; where no OpenGL context can be created the test is skipped.
#           The bound is loose - the calls must reach three quarters of the frames - so that a loaded machine,
#           which slows the frames and the calls alike, passes.
#
# Usage:    pytest python/testing/test_rendererUserFunctionHandshake.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-14
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import subprocess
import sys

import pytest

#the script of the child process: prints the calls of the user function and the frames of a simulation of 2 s
script = r'''
import time
import exudyn as exu
from exudyn.itemInterface import ObjectGround, VObjectGround
import exudyn.graphics as graphics
from exudyn.utilities import InertiaSphere
exu.special.userInterface.hiddenRenderWindow = True

SC = exu.SystemContainer()
mbs = SC.AddSystem()
calls = [0]
def UF(mbs, itemNumber):
    calls[0] += 1
    return []
mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=[graphics.CheckerBoard(size=4)],
                                                       graphicsDataUserFunction=UF)))
mbs.CreateRigidBody(referencePosition=[0, 0, 1], inertia=InertiaSphere(1, 0.1), gravity=[0, 0, -9.81],
                    graphicsDataList=[graphics.Sphere(radius=0.1, nTiles=8)])
mbs.Assemble()

vs = SC.visualizationSettings
vs.general.graphicsUpdateInterval = 1e-4
vs.general.useMultiThreadedRendering = True
vs.general.showSolverInformation = False
vs.general.showHelpOnStartup = 0
ss = exu.SimulationSettings()
tEnd = 2.
ss.timeIntegration.numberOfSteps = int(tEnd / 0.002)
ss.timeIntegration.endTime = tEnd
ss.timeIntegration.realtime.active = True
ss.timeIntegration.verboseMode = 0
ss.solution.file.write = False
if not SC.renderer.Start():
    print('NO_OPENGL_CONTEXT')
    raise SystemExit(0)
mbs.SolveDynamic(ss)
frames = SC.renderer.GetRenderCount()
SC.renderer.Stop()
print('RESULT calls={} frames={}'.format(calls[0], frames))
'''


def RunChild(outputDirectory):
    """(calls, frames) of the child process, or None if no OpenGL context could be created; with the output"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1', EXUDYN_OUTPUTDIRECTORY=outputDirectory)
    environment.pop('PYTHONPATH', None)
    result = subprocess.run([sys.executable, '-c', script], env=environment, capture_output=True, text=True,
                            timeout=120)
    output = result.stdout + result.stderr
    if 'NO_OPENGL_CONTEXT' in output or (result.returncode != 0 and ('glfw' in output.lower()
                                                                     or 'OpenGL renderer failed' in output)):
        return None, output
    assert result.returncode == 0 and 'RESULT' in output, output
    line = [line for line in output.splitlines() if line.startswith('RESULT')][0]
    values = dict(part.split('=') for part in line.split()[1:])
    return (int(values['calls']), int(values['frames'])), output


def NoDisplay():
    """True where GLFW cannot open a window at all"""
    return sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
def testAGraphicsUserFunctionIsServedOncePerFrame(tmp_path):
    (counts, output) = RunChild(str(tmp_path))
    if counts is None:
        pytest.skip('no OpenGL context could be created:\n' + output[-2000:])
    (calls, frames) = counts
    assert frames >= 20, 'too few frames in 2 s: ' + str(counts)
    assert calls >= 0.75 * frames, 'the user function was called for a fraction of the frames (calls, frames): ' + str(counts)
