#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Performance test of the graphics data of many rigid bodies: 1000 bodies, each with a sphere of 512
#           triangles - the time of GetGraphicsData (the build of the graphics data and its conversion to numpy)
#           and, where an OpenGL context can be created, the time of a frame of the OpenGL renderer in a hidden window
#           with the bodies drawn as instances of their meshes (exudyn.special.renderer.useMeshInstances) and as
#           copies of their triangles. The result is a checksum of the triangles of GetGraphicsData, the same for
#           every run; the times are what is measured.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys
import time

import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.utilities import InertiaSphere

nBodies = 1000
nRepetitions = 5

def Median(function):
    """the median time of one call in seconds"""
    times = []
    for k in range(nRepetitions):
        start = time.perf_counter()
        function()
        times.append(time.perf_counter() - start)
    return float(np.median(times))

def AddRun(name, timeSeconds, result):
    """a run into the list of the performance runner, if there is one"""
    timings = exu.sys.get('testTimings', None)
    if timings is not None:
        timings.append({'name': 'perfGraphicsRigidBodies:' + name, 'time': timeSeconds, 'result': result, 'timers': {}})

exu.special.userInterface.hiddenRenderWindow = True
SC = exu.SystemContainer()
mbs = SC.AddSystem()
sphere = graphics.SpheresToTriangleList(graphics.Sphere(radius=0.05, nTiles=16, color=graphics.color.red))
for i in range(nBodies):
    mbs.CreateRigidBody(referencePosition=[0.1*(i % 50), 0.1*(i//50), 0], inertia=InertiaSphere(1, 0.05),
                        graphicsDataList=[sphere])
mbs.Assemble()
vs = SC.visualizationSettings
vs.view0.window.renderWindowSize = [640, 480]
vs.view0.window.showComputationInfo = False
vs.general.showHelpOnStartup = 0
vs.exportImages.saveImageTimeOut = 500       #the renderer is polled every millisecond for the frame
vs.general.graphicsUpdateInterval = 0.001

data = SC.renderer.GetGraphicsData()
points = data['triangles']['points']
#the checksum: the coordinates of the triangles rounded to 0.1 um, summed exactly as integers, per triangle
result = int(np.sum(np.round(points.astype(np.float64)*1e7).astype(np.int64)))/(1e7*len(points))
exu.Print(nBodies, 'rigid bodies,', len(points), 'triangles')

timeData = Median(lambda: SC.renderer.GetGraphicsData())
exu.Print('GetGraphicsData: %.1f ms' % (1000*timeData))
AddRun('getGraphicsData-n%d' % nBodies, timeData, result)

#the frame of the OpenGL renderer, in a hidden window; not where no window can be opened at all (GLFW would end the
#process without a display on Linux) and not where the renderer cannot start
noDisplay = sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
if not noDisplay:
    useMeshInstances = exu.special.renderer.useMeshInstances
    for (name, useInstances) in [('instances', True), ('copies', False)]:
        exu.special.renderer.useMeshInstances = useInstances
        if SC.renderer.Start():
            SC.renderer.RedrawAndGetImage()   #the first frame compiles the display lists
            timeFrame = Median(lambda: SC.renderer.RedrawAndGetImage())
            SC.renderer.Stop()
            exu.Print('OpenGL frame, %s: %.1f ms' % (name, 1000*timeFrame))
            AddRun('openGLframe-%s-n%d' % (name, nBodies), timeFrame, result)
        else:
            exu.Print('OpenGL frame, %s: the renderer did not start' % name)
    exu.special.renderer.useMeshInstances = useMeshInstances
else:
    exu.Print('OpenGL frame: no display')

exu.Print('solution of perfGraphicsRigidBodies=', result)
exu.sys['testResult'] = result
