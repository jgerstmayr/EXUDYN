#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  An error in a graphicsDataUserFunction reaches the script when the graphics are built without a window
#           (#4092): SC.renderer.RedrawAndGetImage(useRaytracer=True) and SC.renderer.GetGraphicsData raise an
#           exudyn.ModelError, with the error of the user function as its cause, at every call; the call returns, and
#           once the user function works, the image shows its graphics. A watchdog ends the process if a call does
#           not return within 60 s. The result is the number of the errors caught, 3+3, plus 1 for the image. Run
#           alone, the image is taken again while the render window runs, without waiting for the render thread.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
import numpy as np
import faulthandler
import io

testIsActive = exu.sys.get('testIsActive', False)

stopRendererFlagStored = exu.special.exceptions.stopRendererFlag #an error in a user function sets it; restored at the end

SC = exu.SystemContainer()
mbs = SC.AddSystem()

raiseError = [True]
def UFgraphics(mbs, itemNumber):
    if raiseError[0]:
        raise ValueError('the graphics user function fails')
    return [graphics.Brick(size=[1, 1, 1], color=graphics.color.red)]

mbs.CreateGround(graphicsDataUserFunction=UFgraphics)
mbs.Assemble()

SC.visualizationSettings.view0.window.renderWindowSize = [80, 60]
SC.visualizationSettings.general.useGradientBackground = False
SC.visualizationSettings.view0.window.showComputationInfo = False
SC.visualizationSettings.view0.scene.drawWorldBasis = False
SC.visualizationSettings.raytracer.numberOfThreads = 1

try: #a call that hangs ends the process instead of the test suite waiting
    faulthandler.dump_traceback_later(60, exit=True)
except (io.UnsupportedOperation, AttributeError): #no watchdog where stderr has no file descriptor (Spyder, Jupyter)
    pass
caught = 0
for function in [lambda: SC.renderer.RedrawAndGetImage(useRaytracer=True), SC.renderer.GetGraphicsData]:
    for k in range(3):
        try:
            function()
        except exu.ModelError as e:
            if isinstance(e.__cause__, ValueError) and 'the graphics user function fails' in str(e.__cause__):
                caught += 1
            else:
                exu.Print('raytracerUserFunctionErrorTest: another cause:', repr(e.__cause__))

raiseError[0] = False
SC.renderer.SetModelView(zoom=1, rotationVector=[0.3, 0.5, 0], centerPoint=[0, 0, 0])
image = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)
faulthandler.cancel_dump_traceback_later()
redPixels = int(np.sum((image[:, :, 0] > 100) & (image[:, :, 1] < 60) & (image[:, :, 2] < 60)))
exu.Print('raytracerUserFunctionErrorTest: errors caught', caught, ', red pixels of the brick', redPixels)

#run alone: the same image while the render window runs (multi-threaded), drawn by the calling thread without waiting
#for itself (#4109): the brick and no timeout warning
if not testIsActive:
    import time
    SC.renderer.Start()
    windowOpen = SC.renderer.IsActive() #not with EXUDYN_SUPPRESS_UI_WINDOW_OPEN
    SC.renderer.DoIdleTasks(waitSeconds=0.5)
    timeImage = time.time()
    imageWindow = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)
    timeImage = time.time() - timeImage
    SC.renderer.Stop()
    if windowOpen:
        redPixelsWindow = int(np.sum((imageWindow[:, :, 0] > 100) & (imageWindow[:, :, 1] < 60) & (imageWindow[:, :, 2] < 60)))
        exu.Print('raytracerUserFunctionErrorTest: with the render window: red pixels', redPixelsWindow, ', time', round(timeImage, 3), 's (no wait of 0.2 s)')

exu.special.exceptions.stopRendererFlag = stopRendererFlagStored

u = caught + int(redPixels > 500)
exu.Print('solution of raytracerUserFunctionErrorTest=', u)
exu.sys['testResult'] = u
