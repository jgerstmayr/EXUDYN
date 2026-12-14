#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  An error in the drawing of an item that is drawn in the main thread - here a load whose user function is
#           evaluated for the drawing - is not dropped: where the graphics are built without a window,
#           SC.renderer.GetGraphicsData and SC.renderer.RedrawAndGetImage(useRaytracer=True) raise it, at every call;
#           with a render window the load is not drawn and the error is shown once, as a warning
#           'renderer.drawingError', not in every frame. Once the user function works, the load is drawn again. Run
#           alone, the render window is open for 1 s with the failing load. The result is the number of the errors
#           caught, 3+3, plus 1 for the drawn load.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface
import faulthandler
import io
testIsActive = exu.sys.get('testIsActive', False) #run alone: the render window is open for 1 s

SC = exu.SystemContainer()
mbs = SC.AddSystem()

raiseError = [True]
def UFload(mbs, t, loadVector):
    if raiseError[0]:
        raise ValueError('the load user function fails')
    return loadVector

oMass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1)
mMass = mbs.AddMarker(MarkerNodePosition(nodeNumber=mbs.GetObject(oMass)['nodeNumber']))
lForce = mbs.AddLoad(LoadForceVector(markerNumber=mMass, loadVector=[0, -10, 0], loadVectorUserFunction=UFload))
mbs.Assemble()

#without a window the error reaches the caller, at every call
try: #a call that hangs ends the process instead of the test suite waiting
    faulthandler.dump_traceback_later(60, exit=True)
except (io.UnsupportedOperation, AttributeError): #no watchdog where stderr has no file descriptor (Spyder, Jupyter)
    pass
caught = 0
for function in [SC.renderer.GetGraphicsData, lambda: SC.renderer.RedrawAndGetImage(useRaytracer=True)]:
    for k in range(3):
        try:
            function()
        except Exception as e:
            if 'the load user function fails' in str(e) or 'the load user function fails' in str(e.__cause__):
                caught += 1
            else:
                exu.Print('drawingErrorMainThreadTest: another error:', repr(e))
faulthandler.cancel_dump_traceback_later()

#with a render window: the load is not drawn and the error is shown once
shownBefore = exu.diagnostics.warnings.counts.get('renderer.drawingError', 0)
if not testIsActive:
    SC.renderer.Start()
    windowOpen = SC.renderer.IsActive() #not with EXUDYN_SUPPRESS_UI_WINDOW_OPEN
    SC.renderer.DoIdleTasks(waitSeconds=1)
    SC.renderer.Stop()
    if windowOpen:
        shown = exu.diagnostics.warnings.counts.get('renderer.drawingError', 0) - shownBefore
        exu.Print('drawingErrorMainThreadTest: the error shown', shown, 'time(s) (1 expected)')

#the user function works: the load is drawn
raiseError[0] = False
data = SC.renderer.GetGraphicsData()
loadLines = sum(1 for item in data['lines']['items'] if item[1] == int(exu.ItemType.Load) and item[2] == int(lForce))
exu.Print('drawingErrorMainThreadTest: errors caught', caught, ', lines of the load', loadLines)

u = caught + int(loadLines > 0)
exu.Print('solution of drawingErrorMainThreadTest=', u)
exu.sys['testResult'] = u
