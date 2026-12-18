#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The raytracer without a window, a perspective view: (a) the first image, made with the view of the
#           settings (initialModelRotation, initialCenterPoint, initialZoom) and neither renderer.Start() nor
#           SetModelView, computes the size of the scene for its clipping planes (#4273): a ground of 100 m and a
#           pillar, the ground reaches up to the horizon behind the pillar and does not end at the near scene size;
#           (b) a close view, the pillar right in front of the camera and behind the contour legend: the color boxes
#           of the legend are drawn in front of it (#4272), with the colors of the image of (a). The result counts
#           the checks passed.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-18
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
groundColor = [0.3, 0.5, 0.2, 1]
ground = graphics.Quad([[-50, -50, 0], [50, -50, 0], [50, 50, 0], [-50, 50, 0]], color=groundColor)
pillar = graphics.Brick(centerPoint=[0, 0, 1], size=[0.4, 0.4, 2], color=graphics.color.grey)
mbs.CreateGround(graphicsDataList=[ground, pillar])
mbs.CreateMassPoint(referencePosition=[0, 0, 1], mass=1, gravity=[0, 0, 0], #the body of the contour
                    graphicsDataList=[graphics.Sphere(radius=0.3, color=graphics.color.red)])
mbs.Assemble()

v = SC.visualizationSettings
(width, height) = (600, 450)
v.general.autoFitScene = False
v.view0.window.renderWindowSize = [width, height]
v.view0.scene.drawWorldBasis = False
v.contour.outputVariable = exu.OutputVariableType.Position
v.contour.outputVariableComponent = 2
v.view0.camera.perspective = 0.4
R = RotationMatrixX(-0.42*np.pi) @ RotationMatrixZ(-0.3*np.pi) #from aside and a little above
v.openGL.advanced.initialModelRotation = R.T.tolist()
v.openGL.advanced.initialCenterPoint = (R @ [0, 0, 1]).tolist() #in the coordinates of the view
v.openGL.advanced.initialZoom = 1.5

passed = 0
def Check(condition, message):
    global passed
    if condition:
        passed += 1
    else:
        exu.Print('raytracerOverlayInFrontTest: FAILED:', message)

#(a) the view of the settings: the ground up to the horizon, which lies above the middle of the image
image = SC.renderer.RedrawAndGetImage(useRaytracer=True)[:, :, :3].astype(int)
isGround = np.all(np.abs(image - 255*np.array(groundColor[0:3])) < 40, axis=2)
column = int(0.85*width) #right of the pillar
groundRows = np.nonzero(isGround[:, column])[0]
horizon = groundRows[0] if len(groundRows) else height
exu.Print('the ground from row', horizon, 'on, of', height)
Check(horizon < 0.4*height, 'the ground clipped at the near scene size')

#(b) the pillar in front of the camera fills the image; the legend boxes keep their colors
legend = image[0:int(0.9*height), 2:22] #the color boxes at the left, below the texts
boxes = np.max(legend, axis=2) - np.min(legend, axis=2) > 120 #the saturated colors of the boxes
SC.renderer.SetModelView(0.25, RotationMatrix2RotationVector(R), (R @ [0, 0, 1]).tolist())
closeImage = SC.renderer.RedrawAndGetImage(useRaytracer=True)[:, :, :3].astype(int)
closeLegend = closeImage[0:int(0.9*height), 2:22]
middle = closeImage[height//2, width//2]
exu.Print('pixels of the legend boxes:', int(np.sum(boxes)), ', of them unchanged in the close view:',
          int(np.sum(np.all(closeLegend[boxes] == legend[boxes], axis=1))), '; middle of the close view', middle)
Check(np.sum(boxes) > 100, 'the legend boxes in the first image')
Check(np.all(closeLegend[boxes] == legend[boxes]), 'the legend boxes hidden by the pillar')
Check(np.max(middle) - np.min(middle) < 20 and np.max(middle) < 150, 'the grey pillar in the middle of the close view')

exu.Print('solution of raytracerOverlayInFrontTest=', passed)
exu.sys['testResult'] = passed
