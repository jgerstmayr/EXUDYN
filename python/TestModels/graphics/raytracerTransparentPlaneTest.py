#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A large transparent plane in the raytracer, seen at a skew angle (#4026): the ray through the plane starts
#           off the surface on its far side, so that it does not hit the plane again within the round-off of the hit,
#           which gave dark pixels scattered over one of its triangles. A quad of 100 m x 100 m with alpha 0.85 and two
#           spheres, the view of the report; a pixel of the plane darker than all of its eight neighbours by more than
#           10 of 255 is counted; the spheres and the edges of the plane are left out. The result is the number of
#           these pixels, 0, plus the share of plane pixels in the image, rounded to two digits.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()

L0 = 100
plane = graphics.Quad([[0, -0.5*L0, 0], [L0, -0.5*L0, 0], [L0, 0.5*L0, 0], [0, 0.5*L0, 0]], color=[0.8, 0.8, 0.8, 0.85])
spheres = [graphics.Sphere(point=[x, 0, 0], radius=2, color=graphics.color.grey) for x in [0, L0]]
mbs.CreateGround(graphicsDataList=spheres + [plane])
mbs.Assemble()

SC.visualizationSettings.view0.window.renderWindowSize = [800, 600]
SC.visualizationSettings.general.useGradientBackground = False
SC.visualizationSettings.view0.window.showComputationInfo = False
SC.visualizationSettings.general.showSolverInformation = False
SC.visualizationSettings.view0.scene.drawWorldBasis = False
SC.visualizationSettings.raytracer.numberOfThreads = 1
SC.renderer.SetModelView(zoom=79.35, rotationVector=[0.1396263, -0.9250245, 0], centerPoint=[10.73828, 0.8265625, 0])

gray = SC.renderer.RedrawAndGetImage(True)[:, :, :3].astype(float).mean(axis=2)
background = gray[0, 0]
#the plane: pixels not of the background whose 5 x 5 neighbourhood is not of the background either (no edges)
onPlane = gray < background - 1
inner = onPlane.copy()
(h, w) = gray.shape
for dy in range(-2, 3):
    for dx in range(-2, 3):
        inner[2:h-2, 2:w-2] &= onPlane[2+dy:h-2+dy, 2+dx:w-2+dx]
inner[:2, :] = inner[-2:, :] = False
inner[:, :2] = inner[:, -2:] = False
planeGray = np.median(gray[inner])
inner &= np.abs(gray - planeGray) < 40 #not the spheres
#a pixel darker than all of its eight neighbours
darkest = np.ones_like(inner)
for (dy, dx) in [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]:
    darkest[1:h-1, 1:w-1] &= gray[1:h-1, 1:w-1] < gray[1+dy:h-1+dy, 1+dx:w-1+dx] - 10
nDark = int(np.sum(darkest & inner))
share = np.sum(inner)/(h*w)
exu.Print('raytracerTransparentPlaneTest: pixels of the plane', int(np.sum(inner)), ', gray', planeGray, ', dark pixels', nDark)

u = nDark + round(share, 2)
exu.Print('solution of raytracerTransparentPlaneTest=', u)
exu.sys['testResult'] = u

if not testIsActive: #the raytraced window in the view of the report
    SC.visualizationSettings.general.autoFitScene = False
    SC.visualizationSettings.view0.camera.useRaytracer = True
    SC.renderer.Start()
    SC.renderer.SetModelView(zoom=79.35, rotationVector=[0.1396263, -0.9250245, 0], centerPoint=[10.73828, 0.8265625, 0])
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()
