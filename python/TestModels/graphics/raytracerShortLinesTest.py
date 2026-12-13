#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Polylines in the raytracer drawn without gaps (#4091): a circle of 4000 segments, each about 0.1 pixel long,
#           as a trajectory traced by a graphics user function has them, and a circle of 100 segments of about 3.8
#           pixels. Both are drawn with the raytracer without a window. The pixels of a circle that touch, also across
#           a corner, form one group; the result is the number of these groups of both circles, 1+1, plus the number of
#           sectors of 4 degrees around the center holding a pixel of the circle, 90+90.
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
from exudyn.cMath import sin, cos, atan2, pi

testIsActive = exu.sys.get('testIsActive', False)

def CircleImage(nSegments):
    """the image of a circle of nSegments segments, radius 0.6 in a view of height 2 (60 pixels in 200 x 200)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    phi = np.linspace(0, 2*pi, nSegments + 1)
    points = [[0.6*cos(p), 0.6*sin(p), 0] for p in phi]
    mbs.CreateGround(graphicsDataList=[graphics.Lines(points, color=graphics.color.red)])
    mbs.Assemble()

    SC.visualizationSettings.view0.window.renderWindowSize = [200, 200]
    SC.visualizationSettings.general.useGradientBackground = False
    SC.visualizationSettings.view0.window.showComputationInfo = False
    SC.visualizationSettings.general.showSolverInformation = False
    SC.visualizationSettings.view0.scene.drawWorldBasis = False
    SC.visualizationSettings.view0.scene.drawCoordinateSystem = False
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.markers.show = False
    SC.visualizationSettings.raytracer.numberOfThreads = 1
    SC.renderer.SetModelView(zoom=1, rotationVector=[0, 0, 0], centerPoint=[0, 0, 0])
    return SC.renderer.RedrawAndGetImage(True)[:, :, :3].astype(float)

def Groups(pixels):
    """the number of groups of pixels that touch, also across a corner"""
    remaining = set(pixels)
    nGroups = 0
    while remaining:
        nGroups += 1
        stack = [remaining.pop()]
        while stack:
            (y, x) = stack.pop()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if (y + dy, x + dx) in remaining:
                        remaining.remove((y + dy, x + dx))
                        stack.append((y + dy, x + dx))
    return nGroups

def Evaluate(image, nSectors=90):
    """the number of pixels of the red line, of their groups, and of the sectors around the image center holding one"""
    red = (image[:, :, 0] > 150) & (image[:, :, 1] < 100) & (image[:, :, 2] < 100)
    (iy, ix) = np.nonzero(red)
    (h, w) = red.shape
    angles = np.array([atan2(y - 0.5*(h - 1), x - 0.5*(w - 1)) for (y, x) in zip(iy, ix)])
    sectors = np.unique(np.floor((angles + pi)/(2*pi)*nSectors).astype(int) % nSectors)
    return len(ix), Groups(list(zip(iy.tolist(), ix.tolist()))), len(sectors)

u = 0
for nSegments in [4000, 100]:
    (nPixels, nGroups, nSectors) = Evaluate(CircleImage(nSegments))
    exu.Print('raytracerShortLinesTest: circle of', nSegments, 'segments:', nPixels, 'pixels in', nGroups, 'groups and',
              nSectors, 'sectors')
    u += nGroups + nSectors

exu.Print('solution of raytracerShortLinesTest=', u)
exu.sys['testResult'] = u
