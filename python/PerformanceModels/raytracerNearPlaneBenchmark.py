#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Benchmark of the raytracer with a camera right next to dense meshes before its near plane, run by hand (not
#           part of the performance tests, whose results must agree on every platform): a perspective view, the eye
#           2.5 from the center as a camera on a robot hand, its near plane 0.5 from the eye (camera.nearFarPlaneOffset),
#           four tori of 256 x 64 tiles between the eye and the near plane, and a floor with boxes and a post behind.
#           The meshes before the near plane are not in the image; the time shows whether each camera ray still tests
#           their triangles. The scene is rendered several times with and without the dense meshes; the best time and
#           an MD5 of the image (the upper 90 %, without the version text) are printed, and whether both images agree.
#           Arguments: --repeat N the number of images per configuration (default 3).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys
import time
import hashlib
import numpy as np

import exudyn as exu
import exudyn.graphics as graphics
from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixZ, RotationMatrix2RotationVector

rotation = RotationMatrixX(-1.0) @ RotationMatrixZ(-0.6)  #the view: rotation @ (a point) in the frame of the eye
cameraDistance = 2.5                                       #the eye at rotation.T @ [0, 0, cameraDistance]
nearPlane = 0.5

def Scene(withDenseMeshes):
    """the system container of the scene, with or without the dense meshes before the near plane"""
    g = [graphics.CheckerBoard(point=[0, 0, 0], size=8, nTiles=16),
         graphics.Brick(centerPoint=[-0.8, -0.6, 0.3], size=[0.6, 0.6, 0.6], color=graphics.color.red),
         graphics.Brick(centerPoint=[0.7, 0.4, 0.2], size=[0.4, 0.8, 0.4], color=graphics.color.steelblue),
         graphics.Cylinder(pAxis=[0, -2, 0], vAxis=[0, 0, 3], radius=0.05, color=graphics.color.grey, nTiles=24)]
    if withDenseMeshes: #inside the box of the scene, so that the size of the scene and the view are the same
        camera = rotation.T @ np.array([0, 0, cameraDistance])
        right, up, back = rotation[0], rotation[1], rotation[2]
        for (dx, dy) in [(-0.06, -0.045), (0.06, -0.045), (-0.06, 0.045), (0.06, 0.045)]:
            point = camera - 0.25 * back + dx * right + dy * up
            g += [graphics.Torus(point=list(point), axis=list(back), radiusMajor=0.04, radiusMinor=0.015,
                                color=graphics.color.orange, nTilesMajor=256, nTilesMinor=64)]
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=g)
    mbs.Assemble()
    vs = SC.visualizationSettings
    vs.view0.window.renderWindowSize = [640, 480]
    vs.general.useMultiThreadedRendering = False
    vs.general.autoFitScene = False
    vs.view0.scene.drawCoordinateSystem = 0
    vs.view0.window.showComputationInfo = False
    vs.openGL.light0.position = [0.4, 0.4, 1, 0]
    vs.openGL.light0.shadow = 0.
    vs.raytracer.numberOfThreads = 0
    vs.raytracer.maxReflectionDepth = 0
    vs.raytracer.maxTransparencyDepth = 0
    vs.raytracer.verbose = 0
    vs.view0.camera.perspective = 0.5
    vs.view0.camera.nearFarPlaneOffset = [nearPlane - cameraDistance, 30, 1] #from the plane of the center point
    SC.renderer.SetModelView(zoom=cameraDistance * vs.view0.camera.perspective,
                             rotationVector=list(RotationMatrix2RotationVector(rotation)), centerPoint=[0, 0, 0])
    return SC

def Render(SC, repeat):
    """the best time of repeat images and the last image"""
    best = 1e9
    for i in range(repeat):
        start = time.perf_counter()
        image = SC.renderer.RedrawAndGetImage(True)
        best = min(best, time.perf_counter() - start)
    return best, image

if __name__ == '__main__':
    arguments = sys.argv[1:]
    repeat = int(arguments[arguments.index('--repeat') + 1]) if '--repeat' in arguments else 3
    images = {}
    print('%-28s %9s  %s' % ('configuration', 'time[s]', 'MD5 of the image'))
    for (name, dense) in [('without the dense meshes', False), ('dense meshes before the near', True)]:
        timeBest, image = Render(Scene(dense), repeat)
        rows = int(0.9 * image.shape[0]) #without the version text at the bottom, which changes with every version
        images[name] = image[:rows]
        print('%-28s %9.4f  %s' % (name, timeBest, hashlib.md5(np.ascontiguousarray(image[:rows]).tobytes()).hexdigest()), flush=True)
    (a, b) = images.values()
    print('the images agree' if np.array_equal(a, b) else 'THE IMAGES DIFFER: %d pixels' % int((a != b).any(axis=2).sum()))
