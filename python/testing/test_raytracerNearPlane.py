#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The near plane of the raytracer: dense meshes between the eye and the near plane are not in the image, which
#           is the image of the scene without them, and they are in the image with a near plane in front of them. The
#           scene is the one of PerformanceModels/raytracerNearPlaneBenchmark.py, which measures the time: the camera
#           rays skip the cells of the grid before the near plane.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-16
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import importlib.util
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graphicsRegression                                                   # noqa: E402

benchmarkFile = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'PerformanceModels',
                             'raytracerNearPlaneBenchmark.py')


def Benchmark():
    """the module of the benchmark, whose Scene() is the scene of this test"""
    specification = importlib.util.spec_from_file_location('raytracerNearPlaneBenchmark', benchmarkFile)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def Image(SC):
    """the raytraced image without a window, at a third of the size of the benchmark, without the version text"""
    SC.visualizationSettings.view0.window.renderWindowSize = [320, 240]
    image = SC.renderer.RedrawAndGetImage(True)
    return image[:int(0.9 * image.shape[0])]


def testDenseMeshesBeforeTheNearPlaneAreNotInTheImage():
    benchmark = Benchmark()
    withoutMeshes = Image(benchmark.Scene(False))
    SC = benchmark.Scene(True)
    withMeshes = Image(SC)
    differences = graphicsRegression.ImageDifferences('the meshes before the near plane', withoutMeshes, withMeshes)
    assert differences == [], '\n'.join(differences)
    #with the near plane close to the eye the meshes are in the image: they lie in the view
    SC.visualizationSettings.view0.camera.nearFarPlaneOffset = [0.01 - benchmark.cameraDistance, 30, 1]
    nearImage = Image(SC)
    assert np.abs(nearImage.astype(int) - withoutMeshes.astype(int)).max(axis=2).astype(bool).mean() > 0.2
