#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The transparent faces of the modern renderer, sorted on the graphics card (Direct3D 11, Metal:
#           exudyn.special.renderer.sortOnGpu) and on the CPU (OpenGL, and every backend with sortOnGpu = False).
#           Three overlapping transparent quads of different colors at different depths, unlit on a white
#           background, created in both orders: every region of one, two or three quads has the color of the
#           blending from back to front computed here, in both orders and on both paths. A transparent brick (an
#           instance of a mesh), a transparent sphere and a transparent quad of a graphics user function (the
#           triangles of the frame) beside them; the image sorted on the graphics card against the image sorted on
#           the CPU by the metric of graphicsRegression.py, and the number of triangles sorted on the graphics card
#           (exudyn.special.renderer.numberOfGpuSortedTriangles) where the backend has compute shaders.
#
#           The images come from a process of its own, as in test_rendererImages.py, which also has the switches
#           EXUDYN_TEST_SOFTWARE_DEVICE and EXUDYN_TEST_RENDERERS (here: skipped unless 'modern' is selected).
#
# Usage:    pytest python/testing/test_rendererTransparency.py
#           python python/testing/test_rendererTransparency.py <folder>    (writes the images as PNGs)
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-16
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import itertools
import os
import subprocess
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graphicsRegression                                                   # noqa: E402
from exudyn.basicUtilities import CreateDirectoryForFile                    # noqa: E402
from test_rendererImages import NoDisplay, Renderers                        # noqa: E402

#the quads: color with alpha, the depth z, the center in x and y; side length 2
quads = [([1., 0., 0., 0.5], 0.0, -0.4, 0.0),
         ([0., 1., 0., 0.5], 0.1, 0.4, 0.3),
         ([0., 0., 1., 0.6], 0.2, 0.0, -0.4)]

#the script of the child process: argv[1] is the file the images are written to (numpy .npz), argv[2] the quads
script = r'''
import os
import sys
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics

exu.special.userInterface.hiddenRenderWindow = True
exu.special.renderer.useModern = True
exu.special.renderer.useSoftwareDevice = os.environ.get('EXUDYN_TEST_SOFTWARE_DEVICE', '0') == '1'
quads = eval(sys.argv[2])

def Quad(color, z, x, y):
    return graphics.Quad([[x-1, y-1, z], [x+1, y-1, z], [x+1, y+1, z], [x-1, y+1, z]], color=color)

images = {}
SC = exu.SystemContainer()
for order in ['backToFront', 'frontToBack']:
    SC.Reset()
    mbs = SC.AddSystem()
    graphicsQuads = [Quad(*q) for q in quads]
    if order == 'frontToBack':
        graphicsQuads.reverse()
    mbs.CreateGround(graphicsDataList=graphicsQuads)
    #beside them: a transparent brick (an instance of a mesh), a transparent sphere, a transparent quad of the frame
    mbs.CreateGround(referencePosition=[2.6, 0.8, 0], graphicsDataList=[graphics.Brick(size=[1, 1, 1], color=[1, 0.5, 0, 0.5])])
    mbs.CreateGround(graphicsDataList=[graphics.Sphere(point=[2.6, -0.9, 0.3], radius=0.6, color=[0, 0.6, 0.6, 0.5], nTiles=24)])
    def UFgraphics(mbs, itemNumber):
        return [graphics.Quad([[2.1, -1.4, 0.8], [3.1, -1.4, 0.8], [3.1, 1.4, 0.8], [2.1, 1.4, 0.8]], color=[0.5, 0, 1, 0.4])]
    mbs.CreateGround(graphicsDataUserFunction=UFgraphics)
    mbs.Assemble()

    vs = SC.visualizationSettings
    vs.general.useGradientBackground = False
    vs.general.backgroundColor = [1, 1, 1, 1]
    vs.openGL.advanced.enableLighting = False
    vs.view0.scene.showFaceEdges = False
    vs.openGL.multiSampling = 1
    vs.view0.scene.drawWorldBasis = False
    vs.view0.scene.drawCoordinateSystem = False
    vs.view0.window.showComputationInfo = False
    vs.general.showSolverInformation = False
    vs.general.showSolverTime = False
    vs.general.renderWindowString = ''
    vs.view0.window.renderWindowSize = [400, 240]
    vs.openGL.advanced.initialCenterPoint = [0.9, 0, 0]
    vs.openGL.advanced.initialZoom = 2.2
    vs.openGL.advanced.initialModelRotation = np.eye(3).tolist()

    SC.renderer.Start()
    for sortOnGpu in [True, False]:
        exu.special.renderer.sortOnGpu = sortOnGpu
        SC.renderer.RedrawAndGetImage()
        name = order + ('_gpu' if sortOnGpu else '_cpu')
        images[name] = SC.renderer.RedrawAndGetImage()
        images[name + '_sorted'] = np.array(exu.special.renderer.numberOfGpuSortedTriangles)
    SC.renderer.Stop()
exu.special.renderer.sortOnGpu = True
images['backend'] = np.array(exu.special.renderer.modernBackend)

np.savez(sys.argv[1], **images)
print('IMAGES_WRITTEN')
'''


def RenderImages(fileName):
    """the images from the child process as {name: array}, or None if no context could be created"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
                       EXUDYN_OUTPUTDIRECTORY=os.path.dirname(os.path.abspath(fileName)))
    environment.pop('PYTHONPATH', None)
    CreateDirectoryForFile(fileName)
    result = subprocess.run([sys.executable, '-c', script, fileName, repr(quads)],
                            env=environment, capture_output=True, text=True, timeout=300)
    output = result.stdout + result.stderr
    if 'NO_OPENGL_CONTEXT' in output or (result.returncode != 0 and 'glfw' in output.lower()):
        return None, output
    assert result.returncode == 0 and 'IMAGES_WRITTEN' in output, output
    with np.load(fileName) as data:
        return {name: data[name] for name in data.files}, output


def BlendedColors():
    """the color of every region of one, two or three quads, blended from back to front on the white background,
    in levels of 255: {indices of the quads: color}"""
    colors = {}
    for count in [1, 2, 3]:
        for region in itertools.combinations(range(len(quads)), count):
            color = np.ones(3)
            for i in sorted(region, key=lambda i: quads[i][1]): #the farthest first
                alpha = quads[i][0][3]
                color = alpha * np.array(quads[i][0][:3]) + (1 - alpha) * color
            colors[region] = 255 * color
    return colors


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.skipif('modern' not in Renderers(), reason='no modern renderer in this build, or not selected')
def testRendererTransparency(tmp_path):
    (images, output) = RenderImages(str(tmp_path / 'images.npz'))
    if images is None:
        pytest.skip('no context could be created:\n' + output[-2000:])
    errors = []
    for name in ['backToFront_gpu', 'backToFront_cpu', 'frontToBack_gpu', 'frontToBack_cpu']:
        image = images[name].astype(float)
        for (region, color) in BlendedColors().items():
            pixels = int((np.abs(image - color).max(axis=-1) <= 4).sum())
            if pixels < 200:
                errors.append('{}: the region of the quads {} has {} pixels of the color {} blended back to front'.format(
                    name, region, pixels, np.round(color).astype(int).tolist()))
    for order in ['backToFront', 'frontToBack']:
        errors += graphicsRegression.ImageDifferences(order + ': sorted on the graphics card against the CPU',
                                                      images[order + '_cpu'], images[order + '_gpu'])
        if int(images[order + '_cpu_sorted']) != 0:
            errors.append(order + ': triangles sorted on the graphics card with sortOnGpu = False')
        if str(images['backend']) in ['d3d11', 'metal'] and int(images[order + '_gpu_sorted']) == 0:
            errors.append(order + ': no triangles sorted on the graphics card of ' + str(images['backend']))
    assert errors == [], '\n'.join(errors)


if __name__ == '__main__': #the images as PNG files into a folder, to look at them
    folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else '.')
    (images, output) = RenderImages(os.path.join(folder, 'images.npz'))
    print(output)
    for (name, image) in (images or {}).items():
        if image.ndim == 3:
            graphicsRegression.WritePNG(os.path.join(folder, 'transparency_' + name + '.png'), image)
        else:
            print(name, image)
