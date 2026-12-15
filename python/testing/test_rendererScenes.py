#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The modern renderer on a scene of medium complexity, at the scales 1e-3, 1 and 1e3: what the renderer
#           does, not the geometry. A floor and a box with a fine texture (moire without mipmaps), a textured
#           cylinder, a torus, a transparent sphere, a threaded bolt, lines and a text are drawn into a HIDDEN render
#           window (exudyn.special.userInterface.hiddenRenderWindow) in four variants - an oblique view with
#           multisampling, a hard shadow of a directional light, a close-up with the soft shadow of a positional
#           light, a view grazing the floor - and read back with SC.renderer.RedrawAndGetImage().
#           The images at scale 1 are compared with references by the metric of graphicsRegression.py; the images
#           at the scales 1e-3 and 1e3 with those at scale 1: the scene is scaled as a whole, with its light, so
#           the renderer must draw the same image - the depth precision, the shadow maps and their bias, the near
#           and far planes are what would differ.
#
#           The images come from a process of its own, as in test_rendererImages.py, which also has the switches
#           EXUDYN_TEST_SOFTWARE_DEVICE and EXUDYN_TEST_RENDERERS (here: skipped unless 'modern' is selected).
#           New references: EXUDYN_RECORD_GRAPHICS_REFERENCES=1.
#
# Usage:    pytest python/testing/test_rendererScenes.py
#           python python/testing/test_rendererScenes.py <folder>    (writes the images as PNGs)
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-15
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import subprocess
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graphicsRegression                                                   # noqa: E402
from test_rendererImages import NoDisplay, Renderers                        # noqa: E402

scales = [1e-3, 1., 1e3]
variants = ['oblique', 'shadowDirectional', 'closeUpSoftShadow', 'grazing']

#the script of the child process: argv[1] is the file the images are written to (numpy .npz)
script = r'''
import os
import sys
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixZ, RotationMatrix2RotationVector

exu.special.userInterface.hiddenRenderWindow = True
exu.special.renderer.useModern = True
exu.special.renderer.useSoftwareDevice = os.environ.get('EXUDYN_TEST_SOFTWARE_DEVICE', '0') == '1'

#a texture that aliases when it is sampled: stripes of 2 pixels, a grid, a gradient and a ring
n = 128
y, x = np.mgrid[0:n, 0:n]
pattern = np.zeros((n, n, 3))
pattern[:, :, 0] = x / n
pattern[:, :, 1] = y / n
pattern[:, :, 2] = 0.6
pattern[(x // 2) % 2 == 0] *= 0.55
pattern[(x % 16 < 1) | (y % 16 < 1)] = [0.05, 0.05, 0.05]
r = np.hypot(x - n / 2, y - n / 2)
pattern[(r > 0.3 * n) & (r < 0.34 * n)] = [1, 1, 1]
exu.SystemContainer().renderer.AddTexture('test.pattern', (255 * pattern).astype(np.uint8),
                                          interpretation=exu.TextureInterpretation.RGB, flags=0)

def Scene(scale):
    """the scene at scale 1 in meters, scaled as a whole"""
    g = [graphics.Quad([[-2, -2, 0], [2, -2, 0], [2, 2, 0], [-2, 2, 0]], texture='test.pattern', textureTiles=[4, 4]),
         graphics.ProjectTexture(graphics.Brick(centerPoint=[-0.8, 0.6, 0.3], size=[0.6, 0.6, 0.6], color=graphics.color.white),
                                 'test.pattern', projection='box', size=0.6),
         graphics.Cylinder(pAxis=[0.9, 0.7, 0], vAxis=[0, 0, 0.8], radius=0.25, color=graphics.color.white, nTiles=32,
                           texture='test.pattern', textureTiles=[2, 1]),
         graphics.Torus(point=[0.2, -0.6, 0.15], axis=[0, 0, 1], radiusMajor=0.4, radiusMinor=0.15, color=graphics.color.orange),
         graphics.Sphere(point=[-0.6, -0.8, 0.35], radius=0.35, color=[0.2, 0.4, 1, 0.5], nTiles=24),
         graphics.Bolt(pAxis=[0.0, 0.3, 0.1], vAxis=[0, 0, 1], length=0.5, nominalDiameter=0.12, pitch=0.025,
                       color=graphics.color.grey, nTiles=36),
         graphics.Lines([[1.4 + 0.1 * np.cos(0.4 * i), -1.4 + 0.1 * np.sin(0.4 * i), 0.02 * i] for i in range(40)],
                        color=graphics.color.black),
         graphics.Text(point=[-1.8, -1.8, 0.01], text='Exudyn', color=[0, 0, 0, 1])]
    return [graphics.Transform(item, scale=scale) for item in g]

def Rotation(view):
    return RotationMatrixX(-1.47 if view == 'grazing' else -1.0) @ RotationMatrixZ(-0.6)

images = {}
for scale in [float(s) for s in sys.argv[2].split(',')]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=Scene(scale))
    mbs.Assemble()
    vs = SC.visualizationSettings
    vs.view0.window.renderWindowSize = [320, 240] #Windows widens a narrower window
    vs.view0.window.showComputationInfo = False
    vs.view0.scene.drawCoordinateSystem = 0
    vs.general.showHelpOnStartup = 0
    vs.general.autoFitScene = False
    vs.general.minSceneSize = 1e-9 #the scene of scale 1e-3 is fitted as the others
    vs.openGL.multiSampling = 4
    vs.view0.camera.perspective = 0.5
    if not SC.renderer.Start():
        print('NO_OPENGL_CONTEXT')
        sys.exit(0)
    for variant in sys.argv[3].split(','):
        positional = variant == 'closeUpSoftShadow'
        vs.openGL.light0.shadow = 0. if variant == 'oblique' else 0.5
        vs.openGL.light0.position = [scale * 1.5, -scale, scale * 3, 1] if positional else [0.4, 0.4, 1, 0]
        vs.openGL.light0.lightRadius = scale * 0.1 if positional else 0.
        rotationVector = list(RotationMatrix2RotationVector(Rotation(variant)))
        SC.renderer.SetModelView(zoom=0, rotationVector=rotationVector) #fitted at the next redraw
        SC.renderer.RedrawAndGetImage()
        if variant == 'closeUpSoftShadow':
            zoom = SC.renderer.GetState()['zoom']
            SC.renderer.SetModelView(zoom=0.12 * zoom, rotationVector=rotationVector,
                                     centerPoint=list(Rotation(variant) @ (scale * np.array([0., 0.3, 0.1]))))
        images[variant + '_s' + format(scale, 'g')] = SC.renderer.RedrawAndGetImage()
    SC.renderer.Stop()

np.savez(sys.argv[1], **images)
print('IMAGES_WRITTEN')
'''


def RenderImages(fileName):
    """the images of the child process as {name: array}, or None if no context could be created"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
                       EXUDYN_OUTPUTDIRECTORY=os.path.dirname(os.path.abspath(fileName)))
    environment.pop('PYTHONPATH', None)
    result = subprocess.run([sys.executable, '-c', script, fileName, ','.join(str(s) for s in scales), ','.join(variants)],
                            env=environment, capture_output=True, text=True, timeout=300)
    output = result.stdout + result.stderr
    if 'NO_OPENGL_CONTEXT' in output or (result.returncode != 0 and 'glfw' in output.lower()):
        return None, output
    assert result.returncode == 0 and 'IMAGES_WRITTEN' in output, output
    with np.load(fileName) as data:
        return {name: data[name] for name in data.files}, output


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.skipif('modern' not in Renderers(), reason='no modern renderer in this build, or not selected')
def testRendererScenes(tmp_path):
    (images, output) = RenderImages(str(tmp_path / 'images.npz'))
    if images is None:
        pytest.skip('no context could be created:\n' + output[-2000:])
    differences = []
    for variant in variants:
        reference = images[variant + '_s1']
        differences += graphicsRegression.CheckImageAgainstReference('modernScenes_' + variant, reference)
        for scale in [1e-3, 1e3]:
            name = variant + '_s' + format(scale, 'g')
            differences += graphicsRegression.ImageDifferences(name + ' against scale 1', reference, images[name])
    assert differences == [], '\n'.join(differences)


if __name__ == '__main__': #the images as PNG files into a folder, to look at them
    folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else '.')
    (images, output) = RenderImages(os.path.join(folder, 'images.npz'))
    print(output)
    for (name, image) in (images or {}).items():
        graphicsRegression.WritePNG(os.path.join(folder, 'modernScenes_' + name + '.png'), image)
        print(name, image.shape)
