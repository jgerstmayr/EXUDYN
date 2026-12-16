#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The modern renderer on a scene of medium complexity, at the scales 1e-3, 1 and 1e3: what the renderer
#           does, not the geometry. A floor and a box with a fine texture (moire without mipmaps), a textured
#           cylinder, a torus, a transparent sphere, a threaded bolt, lines and a text are drawn into a HIDDEN render
#           window (exudyn.special.userInterface.hiddenRenderWindow) in four variants - an oblique view with
#           multisampling, a hard shadow of a directional light, a close-up with the soft shadow of a positional
#           light, a view grazing the floor, and images of the aspect ratios 20:1 and 1:20 (exportImages.imageSize)
#           with the hard shadow - and read back with SC.renderer.RedrawAndGetImage().
#           A second scene for the shadows of lights with a radius: a floor with a box, a sphere and a post, and a
#           thin spiral of five turns high above the floor, whose shadow falls far from it, lit by a directional light (hard and
#           with an angle), a high positional light with a large radius, a low light at the side and a light just
#           above the spiral.
#           A third scene of a large aspect ratio: a rail of 20 x 0.1 x 0.1 on a strip, with small boxes and spheres along
#           it and a post at its end, lying along x and standing along z, each as a whole and as a close-up of its end,
#           with the hard shadow of a directional light, in the modern renderer and in the OpenGL 1.x renderer - the
#           near and far planes, the depth resolution, the shadow map and the zoom to the box of the scene are what such
#           a scene puts to the test.
#           The images at scale 1 are compared with references by the metric of graphicsRegression.py; the images
#           at the scales 1e-3 and 1e3 with those at scale 1: the scene is scaled as a whole, with its light, so
#           the renderer must draw the same image - the depth precision, the shadow maps and their bias, the near
#           and far planes are what would differ.
#
#           The images come from a process of its own, as in test_rendererImages.py, which also has the switches
#           EXUDYN_TEST_SOFTWARE_DEVICE and EXUDYN_TEST_RENDERERS (here: skipped unless 'modern' is selected).
#           The test model robotCamerasTest.py runs with the modern renderer: two cameras from a view without a window.
#           RedrawAndGetImage() without Start(): drawn without a window in the calling thread (Direct3D 11, Metal), the
#           same image as with a started hidden window; with OpenGL an error.
#           The references are images of Direct3D 11; another backend (OpenGL, Metal) rasterizes edges a pixel apart and
#           is compared with graphicsRegression.ModernReferenceTolerance(), the scales with each other as everywhere.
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
from exudyn.basicUtilities import CreateDirectoryForFile                    # noqa: E402
from test_rendererImages import NoDisplay, Renderers                        # noqa: E402

scales = [1e-3, 1., 1e3]
variants = ['oblique', 'shadowDirectional', 'closeUpSoftShadow', 'grazing', 'wide', 'tall']
lightVariants = ['directionalHard', 'directionalSoft', 'highSoft', 'lowSideSoft', 'aboveSpiralSoft']
longVariants = ['xWhole', 'xEnd', 'zWhole', 'zEnd']
#the OpenGL 1.x renderer: the self-shadow of the shadow volumes on faces lit at a grazing angle depends on the size of
#the scene (openGL.shadowPolygonOffset), 2.3 % of the pixels of the close-up at the scale 1e3
legacyScaleFractionTolerance = 0.03

#the script of the child process: argv[1] is the file the images are written to (numpy .npz)
script = r'''
import os
import sys
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixY, RotationMatrixZ, RotationMatrix2RotationVector

exu.special.userInterface.hiddenRenderWindow = True
exu.special.renderer.useModern = sys.argv[5] == 'modern'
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

def LightScene(scale):
    """the floor, a box, a sphere, a post and a spiral of a thin tube high above the floor, scaled as a whole"""
    g = [graphics.CheckerBoard(point=[0, 0, 0], size=6, nTiles=12),
         graphics.Brick(centerPoint=[-1.2, -0.8, 0.25], size=[0.8, 0.4, 0.5], color=graphics.color.red),
         graphics.Sphere(point=[1.2, -1.0, 0.3], radius=0.3, color=graphics.color.green, nTiles=32),
         graphics.Cylinder(pAxis=[0, -1.6, 0], vAxis=[0, 0, 1.0], radius=0.05, color=graphics.color.blue, nTiles=24)]
    t = np.linspace(0, 5 * 2 * np.pi, 301) #5 turns of radius 0.8 from z = 1 to 4, a tube of radius 0.04
    p = np.stack([0.8 * np.cos(t), 0.6 + 0.8 * np.sin(t), 1 + 3 * t / t[-1]], axis=1)
    g += [graphics.Cylinder(pAxis=list(p[i]), vAxis=list(p[i + 1] - p[i]), radius=0.04, color=graphics.color.orange, nTiles=12)
          for i in range(len(t) - 1)]
    return [graphics.Transform(item, scale=scale) for item in g]

#the light of each variant: position [x, y, z, w] at scale 1, lightRadius at scale 1 (an angle for a directional light)
lights = {'directionalHard': ([0.3, 0.2, 1, 0], 0.), 'directionalSoft': ([0.3, 0.2, 1, 0], 0.05),
          'highSoft': ([1, 1, 6, 1], 1.), 'lowSideSoft': ([4, -1, 1.5, 1], 0.3), 'aboveSpiralSoft': ([0, 0.6, 4.6, 1], 0.3)}

imageSizes = {'wide': [800, 40], 'tall': [40, 800]} #the size of the offscreen image of these variants; else the window
images = {}
for scale in [float(s) for s in sys.argv[2].split(',')] if sys.argv[4] == 'medium' else []:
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
        vs.exportImages.imageSize = imageSizes.get(variant, [0, 0])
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
        if variant == 'wide': #fitted to its height the scene is a few pixels: a strip through it at the scale of the others
            zoom = SC.renderer.GetState()['zoom']
            SC.renderer.SetModelView(zoom=zoom / 4, rotationVector=rotationVector, centerPoint=[0, 0, 0])
        images[variant + '_s' + format(scale, 'g')] = SC.renderer.RedrawAndGetImage()
    SC.renderer.Stop()

for scale in [float(s) for s in sys.argv[2].split(',')] if sys.argv[4] == 'lights' else []:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=LightScene(scale))
    mbs.Assemble()
    vs = SC.visualizationSettings
    vs.view0.window.renderWindowSize = [320, 240]
    vs.view0.window.showComputationInfo = False
    vs.view0.scene.drawCoordinateSystem = 0
    vs.general.showHelpOnStartup = 0
    vs.general.autoFitScene = False
    vs.general.minSceneSize = 1e-9
    vs.raytracer.lightRadiusVariations = 12 #the soft shadows of lights with a radius
    vs.openGL.multiSampling = 4
    vs.openGL.light0.shadow = 0.6
    vs.view0.camera.perspective = 0.5
    if not SC.renderer.Start():
        print('NO_OPENGL_CONTEXT')
        sys.exit(0)
    rotationVector = list(RotationMatrix2RotationVector(RotationMatrixX(-1.05) @ RotationMatrixZ(-0.6)))
    for variant in sys.argv[3].split(','):
        (light, radius) = lights[variant]
        positional = light[3] != 0
        vs.openGL.light0.position = [scale * light[0], scale * light[1], scale * light[2], 1] if positional else light
        vs.openGL.light0.lightRadius = scale * radius if positional else radius
        SC.renderer.SetModelView(zoom=0, rotationVector=rotationVector) #fitted at the next redraw
        SC.renderer.RedrawAndGetImage()
        images[variant + '_s' + format(scale, 'g')] = SC.renderer.RedrawAndGetImage()
    SC.renderer.Stop()

def LongScene(scale, axis):
    """a rail of 20 x 0.1 x 0.1 on a strip from x = -20 to 0, small boxes and spheres along it and a post at its end at
    the origin, along x; rotated so that it stands along z; scaled as a whole"""
    g = [graphics.Quad([[-20.25, -0.15, 0], [0.25, -0.15, 0], [0.25, 0.15, 0], [-20.25, 0.15, 0]], color=graphics.color.lightgrey),
         graphics.Brick(centerPoint=[-10, 0, 0.05], size=[20, 0.1, 0.1], color=graphics.color.steelblue),
         graphics.Cylinder(pAxis=[0, 0, 0.1], vAxis=[0, 0, 0.3], radius=0.02, color=graphics.color.red, nTiles=16)]
    for i in range(10):
        x = -18 + 2 * i
        g += [graphics.Brick(centerPoint=[x - 1.3, 0, 0.14], size=[0.08, 0.08, 0.08], color=graphics.color.orange),
              graphics.Sphere(point=[x - 0.5, 0, 0.14], radius=0.04, color=graphics.color.green, nTiles=16)]
    rotation = LongRotation(axis)
    return [graphics.Transform(item, rotation=rotation, scale=scale) for item in g]

def LongRotation(axis):
    """x of the scene to the axis 'x' or 'z'"""
    return np.eye(3) if axis == 'x' else RotationMatrixY(-0.5 * np.pi)

for scale in [float(s) for s in sys.argv[2].split(',')] if sys.argv[4] == 'long' else []:
    for axis in ['x', 'z']:
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        mbs.CreateGround(graphicsDataList=LongScene(scale, axis))
        mbs.Assemble()
        vs = SC.visualizationSettings
        vs.view0.window.renderWindowSize = [320, 240]
        vs.view0.window.showComputationInfo = False
        vs.view0.scene.drawCoordinateSystem = 0
        vs.general.showHelpOnStartup = 0
        vs.general.autoFitScene = False
        vs.general.minSceneSize = 1e-9
        vs.openGL.multiSampling = 4
        vs.view0.camera.perspective = 0.5
        vs.openGL.light0.shadow = 0.5
        vs.openGL.light0.position = list(LongRotation(axis) @ np.array([-0.4, 0.3, 1])) + [0]
        if not SC.renderer.Start():
            print('NO_OPENGL_CONTEXT')
            sys.exit(0)
        rotation = RotationMatrixX(-1.0) @ RotationMatrixZ(-0.6)
        rotationVector = list(RotationMatrix2RotationVector(rotation))
        SC.renderer.SetModelView(zoom=0, rotationVector=rotationVector) #fitted at the next redraw, with its near end
        whole = SC.renderer.RedrawAndGetImage()
        zoom = SC.renderer.GetState()['zoom']
        for variant in [v for v in sys.argv[3].split(',') if v[0] == axis]:
            if variant[1:] == 'Whole':
                images[variant + '_s' + format(scale, 'g')] = whole
            else: #the end with the post at the origin in the middle of the view, the rail going away from the eye
                SC.renderer.SetModelView(zoom=zoom / 15, rotationVector=rotationVector, centerPoint=[0, 0, 0])
                images[variant + '_s' + format(scale, 'g')] = SC.renderer.RedrawAndGetImage()
        SC.renderer.Stop()

np.savez(sys.argv[1], **images)
print('IMAGES_WRITTEN')
'''


def RenderImages(fileName, scene='medium', renderer='modern'):
    """the images of the scene 'medium', 'lights' or 'long' in the renderer 'modern' or 'openGL' from the child process
    as {name: array}, or None if no context could be created"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
                       EXUDYN_OUTPUTDIRECTORY=os.path.dirname(os.path.abspath(fileName)))
    environment.pop('PYTHONPATH', None)
    CreateDirectoryForFile(fileName)
    result = subprocess.run([sys.executable, '-c', script, fileName, ','.join(str(s) for s in scales),
                             ','.join({'medium': variants, 'lights': lightVariants, 'long': longVariants}[scene]),
                             scene, renderer],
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
        differences += graphicsRegression.CheckImageAgainstReference('modernScenes_' + variant, reference,
                                                                     graphicsRegression.ModernReferenceTolerance())
        for scale in [1e-3, 1e3]:
            name = variant + '_s' + format(scale, 'g')
            differences += graphicsRegression.ImageDifferences(name + ' against scale 1', reference, images[name])
    assert differences == [], '\n'.join(differences)


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.skipif('modern' not in Renderers(), reason='no modern renderer in this build, or not selected')
def testRendererLightScenes(tmp_path):
    (images, output) = RenderImages(str(tmp_path / 'images.npz'), 'lights')
    if images is None:
        pytest.skip('no context could be created:\n' + output[-2000:])
    differences = []
    for variant in lightVariants:
        reference = images[variant + '_s1']
        differences += graphicsRegression.CheckImageAgainstReference('modernLights_' + variant, reference,
                                                                     graphicsRegression.ModernReferenceTolerance())
        for scale in [1e-3, 1e3]:
            name = variant + '_s' + format(scale, 'g')
            differences += graphicsRegression.ImageDifferences(name + ' against scale 1', reference, images[name])
    assert differences == [], '\n'.join(differences)


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.parametrize('renderer', ['modern', 'openGL'])
def testRendererLongScenes(tmp_path, renderer):
    """the scene of a large aspect ratio in the modern and in the OpenGL 1.x renderer"""
    if renderer not in Renderers():
        pytest.skip('renderer ' + renderer + ' not in this build, or not selected')
    (images, output) = RenderImages(str(tmp_path / 'images.npz'), 'long', renderer)
    if images is None:
        pytest.skip('no context could be created:\n' + output[-2000:])
    differences = []
    for variant in longVariants:
        reference = images[variant + '_s1']
        differences += graphicsRegression.CheckImageAgainstReference(renderer + 'Long_' + variant, reference,
                                                                     graphicsRegression.ModernReferenceTolerance()
                                                                     if renderer == 'modern' else None)
        for scale in [1e-3, 1e3]:
            name = variant + '_s' + format(scale, 'g')
            differences += graphicsRegression.ImageDifferences(name + ' against scale 1', reference, images[name],
                                                               None if renderer == 'modern' else legacyScaleFractionTolerance)
    assert differences == [], '\n'.join(differences)


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.skipif('modern' not in Renderers(), reason='no modern renderer in this build, or not selected')
def testModernRendererViewsWithoutWindow(tmp_path):
    """the test model robotCamerasTest.py with the modern renderer: the images of two cameras from a view without a
    window, drawn offscreen with the context of the hidden main window (#4234)"""
    model = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'TestModels', 'graphics', 'robotCamerasTest.py')
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1', EXUDYN_OUTPUTDIRECTORY=str(tmp_path),
                       EXUDYN_TEST_MODERN_VIEWS='1')
    environment.pop('PYTHONPATH', None)
    code = "import exudyn as exu; exu.sys['testIsActive'] = True; exec(open(r'" + model + "').read())"
    result = subprocess.run([sys.executable, '-c', code], env=environment, capture_output=True, text=True, timeout=300)
    output = result.stdout + result.stderr
    if result.returncode != 0 and 'glfw' in output.lower():
        pytest.skip('no context could be created:\n' + output[-2000:])
    assert result.returncode == 0 and 'robotCamerasTest: failed checks: 0' in output, output


#the script of the image without Start(): the same scene drawn without a window, then with a hidden window started;
#argv[1] is the file of the images (numpy .npz)
scriptWithoutStart = r'''
import os
import sys
import time
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics

exu.special.renderer.useModern = True
exu.special.renderer.useSoftwareDevice = os.environ.get('EXUDYN_TEST_SOFTWARE_DEVICE', '0') == '1'
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.5], size=4),
                                   graphics.Brick(centerPoint=[0.5, 0, 0], size=[1, 0.6, 0.4], color=graphics.color.steelblue, addEdges=True),
                                   graphics.Sphere(point=[-0.6, 0.2, 0], radius=0.4, color=[1, 0.2, 0.2, 0.6], nTiles=32)])
mbs.CreateMassPoint(referencePosition=[0, -0.8, 0.3], physicsMass=1, gravity=[0, 0, -9.81],
                    graphicsDataList=[graphics.Sphere(radius=0.15, color=graphics.color.orange, nTiles=16)])
mbs.Assemble()
vs = SC.visualizationSettings
vs.view0.window.renderWindowSize = [320, 240]
vs.general.drawCoordinateSystem = False
vs.general.showComputationInfo = False
vs.general.renderWindowString = 'without Start'
vs.openGL.light0position = [2, 2, 8, 0]
vs.openGL.shadow = 0.3
images = {}
try:
    t0 = time.perf_counter()
    images['withoutStart'] = SC.renderer.RedrawAndGetImage()
    t1 = time.perf_counter()
    images['withoutStartSecond'] = SC.renderer.RedrawAndGetImage()
    t2 = time.perf_counter()
    print('first image {:.0f} ms, second {:.1f} ms'.format(1000 * (t1 - t0), 1000 * (t2 - t1)))
except RuntimeError as error:
    images['error'] = np.array(str(error))
exu.special.userInterface.hiddenRenderWindow = True
SC.renderer.Start()
images['started'] = SC.renderer.RedrawAndGetImage()
SC.renderer.Stop()
images['backend'] = np.array(exu.special.renderer.modernBackend)
np.savez(sys.argv[1], **images)
print('IMAGES_WRITTEN')
'''


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.skipif('modern' not in Renderers(), reason='no modern renderer in this build, or not selected')
def testModernRendererImageWithoutStart(tmp_path):
    """RedrawAndGetImage() without Start(): with Direct3D 11 and Metal the modern renderer draws it in the calling
    thread without a window, the same image as with a started hidden window; with OpenGL a clear error"""
    fileName = str(tmp_path / 'images.npz')
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1', EXUDYN_OUTPUTDIRECTORY=str(tmp_path))
    environment.pop('PYTHONPATH', None)
    result = subprocess.run([sys.executable, '-c', scriptWithoutStart, fileName], env=environment, capture_output=True,
                            text=True, timeout=300)
    output = result.stdout + result.stderr
    if 'NO_OPENGL_CONTEXT' in output or (result.returncode != 0 and 'glfw' in output.lower()):
        pytest.skip('no context could be created:\n' + output[-2000:])
    assert result.returncode == 0 and 'IMAGES_WRITTEN' in output, output
    with np.load(fileName) as data:
        images = {name: data[name] for name in data.files}
    if str(images['backend']) == 'opengl':
        assert 'error' in images and 'hiddenRenderWindow' in str(images['error']), output
        return
    assert 'error' not in images, str(images.get('error'))
    differences = graphicsRegression.ImageDifferences('without Start against started', images['started'], images['withoutStart'])
    differences += graphicsRegression.ImageDifferences('second image without Start', images['withoutStart'], images['withoutStartSecond'])
    assert differences == [], '\n'.join(differences) + '\n' + output


if __name__ == '__main__': #the images as PNG files into a folder, to look at them
    folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else '.')
    for (scene, renderer, prefix) in [('medium', 'modern', 'modernScenes_'), ('lights', 'modern', 'modernLights_'),
                                      ('long', 'modern', 'modernLong_'), ('long', 'openGL', 'openGLLong_')]:
        (images, output) = RenderImages(os.path.join(folder, 'images.npz'), scene, renderer)
        print(output)
        for (name, image) in (images or {}).items():
            graphicsRegression.WritePNG(os.path.join(folder, prefix + name + '.png'), image)
            print(name, image.shape)
