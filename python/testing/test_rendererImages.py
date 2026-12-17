#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  Images of the OpenGL renderer and of the modern renderer, compared with reference PNGs of each: the
#           safety net under the renderer, which must leave what the renderer draws unchanged. A small
#           scene - a checkerboard, a brick with edges, a sphere, a spring as lines, a mass point
#           drawn as a sphere, a text - is drawn into a HIDDEN render window
#           (exudyn.special.userInterface.hiddenRenderWindow) of a fixed size, read back with
#           SC.renderer.RedrawAndGetImage() and compared by the tolerant metric of
#           graphicsRegression.py, as the raytracer images are. Nothing appears on the screen: the
#           hidden window also starts under EXUDYN_SUPPRESS_UI_WINDOW_OPEN, and on Windows the
#           script counts the visible render windows of its process, which must be none.
#
#           The images come from a process of its own: a renderer that cannot start ends the process
#           where no OpenGL context can be created (glfwInit, a machine without a display), and the
#           test is then skipped. The same process stops and starts the renderer again, closes the
#           window of a second view while the renderer runs, and starts with multisampling, which must change the image where
#           the window got it (exudyn.special.renderer.numberOfSamples; a virtual display such as Xvfb has none). The graphics
#           of a body is modified after the first image, its mesh and the display lists of the old one
#           then replaced.
#
#           The references are images of the maintainer's graphics driver; another driver may draw
#           edges and lines a pixel apart, which the metric tolerates up to a fraction of the pixels
#           (graphicsRegression.pixelFractionTolerance) - the settings of the variants change more. The references of the
#           modern renderer are of Direct3D 11, those of the OpenGL renderer of Windows; elsewhere
#           graphicsRegression.ReferenceTolerance() tolerates more.
#           New references: EXUDYN_RECORD_GRAPHICS_REFERENCES=1. The modern renderer is tested in a build
#           with it (exudyn.special.renderer.hasModernRenderer); the OpenGL renderer always.
#           EXUDYN_TEST_SOFTWARE_DEVICE=1 draws the modern renderer with the software rasterizer of the platform
#           (exudyn.special.renderer.useSoftwareDevice, WARP), as on a machine without a GPU; EXUDYN_TEST_RENDERERS
#           restricts the renderers tested, e.g. EXUDYN_TEST_RENDERERS=modern where the OpenGL of the machine is
#           too old for the references.
#
# Usage:    pytest python/testing/test_rendererImages.py
#           python python/testing/test_rendererImages.py <folder>    (writes the images of both renderers as PNGs)
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-14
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

referenceImages = ['default', 'noFaces', 'facesTransparent', 'shadow', 'multiSampling4', 'modified']

#the script of the child process: argv[1] is the file the images are written to (numpy .npz), argv[2] the renderer
#('openGL' or 'modern')
script = r'''
import os
import sys
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.utilities import InertiaCuboid

def VisibleRenderWindows():
    """the visible GLFW windows of this process, on Windows; None elsewhere"""
    if sys.platform != 'win32':
        return None
    import ctypes
    import ctypes.wintypes as wt
    user32 = ctypes.windll.user32
    found = []
    def Callback(hwnd, lParam):
        pid = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(pid))
        name = ctypes.create_unicode_buffer(64)
        user32.GetClassNameW(hwnd, name, 64)
        if pid.value == os.getpid() and name.value.startswith('GLFW') and user32.IsWindowVisible(hwnd):
            found.append(hwnd)
        return True
    user32.EnumWindows(ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)(Callback), 0)
    return len(found)

exu.special.userInterface.hiddenRenderWindow = True
modern = sys.argv[2] == 'modern'
exu.special.renderer.useModern = modern
exu.special.renderer.useSoftwareDevice = os.environ.get('EXUDYN_TEST_SOFTWARE_DEVICE', '0') == '1'
def Counts():
    """the meshes alive and the meshes the renderer holds on the GPU: display lists or buffers"""
    return (exu.special.renderer.numberOfMeshes,
            exu.special.renderer.numberOfModernMeshes if modern else exu.special.renderer.numberOfMeshDisplayLists)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.5], size=4, nTiles=4),
                                             graphics.Text(point=[-1.6, 1.4, 0], text='Exudyn', color=[0, 0, 0, 1]),
                                             graphics.Spheres(points=[[1.2, 0.8, 0], [1.4, -1.4, 0.2]], radii=[0.2, 0.3],
                                                              colors=graphics.color.blue)])
oBrick = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [1, 0.4, 0.4]), referencePosition=[0, -0.6, 0],
                    graphicsDataList=[graphics.Brick(size=[1.6, 0.4, 0.4], color=graphics.color.red, addEdges=True)])
mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.6, 0.6, 0.6]), referencePosition=[-1, 0.4, 0],
                    graphicsDataList=[graphics.Sphere(radius=0.35, color=graphics.color.green, nTiles=16)])
oMass = mbs.CreateMassPoint(referencePosition=[1.2, 0.8, 0], mass=1, drawSize=0.3)
mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], localPosition0=[0, 1.5, 0], stiffness=100, damping=1)
mbs.Assemble()

vs = SC.visualizationSettings
vs.view0.window.renderWindowSize = [320, 240]
vs.view0.window.showComputationInfo = False  #the version is part of it
vs.view0.scene.drawCoordinateSystem = 0
vs.general.showHelpOnStartup = 0
vs.openGL.multiSampling = 1

images = {}
if not SC.renderer.Start():
    print('NO_OPENGL_CONTEXT')
    sys.exit(0)
assert VisibleRenderWindows() in [None, 0], 'a render window is visible'
SC.renderer.DoIdleTasks(waitSeconds=0.2)
images['default'] = SC.renderer.RedrawAndGetImage()
counts = {'default': Counts()} #(#4179)

variants = {'noFaces': ('scene', 'showFaces', False), 'facesTransparent': ('scene', 'facesTransparent', True),
            'shadow': ('light0', 'shadow', 0.8)}
for (name, (group, setting, value)) in variants.items():
    structure = vs.view0.scene if group == 'scene' else vs.openGL.light0
    default = getattr(structure, setting)
    setattr(structure, setting, value)
    images[name] = SC.renderer.RedrawAndGetImage()
    setattr(structure, setting, default)

#a second view: its window closed by DisableView, the renderer goes on (#4169)
SC.renderer.EnableView(1)
SC.renderer.DoIdleTasks(waitSeconds=0.3)
assert VisibleRenderWindows() in [None, 0], 'the window of view 1 is visible'
SC.renderer.DisableView(1)
SC.renderer.DoIdleTasks(waitSeconds=0.3)
assert SC.renderer.IsActive(), 'closing the window of view 1 stopped the renderer'
images['afterView1Closed'] = SC.renderer.RedrawAndGetImage()

#stopped and started again in one process: fonts, sphere lists and textures created anew (#4171); then with
#multisampling, which is a property of the window (#4170)
for (name, multiSampling) in [('restarted', 1), ('multiSampling4', 4)]:
    SC.renderer.Stop()
    assert not SC.renderer.IsActive()
    vs.openGL.multiSampling = multiSampling
    assert SC.renderer.Start()
    assert VisibleRenderWindows() in [None, 0], 'a render window is visible after the restart'
    images[name] = SC.renderer.RedrawAndGetImage()
samples = exu.special.renderer.numberOfSamples #with multiSampling=4: 1 where the window got no multisampling (Xvfb)
#the graphics of the brick modified: its mesh and the display lists of the old one are replaced (#4179)
mbs.SetObjectParameter(oBrick, 'VgraphicsData', [graphics.Brick(size=[0.8, 0.8, 0.4], color=graphics.color.orange, addEdges=True)])
images['modified'] = SC.renderer.RedrawAndGetImage()
counts['modified'] = Counts()
SC.renderer.Stop()

np.savez(sys.argv[1], **images, counts=np.array([counts['default'], counts['modified']]), samples=np.array(samples))
print('IMAGES_WRITTEN')
'''


def RenderImages(fileName, renderer='openGL'):
    """the images of the child process as {name: array}, or None if no OpenGL context could be created;
    the child gets EXUDYN_SUPPRESS_UI_WINDOW_OPEN, which a hidden render window is not affected by"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
                       EXUDYN_OUTPUTDIRECTORY=os.path.dirname(os.path.abspath(fileName)))
    environment.pop('PYTHONPATH', None)
    CreateDirectoryForFile(fileName)
    result = subprocess.run([sys.executable, '-c', script, fileName, renderer], env=environment, capture_output=True,
                            text=True, timeout=120)
    output = result.stdout + result.stderr
    if 'NO_OPENGL_CONTEXT' in output or (result.returncode != 0 and ('glfw' in output.lower()
                                                                     or 'OpenGL renderer failed' in output)):
        return None, output
    assert result.returncode == 0 and 'IMAGES_WRITTEN' in output, output
    with np.load(fileName) as data:
        return {name: data[name] for name in data.files}, output


def NoDisplay():
    """True where GLFW cannot open a window at all; glfwInit would end the process"""
    return sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def Renderers():
    """the renderers of this build: the modern one is tested where the build has it"""
    import exudyn
    renderers = ['openGL'] + (['modern'] if exudyn.special.renderer.hasModernRenderer else [])
    selected = os.environ.get('EXUDYN_TEST_RENDERERS')
    return [r for r in renderers if r in selected.split(',')] if selected else renderers


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.parametrize('renderer', Renderers())
def testRendererImages(tmp_path, renderer):
    (images, output) = RenderImages(str(tmp_path / 'images.npz'), renderer)
    if images is None:
        pytest.skip('no OpenGL context could be created:\n' + output[-2000:])

    #what changes the drawing must change the image, or it has silently stopped working
    for name in ['noFaces', 'facesTransparent', 'shadow']:
        assert graphicsRegression.ImageDifferences(name, images['default'], images[name]) != [], \
            name + ' no longer changes the image'
    if int(images.pop('samples')) > 1: #a window without multisampling (Xvfb) draws the same image
        assert not np.array_equal(images['default'], images['multiSampling4']), 'multisampling has no effect' #the edges only
    #view 0 draws as before after the window of view 1 was closed and after a restart
    for name in ['afterView1Closed', 'restarted']:
        assert graphicsRegression.ImageDifferences(name, images['default'], images[name]) == [], name
    #the modified brick replaced its mesh and the display lists of the old one: the counts are those of before
    counts = images.pop('counts')
    assert counts[0][0] > 0 and counts[0][1] > 0, 'no meshes or GPU meshes: ' + str(counts)
    assert np.array_equal(counts[0], counts[1]), 'meshes and GPU meshes before and after the modification: ' + str(counts)
    assert graphicsRegression.ImageDifferences('modified', images['default'], images['modified']) != [], \
        'the modified brick does not change the image'
    #the references of the modern renderer are of Direct3D 11; another backend rasterizes edges a pixel apart
    tolerance = graphicsRegression.ReferenceTolerance(renderer)
    differences = []
    for name in referenceImages:
        differences += graphicsRegression.CheckImageAgainstReference(renderer + '_' + name, images[name], tolerance)
    assert differences == [], '\n'.join(differences)


if __name__ == '__main__': #the images as PNG files into a folder, to look at them
    folder = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else '.')
    for renderer in Renderers():
        (images, output) = RenderImages(os.path.join(folder, 'images.npz'), renderer)
        print(output)
        for (name, image) in (images or {}).items():
            if name in ['counts', 'samples']: continue
            graphicsRegression.WritePNG(os.path.join(folder, renderer + '_' + name + '.png'), image)
            print(renderer, name, image.shape)
