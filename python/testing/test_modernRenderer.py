#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The modern renderer (sokol_gfx, exudyn.special.renderer.useModern) draws the scene of
#           test_rendererImages.py - a checkerboard, a brick with edges, a sphere, a spring as lines,
#           a mass point as a sphere, a text - into a hidden render window, and the image is compared
#           with the image of the OpenGL renderer of the same process: the same shapes at the same
#           pixels, with a loose tolerance for the lighting and the edges, and never the empty
#           background. The modern renderer also draws a second view (a window without a context of
#           its own, drawn with the context of the main window), a restart in the same process, a
#           modified body (its GPU buffers replaced, the count of meshes unchanged), a textured
#           scene and the variants faces off and contour colors; the texts, the controls (the
#           pixel overlay), the static overlay (coordinate system, computation info), a text with multisampling
#           (no lines at the borders of the characters), the icon bar over the image of a start with the raytracer, the
#           highlight of an item and the selection by the mouse (exudyn.special.renderer.SelectAt:
#           the same item at the same depth as the OpenGL renderer finds) are compared with the
#           OpenGL renderer, the clipping plane is checked to cut the scene exactly; the wide lines (quads
#           of openGL.lineWidth pixels on every backend) are compared with the OpenGL renderer; the shadow of a
#           light (a shadow map) and the depth-sorted transparent faces are compared with the OpenGL
#           renderer; the modern renderer sorts the transparent faces also without depthSorting and
#           those of a transparent body, draws faces seen from behind in raytracer.advanced.backFaceColor
#           and the fog of the raytracer and its materials (compared with its images), the soft shadows of a
#           light with a radius against the hard ones, the shadow zoomed in against the raytracer's; an image of
#           exportImages.imageSize is drawn offscreen at that size and the PNG of RedrawAndSaveImage is written at that size; the image of a raytraced view shown in the
#           window is read from the window by both renderers; on Direct3D 11 the software device
#           (exudyn.special.renderer.useSoftwareDevice, WARP) draws the scene of the GPU.
#
#           Skipped when the module is built without the modern renderer (exudev build
#           --no-modern-renderer), where no window can be created, and where the context is below
#           OpenGL 4.1 (the OpenGL renderer draws with a warning; the images are then equal).
#
# Usage:    pytest python/testing/test_modernRenderer.py
#           python python/testing/test_modernRenderer.py <folder>    (writes the images as PNGs)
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

import exudyn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import graphicsRegression                                                   # noqa: E402

#the script of the child process: argv[1] is the file the images are written to (numpy .npz)
script = r'''
import os
import sys
import time
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.utilities import InertiaCuboid

exu.special.userInterface.hiddenRenderWindow = True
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
SC.renderer.AddButton('push', location=[[0.02, 0.02], [0.25, 0.1]]) #the controls are drawn into the images
SC.renderer.AddLabel('label', location=[[0.6, 0.02], [0.98, 0.1]])

vs = SC.visualizationSettings
vs.view0.window.renderWindowSize = [320, 240]
vs.view0.window.showComputationInfo = False
vs.view0.scene.drawCoordinateSystem = 0
vs.general.showHelpOnStartup = 0
vs.openGL.multiSampling = 1

images = {}
counts = {}
selections = {}
def Image(name, modern):
    exu.special.renderer.useModern = modern
    if not SC.renderer.Start():
        print('NO_OPENGL_CONTEXT')
        sys.exit(0)
    SC.renderer.DoIdleTasks(waitSeconds=0.2)
    images[name] = SC.renderer.RedrawAndGetImage()
    counts[name] = exu.special.renderer.numberOfModernMeshes

def SelectAndWait(x, y, Done, timeout=5.):
    """the state of the renderer after the selection at pixel (x, y), done by the render thread in one of its next
    frames: waits until Done(state) or the timeout - a software rasterizer may take longer than a few frames"""
    exu.special.renderer.SelectAt(x, y)
    start = time.time()
    while True:
        SC.renderer.DoIdleTasks(waitSeconds=0.1)
        state = SC.renderer.GetState()
        if Done(state) or time.time() - start > timeout:
            return state

def Variants(prefix):
    """the static overlay, the highlight, the clipping plane and the selection with the running renderer"""
    vs.view0.window.showComputationInfo = True
    vs.view0.scene.drawCoordinateSystem = True
    images[prefix + '_overlay'] = SC.renderer.RedrawAndGetImage()
    vs.view0.window.showComputationInfo = False
    vs.view0.scene.drawCoordinateSystem = False
    vs.interactive.highlightItemIndex = int(oBrick)
    vs.interactive.highlightItemType = exu.ItemType.Object
    images[prefix + '_highlight'] = SC.renderer.RedrawAndGetImage()
    vs.interactive.highlightItemIndex = -1
    vs.view0.camera.clippingPlaneNormal = [1, 0, 0]
    vs.view0.camera.clippingPlaneDistance = 0.
    images[prefix + '_clipped'] = SC.renderer.RedrawAndGetImage()
    vs.view0.camera.clippingPlaneNormal = [0, 0, 0]
    vs.openGL.light0.shadow = 0.5
    images[prefix + '_shadow'] = SC.renderer.RedrawAndGetImage()
    vs.openGL.light0.shadow = 0.
    vs.view0.scene.facesTransparent = True
    vs.openGL.advanced.depthSorting = True
    images[prefix + '_sorted'] = SC.renderer.RedrawAndGetImage()
    vs.openGL.advanced.depthSorting = False
    vs.view0.scene.facesTransparent = False
    vs.openGL.lineWidth = 4 #the lines as quads of this width in pixels on every backend
    images[prefix + '_lineWidth'] = SC.renderer.RedrawAndGetImage()
    vs.openGL.lineWidth = 1
    vs.openGL.drawFaceNormals = True
    vs.openGL.drawVertexNormals = True
    images[prefix + '_normals'] = SC.renderer.RedrawAndGetImage()
    vs.openGL.drawFaceNormals = False
    vs.openGL.drawVertexNormals = False
    vs.openGL.advanced.shadeModelSmooth = False
    images[prefix + '_flat'] = SC.renderer.RedrawAndGetImage()
    vs.openGL.advanced.shadeModelSmooth = True
    vs.view0.camera.useRaytracer = True #the image of the raytracer shown in the window, read from the window
    images[prefix + '_raytraced'] = SC.renderer.RedrawAndGetImage()
    vs.view0.camera.useRaytracer = False
    #the selection at the center of the red brick in the image (row 0 at the top), then at a pixel of the background
    image = images[prefix]
    (rows, columns) = np.where((image[:, :, 0] > 150) & (image[:, :, 1] < 90) & (image[:, :, 2] < 90))
    state = SelectAndWait(int(columns.mean()), int(rows.mean()), lambda st: int(st['mouseSelectionItemType']) != 0)
    images[prefix + '_selected'] = SC.renderer.RedrawAndGetImage() #the highlight of the selection
    stateNone = SelectAndWait(2, 2, lambda st: int(st['mouseSelectionItemType']) == 0)
    selections[prefix] = [int(state['mouseSelectionItemType']), state['mouseSelectionItemID'], state['mouseSelectionMbsNumber'],
                          state['mouseSelectionZdepth'], int(stateNone['mouseSelectionItemType'])]

Image('legacy', False)
Variants('legacy')
SC.renderer.Stop()
Image('modern', True)
if counts['modern'] == 0: #the OpenGL renderer draws: the context is below 4.1 or core
    print('NO_MODERN_CONTEXT')
    sys.exit(0)
Variants('modern')

variants = {'noFaces': ('scene', 'showFaces', False), 'facesTransparent': ('scene', 'facesTransparent', True)}
for (name, (group, setting, value)) in variants.items():
    default = getattr(vs.view0.scene, setting)
    setattr(vs.view0.scene, setting, value)
    images['modern_' + name] = SC.renderer.RedrawAndGetImage()
    setattr(vs.view0.scene, setting, default)

#the modern renderer always sorts the transparent faces, depthSorting only switches the OpenGL renderer
vs.view0.scene.facesTransparent = True
images['modern_sortedDefault'] = SC.renderer.RedrawAndGetImage()
vs.view0.scene.facesTransparent = False
#the faces seen from behind in the back-face color of the raytracer: the inside of the bodies cut at z = 0
vs.raytracer.advanced.backFaceColor = [1, 0, 1, 1]
vs.view0.camera.clippingPlaneNormal = [0, 0, 1]
images['modern_backFace'] = SC.renderer.RedrawAndGetImage()
vs.view0.camera.clippingPlaneNormal = [0, 0, 0]
vs.raytracer.advanced.backFaceColor = [0, 0, 0, 0]
#the fog of the raytracer
vs.raytracer.globalFogDensity = 0.5
vs.raytracer.globalFogColor = [1, 1, 1, 1]
images['modern_fog'] = SC.renderer.RedrawAndGetImage()
vs.view0.camera.useRaytracer = True
images['modern_fogRaytraced'] = SC.renderer.RedrawAndGetImage()
vs.view0.camera.useRaytracer = False
vs.raytracer.globalFogDensity = 0
#the shadow of light0 hard (lightRadius = 0) and soft (the default lightRadius 0.1 and lightRadiusVariations 12)
vs.openGL.light0.shadow = 0.5
images['modern_shadowSoft'] = SC.renderer.RedrawAndGetImage()
lightRadius = vs.openGL.light0.lightRadius
vs.openGL.light0.lightRadius = 0
images['modern_shadowHard'] = SC.renderer.RedrawAndGetImage()
#the hard shadow zoomed in tenfold at the left end of the brick, by both renderers: the map fitted to the visible
#part of the scene keeps its edge where the raytracer has it
state = SC.renderer.GetState()
zoomed = dict(state)
zoomed['zoom'] = 0.1 * state['zoom']
zoomed['centerPoint'] = [-0.8, -0.8, -0.5]
SC.renderer.SetState(zoomed)
SC.renderer.DoIdleTasks(waitSeconds=0.1)
vs.openGL.light0.shadow = 0.6
images['modern_shadowZoomed'] = SC.renderer.RedrawAndGetImage()
vs.view0.camera.useRaytracer = True
images['modern_shadowZoomedRaytraced'] = SC.renderer.RedrawAndGetImage()
vs.view0.camera.useRaytracer = False
SC.renderer.SetState(state)
SC.renderer.DoIdleTasks(waitSeconds=0.1)
vs.openGL.light0.lightRadius = lightRadius
vs.openGL.light0.shadow = 0.

#an image of another size than the window, drawn into an offscreen target, and a PNG written in the worker thread
vs.exportImages.imageSize = [400, 300]
images['modern_large'] = SC.renderer.RedrawAndGetImage()
vs.exportImages.saveImageFileName = 'modernFrame' #in the output directory, the folder of the images
vs.exportImages.saveImageSingleFile = True
SC.renderer.RedrawAndSaveImage()
vs.exportImages.imageSize = [0, 0]

#a second view drawn with the context of the main window, closed again; view 0 draws on
SC.renderer.EnableView(1)
SC.renderer.DoIdleTasks(waitSeconds=0.3)
images['modern_view1'] = SC.renderer.RedrawAndGetImage(viewID=1)
SC.renderer.DisableView(1)
SC.renderer.DoIdleTasks(waitSeconds=0.3)
assert SC.renderer.IsActive(), 'closing the window of view 1 stopped the renderer'
images['modern_afterView1Closed'] = SC.renderer.RedrawAndGetImage()

#a transparent body without facesTransparent: its faces are sorted with the transparent faces of the frame
mbs.SetObjectParameter(oBrick, 'VgraphicsData', [graphics.Brick(size=[1.6, 0.4, 0.4], color=[1, 0, 0, 0.3], addEdges=True)])
images['modern_transparentBody'] = SC.renderer.RedrawAndGetImage()
#the materials of the raytracer: steel in its base color, the emitting material and an appended material (index
#10, beyond raytracer.material0-9), compared with the raytracer
cyan = SC.renderer.materials.Get('matt')
cyan.name = 'cyan'
cyan.baseColor = [0.1, 0.7, 0.7]
cyanIndex = SC.renderer.materials.Append(cyan)
for (name, color) in [('material', graphics.material.steel), ('materialEmission', graphics.material.emission),
                      ('materialAppended', [-1, -1, -1, graphics.material.indexBase + cyanIndex])]:
    mbs.SetObjectParameter(oBrick, 'VgraphicsData', [graphics.Brick(size=[1.6, 0.4, 0.4], color=color, addEdges=True)])
    images['modern_' + name] = SC.renderer.RedrawAndGetImage()
    vs.view0.camera.useRaytracer = True
    images['modern_' + name + 'Raytraced'] = SC.renderer.RedrawAndGetImage()
    vs.view0.camera.useRaytracer = False

#the graphics of the brick modified: the GPU buffers of the old mesh are released
mbs.SetObjectParameter(oBrick, 'VgraphicsData', [graphics.Brick(size=[0.8, 0.8, 0.4], color=graphics.color.orange, addEdges=True)])
images['modern_modified'] = SC.renderer.RedrawAndGetImage()
counts['modified'] = exu.special.renderer.numberOfModernMeshes
SC.renderer.Stop()

#restarted in the same process: the sokol resources are set up anew
Image('modern_restarted', True)
SC.renderer.Stop()

#a text with multisampling, by both renderers: the characters in the first column of the font atlas (space, '0',
#'p') have no line at their left border, where the multisampling evaluates the edge pixels outside of the quad
vs.openGL.multiSampling = 4
vs.view0.window.showComputationInfo = True
vs.general.renderWindowString = 'p0 p0 p0 p0 p0 p0'
Image('legacy_textMultisampled', False)
SC.renderer.Stop()
Image('modern_textMultisampled', True)
SC.renderer.Stop()
vs.openGL.multiSampling = 1
vs.view0.window.showComputationInfo = False
vs.general.renderWindowString = ''

#the software device (WARP on Direct3D 11) draws the same scene; the self-test says which device it got
softwareContext = ''
if exu.special.renderer.modernBackend == 'd3d11':
    exu.special.renderer.useSoftwareDevice = True
    softwareContext = exu.special.renderer.ModernRendererSelfTest()['context']
    Image('modern_software', True)
    SC.renderer.Stop()
    exu.special.renderer.useSoftwareDevice = False

#a textured and a contour-colored scene, by both renderers
SC.Reset()
mbs = SC.AddSystem()
texture = np.zeros((8, 8, 3), dtype=np.uint8)
texture[::2, ::2] = [255, 0, 0]
texture[1::2, 1::2] = [0, 0, 255]
texture[::2, 1::2] = [255, 255, 255]
texture[1::2, ::2] = [255, 255, 0]
SC.renderer.AddTexture('checker', texture, interpretation=exu.TextureInterpretation.RGB,
                       flags=exu.TextureFlags.Nearest | exu.TextureFlags.Replace)
mbs.CreateGround(graphicsDataList=[graphics.Quad([[-1.5, -1, -0.5], [1.5, -1, -0.5], [1.5, 1, -0.5], [-1.5, 1, -0.5]],
                                                 texture='checker')])
mbs.CreateMassPoint(referencePosition=[0, 0, 0.5], mass=1, drawSize=0.5)
mbs.Assemble()
vs.view0.window.renderWindowSize = [320, 240]
vs.view0.window.showComputationInfo = False
vs.view0.scene.drawCoordinateSystem = 0
vs.contour.outputVariable = exu.OutputVariableType.Position
vs.contour.outputVariableComponent = 2
Image('legacyTextured', False)
SC.renderer.Stop()
Image('modernTextured', True)
SC.renderer.Stop()

np.savez(sys.argv[1], **images, counts=np.array([counts['legacy'], counts['modern'], counts['modified'], counts['modern_restarted']]),
         selections=np.array([selections['legacy'], selections['modern']]), softwareContext=np.array(softwareContext))
print('IMAGES_WRITTEN')
'''


#the script of a second child process: a start with the raytracer, before any other frame of the modern renderer,
#so that the textures of the icon bar are uploaded only on the way of the raytraced image
iconBarScript = r'''
import sys
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics
exu.special.userInterface.hiddenRenderWindow = True
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.5], size=4, nTiles=4)])
mbs.Assemble()
vs = SC.visualizationSettings
vs.view0.window.renderWindowSize = [640, 480]
vs.general.showHelpOnStartup = 0
vs.general.iconBar.showInImages = True
vs.view0.camera.useRaytracer = True
images = {}
for (name, modern) in [('modern', True), ('legacy', False)]:
    exu.special.renderer.useModern = modern
    if not SC.renderer.Start():
        print('NO_OPENGL_CONTEXT')
        sys.exit(0)
    SC.renderer.DoIdleTasks(waitSeconds=0.3)
    images[name] = SC.renderer.RedrawAndGetImage()
    SC.renderer.Stop()
np.savez(sys.argv[1], **images)
print('IMAGES_WRITTEN')
'''


def RenderImages(fileName, childScript=None):
    """the images of the child process as {name: array}, or None with the reason if the modern renderer could not draw"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
                       EXUDYN_OUTPUTDIRECTORY=os.path.dirname(os.path.abspath(fileName)))
    environment.pop('PYTHONPATH', None)
    result = subprocess.run([sys.executable, '-c', childScript or script, fileName], env=environment, capture_output=True,
                            text=True, timeout=180)
    output = result.stdout + result.stderr
    if ('NO_OPENGL_CONTEXT' in output or 'NO_MODERN_CONTEXT' in output
            or (result.returncode != 0 and ('glfw' in output.lower() or 'OpenGL renderer failed' in output))):
        return None, output
    assert result.returncode == 0 and 'IMAGES_WRITTEN' in output, output
    with np.load(fileName) as data:
        return {name: data[name] for name in data.files}, output


def NoDisplay():
    """True where GLFW cannot open a window at all; glfwInit would end the process"""
    return sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def FractionOfDifferingPixels(a, b, threshold=40):
    """the fraction of the pixels whose color differs by more than threshold in one channel"""
    difference = np.abs(a.astype(int) - b.astype(int)).max(axis=2)
    return float(np.mean(difference > threshold))


def IsBackgroundOnly(image):
    """True if the image has one color"""
    return bool(np.all(image.reshape(-1, image.shape[-1]) == image.reshape(-1, image.shape[-1])[0]))


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
def testModernRendererImages(tmp_path):
    if not exudyn.special.renderer.hasModernRenderer:
        pytest.skip('this build has no modern renderer (exudev build --modern-renderer)')
    (images, output) = RenderImages(str(tmp_path / 'images.npz'))
    if images is None:
        pytest.skip('the modern renderer could not draw:\n' + output[-2000:])
    counts = images.pop('counts')
    selections = images.pop('selections')
    softwareContext = str(images.pop('softwareContext'))
    assert counts[0] == 0, 'the legacy renderer holds modern meshes: ' + str(counts)
    assert counts[1] > 0 and counts[1] == counts[2] == counts[3], 'the counts of modern meshes: ' + str(counts)

    #the modern image shows the scene of the legacy image: the same shapes at the same pixels; the lighting
    #and the width of lines differ in details, so a loose fraction of differing pixels is allowed. The texts, the
    #controls (the pixel overlay), the static overlay, the highlight of an item and of the selection are compared
    #the same way
    #the same way, as are the shadow of light0 (shadow volumes against a shadow map), the depth-sorted transparent
    #faces (the spheres of the modern renderer take part in the transparency, those of the OpenGL renderer not), the
    #wide lines, the normals of the faces and the flat shading; the image of the raytracer shown in the window is the
    #same image with either renderer
    for (legacy, modern) in [('legacy', 'modern'), ('legacyTextured', 'modernTextured'), ('legacy_overlay', 'modern_overlay'),
                             ('legacy_highlight', 'modern_highlight'), ('legacy_selected', 'modern_selected'),
                             ('legacy_shadow', 'modern_shadow'), ('legacy_sorted', 'modern_sorted'),
                             ('legacy_lineWidth', 'modern_lineWidth'), ('legacy_normals', 'modern_normals'), ('legacy_flat', 'modern_flat'),
                             ('legacy_raytraced', 'modern_raytraced')]:
        assert not IsBackgroundOnly(images[modern]), modern + ' shows nothing'
        assert images[legacy].shape == images[modern].shape
        fraction = FractionOfDifferingPixels(images[legacy], images[modern])
        assert fraction < 0.08, modern + ' differs from ' + legacy + ' in a fraction ' + str(fraction) + ' of the pixels'
    #the selection at the brick finds the brick (object 1 of system 0) at the same depth by both renderers, and
    #nothing at the background (ItemType._None is 0)
    assert list(selections[0][:3]) == [int(exudyn.ItemType.Object), 1, 0] and selections[0][4] == 0, 'legacy selection: ' + str(selections[0])
    assert list(selections[1][:3]) == [int(exudyn.ItemType.Object), 1, 0] and selections[1][4] == 0, 'modern selection: ' + str(selections[1])
    assert abs(selections[0][3] - selections[1][3]) < 1e-3, 'the depth of the selection: ' + str(selections[:, 3])
    #the clipping plane x = 0 cuts the scene exactly: the half x > 0 (the right part of the image) is background,
    #where the unclipped image shows the checkerboard; the OpenGL renderer drops whole triangles only, so its image is not compared
    assert IsBackgroundOnly(images['modern_clipped'][40:200, 200:300]), 'the clipping plane does not cut the right half'
    assert not IsBackgroundOnly(images['modern'][40:200, 200:300])
    #the image of exportImages.imageSize is drawn offscreen at that size and shows the scene; the PNG of
    #RedrawAndSaveImage, written by the worker thread, is on disk when the renderer has stopped, at that size
    assert images['modern_large'].shape == (300, 400, 3), 'the image of exportImages.imageSize: ' + str(images['modern_large'].shape)
    assert not IsBackgroundOnly(images['modern_large'])
    with open(tmp_path / 'modernFrame.png', 'rb') as file:
        header = file.read(24)
    assert header[:8] == b'\x89PNG\r\n\x1a\n' and header[16:24] == (400).to_bytes(4, 'big') + (300).to_bytes(4, 'big'), 'the PNG header: ' + str(header)
    #view 0 draws as before after view 1 was closed, and the modified brick as before the restart
    assert graphicsRegression.ImageDifferences('afterView1Closed', images['modern'], images['modern_afterView1Closed']) == []
    assert graphicsRegression.ImageDifferences('restarted', images['modern_modified'], images['modern_restarted']) == []
    #the text with multisampling has no lines at the borders of the characters: no column of the text with more
    #than 7 pixels of ink where the OpenGL renderer has none (a line runs over the height of the character cell)
    (legacyInk, modernInk) = [images[name][0:60].min(axis=2) < 235 for name in ['legacy_textMultisampled', 'modern_textMultisampled']]
    assert legacyInk.any(), 'the OpenGL renderer draws no text'
    lines = np.count_nonzero((modernInk & ~legacyInk).sum(axis=0) > 7)
    assert lines == 0, 'the text of the modern renderer with multisampling has ' + str(lines) + ' columns of lines'
    #view 1 is drawn by the modern renderer: it has the same window size and shows the scene
    assert not IsBackgroundOnly(images['modern_view1']), 'view 1 shows nothing'
    #the software device of Direct3D 11 (WARP) draws the scene of the GPU
    if 'modern_software' in images:
        assert 'WARP' in softwareContext, 'the self-test with useSoftwareDevice: ' + softwareContext
        fraction = FractionOfDifferingPixels(images['modern'], images['modern_software'])
        assert fraction < 0.08, 'the software device differs in a fraction ' + str(fraction) + ' of the pixels'
    #what changes the drawing must change the image
    for name in ['modern_noFaces', 'modern_facesTransparent', 'modern_modified', 'modern_shadow', 'modern_sorted']:
        assert graphicsRegression.ImageDifferences(name, images['modern'], images[name]) != [], \
            name + ' does not change the image'
    #the wide lines change the pixels of the spring and the edges, the normals those around the brick and the flat
    #shading those of the green sphere: too few for the metric, so the crops are compared
    for (name, crop) in [('modern_lineWidth', (slice(0, 240), slice(0, 320))), ('modern_normals', (slice(125, 170), slice(110, 215))),
                         ('modern_flat', (slice(80, 115), slice(90, 125)))]:
        assert not np.array_equal(images['modern'][crop], images[name][crop]), name + ' does not change the image'
    #the transparent faces are sorted without openGL.advanced.depthSorting; a transparent body shows the
    #checkerboard through the brick; the inside of the cut bodies has the back-face color (magenta) of the
    #raytracer; the fog is the fog of the raytracer
    assert np.array_equal(images['modern_sorted'], images['modern_sortedDefault']), 'depthSorting changes the modern renderer'
    brick = (images['modern'][:, :, 0] > 150) & (images['modern'][:, :, 1] < 90) & (images['modern'][:, :, 2] < 90)
    assert images['modern_transparentBody'][brick][:, 1].mean() > 100, 'the transparent body hides what is behind it'
    def Magenta(image):
        return np.count_nonzero((image[:, :, 0] > 200) & (image[:, :, 1] < 60) & (image[:, :, 2] > 200))
    assert Magenta(images['modern_backFace']) > 1000 and Magenta(images['modern']) == 0, 'the back-face color'
    assert graphicsRegression.ImageDifferences('fog', images['modern'], images['modern_fog']) != [], 'the fog does not change the image'
    fraction = FractionOfDifferingPixels(images['modern_fog'], images['modern_fogRaytraced'])
    assert fraction < 0.08, 'the fog differs from that of the raytracer in a fraction ' + str(fraction) + ' of the pixels'
    #a brick of steel in its base color, one of the emitting material and one of an appended material are drawn
    #as the raytracer draws them, not black as by the OpenGL renderer
    for name in ['modern_material', 'modern_materialEmission', 'modern_materialAppended']:
        modern = images[name][brick].mean(axis=0)
        raytraced = images[name + 'Raytraced'][brick].mean(axis=0)
        assert np.abs(modern - raytraced).max() < 12, name + ': ' + str(modern) + ' against the raytracer ' + str(raytraced)
    assert images['modern_materialEmission'][brick].mean() > images['modern_material'][brick].mean() + 40, 'the emission'
    #the soft shadow is the hard one with a penumbra: the same shadow, other pixels at its edges
    assert np.array_equal(images['modern_shadowSoft'], images['modern_shadow']), 'the shadow of the variants'
    assert np.count_nonzero(np.abs(images['modern_shadowHard'].astype(int) - images['modern_shadowSoft']).max(axis=2) > 10) > 50, 'the soft shadow'
    assert FractionOfDifferingPixels(images['modern_shadowHard'], images['modern_shadowSoft']) < 0.08, 'the soft shadow'
    #zoomed in tenfold, the hard shadow covers the pixels the raytracer's covers (0.5 % differ; 4 % with the map
    #over the whole scene)
    (zoomed, raytraced) = (images['modern_shadowZoomed'].mean(axis=2) < 110, images['modern_shadowZoomedRaytraced'].mean(axis=2) < 110)
    assert zoomed.mean() > 0.1 and np.mean(zoomed != raytraced) < 0.02, 'the zoomed shadow: ' + str(np.mean(zoomed != raytraced))


if __name__ == '__main__': #the images as PNG files into a folder, to look at them
    folder = sys.argv[1] if len(sys.argv) > 1 else '.'
    (images, output) = RenderImages(os.path.join(os.path.abspath(folder), 'images.npz'))
    print(output)
    counts = (images or {}).pop('counts', None)
    print('counts', counts, 'selections', (images or {}).pop('selections', None), 'software device:', (images or {}).pop('softwareContext', None))
    for (name, image) in (images or {}).items():
        graphicsRegression.WritePNG(os.path.join(folder, name + '.png'), image)
        print(name, image.shape)


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
def testModernRendererIconBarRaytracerStart(tmp_path):
    """started with the raytracer, the icon bar drawn over the raytraced image shows the icons of the OpenGL renderer"""
    if not exudyn.special.renderer.hasModernRenderer:
        pytest.skip('this build has no modern renderer (exudev build --modern-renderer)')
    (images, output) = RenderImages(str(tmp_path / 'iconBar.npz'), iconBarScript)
    if images is None:
        pytest.skip('the modern renderer could not draw:\n' + output[-2000:])
    #the dark pixels of the icons in the strip of the icon bar at the right border; without the textures of the icons
    #the modern renderer drew less than a tenth of them
    (modern, legacy) = [int(np.count_nonzero(images[name][:, -30:].min(axis=2) < 120)) for name in ['modern', 'legacy']]
    assert legacy > 0 and modern > 0.5 * legacy, 'the icons over the raytraced image: ' + str(modern) + ' dark pixels, OpenGL renderer ' + str(legacy)

