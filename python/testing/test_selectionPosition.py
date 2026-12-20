#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  SC.renderer.GetSelectionPosition, the point in global coordinates on the surface of the
#           item of the last selection: a ground with a brick facing the camera and a brick turned
#           about the y-axis, drawn into a hidden render window by the OpenGL 1.x and the modern
#           renderer, selected by exudyn.special.renderer.SelectAt; the point lies on the face it
#           was selected on, in the orthographic and in the perspective view, two pixels 40 apart
#           give points 40 pixel sizes apart, the background gives None, and the point is kept when
#           GetItemSelection resets the selection.
#
#           Skipped where no window can be created; the modern renderer is skipped when the module
#           has none or its context cannot draw.
#
# Usage:    pytest python/testing/test_selectionPosition.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import json
import os
import subprocess
import sys

import numpy as np
import pytest

import exudyn

#the script of the child process: argv[1] is True for the modern renderer, argv[2] the file of the results (json)
script = r'''
import json
import sys
import numpy as np
import exudyn as exu
import exudyn.graphics as graphics

modern = sys.argv[1] == 'True'
exu.special.userInterface.hiddenRenderWindow = True
exu.special.renderer.useModern = modern
SC = exu.SystemContainer()
mbs = SC.AddSystem()
#the front face of the first brick at z = 0.25; the second brick turned by 30 degrees about the y-axis, its front
#face through [1.5, 0, 0.25] with the normal [sin(30), 0, cos(30)]
angle = np.pi/6
turned = graphics.Brick(size=[0.8, 1, 0.5], color=graphics.color.green)
turned = graphics.Move(turned, [1.5, 0, 0], np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0], [-np.sin(angle), 0, np.cos(angle)]]))
mbs.CreateGround(graphicsDataList=[graphics.Brick(centerPoint=[-0.5, 0, 0], size=[2, 1, 0.5], color=graphics.color.red), turned])
mbs.Assemble()

vs = SC.visualizationSettings
vs.view0.window.renderWindowSize = [320, 240]
vs.view0.window.showComputationInfo = False
vs.view0.scene.drawCoordinateSystem = 0
vs.general.showHelpOnStartup = 0
vs.openGL.multiSampling = 1
vs.nodes.show = False

if not SC.renderer.Start():
    print('NO_OPENGL_CONTEXT')
    sys.exit(0)
SC.renderer.DoIdleTasks(waitSeconds=0.2)
if modern and exu.special.renderer.numberOfModernMeshes == 0: #the OpenGL renderer draws: the context is below 4.1
    SC.renderer.Stop()
    print('NO_MODERN_CONTEXT')
    sys.exit(0)

def Select(x, y):
    """the selection at the pixel (x, y) from the top left: [ItemType, index, point, point after the reset of the selection]"""
    exu.special.renderer.SelectAt(x, y)
    SC.renderer.DoIdleTasks(waitSeconds=0.3)
    position = SC.renderer.GetSelectionPosition()
    selection = SC.renderer.GetItemSelection(resetSelection=True)
    return [int(selection[1]), selection[2], position, SC.renderer.GetSelectionPosition()]

results = {}
for perspective in [0, 0.5]:
    vs.view0.camera.perspective = perspective
    SC.renderer.ZoomAll()
    SC.renderer.DoIdleTasks(waitSeconds=0.3)
    state = SC.renderer.GetState()
    image = SC.renderer.RedrawAndGetImage()
    #the pixels of the two bricks in the image, row 0 at the top
    (rows, columns) = np.where((image[:, :, 0] > 120) & (image[:, :, 1] < 90) & (image[:, :, 2] < 90))
    (rowsT, columnsT) = np.where((image[:, :, 1] > 120) & (image[:, :, 0] < 90) & (image[:, :, 2] < 90))
    xRed, yRed = int(np.median(columns)), int(np.median(rows))
    xTurned, yTurned = int(np.percentile(columnsT, 75)), int(np.median(rowsT)) #on the front face, right of the side face
    results[str(perspective)] = {'zoom': state['zoom'], 'height': image.shape[0],
                                 'red': Select(xRed - 20, yRed), 'red40': Select(xRed + 20, yRed),
                                 'turned': Select(xTurned, yTurned), 'background': Select(2, 2)}
SC.renderer.Stop()
with open(sys.argv[2], 'w') as file:
    json.dump(results, file)
print('RESULTS_WRITTEN')
'''


def NoDisplay():
    """True where GLFW cannot open a window at all; glfwInit would end the process"""
    return sys.platform.startswith('linux') and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))


def RunSelections(modern, fileName):
    """the selections of the child process, or None with the output if the renderer could not draw"""
    environment = dict(os.environ, EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
                       EXUDYN_OUTPUTDIRECTORY=os.path.dirname(os.path.abspath(fileName)))
    environment.pop('PYTHONPATH', None)
    result = subprocess.run([sys.executable, '-c', script, str(modern), fileName], env=environment, capture_output=True,
                            text=True, timeout=120)
    output = result.stdout + result.stderr
    if ('NO_OPENGL_CONTEXT' in output or 'NO_MODERN_CONTEXT' in output
            or (result.returncode != 0 and ('glfw' in output.lower() or 'OpenGL renderer failed' in output))):
        return None, output
    assert result.returncode == 0 and 'RESULTS_WRITTEN' in output, output
    with open(fileName) as file:
        return json.load(file), output


@pytest.mark.skipif(NoDisplay(), reason='no display for an OpenGL context')
@pytest.mark.parametrize('modern', [False, True])
def testSelectionPosition(tmp_path, modern):
    if modern and not exudyn.special.renderer.hasModernRenderer:
        pytest.skip('this build has no modern renderer')
    (results, output) = RunSelections(modern, str(tmp_path / 'selections.json'))
    if results is None:
        pytest.skip('the renderer could not draw:\n' + output[-2000:])
    sceneSize = 3.
    angle = np.pi/6
    normal = np.array([np.sin(angle), 0, np.cos(angle)])
    for (perspective, r) in results.items():
        where = ('modern' if modern else 'OpenGL 1.x') + ' renderer, perspective ' + perspective + ': '
        #the brick facing the camera: the object 0, its point on the front face z = 0.25, inside the face
        (itemType, index, point, kept) = r['red']
        assert itemType == int(exudyn.ItemType.Object) and index == 0, where + 'the selection ' + str(r['red'])
        assert point is not None and kept == point, where + 'the point is not kept: ' + str(r['red'])
        assert abs(point[2] - 0.25) < 1e-3*sceneSize, where + 'not on the front face: ' + str(point)
        assert -1.5 < point[0] < 0.5 and -0.5 < point[1] < 0.5, where + 'outside the front face: ' + str(point)
        #40 pixels to the right: 40 pixel sizes in x in the orthographic view, on the same face
        point40 = r['red40'][2]
        assert abs(point40[2] - 0.25) < 1e-3*sceneSize and abs(point40[1] - point[1]) < 1e-3*sceneSize, where + str(point40)
        if perspective == '0':
            pixelSize = 2*r['zoom']/r['height']
            assert abs((point40[0] - point[0]) - 40*pixelSize) < 1e-3*sceneSize, where + 'the distance of 40 pixels: ' + str(point40[0] - point[0]) + ' against ' + str(40*pixelSize)
        #the turned brick: on the plane of its front face; the OpenGL 1.x renderer takes the minimal depth of an area
        #of 3 pixels, which on the slanted face lies up to about one pixel in front of it
        (itemType, index, point, kept) = r['turned']
        assert itemType == int(exudyn.ItemType.Object) and index == 0 and point is not None, where + str(r['turned'])
        distance = np.dot(np.array(point) - [1.5, 0, 0], normal) - 0.25
        tolerance = 1e-3*sceneSize if modern else 2*(2*r['zoom']/r['height'])
        assert abs(distance) < tolerance, where + 'the point ' + str(point) + ' is ' + str(distance) + ' off the turned face'
        #the background: nothing selected, no point
        assert r['background'][0] == 0 and r['background'][2] is None, where + 'the background: ' + str(r['background'])


if __name__ == '__main__': #the selections and the distances from the faces, to look at them
    import tempfile
    for modern in [False, True]:
        (results, output) = RunSelections(modern, os.path.join(tempfile.mkdtemp(), 'selections.json'))
        print('modern' if modern else 'OpenGL 1.x', json.dumps(results, indent=1) if results else output)
