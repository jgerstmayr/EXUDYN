#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  SC.renderer.RestoreSavedState(), which brings back the view that SC.renderer.Stop()
#           saved in exudyn.sys. It replaces two lines that stood in
#           82 places:
#
#               if 'renderState' in exu.sys:
#                   SC.renderer.SetState(exu.sys['renderState'])
#
#           The interesting case is the one the old guard existed for: NOTHING saved, on the
#           first run of a script. That must not raise and must not change anything.
#
#           The last test is the crude one: no source file may carry the old idiom any more, so
#           that the replacement cannot be half done and no example teaches the old form.
#
# Usage:    pytest python/testing/test_rendererState.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-24
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import glob
import io
import os

import pytest

import exudyn

exudyn.special.userInterface.SuppressAll(True)   #no window, whatever a test asks for

repositoryRoot = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                               '..', '..'))


@pytest.fixture
def container():
    """a container, and exudyn.sys without a saved state - the state of a first run"""
    saved = exudyn.sys.pop('renderState', None)
    yield exudyn.SystemContainer()
    if saved is not None:
        exudyn.sys['renderState'] = saved


def testNothingSavedIsNotAnError(container):
    """the case the two Python lines guarded against; it must be quiet and change nothing"""
    before = container.renderer.GetState()
    assert container.renderer.RestoreSavedState() is False
    assert container.renderer.GetState()['zoom'] == before['zoom']


def testASavedStateComesBack(container):
    """what the function is for"""
    state = container.renderer.GetState()
    state['zoom'] = 7.25
    state['centerPoint'] = [1., 2., 3.]
    exudyn.sys['renderState'] = state

    assert container.renderer.RestoreSavedState() is True
    restored = container.renderer.GetState()
    assert abs(restored['zoom'] - 7.25) < 1e-6
    assert all(abs(a - b) < 1e-6 for (a, b) in zip(restored['centerPoint'], [1., 2., 3.]))


def testAnUnknownKeyIsIgnored(container):
    """SetState reads the keys it knows and ignores the rest, and this function inherits that"""
    state = container.renderer.GetState()
    state['unknownKey'] = 42
    exudyn.sys['renderState'] = state
    assert container.renderer.RestoreSavedState() is True


def testABadValueRaisesAsSetStateDoes(container):
    """measured, against what was assumed: a value of the wrong TYPE does raise - SetState's
    SysError is an exception here, not a printed warning. RestoreSavedState adds no error
    handling of its own; it passes that behaviour through, which is why the message still names
    SetRenderState and tells the user to check the dictionary"""
    exudyn.sys['renderState'] = {'zoom': 'not a number'}
    with pytest.raises(Exception) as raised:
        container.renderer.RestoreSavedState()
    assert 'dictionary' in str(raised.value).lower()


def testTheOldIdiomIsGoneEverywhere():
    """crude on purpose: the replacement touched 85 files, and a
    single one left behind would keep teaching the form this function replaces"""
    left = []
    for directory in ['python/TestModels', 'python/Examples', 'python/Examples/FurtherExamples', 'python/Examples/robotics',
                      'python/PerformanceModels', 'python/exudyn', 'python/MiniExamples',
                      'docs/manual']:
        pattern = os.path.join(repositoryRoot, directory, '*.py')
        if directory == 'python/TestModels':    #the test models are in subfolders (#4019)
            pattern = os.path.join(repositoryRoot, directory, '*', '*.py')
        for path in glob.glob(pattern) + glob.glob(pattern[:-3] + '.md'):
            text = io.open(path, encoding='utf-8', errors='replace').read()
            if "'renderState' in exu" in text:
                left.append(os.path.relpath(path, repositoryRoot))
    assert left == [], 'the old idiom is still in: ' + ', '.join(left)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#WHERE THE WINDOW IS (#2694). The render state carried the size of the
#window and not its position, so nothing could say where a window had been - which is what storing
#the geometry needs. The window itself cannot be opened by a test, so what is pinned is the state.
def testTheRenderStateCarriesTheWindowPosition():
    SC = exudyn.SystemContainer()
    state = SC.renderer.GetState()

    assert 'currentWindowPosition' in state
    assert list(state['currentWindowPosition']) == [-1, -1], (
        'it starts from view0.window.renderWindowPosition, whose default says "the window manager'
        ' decides"')
    assert list(state['currentWindowSize']) == [1024, 768]


def testSettingTheWindowPositionAlsoSetsTheSetting():
    """otherwise re-opening the renderer in the same session would use what the structure still says

    The maintainer asked for exactly this (2026-09-26): "when storing render window positions and
    size, the values should also be updated in the current visualizationSettings". The size has
    behaved that way for years; the position does now."""
    SC = exudyn.SystemContainer()

    SC.renderer.SetState({'currentWindowPosition': [321, 654], 'currentWindowSize': [800, 600]})

    assert list(SC.renderer.GetState()['currentWindowPosition']) == [321, 654]
    assert list(SC.visualizationSettings.view0.window.renderWindowPosition) == [321, 654]
    assert list(SC.visualizationSettings.view0.window.renderWindowSize) == [800, 600]


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#THE VIEWS OF A RENDERER WITHOUT A WINDOW (#3908): the first use of an inactive renderer initializes
#all views and disables them; EnableView as the first call was lost, and DisableView enabled the view
def testEnableAndDisableViewWithoutAWindow():
    SC = exudyn.SystemContainer()
    SC.renderer.EnableView(1, createWindow=False)
    assert 'zoom' in SC.renderer.GetState(viewID=1)
    SC.renderer.DisableView(1)
    with pytest.raises(exudyn.ModelError):
        SC.renderer.GetState(viewID=1)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#THE SOLVER MESSAGE OF THE WINDOW (#3923): a solver initialized only to evaluate the system - with
#FinalizeSolver as in ComputeLinearizedSystem, or without as the evaluation solver of SolveKinematic -
#keeps the message of the last solve; the message is not accessible from Python, so the line of the
#raytraced image that shows it is compared
def testAnEvaluationKeepsTheSolverMessage():
    import exudyn.graphics as graphics
    SC = exudyn.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(size=4)])
    mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, gravity=[0, -9.81, 0],
                        graphicsDataList=[graphics.Sphere(radius=0.2, color=graphics.color.red)])
    mbs.Assemble()
    SC.visualizationSettings.view0.window.renderWindowSize = [600, 400]
    SC.renderer.ZoomAll()
    messageLine = (slice(20, 40), slice(0, 300))      #the second line of the text at the top left
    def MessageLine():
        return SC.renderer.RedrawAndGetImage(useRaytracer=True)[messageLine]

    settings = exudyn.SimulationSettings()
    settings.timeIntegration.endTime = 0.1
    settings.solution.file.write = False
    mbs.SolveDynamic(settings)
    finished = MessageLine()                           #'Solver finished successfully'
    mbs.SetPostStepUserFunction(lambda mbs, t: t < 0.05)
    mbs.SolveDynamic(settings)
    stopped = MessageLine()                            #'... (user function stops)'
    assert (stopped != finished).any(), 'the line shows the message of the solve'

    mbs.ComputeLinearizedSystem(settings)
    assert (MessageLine() == stopped).all(), 'InitializeSolver and FinalizeSolver without steps'
    exudyn.MainSolverStatic().InitializeSolver(mbs, settings)
    assert (MessageLine() == stopped).all(), 'InitializeSolver only'


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#THE VIEWS WITHOUT A WINDOW, AS THE RAYTRACER DRAWS THEM: a scene of 20 m, seen in perspective, in which
#the near and far planes follow from the scene size of the view
def LargeScene():
    import exudyn.graphics as graphics
    SC = exudyn.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(size=20),
                                       graphics.Sphere(point=[8, 8, 1], radius=1, color=graphics.color.red)])
    mbs.Assemble()
    for view in [SC.visualizationSettings.view0, SC.visualizationSettings.view1]:
        view.window.renderWindowSize = [200, 150]
        view.window.showComputationInfo = False
        view.camera.perspective = 0.5
        view.scene.drawWorldBasis = False
        view.scene.drawCoordinateSystem = 0
    SC.visualizationSettings.openGL.advanced.initialModelRotation = [[1, 0, 0], [0, 0.5, -0.866], [0, 0.866, 0.5]] #tilted, in depth
    return SC

def ModelView(state):
    """the keys of a render state that set the view, without the scene size"""
    return {key: state[key] for key in ['zoom', 'centerPoint', 'modelRotation']}

#a view enabled after view 0 has its scene takes the scene size of view 0 (#4017); with the initial size, the
#clipping planes cut the large scene until a ZoomAll in the view
def testAnEnabledViewTakesTheSceneSizeOfView0():
    import numpy as np
    SC = LargeScene()
    SC.renderer.ZoomAll()
    state0 = SC.renderer.GetState()
    assert state0['maxSceneSize'] > 20
    SC.renderer.EnableView(1, createWindow=False)
    state1 = SC.renderer.GetState(viewID=1)
    assert state1['maxSceneSize'] == state0['maxSceneSize']
    assert np.allclose(state1['boundingBox'], state0['boundingBox'])

    SC.renderer.SetState(ModelView(state0), viewID=1)  #the view of view 0, but not its scene size
    image0 = SC.renderer.RedrawAndGetImage(useRaytracer=True)
    image1 = SC.renderer.RedrawAndGetImage(useRaytracer=True, viewID=1)
    assert (image1 == image0).all()

    SC.renderer.EnableView(1, createWindow=False)      #enabled again: the view keeps its own scene size
    assert SC.renderer.GetState(viewID=1)['maxSceneSize'] == state0['maxSceneSize']


#SetModelView before the first image without a window is kept (#4022); the first image initialized the render
#state and overwrote it, so that scripts drew an image before SetModelView
def testTheModelViewBeforeTheFirstImageIsKept():
    import numpy as np
    SC = LargeScene()
    SC.renderer.SetModelView(zoom=6., rotationVector=[-0.6, 0, 0.3], centerPoint=[4, 3, 0])
    first = SC.renderer.RedrawAndGetImage(useRaytracer=True)
    state = SC.renderer.GetState()
    assert state['zoom'] == pytest.approx(6.)
    assert list(state['centerPoint'][0:2]) == pytest.approx([4, 3])

    reference = LargeScene()                            #the workaround: an image before SetModelView
    reference.renderer.RedrawAndGetImage(useRaytracer=True)
    reference.renderer.SetModelView(zoom=6., rotationVector=[-0.6, 0, 0.3], centerPoint=[4, 3, 0])
    assert (first == reference.renderer.RedrawAndGetImage(useRaytracer=True)).all()
    assert np.allclose(state['modelRotation'], reference.renderer.GetState()['modelRotation'])


#SetModelView with zoom=0 fits the scene, as ZoomAll, in the rotation given (#4042); the zoom 0 was stored as it was
#and the image showed nothing of the scene
def testSetModelViewWithZoom0FitsTheScene():
    import numpy as np
    SC = LargeScene()
    SC.renderer.SetModelView(zoom=0, rotationVector=[-0.6, 0, 0.3], centerPoint=[0, 0, 0])
    image = SC.renderer.RedrawAndGetImage(useRaytracer=True)
    state = SC.renderer.GetState()
    assert state['zoom'] > 5

    reference = LargeScene()
    reference.renderer.SetModelView(zoom=1., rotationVector=[-0.6, 0, 0.3], centerPoint=[0, 0, 0])
    reference.renderer.ZoomAll()
    referenceState = reference.renderer.GetState()
    assert state['zoom'] == pytest.approx(referenceState['zoom'])
    assert np.allclose(state['centerPoint'], referenceState['centerPoint'])
    assert (image == reference.renderer.RedrawAndGetImage(useRaytracer=True)).all()
    background = image[0, -1]
    assert (image != background).any(axis=2).sum() > 0.3 * image.shape[0] * image.shape[1], 'the scene is drawn'


#exudyn.interactive.ShowImage with modelRotation draws in that rotation also on a container whose render state is
#initialized (#4043); the rotation went into the settings, which initialize the render state only at its first use
def testShowImageTakesTheModelRotationOfEachCall():
    import numpy as np
    from exudyn.interactive import ShowImage
    from exudyn.rigidBodyUtilities import RotationMatrixX, RotationMatrixY
    rotation1 = RotationMatrixX(0.4) @ RotationMatrixY(-0.5)
    rotation2 = RotationMatrixX(-0.8) @ RotationMatrixY(1.0)
    SC = LargeScene()
    initialRotation = np.array(SC.visualizationSettings.openGL.advanced.initialModelRotation)
    first = ShowImage(SC, size=[200, 150], modelRotation=rotation1, show=False)
    second = ShowImage(SC, size=[200, 150], modelRotation=rotation2, show=False)
    assert (first != second).any()
    assert (second == ShowImage(LargeScene(), size=[200, 150], modelRotation=rotation2, show=False)).all()
    assert np.allclose(SC.renderer.GetState()['modelRotation'], rotation2)
    assert (ShowImage(SC, size=[200, 150], show=False) == second).all(), 'None keeps the rotation of the view'
    assert np.allclose(SC.visualizationSettings.openGL.advanced.initialModelRotation, initialRotation)

    SC = LargeScene()                                   #after SetModelView
    SC.renderer.SetModelView(zoom=6., rotationVector=[-0.6, 0, 0.3], centerPoint=[4, 3, 0])
    assert (ShowImage(SC, size=[200, 150], modelRotation=rotation2, show=False) == second).all()
