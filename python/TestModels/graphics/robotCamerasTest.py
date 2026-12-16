#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The images of two cameras from one view without a window, as for the cameras of a robot: view 3 is
#           enabled without a window, its camera sits at a marker (camera.trackMarker, modelCentricView=False), and
#           the marker of each camera is set before its image is taken with SC.renderer.RedrawAndGetImage(viewID=3);
#           the camera looks along the -z axis of the marker frame, its y axis up. Camera 1 sits on a body that turns half a revolution about the
#           vertical axis, camera 2 stands still; at the start camera 1 sees the red brick, at the end the blue
#           cylinder, camera 2 always the green sphere. The test suite draws the images with the raytracer (no
#           window); with EXUDYN_TEST_MODERN_VIEWS=1 the modern renderer draws them with a hidden main window, as
#           test_rendererScenes.py does; run alone, the render window shows the scene and the two cameras give images
#           of 640 x 480 pixels, shown at the end with matplotlib.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
testIsActive = exu.sys.get('testIsActive', False) #run alone: the render window and larger images
modernViews = os.environ.get('EXUDYN_TEST_MODERN_VIEWS', '0') == '1' #the modern renderer with a hidden main window

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('robotCamerasTest: FAILED:', text)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=10, nTiles=10),
                                   graphics.Brick(centerPoint=[3, 0, 0.5], size=[1, 1, 1], color=graphics.color.red),
                                   graphics.Cylinder(pAxis=[-3, 0, 0], vAxis=[0, 0, 1], radius=0.5, color=graphics.color.blue, nTiles=32),
                                   graphics.Sphere(point=[0, 3, 0.5], radius=0.5, color=graphics.color.green, nTiles=32)])

#the body that carries camera 1, turning half a revolution about z in endTime, without forces
endTime = 1
body = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.4, 0.4, 0.2]), referencePosition=[0, 0, 1],
                           initialAngularVelocity=[0, 0, np.pi/endTime],
                           graphicsDataList=[graphics.Brick(size=[0.4, 0.4, 0.2], color=graphics.color.grey)])

def CameraFrame(direction):
    """the rotation of a camera marker looking along direction, z up: the columns right, up and -direction"""
    d = np.array(direction, dtype=float) / exu.cMath.norm(direction)
    right = np.cross(d, [0, 0, 1])
    right /= exu.cMath.norm(right)
    return np.column_stack([right, np.cross(right, d), -d])

oGround = mbs.CreateGround()
markerCamera1 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=exu.HT(rotation=CameraFrame([1, 0, -0.2]), translation=[0.3, 0, 0])))
markerCamera2 = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(rotation=CameraFrame([0, 1, -0.4]), translation=[0, 1.2, 1.3])))
mbs.Assemble()

imageSize = [160, 120] if testIsActive else [640, 480]
viewCamera = 3 #the view of the cameras, without a window
vs = SC.visualizationSettings
vs.general.autoFitScene = False
vs.view0.window.renderWindowSize = [480, 360]
vs.view3.window.renderWindowSize = imageSize
vs.view3.camera.perspective = 0.5
vs.view3.camera.modelCentricView = False #the camera sits at the marker
vs.view3.camera.trackMarkerPosition = [1, 1, 1]
vs.view3.camera.trackMarkerOrientation = [1, 1, 1]
vs.view3.camera.nearFarPlaneOffset = [0.05, 30, 1] #the near plane leaves out what is closer than 5 cm
vs.view3.scene.drawWorldBasis = False
vs.view3.scene.drawCoordinateSystem = 0
vs.view3.window.showComputationInfo = False
vs.raytracer.advanced.showText = False
vs.openGL.light0.shadow = 0.4
SC.renderer.SetModelView(4, list(RotationMatrix2RotationVector(RotationMatrixX(-1.1))), [0, 0, 0])

if modernViews:
    exu.special.userInterface.hiddenRenderWindow = True
    exu.special.renderer.useModern = True
    exu.special.renderer.useSoftwareDevice = os.environ.get('EXUDYN_TEST_SOFTWARE_DEVICE', '0') == '1' #WARP, as the renderer tests
#without a render window (in the test suite, or where no window may open) the raytracer draws the images
started = (modernViews or not testIsActive) and SC.renderer.Start()
useWindow = started and exu.special.renderer.useModern #the legacy renderer draws views with a window only
SC.renderer.EnableView(viewCamera, createWindow=False)

def CameraImage(marker):
    """the image of the camera at marker, drawn into the view of the cameras"""
    vs.view3.camera.trackMarker = marker
    #in a camera-centric view, tan of half the angle of view is perspective * zoom / (half the scene size)
    SC.renderer.SetModelView(0.5 * SC.renderer.GetState(viewID=viewCamera)['maxSceneSize'], [0, 0, 0], [0, 0, 0], viewID=viewCamera)
    return SC.renderer.RedrawAndGetImage(useRaytracer=not useWindow, viewID=viewCamera).astype(int)

def Cameras():
    """the images of camera 1 on the body and of the fixed camera 2"""
    return [CameraImage(markerCamera1), CameraImage(markerCamera2)]

def Share(image, color):
    """the share of the pixels of red, green or blue, lit or in shadow: the channel more than twice the others"""
    c = {'red': 0, 'green': 1, 'blue': 2}[color]
    others = np.maximum(image[:, :, (c + 1) % 3], image[:, :, (c + 2) % 3])
    return float((image[:, :, c] > 2 * others + 20).mean())

start = Cameras()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 100
simulationSettings.timeIntegration.endTime = endTime
simulationSettings.solution.file.write = False
mbs.SolveDynamic(simulationSettings)

end = Cameras()

for (name, images) in [('start', start), ('end', end)]:
    exu.Print('robotCamerasTest:', name, 'camera 1 red/blue', round(Share(images[0], 'red'), 3), round(Share(images[0], 'blue'), 3),
              ', camera 2 green', round(Share(images[1], 'green'), 3))
Check(start[0].shape == (imageSize[1], imageSize[0], 3), 'the images have the size of view 3')
Check(Share(start[0], 'red') > 0.02 and Share(start[0], 'blue') < 0.002, 'camera 1 sees the red brick at the start')
Check(Share(end[0], 'blue') > 0.02 and Share(end[0], 'red') < 0.002, 'camera 1 sees the blue cylinder at the end')
Check(Share(start[1], 'green') > 0.02 and Share(end[1], 'green') > 0.02, 'camera 2 sees the green sphere')

if started:
    SC.renderer.Stop()
if not testIsActive:
    try:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 2, figsize=(10, 7.5))
        for (row, (name, images)) in enumerate([('start', start), ('end', end)]):
            for (column, image) in enumerate(images):
                axes[row, column].imshow(image.astype(np.uint8))
                axes[row, column].set_title('camera ' + str(column + 1) + ', ' + name)
                axes[row, column].axis('off')
        plt.show()
    except ImportError:
        pass

u = float(errors) #the pixels themselves differ between platforms and renderers
exu.Print('robotCamerasTest: failed checks:', errors)
exu.Print('solution of robotCamerasTest=', u)
exu.sys['testResult'] = u
