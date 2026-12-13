#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The scopes of the render window (#3237): visualizationSettings.view0.window.showScopes and scope0, scope1,
#           scope2 with their sensors as rows [sensorY, componentY] or [sensorY, componentY, sensorX, componentX,
#           mbsNumber]; drawn by the raytracer into its image, which RedrawAndGetImage returns without a window.
#           Without sensor lists the scopes show the first sensors that store their values, one per scope, with all
#           components; a sensor without storeInternal and a minMaxY beside the values show no line; a scope
#           over another sensor draws its line. The static graphics of SC.renderer.scopes: a line, a point and a text
#           drawn in their view and scope, clipped to the plot, cleared, and wrong items refused. The label of the
#           vertical axis: given, or the output variable shared by the lines, drawn upwards left of the tick labels.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import SensorBody
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('scopeTest: ' + message)
        testError += 1

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, gravity=[0, -9.81, 0])
mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], stiffness=100, damping=0.5)
sPosition = mbs.AddSensor(SensorBody(bodyNumber=oMass, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
sVelocity = mbs.AddSensor(SensorBody(bodyNumber=oMass, storeInternal=True, outputVariableType=exu.OutputVariableType.Velocity))
sNotStored = mbs.AddSensor(SensorBody(bodyNumber=oMass, writeToFile=False, outputVariableType=exu.OutputVariableType.Acceleration))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 2
simulationSettings.timeIntegration.numberOfSteps = 1000
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)

#the settings: three scopes per view, the sensors as rows of 2 or 5 integers
window = SC.visualizationSettings.view0.window
Check(not window.showScopes and list(window.scope0.sensors) == [], 'defaults')
Check(np.allclose(window.scope0.location, [[2/3, 0], [1, 1/3]]) and np.allclose(window.scope2.location, [[2/3, 2/3], [1, 1]])
      and window.scope0.xResolution == 1, 'locations')
look = SC.visualizationSettings.sensors.scopes #the look of all scopes (#3251)
Check(np.allclose(look.axesColor, [0.1, 0.1, 0.1, 1]) and look.fontSizeFactor == 0.75 and window.scope0.xLabel == 'time (s)',
      'colors and labels')
window.scope1.sensors = [[sVelocity, 1, sPosition, 1, 0]]
Check(window.scope1.sensors == [[1, 1, 0, 1, 0]], 'rows of 5: ' + str(window.scope1.sensors))
try:
    window.scope1.sensors = [[0, 1], [0, 1, 2]]
    Check(False, 'rows of different length not refused')
except Exception:
    pass
window.scope1.sensors = []

#the images: the model is not drawn, so that only the scopes differ from the background
v = SC.visualizationSettings
v.view0.window.renderWindowSize = [480, 360]
v.view0.window.showComputationInfo = False
v.view0.scene.drawCoordinateSystem = 0
v.view0.scene.drawWorldBasis = False
v.nodes.show = False
v.bodies.show = False
v.connectors.show = False
v.sensors.show = False
v.loads.show = False
v.markers.show = False
SC.renderer.ZoomAll()

def Image():
    return SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)

def Region(image, j):
    """the pixels of scope j at its default place; the rows of the image go down from the top"""
    return image[int(360*j/3)+3:int(360*(j+1)/3)-3, int(480*2/3)+3:480-3]

def Colored(region):
    """pixels of a line: a color, not a grey"""
    return int(np.sum(np.ptp(region, axis=2) > 80))

background = Image()
Check(np.ptp(background.reshape((-1, 3)), axis=0).max() == 0, 'the image without scopes is not uniform')

#without sensor lists: the stored position and velocity, one per scope, with all their components
window.showScopes = True
image = Image()
Check(Colored(Region(image, 0)) > 50 and Colored(Region(image, 1)) > 50, 'automatic: lines missing')
Check(np.array_equal(Region(image, 2), Region(background, 2)), 'automatic: the third scope has no sensor')
Check(np.any(Region(image, 0) != Region(background, 0)), 'automatic: no scope drawn')

#a sensor without storeInternal shows no line; the others do
window.scope0.sensors = [[sNotStored, 0]]
window.scope1.sensors = [[sPosition, 0], [sVelocity, -1]]
image = Image()
Check(Colored(Region(image, 0)) == 0, 'a sensor without storeInternal is drawn')
Check(Colored(Region(image, 1)) > 50, 'position and velocity are not drawn')

#a minMaxY beside the values: nothing of the lines is inside, and without the legend nothing is colored
window.scope1.minMaxY = [100, 200]
window.scope1.showLegend = False
Check(Colored(Region(Image(), 1)) == 0, 'minMaxY: the lines are not clipped')
window.scope1.minMaxY = [0, 0]
window.scope1.showLegend = True

#the velocity over the position
window.scope0.sensors = []
window.scope1.sensors = []
window.scope2.sensors = [[sVelocity, 1, sPosition, 1, 0]]
image = Image()
Check(Colored(Region(image, 2)) > 30 and np.array_equal(Region(image, 0), Region(background, 0)), 'over another sensor')

#the label of the vertical axis, drawn upwards left of the tick labels: automatic for the components of one output
#variable, none for two variables
def LabelPixels(region):
    """the rows and columns of the dark pixels (the axes color) in the strip left of the tick labels"""
    strip = region[:, 0:14]
    rows, columns = np.nonzero(strip.max(axis=2) < 100)
    return rows, columns
window.scope2.sensors = []
window.scope1.sensors = [[sPosition, 0], [sPosition, 1]]
rows, columns = LabelPixels(Region(Image(), 1))
Check(len(rows) > 20 and np.ptp(rows) > 3*np.ptp(columns), 'the automatic vertical label Position is not drawn')
window.scope1.yLabel = 'y (m)'
rowsGiven, columnsGiven = LabelPixels(Region(Image(), 1))
Check(len(rowsGiven) > 10 and np.ptp(rowsGiven) < np.ptp(rows), 'the given label is not drawn instead')
def FrameColumn(region):
    """the left line of the frame of the plot: the first column dark over more than half of the height"""
    dark = np.sum(region.max(axis=2) < 100, axis=0)
    return int(np.argmax(dark > 0.5*region.shape[0]))
frameWithLabel = FrameColumn(Region(Image(), 1))
window.scope1.yLabel = ''
window.scope1.sensors = [[sPosition, 0], [sVelocity, 0]]
frameWithoutLabel = FrameColumn(Region(Image(), 1))
Check(frameWithLabel > frameWithoutLabel + 5, 'a label for two output variables, or no space for the label')
window.scope1.sensors = []

#static graphics in the coordinates of the graph (SC.renderer.scopes): the sensor line far below the zoom, so that
#only the static items are colored; outside the zoom they are clipped
window.scope2.sensors = []
window.scope0.sensors = [[sPosition, 1]]
window.scope0.minMaxY = [100, 200]
window.scope0.showLegend = False
plain = Image()
scopes = SC.renderer.scopes
scopes.SetGraphics([{'type': 'Line', 'points': [[0, 150], [2, 150]], 'color': [1, 0, 0, 1], 'width': 3}])
Check(Colored(Region(Image(), 0)) > 50, 'a static line is not drawn')
scopes.SetGraphics([{'type': 'Line', 'points': [[0, 300], [2, 300]], 'color': [1, 0, 0, 1]},
                    {'type': 'Point', 'position': [1, 50], 'color': [0, 0, 1, 1]}])
Check(Colored(Region(Image(), 0)) == 0, 'static items outside the zoom are not clipped')
scopes.SetGraphics({'type': 'Point', 'position': [1, 150], 'color': [0, 0, 1, 1], 'radius': 6})
Check(Colored(Region(Image(), 0)) > 10, 'a static point is not drawn')
scopes.SetGraphics({'type': 'Text', 'position': [0.5, 150], 'text': 'limit', 'size': 1.5})
image = Image()
Check(Colored(Region(image, 0)) == 0 and np.any(Region(image, 0) != Region(plain, 0)), 'a static text is not drawn')
scopes.AddGraphics([{'type': 'Line', 'points': [[0, 150], [2, 150]], 'color': [1, 0, 0, 1], 'view': 1}, #another view, another scope
                    {'type': 'Line', 'points': [[0, 150], [2, 150]], 'color': [1, 0, 0, 1], 'scope': 1}])
Check(Colored(Region(Image(), 0)) == 0, 'a static item of another view or scope is drawn')
items = scopes.GetGraphics()
Check(len(items) == 3 and items[0]['front'] and items[1]['view'] == 1 and items[2]['scope'] == 1 and items[2]['width'] == -1
      and items[2]['name'] == '' and not items[2]['front'], 'GetGraphics: ' + str(items))
scopes.ClearGraphics(view=0, scope=0)
Check(len(scopes.GetGraphics()) == 2, 'ClearGraphics of a view and a scope')
scopes.ClearGraphics()
Check(scopes.GetGraphics() == [] and np.array_equal(Image(), plain), 'ClearGraphics')
for wrong in [{'type': 'Line', 'points': [[0, 1]]}, {'type': 'Text', 'position': [0, 0], 'text': 'a', 'radius': 3},
              {'type': 'Circle', 'position': [0, 0]}, {'type': 'Point', 'position': [0, 0], 'scope': 3}]:
    try:
        scopes.AddGraphics(wrong)
        Check(False, 'not refused: ' + str(wrong))
    except exu.ExudynError:
        pass
Check(scopes.GetGraphics() == [], 'a refused item is added')
window.scope0.minMaxY = [0, 0]
window.scope0.showLegend = True
window.scope0.sensors = []

#run directly: the model with the scopes in the render window, the first two sensors in the automatic mode
if not testIsActive:
    window.scope2.sensors = []
    window.renderWindowSize = [1024, 768]
    window.showComputationInfo = True
    v.bodies.show = True
    v.connectors.show = True
    v.markers.show = True
    v.nodes.show = True
    v.nodes.drawSimplified = False
    simulationSettings.timeIntegration.endTime = 10
    simulationSettings.timeIntegration.numberOfSteps = 10000
    simulationSettings.timeIntegration.realtime.active = not exu.special.userInterface.suppressRenderer
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    mbs.SolveDynamic(simulationSettings)
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

u = testError
exu.Print('solution of scopeTest=', u)

exu.sys['testResult'] = u
