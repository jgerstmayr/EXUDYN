#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Logarithmic axes of the scopes of the render window: logX and logY of
#           visualizationSettings.view0.window.scope0, here y = x^2 and y = x - 1 over x from 0.01 to 100, as user
#           function sensors over time. On log-log axes x^2 is a straight line of slope 2, the decades are equally
#           spaced, x - 1 is left out where it is <= 0, and the static graphics of SC.renderer.scopes are placed by
#           their values; checked on the raytracer image, which RedrawAndGetImage returns without a window.
#           A Stribeck curve (friction coefficient over speed) or the eccentricity over the Sommerfeld number of a
#           journal bearing are drawn the same way.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import SensorUserFunction
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('scopeLogAxesTest: ' + message)
        testError += 1

#x runs over 4 decades, from 0.01 to 100, in 4 seconds
def XValue(t):
    return 10**(t - 2)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=1, gravity=[0, 0, 0])
sX = mbs.AddSensor(SensorUserFunction(name='x', storeInternal=True, writeToFile=False,
                                      sensorUserFunction=lambda mbs, t, numbers, factors, configuration: [XValue(t)]))
sY = mbs.AddSensor(SensorUserFunction(name='y', storeInternal=True, writeToFile=False,
                                      sensorUserFunction=lambda mbs, t, numbers, factors, configuration: [XValue(t)**2, XValue(t) - 1]))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 4
simulationSettings.timeIntegration.numberOfSteps = 400
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)

#one scope over the whole window: x^2 (red) and x - 1 (green) over x, on log-log axes
v = SC.visualizationSettings
window = v.view0.window
Check(not window.scope0.logX and not window.scope0.logY, 'defaults')
window.renderWindowSize = [480, 360]
window.showComputationInfo = False
v.view0.scene.drawCoordinateSystem = 0
v.view0.scene.drawWorldBasis = False
v.nodes.show = False
v.bodies.show = False
v.markers.show = False
v.sensors.show = False
window.showScopes = True
scope = window.scope0
scope.location = [[0, 0], [1, 1]]
scope.sensors = [[sY, 0, sX, 0, 0], [sY, 1, sX, 0, 0]]
scope.minMaxX = [0.01, 100]
scope.minMaxY = [1e-4, 1e4]
scope.logX = True
scope.logY = True
scope.showLegend = False
scope.xLabel = 'x'
scope.yLabel = 'y'
SC.renderer.ZoomAll()

def Image():
    return SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)

def Red(image):
    return (image[:, :, 0] > 180) & (image[:, :, 1] < 90) & (image[:, :, 2] < 90)

def Green(image):
    return (image[:, :, 1] > 90) & (image[:, :, 0] < 70) & (image[:, :, 2] < 70)

def PlotArea(image):
    """the columns and rows of the frame of the plot area: dark over more than half of the width or height"""
    dark = image.max(axis=2) < 100
    columns = np.nonzero(np.sum(dark, axis=0) > 0.5*image.shape[0])[0]
    rows = np.nonzero(np.sum(dark, axis=1) > 0.5*image.shape[1])[0]
    return columns.min(), columns.max(), rows.min(), rows.max()

def GridColumns(image, top, bottom, left, right):
    """the columns of the vertical grid lines inside the plot area: darker than the background over most of its height"""
    brightness = np.median(image[top+3:bottom-3, left+3:right-2].sum(axis=2), axis=0)
    columns = np.nonzero(brightness < brightness.max() - 20)[0] + left + 3
    groups = np.split(columns, np.nonzero(np.diff(columns) > 1)[0] + 1) #a grid line may be two pixels wide
    return [g.mean() for g in groups if len(g)]

def StraightnessOfRed(image):
    """the largest distance in pixels of the red line from the line fitted through it, and its slope"""
    rows, columns = np.nonzero(Red(image))
    fit = np.polyfit(columns, rows, 1)
    return np.max(np.abs(np.polyval(fit, columns) - rows)), fit[0]

#log-log: x^2 is a straight line of slope 2 (8 decades over 4), the decades of x are equally spaced
image = Image()
left, right, top, bottom = PlotArea(image)
deviation, slope = StraightnessOfRed(image)
decadeSlope = -slope*((right - left)/4)/((bottom - top)/8) #8 decades of y over the height, 4 of x over the width
Check(deviation < 2.5 and abs(decadeSlope - 2) < 0.05, 'x^2 on log-log axes: deviation ' + str(deviation) + ', slope ' + str(decadeSlope))
grid = GridColumns(image, top, bottom, left, right)
spacing = (right - left)/4
Check(len(grid) == 3 and np.max(np.abs(np.array(grid) - left - spacing*np.array([1, 2, 3]))) < 2,
      'the grid of the decades 0.1, 1, 10: ' + str(grid) + ' in ' + str([left, right]))

#x - 1 is left out for x <= 1: the green line starts at the grid line of x = 1
green = np.nonzero(Green(image))[1]
Check(len(green) > 50 and abs(green.min() - (left + 2*spacing)) < 3, 'x - 1 left out below 1: ' + str(green.min() if len(green) else None))

#linear y: x^2 is bent
scope.logY = False
deviationLinear, slope = StraightnessOfRed(Image())
Check(deviationLinear > 10*deviation, 'x^2 on a linear y axis is straight')
scope.logY = True

#static graphics in values: a point at (1, 1) in the center of the plot area, a point at x = -1 left out
look = SC.renderer.scopes
look.SetGraphics([{'type': 'Point', 'position': [1, 1], 'color': [0, 0, 1, 1], 'radius': 6, 'front': True},
                  {'type': 'Point', 'position': [-1, 1], 'color': [0, 0, 1, 1], 'radius': 6, 'front': True}])
image = Image()
rows, columns = np.nonzero((image[:, :, 2] > 180) & (image[:, :, 0] < 90) & (image[:, :, 1] < 90))
Check(len(columns) > 10 and abs(columns.mean() - 0.5*(left + right)) < 2 and abs(rows.mean() - 0.5*(top + bottom)) < 2
      and np.ptp(columns) < 16, 'the static point at (1, 1)')
look.ClearGraphics()

#the automatic range on log axes is fitted to the positive values in the logarithm; the image differs from the given one
scope.minMaxX = [0, 0]
scope.minMaxY = [0, 0]
image = Image()
deviationAutomatic, slope = StraightnessOfRed(image)
Check(deviationAutomatic < 2.5, 'automatic range: x^2 is not straight, ' + str(deviationAutomatic))

#run directly: the scope in the render window; while the simulation is idle, the mouse wheel zooms and a drag moves
#the curves in the logarithms, a double click resets them
if not testIsActive:
    scope.showLegend = True
    window.renderWindowSize = [1024, 768]
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

u = testError
exu.Print('solution of scopeLogAxesTest=', u)

exu.sys['testResult'] = u
