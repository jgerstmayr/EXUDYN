#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The names of the values of a sensor, componentNames: a SensorUserFunction with three values named
#           'mu', 'h0' and 'eps' appears with these names in the legend of PlotSensor and of a scope of the render
#           window; a sensor without names keeps the generated names ('PositionY', 'name[0]'). A number of names
#           different from the number of values is refused at the start of the simulation and by PlotSensor.
#           The scope legend is checked in the raytracer image, which RedrawAndGetImage returns without a window.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.itemInterface import SensorBody, SensorUserFunction
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('sensorComponentNamesTest: ' + message)
        testError += 1

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[1, 0, 0], mass=1, gravity=[0, -9.81, 0])
mbs.CreateSpringDamper(itemNumbers=[oGround, oMass], stiffness=100, damping=0.5)
sPosition = mbs.AddSensor(SensorBody(name='mass', bodyNumber=oMass, storeInternal=True,
                                     outputVariableType=exu.OutputVariableType.Position))

#three values of one sensor, each with its name
def UFbearing(mbs, t, sensorNumbers, factors, configuration):
    p = mbs.GetSensorValues(sensorNumbers[0], configuration)
    return [0.01*p[0], 1 + p[1], p[0]*p[1]]

sBearing = mbs.AddSensor(SensorUserFunction(name='bearing', sensorNumbers=[sPosition], sensorUserFunction=UFbearing,
                                            storeInternal=True, componentNames=['mu', 'h0', 'eps']))
Check(mbs.GetSensor(sPosition)['componentNames'] == [], 'the default is not an empty list')
Check(mbs.GetSensor(sBearing)['componentNames'] == ['mu', 'h0', 'eps'], 'the names are not stored')

#a single string is not a list of names
try:
    mbs.AddSensor(SensorBody(bodyNumber=oMass, componentNames='x', writeToFile=False))
    Check(False, 'a string is taken as componentNames')
except Exception:
    pass
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 1
simulationSettings.timeIntegration.numberOfSteps = 200
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.verboseMode = 0

#a number of names other than the number of values: refused at the start of the simulation
mbs.SetSensorParameter(sBearing, 'componentNames', ['mu', 'h0'])
try:
    mbs.SolveDynamic(simulationSettings)
    Check(False, 'two names for three values are not refused')
except exu.ExudynError as error:
    Check('componentNames' in str(error), 'the error does not name componentNames: ' + str(error))
mbs.SetSensorParameter(sBearing, 'componentNames', ['mu', 'h0', 'eps'])
mbs.SolveDynamic(simulationSettings)

#PlotSensor: the names in the legend; without names the generated ones, as before
import matplotlib.pyplot as plt
[_, _, ax, _] = mbs.PlotSensor(sensorNumbers=[sBearing]*3 + [sPosition], components=[0, 1, 2, 1], closeAll=True)
labels = ax.get_legend_handles_labels()[1]
Check(labels == ['bearing, mu', 'bearing, h0', 'bearing, eps', 'mass, PositionY'], 'PlotSensor labels: ' + str(labels))
mbs.SetSensorParameter(sBearing, 'componentNames', ['mu'])
try:
    mbs.PlotSensor(sensorNumbers=sBearing, components=0, closeAll=True)
    Check(False, 'PlotSensor takes one name for three values')
except ValueError as error:
    Check('componentNames' in str(error), 'the PlotSensor error does not name componentNames: ' + str(error))
plt.close('all')

#the scope legend in the raytracer image: the model is not drawn, so that only the scope differs from the background
v = SC.visualizationSettings
v.view0.window.renderWindowSize = [960, 720]
v.view0.window.showComputationInfo = False
v.view0.scene.drawCoordinateSystem = 0
v.view0.scene.drawWorldBasis = False
v.nodes.show = False
v.bodies.show = False
v.connectors.show = False
v.sensors.show = False
v.loads.show = False
window = v.view0.window
window.showScopes = True
window.scope0.sensors = [[sBearing, -1]]
SC.renderer.ZoomAll()

def ScopeRegion():
    """the pixels of scope 0 at its default place, the top right third of the image"""
    return SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)[3:237, 643:957]

def LegendLeft(region, regionWithoutLegend):
    """the first column where the legend changes the scope: the left edge of the legend"""
    columns = np.nonzero(np.any(region != regionWithoutLegend, axis=(0, 2)))[0]
    return int(columns[0]) if len(columns) else region.shape[1]

window.scope0.showLegend = False
withoutLegend = ScopeRegion()
window.scope0.showLegend = True
mbs.SetSensorParameter(sBearing, 'componentNames', [])
generated = LegendLeft(ScopeRegion(), withoutLegend)      #bearing[0], bearing[1], bearing[2]
mbs.SetSensorParameter(sBearing, 'componentNames', ['frictionCoefficient', 'filmThickness', 'eccentricity'])
named = LegendLeft(ScopeRegion(), withoutLegend)          #bearing-frictionCoefficient, ...
mbs.SetSensorParameter(sBearing, 'componentNames', ['mu', 'h0', 'ep'])
short = LegendLeft(ScopeRegion(), withoutLegend)          #bearing-mu, ..., as long as bearing[0]
mbs.SetSensorParameter(sBearing, 'componentNames', ['m', 'h'])  #not one per value: the generated names
mismatch = LegendLeft(ScopeRegion(), withoutLegend)
exu.Print('legend left edges: generated', generated, 'named', named, 'short', short, 'mismatch', mismatch)
Check(generated < withoutLegend.shape[1] and named < generated - 20, 'the long names do not widen the legend')
Check(short == generated and mismatch == generated, 'names of the same length change the legend width')
mbs.SetSensorParameter(sBearing, 'componentNames', ['mu', 'h0', 'eps'])

#run directly: the model with the named components in the scope of the render window
if not testIsActive:
    window.renderWindowSize = [1024, 768]
    window.showComputationInfo = True
    v.bodies.show = True
    v.connectors.show = True
    v.nodes.show = True
    v.nodes.drawSimplified = False
    simulationSettings.timeIntegration.endTime = 10
    simulationSettings.timeIntegration.numberOfSteps = 2000
    simulationSettings.timeIntegration.realtime.active = not exu.special.userInterface.suppressRenderer
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    mbs.SolveDynamic(simulationSettings)
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

u = testError
exu.Print('solution of sensorComponentNamesTest=', u)

exu.sys['testResult'] = u
