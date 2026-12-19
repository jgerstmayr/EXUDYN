#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The trace of a SensorUserFunction in the render window (visualizationSettings.sensors.traces): a mass point
#           on a Cartesian spring moves on a circle of 10 mm radius, a user sensor returns its position magnified 20
#           times about the center, and this sensor, listed in listOfPositionSensors, is drawn as a trace of 200 mm
#           radius - as the path of a journal center in the magnified gap of a bearing. A listed sensor of any type is
#           drawn if it stores 3 values; without a list, only the sensors of OutputVariableType Position are drawn.
#           A vector sensor paired with the user sensor is drawn at its positions. Checked on the raytracer image,
#           which RedrawAndGetImage returns without a window, and by the trace lines of each sensor in
#           SC.renderer.GetGraphicsData().
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-13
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
        exu.Print('sensorTraceUserFunctionTest: ' + message)
        testError += 1

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#a mass point on a circle of radius r: the Cartesian spring with omega = sqrt(k/m), started on the circle
r, k, m = 0.01, 100., 1.
omega = np.sqrt(k/m)
oGround = mbs.CreateGround()
oMass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], initialDisplacement=[r, 0, 0],
                            initialVelocity=[0, r*omega, 0], mass=m, gravity=[0, 0, 0])
mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oMass], stiffness=[k, k, k], damping=[0, 0, 0])

magnification = 20
sPosition = mbs.AddSensor(SensorBody(bodyNumber=oMass, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
def UFmagnified(mbs, t, sensorNumbers, factors, configuration):
    p = mbs.GetSensorValues(sensorNumbers[0], configuration)
    return list(magnification*np.array(p)) #about the reference point, the origin
sMagnified = mbs.AddSensor(SensorUserFunction(sensorNumbers=[sPosition], sensorUserFunction=UFmagnified, storeInternal=True))
sTwo = mbs.AddSensor(SensorUserFunction(sensorNumbers=[sPosition], storeInternal=True, #2 values: never a trace
                                        sensorUserFunction=lambda mbs, t, numbers, factors, configuration: [1, 1]))
sVelocity = mbs.AddSensor(SensorBody(bodyNumber=oMass, storeInternal=True, outputVariableType=exu.OutputVariableType.Velocity))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = 2*np.pi/omega #one turn
simulationSettings.timeIntegration.numberOfSteps = 200
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)

#the magnified circle has the radius 0.2; the view shows 0.3 from the center to the top
v = SC.visualizationSettings
v.view0.window.renderWindowSize = [320, 240]
v.view0.window.showComputationInfo = False
v.view0.scene.drawCoordinateSystem = 0
v.view0.scene.drawWorldBasis = False
v.nodes.show = False
v.bodies.show = False
v.connectors.show = False
v.markers.show = False
v.sensors.show = False
traces = v.sensors.traces
traces.showPositionTrace = True
traces.traceColors = [1, 0, 0, 1, 0, 1, 0, 1] #the 1st trace red, the 2nd green
SC.renderer.SetModelView(0.3, [0, 0, 0], [0, 0, 0])

def Image():
    return SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)

def Extent(image, channel):
    """the width in pixels of what is drawn in the color of the channel (0 red, 1 green)"""
    others = [i for i in range(3) if i != channel]
    mask = (image[:, :, channel] > 150) & (image[:, :, others[0]] < 100) & (image[:, :, others[1]] < 100)
    columns = np.nonzero(mask)[1]
    return np.ptp(columns) if len(columns) else 0

def TraceLines(sensorNumber):
    """the number of lines that the sensor draws, from the graphics data"""
    items = SC.renderer.GetGraphicsData()['lines']['items']
    return int(np.sum((items[:, 0] == 0) & (items[:, 1] == int(exu.ItemType.Sensor)) & (items[:, 2] == sensorNumber)))

nRows = len(mbs.GetSensorStoredData(sMagnified)) #a trace has a line between each two stored rows
pixelsPerMeter = 240/0.6
#the user sensor listed: drawn, of the magnified radius
traces.listOfPositionSensors = [sMagnified]
red = Extent(Image(), 0)
Check(abs(red - 2*magnification*r*pixelsPerMeter) < 6, 'the listed user sensor: ' + str(red) + ' pixels')
Check(TraceLines(sMagnified) == nRows-1 and TraceLines(sPosition) == 0, 'the listed user sensor: lines ' + str([TraceLines(sMagnified), TraceLines(sPosition)]))

#no list: the Position sensor only (red, its index 0), the user sensor (green, its index 1) not
traces.listOfPositionSensors = []
image = Image()
red, green = Extent(image, 0), Extent(image, 1)
Check(red < 2*r*pixelsPerMeter + 4 and green == 0, 'without a list: ' + str([red, green]) + ' pixels')
Check(TraceLines(sPosition) == nRows-1 and TraceLines(sMagnified) == 0, 'without a list: lines ' + str([TraceLines(sPosition), TraceLines(sMagnified)]))

#both listed: the Position sensor red and small, the user sensor green and magnified
traces.listOfPositionSensors = [sPosition, sMagnified]
image = Image()
red, green = Extent(image, 0), Extent(image, 1)
Check(red < 2*r*pixelsPerMeter + 4 and abs(green - 2*magnification*r*pixelsPerMeter) < 6, 'both listed: ' + str([red, green]) + ' pixels')
Check(TraceLines(sPosition) == nRows-1 and TraceLines(sMagnified) == nRows-1, 'both listed: lines ' + str([TraceLines(sPosition), TraceLines(sMagnified)]))

#a listed sensor of 2 values is not drawn
traces.listOfPositionSensors = [sTwo]
Check(Extent(Image(), 0) == 0 and TraceLines(sTwo) == 0, 'a sensor of 2 values')

#the velocity vectors at the positions of the user sensor: drawn about the magnified circle
traces.listOfPositionSensors = [sMagnified]
traces.listOfVectorSensors = [sVelocity]
traces.showPositionTrace = False
traces.showVectors = True
traces.showPast = False #the current vector only, at the end of the turn: at [0.2, 0, 0], pointing in +y
traces.vectorScaling = 1
image = Image()
mask = (image[:, :, 0] > 150) & (image[:, :, 1] < 100) & (image[:, :, 2] < 100)
rows, columns = np.nonzero(mask)
Check(len(columns) > 5 and abs(columns.mean() - (160 + magnification*r*pixelsPerMeter)) < 3 and np.ptp(rows) > 0.5*r*omega*pixelsPerMeter,
      'the vector at the user sensor: ' + str([columns.mean() if len(columns) else None, np.ptp(rows) if len(rows) else None]))
Check(TraceLines(sVelocity) == 1 and TraceLines(sMagnified) == 0, 'the vector at the user sensor: lines ' + str([TraceLines(sVelocity), TraceLines(sMagnified)]))

u = testError
exu.Print('solution of sensorTraceUserFunctionTest=', u)

exu.sys['testResult'] = u

if not testIsActive: #both traces, the small one of the mass point red, the magnified one green with the velocity vector
    traces.listOfPositionSensors = [sPosition, sMagnified]
    traces.showPositionTrace = True
    SC.visualizationSettings.general.autoFitScene = False
    SC.renderer.Start()
    SC.renderer.SetModelView(0.3, [0, 0, 0], [0, 0, 0])
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()
