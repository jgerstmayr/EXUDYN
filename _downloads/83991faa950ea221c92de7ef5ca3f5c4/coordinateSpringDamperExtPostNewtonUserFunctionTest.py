#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The postNewtonStepUserFunction of ObjectConnectorCoordinateSpringDamperExt: custom limit stops, whose state
#           - the signed penetration - is data coordinate 0, switched by the postNewtonStepUserFunction with the error
#           of the switch and the step to it, and whose force the springForceUserFunction computes from that state,
#           read by mbs.GetNodeOutput; data coordinate 1 counts the impacts. A mass of 1 kg on a spring at 1 m/s bounces between two damped stops;
#           the custom stops, as Python functions and recorded as symbolic user functions, reproduce the built-in limit
#           stops. A return of the wrong size is refused. The result is the final position and velocity of the
#           built-in model, plus the largest differences of the custom models to it, plus their numbers of impacts,
#           plus the number of refusals.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-04
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
esym = exu.symbolic

(mass, v0, k, d) = (1., 1., 10., 0.5)                      #the mass on its spring-damper
(lower, upper, kStop, dStop) = (-0.08, 0.1, 1e4, 20.)     #the stops
(stepSize, tEnd) = (2e-3, 1.)

#the force of the stops in the frozen state s: as the built-in limit stops, pushing and never pulling
def StopForce(u, v, s):
    return esym.IfThenElse(s > 0, esym.max(0., kStop*(u - upper) + dStop*v),
                           esym.IfThenElse(s < 0, esym.min(0., kStop*(u - lower) + dStop*v), 0.))

def MakeUserFunctions(nData):
    def UFforce(mbs, t, itemNumber, u, v, k, d, offset, vOffset, mu0, mu1, mu2, mu3, mu4):
        state = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0] #the frozen state of the iteration
        return k*(u - offset) + d*(v - vOffset) + StopForce(u, v, state)

    def UFpostNewton(mbs, t, itemNumber, u, v, offset, vOffset, data, data0):
        (state, state0) = (data[0], data0[0])
        newState = esym.IfThenElse(u > upper, u - upper, esym.IfThenElse(u < lower, u - lower, 0.))
        #the error of a switch in this iteration: the force of the penetration that is added or removed
        error = esym.IfThenElse((newState == 0) != (state == 0), kStop*esym.abs(state + newState), 0.)
        #the step to the switch, if a stop is reached or left in the step, as the built-in stops recommend it
        stepSize = t - mbs.systemData.GetTime(exu.ConfigurationType.StartOfStep)
        vSafe = v + esym.IfThenElse(v == 0, 1., 0.)
        stepToSwitch = esym.IfThenElse(state0 != 0, esym.abs(state0/vSafe), esym.max(0., stepSize - esym.abs(newState/vSafe)))
        switchedInStep = ((newState == 0) != (state0 == 0)) * (v != 0) * (stepToSwitch < stepSize)
        impacts = data0[1] + (newState != 0)*(state0 == 0) #a stop reached in this step
        return [error, esym.IfThenElse(switchedInStep, stepToSwitch, -1.), newState, impacts]
    return (UFforce, UFpostNewton)

def Run(variant):
    """variant: 'builtIn', 'Python' or 'symbolic'"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nGround = mbs.AddNode(NodePointGround())
    gStops = [graphics.Brick(centerPoint=[upper + 0.025, 0, 0], size=[0.05, 0.08, 0.08], color=graphics.color.grey),
              graphics.Brick(centerPoint=[lower - 0.025, 0, 0], size=[0.05, 0.08, 0.08], color=graphics.color.grey)]
    mbs.AddObject(ObjectGround(visualization=VObjectGround(graphicsData=gStops)))
    node = mbs.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[v0]))
    mbs.AddObject(ObjectMass1D(nodeNumber=node, mass=mass,
                               visualization=VObjectMass1D(graphicsData=[graphics.Brick(size=[0.05]*3, color=graphics.color.steelblue)])))
    mCoord = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    if variant == 'builtIn':
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=3, initialCoordinates=[0]*3))
        mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                      stiffness=k, damping=d, useLimitStops=True, limitStopsLower=lower, limitStopsUpper=upper,
                      limitStopsStiffness=kStop, limitStopsDamping=dStop))
    else: #the data node of the user functions has any number of data coordinates: the state and the impacts
        nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
        (UFforce, UFpostNewton) = MakeUserFunctions(nData)
        oConnector = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGround, mCoord], nodeNumber=nData,
                                   stiffness=k, damping=d, springForceUserFunction=UFforce, postNewtonStepUserFunction=UFpostNewton))
        if variant == 'symbolic': #recorded after Assemble, which GetNodeOutput needs
            mbs.Assemble()
            recordings = [CreateSymbolicUserFunction(mbs, UFforce, 'springForceUserFunction', oConnector),
                          CreateSymbolicUserFunction(mbs, UFpostNewton, 'postNewtonStepUserFunction', oConnector)]
            mbs.SetObjectParameter(oConnector, 'springForceUserFunction', recordings[0])
            mbs.SetObjectParameter(oConnector, 'postNewtonStepUserFunction', recordings[1])
            mbs.variables['recordings'] = recordings #they live as long as the system
    sPosition = mbs.AddSensor(SensorNode(nodeNumber=node, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
    mbs.Assemble()

    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = tEnd
    simulationSettings.timeIntegration.numberOfSteps = int(round(tEnd/stepSize))
    simulationSettings.timeIntegration.discontinuous.useRecommendedStepSize = True
    simulationSettings.timeIntegration.newton.useModifiedNewton = False
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    simulationSettings.solution.sensors.writePeriod = stepSize
    mbs.SolveDynamic(simulationSettings)
    return (mbs, mbs.GetSensorStoredData(sPosition), float(mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates)),
            float(mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates_t)), mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates))

(mbs, positions, q, v, data) = Run('builtIn')
exu.Print('built-in stops: position', q, ', velocity', v)
testResult = q + v
for variant in ['Python', 'symbolic']:
    (mbsCustom, positionsCustom, qCustom, vCustom, dataCustom) = Run(variant)
    difference = np.max(np.abs(positionsCustom - positions)) if positionsCustom.shape == positions.shape else 1.
    exu.Print(variant + ' stops: largest difference of the positions to the built-in stops', difference,
              ', of the final velocity', abs(vCustom - v), ', impacts', dataCustom[1])
    testResult += difference + abs(vCustom - v) + dataCustom[1]

#a postNewtonStepUserFunction returns [error, recommendedStepSize] and one value per data coordinate
SC = exu.SystemContainer()
mbsWrong = SC.AddSystem()
nGround = mbsWrong.AddNode(NodePointGround())
node = mbsWrong.AddNode(Node1D(referenceCoordinates=[0], initialVelocities=[v0]))
mbsWrong.AddObject(ObjectMass1D(nodeNumber=node, mass=mass))
nData = mbsWrong.AddNode(NodeGenericData(numberOfDataCoordinates=2, initialCoordinates=[0, 0]))
mbsWrong.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mbsWrong.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                                          mbsWrong.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=0))],
                   nodeNumber=nData, stiffness=k, postNewtonStepUserFunction=lambda mbs, t, i, u, v, off, vOff, data, data0: [0., -1.]))
mbsWrong.Assemble()
refused = 0
settingsWrong = exu.SimulationSettings()
settingsWrong.timeIntegration.verboseMode = 0
settingsWrong.solution.file.write = False
try:
    mbsWrong.SolveDynamic(settingsWrong)
except exu.ExudynError as error:
    refused += 1
    exu.Print('refused:', str(error).split('\n')[0])
testResult += refused

exu.Print('solution of coordinateSpringDamperExtPostNewtonUserFunctionTest=', testResult)
exu.sys['testResult'] = testResult

if not testIsActive:
    mbs.SolutionViewer()
