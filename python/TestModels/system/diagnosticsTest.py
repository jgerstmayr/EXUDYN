#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.diagnostics, the counts and records of what happened in a run: a mass point slides along a fixed
#           cable of two elements with ObjectJointSliding2D and leaves its end (itemWarnings, printed once), a
#           connector of a distance that the initial position violates (solver), and a deprecated name
#           (deprecation). The counts, the records with the time of the step and the system, the summary, the report
#           levels and Reset() are checked.
#           Run alone, it shows the model in the SolutionViewer.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import warnings
from math import isnan
testIsActive = exu.sys.get('testIsActive', False)
diag = exu.diagnostics

errors = 0 #the number of failed checks

def Check(condition, text):
    global errors
    if not condition:
        errors += 1
        exu.Print('diagnosticsTest: FAILED:', text)

diag.Reset()
Check(not diag.HasEvents(), 'no events after Reset()')

SC = exu.SystemContainer()
mbs = SC.AddSystem()
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[1, 0, -0.1], size=3)])

#a cable of two elements along x, fixed at both nodes and in the middle
L = 1.
nElements = 2
lElem = L/nElements
nodes = [mbs.AddNode(Point2DS1(referenceCoordinates=[i*lElem, 0, 1, 0])) for i in range(nElements + 1)]
cables = [mbs.AddObject(Cable2D(length=lElem, massPerLength=0.1, bendingStiffness=10, axialStiffness=1e4,
                                nodeNumbers=[nodes[i], nodes[i + 1]])) for i in range(nElements)]
nGround = mbs.AddNode(NodePointGround())
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
for node in nodes:
    for coordinate in range(4):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=coordinate))],
                                           visualization=VCoordinateConstraint(show=False)))

#a mass point that slides along the cable at 2 m/s and leaves its end at t = 0.25
s0 = 0.5
nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[s0, 0], initialVelocities=[2, 0]))
oPoint = mbs.AddObject(MassPoint2D(nodeNumber=nPoint, mass=0.1,
                                   visualization=VMassPoint2D(graphicsData=[graphics.Sphere(radius=0.03, color=graphics.color.red)])))
mPoint = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oPoint))
cableMarkers = [mbs.AddMarker(MarkerBodyCable2DCoordinates(bodyNumber=c)) for c in cables]
nData = mbs.AddNode(NodeGenericData(initialCoordinates=[1, s0], numberOfDataCoordinates=2))
oSlider = mbs.AddObject(ObjectJointSliding2D(markerNumbers=[mPoint, cableMarkers[1]], slidingMarkerNumbers=cableMarkers,
                                             slidingMarkerOffsets=[i*lElem for i in range(nElements)], nodeNumber=nData, useClassicalFormulation=False))

#a second mass point on a distance of 0.2 to the ground, placed at 0.25: the initial position violates the constraint
nPoint2 = mbs.AddNode(NodePoint2D(referenceCoordinates=[0.25, -0.5]))
oPoint2 = mbs.AddObject(MassPoint2D(nodeNumber=nPoint2, mass=0.1,
                                    visualization=VMassPoint2D(graphicsData=[graphics.Sphere(radius=0.03, color=graphics.color.blue)])))
mbs.AddObject(DistanceConstraint(markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground, localPosition=[0, -0.5, 0])),
                                               mbs.AddMarker(MarkerBodyPosition(bodyNumber=oPoint2))], distance=0.2))
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
tEnd = 0.4
simulationSettings.timeIntegration.numberOfSteps = 400
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.verboseMode = 1 #prints the summary of the events at the end
simulationSettings.timeIntegration.generalizedAlpha.projectInitialVelocities = False
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.005

diag.solver.reportLevel = 1 #also the records
mbs.SolveDynamic(simulationSettings)

warnings_ = diag.itemWarnings.counts
Check(warnings_.get('endOfChain', 0) > 0, 'the sliding joint left the end of the chain: ' + str(warnings_))
records = diag.itemWarnings.GetRecords() #reportLevel 2 by default: stored and printed once
Check(len(records) == warnings_.get('endOfChain', 0), 'a record per event: ' + str(len(records)))
first = records[0] if records else {}
Check(first.get('item') == 'ObjectJointSliding2D' and first.get('itemNumber') == int(oSlider), 'the item of the record: ' + str(first))
Check(first.get('systemNumber') == 0, 'the system of the record: ' + str(first))
Check(abs(first.get('time', 0) - 0.25) < 0.02, 'the time of the first record, when the point leaves the cable: ' + str(first.get('time')))
Check(first.get('value', 0) > lElem, 'the value of the record, the sliding coordinate beyond the element: ' + str(first.get('value')))

solverRecords = diag.solver.GetRecords()
Check(diag.solver.counts.get('initialConstraintsViolations', 0) == 1, 'one violation of the initial constraints: ' + str(diag.solver.counts))
Check(len(solverRecords) == 1 and isnan(solverRecords[0]['time']), 'the record of the violation, before the first step: ' + str(solverRecords))

#a deprecated name: counted as source.name, also when its warning is not shown
with warnings.catch_warnings():
    warnings.simplefilter('ignore')
    m = exu.special.solver.multiThreadingLoadBalancing
Check(diag.deprecation.counts.get('settings.special.solver.multiThreadingLoadBalancing', 0) == 1, 'the deprecated name: ' + str(diag.deprecation.counts))

summary = diag.Summary()
Check(set(summary.keys()) == {'itemWarnings', 'solver', 'deprecation'}, 'the categories of the summary: ' + str(summary))
Check('itemWarnings: endOfChain' in diag.Summary(asText=True), 'the summary as text')
nEvents = diag.itemWarnings.numberOfEvents + diag.solver.numberOfEvents + diag.deprecation.numberOfEvents
exu.Print('diagnosticsTest: errors', errors, ', events', nEvents, ', summary', summary)

#reportLevel 0 counts only, and Reset() clears everything
diag.itemWarnings.reportLevel = 0
diag.Reset()
simulationSettings.timeIntegration.verboseMode = 0
mbs.SolveDynamic(simulationSettings)
Check(diag.itemWarnings.counts.get('endOfChain', 0) == warnings_.get('endOfChain', 0), 'the same count in the second run')
Check(len(diag.itemWarnings.GetRecords()) == 0, 'no records with reportLevel 0')
diag.itemWarnings.reportLevel = 2 #the default
diag.solver.reportLevel = 0
diag.Reset()

if not testIsActive:
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

exu.sys['testResult'] = errors + warnings_.get('endOfChain', 0)
