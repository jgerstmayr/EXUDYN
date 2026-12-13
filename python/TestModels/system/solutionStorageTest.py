#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The solution kept in memory (simulationSettings.solution.storeInternal) and mbs.GetSolutionData:
#           (a) a pendulum of a mass point on a distance constraint, with an ODE1 coordinate (a first order lag of
#               its height) and a data coordinate: the rows in memory at the multiples of writePeriod, against the
#               solution file of the same run and against the state at the end;
#           (b) file.append keeps the rows of the previous run, a second run without it clears them;
#           (c) the export settings: without velocities and accelerations the rows are shorter; appended to rows of
#               other sizes, the rows come as a list with their sizes, which SetSolutionState reads;
#           (d) the size limit: the rows stop at internalSizeLimit with a warning, 'auto' then takes the file, and
#               without a file the rows up to the limit;
#           (e) the static solver stores its load steps;
#           (f) ResetSolutionData frees the rows, 'internal' then raises an error.
#           The result is the number of passed checks plus the height of the mass at the end.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-25
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
checks = []
g = 9.81
L = 1.

#a pendulum: a mass point on a distance constraint to the ground, under gravity
ground = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, -1.2, 0], normal=[0, 1, 0], size=3)])
mass = mbs.CreateMassPoint(referencePosition=[L, 0, 0], mass=1, gravity=[0, -g, 0],
                           graphicsDataList=[graphics.Sphere(radius=0.08, color=graphics.color.red, nTiles=16)])
mbs.CreateDistanceConstraint(itemNumbers=[ground, mass], distance=L)
#an ODE1 coordinate: y1_t = (y - y1)/tau, a lag of the height y of the mass
nODE1 = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0], initialCoordinates=[0], numberOfODE1Coordinates=1))
nMass = mbs.GetObject(mass)['nodeNumber']
tau = 0.2
def RHS(mbs, t, itemNumber, q):
    y = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Position)[1]
    return [(y - q[0])/tau]
mbs.AddObject(ObjectGenericODE1(nodeNumbers=[nODE1], rhsUserFunction=RHS))
#a data coordinate
mbs.AddNode(NodeGenericData(numberOfDataCoordinates=1, initialCoordinates=[0.5]))
mbs.Assemble()

tEnd, h, writePeriod = 1., 1e-3, 0.02
def Settings(fileWrite=False, storeInternal=True, append=False):
    settings = exu.SimulationSettings()
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = int(tEnd/h)
    settings.solution.file.writePeriod = writePeriod
    settings.solution.file.write = fileWrite
    settings.solution.file.name = 'solution/solutionStorageTest.txt'
    settings.solution.file.append = append
    settings.solution.storeInternal = storeInternal
    settings.solution.sensors.writePeriod = writePeriod
    return settings
nRowsRun = int(round(tEnd/writePeriod)) + 1 #the initial values and the multiples of writePeriod

#(a) the rows in memory against the file of the same run and the state at the end
mbs.SolveDynamic(Settings(fileWrite=True))
internal = mbs.GetSolutionData('internal')
fromFile = mbs.GetSolutionData('file')
nODE2, nODE1, nAE, nData = 3, 1, 1, 1
columns = [nODE2, nODE2, nODE2, nODE1, nODE1, nAE, nData]
checks += [internal['source'] == 'internal', internal['nRows'] == nRowsRun, list(internal['columnsExported']) == columns,
           internal['nColumns'] == sum(columns), fromFile['source'].endswith('solutionStorageTest.txt'),
           fromFile['nRows'] == nRowsRun, list(fromFile['columnsExported']) == columns]
difference = np.max(np.abs(internal['data'] - fromFile['data']))
times = internal['data'][:, 0]
checks += [difference < 1e-8, np.max(np.abs(times - writePeriod*np.arange(nRowsRun))) < 1e-10]
last = internal['data'][-1]
checks += [np.allclose(last[1:1 + nODE2], mbs.systemData.GetODE2Coordinates()),
           np.allclose(last[1 + 3*nODE2:1 + 3*nODE2 + nODE1], mbs.systemData.GetODE1Coordinates())]
exu.Print('(a) rows', internal['nRows'], 'columns', internal['columnsExported'], 'file difference', difference)
checks += [mbs.GetSolutionData()['source'] == 'internal'] #'auto' prefers the memory
yEnd = float(last[2])

#(b) append keeps the rows of the previous run; a run without append clears them
mbs.SolveDynamic(Settings(append=True))
nAppended = mbs.GetSolutionData()['nRows']
mbs.SolveDynamic(Settings())
nCleared = mbs.GetSolutionData()['nRows']
exu.Print('(b) rows after append', nAppended, 'after a run without append', nCleared)
checks += [nAppended == 2*nRowsRun, nCleared == nRowsRun]

#(c) without velocities, accelerations and algebraic coordinates the rows are shorter
settings = Settings()
settings.solution.file.export.velocities = False
settings.solution.file.export.accelerations = False
settings.solution.file.export.ODE1Velocities = False
settings.solution.file.export.algebraicCoordinates = False
mbs.SolveDynamic(settings)
reduced = mbs.GetSolutionData()
exu.Print('(c) columns', reduced['columnsExported'])
checks += [list(reduced['columnsExported']) == [nODE2, 0, 0, nODE1, 0, 0, nData], reduced['data'].shape == (nRowsRun, 1 + nODE2 + nODE1 + nData)]
#rows of different sizes: the full rows appended to the short ones give a list of rows, each with its sizes
mbs.SolveDynamic(Settings(append=True))
mixed = mbs.GetSolutionData()
exu.Print('(c) rows of different sizes:', type(mixed['data']).__name__, mixed['columnsExported'][0], mixed['columnsExported'][-1])
checks += [isinstance(mixed['data'], list), mixed['nRows'] == 2*nRowsRun, list(mixed['columnsExported'][-1]) == columns,
           len(mixed['data'][0]) == 1 + nODE2 + nODE1 + nData]
SetSolutionState(mbs, mixed, 0) #a short row and a full one into the current state
SetSolutionState(mbs, mixed, mixed['nRows'] - 1)
checks += [np.allclose(mbs.systemData.GetODE2Coordinates(), mixed['data'][-1][1:1 + nODE2])]

#(d) the size limit: the rows stop, 'auto' then takes the file of the run; without a file the rows up to the limit
settings = Settings(fileWrite=True)
settings.solution.internalSizeLimit = 0.002 #MB: about a quarter of the rows
mbs.SolveDynamic(settings)
limited = mbs.GetSolutionData('internal')
auto = mbs.GetSolutionData()
exu.Print('(d) rows at the limit', limited['nRows'], ', auto takes', auto['source'])
nLimited = limited['nRows']
checks += [0 < nLimited < nRowsRun, auto['source'] != 'internal', auto['nRows'] == nRowsRun]
settings.solution.file.write = False
mbs.SolveDynamic(settings)
checks += [mbs.GetSolutionData()['nRows'] == nLimited]

#(e) the static solver stores its load steps: a mass on a spring, in a system of its own
mbsStatic = SC.AddSystem()
groundStatic = mbsStatic.CreateGround()
massStatic = mbsStatic.CreateMassPoint(referencePosition=[0, -1, 0], mass=1, gravity=[0, -g, 0])
mbsStatic.CreateCartesianSpringDamper(itemNumbers=[groundStatic, massStatic], stiffness=[1000]*3)
mbsStatic.Assemble()
staticSettings = Settings()
staticSettings.staticSolver.numberOfLoadSteps = 4
staticSettings.staticSolver.verboseMode = 0
mbsStatic.SolveStatic(staticSettings)
static = mbsStatic.GetSolutionData()
exu.Print('(e) static rows', static['nRows'], 'columns', static['columnsExported'])
checks += [static['nRows'] == 5, list(static['columnsExported']) == [3, 0, 0, 0, 0, 0, 0]]

#(f) ResetSolutionData frees the rows
mbs.ResetSolutionData()
raised = False
try:
    mbs.GetSolutionData('internal')
except Exception as error:
    raised = 'no rows of the solution are stored in memory' in str(error)
checks += [raised]

#the pendulum again, to be shown from memory
mbs.SolveDynamic(Settings())
if not testIsActive:
    mbs.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(yEnd, 6))
exu.Print('solution of solutionStorageTest=', u)
exu.sys['testResult'] = u
