#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The graphics of a solution state without a window: a mass point falls; the rows of its solution file are
#           set into the Visualization configuration with SetSolutionState, and SC.renderer.GetGraphicsData and
#           SC.renderer.RedrawAndGetImage(useRaytracer=True) draw them, not the current state - images of a
#           stored solution. A row set into the current state is drawn with the time of the row in the label
#           'time = ...', the same image as of the row in the Visualization configuration. Writing the current state,
#           or a new solve, draws the current state again.
#           The result is the number of passed checks plus the height of the sphere drawn at the first row.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-23
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.basicUtilities import LoadSolutionFile, SetSolutionState, OutputFilePath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.5], size=2)])
mass = mbs.CreateMassPoint(referencePosition=[0, 0, 1], mass=1, gravity=[0, 0, -9.81],
                           graphicsDataList=[graphics.Sphere(radius=0.1, color=graphics.color.red, nTiles=12)])
mbs.Assemble()

settings = exu.SimulationSettings()
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.endTime = 0.4
settings.timeIntegration.numberOfSteps = 40
settings.solution.file.writePeriod = 0.1
settings.solution.file.name = 'solution/visualizationStateGraphicsTest.txt'
mbs.SolveDynamic(settings)
solution = LoadSolutionFile(OutputFilePath(settings.solution.file.name), verbose=False) #where the solver wrote it

def SphereHeight():
    """the height of the sphere of the mass point in the graphics data"""
    spheres = SC.renderer.GetGraphicsData()['spheres']
    select = (spheres['items'][:, 1] == int(exu.ItemType.Object)) & (spheres['items'][:, 2] == int(mass))
    return float(spheres['points'][select][0][2])

checks = []
zEnd = mbs.GetObjectOutputBody(mass, exu.OutputVariableType.Position)[2]
checks.append(abs(SphereHeight() - zEnd) < 1e-6)           #after the solve: the current state

SetSolutionState(mbs, solution, 0, exu.ConfigurationType.Visualization)
zFirst = SphereHeight()
checks.append(abs(zFirst - 1) < 1e-6)                       #the first row, not the current state
SC.visualizationSettings.view0.window.renderWindowSize = [120, 90]
SC.renderer.SetState({'centerPoint': [0, 0, 0.5], 'maxSceneSize': 2, 'zoom': 1})
image0 = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)
SetSolutionState(mbs, solution, solution['nRows'] - 1, exu.ConfigurationType.Visualization)
image1 = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)
checks.append(np.abs(image0 - image1).sum() > 0)            #two rows, two images
checks.append(abs(SphereHeight() - zEnd) < 1e-6)            #the last row

SetSolutionState(mbs, solution, 1)                          #a row into the current state, with its time
checks.append(abs(mbs.systemData.GetTime() - solution['data'][1][0]) < 1e-12)
imageCurrent = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)
SetSolutionState(mbs, solution, 1, exu.ConfigurationType.Visualization)
imageVisualization = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)
checks.append(np.abs(imageCurrent - imageVisualization).sum() == 0) #the same image, also the label 'time = ...'

mbs.systemData.SetODE2Coordinates([0, 0, -0.2], exu.ConfigurationType.Current)
checks.append(abs(SphereHeight() - 0.8) < 1e-6)             #the current state written: drawn again

exu.Print('sphere at the first row', zFirst, ', checks', checks)
u = float(sum(checks) + round(zFirst, 6))
exu.Print('solution of visualizationStateGraphicsTest=', u)
exu.sys['testResult'] = u

if not testIsActive:
    mbs.SolutionViewer(solution)
