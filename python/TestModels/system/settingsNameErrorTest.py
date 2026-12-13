#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A setting name that a settings structure does not have raises an AttributeError that names the
#           structure and the setting meant (#3787): a former name under the group it moved to
#           (simulationSettings.solution.writeSolutionToFile) names its current place
#           (simulationSettings.solution.file.write), a name of another group names that group, a misspelled name
#           the closest names of the structure; for reading and for setting, in the simulation and visualization
#           settings. hasattr() and getattr() with a default work as before, and a former name keeps working with
#           its DeprecationWarning, which names the line of the script.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-28
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: it tests them (the check of the current names leaves it out)
import exudyn as exu
import warnings

testIsActive = exu.sys.get('testIsActive', False)

simulationSettings = exu.SimulationSettings()
visualizationSettings = exu.VisualizationSettings()
settings = {'simulationSettings': simulationSettings, 'visualizationSettings': visualizationSettings}

#the path set or read, the value set (None: read), the texts the message must contain
cases = [
    ('simulationSettings.solution.writeSolutionToFile', False, ['SolutionSettings', 'simulationSettings.solution.file.write']),
    ('simulationSettings.solution.solutionWritePeriod', 0.1, ['simulationSettings.solution.file.writePeriod']),
    ('simulationSettings.timeIntegration.linearSolverType', exu.LinearSolverType.EigenSparse, ['simulationSettings.linearSolver.solverType']),
    ('simulationSettings.staticSolver.linearSolverType', None, ['simulationSettings.linearSolver.solverType']),
    ('simulationSettings.timeIntegration.newtonResidualMode', 1, ['simulationSettings.timeIntegration.newton.residualMode']),
    ('simulationSettings.timeIntegration.numberOfStep', 10, ['closest names', 'numberOfSteps']),
    ('simulationSettings.timeIntegration.writePeriod', 0.1, ['simulationSettings.solution.sensors.writePeriod']),
    ('visualizationSettings.contour.outputVariabel', None, ['VSettingsContour', 'outputVariable']),
    ('visualizationSettings.nodes.defaultSizes', 0.1, ['closest names', 'defaultSize']),
    ]

errors = 0
for (path, value, expected) in cases:
    names = path.split('.')
    structure = settings[names[0]]
    for name in names[1:-1]:
        structure = getattr(structure, name)
    message = ''
    try:
        if value is None:
            getattr(structure, names[-1])
        else:
            setattr(structure, names[-1], value)
    except AttributeError as error:
        message = str(error)
    missing = [text for text in expected if text not in message]
    if missing:
        errors += 1
        exu.Print('ERROR:', path, 'gave', repr(message), ', missing', missing)
    elif not testIsActive:
        exu.Print(path, '->', message)

#hasattr and getattr with a default, copies
errors += hasattr(simulationSettings.solution, 'writeSolutionToFile') #False
errors += getattr(simulationSettings.timeIntegration, 'linearSolverType', 7) != 7
simulationSettings.timeIntegration.numberOfSteps = 123
errors += simulationSettings.timeIntegration.numberOfSteps != 123

#a former name works and warns, for the line of this script
warnOnceStored = exu.special.deprecations.warnOnce
exu.special.deprecations.warnOnce = False #it warns also if an earlier model used it
with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter('always')
    simulationSettings.parallel.multithreadedLLimitLoads = 31
exu.special.deprecations.warnOnce = warnOnceStored
deprecationWarnings = [entry for entry in caught if issubclass(entry.category, DeprecationWarning)]
errors += simulationSettings.parallel.multithreadedLowerLimitLoads != 31
errors += len(deprecationWarnings) != 1 or 'settingsNames' in deprecationWarnings[0].filename #the line of the script, not of exudyn

exu.Print('settingsNameErrorTest: errors =', errors)
exu.sys['testResult'] = len(cases) + 10*errors #9 cases, 0 errors
