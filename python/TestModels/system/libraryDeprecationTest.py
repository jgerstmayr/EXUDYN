#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A deprecated function or argument of the Python library warns like the deprecations of the C++
#           side (#2807): a DeprecationWarning at the line of the script that uses it, once per session
#           and name - every time with exu.special.deprecations.warnOnce = False -, and each use counted
#           in exu.diagnostics.deprecation as 'library.name'. graphics.BrickXYZ is a deprecated function,
#           bodyNumbers of the Create functions a deprecated argument (#2863), as verbose of
#           ReadNodalCoordinatesFromAnsysTxt and FEMmodel.ReadNodalCoordinatesFromAnsys, and bodyOrNodeList is not
#           accepted; graphics.Brick, which uses BrickXYZ inside, is not deprecated and records nothing.
#           The deprecated functions of the module and the containers (exudyn.SolveDynamic,
#           SetWithSparseMatrixCSR, AttachToRenderEngine, ...) warn the same way, counted as 'functions.name'.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: it tests them (the check of the current names leaves it out)
import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np
import warnings
import os

testIsActive = exu.sys.get('testIsActive', False)

def Uses(name):
    return exu.diagnostics.deprecation.counts.get('library.' + name, 0)

def FromThisScript(caught):
    """the warnings point at this script, not into the package"""
    return all(os.sep + 'exudyn' + os.sep not in entry.filename for entry in caught)

errors = 0
deprecations = exu.special.deprecations
warnOnceStored = deprecations.warnOnce

#a deprecated function
used = Uses('graphics.BrickXYZ')
graphics.Brick(centerPoint=[0,0,0], size=[1,1,1]) #uses BrickXYZ inside: no use of a deprecated name
if Uses('graphics.BrickXYZ') != used:
    errors += 1
nWarnings = []
for warnOnce in [True, False]:
    deprecations.warnOnce = warnOnce
    deprecations.Reset()
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter('always')
        for i in range(3):
            graphics.BrickXYZ(0, 0, 0, 1, 1, 1)
    caught = [entry for entry in caught if issubclass(entry.category, DeprecationWarning)]
    nWarnings.append(len(caught))
    if not FromThisScript(caught) or any('graphics.BrickXYZ is deprecated' not in str(entry.message) for entry in caught):
        errors += 1
if nWarnings != [1, 3] or Uses('graphics.BrickXYZ') != used + 6:
    errors += 1

#a deprecated argument, reported for the Create function that was called
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
b0 = mbs.CreateMassPoint(referencePosition=[1,0,0], mass=1)
used = Uses('MainSystem.CreateSpringDamper.bodyNumbers')
deprecations.warnOnce = False
with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter('always')
    mbs.CreateSpringDamper(bodyNumbers=[oGround, b0], stiffness=100)
caught = [entry for entry in caught if issubclass(entry.category, DeprecationWarning)]
deprecations.warnOnce = warnOnceStored
exu.Print('bodyNumbers:', [str(entry.message) for entry in caught])
if len(caught) != 1 or not FromThisScript(caught) or Uses('MainSystem.CreateSpringDamper.bodyNumbers') != used + 1:
    errors += 1

#the argument verbose of the Ansys node readers, which has no effect, reported for the function and for the method
from exudyn.FEM import FEMmodel, ReadNodalCoordinatesFromAnsysTxt
nodesFile = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'testData', 'ansys', 'gapNumbersNodes.txt')
used = [Uses('FEM.importAnsys.ReadNodalCoordinatesFromAnsysTxt.verbose'), Uses('FEMmodel.ReadNodalCoordinatesFromAnsys.verbose')]
fem = FEMmodel()
deprecations.warnOnce = False
with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter('always')
    positions = ReadNodalCoordinatesFromAnsysTxt(nodesFile, verbose=False)
    fem.ReadNodalCoordinatesFromAnsys(nodesFile, verbose=True)
    ReadNodalCoordinatesFromAnsysTxt(nodesFile) #without verbose: no warning
caught = [entry for entry in caught if issubclass(entry.category, DeprecationWarning)]
deprecations.warnOnce = warnOnceStored
exu.Print('verbose:', [str(entry.message) for entry in caught])
if (len(caught) != 2 or not FromThisScript(caught) or np.max(np.abs(positions - fem.GetNodePositionsAsArray())) != 0
    or [Uses('FEM.importAnsys.ReadNodalCoordinatesFromAnsysTxt.verbose'), Uses('FEMmodel.ReadNodalCoordinatesFromAnsys.verbose')]
        != [used[0] + 1, used[1] + 1]):
    errors += 1

#the deprecated functions of the module and the containers warn the same way, counted as 'functions.name'
def FunctionUses():
    return sum(count for (name, count) in exu.diagnostics.deprecation.counts.items() if name.startswith('functions.'))

mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 2
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.solution.file.write = False
used = FunctionUses()
deprecations.warnOnce = False
with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter('always')
    exu.SolveDynamic(mbs, simulationSettings)
    matrix = exu.MatrixContainer()
    matrix.SetWithSparseMatrixCSR(2, 2, [[0, 0, 1.], [1, 1, 2.]])
    SC.AttachToRenderEngine()
    SC.DetachFromRenderEngine()
    SC.renderer.Detach()
caught = [entry for entry in caught if issubclass(entry.category, DeprecationWarning)]
deprecations.warnOnce = warnOnceStored
exu.Print('functions:', len(caught), 'warnings')
if len(caught) != 5 or not FromThisScript(caught) or FunctionUses() != used + 5:
    errors += 1

#an argument that is not accepted any more says what to use
try:
    mbs.CreateSpringDamper(bodyOrNodeList=[oGround, b0], stiffness=100)
    errors += 1
except TypeError as error:
    if 'use itemNumbers' not in str(error):
        errors += 1

exu.Print('libraryDeprecationTest: warnings', nWarnings, ', errors', errors)
u = sum(nWarnings) + errors
exu.Print('solution of libraryDeprecationTest=', u)

exu.sys['testResult'] = u
