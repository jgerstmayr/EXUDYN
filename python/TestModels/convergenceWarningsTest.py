#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  the warnings of the solvers at their start about combinations that run but likely converge badly
#           (simulationSettings.convergenceWarnings): a unit cube of TET4 under a LoadSurfacePressure with
#           pressureMode = Follower; (1) the dynamic solver with timeIntegration.computeLoadsJacobian = 0 (the default)
#           warns once (event solver.loadsJacobian), naming the load and the setting; (2) no warning with
#           computeLoadsJacobian = 1, with 3 for a load with a user function, with convergenceWarnings = False, with
#           pressureMode = Reference, for the static solver (its default) and for the explicit solver; (3) the static
#           solver with staticSolver.computeLoadsJacobian = False warns. The result is the number of failed checks
#           plus the displacement of the loaded face after the dynamic run.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
import io, contextlib
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM

warnings = exu.diagnostics.warnings
event = 'solver.loadsJacobian'
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('convergenceWarningsTest: FAILED: ' + message)
        failed += 1

def Cube(pressureMode=exu.PressureMode.Follower, loadUserFunction=0):
    """the unit cube, clamped at z = 0, under the pressure on its face z = 1"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType='Tet4')
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, mbs.AddMaterial(MaterialSolidBasic(density=100, youngsModulus=1e4, poissonsRatio=0.3)))
    faces = fem.GetSolidElementFaceNodes(fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])))
    marker = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=faces))
    mbs.AddLoad(LoadSurfacePressure(markerNumber=marker, pressure=10, pressureMode=pressureMode, loadUserFunction=loadUserFunction))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [0, 0, 1]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    mbs.Assemble()
    return mbs, nodes[fem.GetNodeAtPoint([1, 1, 1])]

def Warnings(run, **arguments):
    """the number of warnings of the event that run gives and the printed text, and the result of run"""
    count = warnings.counts.get(event, 0)
    printToConsole = exu.config.printToConsole
    exu.config.printToConsole = True
    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        value = run(**arguments)
    exu.config.printToConsole = printToConsole
    return warnings.counts.get(event, 0) - count, output.getvalue(), value

def Settings(computeLoadsJacobian=0, convergenceWarnings=True, staticLoadsJacobian=True):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.timeIntegration.numberOfSteps = 10
    settings.timeIntegration.endTime = 0.01
    settings.timeIntegration.verboseMode = 0
    settings.staticSolver.verboseMode = 0
    settings.timeIntegration.computeLoadsJacobian = computeLoadsJacobian
    settings.staticSolver.computeLoadsJacobian = staticLoadsJacobian
    settings.convergenceWarnings = convergenceWarnings
    return settings

def Dynamic(solverType=exu.DynamicSolverType.GeneralizedAlpha, cube={}, **arguments):
    mbs, tip = Cube(**cube)
    mbs.SolveDynamic(Settings(**arguments), solverType=solverType)
    return mbs.GetNodeOutput(tip, exu.OutputVariableType.Displacement)[2]

def Static(cube={}, **arguments):
    mbs, tip = Cube(**cube)
    mbs.SolveStatic(Settings(**arguments))
    return mbs.GetNodeOutput(tip, exu.OutputVariableType.Displacement)[2]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the dynamic solver without the Jacobian of the loads warns once, naming the load and what to set
(count, text, result) = Warnings(Dynamic)
exu.Print('the warning:', text.strip())
Check(count == 1, 'one warning of the dynamic solver: ' + str(count))
Check('load 0 (LoadSurfacePressure' in text and 'timeIntegration.computeLoadsJacobian = 1' in text
      and 'convergenceWarnings = False' in text, 'the text of the warning: ' + text)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) no warning
cases = {'computeLoadsJacobian = 1': lambda: Dynamic(computeLoadsJacobian=1),
         'computeLoadsJacobian = 3 with a user function': lambda: Dynamic(computeLoadsJacobian=3,
             cube={'loadUserFunction': lambda mbs, t, load, pressure: pressure}),
         'convergenceWarnings = False': lambda: Dynamic(convergenceWarnings=False),
         'Reference': lambda: Dynamic(cube={'pressureMode': exu.PressureMode.Reference}),
         'the static solver': Static,
         'the explicit solver': lambda: Dynamic(solverType=exu.DynamicSolverType.RK44),
         }
for name, run in cases.items():
    count = Warnings(run)[0]
    Check(count == 0, 'no warning with ' + name + ': ' + str(count))

#with computeLoadsJacobian = 3 a load without user function is not differentiated
count = Warnings(lambda: Dynamic(computeLoadsJacobian=3))[0]
Check(count == 1, 'a warning with computeLoadsJacobian = 3 without user function: ' + str(count))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the static solver without the Jacobian of the loads
(count, text, value) = Warnings(lambda: Static(staticLoadsJacobian=False))
Check(count == 1 and 'staticSolver.computeLoadsJacobian = True' in text, 'the warning of the static solver: ' + str(count) + ', ' + text)

exu.Print('convergenceWarningsTest: failed checks =', failed)
result = failed + result
exu.Print('solution of convergenceWarningsTest=', result)
exu.sys['testResult'] = result
