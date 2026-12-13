#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The equations of motion of a robot exported as C++ and compiled (#3520): the Staubli TX2-90L as a user
#           kinematic tree of UserItemCreator, recorded, written by SymbolicSystem.Export with the Jacobians of the
#           forces and the position of the tool point as an output - a SensorMarker, converted -, compiled by
#           CompileExport and loaded by CompiledSystem. The robot falls from a pose under gravity, held by the
#           PD control of its joints; it is integrated by SolveExplicit on the SymbolicSystem, the reference, and in
#           the compiled code by CompiledSystem.Simulate - RK44 and the generalized-alpha method, all steps without
#           Python. The times and the differences are printed, and the path of the tool point of the compiled run is
#           plotted against the sensor of mbs. Without a C++ compiler the numpy export is used.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import tempfile
import time
import exudyn as exu
from exudyn.itemInterface import SensorMarker
from exudyn.robotics.models import ManipulatorStaubliTX2_90L, LinkDict2Robot
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.systemExport import CompileExport, CompiledSystem
from exudyn.symbolics.solvers import SolveExplicit
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
creator = UserItemCreator(mbs) #user items, whose user functions are recorded

robot = LinkDict2Robot(ManipulatorStaubliTX2_90L())
robot.q0 = np.array([0.3, -0.4, 0.5, 0.2, -0.6, 0.7]) #the initial pose; the control holds the robot at zero
tree = robot.CreateKinematicTree(mbs, userItemCreator=creator)['objectKinematicTree']
mTool = creator.AddKinematicTreeMarker(tree, linkNumber=5, localPosition=[0, 0, 0.1]) #the tool point on the last link
creator.Record()
sTool = mbs.AddSensor(SensorMarker(markerNumber=mTool, outputVariableType=exu.OutputVariableType.Position,
                                   storeInternal=True))
mbs.Assemble()

system = SymbolicSystem(mbs)
exu.Print(system)

#the export: the forces and the mass matrix, their Jacobians for the implicit solver, the tool point as an output
directory = tempfile.mkdtemp()
arguments = {'jacobians': [('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')], 'outputs': {'tool': sTool}}
try:
    files = CompileExport(system.Export(directory, name='TX2', **arguments))
except RuntimeError as error: #no C++ compiler: the vector code of numpy runs the same solvers, without Simulate
    exu.Print('no C++ compiler found, the numpy export is used:', error)
    files = system.Export(directory, name='TX2', language='numpy', **arguments)
compiled = CompiledSystem(files)
exu.Print(compiled)

settings = exu.SimulationSettings()
settings.timeIntegration.numberOfSteps = 1000 #the stiff joint control needs small explicit steps
settings.timeIntegration.endTime = 0.1
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.newton.relativeTolerance = 1e-10
settings.solution.file.write = False
settings.solution.file.writePeriod = 0.001
settings.solution.sensors.writePeriod = 0.001

start = time.time()
reference = SolveExplicit(system, settings, exu.DynamicSolverType.RK44) #the SymbolicSystem, with the sensors of mbs
exu.Print('SolveExplicit on the SymbolicSystem: {:.1f} ms'.format(1e3*(time.time() - start)))
start = time.time()
result = SolveExplicit(compiled, settings, exu.DynamicSolverType.RK44) #the same solver on the compiled equations
exu.Print('SolveExplicit on the CompiledSystem: {:.1f} ms, difference of q {:.1e}'.format(
    1e3*(time.time() - start), np.max(np.abs(result['q'] - reference['q']))))

if compiled.description['language'] == 'C++':
    for solverType in [exu.DynamicSolverType.GeneralizedAlpha, exu.DynamicSolverType.RK44]:
        start = time.time()
        result = compiled.Simulate(settings, solverType) #all steps in the compiled code; the last one, RK44, is kept
        exu.Print('CompiledSystem.Simulate, {}: {:.2f} ms, difference of q to SolveExplicit {:.1e}'.format(
            solverType, 1e3*(time.time() - start), np.max(np.abs(result['q'] - reference['q']))))

tool = compiled.OutputsOfSolution(result)['tool'] #the tool point at the rows of the solution
sensor = mbs.GetSensorStoredData(sTool)
exu.Print('the tool point of the export against the sensor of mbs, difference', np.max(np.abs(tool - sensor[:, 1:])))

#the path of the tool point: the sensor of mbs and the output of the compiled system
mbs.PlotSensor([sTool, np.column_stack([result['time'], tool])], components=[0, 0], componentsX=[1, 1],
               labels=['sensor of mbs, SolveExplicit', 'output of the export, Simulate'],
               xLabel='tool point y', yLabel='tool point x', closeAll=True)
