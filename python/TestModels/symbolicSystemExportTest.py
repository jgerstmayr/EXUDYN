#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  SymbolicSystem.Export (#3520): the equations of motion of a rigid body and a mass point with spring-dampers,
#           one stiffness a named parameter, written as numpy and as C++ files that run without Exudyn. CompiledSystem
#           loads them - the numpy file, and the C++ compiled by CompileExport where a compiler is found - and
#           SolveExplicit integrates them as the SymbolicSystem; the parameter is set in the compiled system; the
#           explicit steps run in the compiled code (CompiledSystem.Simulate) and in the driver of the C++ export, a
#           program on its own; the refusals. Run directly, the
#           SolutionViewer shows the motion.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import subprocess
import tempfile
import exudyn as exu
import exudyn.graphics as graphics
from exudyn.rigidBodyUtilities import InertiaCuboid
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.systemExport import CompileExport, CompiledSystem
from exudyn.symbolics.solvers import SolveExplicit, SolveGeneralizedAlpha
import numpy as np
esym = exu.symbolic

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
k = esym.Real('k', 500., scope=mbs) #a named parameter: an input p of the exported functions

creator = UserItemCreator(mbs)
ground = creator.CreateGround()
bar = creator.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.5, 0.06, 0.04]),
                              referencePosition=[0.25, 0, 0], gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationRxyz,
                              graphicsDataList=[graphics.Brick(size=[0.5, 0.06, 0.04], color=graphics.color.steelblue)])
for offset in [[0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]:
    creator.CreateSpringDamper(itemNumbers=[ground, bar], localPosition0=offset, localPosition1=[-0.25, 0, 0],
                               stiffness=1e4, damping=20)
point = creator.CreateMassPoint(referencePosition=[0.5, -0.3, 0], mass=0.5, gravity=[0, -9.81, 0],
                                graphicsDataList=[graphics.Sphere(radius=0.03, color=graphics.color.red)])
creator.CreateSpringDamper(itemNumbers=[bar, point], localPosition0=[0.25, 0, 0], stiffness=k, damping=2)
creator.Record()
mbs.Assemble()
system = SymbolicSystem(mbs, parameters=creator.parameterBindings)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('symbolicSystemExportTest: FAILED: ' + message)
        failed += 1

settings = exu.SimulationSettings()
settings.timeIntegration.numberOfSteps = 200
settings.timeIntegration.endTime = 0.2
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
reference = SolveExplicit(system, settings, exu.DynamicSolverType.RK44)
scale = np.max(np.abs(reference['q_t']))

directory = tempfile.mkdtemp() #the files of the exports
rng = np.random.default_rng(1)
def Compare(compiled, tolerance, what):
    """the forces and the mass matrix at random states, the parameter set in both, and the solution"""
    for sample in range(3):
        (q, q_t, t) = (0.1*rng.standard_normal(system.nODE2), rng.standard_normal(system.nODE2), rng.uniform())
        f = system.ODE2RHS(q, q_t, t)
        Check(np.max(np.abs(compiled.ODE2RHS(q, q_t, t) - f)) <= tolerance*np.max(np.abs(f)), what + ': ODE2RHS')
        Check(np.max(np.abs(compiled.MassMatrix(q, q_t, t) - system.MassMatrix(q, q_t, t))) <= tolerance, what + ': mass matrix')
    for value in [800., 500.]:
        (system.SetParameterValues({'k': value}), compiled.SetParameterValues({'k': value}))
        f = system.ODE2RHS(q, q_t, t)
        Check(np.max(np.abs(compiled.ODE2RHS(q, q_t, t) - f)) <= tolerance*np.max(np.abs(f)), what + ': parameter k')
    result = SolveExplicit(compiled, settings, exu.DynamicSolverType.RK44)
    difference = np.max(np.abs(result['q_t'] - reference['q_t']))/scale
    exu.Print(what + ': SolveExplicit against the SymbolicSystem, relative difference of the velocities', difference)
    Check(difference <= 10*tolerance, what + ': SolveExplicit')

#numpy: the vector code of GetFlatProgram, loaded as a CompiledSystem
files = system.Export(directory, name='BarNumpy', language='numpy')
numpySystem = CompiledSystem(files)
exu.Print(numpySystem)
Compare(numpySystem, 1e-12, 'numpy export')

#C++: the scalar form, the header with the pattern of the mass matrix, the driver
files = system.Export(directory, name='Bar', driver=True)
Check(sorted(files) == ['description', 'driver', 'header', 'source'], 'the files of the C++ export')
with open(files['header']) as file:
    header = file.read()
Check('static const int Bar_nODE2 = 9;' in header and 'Bar_massMatrix_rows[]' in header
      and 'extern "C" void Bar_ODE2RHS_massMatrix_double(' in header, 'the header')
try:
    files = CompileExport(files)
except RuntimeError as error: #no compiler found: the result does not depend on it
    exu.Print('no C++ compiler, the compiled export is not checked:', error)
    files = None
if files is not None:
    compiled = CompiledSystem(files)
    Compare(compiled, 1e-14, 'C++ export')
    simulated = compiled.Simulate(settings, exu.DynamicSolverType.RK44) #all steps in the compiled code
    difference = np.max(np.abs(simulated['q_t'] - reference['q_t']))/scale
    exu.Print('CompiledSystem.Simulate against SolveExplicit, relative difference of the velocities', difference)
    Check(difference < 1e-12, 'Simulate')
    output = os.path.join(directory, 'driver.txt')
    subprocess.run([files['program'], '0.2', '200', output], check=True)
    driver = np.loadtxt(output)[::10] #SolveExplicit writes every 10th step
    difference = np.max(np.abs(driver[:, 1 + system.nODE2:] - reference['q_t']))/scale
    exu.Print('the driver against SolveExplicit, relative difference of the velocities', difference)
    Check(difference < 1e-12, 'the driver')

#the Jacobians of the forces by q and q_t, and the generalized-alpha method in the compiled code
jacobians = [('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')]
numpySystem = CompiledSystem(system.Export(directory, name='BarJacobiansNumpy', language='numpy', jacobians=jacobians))
(q, q_t) = (0.1*rng.standard_normal(system.nODE2), rng.standard_normal(system.nODE2))
def CompareJacobians(compiled, what):
    for (factor_q, factor_q_t) in [(1., 0.), (0., 1.)]:
        J = system.ODE2ResidualLHSJacobian(q, q_t, None, 0.3, factor_q, factor_q_t, 0.)
        difference = np.max(np.abs(compiled.ODE2ResidualLHSJacobian(q, q_t, None, 0.3, factor_q, factor_q_t, 0.) - J))
        Check(difference <= 1e-14*np.max(np.abs(J)), what + ': the Jacobian, factors ' + str((factor_q, factor_q_t)))
CompareJacobians(numpySystem, 'numpy export')
settingsImplicit = exu.SimulationSettings()
settingsImplicit.timeIntegration.numberOfSteps = 200
settingsImplicit.timeIntegration.endTime = 0.2
settingsImplicit.timeIntegration.verboseMode = 0
settingsImplicit.timeIntegration.newton.relativeTolerance = 1e-12
settingsImplicit.timeIntegration.newton.absoluteTolerance = 1e-12
settingsImplicit.solution.file.write = False
referenceImplicit = SolveGeneralizedAlpha(system, settingsImplicit)
files = system.Export(directory, name='BarJacobians', jacobians=jacobians)
try:
    files = CompileExport(files)
except RuntimeError as error:
    files = None
if files is not None:
    compiled = CompiledSystem(files)
    CompareJacobians(compiled, 'C++ export')
    simulated = compiled.Simulate(settingsImplicit, exu.DynamicSolverType.GeneralizedAlpha) #Newton in the compiled code
    difference = np.max(np.abs(simulated['q'] - referenceImplicit['q']))
    exu.Print('CompiledSystem.Simulate, generalized-alpha, against SolveGeneralizedAlpha, difference of q', difference)
    Check(difference < 1e-12 and simulated['newtonIterations'] == referenceImplicit['newtonIterations'], 'Simulate GeneralizedAlpha')

#refused: an unknown result, another language, a driver with other results, a Jacobian of another result
for (arguments, what) in [({'results': ['forces']}, 'an unknown result'), ({'language': 'Fortran'}, 'a language'),
                          ({'driver': True, 'results': ['ODE2RHS']}, 'a driver without the mass matrix'),
                          ({'jacobians': [('massMatrix', 'q')]}, 'a Jacobian of the mass matrix'),
                          ({'results': ['massMatrix'], 'jacobians': jacobians}, 'Jacobians without ODE2RHS')]:
    try:
        system.Export(directory, name='Refused', **arguments)
        Check(False, 'refused: ' + what)
    except ValueError:
        pass

if not testIsActive: #the motion, through mbs
    settings.solution.file.write = True
    settings.solution.file.writePeriod = 0.002
    SolveExplicit(system, settings, exu.DynamicSolverType.RK44)
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = failed
exu.Print('solution of symbolicSystemExportTest=', u)
exu.sys['testResult'] = u
