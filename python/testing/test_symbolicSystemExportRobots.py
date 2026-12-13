#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test infrastructure file
#
# Details:  SymbolicSystem.Export (#3520) on the robots of #3519 as user kinematic trees, compiled: the Staubli TX2-90L
#           (fixed base, 6 coordinates) - the compiled system in SolveExplicit against the SymbolicSystem, the driver
#           of the export against SolveExplicit, the numpy export -, and the quadruped ANYmal on a floating base with
#           Euler parameters (19 coordinates, the norm constraint by CompiledSystem) - SolveExplicit against the
#           SymbolicSystem, SolveGeneralizedAlpha against mbs.SolveDynamic; for both the explicit steps in the compiled
#           code (CompiledSystem.Simulate, the driver) against SolveExplicit; with the exported Jacobians, the
#           generalized-alpha method in the compiled code against SolveGeneralizedAlpha and mbs.SolveDynamic. Skipped
#           where no compiler is found.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-15 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or
#           modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import subprocess

import numpy as np
import pytest

import exudyn as exu
from exudyn.robotics import RobotBase
from exudyn.robotics.models import ManipulatorStaubliTX2_90L, QuadrupedANYmalB, LinkDict2Robot
from exudyn.rigidBodyUtilities import RigidBodyInertia
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.systemExport import CompileExport, CompiledSystem
from exudyn.symbolics.solvers import SolveExplicit, SolveGeneralizedAlpha
from exudyn.symbolics.userItems import UserItemCreator


def Robot(which):
    """the robot as user kinematic tree in a new system; the TX2-90L moving from a pose, ANYmal falling"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs)
    if which == 'TX2':
        robot = LinkDict2Robot(ManipulatorStaubliTX2_90L())
        robot.q0 = np.array([0.3, -0.4, 0.5, 0.2, -0.6, 0.7])
        robot.CreateKinematicTree(mbs, userItemCreator=creator)
    else:
        model = QuadrupedANYmalB()
        robot = LinkDict2Robot(model, initialConfiguration='model')
        robot.base = RobotBase(HT=exu.HT(translation=[0, 0, 1.]))
        base = model['baseInertia']
        inertia = RigidBodyInertia(mass=base['mass'], inertiaTensor=base['inertia'], com=base['COM'],
                                   inertiaTensorAtCOM=True)
        robot.CreateKinematicTree(mbs, floatingBase=inertia, userItemCreator=creator)
    creator.Record()
    mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs)


def Settings(endTime, numberOfSteps):
    settings = exu.SimulationSettings()
    settings.timeIntegration.numberOfSteps = numberOfSteps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.newton.relativeTolerance = 1e-12
    settings.timeIntegration.newton.absoluteTolerance = 1e-12
    settings.solution.file.write = False
    return settings


def Compiled(system, directory, name, driver=False, jacobians=[]):
    files = system.Export(str(directory), name=name, driver=driver, jacobians=jacobians)
    try:
        files = CompileExport(files)
    except RuntimeError as error:
        pytest.skip('no C++ compiler found by setuptools: ' + str(error))
    return (files, CompiledSystem(files))


def test_exportTX2(tmp_path):
    (SC, mbs) = Robot('TX2')
    system = SymbolicSystem(mbs)
    settings = Settings(0.1, 1000) #the stiff joint control needs small steps
    reference = SolveExplicit(system, settings, exu.DynamicSolverType.RK44)
    scale = np.max(np.abs(reference['q_t']))

    numpySystem = CompiledSystem(system.Export(str(tmp_path), name='TX2numpy', language='numpy'))
    result = SolveExplicit(numpySystem, settings, exu.DynamicSolverType.RK44)
    assert np.max(np.abs(result['q_t'] - reference['q_t'])) < 1e-12*scale

    (files, compiled) = Compiled(system, tmp_path, 'TX2', driver=True)
    assert compiled.nODE2 == 6 and compiled.description['patterns']['massMatrix'] is not None
    result = SolveExplicit(compiled, settings, exu.DynamicSolverType.RK44)
    assert np.max(np.abs(result['q'] - reference['q'])) < 1e-13
    assert np.max(np.abs(result['q_t'] - reference['q_t'])) < 1e-12*scale

    for solverType in [exu.DynamicSolverType.RK44, exu.DynamicSolverType.ExplicitEuler]: #the steps in the compiled code
        expected = SolveExplicit(system, settings, solverType)
        result = compiled.Simulate(settings, solverType)
        assert np.max(np.abs(result['time'] - expected['time'])) < 1e-12
        assert np.max(np.abs(result['q'] - expected['q'])) < 1e-13
        assert np.max(np.abs(result['q_t'] - expected['q_t'])) < 1e-12 #the stiff joint control: 1e-13 of round-off

    output = str(tmp_path / 'TX2driver.txt')
    subprocess.run([files['program'], '0.1', '1000', output], check=True)
    driver = np.loadtxt(output)[::100] #SolveExplicit writes every 100th step
    n = system.nODE2
    assert np.max(np.abs(driver[:, 0] - reference['time'])) < 1e-12
    assert np.max(np.abs(driver[:, 1:1 + n] - reference['q'])) < 1e-12
    assert np.max(np.abs(driver[:, 1 + n:] - reference['q_t'])) < 1e-11*scale


def test_exportANYmal(tmp_path):
    (SC, mbs) = Robot('ANYmal')
    system = SymbolicSystem(mbs)
    assert len(system.eulerParameterNodes) == 1
    (files, compiled) = Compiled(system, tmp_path, 'ANYmal', driver=True)
    assert compiled.nAE == 1 and len(compiled.eulerParameterNodes) == 1

    rng = np.random.default_rng(3)
    (q0, q_t0) = system.InitialState()
    for sample in range(3):
        (q, q_t, t) = (q0 + 0.05*rng.standard_normal(system.nODE2), rng.standard_normal(system.nODE2), rng.uniform())
        (z, y) = (rng.standard_normal(1), np.zeros(0))
        f = system.ODE2RHS(q, q_t, t)
        assert np.max(np.abs(compiled.ODE2RHS(q, q_t, t) - f)) < 1e-13*np.max(np.abs(f))
        assert np.max(np.abs(compiled.MassMatrix(q, q_t, t) - system.MassMatrix(q, q_t, t))) < 1e-13
        assert np.max(np.abs(compiled.AlgebraicEquations(q, q_t, y, z, t) - system.AlgebraicEquations(q, q_t, y, z, t))) < 1e-14
        assert np.max(np.abs(compiled.ODE2ReactionForcesLHS(q, q_t, y, z, t)
                             - system.ODE2ReactionForcesLHS(q, q_t, y, z, t))) < 1e-14

    settings = Settings(0.05, 100)
    reference = SolveExplicit(system, settings, exu.DynamicSolverType.RK44)
    result = SolveExplicit(compiled, settings, exu.DynamicSolverType.RK44)
    assert np.max(np.abs(result['q'] - reference['q'])) < 1e-12
    for solverType in [exu.DynamicSolverType.RK44, exu.DynamicSolverType.ExplicitEuler]: #the Euler parameters in C++
        expected = SolveExplicit(system, settings, solverType)
        result = compiled.Simulate(settings, solverType)
        assert np.max(np.abs(result['q'] - expected['q'])) < 1e-12
    output = str(tmp_path / 'ANYmalDriver.txt')
    subprocess.run([files['program'], '0.05', '100', output], check=True)
    driver = np.loadtxt(output)[::20] #SolveExplicit writes every 20th step
    assert np.max(np.abs(driver[:, 1:1 + system.nODE2] - reference['q'])) < 1e-12

    settings = Settings(0.05, 50)
    result = SolveGeneralizedAlpha(compiled, settings)
    mbs.SolveDynamic(settings)
    qExudyn = np.array(mbs.systemData.GetODE2Coordinates())
    assert np.max(np.abs(result['q'][-1] - qExudyn)) < 1e-8*np.max(np.abs(qExudyn))

    (files, compiled) = Compiled(system, tmp_path, 'ANYmalJacobians', jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')])
    result = compiled.Simulate(settings, exu.DynamicSolverType.GeneralizedAlpha) #the Euler parameters constrained
    expected = SolveGeneralizedAlpha(system, settings)
    assert np.max(np.abs(result['q'] - expected['q'])) < 1e-12
    assert np.max(np.abs(result['q'][-1] - qExudyn)) < 1e-8*np.max(np.abs(qExudyn))


def test_exportTX2GeneralizedAlpha(tmp_path):
    (SC, mbs) = Robot('TX2')
    system = SymbolicSystem(mbs)
    (files, compiled) = Compiled(system, tmp_path, 'TX2Jacobians', jacobians=[('ODE2RHS', 'q'), ('ODE2RHS', 'q_t')])
    settings = Settings(0.1, 100)
    expected = SolveGeneralizedAlpha(system, settings)
    result = compiled.Simulate(settings, exu.DynamicSolverType.GeneralizedAlpha)
    assert np.max(np.abs(result['q'] - expected['q'])) < 1e-13
    assert result['newtonIterations'] == expected['newtonIterations']
    mbs.SolveDynamic(settings)
    qExudyn = np.array(mbs.systemData.GetODE2Coordinates())
    assert np.max(np.abs(result['q'][-1] - qExudyn)) < 1e-12
