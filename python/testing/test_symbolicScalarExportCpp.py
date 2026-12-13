#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test infrastructure file
#
# Details:  The C++ of the scalar form of exudyn.symbolics.codeExport (#3523), compiled: a recorded user function with
#           every function and operator of exudyn.symbolic and two lookup tables, and the equations of motion of a
#           user rigid body with a mass point (SymbolicSystem.Equations, the mass matrix as the values of its pattern)
#           are written into one file, compiled as a shared library by the compiler of setuptools and called by
#           ctypes; the values equal those of the recording and of SymbolicSystem. Skipped where no compiler is found.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-15 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or
#           modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import ctypes
import os
import sys

import numpy as np
import pytest

import exudyn as exu
from exudyn.advancedUtilities import CreateSymbolicUserFunction
from exudyn.rigidBodyUtilities import InertiaCuboid
import exudyn.symbolics.codeExport as codeExport
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.userItems import UserItemCreator

esym = exu.symbolic

periodic = esym.LookupTable([0., 1., 4., 2.], 0.5, -0.5, 'periodic')
hold = esym.LookupTable([0., 1., 4., 2.], 0.5, -0.5, 'hold')


def SpringForce(mbs, t, itemNumber, deltaL, deltaL_t, stiffness, damping, force):
    """every function and operator of exudyn.symbolic, IfThenElse and the lookup tables"""
    x = 0.5*deltaL + 0.1
    v = deltaL_t
    terms = [x + v, x - v, x*v, x/(1 + v*v), x == v, x != v, x > v, x >= v, x <= v, x < v, -x, esym.abs(v),
             esym.sign(v), esym.Not(v), esym.round(10*x), esym.ceil(10*x), esym.floor(10*x), esym.sqrt(x), esym.exp(x),
             esym.log(x), esym.sin(x), esym.cos(x), esym.tan(x), esym.asin(x), esym.acos(x), esym.atan(x), esym.sinh(x),
             esym.cosh(x), esym.tanh(x), esym.asinh(v), esym.acosh(1 + x*x), esym.atanh(x), esym.pow(x, 2.5),
             esym.atan2(x, v), esym.mod(-7*x, 0.3), esym.min(x, v), esym.max(x, v), stiffness*x, damping*v, force*t,
             esym.IfThenElse(x > 0.2, stiffness*x, damping*v), esym.isfinite(x), periodic(4*v), periodic.Derivative(v),
             hold(3*v), hold.Derivative(x)]
    result = terms[0]
    for (i, term) in enumerate(terms[1:]):
        result = result + (i + 2)*term
    return result


def RigidBodySystem():
    """a user rigid body on Tait-Bryan angles and a mass point with spring-dampers"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs)
    ground = creator.CreateGround()
    bar = creator.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[0.5, 0.06, 0.04]),
                                  referencePosition=[0.25, 0, 0], gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationRxyz)
    for offset in [[0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]:
        creator.CreateSpringDamper(itemNumbers=[ground, bar], localPosition0=offset, localPosition1=[-0.25, 0, 0],
                                   stiffness=1e4, damping=20)
    point = creator.CreateMassPoint(referencePosition=[0.5, -0.3, 0], mass=0.5, gravity=[0, -9.81, 0])
    creator.CreateSpringDamper(itemNumbers=[bar, point], localPosition0=[0.25, 0, 0], stiffness=500, damping=2)
    creator.Record()
    mbs.variables['creator'] = creator
    mbs.Assemble()
    return (SC, mbs)


def Compile(code, directory, name):
    """the code compiled as a shared library by the compiler of setuptools; None if there is no compiler"""
    try:
        from setuptools._distutils.ccompiler import new_compiler
        from setuptools._distutils.sysconfig import customize_compiler
        compiler = new_compiler()
        customize_compiler(compiler)
        source = os.path.join(directory, name + '.cpp')
        with open(source, 'w') as file:
            file.write(code)
        isMSVC = compiler.compiler_type == 'msvc'
        objects = compiler.compile([source], output_dir=directory,
                                   extra_postargs=['/O2', '/EHsc'] if isMSVC else ['-O2', '-fPIC', '-std=c++11'])
        library = compiler.library_filename(name, lib_type='shared')
        compiler.link_shared_object(objects, library, output_dir=directory, libraries=[] if isMSVC else ['m'],
                                    export_symbols=[name + 'Spring_double', name + 'Equations_double'] if isMSVC else None)
        return ctypes.CDLL(os.path.join(directory, library))
    except Exception as exception: #no compiler, or none that setuptools finds
        print('no C++ compiler:', exception, file=sys.stderr)
        return None


def test_compiledScalarForm(tmp_path):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    spring = CreateSymbolicUserFunction(mbs, SpringForce, 'springForceUserFunction',
                                        itemTypeName='ObjectConnectorSpringDamper')
    springCode = codeExport.Write(spring.GetFlatProgramData(), 'C++', name='CompiledSpring')

    (SC2, mbs2) = RigidBodySystem()
    system = SymbolicSystem(mbs2)
    n = system.nODE2
    equations = system.Equations()
    data = esym.GetFlatProgramData([equations['ODE2RHS'], equations['massMatrix']],
                                   arguments=[equations['q'], equations['q_t'], equations['t']], resultNames=['f', 'M'])
    program = codeExport.WriteScalarProgram(data, 'C++', name='CompiledEquations', sparse=True)
    pattern = program['patterns']['M']
    assert len(pattern) < n*n

    library = Compile(springCode + '\n' + program['code'], str(tmp_path), 'Compiled')
    if library is None:
        pytest.skip('no C++ compiler found by setuptools')

    double = ctypes.c_double
    pointer = ctypes.POINTER(ctypes.c_double)
    Spring = library.CompiledSpring_double
    Spring.argtypes = [double]*7 + [pointer]
    Spring.restype = None
    rng = np.random.default_rng(7)
    for sample in range(10):
        arguments = [rng.uniform(0, 1), 0, rng.uniform(0.1, 0.8), rng.uniform(-1, 1), rng.uniform(1, 10),
                     rng.uniform(0, 1), rng.uniform(-1, 1)]
        result = np.zeros(1)
        Spring(*arguments, result.ctypes.data_as(pointer))
        expected = spring.Evaluate(mbs, *arguments)
        assert abs(result[0] - expected) <= 1e-14*max(1., abs(expected))

    Equations = library.CompiledEquations_double
    Equations.argtypes = [pointer, pointer, double, pointer, pointer]
    Equations.restype = None
    for sample in range(3):
        (q, q_t, t) = (0.1*rng.standard_normal(n), rng.standard_normal(n), rng.uniform())
        f = np.zeros(n)
        values = np.zeros(len(pattern))
        Equations(q.ctypes.data_as(pointer), q_t.ctypes.data_as(pointer), t, f.ctypes.data_as(pointer),
                  values.ctypes.data_as(pointer))
        M = np.zeros((n, n))
        for ((i, j), value) in zip(pattern, values):
            M[i, j] = value
        (fExpected, MExpected) = (system.ODE2RHS(q, q_t, t), system.MassMatrix(q, q_t, t))
        scale = max(np.max(np.abs(fExpected)), np.max(np.abs(MExpected)))
        assert np.max(np.abs(f - fExpected)) <= 1e-13*scale
        assert np.max(np.abs(M - MExpected)) <= 1e-13*scale
