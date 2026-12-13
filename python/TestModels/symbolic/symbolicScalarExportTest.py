#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The scalar form of the flat program (#3523): exudyn.symbolics.codeExport.Scalarize writes the vector and
#           matrix operations as operations on numbers, WriteScalarProgram writes them as C++ (Write(data, 'C++')) or
#           as Python of scalar statements (Write(data, 'numpy', scalar=True)), which Numba compiles. Recorded user
#           functions - a scalar one with every function and operator of exudyn.symbolic, a conditional one, a vector
#           and a matrix one - and expressions with lookup tables: the scalar Python
#           computes what the recording computes, at random arguments; a matrix as the values of its pattern equals
#           the full matrix. The equations of motion of a user rigid body with a mass point, connectors and loads
#           (SymbolicSystem.Equations) in the scalar form equal the forces and the mass matrix of SymbolicSystem. The
#           C++ code has a function template and a function of double; the refusals of the formats. If Numba is
#           installed (it is optional), the scalar Python compiled by it gives the same values.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-15
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.advancedUtilities import CreateSymbolicUserFunction
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
import exudyn.symbolics.codeExport as codeExport
import exudyn.cMath as cMath
import numpy as np
esym = exu.symbolic

try:
    import numba #optional; the result of the test does not depend on it
except ImportError:
    numba = None

def SpringForce(mbs, t, itemNumber, deltaL, deltaL_t, stiffness, damping, force):
    """every function and operator of exudyn.symbolic but IfThenElse, isfinite and the lookup table"""
    x = 0.5*deltaL + 0.1
    v = deltaL_t
    terms = [x + v, x - v, x*v, x/(1 + v*v), x == v, x != v, x > v, x >= v, x <= v, x < v, -x, esym.abs(v),
             esym.sign(v), esym.Not(v), esym.round(10*x), esym.ceil(10*x), esym.floor(10*x), esym.sqrt(x), esym.exp(x),
             esym.log(x), esym.sin(x), esym.cos(x), esym.tan(x), esym.asin(x), esym.acos(x), esym.atan(x), esym.sinh(x),
             esym.cosh(x), esym.tanh(x), esym.asinh(v), esym.acosh(1 + x*x), esym.atanh(x), esym.pow(x, 2.5),
             esym.atan2(x, v), esym.mod(-7*x, 0.3), esym.min(x, v), esym.max(x, v), stiffness*x, damping*v, force*t]
    result = terms[0]
    for (i, term) in enumerate(terms[1:]):
        result = result + (i + 2)*term
    return result

def SpringForceConditional(mbs, t, itemNumber, deltaL, deltaL_t, stiffness, damping, force):
    x = 0.5*deltaL + 0.1
    return esym.IfThenElse(x > 0.2, stiffness*x, damping*deltaL_t) + esym.isfinite(x)*force

def Force(mbs, t, itemNumber, q, q_t):
    """the vector operations: matrix times vector, vector times matrix, scalar product, norm, components"""
    A = esym.Matrix([[esym.cos(q[0]), 0, 1], [0, 2, esym.sin(q[1])], [1, 0, 3]])
    v = A @ q - np.multiply(q_t, np.array([1., 2., 3.]))
    w = q @ A
    return -v + (q @ q_t)*w - 0.5*q.multiply(q_t) + esym.Vector([q.NormL2(), v[1]*w[2], q_t[2]])

def MassMatrix(mbs, t, itemNumber, q, q_t):
    """the matrix operations: products, transposed, a number matrix, a component; zeros, which the pattern leaves out"""
    G = esym.Matrix([[esym.cos(q[1]), esym.sin(q[2]), 0], [-esym.sin(q[2]), esym.cos(q[1]), 0], [0, 0, 1]])
    J = esym.Matrix(np.diag([1., 2., 3.]))
    M = G.T @ J @ G + 0.1*G - (-G)
    return M + M[0, 1]*J

SC = exu.SystemContainer()
mbs = SC.AddSystem()
node = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0]*3, initialCoordinates=[0]*3, initialCoordinates_t=[0]*3,
                                   numberOfODE2Coordinates=3))
body = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[node]))
recorded = [(SpringForce, 'springForceUserFunction', 'ObjectConnectorSpringDamper', 'scalar'),
            (SpringForceConditional, 'springForceUserFunction', 'ObjectConnectorSpringDamper', 'scalar'),
            (Force, 'forceUserFunction', body, 'vector'),
            (MassMatrix, 'massMatrixUserFunction', body, 'vector')]

rng = np.random.default_rng(5)
def Arguments(kind):
    """random arguments of a user function, where all functions of SpringForce are defined"""
    if kind == 'scalar':
        return [None, rng.uniform(0, 1), 0, rng.uniform(0.1, 0.8), rng.uniform(-1, 1), rng.uniform(1, 10),
                rng.uniform(0, 1), rng.uniform(-1, 1)]
    return [None, rng.uniform(0, 1), 0, rng.uniform(-1, 1, 3), rng.uniform(-1, 1, 3)]

failed = 0      #the number of failed checks
largestDifference = 0.
numbaChecked = 0
def Difference(value, expected):
    """the largest difference, relative to the values"""
    expected = np.array(expected, dtype=float)
    scale = max(1., float(np.max(np.abs(expected))))
    return float(np.max(np.abs(np.array(value, dtype=float) - expected)))/scale

for (function, name, item, kind) in recorded:
    if isinstance(item, str):
        uf = CreateSymbolicUserFunction(mbs, function, name, itemTypeName=item)
    else:
        uf = CreateSymbolicUserFunction(mbs, function, name, item)
    data = uf.GetFlatProgramData()
    Scalar = codeExport.ToFunction(data, 'numpy', scalar=True)
    Compiled = codeExport.ToFunction(data, 'numpy', scalar=True, jit=numba.njit) if numba is not None else None
    for sample in range(5):
        arguments = Arguments(kind)
        expected = uf.Evaluate(mbs, *arguments[1:])
        largestDifference = max(largestDifference, Difference(Scalar(*arguments), expected))
        if Compiled is not None:
            largestDifference = max(largestDifference, Difference(Compiled(*arguments), expected))
            numbaChecked += 1
    #C++: a function template and a function of double of the same name
    code = codeExport.Write(data, 'C++', name='Spring')
    failed += int('template<typename Real>\nvoid Spring(' not in code or 'extern "C" void Spring_double(' not in code)

#a matrix as the values of its pattern: the zeros of G are left out
uf = CreateSymbolicUserFunction(mbs, MassMatrix, 'massMatrixUserFunction', body)
data = uf.GetFlatProgramData()
program = codeExport.WriteScalarProgram(data, 'Python', name='Sparse', sparse=True)
space = {}
exec(program['code'], space)
pattern = program['patterns'][data['results'][0]['name']]
arguments = Arguments('vector')
full = np.array(uf.Evaluate(mbs, *arguments[1:]))
values = space['Sparse'](*arguments)
failed += int(len(pattern) >= 9 or len(pattern) != len(values))
largestDifference = max(largestDifference, Difference(values, [full[i, j] for (i, j) in pattern]))
failed += int(np.max(np.abs([full[i, j] for i in range(3) for j in range(3) if (i, j) not in pattern])) != 0)

#expressions: lookup tables, a condition, a scalar product
x = esym.Real('x', 0.3)
y = esym.Real('y', -1.2)
periodic = esym.LookupTable([0., 1., 4., 2.], 0.5, -0.5, 'periodic')
hold = esym.LookupTable([0., 1., 4., 2.], 0.5, -0.5, 'hold')
a = esym.Vector([x, 2*x])
b = esym.Vector([y, 2*y])
expressions = [periodic(x) + periodic.Derivative(y)*x + hold(3*y) + hold.Derivative(x), esym.IfThenElse(y > x, (a @ b)*x, a[1]) + esym.isfinite(y)]
data = esym.GetFlatProgramData(expressions, arguments=[x, y], resultNames=['e', 'f'])
Scalar = codeExport.ToFunction(data, 'numpy', scalar=True)
for (xValue, yValue) in [(0.3, -1.2), (-0.1, 0.7), (0.3, 0.3)]:
    x.SetValue(xValue)
    y.SetValue(yValue)
    largestDifference = max(largestDifference, Difference(Scalar(xValue, yValue), [e.Evaluate() for e in expressions]))
failed += int('ExportLookupTable(' not in codeExport.Write(data, 'C++'))

#the equations of motion of a system in the scalar form
SC2 = exu.SystemContainer()
mbs2 = SC2.AddSystem()
creator = UserItemCreator(mbs2)
L = 0.5
ground = creator.CreateGround()
bar = creator.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[L, 0.06, 0.04]).Translated([0.02, 0.01, 0]),
                              referencePosition=[0.5*L, 0, 0], referenceRotationMatrix=RotationMatrixZ(0.2),
                              initialAngularVelocity=[0, 0.5, 1], gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationRxyz)
for offset in [[0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]:
    creator.CreateSpringDamper(itemNumbers=[ground, bar], localPosition0=offset, localPosition1=[-0.5*L, 0, 0],
                               stiffness=1e4, damping=20)
creator.CreateTorsionalSpringDamper(itemNumbers=[ground, bar], position=[0, 0, 0], axis=[1, 0, 0], stiffness=50, damping=1,
                                    unlimitedRotations=False)
point = creator.CreateMassPoint(referencePosition=[L, -0.3, 0], mass=0.5, gravity=[0, -9.81, 0])
creator.CreateSpringDamper(itemNumbers=[bar, point], localPosition0=[0.5*L, 0, 0], stiffness=500, damping=2)
creator.CreateForce(itemNumber=bar, localPosition=[0.2, 0, 0.01], loadVector=[0, 1, 0.5], bodyFixed=True)
creator.Record()
mbs2.variables['creator'] = creator
mbs2.Assemble()
system = SymbolicSystem(mbs2)
n = system.nODE2
equations = system.Equations()
data = esym.GetFlatProgramData([equations['ODE2RHS'], equations['massMatrix']],
                               arguments=[equations['q'], equations['q_t'], equations['t']], resultNames=['f', 'M'])
python = codeExport.WriteScalarProgram(data, 'Python', name='Equations', sparse=True)
cpp = codeExport.WriteScalarProgram(data, 'C++', name='Equations', sparse=True)
failed += int(python['operations'] != cpp['operations'] or python['patterns'] != cpp['patterns'])
space = {}
exec(python['code'], space)
patternM = python['patterns']['M']
for sample in range(3):
    (q, q_t, t) = (0.1*rng.standard_normal(n), rng.standard_normal(n), rng.uniform())
    (f, values) = space['Equations'](q, q_t, t)
    M = np.zeros((n, n))
    for ((i, j), value) in zip(patternM, values):
        M[i, j] = value
    scale = max(np.max(np.abs(system.ODE2RHS(q, q_t, t))), np.max(np.abs(system.MassMatrix(q, q_t, t))))
    largestDifference = max(largestDifference, max(np.max(np.abs(f - system.ODE2RHS(q, q_t, t))),
                                                   np.max(np.abs(M - system.MassMatrix(q, q_t, t))))/scale)
exu.Print('equations of motion:', n, 'coordinates,', python['operations'], 'scalar operations, the mass matrix',
          len(patternM), 'of', n*n, 'entries')

#the refusals
for (call, arguments) in [(codeExport.Write, (data, 'sympy', True, '', False, True)),
                          (codeExport.ToFunction, (data, 'C++')),
                          (codeExport.WriteScalarProgram, (data, 'Fortran'))]:
    try:
        call(*arguments)
        failed += 1
    except ValueError:
        pass

exu.Print('largest difference of the scalar form to the recordings, relative:', largestDifference)
exu.Print('compiled by Numba and checked at', numbaChecked, 'arguments' if numba is not None else 'arguments (numba not installed)')
exu.Print('failed checks:', failed)
u = failed + int(largestDifference > 1e-13)
exu.Print('solution of symbolicScalarExportTest=', u)

exu.sys['testResult'] = u
