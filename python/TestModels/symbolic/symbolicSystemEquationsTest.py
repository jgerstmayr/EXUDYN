#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  SymbolicSystem.Equations and GetFlatProgram (#3130): the equations of motion of a system as expressions in
#           q, q_t, q_tt and t, composed of the recordings. Two systems: ObjectGenericODE2 with constant matrices and a
#           symbolic forceUserFunction (2 coordinates), and of UserItemCreator a rigid body on Tait-Bryan angles with a
#           mass point, spring-dampers on body markers, a torsional spring-damper, gravity, a load of a user function
#           of the time on the point, a body-fixed force on the body and a LoadCoordinate (9 coordinates). At random
#           states, the mass matrix, the forces and the mass matrices of the bodies of the expressions (#3132) - by the
#           numpy code of their flat program - and, if sympy is installed, of the sympy expressions equal those of
#           SymbolicSystem evaluated
#           object by object (composeSystem=False); so do those of the default SymbolicSystem, which evaluates two
#           recordings of the composed system (#3131).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-10-28
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.advancedUtilities import CreateSymbolicUserFunction
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.codeExport import ToFunction
import exudyn.cMath as cMath
import numpy as np
esym = exu.symbolic

def UFgenericForce(mbs, t, itemNumber, q, q_t):
    return [-2000*q[0]**3, 2*esym.sin(5*t)]

def GenericSystem():
    """two coordinates: ObjectGenericODE2 with M, K, D and a symbolic forceUserFunction"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    node = mbs.AddNode(NodeGenericODE2(numberOfODE2Coordinates=2, referenceCoordinates=[0, 0], initialCoordinates=[0.1, 0],
                                       initialCoordinates_t=[0, 0]))
    item = mbs.AddObject(ObjectGenericODE2(nodeNumbers=[node], massMatrix=np.diag([1., 0.5]),
                                           stiffnessMatrix=np.array([[150., -100.], [-100., 100.]]),
                                           dampingMatrix=np.array([[0.5, -0.5], [-0.5, 0.5]]), forceVector=[0.1, 0]))
    mbs.variables['keep'] = CreateSymbolicUserFunction(mbs, UFgenericForce, 'forceUserFunction', item)
    mbs.SetObjectParameter(item, 'forceUserFunction', mbs.variables['keep'])
    mbs.Assemble()
    return (SC, mbs)

def UFforce(mbs, t, loadVector):
    return cMath.sin(4*t)*loadVector

def UFcoordinateLoad(mbs, t, load):
    return load*esym.cos(3*t)

def RigidBodySystem():
    """nine coordinates: a user rigid body and a user mass point with connectors on body markers and loads"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs)
    L = 0.5
    ground = creator.CreateGround()
    bar = creator.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[L, 0.06, 0.04]).Translated([0.02, 0.01, 0]),
                                  referencePosition=[0.5*L, 0, 0], referenceRotationMatrix=RotationMatrixZ(0.2),
                                  initialAngularVelocity=[0, 0.5, 1], gravity=[0, -9.81, 0], nodeType=exu.NodeType.RotationRxyz)
    for offset in [[0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]:
        creator.CreateSpringDamper(itemNumbers=[ground, bar], localPosition0=offset, localPosition1=[-0.5*L, 0, 0],
                                   stiffness=1e4, damping=20)
    creator.CreateTorsionalSpringDamper(itemNumbers=[ground, bar], position=[0, 0, 0], axis=[1, 0, 0], stiffness=50, damping=1,
                                        torque=0.2, unlimitedRotations=False)
    point = creator.CreateMassPoint(referencePosition=[L, -0.3, 0], mass=0.5, gravity=[0, -9.81, 0])
    creator.CreateSpringDamper(itemNumbers=[bar, point], localPosition0=[0.5*L, 0, 0], stiffness=500, damping=2)
    creator.CreateForce(itemNumber=point, loadVector=[0, 0, 1], loadVectorUserFunction=UFforce)
    creator.CreateForce(itemNumber=bar, localPosition=[0.2, 0, 0.01], loadVector=[0, 1, 0.5], bodyFixed=True)
    creator.Record()
    nodePoint = mbs.GetObject(point)['nodeNumbers'][0]
    load = mbs.AddLoad(LoadCoordinate(markerNumber=mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodePoint, coordinate=2)), load=0.3))
    keep = CreateSymbolicUserFunction(mbs, UFcoordinateLoad, 'loadUserFunction', itemTypeName='LoadCoordinate')
    mbs.SetLoadParameter(load, 'loadUserFunction', keep)
    mbs.variables['keep'] = (creator, keep)
    mbs.Assemble()
    return (SC, mbs)

rng = np.random.default_rng(1)
differences = []
sympyChecked = 0
try:
    import sympy
except ImportError:
    sympy = None
for Build in [GenericSystem, RigidBodySystem]:
    (SC, mbs) = Build()
    system = SymbolicSystem(mbs)
    perObject = SymbolicSystem(mbs, composeSystem=False) #the reference: each object by its own recordings
    n = system.nODE2
    equations = system.Equations(massMatrixBlocks=True)
    variables = [equations[name] for name in ['q', 'q_t', 't']]
    blockMatrices = [matrix for (ltg, matrices) in equations['massMatrixBlocks'] for matrix in matrices]
    Numpy = ToFunction(esym.GetFlatProgramData([equations['massMatrix'], equations['ODE2RHS']] + blockMatrices, arguments=variables), 'numpy')
    space = {}
    exec(system.GetFlatProgram(format='numpy'), space) #Equations(q, q_t, t) returns (forces, massMatrix)
    states = [(0.1*rng.standard_normal(n), rng.standard_normal(n), rng.uniform()) for i in range(3)]
    if sympy is not None:
        equationsSympy = system.Equations(format='sympy')
        symbols = [list(equationsSympy[name]) for name in ['q', 'q_t']] + [equationsSympy['t']]
        Sympy = sympy.lambdify(symbols, [equationsSympy['massMatrix'], equationsSympy['ODE2RHS']], 'numpy')
    for (q, q_t, t) in states:
        reference = [perObject.MassMatrix(q, q_t, t), perObject.ODE2RHS(q, q_t, t)]
        referenceBlocks = np.concatenate([blocks.ravel() for (ltg, blocks) in perObject.MassMatrixBlocks(q, q_t, t)])
        scale = max(np.max(np.abs(x)) for x in reference)
        composed = [system.MassMatrix(q, q_t, t), system.ODE2RHS(q, q_t, t),
                    np.concatenate([blocks.ravel() for (ltg, blocks) in system.MassMatrixBlocks(q, q_t, t)])]
        differences.append(max(np.max(np.abs(a - b)) for (a, b) in zip(composed, reference + [referenceBlocks]))/scale)
        values = Numpy(q, q_t, t)
        blocks = np.concatenate([np.array(x, dtype=float).ravel() for x in values[2:]])
        differences.append(max(np.max(np.abs(np.array(a, dtype=float) - b)) for (a, b) in zip(values[:2] + (blocks,), reference + [referenceBlocks]))/scale)
        (f, M) = space['Equations'](q, q_t, t)
        differences.append(max(np.max(np.abs(M - reference[0])), np.max(np.abs(f - reference[1])))/scale)
        if sympy is not None:
            (M, f) = Sympy(q, q_t, t)
            differences.append(max(np.max(np.abs(np.array(a, dtype=float).reshape(np.shape(b)) - b)) for (a, b) in zip([M, f], reference))/scale)
            sympyChecked += 1
    exu.Print(Build.__name__ + ':', n, 'coordinates, flat program of', len(system.GetFlatProgram().splitlines()) - 1,
              'operations, largest relative difference', max(differences))
exu.Print('sympy expressions checked at', sympyChecked, 'states' if sympy is not None else 'states (sympy not installed)')

u = 1 + int(max(differences) > 1e-12)
exu.Print('solution of symbolicSystemEquationsTest=', u)

exu.sys['testResult'] = u
