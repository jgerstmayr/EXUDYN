#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The equations of motion of a coupled 3D system as symbolic expressions (#3130): a rigid bar (6 coordinates,
#           Tait-Bryan angles, the center of mass off the node) hangs from the ground by three spring-dampers and a
#           torsional spring-damper, a mass point (3 coordinates) hangs from the end of the bar by a spring-damper,
#           under gravity, the point pulled by a force of the time - 9 equations, coupled through the rotations. The
#           system is built with exudyn.symbolics.userItems.UserItemCreator - the same calls as with mbs - and
#           recorded. SymbolicSystem(mbs).Equations() gives the mass matrix and the forces of M q_tt = f in the
#           variables q, q_t, t, as exudyn.symbolic expressions with their flat program, or as sympy expressions, and
#           the mass matrices of the bodies; they are checked against SymbolicSystem, and the system is integrated by
#           SolveGeneralizedAlpha and SolveDynamic.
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
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.solvers import SolveGeneralizedAlpha
import exudyn.cMath as cMath
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()
creator = UserItemCreator(mbs) #creator = mbs builds the same system of built-in items

def UFforce(mbs, t, loadVector):
    return cMath.sin(4*t)*loadVector

L = 0.5 #the length of the bar
ground = creator.CreateGround()
bar = creator.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=[L, 0.06, 0.04]).Translated([0.02, 0, 0]),
                              referencePosition=[0.5*L, 0, 0], initialAngularVelocity=[0, 0.5, 1], gravity=[0, -9.81, 0],
                              nodeType=exu.NodeType.RotationRxyz)
for offset in [[0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]: #three springs hold the end of the bar at the ground
    creator.CreateSpringDamper(itemNumbers=[ground, bar], localPosition0=offset, localPosition1=[-0.5*L, 0, 0],
                               stiffness=1e4, damping=20)
creator.CreateTorsionalSpringDamper(itemNumbers=[ground, bar], position=[0, 0, 0], axis=[1, 0, 0], stiffness=50, damping=1,
                                    unlimitedRotations=False)
point = creator.CreateMassPoint(referencePosition=[L, -0.3, 0], mass=0.5, gravity=[0, -9.81, 0])
creator.CreateSpringDamper(itemNumbers=[bar, point], localPosition0=[0.5*L, 0, 0], stiffness=500, damping=2)
creator.CreateForce(itemNumber=point, loadVector=[0, 0, 1], loadVectorUserFunction=UFforce)
creator.Record() #the user functions symbolic, one recording per kind of item
mbs.Assemble()

system = SymbolicSystem(mbs)
exu.Print(system)

#the equations as exudyn.symbolic expressions and their flat program
equations = system.Equations(massMatrixBlocks=True)
exu.Print('the mass matrices of the bodies, for computeMassMatrixInversePerBody:',
          [(ltg.tolist(), len(matrices)) for (ltg, matrices) in equations['massMatrixBlocks']])
program = system.GetFlatProgram()
exu.Print('the flat program of f and M has', len(program.splitlines()) - 1, 'operations; its start:\n'
          + '\n'.join(program.splitlines()[:12]) + '\n...')

#as sympy expressions, if sympy is installed
try:
    import sympy
    equationsSympy = system.Equations(format='sympy')
    M = equationsSympy['massMatrix']
    exu.Print('M[0:3,3:6] - the coupling of translation and rotation by the center of mass:', sympy.simplify(M[0:3, 3:6]))
    exu.Print('M[3,3] =', sympy.simplify(M[3, 3]))
    #the forces are long: sympy.simplify of them takes minutes; count their operations instead
    exu.Print('f has', sympy.count_ops(equationsSympy['ODE2RHS']), 'operations; f[8], the force on the mass point in z =',
              equationsSympy['ODE2RHS'][8])
except ImportError:
    exu.Print('sympy is not installed: the sympy form is left out')

#f and M as a numpy function, compared with those of the system at a state
space = {}
exec(system.GetFlatProgram(format='numpy'), space)
rng = np.random.default_rng(1)
(q, q_t, t) = (0.1*rng.standard_normal(9), rng.standard_normal(9), 0.3)
(f, M) = space['Equations'](q, q_t, t)
difference = max(np.max(np.abs(f - system.ODE2RHS(q, q_t, t))), np.max(np.abs(M - system.MassMatrix(q, q_t, t))))
exu.Print('f and M of the program against SymbolicSystem.ODE2RHS and MassMatrix:', difference)

#the system integrated by the solver of the symbolic system and by Exudyn
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 100
simulationSettings.timeIntegration.endTime = 0.2
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-10
simulationSettings.solution.file.write = False
result = SolveGeneralizedAlpha(system, simulationSettings)
mbs.SolveDynamic(simulationSettings)
exu.Print('q at the end, SolveGeneralizedAlpha:', np.round(result['q'][-1], 6))
exu.Print('                       SolveDynamic:', np.round(mbs.systemData.GetODE2Coordinates(), 6))
