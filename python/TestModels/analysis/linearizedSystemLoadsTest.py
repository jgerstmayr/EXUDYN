#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The linearization with loads and with a stiffness matrix that is not symmetric:
#           (a) a mass point held by a load user function F = -k x - d v (a controller) has the stiffness and damping
#               matrices and the eigenvalues of the same mass point on a CartesianSpringDamper, by the Jacobian of
#               the loads of ComputeLinearizedSystem and ComputeODE2Eigenvalues (#3789);
#           (b) a coupling force of the controller on y by x only gives a stiffness matrix that is not symmetric:
#               ComputeODE2Eigenvalues gives the eigenvalues of scipy.linalg.eig with a warning, dense and sparse
#               (#3788);
#           (c) ObjectBeamGeometricallyExact2D with crossSectionInertia=0 has no mass on its rotations:
#               ComputeODE2Eigenvalues and the explicit solver raise errors that name the node (#3790), also with the
#               constraints projected into their nullspace (#3820);
#           (d) a mass point hanging on a distance constraint under gravity, held laterally by a weak spring: at the
#               initial state the gravity gives no stiffness, at the static equilibrium (computeAtStaticEquilibrium)
#               the reaction force adds omega^2 = g/L (#3800); ComputeLinearizedSystem warns that M, K, D leave out
#               the constraint, and returns its Jacobian C_q^T and the null space N on request (#3821);
#           (e) the same pendulum without the spring, a mechanism: the static equilibrium is found and gives g/L (#3822).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-28
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)
k = 400.
d = 2.
c = 150. #the coupling of the controller, y by x
mass = 4.

def MassPointSystem(controller, coupling=0.):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    oMass = mbs.CreateMassPoint(referencePosition=[0, 0, 0], mass=mass)
    nMass = mbs.GetObject(oMass)['nodeNumber']
    if controller:
        def ControllerForce(mbs, t, load):
            p = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Position, exu.ConfigurationType.Current)
            v = mbs.GetNodeOutput(nMass, exu.OutputVariableType.Velocity, exu.ConfigurationType.Current)
            return [-k*p[0] - d*v[0], -k*p[1] - d*v[1] - coupling*p[0], -k*p[2] - d*v[2]]
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nMass)),
                                    loadVectorUserFunction=ControllerForce))
    else:
        mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oMass], stiffness=[k]*3, damping=[d]*3)
    mbs.Assemble()
    return mbs

errors = 0
#(a) the controller as the spring-damper
[M0, K0, D0] = MassPointSystem(False).ComputeLinearizedSystem()
mbs = MassPointSystem(True)
[M1, K1, D1] = mbs.ComputeLinearizedSystem()
differenceKD = np.abs(K1 - K0).max() + np.abs(D1 - D0).max()
errors += differenceKD > 1e-4*k
eigenvalues = mbs.ComputeODE2Eigenvalues()[0]
errors += np.abs(eigenvalues - k/mass).max() > 1e-4*k/mass
settings = exu.SimulationSettings()
settings.staticSolver.computeLoadsJacobian = False #the loads left out
errors += np.abs(mbs.ComputeLinearizedSystem(settings)[1]).max() != 0
exu.Print('(a) K and D of the controller against the spring-damper:', differenceKD, ', eigenvalues', eigenvalues)

#(b) the coupling makes K non-symmetric: the eigenvalues of the general problem, k/m three times
import scipy.linalg
mbs = MassPointSystem(True, c)
[M, K, D] = mbs.ComputeLinearizedSystem()
reference = np.sort(scipy.linalg.eig(K, M)[0].real)
eigenvaluesDense = mbs.ComputeODE2Eigenvalues()[0]
eigenvaluesSparse = mbs.ComputeODE2Eigenvalues(useSparseSolver=True, numberOfEigenvalues=1)[0]
warned = exu.diagnostics.warnings.counts.get('solver.nonsymmetricStiffness', 0)
errors += np.abs(eigenvaluesDense - reference).max() > 1e-6*k/mass
errors += abs(eigenvaluesSparse[0] - reference[0]) > 1e-6*k/mass
errors += warned < 2
exu.Print('(b) the eigenvalues with the coupling:', eigenvaluesDense, eigenvaluesSparse, ', scipy eig', reference, ', warnings', warned)

#(c) crossSectionInertia = 0: the errors name the node
messages = []
for case in ['eigenvalues', 'explicit', 'sparse', 'projected']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0.5*i, 0, 0])) for i in range(3)]
    for i in range(2):
        mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=[nodes[i], nodes[i+1]], length=0.5, massPerLength=1,
                                                     crossSectionInertia=0, bendingStiffness=1, axialStiffness=100,
                                                     shearStiffness=100))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for j in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[0], coordinate=j))]))
    mbs.Assemble()
    try:
        if case == 'eigenvalues':
            mbs.ComputeODE2Eigenvalues(constrainedCoordinates=[0, 1, 2], ignoreAlgebraicEquations=True)
        elif case == 'projected': #the constraints of node 0 in the nullspace projection
            mbs.ComputeODE2Eigenvalues()
        elif case == 'sparse':
            mbs.ComputeODE2Eigenvalues(constrainedCoordinates=[0, 1, 2], ignoreAlgebraicEquations=True, useSparseSolver=True,
                                       numberOfEigenvalues=2)
        else:
            settings = exu.SimulationSettings()
            settings.timeIntegration.numberOfSteps = 10
            settings.timeIntegration.endTime = 0.01
            settings.timeIntegration.verboseMode = 0
            settings.solution.file.write = False
            mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44)
        messages.append('')
    except Exception as error:
        messages.append(str(error))
errors += not ('no mass' in messages[0] and 'node 1' in messages[0])
errors += not ('has no mass' in messages[1] and 'of node' in messages[1])
errors += not ('no mass' in messages[2] and 'node 1' in messages[2])
errors += not ('no mass' in messages[3] and 'node 1' in messages[3] and 'constraints leave free' in messages[3])
exu.Print('(c) crossSectionInertia = 0:', messages)

#(d) a mass point hanging on a distance constraint under gravity, held laterally by a weak spring k_s: at the initial
#state the gravity is not applied and gives no stiffness, omega^2 = k_s/m; at the static equilibrium
#(computeAtStaticEquilibrium) the reaction force adds that of the pendulum, omega^2 = k_s/m + g/L
SC = exu.SystemContainer()
mbs = SC.AddSystem()
g, lengthPendulum, massPendulum, springLateral = 9.81, 0.5, 2., 1.
oGround = mbs.CreateGround()
oPoint = mbs.CreateMassPoint(referencePosition=[0, -lengthPendulum, 0], mass=massPendulum, gravity=[0, -g, 0])
mbs.CreateDistanceConstraint(itemNumbers=[oGround, oPoint], localPosition0=[0, 0, 0], localPosition1=[0, 0, 0])
mbs.CreateCartesianSpringDamper(itemNumbers=[oGround, oPoint], localPosition0=[0, -lengthPendulum, 0],
                                stiffness=[springLateral]*3, damping=[0]*3)
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
eigenvaluesInitial = mbs.ComputeODE2Eigenvalues(settings)[0]
eigenvaluesEquilibrium = mbs.ComputeODE2Eigenvalues(settings, computeAtStaticEquilibrium=True)[0]
warnedConstraints = exu.diagnostics.warnings.counts.get('solver.constraintsIgnored', 0)
[Mequilibrium, Kequilibrium, Dequilibrium] = mbs.ComputeLinearizedSystem(settings, computeAtStaticEquilibrium=True)
errors += exu.diagnostics.warnings.counts.get('solver.constraintsIgnored', 0) != warnedConstraints + 1
[_, _, _, CT, N] = mbs.ComputeLinearizedSystem(settings, returnConstraintJacobian=True, returnConstraintNullspace=True)
errors += exu.diagnostics.warnings.counts.get('solver.constraintsIgnored', 0) != warnedConstraints + 1 #no warning with the flags
errors += CT.shape != (3, 1) or N.shape != (2, 3) or np.abs(N @ CT).max() > 1e-14
errors += np.abs(eigenvaluesInitial - springLateral/massPendulum).max() > 1e-8
errors += np.abs(eigenvaluesEquilibrium - (springLateral/massPendulum + g/lengthPendulum)).max() > 1e-6*g/lengthPendulum
errors += abs(Kequilibrium[0, 0] - (springLateral + massPendulum*g/lengthPendulum)) > 1e-6*massPendulum*g/lengthPendulum
errors += np.abs(mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Initial)).max() != 0 #the initial state restored
exu.Print('(d) the pendulum: eigenvalues at the initial state', eigenvaluesInitial, ', at the static equilibrium',
          eigenvaluesEquilibrium, ', k_s/m + g/L =', springLateral/massPendulum + g/lengthPendulum)

#(e) the same pendulum without the lateral spring, a mechanism: the static solve starts with the reaction force of the
#initial state, so that its first Jacobian has the stiffness of the pendulum (#3822); a SolveStatic with load steps
#keeps the multipliers of the last step with constraintReactionDerivative
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
oPoint = mbs.CreateMassPoint(referencePosition=[0, -lengthPendulum, 0], mass=massPendulum, gravity=[0, -g, 0])
mbs.CreateDistanceConstraint(itemNumbers=[oGround, oPoint], localPosition0=[0, 0, 0], localPosition1=[0, 0, 0])
mbs.Assemble()
eigenvaluesMechanism = mbs.ComputeODE2Eigenvalues(settings, computeAtStaticEquilibrium=True)[0]
errors += np.abs(eigenvaluesMechanism - g/lengthPendulum).max() > 1e-6*g/lengthPendulum
errors += np.abs(mbs.systemData.GetAECoordinates(exu.ConfigurationType.Initial)).max() != 0 #the initial state restored
settingsSteps = exu.SimulationSettings()
settingsSteps.staticSolver.verboseMode = 0
settingsSteps.staticSolver.numberOfLoadSteps = 4
settingsSteps.staticSolver.stabilizerODE2term = 1
settingsSteps.staticSolver.newton.numericalDifferentiation.constraintReactionDerivative = True
mbs.SolveStatic(settingsSteps)
errors += abs(mbs.systemData.GetAECoordinates()[0] - massPendulum*g) > 1e-8*massPendulum*g
exu.Print('(e) the pendulum as a mechanism: eigenvalues at the static equilibrium', eigenvaluesMechanism, ', g/L =',
          g/lengthPendulum)

exu.Print('linearizedSystemLoadsTest: errors =', errors)
exu.sys['testResult'] = 10*errors + eigenvaluesDense.sum()/(k/mass) #3 without errors
