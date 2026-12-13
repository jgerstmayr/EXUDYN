#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The explicit solvers with rigid bodies on Euler parameters, NodeRigidBodyEP (#3507): the constraint of the
#           Euler parameters on the acceleration level in the mass matrix and their projection onto the unit norm after
#           each step. An asymmetric body on a spring-damper to the ground under gravity, with RK44, DOPRI5, RK67,
#           explicit Euler and the explicit midpoint rule, against generalized-alpha (Richardson-extrapolated from two
#           step sizes) and against RK44 on the Lie group node; RK44 of order 4 and the norm of the Euler parameters
#           kept to rounding, no memory allocations per step; RK44 against SolveExplicit of exudyn.symbolics on the same body as user item.
#           ObjectKinematicTree with a floating base on Euler parameters, with RK44 against generalized-alpha. Run
#           directly, the SolutionViewer shows the body with RK44.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-14
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn import cMath #the norm of the C++ code, the same bits on every platform
from exudyn.symbolics.userItems import UserItemCreator
from exudyn.symbolics.systemModel import SymbolicSystem
from exudyn.symbolics.solvers import SolveExplicit

import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
def Check(condition, message):
    global testError
    if not condition:
        exu.Print('explicitEulerParametersTest: FAILED: ' + message)
        testError += 1

tEnd = 0.5
def Settings(steps, show=False):
    s = exu.SimulationSettings()
    s.timeIntegration.numberOfSteps = steps
    s.timeIntegration.endTime = tEnd
    s.timeIntegration.verboseMode = 0
    s.timeIntegration.newton.relativeTolerance = 1e-12
    s.timeIntegration.newton.absoluteTolerance = 1e-14
    s.timeIntegration.newton.useModifiedNewton = False
    s.solution.file.write = False
    s.solution.storeInternal = show and not testIsActive #for the SolutionViewer
    return s

def BodyModel(nodeType=exu.NodeType.RotationEulerParameters, user=False):
    """an asymmetric body, with its center of mass off the node, on a spring-damper to the ground under gravity; user:
    the user items of UserItemCreator"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    creator = UserItemCreator(mbs) if user else mbs
    ground = creator.CreateGround()
    body = creator.CreateRigidBody(inertia=InertiaCuboid(1000, [0.1, 0.4, 0.2]).Translated([0.02, 0.05, 0.]),
                                   referencePosition=[0, 0, 0], referenceRotationMatrix=RotationMatrixX(0.4),
                                   initialAngularVelocity=[0.3, 8, 1.], initialVelocity=[0.1, 0, 0.2],
                                   gravity=[0, -9.81, 0], nodeType=nodeType,
                                   graphicsDataList=[graphics.Brick(size=[0.1, 0.4, 0.2], color=graphics.color.steelblue)])
    creator.CreateSpringDamper(itemNumbers=[ground, body], localPosition0=[0, 0.5, 0], localPosition1=[0.05, 0.2, 0],
                               stiffness=800, damping=0.5)
    mbs.variables['node'] = mbs.GetObject(body)['nodeNumber'] if not user else None
    if user:
        creator.Record()
        mbs.variables['creator'] = creator #the recordings live as long as the system
    mbs.Assemble()
    return (SC, mbs)

def Solve(solverType, steps, nodeType=exu.NodeType.RotationEulerParameters, show=False):
    (SC, mbs) = BodyModel(nodeType)
    mbs.SolveDynamic(Settings(steps, show), solverType=solverType)
    if show and not testIsActive:
        mbs.SolutionViewer()
    q = np.array(mbs.systemData.GetODE2Coordinates())
    qRef = np.array(mbs.systemData.GetODE2Coordinates(configuration=exu.ConfigurationType.Reference))
    A = np.array(mbs.GetNodeOutput(mbs.variables['node'], exu.OutputVariableType.RotationMatrix)).reshape(3, 3)
    p = np.array(mbs.GetNodeOutput(mbs.variables['node'], exu.OutputVariableType.Position))
    return (q, qRef, A, p)

def Extrapolated(result1, result2):
    """the Richardson extrapolation of two results of generalized-alpha (of second order), result2 with half the step"""
    return [(4*r2 - r1)/3 for (r1, r2) in zip(result1, result2)]

#the reference: generalized-alpha, extrapolated from 2000 and 4000 steps; RK44 on the Lie group node
(qGA, qRef, AGA, pGA) = Extrapolated(Solve(exu.DynamicSolverType.GeneralizedAlpha, 2000), Solve(exu.DynamicSolverType.GeneralizedAlpha, 4000))
(qLG, qRefLG, ALG, pLG) = Solve(exu.DynamicSolverType.RK44, 2000, exu.NodeType.RotationRotationVector)
errorLG = max(np.max(np.abs(ALG - AGA)), np.max(np.abs(pLG - pGA)))
exu.Print('RK44 on the Lie group node against generalized-alpha:', errorLG)

u = 0.
for (solverType, steps, tolerance) in [(exu.DynamicSolverType.RK44, 400, 1e-7), (exu.DynamicSolverType.RK67, 100, 1e-7),
                                       (exu.DynamicSolverType.DOPRI5, 20, 1e-7),
                                       (exu.DynamicSolverType.ExplicitMidpoint, 2000, 1e-5),
                                       (exu.DynamicSolverType.ExplicitEuler, 2000, 1e-2)]:
    (q, qRef, A, p) = Solve(solverType, steps, show=(solverType == exu.DynamicSolverType.RK44))
    error = max(np.max(np.abs(A - AGA)), np.max(np.abs(p - pGA)))
    norm = abs(cMath.norm(qRef[3:7] + q[3:7]) - 1.)
    exu.Print(str(solverType).split('.')[-1], 'with', steps, 'steps: against generalized-alpha', error, ', |theta| - 1:', norm)
    Check(error < tolerance, str(solverType) + ': ' + str(error))
    Check(norm < 1e-14, str(solverType) + ', the norm of the Euler parameters: ' + str(norm))
    u += float(np.sum(np.abs(p)))

#no memory allocations per step: arrays and matrices of 400 steps of RK44, after a first run that allocates the solver memory
(SC, mbs) = BodyModel()
mbs.SolveDynamic(Settings(400), solverType=exu.DynamicSolverType.RK44)
counts0 = exu.special.InfoStat(False)
mbs.SolveDynamic(Settings(400), solverType=exu.DynamicSolverType.RK44)
counts1 = exu.special.InfoStat(False)
newArrays, newMatrices = counts1[0] - counts0[0], counts1[4] - counts0[4] #indices 0 and 4: the arrays and matrices allocated
exu.Print('RK44: arrays and matrices allocated in 400 steps:', newArrays, newMatrices)
Check(newArrays < 20 and newMatrices < 20, 'allocations per step: ' + str((newArrays, newMatrices)))

#the order of RK44, against RK44 with small steps
(q0, qRef, A0, p0) = Solve(exu.DynamicSolverType.RK44, 3200)
errors = [np.max(np.abs(Solve(exu.DynamicSolverType.RK44, steps)[0] - q0)) for steps in [50, 100]]
order = float(np.log2(errors[0]/errors[1]))
exu.Print('RK44: errors with 50 and 100 steps', errors, ', order', order)
Check(order > 3.8, 'the order of RK44: ' + str(order))

#RK44 against SolveExplicit of exudyn.symbolics, which solves the constraint with a Lagrange multiplier
(SC, mbs) = BodyModel(user=True)
resultSymbolic = SolveExplicit(SymbolicSystem(mbs), Settings(100), exu.DynamicSolverType.RK44)
(q, qRef, A, p) = Solve(exu.DynamicSolverType.RK44, 100)
differenceSymbolic = np.max(np.abs(resultSymbolic['q'][-1] - q))
exu.Print('RK44 against SolveExplicit of exudyn.symbolics:', differenceSymbolic)
Check(differenceSymbolic < 1e-10, 'RK44 against SolveExplicit: ' + str(differenceSymbolic))

#the inverse of the mass matrix per body is refused
(SC, mbs) = BodyModel()
settings = Settings(10)
settings.timeIntegration.explicit.computeMassMatrixInversePerBody = True
try:
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44)
    Check(False, 'computeMassMatrixInversePerBody is not refused')
except ValueError:
    pass

#ObjectKinematicTree with a floating base on Euler parameters: RK44 against generalized-alpha
L = 0.4
inertias = [InertiaCuboid(1000, [0.3, 0.2, 0.1]), InertiaCuboid(500, [L, 0.06, 0.05]), InertiaCuboid(500, [L, 0.05, 0.04])]
def TreeModel(solverType, steps):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ground = mbs.CreateGround()
    base = mbs.CreateRigidBody(inertia=inertias[0], referencePosition=[0, 0, 0], initialVelocity=[0.2, 0.1, -0.3],
                               initialAngularVelocity=[0.5, 1.2, -0.7], gravity=[0, -9.81, 0],
                               nodeType=exu.NodeType.RotationEulerParameters, returnDict=True)
    nGeneric = mbs.AddNode(NodeGenericODE2(referenceCoordinates=[0, 0], initialCoordinates=[0.3, -0.4],
                                           initialCoordinates_t=[1.5, -0.8], numberOfODE2Coordinates=2))
    tree = mbs.AddObject(ObjectKinematicTree(nodeNumber=nGeneric, baseNodeNumber=base['nodeNumber'],
                         jointTypes=[exu.JointType.RevoluteZ, exu.JointType.RevoluteX], linkParents=[-1, 0],
                         jointTransformations=exu.Matrix3DList([np.eye(3)]*2),
                         jointOffsets=exu.Vector3DList([[0, 0, 0], [L, 0, 0]]), baseOffset=[0.15, 0.02, 0.01],
                         linkInertiasCOM=exu.Matrix3DList([inertias[1].InertiaCOM(), inertias[2].InertiaCOM()]),
                         linkCOMs=exu.Vector3DList([[L/2, 0, 0]]*2),
                         linkMasses=[inertias[1].Mass(), inertias[2].Mass()], gravity=[0, -9.81, 0]))
    tip = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree, linkNumber=1, localHT=HTtranslate([L, 0, 0])))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground,
                                        localHT=HTtranslate([0.8, -0.3, -0.4]))), tip], stiffness=[50]*3, damping=[0.5]*3))
    sensor = mbs.AddSensor(SensorMarker(markerNumber=tip, storeInternal=True, outputVariableType=exu.OutputVariableType.Position))
    mbs.Assemble()
    s = Settings(steps)
    s.timeIntegration.endTime = 0.4
    mbs.SolveDynamic(s, solverType=solverType)
    return np.array(mbs.GetSensorValues(sensor))

pTreeGA = Extrapolated([TreeModel(exu.DynamicSolverType.GeneralizedAlpha, 1000)], [TreeModel(exu.DynamicSolverType.GeneralizedAlpha, 2000)])[0]
pTreeRK = TreeModel(exu.DynamicSolverType.RK44, 400)
differenceTree = np.max(np.abs(pTreeRK - pTreeGA))
exu.Print('kinematic tree with a floating base on Euler parameters, RK44 against generalized-alpha:', differenceTree)
Check(differenceTree < 1e-7, 'the kinematic tree: ' + str(differenceTree))
u += float(np.sum(np.abs(pTreeRK)))

u = round(u, 8) + testError #rounded: the explicit results agree to the error of the reference, not to the last bit
exu.Print('solution of explicitEulerParametersTest=', u)
exu.sys['testResult'] = u
