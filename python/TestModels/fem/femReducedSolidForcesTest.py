#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectReducedSolidForces, the hyper-reduced elastic force of a geometrically nonlinear reduced body, added by
#           CreateFFRFReducedOrderObject(hyperReduction=True): a TET10 cantilever 1 x 0.1 x 0.1, clamped at x = 0,
#           reduced by four eigenmodes with the root clamped and the modal derivatives of the lowest two, its elements
#           and weights trained by FEMmodel.TrainECSW on the nonlinear static states of four tip loads; the force of the
#           item against the sampled forces of MeshEvaluator.ProjectedElementForces (the Python prototype) and its
#           analytic Jacobian against the numerical one; the interface saved with its hyper-reduction and loaded, the
#           same item and force (NPZ, PKL, HDF5); the free vibration released from the static deflection at 30
#           degrees against ObjectSolidFEM and against the prototype in a forceUserFunction; the energy of the undamped
#           vibration with the trapezoidal rule; the static tip under a load apart from the training with a
#           Neo-Hookean material against the full mesh; the CPU times of the reduced body and of ObjectSolidFEM
#           printed. The result is the number of failed checks plus the errors of the free vibration and the static
#           tip.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.cMath as cMath
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
from exudyn.basicUtilities import OutputFilePath
from exudyn.FEM.nonlinear import MeshEvaluator, CreateSolidFEM
from exudyn.systemUtilities import NumericalJacobian
import numpy as np
import time
from scipy.sparse.linalg import splu

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femReducedSolidForcesTest: FAILED: ' + message)
        failed += 1

def Cantilever(material):
    """the FEMmodel of the cantilever, its basis enriched and its hyper-reduction trained, and the MeshEvaluator"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 1, 1], elementType='Tet10')
    fem.ComputeMassAndStiffnessMatrices(material)
    root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    fem.ComputeHurtyCraigBamptonModes([root], 4, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
    fem.EnrichBasis(fem.ComputeModalDerivatives(material=material, modeIndices=[0, 1], tolerance=0))
    training = [TipLoad(fem, [0, 100, 0]), TipLoad(fem, [0, 0, 100]), TipLoad(fem, [0, 50*np.sqrt(2), 50*np.sqrt(2)]),
                TipLoad(fem, [0, -50*np.sqrt(2), 50*np.sqrt(2)])]
    U = fem.ComputeNonlinearSnapshots(material=material, loadVectors=np.column_stack(training), loadSteps=2)
    fem.TrainECSW(material=material, snapshotCoordinates=U, tolerance=1e-3)
    return (fem, root, MeshEvaluator(fem, material), U)

def TipRows(fem):
    tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
    return (fem.GetNodeWeightsFromSurfaceAreas(tip), 3*np.array(tip)[:, None] + np.arange(3))

def TipLoad(fem, force):
    """the force (3 values) distributed to the tip nodes by their weights"""
    (weights, rows) = TipRows(fem)
    F = np.zeros(fem.NumberOfCoordinates())
    F[rows] = np.outer(weights, force)
    return F

def TipDisplacement(fem, u):
    (weights, rows) = TipRows(fem)
    return weights @ u[rows]

def StaticFull(fem, evaluator, root, F, steps=3):
    """the static state of the full mesh, root clamped, by Newton's method in load steps"""
    n = fem.NumberOfCoordinates()
    free = np.delete(np.arange(n), (3*np.array(root)[:, None] + np.arange(3)).ravel())
    u = np.zeros(n)
    for s in range(1, steps + 1):
        for iteration in range(20):
            r = evaluator.InternalForces(u) - s/steps*F
            if cMath.norm(r[free]) < 1e-11*cMath.norm(F):
                break
            u[free] -= splu(evaluator.TangentStiffness(u)[free][:, free].tocsc()).solve(r[free])
    return u

def StaticReduced(Force, Tangent, f, m, steps=4):
    """the static coordinates of the reduced body with the reduced force Force(q), its tangent Tangent(q) and the
    reduced load f"""
    q = np.zeros(m)
    for s in range(1, steps + 1):
        for iteration in range(20):
            r = Force(q) - s/steps*f
            if cMath.norm(r) < 1e-11*cMath.norm(f):
                break
            q -= np.linalg.solve(Tangent(q), r)
    return q

def ReducedBody(fem, frameHeld=True):
    """a system with the hyper-reduced body of fem, its frame held"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = mbs.CreateFFRFReducedOrderObject(name='beam', femInterface=fem, rigidBodyNodeType=exu.NodeType.RotationRxyz,
                                            hyperReduction=True)['FFRFReducedOrderObjectDict']
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(6):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=k))]))
    return (SC, mbs, body)

def Settings(endTime, numberOfSteps, spectralRadius=0.8):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.numberOfSteps = numberOfSteps
    settings.timeIntegration.generalizedAlpha.spectralRadius = spectralRadius
    settings.timeIntegration.newton.relativeTolerance = 1e-8
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#St. Venant-Kirchhoff: the item against the prototype of FEMmodel.TrainECSW
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
(fem, root, evaluator, U) = Cantilever(material)
ecsw = fem.hyperReduction
Psi = fem.modeBasis['matrix']
m = Psi.shape[1]
def Force(q):
    """the prototype: the forces of the sampled elements projected and weighted"""
    return evaluator.ProjectedElementForces(Psi, q, ecsw['elementNumbers']) @ ecsw['weights']
def Tangent(q):
    e = 1e-6*max(np.max(np.abs(q)), 1e-2)
    G = evaluator.ProjectedElementForces(Psi, np.hstack([q[:, None] + e*np.eye(m), q[:, None] - e*np.eye(m)]),
                                         ecsw['elementNumbers']) @ ecsw['weights']
    return (G[:m*m] - G[m*m:]).reshape(m, m).T/(2*e)

(SC, mbs, body) = ReducedBody(fem)
oForces = body['oReducedSolidForces']
Check(np.max(np.abs(mbs.GetObjectParameter(body['oFFRFreducedOrder'], 'stiffnessMatrixReduced').Convert2DenseMatrix())) == 0.
      and len(mbs.GetObjectParameter(oForces, 'elementWeights')) == len(ecsw['weights']), 'the body with stiffnessMatrixReduced zero and the item')
mbs.Assemble()
ltg = mbs.systemData.GetNodeLTGODE2(body['nGenericODE2'])
Q = np.linalg.lstsq(Psi, U, rcond=None)[0] #the states of the training as coordinates
(forceError, jacobianError, symmetryError) = (0., 0., 0.)
for q in Q.T[1::2]:
    coordinates = mbs.systemData.GetODE2Coordinates()
    coordinates[ltg] = q
    mbs.systemData.SetODE2Coordinates(coordinates)
    f = mbs.ComputeItem(oForces, exu.ComputeItemType.ODE2LHS)
    J = mbs.ComputeItem(oForces, exu.ComputeItemType.JacobianODE2)
    Jnumerical = NumericalJacobian(mbs, lambda: mbs.ComputeItem(oForces, exu.ComputeItemType.ODE2LHS), ltg, epsilon=1e-6)
    forceError = max(forceError, cMath.norm(f - Force(q))/cMath.norm(Force(q)))
    jacobianError = max(jacobianError, np.max(np.abs(J - Jnumerical))/np.max(np.abs(J)), np.max(np.abs(J - Tangent(q)))/np.max(np.abs(J)))
    symmetryError = max(symmetryError, np.max(np.abs(J - J.T))/np.max(np.abs(J)))
exu.Print('femReducedSolidForcesTest:', len(ecsw['weights']), 'of 60 elements sampled; the force of the item against the prototype', forceError,
          ', the analytic Jacobian against the numerical', jacobianError, ', its asymmetry', symmetryError)
Check(forceError < 1e-13, 'the force of the item against the prototype: ' + str(forceError))
Check(jacobianError < 1e-6 and symmetryError < 1e-13, 'the analytic Jacobian of the item: ' + str(jacobianError))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the interface saved with its hyper-reduction and loaded: the same item and the same force as the interface of fem
def ItemForce(interface):
    """the parameters of the ObjectReducedSolidForces of the interface and its force at the last state of the training"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    items = interface.AddObjectFFRFreducedOrder(mbs, hyperReduction=True)
    mbs.Assemble()
    coordinates = mbs.systemData.GetODE2Coordinates()
    coordinates[mbs.systemData.GetNodeLTGODE2(items['nGenericODE2'])] = Q[:, -1]
    mbs.systemData.SetODE2Coordinates(coordinates)
    item = mbs.GetObject(items['oReducedSolidForces'])
    return [np.asarray(item[key], dtype=float) for key in ['referencePositions', 'modeBasis', 'elementNodes', 'elementWeights']] + [
        mbs.ComputeItem(items['oReducedSolidForces'], exu.ComputeItemType.ODE2LHS)]
interface = ObjectFFRFreducedOrderInterface(fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)
original = ItemForce(interface)
endings = ['.npz', '.pkl']
try:
    import h5py #optional
    endings.append('.hdf5')
except ImportError:
    pass
for ending in endings:
    fileName = OutputFilePath('solution/testFEM', 'femReducedSolidForcesTest' + ending)
    interface.SaveToFile(fileName)
    loaded = ObjectFFRFreducedOrderInterface()
    loaded.LoadFromFile(fileName)
    Check(all(np.array_equal(a, b) for (a, b) in zip(original, ItemForce(loaded))) and cMath.norm(original[-1]) > 0,
          'the hyper-reduction of the interface loaded from ' + ending)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the free vibration released from the static deflection at 30 degrees: ObjectSolidFEM, the prototype in a
#forceUserFunction and the item
F30 = TipLoad(fem, [0, 100*cMath.cos(np.pi/6), 100*cMath.sin(np.pi/6)])
q0 = StaticReduced(Force, Tangent, Psi.T @ F30, m)
u0 = StaticFull(fem, evaluator, root, F30)

SCsolid = exu.SystemContainer()
mbsSolid = SCsolid.AddSystem()
[oSolid, nodes] = CreateSolidFEM(mbsSolid, fem, material)
mGround = mbsSolid.AddMarker(MarkerNodeCoordinate(nodeNumber=mbsSolid.AddNode(NodePointGround()), coordinate=0))
for node in root:
    for k in range(3):
        mbsSolid.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbsSolid.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[node], coordinate=k))]))
mbsSolid.Assemble()
mbsSolid.systemData.SetODE2Coordinates(u0, configuration=exu.ConfigurationType.Initial) #the mesh nodes are the first nodes
tips = {'solid': [], 'prototype': [], 'item': []}
def PostStepSolid(mbs, t):
    tips['solid'].append(TipDisplacement(fem, mbs.systemData.GetODE2Coordinates()))
    return True
mbsSolid.SetPostStepUserFunction(PostStepSolid)
cpuTime = time.process_time()
mbsSolid.SolveDynamic(Settings(0.3, 30))
cpuTimeSolid = time.process_time() - cpuTime

def Vibration(prototype):
    """the free vibration of the reduced body, with the item or with the prototype in a forceUserFunction"""
    (SC, mbs, body) = ReducedBody(fem)
    if prototype:
        mbs.SetObjectParameter(body['oReducedSolidForces'], 'elementWeights', 1e-300*ecsw['weights']) #the force of the user function instead
        def UFforce(mbs, t, itemNumber, q, q_t):
            f = np.zeros(len(q))
            f[6:] = -Force(np.array(q[6:]))
            return f
        mbs.SetObjectParameter(body['oFFRFreducedOrder'], 'forceUserFunction', UFforce)
    mbs.SetNodeParameter(body['nGenericODE2'], 'initialCoordinates', q0)
    mbs.Assemble()
    key = 'prototype' if prototype else 'item'
    def PostStep(mbs, t):
        tips[key].append(TipDisplacement(fem, Psi @ mbs.GetNodeOutput(body['nGenericODE2'], exu.OutputVariableType.Coordinates)))
        return True
    mbs.SetPostStepUserFunction(PostStep)
    cpuTime = time.process_time()
    mbs.SolveDynamic(Settings(0.3, 30))
    return time.process_time() - cpuTime
Vibration(True)
cpuTimeItem = Vibration(False)
tips = {key: np.array(value) for (key, value) in tips.items()}
vibrationError = np.max(np.abs(tips['item'] - tips['solid']))/np.max(np.abs(tips['solid']))
prototypeError = np.max(np.abs(tips['item'] - tips['prototype']))/np.max(np.abs(tips['solid']))
exu.Print('femReducedSolidForcesTest: the free vibration, the tip at the end', tips['solid'][-1], 'ObjectSolidFEM,', tips['item'][-1],
          'the item; error', vibrationError, ', against the prototype', prototypeError, '; CPU time', cpuTimeItem, 's against', cpuTimeSolid, 's of ObjectSolidFEM')
Check(len(tips['item']) == 31 and tips['solid'][-1][1] < -0.25 and vibrationError < 5e-2, 'the free vibration against ObjectSolidFEM: ' + str(vibrationError))
Check(prototypeError < 1e-6, 'the free vibration against the prototype: ' + str(prototypeError))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the energy of the undamped free vibration over three periods of the lowest mode, trapezoidal rule (spectral radius 1)
(SC, mbs, body) = ReducedBody(fem)
mbs.SetNodeParameter(body['nGenericODE2'], 'initialCoordinates', q0)
mbs.Assemble()
energies = []
def PostStepEnergy(mbs, t):
    energies.append(mbs.GetObjectOutputBody(body['oFFRFreducedOrder'], exu.OutputVariableType.KineticEnergy)
                    + mbs.GetObjectOutputBody(body['oReducedSolidForces'], exu.OutputVariableType.PotentialEnergy))
    return True
mbs.SetPostStepUserFunction(PostStepEnergy)
settings = Settings(1.8, 360, spectralRadius=1.)
settings.solution.file.write = not testIsActive
mbs.SolveDynamic(settings)
if not testIsActive: #the free vibration of the hyper-reduced cantilever
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    mbs.SolutionViewer()
energies = np.array(energies)
energyDrift = np.max(np.abs(energies - energies[0]))/energies[0]
exu.Print('femReducedSolidForcesTest: the energy', energies[0], 'of the undamped vibration, its largest change', energyDrift)
Check(len(energies) == 361 and energyDrift < 1e-3, 'the energy of the undamped vibration: ' + str(energyDrift))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#Neo-Hooke: the static tip under a load apart from the training (along z with an axial load), the item through
#mbs.ComputeItem in Newton's method against the full mesh
neoHooke = MaterialSolidNeoHooke(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
(femNH, rootNH, evaluatorNH, UNH) = Cantilever(neoHooke)
PsiNH = femNH.modeBasis['matrix']
(SC, mbs, body) = ReducedBody(femNH)
mbs.Assemble()
ltgNH = mbs.systemData.GetNodeLTGODE2(body['nGenericODE2'])
def ItemAt(q, what):
    coordinates = mbs.systemData.GetODE2Coordinates()
    coordinates[ltgNH] = q
    mbs.systemData.SetODE2Coordinates(coordinates)
    return mbs.ComputeItem(body['oReducedSolidForces'], what)
F = TipLoad(femNH, [-50, 0, 100])
qNH = StaticReduced(lambda q: ItemAt(q, exu.ComputeItemType.ODE2LHS), lambda q: ItemAt(q, exu.ComputeItemType.JacobianODE2),
                    PsiNH.T @ F, PsiNH.shape[1])
tipFull = TipDisplacement(femNH, StaticFull(femNH, evaluatorNH, rootNH, F))
staticError = cMath.norm(TipDisplacement(femNH, PsiNH @ qNH) - tipFull)/cMath.norm(tipFull)
exu.Print('femReducedSolidForcesTest: Neo-Hooke,', len(femNH.hyperReduction['weights']), 'elements sampled; the static tip', tipFull,
          'of the full mesh, error of the reduced body', staticError)
Check(staticError < 3e-2 and tipFull[2] > 0.25, 'the static tip of the Neo-Hookean body: ' + str(staticError))

result = failed + vibrationError + staticError
exu.Print('solution of femReducedSolidForcesTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #Newton's method of the static states and of the time integration
