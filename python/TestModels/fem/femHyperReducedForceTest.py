#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The hyper-reduced elastic force of a geometrically nonlinear reduced body (FEMmodel.TrainECSW,
#           ComputeReducedSVKTensors, MeshEvaluator.ProjectedElementForces of the sampled elements): a TET10 cantilever
#           1 x 0.1 x 0.1 of St. Venant-Kirchhoff material, clamped at x = 0, reduced by four eigenmodes with the root
#           clamped and the modal derivatives of the lowest two; the elements and weights of energy-conserving sampling
#           and weighting (ECSW) trained on the nonlinear static states of tip loads along y, z and at 45 and 135
#           degrees, with the rows of the reduced linear stiffness; validated on loads apart from the training (30
#           degrees in the y-z plane, and along z with an axial load): the sampled force against the full force
#           projected on the basis (Galerkin) and the static tip displacement against the full mesh, the sampled elements
#           fewer with a larger tolerance, the training streamed in blocks against one block, the linear frequencies of
#           the sampled model, the exact cubic force of the reduced SVK tensors against the Galerkin force; the free
#           vibration released from the static deflection of 0.35 at 30 degrees, the reduced body as
#           ObjectFFRFreducedOrder with the sampled force in a forceUserFunction against ObjectSolidFEM. The result is
#           the number of failed checks plus the errors of the tip and the number of sampled elements divided by 1000.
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
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.FEM.nonlinear import MeshEvaluator, CreateSolidFEM
import numpy as np
from scipy.linalg import eigh
from scipy.sparse.linalg import splu

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femHyperReducedForceTest: FAILED: ' + message)
        failed += 1

material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3) #St. Venant-Kirchhoff
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[10, 1, 1], elementType='Tet10')
fem.ComputeMassAndStiffnessMatrices(material)
M = fem.GetMassMatrix(sparse=True)
n = fem.NumberOfCoordinates()
root = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
tip = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
weights = fem.GetNodeWeightsFromSurfaceAreas(tip)
tipRows = 3*np.array(tip)[:, None] + np.arange(3)
free = np.delete(np.arange(n), (3*np.array(root)[:, None] + np.arange(3)).ravel())
evaluator = MeshEvaluator(fem, material)

def TipLoad(force):
    """the force (3 values) distributed to the tip nodes by their weights"""
    F = np.zeros(n)
    F[tipRows] = np.outer(weights, force)
    return F

def TipDisplacement(u):
    return weights @ u[tipRows]

def StaticFull(F, steps=3):
    """the static state of the full mesh, root clamped, by Newton's method in load steps"""
    u = np.zeros(n)
    for s in range(1, steps + 1):
        for iteration in range(20):
            r = evaluator.InternalForces(u) - s/steps*F
            if cMath.norm(r[free]) < 1e-11*cMath.norm(F):
                break
            u[free] -= splu(evaluator.TangentStiffness(u)[free][:, free].tocsc()).solve(r[free])
    return u

def StaticReduced(Force, Tangent, F, steps=4):
    """the static coordinates of the reduced body with the reduced force Force(q) and its tangent Tangent(q)"""
    q = np.zeros(Psi.shape[1])
    for s in range(1, steps + 1):
        for iteration in range(20):
            r = Force(q) - s/steps*(Psi.T @ F)
            if cMath.norm(r) < 1e-11*cMath.norm(Psi.T @ F):
                break
            q -= np.linalg.solve(Tangent(q), r)
    return q

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the basis: four eigenmodes with the root clamped and the modal derivatives of the lowest two (m = 7)
fem.ComputeHurtyCraigBamptonModes([root], 4, computationMode=HCBstaticModeSelection.RBE2, frame='firstInterface')
fem.EnrichBasis(fem.ComputeModalDerivatives(modeIndices=[0, 1], tolerance=0))
Psi = fem.modeBasis['matrix']
m = Psi.shape[1]

def Galerkin(q):
    """the full force projected on the basis"""
    return Psi.T @ evaluator.InternalForces(Psi @ q)
def GalerkinTangent(q):
    return Psi.T @ (evaluator.TangentStiffness(Psi @ q) @ Psi)

def Sampled(ecsw):
    """the force of the sampled elements and its tangent by central differences, all states in one call"""
    def Force(q):
        return evaluator.ProjectedElementForces(Psi, q, ecsw['elementNumbers']) @ ecsw['weights']
    def Tangent(q):
        e = 1e-6*max(np.max(np.abs(q)), 1e-2)
        G = evaluator.ProjectedElementForces(Psi, np.hstack([q[:, None] + e*np.eye(m), q[:, None] - e*np.eye(m)]),
                                             ecsw['elementNumbers']) @ ecsw['weights']
        return (G[:m*m] - G[m*m:]).reshape(m, m).T/(2*e)
    return (Force, Tangent)

#the training: the nonlinear static states of four tip loads in two steps each (8 snapshots)
training = [TipLoad([0, 100, 0]), TipLoad([0, 0, 100]), TipLoad([0, 50*np.sqrt(2), 50*np.sqrt(2)]), TipLoad([0, -50*np.sqrt(2), 50*np.sqrt(2)])]
U = fem.ComputeNonlinearSnapshots(loadVectors=np.column_stack(training), loadSteps=2)
ecsw = fem.TrainECSW(snapshotCoordinates=U, tolerance=1e-3)
nElements = len(ecsw['elementNumbers'])
Check(fem.hyperReduction is ecsw and ecsw['basisColumns'] == m and ecsw['numberOfSnapshots'] == 8 and ecsw['numberOfBlocks'] == 1
      and ecsw['error'] <= 1e-3 and np.all(ecsw['weights'] > 0) and np.all(np.diff(ecsw['elementNumbers']) > 0),
      'the stored hyper-reduction')
sample = ecsw['elementNumbers'][::-1] #the projected forces of a subset of elements, in any order: the columns of all
Check(np.array_equal(evaluator.ProjectedElementForces(Psi, U[:m, :3], sample),
                     evaluator.ProjectedElementForces(Psi, U[:m, :3])[:, np.searchsorted(evaluator.elementNumbers, sample)]),
      'ProjectedElementForces of a subset of the elements')
counts = [len(fem.TrainECSW(snapshotCoordinates=U, tolerance=tolerance)['weights']) for tolerance in [1e-2, 1e-4]]
streamed = fem.TrainECSW(snapshotCoordinates=U, tolerance=1e-3, memoryLimit=8*(8 + 2*m)*m*20) #three blocks of 20 elements
exu.Print('femHyperReducedForceTest: sampled elements of 60 at the tolerances 1e-2, 1e-3, 1e-4:', counts[0], nElements, counts[1],
          '; streamed in', streamed['numberOfBlocks'], 'blocks', len(streamed['weights']), 'elements, residual', streamed['error'])
Check(counts[0] < nElements < counts[1] < 60, 'fewer elements with a larger tolerance: ' + str(counts))
Check(streamed['numberOfBlocks'] == 3 and streamed['error'] <= 1e-3 and abs(len(streamed['weights']) - nElements) <= 3,
      'streamed as many elements as in one block')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the validation apart from the training: 30 degrees in the y-z plane, and along z with an axial load
validation = [TipLoad([0, 100*cMath.cos(np.pi/6), 100*cMath.sin(np.pi/6)]), TipLoad([-50, 0, 100])]
fullStates = [StaticFull(F) for F in validation]
fem.hyperReduction = ecsw #of the tolerance 1e-3 again
(Force, Tangent) = Sampled(ecsw)
tensors = fem.ComputeReducedSVKTensors()
def ForceSVK(q):
    return tensors['K1'] @ q + np.einsum('ijk,j,k->i', tensors['K2'], q, q) + np.einsum('ijkl,j,k,l->i', tensors['K3'], q, q, q)
def TangentSVK(q):
    return tensors['K1'] + 2*np.einsum('ijk,k->ij', tensors['K2'], q) + 3*np.einsum('ijkl,k,l->ij', tensors['K3'], q, q)
(errorsGalerkin, errorsSampled, forceErrors, errorsSVK, tangentErrorSVK) = ([], [], [], [], 0.)
for (F, u) in zip(validation, fullStates):
    tipFull = TipDisplacement(u)
    qGalerkin = StaticReduced(Galerkin, GalerkinTangent, F)
    qSampled = StaticReduced(Force, Tangent, F)
    errorsGalerkin.append(cMath.norm(TipDisplacement(Psi @ qGalerkin) - tipFull)/cMath.norm(tipFull))
    errorsSampled.append(cMath.norm(TipDisplacement(Psi @ qSampled) - tipFull)/cMath.norm(tipFull))
    forceErrors.append(cMath.norm(Force(qGalerkin) - Galerkin(qGalerkin))/cMath.norm(Galerkin(qGalerkin)))
    errorsSVK.append(cMath.norm(ForceSVK(qGalerkin) - Galerkin(qGalerkin))/cMath.norm(Galerkin(qGalerkin)))
    tangentErrorSVK = max(tangentErrorSVK, np.max(np.abs(TangentSVK(qGalerkin) - GalerkinTangent(qGalerkin)))/np.max(np.abs(GalerkinTangent(qGalerkin))))
exu.Print('femHyperReducedForceTest: the tip against the full mesh, Galerkin', max(errorsGalerkin), ', sampled', max(errorsSampled),
          '; the sampled force against the Galerkin force', max(forceErrors), '; the SVK tensors', max(errorsSVK), tangentErrorSVK)
Check(max(errorsGalerkin) < 3e-2 and max(errorsSampled) < 3e-2 and abs(max(errorsSampled) - max(errorsGalerkin)) < 1e-2,
      'the sampled force as accurate as the Galerkin force: ' + str(errorsSampled))
Check(max(forceErrors) < 0.2, 'the sampled force against the Galerkin force: ' + str(forceErrors))
Check(max(errorsSVK) < 1e-7 and tangentErrorSVK < 1e-7, 'the reduced SVK tensors against the Galerkin force: ' + str(errorsSVK))

#the linear frequencies of the sampled model against those of the reduced stiffness
Kr = GalerkinTangent(np.zeros(m))
Mr = Psi.T @ (M @ Psi)
frequencyError = np.max(np.abs(np.sqrt(eigh(Tangent(np.zeros(m)), Mr, eigvals_only=True)/eigh(Kr, Mr, eigvals_only=True)) - 1))
exu.Print('femHyperReducedForceTest: the linear frequencies of the sampled model against the reduced stiffness', frequencyError)
Check(frequencyError < 1e-2 and np.max(np.abs(Tangent(np.zeros(m)) - tensors['K1']))/np.max(np.abs(Kr)) < 1e-2,
      'the linear frequencies of the sampled model: ' + str(frequencyError))

#stored with the FEMmodel, cleared by a new basis
copy = FEMmodel()
copy.SetWithDictionary(fem.GetDictionary())
Check(np.array_equal(copy.hyperReduction['elementNumbers'], ecsw['elementNumbers']), 'hyperReduction in the dictionary of the FEMmodel')
copy.modeBasis = dict(copy.modeBasis)
Check(copy.hyperReduction == {}, 'hyperReduction cleared by a new basis')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the free vibration released from the static deflection at 30 degrees: ObjectSolidFEM against the reduced body with
#the sampled force in a forceUserFunction, its frame held
def Settings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.timeIntegration.endTime = 0.3 #half a period of the lowest mode
    settings.timeIntegration.numberOfSteps = 30
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.8 #the modal derivatives are stiff
    settings.timeIntegration.newton.relativeTolerance = 1e-8
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

SC = exu.SystemContainer()
mbs = SC.AddSystem()
[oSolid, nodes] = CreateSolidFEM(mbs, fem, material)
mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
for node in root:
    for k in range(3):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[node], coordinate=k))]))
mbs.Assemble()
mbs.systemData.SetODE2Coordinates(fullStates[0], configuration=exu.ConfigurationType.Initial) #the mesh nodes are the first nodes
tipsFull = [] #the tip displacement at each step
def PostStepFull(mbs, t):
    tipsFull.append(TipDisplacement(mbs.systemData.GetODE2Coordinates()))
    return True
mbs.SetPostStepUserFunction(PostStepFull)
mbs.SolveDynamic(Settings())

reduced = exu.SystemContainer()
mbsReduced = reduced.AddSystem()
body = mbsReduced.CreateFFRFReducedOrderObject(name=None, femInterface=fem, rigidBodyNodeType=exu.NodeType.RotationRxyz)['FFRFReducedOrderObjectDict']
mbsReduced.SetObjectParameter(body['oFFRFreducedOrder'], 'stiffnessMatrixReduced', np.zeros((m, m))) #the sampled force is the whole elastic force
def UFforce(mbs, t, itemNumber, q, q_t):
    f = np.zeros(len(q))
    f[6:] = -Force(np.array(q[6:]))
    return f
mbsReduced.SetObjectParameter(body['oFFRFreducedOrder'], 'forceUserFunction', UFforce)
mGround = mbsReduced.AddMarker(MarkerNodeCoordinate(nodeNumber=mbsReduced.AddNode(NodePointGround()), coordinate=0))
for k in range(6):
    mbsReduced.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbsReduced.AddMarker(MarkerNodeCoordinate(nodeNumber=body['nRigidBody'], coordinate=k))]))
mbsReduced.SetNodeParameter(body['nGenericODE2'], 'initialCoordinates', StaticReduced(Force, Tangent, validation[0]))
mbsReduced.Assemble()
tipsReduced = []
def PostStepReduced(mbs, t):
    tipsReduced.append(TipDisplacement(Psi @ mbs.GetNodeOutput(body['nGenericODE2'], exu.OutputVariableType.Coordinates)))
    return True
mbsReduced.SetPostStepUserFunction(PostStepReduced)
mbsReduced.SolveDynamic(Settings())
(tipsFull, tipsReduced) = (np.array(tipsFull), np.array(tipsReduced))
vibrationError = np.max(np.abs(tipsReduced - tipsFull))/np.max(np.abs(tipsFull))
exu.Print('femHyperReducedForceTest: the free vibration, the tip at the end', tipsFull[-1], 'full,', tipsReduced[-1],
          'reduced; error', vibrationError)
Check(len(tipsFull) == 31 and len(tipsReduced) == 31 and tipsFull[-1][1] < -0.25 and vibrationError < 5e-2,
      'the free vibration of the reduced body against ObjectSolidFEM: ' + str(vibrationError))

result = failed + max(errorsSampled) + vibrationError + nElements/1000
exu.Print('solution of femHyperReducedForceTest=', result)
exu.sys['testResult'] = result
exu.sys['testTolerance'] = 1e-8 #Newton's method of the static states and of the time integration
