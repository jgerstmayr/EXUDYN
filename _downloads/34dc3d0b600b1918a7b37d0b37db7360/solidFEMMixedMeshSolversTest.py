#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A mesh of several element types with the static, the implicit and the explicit solvers: a bar of a HEX8,
#           a WEDGE6, a PYRAMID5 and a TET4 block and one of a HEX20, a WEDGE15 and a TET10 block, merged, clamped at
#           x = 0, under gravity and a tip force; CreateSolidFEM makes one ObjectSolidFEM of each bar, the reference
#           is one ObjectSolidFEM per type (CreateSolidFEM per element set) on the same nodes: the static solution,
#           generalized-alpha with the consistent mass, RK44 with the lumped mass - the mass inverse per body
#           (timeIntegration.explicit.computeMassMatrixInversePerBody) against the inverse of the system mass matrix,
#           the refusal of the inverse per body for the objects per type, which share nodes -; DOPRI5 with the lumped
#           mass against the implicit trapezoidal rule; the lumped mass of the bar; the static tip deflection of the
#           bar against the same cells as HEX8 or HEX20 only; two HEX8 blocks as two objects sharing the nodes at
#           x = 0: the inverse per body against the system inverse with these nodes clamped, refused with them free.
#           The result is the number of failed checks plus the static tip deflection of the first bar.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-12
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the first bar is drawn in its motion

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMMixedMeshSolversTest: FAILED: ' + message)
        failed += 1

b = 0.2 #the cross section b x b; each block 0.5 x b x b of 2 x 1 x 1 cells
density = 100.
material = MaterialSolidNeoHooke(density=density, youngsModulus=1e6, poissonsRatio=0.3)
tipForce = [0, 2., -10.]

def Bar(types):
    """the blocks of types along x, merged at their common nodes, an element set per type; returns the FEMmodel and
    the length"""
    fem = FEMmodel()
    for (k, elementType) in enumerate(types):
        part = FEMmodel()
        part.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 1, 1], elementType=elementType,
                             transformation=exu.HT(translation=[0.5*k, 0, 0]))
        if k == 0:
            fem = part
        else:
            fem.Merge(part, tolerance=1e-10)
    for (elementType, (numbers, elements)) in fem.GetSolidElementsByType().items():
        fem.AddElementSet(elementType, numbers)
    return fem, 0.5*len(types)

def Model(types, asMesh, lumpedMass=False, clamped=True):
    """the bar of types as one ObjectSolidFEM of CreateSolidFEM (asMesh=True) or one per type on the same nodes;
    returns the system container, the system, the FEMmodel, the mesh nodes, the objects and the tip node"""
    fem, L = Bar(types)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    options = {'lumpedMass': lumpedMass}
    if 'Hex20' in types:
        options['enforceFullIntegration'] = True #a row of Hex20 one element thick
    if asMesh:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, **options)
        objects = [oMesh]
    else:
        nodes = None
        objects = []
        for elementType in fem.GetSolidElementsByType():
            [o, nodes] = CreateSolidFEM(mbs, fem, material, elementSet=elementType, nodeNumbers=nodes, **options)
            objects.append(o)
    for o in objects:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=o)), loadVector=[0, 0, -9.81]))
    tipNode = nodes[fem.GetNodeAtPoint([L, b, b])]
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=tipNode)), loadVector=tipForce))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in (fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]) if clamped else []):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.Assemble()
    return SC, mbs, fem, nodes, objects, tipNode

def Settings(steps=20, endTime=0.02, perBody=False):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.numberOfLoadSteps = 2
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.numberOfSteps = steps
    settings.timeIntegration.endTime = endTime
    settings.timeIntegration.newton.modifiedNewtonInLocalFrame = False #the mesh nodes get a local frame, the single elements none: the same iteration in both runs
    settings.timeIntegration.explicit.computeMassMatrixInversePerBody = perBody
    return settings

def Displacements(mbs, nodes):
    return np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])

def Difference(a, b):
    """the largest difference relative to the largest value"""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return float(np.max(np.abs(a - b))/max(np.max(np.abs(b)), 1e-300))

printToConsole = exu.config.printToConsole
bars = [('Hex8+Wedge6+Pyramid5+Tet4', ['Hex8', 'Wedge6', 'Pyramid5', 'Tet4'], 'Hex8'),
        ('Hex20+Wedge15+Tet10', ['Hex20', 'Wedge15', 'Tet10'], 'Hex20')]
tip = 0.
for (name, types, singleType) in bars:
    #static and generalized-alpha with the consistent mass, the mesh against the objects per type
    results = []
    for asMesh in [True, False]:
        SC, mbs, fem, nodes, objects, tipNode = Model(types, asMesh)
        mbs.SolveStatic(Settings())
        static = Displacements(mbs, nodes)
        mbs.SolveDynamic(Settings(), solverType=exu.DynamicSolverType.GeneralizedAlpha)
        results.append((static, Displacements(mbs, nodes), len(objects)))
    ((staticMesh, implicitMesh, nMesh), (staticTypes, implicitTypes, nTypes)) = results
    exu.Print(name + ': one ObjectSolidFEM against ' + str(nTypes) + ' per type: static', Difference(staticMesh, staticTypes),
              ', generalized-alpha', Difference(implicitMesh, implicitTypes))
    Check(nMesh == 1 and nTypes == len(types), name + ': the objects')
    Check(Difference(staticMesh, staticTypes) < 1e-12, name + ': the static displacements')
    Check(Difference(implicitMesh, implicitTypes) < 1e-11, name + ': generalized-alpha')
    if singleType == 'Hex8':
        tip = staticMesh[fem.GetNodeAtPoint([0.5*len(types), b, b]), 2]

    #the same cells as one element type: the deflection within the difference of the element types
    SC, mbs, fem1, nodes1, objects1, tipNode1 = Model([singleType]*len(types), True)
    mbs.SolveStatic(Settings())
    tipSingle = mbs.GetNodeOutput(tipNode1, exu.OutputVariableType.Displacement)[2]
    tipMixed = staticMesh[fem.GetNodeAtPoint([0.5*len(types), b, b]), 2]
    exu.Print(name + ': the static tip deflection', tipMixed, ', the same cells as ' + singleType, tipSingle)
    Check(abs(tipMixed/tipSingle - 1) < 0.05, name + ': the tip deflection against ' + singleType)

    #RK44 with the lumped mass: the inverse per body of the mesh against the inverse of the system mass matrix, and
    #against the objects per type
    explicit = {}
    for (asMesh, perBody) in [(True, True), (True, False), (False, False)]:
        if asMesh and perBody: #the mass matrix of the free bar
            SC, mbs, fem, nodes, objects, tipNode = Model(types, asMesh, lumpedMass=True, clamped=False)
            [M, K, D] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
            mass = np.sum(M.diagonal())/3
            volume = 0.5*len(types)*b*b
            exu.Print(name + ': the lumped mass', mass, ', density times volume', density*volume,
                      '; off the diagonal', abs(M - np.diag(M.diagonal())).max())
            Check(abs(mass/(density*volume) - 1) < 1e-12 and abs(M - np.diag(M.diagonal())).max() == 0, name + ': the lumped mass')
        SC, mbs, fem, nodes, objects, tipNode = Model(types, asMesh, lumpedMass=True)
        mbs.SolveDynamic(Settings(steps=400, perBody=perBody), solverType=exu.DynamicSolverType.RK44)
        explicit[(asMesh, perBody)] = Displacements(mbs, nodes)
    exu.Print(name + ': RK44, lumped mass: the inverse per body against the system inverse',
              Difference(explicit[(True, True)], explicit[(True, False)]), ', against the objects per type',
              Difference(explicit[(True, True)], explicit[(False, False)]))
    Check(Difference(explicit[(True, True)], explicit[(True, False)]) < 1e-12, name + ': RK44, the inverse per body')
    Check(Difference(explicit[(True, True)], explicit[(False, False)]) < 1e-12, name + ': RK44, the objects per type')

    #the objects per type share the nodes at the interfaces of the types: the inverse per body is refused
    SC, mbs, fem, nodes, objects, tipNode = Model(types, False, lumpedMass=True)
    message = ''
    exu.config.printToConsole = False
    try:
        mbs.SolveDynamic(Settings(steps=10, perBody=True), solverType=exu.DynamicSolverType.RK44)
    except exu.ExudynError as error:
        message = str(error)
    exu.config.printToConsole = printToConsole
    exu.Print(name + ': the inverse per body of the objects per type:', message.split('\n')[0][:160])
    Check('share no nodes' in message and 'object ' + str(objects[0]) in message, name + ': the refusal of the inverse per body')

    #DOPRI5 (automatic step size) with the lumped mass against the trapezoidal rule (generalized-alpha without numerical
    #damping) at small steps
    SC, mbs, fem, nodes, objects, tipNode = Model(types, True, lumpedMass=True)
    settings = Settings(steps=400, perBody=True)
    settings.timeIntegration.absoluteTolerance = 1e-10
    settings.timeIntegration.relativeTolerance = 1e-8
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.DOPRI5)
    dopri = mbs.GetNodeOutput(tipNode, exu.OutputVariableType.Displacement)
    SC, mbs, fem, nodes, objects, tipNode = Model(types, True, lumpedMass=True)
    settings = Settings(steps=400)
    settings.timeIntegration.generalizedAlpha.spectralRadius = 1.
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.TrapezoidalIndex2)
    trapezoidal = mbs.GetNodeOutput(tipNode, exu.OutputVariableType.Displacement)
    exu.Print(name + ': the tip displacement, DOPRI5', dopri, ', trapezoidal rule', trapezoidal, ':', Difference(dopri, trapezoidal))
    Check(Difference(dopri, trapezoidal) < 2e-3, name + ': DOPRI5 against the trapezoidal rule')

#two Hex8 blocks on either side of x = 0, one ObjectSolidFEM each, sharing the nodes at x = 0: the inverse per body
#works where the shared nodes are fixed by CoordinateConstraint to the ground and is refused where they are free
def TwoBlocks(clampedAt):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 1, 1], elementType='Hex8')
    part = FEMmodel()
    part.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 1, 1], elementType='Hex8', transformation=exu.HT(translation=[-0.5, 0, 0]))
    fem.Merge(part, tolerance=1e-10)
    fem.AddElementSet('right', [0, 1])
    fem.AddElementSet('left', [2, 3])
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = None
    for elementSet in ['right', 'left']:
        [o, nodes] = CreateSolidFEM(mbs, fem, material, elementSet=elementSet, nodeNumbers=nodes, lumpedMass=True)
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=o)), loadVector=[0, 0, -9.81]))
    for x in [0.5, -0.5]:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[fem.GetNodeAtPoint([x, b, b])])),
                                    loadVector=tipForce))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([clampedAt, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.Assemble()
    return mbs, nodes

twoBlocks = {}
for perBody in [True, False]:
    mbs, nodes = TwoBlocks(0.)
    mbs.SolveDynamic(Settings(steps=400, perBody=perBody), solverType=exu.DynamicSolverType.RK44)
    twoBlocks[perBody] = Displacements(mbs, nodes)
exu.Print('two blocks sharing the clamped nodes: the inverse per body against the system inverse',
          Difference(twoBlocks[True], twoBlocks[False]), ', the largest displacement', np.max(np.abs(twoBlocks[False])))
Check(Difference(twoBlocks[True], twoBlocks[False]) < 1e-12 and np.max(np.abs(twoBlocks[False])) > 1e-4,
      'two blocks sharing the clamped nodes: the inverse per body')
mbs, nodes = TwoBlocks(-0.5) #the shared nodes at x = 0 are free
message = ''
exu.config.printToConsole = False
try:
    mbs.SolveDynamic(Settings(steps=10, perBody=True), solverType=exu.DynamicSolverType.RK44)
except exu.ExudynError as error:
    message = str(error)
exu.config.printToConsole = printToConsole
exu.Print('two blocks sharing free nodes:', message.split('\n')[0][:160])
Check('share no nodes' in message and 'fixed by a CoordinateConstraint' in message, 'two blocks sharing free nodes: the refusal')

if not testIsActive: #the first bar swinging under gravity and the tip force, the Mises stress as contour
    SC, mbs, fem, nodes, objects, tipNode = Model(bars[0][1], True, lumpedMass=True)
    SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SC.visualizationSettings.contour.outputVariableComponent = -1
    settings = Settings(steps=20000, endTime=1., perBody=True)
    settings.solution.solutionWritePeriod = 0.005
    settings.solution.storeInternal = True
    mbs.SolveDynamic(settings, solverType=exu.DynamicSolverType.RK44)
    mbs.SolutionViewer()

exu.Print('failed checks:', failed)
u = failed + tip
exu.Print('solution of solidFEMMixedMeshSolversTest=', u)
exu.sys['testResult'] = u
