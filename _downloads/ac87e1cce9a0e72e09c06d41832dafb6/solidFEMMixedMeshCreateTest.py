#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  CreateSolidFEM of a mesh of several element types: one ObjectSolidFEM of the whole mesh, whose elementNodes
#           are GetSolidElements(padded=True) and whose node numbers are those of the FEMmodel; a bar of a TET4, a
#           HEX8, a WEDGE6 and a PYRAMID5 block and one of a TET10, a HEX20 and a WEDGE15 block (the full rule),
#           merged, clamped at x = 0, the tetrahedra of a J2 plastic material and the others elastic, stored per
#           element set (SetMaterial), under gravity, an initial stress at the points and a pressure on the faces of
#           the free end, MarkerSuperElementSurface with the faces of GetSolidElementFaceNodes: against one
#           ObjectSolidFEM per type of CreateSolidFEM on the same nodes, the static displacements, the data nodes of
#           the history, the stresses at the points; CreateSolidElementsFromFEM: an ObjectSolidTetrahedron or
#           ObjectSolidElement per element with the initial stress of its points, the views at a point in each type;
#           GetSolidElements(padded=True); the refusals. The result is the number of failed checks plus the static
#           tip deflection of the first bar.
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
from exudyn.FEM.nonlinear import CreateSolidFEM, CreateSolidElementsFromFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMMixedMeshCreateTest: FAILED: ' + message)
        failed += 1

b = 0.2 #the cross section b x b; each block 0.5 x b x b of 2 x 1 x 1 cells
elastic = MaterialSolidBasic(density=100, youngsModulus=1e8, poissonsRatio=0.3)
tetrahedra = ('Tet4', 'Tet10')
pointsOfType = {'Tet4': 1, 'Tet10': 4, 'Hex8': 8, 'Hex20': 27, 'Wedge6': 6, 'Wedge15': 9, 'Pyramid5': 8} #Hex20 full rule

def Bar(types, yieldStress):
    """the blocks of types along x, merged at their common nodes, an element set and a material per type, the
    tetrahedra plastic with yieldStress"""
    plastic = MaterialSolidBasic(density=100, youngsModulus=1e8, poissonsRatio=0.3, plasticity=LawPlasticityJ2(yieldStress=yieldStress))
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
        fem.SetMaterial(plastic if elementType in tetrahedra else elastic, elementType)
    return fem, 0.5*len(types)

def InitialStress(x):
    """an initial stress field in Voigt form, of the positions of the points"""
    return [2e3*x[0], -1e3*x[1], 500., 300*x[2], 0., 800*x[0]*x[1]]

def Model(fem, L, asMesh):
    """the bar as one ObjectSolidFEM of CreateSolidFEM (asMesh=True) or one per type on the same nodes; returns the
    system container, the system, the mesh nodes, the objects with their element numbers and for the mesh the views of
    CreateSolidElementsFromFEM at a point in an element of each type, [elementType, point, object, localPosition]"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    options = {'enforceFullIntegration': True} if 'Hex20' in fem.GetSolidElementsByType() else {}
    if asMesh:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, **options)
        objects = [(oMesh, np.arange(len(fem.GetSolidElements(padded=True))))]
    else:
        nodes = None
        objects = []
        for (elementType, (numbers, elements)) in fem.GetSolidElementsByType().items():
            [o, nodes] = CreateSolidFEM(mbs, fem, elementSet=elementType, nodeNumbers=nodes, **options)
            objects.append((o, numbers))
    tipNodes = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    tipElement = fem.GetSolidElementFaces(tipNodes)[0, 0]
    for (o, numbers) in objects:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=o)), loadVector=[0, 0, -9.81]))
        if tipElement in numbers: #a force on the nodes of the free end: the node numbers of the FEMmodel are those of
            #the object of the whole mesh, the object of one type numbers the nodes of its elements
            local = {int(n): k for (k, n) in enumerate(mbs.GetObject(o)['nodeNumbers'])}
            meshNodes = [local[int(nodes[k])] for k in tipNodes]
            marker = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=o, meshNodeNumbers=meshNodes, weightingFactors=[1/len(meshNodes)]*len(meshNodes)))
            mbs.AddLoad(LoadForceVector(markerNumber=marker, loadVector=[0, 5., -20.]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.Assemble()
    for (o, numbers) in objects: #the initial configuration is the reference one; the outputs of the reference
        #configuration have no history of the data nodes
        points = mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.Position)
        mbs.SetObjectParameter(o, 'initialStress', np.array([InitialStress(x) for x in points]))
    views = []
    for (elementType, (numbers, elements)) in (fem.GetSolidElementsByType().items() if asMesh else []):
        X = fem.GetNodePositionsAsArray()[elements[0]]
        point = 0.7*np.mean(X, axis=0) + 0.3*X[0] #inside, at natural coordinates other than those of the centre
        views.append([elementType, point] + CreateSolidElementsFromFEM(mbs, objects[0][0], point=point))
    mbs.Assemble()
    return SC, mbs, nodes, objects, views

def Settings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.numberOfLoadSteps = 4
    return settings

def PerElement(mbs, fem, objects, variable):
    """the outputs at the points of the objects, per element number of the mesh"""
    types = {int(e): elementType for (elementType, (numbers, elements)) in fem.GetSolidElementsByType().items() for e in numbers}
    result = {}
    for (o, numbers) in objects:
        values = mbs.GetObjectOutputIntegrationPoints(o, variable)
        start = np.cumsum([0] + [pointsOfType[types[int(e)]] for e in numbers])
        for (k, e) in enumerate(numbers):
            result[int(e)] = values[start[k]:start[k + 1]]
    return result

def DataNodes(mbs, objects):
    """the coordinates of the data nodes of the history, per element number of the mesh"""
    result = {}
    for (o, numbers) in objects:
        dataNodes = mbs.GetObject(o)['dataNodeNumbers']
        for (k, e) in enumerate(numbers):
            if len(dataNodes):
                result[int(e)] = np.array(mbs.GetNodeOutput(dataNodes[k], exu.OutputVariableType.Coordinates))
    return result

def Difference(a, b):
    """the largest difference relative to the largest value"""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return float(np.max(np.abs(a - b))/max(np.max(np.abs(b)), 1e-300))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
tip = 0.
for (types, yieldStress) in [(['Tet4', 'Hex8', 'Wedge6', 'Pyramid5'], 2e4), (['Tet10', 'Hex20', 'Wedge15'], 3e4)]:
    name = '+'.join(types)
    fem, L = Bar(types, yieldStress)
    byType = fem.GetSolidElementsByType()
    #GetSolidElements(padded=True): the rows of the element numbers, the smaller elements padded with -1
    padded = fem.GetSolidElements(padded=True)
    Check(padded.shape == (sum(len(numbers) for (numbers, elements) in byType.values()), max(elements.shape[1] for (numbers, elements) in byType.values()))
          and all(np.array_equal(padded[numbers, :elements.shape[1]], elements) and np.all(padded[numbers, elements.shape[1]:] == -1)
                  for (numbers, elements) in byType.values()), name + ': GetSolidElements(padded=True)')
    Check(np.array_equal(fem.GetSolidElements(types[1], padded=True), byType[types[1]][1]), name + ': GetSolidElements(padded=True) of one type')

    results = []
    for asMesh in [True, False]:
        SC, mbs, nodes, objects, views = Model(fem, L, asMesh)
        mbs.SolveStatic(Settings())
        results.append({'static': np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes]),
                        'stress': PerElement(mbs, fem, objects, exu.OutputVariableType.StressLocal),
                        'history': DataNodes(mbs, objects)})
        if asMesh:
            (SCmesh, mbsMesh, nodesMesh, oMesh, viewsMesh) = (SC, mbs, nodes, objects[0][0], views)
    (mesh, perType) = results
    data = mbsMesh.GetObject(oMesh)
    Check(len(objects) == len(types) and np.array_equal(np.array(data['elementNodes']), padded)
          and [int(n) for n in data['nodeNumbers']] == [int(n) for n in nodesMesh], name + ': one ObjectSolidFEM on the nodes of the FEMmodel, its rows those of GetSolidElements(padded=True)')
    nHistory = [len(mesh['history'][e]) for e in range(len(padded))]
    Check(all(nHistory[e] == (7*pointsOfType[t] if t in tetrahedra else 0) for (t, (numbers, elements)) in byType.items() for e in numbers),
          name + ': the data nodes of the history, 7 values per point of the tetrahedra, none for the other types')
    plasticStrain = max(np.max(np.abs(mesh['history'][e])) for e in range(len(padded)) if nHistory[e])
    differences = [Difference(mesh['static'], perType['static']),
                   Difference(np.vstack([mesh['stress'][e] for e in range(len(padded))]), np.vstack([perType['stress'][e] for e in range(len(padded))])),
                   Difference(np.concatenate([mesh['history'][e] for e in range(len(padded)) if nHistory[e]]),
                              np.concatenate([perType['history'][e] for e in range(len(padded)) if nHistory[e]]))]
    exu.Print(name + ': one ObjectSolidFEM against one per type: the displacements, the stresses at the points and the '
              'history differ by', differences, '; the largest history value', plasticStrain)
    Check(plasticStrain > 1e-5, name + ': the tetrahedra yield')
    Check(max(differences) < 1e-10, name + ': one object against one per type: ' + str(differences))
    if types[0] == 'Tet4':
        tip = mesh['static'][fem.GetNodeAtPoint([L, b, b]), 2]

    #CreateSolidElementsFromFEM: a view of an element of each type at a point, its position against the embedded
    #point of the mesh, its stresses at the points against those of its element in the mesh
    for (elementType, point, [oView], localPosition) in viewsMesh:
        numbers = byType[elementType][0]
        embedded = fem.GetEmbeddedPoint(point)
        view = mbsMesh.GetObject(oView)
        position = mbsMesh.GetObjectOutputBody(oView, exu.OutputVariableType.Position, localPosition=localPosition)
        expected = point + np.array(embedded['weights']) @ mesh['static'][embedded['nodes']]
        viewStress = mbsMesh.GetObjectOutputIntegrationPoints(oView, exu.OutputVariableType.StressLocal)
        Check(view['objectType'] == ('SolidTetrahedron' if elementType in tetrahedra else 'SolidElement') and not view['activeElement']
              and embedded['element'] in numbers and Difference(position, expected) < 1e-12
              and Difference(viewStress, mesh['stress'][embedded['element']]) < 1e-10,
              name + ': the view of a ' + elementType + ' element: ' + str([Difference(position, expected),
                                                                           Difference(viewStress, mesh['stress'][embedded['element']])]))
    #all elements as single elements, each with the initial stress of its points
    views = CreateSolidElementsFromFEM(mbsMesh, oMesh)
    initialStress = np.array(data['initialStress'])
    start = np.cumsum([0] + [len(mesh['stress'][e]) for e in range(len(padded))])
    Check(len(views) == len(padded) and all(np.array_equal(np.array(mbsMesh.GetObject(o)['initialStress']).ravel(), initialStress[start[e]:start[e + 1]].ravel())
                                            for (e, o) in enumerate(views)), name + ': CreateSolidElementsFromFEM of all elements, their initial stress')
    if testIsActive == False and types[0] == 'Tet4':
        SCmesh.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
        SCmesh.visualizationSettings.contour.outputVariableComponent = -1
        SCmesh.visualizationSettings.bodies.deformationScaleFactor = 5
        SCmesh.renderer.Start()
        SCmesh.renderer.DoIdleTasks()
        SCmesh.renderer.Stop()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the refusals: activeElement=False, a number of integration points of the tetrahedra in a mesh of several types
try:
    CreateSolidFEM(exu.SystemContainer().AddSystem(), fem, activeElement=False)
    Check(False, 'activeElement=False not refused')
except ValueError as error:
    Check('activeElement' in str(error) and 'CreateSolidElementsFromFEM' in str(error), 'activeElement=False refused: ' + str(error))
try:
    fem.ComputeMassAndStiffnessMatrices(numberOfIntegrationPoints=4)
    Check(False, 'numberOfIntegrationPoints=4 of the tetrahedra in a mesh of several types not refused')
except ValueError as error:
    Check('numberOfIntegrationPoints' in str(error), 'numberOfIntegrationPoints=4 refused: ' + str(error))

exu.Print('solidFEMMixedMeshCreateTest: failed checks', failed, ', the tip deflection', tip)
u = failed + tip
exu.Print('solution of solidFEMMixedMeshCreateTest=', u)
exu.sys['testResult'] = u
