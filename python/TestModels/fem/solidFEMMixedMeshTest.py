#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  One ObjectSolidFEM of a mesh of several element types, its rows of elementNodes padded with -1: a bar of a
#           HEX8, a WEDGE6, a PYRAMID5 and a TET4 block, and a bar of a HEX20, a WEDGE15 and a TET10 block with an
#           initial stress, merged at their common faces, clamped at x = 0, of a Neo-Hooke material, under gravity
#           and a tip load; against one ObjectSolidElement or ObjectSolidTetrahedron per element on the same nodes:
#           the mass and stiffness matrices, the static and the dynamic solution, the energies, the outputs at the
#           integration points, the stresses at the nodes (against one ObjectSolidFEM per type), four threads with
#           small tasks; the TET4 block of a J2 plastic material in the first bar; the drawn surface; the refusals: a
#           row of no type, a -1 between the nodes, a number of integration points not of every type, a history or
#           the heat equation in an element other than a tetrahedron. The result is the number of failed checks plus
#           the static tip deflection of the first bar.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.FEM import FEMmodel
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the deformed first bar is drawn

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMMixedMeshTest: FAILED: ' + message)
        failed += 1

b = 0.2 #the cross section b x b; each block 0.5 x b x b of 2 x 2 x 2 cells
neoHooke = MaterialSolidNeoHooke(density=100, youngsModulus=1e7, poissonsRatio=0.3)
plastic = MaterialSolidBasic(density=100, youngsModulus=1e7, poissonsRatio=0.3, plasticity=LawPlasticityJ2(yieldStress=2e3))
tipLoad = [0, 1., -4.]
tetrahedra = ('Tet4', 'Tet10')

def Bar(types):
    """the blocks of types along x, merged at their common nodes; returns the FEMmodel, its length, the padded matrix
    of the elements and the type of each element"""
    fem = FEMmodel()
    for (k, elementType) in enumerate(types):
        part = FEMmodel()
        part.CreateBlockMesh(size=[0.5, b, b], divisions=[2, 2, 2], elementType=elementType,
                             transformation=exu.HT(translation=[0.5*k, 0, 0]))
        if k == 0:
            fem = part
        else:
            fem.Merge(part, tolerance=1e-10)
    byType = fem.GetSolidElementsByType()
    nElements = sum(len(numbers) for (numbers, elements) in byType.values())
    padded = np.full((nElements, max(elements.shape[1] for (numbers, elements) in byType.values())), -1)
    elementTypes = [''] * nElements
    for (elementType, (numbers, elements)) in byType.items():
        padded[numbers, :elements.shape[1]] = elements
        for e in numbers:
            elementTypes[e] = elementType
    return fem, 0.5*len(types), padded, elementTypes

def Rows(padded):
    return [[k for k in row if k != -1] for row in padded]

def PointsOfType(elementType):
    return {'Tet4': 1, 'Tet10': 4, 'Hex8': 8, 'Hex20': 8, 'Wedge6': 6, 'Wedge15': 9, 'Pyramid5': 8}[elementType]

def InitialStress(x):
    """an initial stress field in Voigt form, of the reference positions of the points"""
    return [200*x[0], -100*x[1], 50., 30*x[2], 0., 80*x[0]*x[1]]

def Model(types, asMesh, clamped=True, plasticTetrahedra=False, initialStress=False, options={}):
    """the bar of types as one ObjectSolidFEM (asMesh=True), one ObjectSolidElement or ObjectSolidTetrahedron per
    element (False) or one ObjectSolidFEM per type ('types'); returns the system container, the system, the FEMmodel,
    the length, the mesh node numbers, the bodies and the rows of the elements"""
    fem, L, padded, elementTypes = Bar(types)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    materials = [mbs.AddMaterial(neoHooke), mbs.AddMaterial(plastic)]
    elementMaterials = [1 if plasticTetrahedra and t in tetrahedra else 0 for t in elementTypes]
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
    rows = Rows(padded)
    history = [mbs.GetMaterialHistorySize(materials[m])*PointsOfType(t) for (m, t) in zip(elementMaterials, elementTypes)]
    stress = [] #per element the initial stress at its points, of the reference positions of the points
    if initialStress: #the positions of the points from a mesh without initial stress
        SCp, mbsp, fem_, L_, nodes_, bodiesp, rows_ = Model(types, True, clamped=False)
        positions = mbsp.GetObjectOutputIntegrationPoints(bodiesp[0], exu.OutputVariableType.Position, configuration=exu.ConfigurationType.Reference)
        start = np.cumsum([0] + [PointsOfType(t) for t in elementTypes])
        stress = [np.array([InitialStress(x) for x in positions[start[e]:start[e + 1]]]) for e in range(len(rows))]
    if asMesh == True:
        parameters = dict(options)
        if plasticTetrahedra:
            parameters['dataNodeNumbers'] = [mbs.AddNode(NodeGenericData(numberOfDataCoordinates=n, initialCoordinates=[0.]*n)) for n in history]
        if initialStress:
            parameters['initialStress'] = np.vstack(stress)
        bodies = [mbs.AddObject(ObjectSolidFEM(nodeNumbers=nodes, elementNodes=padded, materialNumbers=materials,
                                               elementMaterials=elementMaterials, **parameters))]
    elif asMesh == 'types':
        bodies = []
        for elementType in dict.fromkeys(elementTypes):
            elements = [row for (row, t) in zip(rows, elementTypes) if t == elementType]
            bodies.append(mbs.AddObject(ObjectSolidFEM(nodeNumbers=nodes, elementNodes=elements, materialNumbers=[materials[0]], **options)))
    else:
        bodies = []
        for (e, (row, t)) in enumerate(zip(rows, elementTypes)):
            parameters = dict(options) if t not in tetrahedra else {}
            if initialStress:
                parameters['initialStress'] = stress[e].flatten()
            if history[e]:
                parameters['dataNodeNumber'] = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=history[e], initialCoordinates=[0.]*history[e]))
            item = ObjectSolidTetrahedron if t in tetrahedra else ObjectSolidElement
            bodies.append(mbs.AddObject(item(nodeNumbers=[nodes[k] for k in row], materialNumber=materials[elementMaterials[e]], **parameters)))
    for body in bodies:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=[0, 0, -9.81]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in (fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]) if clamped else []):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[fem.GetNodeAtPoint([L, b, b])])), loadVector=tipLoad))
    mbs.Assemble()
    return SC, mbs, fem, L, nodes, bodies, rows

def Settings(threads=1):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.numberOfLoadSteps = 4
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.numberOfSteps = 10
    settings.timeIntegration.endTime = 0.05
    settings.parallel.numberOfThreads = threads
    return settings

def Displacements(mbs, nodes):
    return np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])

def Difference(a, b):
    """the largest difference relative to the largest value"""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return float(np.max(np.abs(a - b))/max(np.max(np.abs(b)), 1e-300))

def Energy(mbs, bodies, variable):
    return sum(mbs.GetObjectOutputBody(o, variable, localPosition=[0, 0, 0]) for o in bodies)

stress = exu.OutputVariableType.StressLocal
linearTypes = ['Hex8', 'Wedge6', 'Pyramid5', 'Tet4']
cases = [('Hex8+Wedge6+Pyramid5+Tet4', linearTypes, {}),
         ('Hex20+Wedge15+Tet10, initial stress', ['Hex20', 'Wedge15', 'Tet10'], {'initialStress': True}),
         ('Hex8+Wedge6+Pyramid5+Tet4, plastic Tet4', linearTypes, {'plasticTetrahedra': True})]
tip = 0.
for (name, types, variant) in cases:
    results = []
    for asMesh in [True, False]:
        SC, mbs, fem, L, nodes, bodies, rows = Model(types, asMesh, clamped=False, **variant)
        [M, K, _] = mbs.ComputeLinearizedSystem(useSparseMatrices=True) #of the free bar
        SC, mbs, fem, L, nodes, bodies, rows = Model(types, asMesh, **variant)
        result = {'nBodies': len(bodies), 'M': M.toarray(), 'K': K.toarray()}
        mbs.SolveStatic(Settings())
        result['static'] = Displacements(mbs, nodes)
        result['energy'] = Energy(mbs, bodies, exu.OutputVariableType.PotentialEnergy)
        result['points'] = np.vstack([mbs.GetObjectOutputIntegrationPoints(o, stress) for o in bodies])
        result['positions'] = np.vstack([mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.Position) for o in bodies])
        if variant.get('plasticTetrahedra', False): #the plastic strain of the points, zero in the elastic elements
            plasticStrain = lambda o: (mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.StrainPlasticLocal)
                                       if mbs.GetObject(o)['objectType'] != 'SolidElement' else np.zeros((len(mbs.GetObjectOutputIntegrationPoints(o, stress)), 6)))
            result['plastic'] = np.vstack([plasticStrain(o) for o in bodies])
        if asMesh and not variant:
            tip = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, b, b])], exu.OutputVariableType.Displacement)[2]
            result['nodal'] = np.array([mbs.GetObjectOutputSuperElement(bodies[0], stress, k) for k in range(len(nodes))])
            SC.visualizationSettings.contour.outputVariable = stress
            SC.visualizationSettings.contour.outputVariableComponent = -1
            mbs.SetObjectParameter(bodies[0], 'Vshow', True)
            mbs.SetObjectParameter(bodies[0], 'VtriangleMesh', fem.GetSurfaceFaceNodes())
            drawn = SC.renderer.GetGraphicsData()
            trianglesDrawn = len(drawn['triangles']['items'])
            SCdrawn = SC #drawn at the end
        mbs.SolveDynamic(Settings())
        result['dynamic'] = Displacements(mbs, nodes)
        result['kinetic'] = Energy(mbs, bodies, exu.OutputVariableType.KineticEnergy)
        results.append(result)
    (mesh, single) = results
    exu.Print(name + ': one ObjectSolidFEM against ' + str(single['nBodies']) + ' single elements: static '
              + str(Difference(mesh['static'], single['static'])) + ', dynamic ' + str(Difference(mesh['dynamic'], single['dynamic']))
              + ', M ' + str(Difference(mesh['M'], single['M'])) + ', K ' + str(Difference(mesh['K'], single['K'])))
    Check(mesh['nBodies'] == 1 and single['nBodies'] == len(rows), name + ': the objects')
    Check(Difference(mesh['M'], single['M']) < 1e-13 and Difference(mesh['K'], single['K']) < 1e-12, name + ': the mass and stiffness matrices')
    Check(Difference(mesh['static'], single['static']) < 1e-10, name + ': the static displacements')
    Check(Difference(mesh['dynamic'], single['dynamic']) < 1e-10, name + ': the dynamic displacements')
    Check(abs(mesh['energy']/single['energy'] - 1) < 1e-10 and abs(mesh['kinetic']/single['kinetic'] - 1) < 1e-10,
          name + ': the strain and the kinetic energy')
    Check(mesh['points'].shape == single['points'].shape and Difference(mesh['points'], single['points']) < 1e-9
          and Difference(mesh['positions'], single['positions']) < 1e-14, name + ': the stresses at the integration points')
    if 'plastic' in mesh:
        exu.Print(name + ': the largest plastic strain', np.max(np.abs(mesh['plastic'])), 'difference', Difference(mesh['plastic'], single['plastic']))
        Check(np.max(np.abs(mesh['plastic'])) > 1e-5 and Difference(mesh['plastic'], single['plastic']) < 1e-9, name + ': the plastic strains')
    if 'nodal' in mesh:
        nodalMesh = mesh['nodal']

#the stresses at the nodes, averaged over the elements of a node, against one ObjectSolidFEM per type: the average of
#each type at the node weighted by its number of elements at the node
SC, mbs, fem, L, nodes, bodies, rows = Model(linearTypes, 'types')
mbs.SolveStatic(Settings())
fem_, L_, padded, elementTypes = Bar(linearTypes)
nodal = np.zeros((len(nodes), 6))
count = np.zeros(len(nodes))
for (body, elementType) in zip(bodies, dict.fromkeys(elementTypes)):
    atNode = np.zeros(len(nodes))
    for (row, t) in zip(rows, elementTypes):
        if t == elementType:
            atNode[row] += 1
    for k in np.nonzero(atNode)[0]:
        nodal[k] += atNode[k]*np.array(mbs.GetObjectOutputSuperElement(body, stress, int(k)))
    count += atNode
nodal /= count[:, None]
exu.Print('the stresses at the nodes against one ObjectSolidFEM per type:', Difference(nodalMesh, nodal))
Check(Difference(nodalMesh, nodal) < 1e-9, 'the stresses at the nodes')

#four threads and tasks of 3 elements of the mean cost give the same solution to round-off
SC, mbs, fem, L, nodes, bodies, rows = Model(linearTypes, True, options={'elementsPerTask': 3})
mbs.SolveStatic(Settings(threads=4))
tip4 = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, b, b])], exu.OutputVariableType.Displacement)[2]
Check(abs(tip4/tip - 1) < 1e-12, 'the bar on four threads: ' + str(tip4/tip - 1))

#the surface drawn: the faces of GetSurfaceFaceNodes, triangles and quadrilaterals as two triangles, not the inner faces
#of the elements; the TET4 block meets the bases of the pyramids, so their faces at x = 1.5 are both drawn
faces = fem.GetSurfaceFaceNodes()
expected = int(np.sum(np.where(faces[:, 3] == -1, 1, 2)))
exu.Print('the triangles drawn of the first bar:', trianglesDrawn, 'of', len(faces), 'faces')
Check(trianglesDrawn == expected, 'the triangles drawn: ' + str(trianglesDrawn) + ' instead of ' + str(expected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the refusals, at Assemble
printToConsole = exu.config.printToConsole
def Refused(name, words, elementNodes=None, history=False, heat=False, parameters={}):
    fem, L, padded, elementTypes = Bar(linearTypes)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    m = mbs.AddMaterial(plastic if history else neoHooke)
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
    parameters = dict(parameters)
    if history:
        parameters['dataNodeNumbers'] = [mbs.AddNode(NodeGenericData(numberOfDataCoordinates=7*PointsOfType(t), initialCoordinates=[0.]*7*PointsOfType(t)))
                                         for t in elementTypes]
    if heat:
        parameters['temperatureNodeNumber'] = mbs.AddNode(NodeGenericODE1(numberOfODE1Coordinates=len(nodes), referenceCoordinates=[0.]*len(nodes),
                                                                          initialCoordinates=[20.]*len(nodes)))
    mbs.AddObject(ObjectSolidFEM(nodeNumbers=nodes, elementNodes=padded if elementNodes is None else elementNodes, materialNumbers=[m], **parameters))
    exu.config.printToConsole = False #the error message only by the check
    message = None
    try:
        mbs.Assemble()
    except exu.ExudynError as error:
        message = str(error)
    exu.config.printToConsole = printToConsole
    Check(message is not None and all(word in message for word in words), name + ': not refused with ' + str(words) + ': ' + str(message))

fem_, L_, padded, elementTypes = Bar(linearTypes)
wrong = padded.copy()
wrong[0, 7] = -1 #a HEX8 row with 7 nodes
Refused('a row of 7 nodes', ['elementNodes', '-1', 'row 0 has 7 nodes', '8 (Hex8)'], elementNodes=wrong)
wrong = padded.copy()
wrong[-1, 1] = -1 #a TET4 row with a -1 between its nodes
Refused('a -1 between the nodes', ['element ' + str(len(wrong) - 1), 'node number -1', 'padding'], elementNodes=wrong)
Refused('8 points', ['numberOfIntegrationPoints', '1, 4 or 5 for Tet4'], parameters={'numberOfIntegrationPoints': 8})
Refused('a history of a HEX8', ['history', 'tetrahedra only', 'Hex8'], history=True)
Refused('the heat equation', ['heat equation', 'tetrahedra only', 'element 0 is a Hex8'], heat=True)

if not testIsActive: #the deflected first bar, scaled
    SCdrawn.visualizationSettings.bodies.deformationScaleFactor = 2
    SCdrawn.renderer.Start()
    SCdrawn.renderer.DoIdleTasks()
    SCdrawn.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed - tip
exu.Print('solution of solidFEMMixedMeshTest=', u)
exu.sys['testResult'] = u
