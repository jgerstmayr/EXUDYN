#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectSolidFEM of the element types beyond the tetrahedra: a cantilever block of Hex8, Hex20 (default and
#           full rule), Wedge6, Wedge15 and Pyramid5 elements of CreateBlockMesh, of a Neo-Hooke material, clamped at
#           x = 0, under gravity and a tip load, as one ObjectSolidFEM of CreateSolidFEM against one ObjectSolidElement
#           per element on the same nodes: the static and the dynamic solution, the mass and stiffness matrices, the
#           energies, the outputs at the integration points and at the nodes (hexahedra), the solution on four threads
#           with small tasks, the drawn surface; the refusals: a column count of no type, a wrong number of integration
#           points, enforceFullIntegration with a number of points, an element turned inside out, a material with a
#           history, the heat equation. The result is the number of failed checks plus the static tip deflection of
#           the Hex20 block.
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
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

testIsActive = exu.sys.get('testIsActive', False) #run alone: the deformed Hex20 block is drawn

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMElementTypesTest: FAILED: ' + message)
        failed += 1

(L, b) = (1., 0.2)
material = MaterialSolidNeoHooke(density=100, youngsModulus=1e6, poissonsRatio=0.3)
tipLoad = [0, 5., -20.]

def Block(elementType):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, b, b], divisions=[4, 2, 2], elementType=elementType)
    return fem

def Model(elementType, asMesh, options={}, clamped=True):
    """the block, clamped or free, as one ObjectSolidFEM (asMesh) or as one ObjectSolidElement per element; returns the
    system container, the system, the FEMmodel, the mesh node numbers and the bodies"""
    fem = Block(elementType)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    m = mbs.AddMaterial(material)
    if asMesh:
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, m, **options)
        bodies = [oMesh]
    else:
        nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
        bodies = [mbs.AddObject(ObjectSolidElement(nodeNumbers=[nodes[k] for k in row], materialNumber=m, **options))
                  for row in fem.GetSolidElements()]
    for body in bodies:
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=body)), loadVector=[0, 0, -9.81]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in (fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]) if clamped else []):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[k], coordinate=c))]))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[fem.GetNodeAtPoint([L, b, b])])), loadVector=tipLoad))
    mbs.Assemble()
    return SC, mbs, fem, nodes, bodies

def Settings(threads=1):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.staticSolver.verboseMode = 0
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

#the natural coordinates of the nodes of the hexahedra, in the node order of Abaqus C3D8, C3D20
hexCorners = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], dtype=float)
hexEdges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
hexNodes = {'Hex8': hexCorners, 'Hex20': np.vstack([hexCorners] + [0.5*(hexCorners[i] + hexCorners[j]) for (i, j) in hexEdges])}

stress = exu.OutputVariableType.StressLocal
cases = [('Hex8', {}), ('Hex20', {}), ('Hex20', {'enforceFullIntegration': True}), ('Wedge6', {}), ('Wedge15', {}),
         ('Pyramid5', {})]
tipHex20 = 0.
for (elementType, options) in cases:
    name = elementType + (' full' if options else '')
    results = []
    for asMesh in [True, False]:
        SC, mbs, fem, nodes, bodies = Model(elementType, asMesh, options, clamped=False)
        [M, K, _] = mbs.ComputeLinearizedSystem(useSparseMatrices=True) #of the free block
        SC, mbs, fem, nodes, bodies = Model(elementType, asMesh, options)
        result = {'bodies': bodies, 'objectType': mbs.GetObject(bodies[0])['objectType'], 'nElements': len(bodies),
                  'M': M.toarray(), 'K': K.toarray()}
        mbs.SolveStatic(Settings())
        result['static'] = Displacements(mbs, nodes)
        result['energy'] = sum(mbs.GetObjectOutputBody(o, exu.OutputVariableType.PotentialEnergy, localPosition=[0, 0, 0]) for o in bodies)
        result['points'] = np.vstack([mbs.GetObjectOutputIntegrationPoints(o, stress) for o in bodies])
        result['positions'] = np.vstack([mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.Position) for o in bodies])
        if elementType in hexNodes: #the stress at the mesh nodes, of the mesh or averaged over the single elements
            if asMesh:
                result['nodal'] = np.array([mbs.GetObjectOutputSuperElement(bodies[0], stress, k) for k in range(len(nodes))])
            else:
                nodal = np.zeros((len(nodes), 6))
                count = np.zeros(len(nodes))
                for (o, row) in zip(bodies, fem.GetSolidElements()):
                    for (i, k) in enumerate(row):
                        nodal[k] += mbs.GetObjectOutputBody(o, stress, localPosition=list(hexNodes[elementType][i]))
                        count[k] += 1
                result['nodal'] = nodal/count[:, None]
        if asMesh and elementType == 'Hex20' and not options:
            tipHex20 = mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, b, b])], exu.OutputVariableType.Displacement)[2]
            SCdrawn = SC #drawn at the end
            drawn = SC.renderer.GetGraphicsData()
            trianglesHex20 = (len(drawn['triangles']['items']), len(drawn['triangles6']['items']))
        mbs.SolveDynamic(Settings())
        result['dynamic'] = Displacements(mbs, nodes)
        result['kinetic'] = sum(mbs.GetObjectOutputBody(o, exu.OutputVariableType.KineticEnergy, localPosition=[0, 0, 0]) for o in bodies)
        results.append(result)
    (mesh, single) = results
    exu.Print(name + ': ' + str(mesh['nElements']) + ' ObjectSolidFEM against ' + str(single['nElements'])
              + ' ObjectSolidElement: static ' + str(Difference(mesh['static'], single['static']))
              + ', dynamic ' + str(Difference(mesh['dynamic'], single['dynamic']))
              + ', M ' + str(Difference(mesh['M'], single['M'])) + ', K ' + str(Difference(mesh['K'], single['K'])))
    Check(mesh['objectType'] == 'SolidFEM' and mesh['nElements'] == 1 and single['objectType'] == 'SolidElement',
          name + ': CreateSolidFEM gives one ObjectSolidFEM')
    Check(Difference(mesh['M'], single['M']) < 1e-13 and Difference(mesh['K'], single['K']) < 1e-12,
          name + ': the mass and stiffness matrices')
    Check(Difference(mesh['static'], single['static']) < 1e-10, name + ': the static displacements')
    Check(Difference(mesh['dynamic'], single['dynamic']) < 1e-10, name + ': the dynamic displacements')
    Check(abs(mesh['energy']/single['energy'] - 1) < 1e-10 and abs(mesh['kinetic']/single['kinetic'] - 1) < 1e-10,
          name + ': the strain and the kinetic energy')
    Check(mesh['points'].shape == single['points'].shape and Difference(mesh['points'], single['points']) < 1e-9
          and Difference(mesh['positions'], single['positions']) < 1e-14, name + ': the stresses at the integration points')
    if 'nodal' in mesh:
        Check(Difference(mesh['nodal'], single['nodal']) < 1e-9, name + ': the stresses at the nodes')

#the eigenfrequencies of the clamped Hex20 block at the reference configuration, of the mesh object
SC, mbs, fem, nodes, bodies = Model('Hex20', True, clamped=False)
[M, K, _] = mbs.ComputeLinearizedSystem(useSparseMatrices=False)
free = np.setdiff1d(np.arange(M.shape[0]), [3*k + c for k in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]) for c in range(3)])
C = np.linalg.cholesky(M[np.ix_(free, free)])
Ci = np.linalg.inv(C)
frequencies = np.sqrt(np.sort(np.linalg.eigvalsh(Ci @ K[np.ix_(free, free)] @ Ci.T))[:2])/(2*np.pi)
EI = 1e6*b**4/12
f1 = 1.875104**2/(2*np.pi)*np.sqrt(EI/(100*b*b*L**4)) #Euler-Bernoulli, the block is short and stiffer in shear
exu.Print('Hex20 block: the first two eigenfrequencies', frequencies, 'Euler-Bernoulli', f1)
Check(abs(frequencies[0]/f1 - 1) < 0.05 and abs(frequencies[1]/frequencies[0] - 1) < 1e-8, 'the first bending frequencies of the Hex20 block: ' + str(frequencies))

#four threads and tasks of 3 elements give the same solution to round-off
SC, mbs, fem, nodes, bodies = Model('Hex20', True, {'elementsPerTask': 3})
mbs.SolveStatic(Settings(threads=4))
Check(abs(mbs.GetNodeOutput(nodes[fem.GetNodeAtPoint([L, b, b])], exu.OutputVariableType.Displacement)[2]/tipHex20 - 1) < 1e-12,
      'the Hex20 block on four threads')

#the surface drawn: the 40 quadrilateral faces of the 4 x 2 x 2 block as two 6-node triangles each, not the inner
#faces of the elements
exu.Print('the triangles and 6-node triangles drawn of the Hex20 block:', trianglesHex20)
Check(trianglesHex20 == (0, 80), 'the faces drawn of the Hex20 block: ' + str(trianglesHex20))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the refusals, at Assemble
printToConsole = exu.config.printToConsole
def Refused(elementType, parameters, words, history=False, heat=False):
    fem = Block(elementType)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    law = MaterialSolidBasic(density=100, youngsModulus=1e6, poissonsRatio=0.3, plasticity=LawPlasticityJ2(yieldStress=1e4)) if history else material
    m = mbs.AddMaterial(law)
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
    parameters = dict(parameters)
    elements = parameters.pop('elementNodes', np.array(fem.GetSolidElements()))
    if heat:
        parameters['temperatureNodeNumber'] = mbs.AddNode(NodeGenericODE1(numberOfODE1Coordinates=len(nodes), referenceCoordinates=[0.]*len(nodes),
                                                                          initialCoordinates=[20.]*len(nodes)))
    mbs.AddObject(ObjectSolidFEM(nodeNumbers=nodes, elementNodes=elements, materialNumbers=[m], **parameters))
    exu.config.printToConsole = False #the error message only by the check
    try:
        mbs.Assemble()
        Check(False, elementType + ': not refused: ' + str(words))
    except exu.ExudynError as error:
        Check(all(word in str(error) for word in words), elementType + ': the message ' + str(error))
    exu.config.printToConsole = printToConsole

hexElements = np.array(Block('Hex8').GetSolidElements())
Refused('Hex8', {'elementNodes': hexElements[:, :7]}, ['elementNodes', '8 (Hex8)', '7 columns'])
Refused('Hex8', {'numberOfIntegrationPoints': 5}, ['numberOfIntegrationPoints', '8 or 27', 'Hex8'])
Refused('Hex20', {'numberOfIntegrationPoints': 27, 'enforceFullIntegration': True}, ['enforceFullIntegration', 'numberOfIntegrationPoints'])
Refused('Hex8', {'elementNodes': hexElements[:, [4, 5, 6, 7, 0, 1, 2, 3]]}, ['not positively oriented', 'C3D8'])
Refused('Wedge6', {}, ['history', 'tetrahedra only', 'Wedge6'], history=True)
Refused('Hex8', {}, ['heat equation', 'tetrahedra only', 'Hex8'], heat=True)
try:
    CreateSolidFEM(exu.SystemContainer().AddSystem(), Block('Hex8'), material, initialTemperature=20.)
    Check(False, 'CreateSolidFEM: the heat equation of a Hex8 mesh')
except ValueError as error:
    Check('initialTemperature' in str(error) and 'Hex8' in str(error), 'CreateSolidFEM: the heat equation refused: ' + str(error))

if not testIsActive: #the deflected Hex20 block, scaled
    SCdrawn.visualizationSettings.bodies.deformationScaleFactor = 2
    SCdrawn.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SCdrawn.visualizationSettings.contour.outputVariableComponent = -1
    SCdrawn.renderer.Start()
    SCdrawn.renderer.DoIdleTasks()
    SCdrawn.renderer.Stop()

exu.Print('failed checks:', failed)
u = failed - tipHex20
exu.Print('solution of solidFEMElementTypesTest=', u)
exu.sys['testResult'] = u
