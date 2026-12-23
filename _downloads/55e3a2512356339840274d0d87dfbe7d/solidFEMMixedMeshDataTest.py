#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The data per element type of one ObjectSolidFEM of several types (rows of elementNodes padded with -1):
#           (1) seven separate blocks, one of each type (Tet4, Tet10, Hex8, Hex20, Wedge6, Wedge15, Pyramid5), as one
#           ObjectSolidFEM against one ObjectSolidFEM per type on the same nodes, each block clamped at one end, under
#           gravity and a tip load, with an initial stress field at the points: with the heat equation, thermal
#           expansion, a heat source and convection on the faces of the free ends, transient with linearKinematics and
#           the steady state geometrically nonlinear, and statically with the tetrahedra of a J2 plastic material and
#           their data nodes (plasticity takes no temperatures): the motion, the temperatures, the outputs at the
#           integration points and at the nodes, identical; (2) the steady heat
#           conduction with convection at both ends through a bar of Hex8, Wedge6 and Pyramid5 blocks and one of
#           Hex20 and Wedge15 blocks, each one ObjectSolidFEM, against the exact linear profile. The result is the
#           number of failed checks plus the temperature in the middle of the first bar times 1e-3.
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
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMMixedMeshDataTest: FAILED: ' + message)
        failed += 1

b = 0.1 #the cross section b x b of the blocks
Tref = 300.
density, specificHeat, conductivity = 100., 10., 50.
def Material(plastic=False):
    history = {'plasticity': LawPlasticityJ2(yieldStress=2000.)} if plastic else {}
    return MaterialSolidBasic(density=density, youngsModulus=1e6, poissonsRatio=0.3, **history,
                              thermalExpansion=LawThermalExpansion(coefficient=1e-4, referenceTemperature=Tref),
                              thermalConduction=LawThermalConduction(conductivity=conductivity),
                              thermalCapacity=LawThermalCapacity(specificHeat=specificHeat))
allTypes = ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']
tetrahedra = ('Tet4', 'Tet10')

def Mesh(types, size, divisions, separate):
    """blocks of types along x, size[0] long each, of divisions, separate (a gap between them) or merged at their common nodes;
    returns the FEMmodel, the padded matrix of the elements and the type of each element"""
    fem = None
    for (k, elementType) in enumerate(types):
        part = FEMmodel()
        part.CreateBlockMesh(size=size, divisions=divisions, elementType=elementType,
                             transformation=exu.HT(translation=[(2 if separate else 1)*size[0]*k, 0, 0]))
        if fem is None:
            fem = part
        else:
            fem.Merge(part, tolerance=None if separate else 1e-10)
    byType = fem.GetSolidElementsByType()
    nElements = sum(len(numbers) for (numbers, elements) in byType.values())
    padded = np.full((nElements, max(elements.shape[1] for (numbers, elements) in byType.values())), -1)
    elementTypes = [''] * nElements
    for (elementType, (numbers, elements)) in byType.items():
        padded[numbers, :elements.shape[1]] = elements
        for e in numbers:
            elementTypes[e] = elementType
    return fem, padded, elementTypes

def InitialStress(x, point):
    """an initial stress field in Voigt form, of the reference position of a point"""
    return [100*x[0], -300*x[1], 100., 200*x[2], 50*x[0], 400*x[1]]

def PointsOfType(elementType):
    return {'Tet4': 1, 'Tet10': 4, 'Hex8': 8, 'Hex20': 8, 'Wedge6': 6, 'Wedge15': 9, 'Pyramid5': 8}[elementType]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) separate blocks of all types as one object and as one object per type
size = [0.2, b, b]
fem, padded, elementTypes = Mesh(allTypes, size, [2, 2, 1], True) #Hex20 with its reduced rule needs two elements in two directions
positions = fem.GetNodePositionsAsArray()
#the faces of the free end of each block, x = 0.2 + 0.4 k, for the convection
faces = np.vstack([fem.GetSolidElementFaces(fem.GetNodesInPlane([size[0]*(2*k + 1), 0, 0], [1, 0, 0])) for k in range(len(allTypes))])
nodeFaces = np.array([padded[e, 0] for (e, face) in faces]) #a node of the face, for its ambient temperature
ambient = Tref + 100*positions[nodeFaces, 0]
Tinitial = Tref + 40*np.array([cMath.sin(9*x) for x in positions[:, 0]]) + 30*positions[:, 1] - 20*positions[:, 2]

def Model(asMesh, case):
    """the blocks as one ObjectSolidFEM (asMesh=True) or one per type; case 'transient': the heat equation with
    linearKinematics, 'steady': geometrically nonlinear, 'plastic': no heat equation, the tetrahedra of a plastic
    material, as plasticity takes no temperatures; returns the system container, the system, the nodes, the objects with their mesh
    nodes and their temperature nodes"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    heat = case != 'plastic'
    materials = [mbs.AddMaterial(Material()), mbs.AddMaterial(Material(not heat))]
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in positions]
    groups = [list(range(len(padded)))] if asMesh else [[e for e in range(len(padded)) if elementTypes[e] == t] for t in allTypes]
    objects = []
    for elements in groups:
        rows = padded[elements]
        used = np.unique(rows[rows >= 0]) #the mesh nodes of the object
        local = -np.ones(len(positions), dtype=int)
        local[used] = np.arange(len(used))
        elementMaterials = [1 if elementTypes[e] in tetrahedra else 0 for e in elements]
        history = [mbs.GetMaterialHistorySize(materials[m])*PointsOfType(elementTypes[e]) for (m, e) in zip(elementMaterials, elements)]
        inFaces = [k for k in range(len(faces)) if faces[k, 0] in elements]
        parameters = {}
        nTemperature = None
        if heat:
            nTemperature = mbs.AddNode(NodeGenericODE1(numberOfODE1Coordinates=len(used), referenceCoordinates=[0.]*len(used),
                                                       initialCoordinates=list(Tinitial[used])))
            parameters.update({'temperatureNodeNumber': nTemperature, 'heatSource': [5e3]})
            if len(inFaces):
                parameters.update({'convectionFaces': [[elements.index(faces[k, 0]), faces[k, 1]] for k in inFaces],
                                   'convectionCoefficients': [200.], 'ambientTemperatures': ambient[inFaces]})
        if any(history):
            parameters['dataNodeNumbers'] = [mbs.AddNode(NodeGenericData(numberOfDataCoordinates=n, initialCoordinates=[0.]*n)) for n in history]
        o = mbs.AddObject(ObjectSolidFEM(nodeNumbers=[nodes[k] for k in used], elementNodes=np.where(rows >= 0, local[np.maximum(rows, 0)], -1),
                                         materialNumbers=materials, elementMaterials=elementMaterials,
                                         linearKinematics=(case == 'transient'), **parameters))
        objects.append((o, used, nTemperature))
        mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=o)), loadVector=[0, 0, -9.81]))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(len(allTypes)):
        for n in fem.GetNodesInPlane([2*size[0]*k, 0, 0], [1, 0, 0]):
            for c in range(3):
                mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[n], coordinate=c))]))
        tip = fem.GetNodeAtPoint([size[0]*(2*k + 1), b, b])
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[tip])), loadVector=[0, 0.5, -2.]))
    mbs.Assemble()
    for (o, used, nTemperature) in objects: #the initial stress at the points of the elements of each type, of their
        #positions in the initial configuration, the reference one; the outputs of the reference configuration have no
        #history of the data nodes
        points = mbs.GetObjectOutputIntegrationPoints(o, exu.OutputVariableType.Position)
        mbs.SetObjectParameter(o, 'initialStress', np.array([InitialStress(x, k) for (k, x) in enumerate(points)]))
    mbs.Assemble()
    return SC, mbs, nodes, objects

def Solve(mbs, case):
    """the transient case 10 steps of 5 ms, the steady state of the temperatures and the motion, the plastic case
    statically in 5 load steps"""
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.numberOfSteps = 10
    settings.timeIntegration.endTime = 0.05
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.numberOfLoadSteps = 5
    settings.staticSolver.constrainODE1Coordinates = False #the steady state: the rates of the temperatures zero
    if case == 'transient':
        mbs.SolveDynamic(settings)
    else:
        mbs.SolveStatic(settings)

def Difference(a, b):
    """the largest difference relative to the largest value"""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return float(np.max(np.abs(a - b))/max(np.max(np.abs(b)), 1e-300))

variables = {'stress': exu.OutputVariableType.StressLocal, 'strain': exu.OutputVariableType.StrainLocal,
             'plastic strain': exu.OutputVariableType.StrainPlasticLocal, 'position': exu.OutputVariableType.Position}
for case in ['transient', 'steady', 'plastic']:
    heat = case != 'plastic'
    results = []
    for asMesh in [True, False]:
        SC, mbs, nodes, objects = Model(asMesh, case)
        result = {'initial stress': np.vstack([mbs.GetObjectParameter(o, 'initialStress') for (o, used, nT) in objects])}
        Solve(mbs, case)
        if not testIsActive and asMesh and case == 'steady': #the blocks of the seven types, the contour of the temperature
            SC.visualizationSettings.nodes.show = False
            SC.visualizationSettings.view0.scene.showMeshEdges = True
            SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Temperature
            SC.renderer.Start()
            SC.renderer.DoIdleTasks()
            SC.renderer.Stop()
        result['displacements'] = np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])
        T = np.zeros(len(positions))
        nodal = np.zeros((len(positions), 7))
        for (o, used, nTemperature) in objects:
            if heat:
                T[used] = mbs.GetNodeOutput(nTemperature, exu.OutputVariableType.Coordinates)
            nodal[used] = [list(mbs.GetObjectOutputSuperElement(o, exu.OutputVariableType.StressLocal, k))
                           + [mbs.GetObjectOutputSuperElement(o, exu.OutputVariableType.Temperature, k)] for k in range(len(used))]
        result['temperatures'] = T
        result['nodal stress and temperature'] = nodal
        for (name, variable) in variables.items(): #the objects per type in the order of the elements
            result[name] = np.vstack([mbs.GetObjectOutputIntegrationPoints(o, variable) for (o, used, nT) in objects])
        if not heat:
            result['plastic strain at the nodes'] = np.vstack([[mbs.GetObjectOutputSuperElement(o, exu.OutputVariableType.StrainPlasticLocal, k)
                                                                for k in range(len(used))] for (o, used, nT) in objects])
        results.append(result)
    (mesh, perType) = results
    name = 'separate blocks of seven types, ' + case
    if heat:
        exu.Print(name + ': the temperatures from', np.min(Tinitial), np.max(Tinitial), 'to', np.min(mesh['temperatures']), np.max(mesh['temperatures']))
        Check(np.max(np.abs(mesh['temperatures'] - Tinitial)) > 1, name + ': the temperatures change')
    else:
        exu.Print(name + ': the largest plastic strain', np.max(np.abs(mesh['plastic strain'])))
        Check(np.max(np.abs(mesh['plastic strain'])) > 1e-5, name + ': the tetrahedra yield')
    Check(len(mesh['initial stress']) == sum(PointsOfType(t) for t in elementTypes), name + ': the rows of the initial stress')
    Check(1e-4 < np.max(np.abs(mesh['displacements'])) < 1e-2, name + ': the deflection ' + str(np.max(np.abs(mesh['displacements']))))
    for (variable, value) in mesh.items():
        difference = Difference(value, perType[variable])
        exu.Print('  one object against one per type,', variable + ':', difference)
        Check(value.shape == perType[variable].shape and difference < 1e-12, name + ', one object against one per type, ' + variable + ': ' + str(difference))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the steady conduction through bars of several types with convection at both ends: the exact linear profile, as
#every type reproduces a linear field; the tetrahedra of CreateBlockMesh meet the quadrilaterals of the other types
#across a cell face, where the fields do not conform
Ta0, TaL, hc = 400., 300., 500.
result = 0.
for (k, types) in enumerate([['Hex8', 'Wedge6', 'Pyramid5'], ['Hex20', 'Wedge15']]):
    fem, padded, elementTypes = Mesh(types, [0.25, b, b], [2, 1, 1], False)
    L = 0.25*len(types)
    x = fem.GetNodePositionsAsArray()[:, 0]
    faces0 = fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]))
    faces = np.vstack([faces0, fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))])
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nodes = [mbs.AddNode(NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
    nTemperature = mbs.AddNode(NodeGenericODE1(numberOfODE1Coordinates=len(nodes), referenceCoordinates=[0.]*len(nodes),
                                               initialCoordinates=[Ta0]*len(nodes)))
    oMesh = mbs.AddObject(ObjectSolidFEM(nodeNumbers=nodes, elementNodes=padded, materialNumbers=[mbs.AddMaterial(Material())],
                                         linearKinematics=True, temperatureNodeNumber=nTemperature, convectionFaces=faces,
                                         convectionCoefficients=[hc], ambientTemperatures=[Ta0]*len(faces0) + [TaL]*(len(faces) - len(faces0))))
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for n in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[n], coordinate=c))]))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.constrainODE1Coordinates = False #the steady state: the rates of the temperatures zero
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(settings)
    flux = (Ta0 - TaL)/(2/hc + L/conductivity)
    Texact = Ta0 - flux/hc - flux/conductivity*x
    T = np.array(mbs.GetNodeOutput(nTemperature, exu.OutputVariableType.Coordinates))
    error = np.max(np.abs(T - Texact))
    exu.Print('steady conduction through ' + '+'.join(types) + ': error against the linear profile', error)
    Check(error < 1e-9, 'the steady conduction through ' + '+'.join(types) + ': ' + str(error))
    Check(abs(mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.Temperature, int(np.argmax(x))) - T[np.argmax(x)]) < 1e-12,
          'the output Temperature at a mesh node')
    if k == 0:
        result = 1e-3*T[np.argmin(np.abs(x - 0.5*L))]

exu.Print('failed checks:', failed)
u = failed + result
exu.Print('solution of solidFEMMixedMeshDataTest=', u)
exu.sys['testResult'] = u
