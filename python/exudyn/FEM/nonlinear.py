#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  ObjectSolidFEM: the tetrahedra of a mesh as one object, the other solid elements as ObjectSolidElement, the
#           tetrahedra as single objects, the initial stress; imported as exudyn.FEM.nonlinear, not by the star import of
#           exudyn.FEM.
#
# Author:   Johannes Gerstmayr
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.itemInterface as eii
import numpy as np
from .mesh import _SolidElementsSurface, _solidElementFaces, _FaceCorners

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'CreateSolidFEM', 'CreateSolidTetrahedraFromFEM', 'InitialStressFromFunction',
    ]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _SolidPointsPerElement(nodesPerElement, numberOfIntegrationPoints):
    """the integration points of a solid tetrahedron: numberOfIntegrationPoints, or with 0 the default, 1 for Tet4 and 4
    for Tet10, as SolidTetrahedron::NumberOfPoints in C++"""
    if numberOfIntegrationPoints != 0:
        return numberOfIntegrationPoints
    return 1 if nodesPerElement == 4 else 4


#the parameters of ObjectSolidElement besides nodeNumbers, materialNumber and visualization; those of ObjectSolidFEM besides
#elementNodes apply to the tetrahedra only
_solidElementParameters = ('lumpedMass', 'linearKinematics', 'meanDilatation', 'numericalJacobian', 'enforceFullIntegration',
                           'activeElement')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def CreateSolidFEM(mbs, fem, material=None, elementSet=None, nodeNumbers=None, color=(0.9,0.4,0.4,1.), initialTemperature=None,
                   **parameters):
    """add the solid elements of a mesh on NodePoint nodes with a material item, geometrically nonlinear: the
    tetrahedra as an ObjectSolidFEM of TET4 or TET10, with its surface as triangleMesh, curved for TET10, and the
    elements of the other types (Hex8, Hex20, Wedge6, Wedge15, Pyramid5) as one ObjectSolidElement each, on the same
    nodes; further keyword arguments are parameters of the objects: lumpedMass, linearKinematics, meanDilatation and
    numericalJacobian of both, enforceFullIntegration and activeElement of ObjectSolidElement, the others, e.g.
    numberOfIntegrationPoints=5, of ObjectSolidFEM; for a material with plasticity, viscoelasticity or the history of a
    MaterialSolidUser, one NodeGenericData per tetrahedron for the history, as dataNodeNumbers; with initialTemperature
    the heat equation of the tetrahedra, a NodeGenericODE1 of the temperatures of their mesh nodes as
    temperatureNodeNumber; the history, the heat equation and the parameters per element or node of ObjectSolidFEM
    (initialStress, temperature, convectionFaces, ...) are refused for a mesh with other types; Hex20 elements with
    their default reduced rule that have a neighbour across a face in fewer than two of their three directions - a
    single element, a row of elements one element thick in two directions - give a warning, as the rule has spurious
    zero-energy modes there, which enforceFullIntegration=True avoids

    Args:
        mbs: the system to which the nodes and the object are added
        fem: the FEMmodel with the mesh
        material: the material: its number in mbs (of mbs.AddMaterial), or a material item or its dict, e.g.
            MaterialSolidBasic(...), which is added to mbs; None: the material stored in fem for elementSet
            (FEMmodel.SetMaterial, ComputeMassAndStiffnessMatrices)
        elementSet: None for all elements, or the name or the index of an element set (FEMmodel.GetSolidElements);
            several element sets, e.g. of several materials, are several objects on the same nodes
        nodeNumbers: None: a NodePoint is added for every node of the mesh; or the node list a former call returned, so
            that the objects share their nodes
        color: the color of the drawn surface
        initialTemperature: None: no heat equation; else the initial temperature, one value or one per node of the mesh
            in the order of fem.nodes['Position']: a NodeGenericODE1 is added with one coordinate per mesh node of the
            object, the reference coordinates zero, so that its coordinates are the temperatures

    Returns:
        [objectNumber, nodeList]: the number of the ObjectSolidFEM and the mbs node numbers of all mesh nodes, in the
        order of fem.nodes['Position']; for a mesh with other types than the tetrahedra objectNumber is the list of the
        objects: the ObjectSolidFEM of the tetrahedra, if any (one per type, Tet4 before Tet10), then the
        ObjectSolidElement in the order of the element numbers (GetSolidElementsByType)

    Example:
        from exudyn.FEM.nonlinear import CreateSolidFEM
        fem = FEMmodel()
        fem.ImportMeshFromNGsolve(mesh, meshOrder=2)
        steel = mbs.AddMaterial(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
        [oMesh, nodes] = CreateSolidFEM(mbs, fem, steel)
    """
    if material is None:
        material = fem.GetMaterial(elementSet)
    byType = fem.GetSolidElementsByType(elementSet)
    if len(byType) == 0:
        raise ValueError('CreateSolidFEM: the mesh' + ('' if elementSet is None else ' (its element set)') + ' has no solid elements')
    others = [elementType for elementType in byType if elementType not in ('Tet4', 'Tet10')]
    if len(others):
        refused = [name for name in parameters if name not in _solidElementParameters + ('numberOfIntegrationPoints',)]
        if initialTemperature is not None:
            refused.append('initialTemperature')
        if len(refused):
            raise ValueError('CreateSolidFEM: ' + ', '.join(refused) + ' for the tetrahedra only; the mesh has '
                             + ', '.join(others) + ' elements')
    materialNumber = material if isinstance(material, (int, exu.MaterialIndex)) else mbs.AddMaterial(material)
    if nodeNumbers is None:
        nodeNumbers = [mbs.AddNode(eii.NodePoint(referenceCoordinates=list(p))) for p in fem.GetNodePositionsAsArray()]
    elif len(nodeNumbers) != fem.NumberOfNodes():
        raise ValueError('CreateSolidFEM: nodeNumbers must have one node per mesh node')
    elementParameters = {name: value for (name, value) in parameters.items() if name in _solidElementParameters}
    for name in ['enforceFullIntegration', 'activeElement']:
        parameters.pop(name, None)
    objects = [_CreateSolidFEMtetrahedra(mbs, fem, byType[elementType][1], materialNumber, nodeNumbers, color,
                                         initialTemperature, dict(parameters))
               for elementType in ['Tet4', 'Tet10'] if elementType in byType]
    if len(others) == 0:
        return [objects[0] if len(objects) == 1 else objects, list(nodeNumbers)]
    if 'Hex20' in byType and not elementParameters.get('enforceFullIntegration', False):
        _WarnHex20InRows(fem, byType['Hex20'][1])
    numbers = np.concatenate([byType[elementType][0] for elementType in others])
    elements = [row for elementType in others for row in byType[elementType][1]]
    for k in np.argsort(numbers, kind='stable'):
        objects.append(mbs.AddObject(eii.ObjectSolidElement(nodeNumbers=[int(nodeNumbers[n]) for n in elements[k]],
                                                            materialNumber=materialNumber,
                                                            visualization=eii.VObjectSolidElement(color=list(color)),
                                                            **elementParameters)))
    return [objects, list(nodeNumbers)]

#the criterion counted against the zero-energy modes of the stiffness, see docs/dev/design/solidElements.md (#3992)
def _WarnHex20InRows(fem, elements):
    """warn about the Hex20 elements of CreateSolidFEM with the reduced rule that have a neighbour across a face in
    fewer than two of their three local directions - a single element, a row of elements one element thick in two
    directions: the 2 x 2 x 2 points leave spurious zero-energy modes there; the neighbours are those in the whole
    mesh, also of other element sets"""
    shared = {} #the sorted corners of each quadrilateral face of the mesh: the number of elements with the face
    for (elementType, (numbers, typeElements)) in fem.GetSolidElementsByType().items():
        for face in _solidElementFaces[elementType]:
            corners = _FaceCorners(face)
            if len(corners) == 4:
                for row in np.sort(typeElements[:, corners], axis=1):
                    key = tuple(row)
                    shared[key] = shared.get(key, 0) + 1
    hasNeighbour = np.array([[shared[tuple(row)] > 1 for row in np.sort(elements[:, _FaceCorners(face)], axis=1)]
                             for face in _solidElementFaces['Hex20']]).T #per element and face
    directions = ((hasNeighbour[:, 0] | hasNeighbour[:, 1]).astype(int) + (hasNeighbour[:, 2] | hasNeighbour[:, 4])
                  + (hasNeighbour[:, 3] | hasNeighbour[:, 5])) #S1-S2, S3-S5 and S4-S6 are the opposite faces
    count = int(np.sum(directions < 2))
    if count:
        exu.diagnostics.Warn('FEM.hex20SpuriousModes', str(count) + ' of the ' + str(len(elements)) + ' Hex20 elements '
                             'have a neighbour across a face in fewer than two of their three directions, as a single '
                             'element or a row of elements one element thick in two directions: the reduced rule of '
                             '2 x 2 x 2 points, the default of Hex20, leaves spurious zero-energy modes there; set '
                             'enforceFullIntegration=True for the full rule of 3 x 3 x 3 points')

def _CreateSolidFEMtetrahedra(mbs, fem, elements, materialNumber, nodeNumbers, color, initialTemperature, parameters):
    """the ObjectSolidFEM of the tetrahedra elements of one type of CreateSolidFEM; returns its object number"""
    used = np.unique(elements)                       #the mesh nodes of the object
    local = -np.ones(fem.NumberOfNodes(), dtype=int)
    local[used] = np.arange(len(used))
    triangles = _SolidElementsSurface(elements)
    if 'dataNodeNumbers' not in parameters:
        nHistory = mbs.GetMaterialHistorySize(materialNumber) #per integration point
        if nHistory != 0:
            nData = nHistory*_SolidPointsPerElement(elements.shape[1], parameters.get('numberOfIntegrationPoints', 0))
            parameters['dataNodeNumbers'] = [mbs.AddNode(eii.NodeGenericData(numberOfDataCoordinates=nData,
                                                                             initialCoordinates=[0.]*nData))
                                             for e in range(len(elements))]
    if initialTemperature is not None and 'temperatureNodeNumber' not in parameters:
        temperatures = np.broadcast_to(np.array(initialTemperature, dtype=float), (fem.NumberOfNodes(),))[used]
        parameters['temperatureNodeNumber'] = mbs.AddNode(eii.NodeGenericODE1(numberOfODE1Coordinates=len(used),
                                                                             referenceCoordinates=[0.]*len(used),
                                                                             initialCoordinates=list(temperatures)))
    return mbs.AddObject(eii.ObjectSolidFEM(nodeNumbers=[int(nodeNumbers[k]) for k in used],
                                            elementNodes=local[elements], materialNumber=materialNumber,
                                            visualization=eii.VObjectSolidFEM(triangleMesh=local[triangles], color=list(color)),
                                            **parameters))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def CreateSolidTetrahedraFromFEM(mbs, objectSolidFEM, elements=None, point=None, activeElement=False, show=False):
    """add single ObjectSolidTetrahedron on the nodes of elements of an ObjectSolidFEM, with its parameters: inactive,
    as views where a sensor or marker inside an element is needed - its forces go to the nodes of the mesh -, or active,
    the whole mesh as single elements; the parameters are copied once, the objects stay independent; each
    takes the data node of the history of its element, the temperatures of its nodes and the initial stress of its
    integration points, if the mesh has them

    Args:
        mbs: the system of the ObjectSolidFEM
        objectSolidFEM: the object number of the ObjectSolidFEM
        elements: the element numbers, rows of its elementNodes; None: all elements, or the element of point
        point: a reference position: the element containing it, if elements is None
        activeElement: False: views, which add nothing to the equations; True: elements of the equations
        show: draw the single elements

    Returns:
        the list of the object numbers of the ObjectSolidTetrahedron; with point, also the natural coordinates of the
        point in its element: [[objectNumber], localPosition]
    """
    data = mbs.GetObject(objectSolidFEM)
    if data['objectType'] != 'SolidFEM':
        raise ValueError('CreateSolidTetrahedraFromFEM: object ' + str(objectSolidFEM) + ' is no ObjectSolidFEM')
    if data['temperatureNodeNumber'] != exu.InvalidIndex():
        raise ValueError('CreateSolidTetrahedraFromFEM: the ObjectSolidFEM has the heat equation (temperatureNodeNumber), '
                         'whose temperatures a single ObjectSolidTetrahedron does not take')
    nodeNumbers = np.array(data['nodeNumbers'], dtype=int)
    elementNodes = np.array(data['elementNodes'], dtype=int)
    localPosition = None
    if elements is None and point is not None:
        point = np.array(point, dtype=float)
        for (e, row) in enumerate(elementNodes):
            corners = np.array([mbs.GetNodeParameter(int(nodeNumbers[k]), 'referenceCoordinates') for k in row[:4]], dtype=float)
            L = np.linalg.solve((corners[1:] - corners[0]).T, point - corners[0]) #natural coordinates of straight edges
            if min(L) >= -1e-12 and sum(L) <= 1 + 1e-12:
                elements = [e]
                localPosition = list(L)
                break
        if elements is None:
            raise ValueError('CreateSolidTetrahedraFromFEM: the point is in no element of the mesh')
    elif elements is None:
        elements = range(len(elementNodes))
    objects = []
    dataNodeNumbers = list(data['dataNodeNumbers'])
    temperature = np.array(data['temperature'], dtype=float)
    initialStress = np.array(data['initialStress'], dtype=float).reshape(-1, 6) if np.size(data['initialStress']) else None
    nPoints = _SolidPointsPerElement(elementNodes.shape[1], data['numberOfIntegrationPoints'])
    for e in elements:
        #the element's data node of the history and the temperatures of its nodes, so that a view of a plastic or a
        #heated mesh shows its element (#3596)
        extra = {}
        if len(dataNodeNumbers):
            extra['dataNodeNumber'] = int(dataNodeNumbers[e])
        if len(temperature):
            extra['temperature'] = list(temperature[elementNodes[e]])
        if initialStress is not None: #the rows of the points of the element (#3597)
            extra['initialStress'] = list(initialStress[e*nPoints:(e + 1)*nPoints].flatten())
        objects.append(mbs.AddObject(eii.ObjectSolidTetrahedron(nodeNumbers=[int(nodeNumbers[k]) for k in elementNodes[e]],
            materialNumber=data['materialNumber'], numberOfIntegrationPoints=data['numberOfIntegrationPoints'],
            lumpedMass=data['lumpedMass'], linearKinematics=data['linearKinematics'], meanDilatation=data['meanDilatation'],
            numericalJacobian=data['numericalJacobian'], activeElement=activeElement,
            visualization=eii.VObjectSolidTetrahedron(show=show), **extra)))
    if localPosition is not None:
        return [objects, localPosition]
    return objects


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def InitialStressFromFunction(mbs, objectNumber, function):
    """the initial stress of an ObjectSolidFEM or ObjectSolidTetrahedron from a stress field given by a function of the
    reference position, evaluated once at the integration points of the object, in the form of its parameter
    initialStress

    Args:
        mbs: the system of the object, after mbs.Assemble(), as the points are those of the object
        objectNumber: the number of an ObjectSolidFEM or ObjectSolidTetrahedron
        function: function(position, point), of the reference position of an integration point (numpy array of 3, global
            coordinates of the reference configuration) and its number, the row of initialStress; it returns the stress
            there as a 3 x 3 matrix or as 6 values in Voigt form [xx, yy, zz, yz, xz, xy]; or a constant stress, as 3 x 3 or 6 values

    Returns:
        for ObjectSolidFEM a numpy array of one row of 6 values per integration point, for ObjectSolidTetrahedron a list of 6
        values per point; set it with mbs.SetObjectParameter(objectNumber, 'initialStress', ...) and assemble again

    Example:
        #a hoop stress of 1e6 Pa in a ring about the z axis
        def Hoop(p, point):
            e = np.array([-p[1], p[0], 0])/np.linalg.norm(p[0:2])
            return 1e6*np.outer(e, e)
        S0 = InitialStressFromFunction(mbs, oRing, Hoop)
        mbs.SetObjectParameter(oRing, 'initialStress', S0)
        mbs.Assemble()
    """
    def Voigt(S):
        S = np.array(S, dtype=float)
        if S.shape == (3, 3):
            return np.array([S[0, 0], S[1, 1], S[2, 2], S[1, 2], S[0, 2], S[0, 1]])
        if S.shape == (6,):
            return S
        raise ValueError('InitialStressFromFunction: the stress must be a 3 x 3 matrix or 6 values (Voigt), but has the shape ' + str(S.shape))
    positions = np.array(mbs.GetObjectOutputIntegrationPoints(objectNumber, exu.OutputVariableType.Position, exu.ConfigurationType.Reference))
    if callable(function):
        stress = np.array([Voigt(function(position, point)) for (point, position) in enumerate(positions)])
    else:
        stress = np.tile(Voigt(function), (len(positions), 1))
    if mbs.GetObject(objectNumber)['objectType'] == 'SolidTetrahedron':
        return list(stress.flatten())
    return stress
