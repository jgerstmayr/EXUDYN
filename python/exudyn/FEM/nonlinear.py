#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  ObjectSolidFEM: the solid tetrahedra of a mesh and the initial stress.
#
# Author:   Johannes Gerstmayr
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.itemInterface as eii
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'CreateSolidTetrahedraFromFEM', 'InitialStressFromFunction',
    ]

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _SolidPointsPerElement(nodesPerElement, numberOfIntegrationPoints):
    """the integration points of a solid tetrahedron: numberOfIntegrationPoints, or with 0 the default, 1 for Tet4 and 4
    for Tet10, as SolidTetrahedron::NumberOfPoints in C++"""
    if numberOfIntegrationPoints != 0:
        return numberOfIntegrationPoints
    return 1 if nodesPerElement == 4 else 4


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
