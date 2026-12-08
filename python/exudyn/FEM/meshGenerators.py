#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Meshes made without a mesher, for tests and examples: the block meshes, placed by a homogeneous
#           transformation; the methods of FEMmodel (the mixin _MeshGeneratorMixin).
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    ]

def _TransformPoints(points, transformation):
    """the points (one per row) transformed by an exu.HT or a 4x4 matrix: A p + t; None leaves them"""
    if transformation is None:
        return points
    H = exu.HT(transformation)
    return points @ np.array(H.rotation).T + np.array(H.translation)

class _MeshGeneratorMixin:
    """the methods of FEMmodel that create meshes; see FEMcore.FEMmodel"""

    def CreateBlockMesh(self, size=(1,1,1), divisions=(2,2,2), elementType='Tet4', transformation=None):
        """create a structured mesh of a block, without a mesher, for tests and examples: each of the divisions[0] x
        divisions[1] x divisions[2] cells is split into six tetrahedra along its diagonal from the corner with the
        smallest coordinates, in the node order of Abaqus C3D4 or C3D10, with its surface; replaces the nodes and
        elements of the FEMmodel

        Args:
            size: the edge lengths of the block in x, y and z
            divisions: the number of cells in x, y and z
            elementType: 'Tet4', or 'Tet10' with the mid nodes on the straight edges
            transformation: None for the block from the origin to size, or the homogeneous transformation of the
                block, an exu.HT or a 4x4 matrix (e.g. of HTtranslate), which moves and rotates it from there

        Returns:
            the number of nodes; the nodes, the elements and the surface are stored in the FEMmodel

        Example:
            fem = FEMmodel()
            fem.CreateBlockMesh(size=[4,1,1], divisions=[8,2,2], elementType='Tet10',
                                transformation=exu.HT(translation=[0,-0.5,-0.5]))
        """
        if elementType not in ('Tet4', 'Tet10'):
            raise ValueError("FEMmodel.CreateBlockMesh: elementType must be 'Tet4' or 'Tet10', not " + str(elementType))
        (nx, ny, nz) = divisions
        h = np.array(size, dtype=float)/np.array(divisions)
        nodeIndex = {}
        positions = []
        def Node(key): #key: twice the grid index, so that the mid nodes are integers as well
            if key not in nodeIndex:
                nodeIndex[key] = len(positions)
                positions.append(0.5*np.array(key)*h)
            return nodeIndex[key]
        def Corner(i): #the corner i of a cell, as grid offsets
            return (i % 2, (i//2) % 2, i//4)
        cellTets = [[0,1,3,7], [0,3,2,7], [0,2,6,7], [0,6,4,7], [0,4,5,7], [0,5,1,7]] #positively oriented, conforming
        edges = [(0,1), (1,2), (2,0), (0,3), (1,3), (2,3)] #the mid nodes of C3D10
        elements = []
        for k in range(nz):
            for j in range(ny):
                for i in range(nx):
                    for tet in cellTets:
                        keys = [tuple(2*(np.array([i, j, k]) + np.array(Corner(c)))) for c in tet]
                        element = [Node(key) for key in keys]
                        if elementType == 'Tet10':
                            element += [Node(tuple((np.array(keys[a]) + np.array(keys[b]))//2)) for (a, b) in edges]
                        elements.append(element)
        self.nodes = {'Position': _TransformPoints(np.array(positions), transformation)}
        self.elements = [{'Name': 'block', elementType: np.array(elements, dtype=int)}]
        self.elementSets = []
        self.VolumeToSurfaceElements()
        return len(positions)
