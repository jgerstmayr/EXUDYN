#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Node selection, surfaces, node weights, solid elements and faces, block meshes: the methods of FEMinterface
#           (the mixin _MeshMixin) and the surface helpers.
#
# Author:   Johannes Gerstmayr
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import exudyn.cMath as cMath
from exudyn.graphicsDataUtilities import ComputeTriangleArea
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    ]

def _ConvertHexToTrigs(nodeNumbers):
    """convert list of Hex8/C3D8  element with 8 nodes in nodeNumbers into triangle-List

    Note:
        works for Hex20 elements, but does only take the corner nodes for drawing!
    """
    localList = [[0,1,2], [0,2,3], [6,5,4], [6,4,7], [0,4,1], [1,4,5], [1,5,2], [2,5,6], [2,6,3], [3,6,7], [3,7,0], [0,7,4]]

    trigList = []
    for trig in localList:
        ind = [nodeNumbers[trig[0]], nodeNumbers[trig[1]], nodeNumbers[trig[2]]]
        trigList += [ind]
    return trigList

def _ConvertTetToTrigs(nodeNumbers):
    """convert list of Tet4/Tet10 element with 4 or 10 nodes in nodeNumbers into triangle-List

    Note:
        works for Tet10 elements, but does only take the corner nodes for drawing!
    """
    localList = [[0,1,2], [0,3,1], [1,3,2], [0,2,3]]

    trigList = []
    for trig in localList:
        ind = [nodeNumbers[trig[0]], nodeNumbers[trig[1]], nodeNumbers[trig[2]]]
        trigList += [ind]
    return trigList

def _SolidElementsSurface(elements):
    """the faces of tetrahedra that belong to one element only, outward for positively oriented elements: 3 columns
    for Tet4, 6 columns for Tet10 - the corners, then the mid nodes of the edges 0-1, 1-2 and 2-0 -, as the
    triangleMesh of ObjectSolidFEM takes them

    Args:
        elements: one element per row in the node order of Abaqus C3D4 or C3D10

    Returns:
        a numpy array of the faces, one per row
    """
    elements = np.array(elements, dtype=int)
    faces = [(0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3)] #outward for (p1-p0) x (p2-p0) . (p3-p0) > 0
    midNode = {(0, 1): 4, (1, 2): 5, (0, 2): 6, (0, 3): 7, (1, 3): 8, (2, 3): 9}
    count = {}
    for element in elements:
        for face in faces:
            key = tuple(sorted(element[list(face)]))
            count[key] = count.get(key, 0) + 1
    surface = []
    for element in elements:
        for (a, b, c) in faces:
            if count[tuple(sorted(element[[a, b, c]]))] != 1:
                continue
            row = [element[a], element[b], element[c]]
            if elements.shape[1] == 10:
                row += [element[midNode[tuple(sorted(edge))]] for edge in [(a, b), (b, c), (c, a)]]
            surface.append(row)
    return np.array(surface, dtype=int).reshape(-1, 6 if elements.shape[1] == 10 else 3)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _MeshMixin:
    """the selection of nodes, the surfaces and their node weights, the solid elements and the block mesh; a part of FEMinterface, which holds the data"""

    def GetBoundaryNodeSetsAsLists(self):
        """function to get all node sets in FEMinterface.nodeSet which have type 'boundary', e.g. made in function GetNodesOfNGsolveBoundary; can be directly used for HCB modes
        """
        boundaryNodesList = []
        boundaryWeightsList= []
        for nodeSet in self.nodeSets:
            if ('NodeNumbers' in nodeSet
                and 'NodeWeights' in nodeSet):
                    if 'type' in nodeSet:
                        if nodeSet['type'] == 'boundary':
                            boundaryNodesList += [nodeSet['NodeNumbers']]
                            boundaryWeightsList += [nodeSet['NodeWeights']]
        return [boundaryNodesList, boundaryWeightsList]

    def GetNodeAtPoint(self, point, tolerance = 1e-5, raiseException = True):
        """get node number for node at given point, e.g. p=[0.1,0.5,-0.2], using a tolerance (+/-) if coordinates are available only with reduced accuracy
        if not found, it returns an invalid index
        """
        cnt = 0
        if len(self.nodes) != 1 or 'Position' not in self.nodes:
            raise ValueError('FEMinterface.GetNodeAtPoint: only Position type nodes allowed')
        for nodeTypeName in self.nodes:
            for nodePoint in self.nodes[nodeTypeName]:
                if abs(nodePoint - point).max() <= tolerance:
                    return cnt #this holds the node number
                cnt+=1
        
        if raiseException:
            raise ValueError("ERROR: GetNodeAtPoint: node point not found!")
        return -1 #invalid index, only if no exception raised

    def GetNodesInPlane(self, point, normal,  tolerance = 1e-5):
        """get node numbers in plane defined by point p and (normalized) normal vector n using a tolerance for the distance to the plane
        if not found, it returns an empty list
        """
        cnt = 0
        nodeList=[]
        if len(self.nodes) != 1 or 'Position' not in self.nodes:
            raise ValueError('FEMinterface.GetNodesInPlane: only Position type nodes allowed')
        for nodeTypeName in self.nodes:
            for nodePoint in self.nodes[nodeTypeName]:
                if abs(np.dot(nodePoint - point, normal)) <= tolerance:
                    nodeList += [cnt]
                cnt+=1
        return nodeList

    def GetNodesInCube(self, pMin, pMax):
        """get node numbers in cube, given by pMin and pMax, containing the minimum and maximum x, y, and z coordinates

        Returns:
            returns list of nodes; if no nodes found, return an empty list

        Example:
            nList = GetNodesInCube([-1,-0.2,0],[1,0.5,0.5])
        """
        cnt = 0
        nodeList=[]
        if len(self.nodes) != 1 or 'Position' not in self.nodes:
            raise ValueError('FEMinterface.GetNodesInCube: only Position type nodes allowed')
        for nodeTypeName in self.nodes:
            for nodePoint in self.nodes[nodeTypeName]:
                if (nodePoint[0] >= pMin[0] and nodePoint[0] <= pMax[0] and
                    nodePoint[1] >= pMin[1] and nodePoint[1] <= pMax[1] and
                    nodePoint[2] >= pMin[2] and nodePoint[2] <= pMax[2]):
                    nodeList += [cnt]
                cnt+=1
        return nodeList

    def GetNodesOnLine(self, p1, p2, tolerance=1e-5):
        """get node numbers lying on line defined by points p1 and p2 and tolerance, which is accepted for points slightly outside the surface
        """
        return self.GetNodesOnCylinder(p1, p2, radius=0, tolerance=1e-5)

    def GetNodesOnCylinder(self, p1, p2, radius, tolerance=1e-5):
        """get node numbers lying on cylinder surface; cylinder defined by cylinder axes (points p1 and p2),
        cylinder radius and tolerance, which is accepted for points slightly outside the surface
        if not found, it returns an empty list
        """
        cnt = 0
        v0 = np.array(p2) - np.array(p1)
        lAxis = cMath.norm(v0)
        if lAxis != 0:
            v0 = v0/lAxis
            
        nodeList=[]
        if len(self.nodes) != 1 or 'Position' not in self.nodes:
            raise ValueError('FEMinterface.GetNodesOnCylinder: only Position type nodes allowed')

        for nodeTypeName in self.nodes:
            for nodePoint in self.nodes[nodeTypeName]:
                p = np.array(nodePoint)
                v1 = p-p1
                s = v0 @ v1
                
                if s <= lAxis+tolerance and s >= -tolerance:
                    pp = p1 + s*v0 #projected point
                    r = cMath.norm(p-pp) #shortest distance to axis
                    if abs(r-radius) <= tolerance:
                        nodeList += [cnt]
                cnt+=1
        return nodeList

    def GetNodesOnCircle(self, point, normal, r, tolerance = 1e-5):
        """get node numbers lying on a circle, by point p, (normalized) normal vector n (which is the axis of the circle) and radius r
        using a tolerance for the distance to the plane
        if not found, it returns an empty list
        """
        cnt = 0
        nodeList=[]
        if len(self.nodes) != 1 or 'Position' not in self.nodes:
            raise ValueError('FEMinterface.GetNodesOnCircle: only Position type nodes allowed')
        for nodeTypeName in self.nodes:
            for nodePoint in self.nodes[nodeTypeName]:
                if abs(np.dot(nodePoint - point, normal)) <= tolerance:
                    if abs(np.dot(nodePoint - point, nodePoint - point) - r**2) <= tolerance**2:
                        nodeList += [cnt]
                cnt+=1
        return nodeList


    def GetNodeWeightsFromSurfaceAreas(self, nodeList, normalizeWeights=True):
        """return list of node weights based on surface triangle areas; surface triangles are identified as such for which all nodes of a triangle are on the surface;
        a 3-node triangle gives a third of its area A to each corner, a 6-node triangle of a quadratic mesh ('Trigs6', for
        every mesh source) A/19 to each corner and 16A/57 to each mid node, the lumped (HRZ) mass of the face scaled to its
        area, so that every node of a quadratic interface carries weight

        Args:
            nodeList: list of local (Position) node numbers
            normalizeWeights: if True, weights are normalized to sum(weights)==1; otherwise, returned list contains areas according to nodes per

        Returns:
            numpy array with weights according to indices in node list

        Note:
            requires that surface triangles have been already built during import of finite element mesh, or by calling VolumeToSurfaceElements!
        """
        verboseMode=False #for debug
        if len(self.surface) != 1:
            raise ValueError('GetNodeWeightsFromSurfaces: expected one surface triangle list in FEM, but received: '+str(len(self.surface)))

        if 'Trigs' not in self.surface[0]:
            raise ValueError('GetNodeWeightsFromSurfaces: only works for triangle surfaces!')

        if len(self.nodes) != 1:
            raise ValueError('GetNodeWeightsFromSurfaces: only works for one node set!')
            
        trigList = self.surface[0]['Trigs']
        nodesPerTrig = 3
        if 'Trigs6' in self.surface[0] and len(self.surface[0]['Trigs6']) != 0:
            trigList = self.surface[0]['Trigs6'] #corners, then the mid nodes
            nodesPerTrig = 6
        nodeFractions = [1/3]*3 if nodesPerTrig == 3 else [1/19]*3 + [16/57]*3
        nNodes = self.NumberOfNodes()
        
        #build a node list, which contains !=-1 for every node in nodelist
        globalToLocal = -np.ones(nNodes, dtype=int)
        for i, node in enumerate(nodeList):
            globalToLocal[node] = i #also stores global to local mapping ...

        #find according surface trigs and compute areas:
        femNodes = self.GetNodePositionsAsArray()
        localSurfaceAreas = []
        localSurfaceTrigs = []
        weights = np.zeros(len(nodeList))
        for trig in trigList: #if all nodes are on surface, also trig is on surface ... (except rare events, which are not considered)
            if all(globalToLocal[k] != -1 for k in trig): #-1: the node is not in nodeList
                localSurfaceTrigs += [trig]
                A = ComputeTriangleArea(femNodes[trig[0]], femNodes[trig[1]], femNodes[trig[2]]) #always positive
                localSurfaceAreas += [A]
                for (k, fraction) in zip(trig, nodeFractions):
                    weights[globalToLocal[k]] += A*fraction
                    
        
        totalArea = sum(localSurfaceAreas)
        sumWeights = sum(weights)
        if verboseMode: 
            exu.Print('localSurfaceTrigs:', localSurfaceTrigs)
            exu.Print('total area=', totalArea)
            exu.Print('sum weights=', sumWeights)
        
        if sumWeights == 0:
            raise ValueError('GetNodeWeightsFromSurfaces: no according triangle surfaces found!')

        if normalizeWeights:
            weights *= 1./sumWeights
        
        return weights

    def GetSurfaceTriangles(self):
        """return surface trigs as node number list (for drawing in EXUDYN and for node weights)
        """
        trigList = []
        for surface in self.surface:
            if 'Trigs' in surface:
                trigList += self.NumpyArray2ListOfLists(surface['Trigs'])
        return trigList

    def GetSurfaceTriangles6(self):
        """return the 6-node surface triangles of a quadratic mesh as node number list, six per triangle - the corners,
        then the mid nodes of the edges 0-1, 1-2 and 2-0 - for drawing curved in EXUDYN (triangleMesh of the FFRF
        objects); an empty list if a surface has no 6-node triangles (#2709)
        """
        trigList = []
        for surface in self.surface:
            if 'Trigs' in surface:
                if 'Trigs6' not in surface:
                    return []
                trigList += self.NumpyArray2ListOfLists(surface['Trigs6'])
        return trigList

    def VolumeToSurfaceElements(self, verbose=False):
        """generate surface elements from volume elements
        stores the surface in self.surface
        only works for one element list and only for element types 'Hex8', 'Hex20', 'Tet4' and 'Tet10';
        a surface of Tet10 elements also gets its 6-node triangles ('Trigs6', the faces with their mid nodes), which the FFRF
        objects draw curved; a Hex20 face has no node on its diagonals and is drawn by its corners; the triangles of tetrahedra point outward, whichever their orientation (#3528)
        """
        if verbose: exu.Print("create surface from volume elements")
#        self.elements = []              # [{'Name':'identifier', 'Tet4':[[n0,n1,n2,n3],...], 'Hex8':[[n0,...,n7],...],  },...]        #there may be several element sets
#        self.surface = []               # [{'Name':'identifier', 'Trigs':[[n0,n1,n2],...], 'Quads':[[n0,...,n3],...],  },...]           #surface with faces
        nNodes = self.NumberOfNodes()
        positions = self.GetNodePositionsAsArray()
        hex8QuadIndices = [[0,1,2,3],[7,6,5,4],[0,4,5,1],[1,5,6,2],[2,6,7,3],[3,7,4,0]]
        hex20QuadIndices = [[0,1,2,3],[7,6,5,4],[0,4,5,1],[1,5,6,2],[2,6,7,3],[3,7,4,0]] #without midnodes, works for now
        tet4TrigIndices = [[0,1,2],[0,3,1],[1,3,2],[2,3,0]]
        tet10TrigIndices = [[0,1,2],[0,3,1],[1,3,2],[2,3,0]]
        #the mid nodes of the edges of a Tet10 (Abaqus C3D10): 4 on 0-1, 5 on 1-2, 6 on 2-0, 7 on 0-3, 8 on 1-3, 9 on 2-3 (#2709)
        tet10EdgeMid = {(0,1):4, (1,2):5, (0,2):6, (0,3):7, (1,3):8, (2,3):9}
        
        elementTypes = ['Hex8','Hex20','Tet4','Tet10']

        element2IndexList = {'Hex8': hex8QuadIndices,
                             'Hex20':hex20QuadIndices,
                             'Tet4': tet4TrigIndices,
                             'Tet10':tet10TrigIndices}
        surfaceListTrigs = []
        surfaceListTrigs6 = [] #the 6-node triangles of the Tet10 faces, as long as all faces are Tet10 faces
        allTrigs6 = True
        surfaceListQuads = [] #list of surface quads, will be converted to trigs
        nodes2elements = [[]]*nNodes #element to node list

        #first store all elements linked to a certain node
        #exu.Print("build nodes to elements...")
        #exu.Print("nodes2elements=",nodes2elements)

        #+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #preprocess and generate nodes2elements list
        cnt = 0
        for elementDict in self.elements:
            for elementType in elementTypes:
                if elementType in elementDict:   #only implemented for Hex8
                    elementList = elementDict[elementType]
                    for element in elementList:
                        #exu.Print("  element",cnt,"=",element)
                        for i in element:
                            #exu.Print("    i=",i)
                            #nodes2elements[int(i)].append(int(cnt))
                            alist=list(nodes2elements[i])
                            alist.append(cnt)
                            nodes2elements[i] = alist
                            #exu.Print("nodes2elements[",i,"]=",nodes2elements[i])
                        cnt+=1

        
        #+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        for elementDict in self.elements:
            for elementType in elementTypes:
                if elementType in elementDict:   #only implemented for Hex8
                    elementList = elementDict[elementType]
                    currentIndexList = element2IndexList[elementType]
                    
                    #run through all elements:
                    nElements = len(elementList)
                    elementCnt = 0
                    cnt2=0
                    #now run over all elements:
                    for element in elementList:
                        if verbose and elementCnt%10000 == 0 and elementCnt>0:
                            exu.Print("process element ",elementCnt,"/",nElements)
                        #the faces of the lists point outward of a negatively oriented tet, as NETGEN orients them;
                        #reversed for a positively oriented one, as Abaqus C3D4 and C3D10 and ImportMeshFromNGsolve (#3528)
                        positive = False
                        if elementType in ('Tet4', 'Tet10'):
                            corners = positions[np.array(element[:4], dtype=int)]
                            positive = np.dot(np.cross(corners[1] - corners[0], corners[2] - corners[0]), corners[3] - corners[0]) > 0
                        for surface in currentIndexList:
                            if positive:
                                surface = [surface[0], surface[2], surface[1]]
                            #test a surface with nodes
                            actSurface = []
                            for i in surface:
                                actSurface += [element[i]]
                            lenSurface = len(actSurface) #3 or 4 nodes at surface
                            #exu.Print("  actsurface=",actSurface)
                            #find all potential candidates, which could be opposite
    
                            testElements = []
                            for nn in actSurface:
                                for elNum in nodes2elements[nn]:
                                    if elNum not in testElements:
                                        testElements += [elNum]
                            
                            #exu.Print("  testElements=",testElements)
                            foundNeighbor = False
                            for el in testElements:
                                if el != elementCnt: #do not compare with itself!!!
                                    testElement = elementList[el]
                                    #exu.Print("    testElement=",testElement)
                                    for surface2 in currentIndexList:
                                        cnt2+=1
                                        #exu.Print("      surface2=",surface2)
                                        #test a surface2 with nodes
                                        testSurface = []
                                        for j in surface2:
                                            testSurface += [testElement[j]]
                                        #exu.Print("      testSurface=",testSurface)
                                        
                                        if len(set(testSurface).intersection(actSurface)) == lenSurface:
                                            #exu.Print("        found!")
                                            foundNeighbor = True
                                            break;
                            
                            if not foundNeighbor:
                                #exu.Print("      not found!")
                                if lenSurface == 4:
                                    surfaceListQuads += [actSurface]
                                    allTrigs6 = False
                                else:
                                    surfaceListTrigs += [actSurface]
                                    if elementType == 'Tet10':
                                        mids = [element[tet10EdgeMid[tuple(sorted((surface[a], surface[b])))]] for (a, b) in [(0, 1), (1, 2), (2, 0)]]
                                        surfaceListTrigs6 += [actSurface + mids]
                                    else:
                                        allTrigs6 = False
                        elementCnt += 1
        
        if verbose: exu.Print("surfaceListQuad length=",len(surfaceListQuads))
        for quad in surfaceListQuads:
            surfaceListTrigs += [[quad[0],quad[1],quad[2]]]
            surfaceListTrigs += [[quad[0],quad[2],quad[3]]]

        #exu.Print("surfaceListTrigs",surfaceListTrigs)
        #find if surface exists:
        surfaceExists = False
        for surf in self.surface:
            if surf['Name'] == 'meshSurface':
                surfaceExists = True
                surf['Trigs'] = surfaceListTrigs
                if allTrigs6 and len(surfaceListTrigs6) != 0:
                    surf['Trigs6'] = surfaceListTrigs6
                elif 'Trigs6' in surf:
                    del surf['Trigs6']

        #otherwise add new surface
        if not surfaceExists:
            self.surface += [{'Name':'meshSurface', 'Trigs':surfaceListTrigs}]
            if allTrigs6 and len(surfaceListTrigs6) != 0:
                self.surface[-1]['Trigs6'] = surfaceListTrigs6
        
        self.ConvertSurfaceLists2Numpy()

    def CreateTetrahedralBlockMesh(self, size=(1,1,1), divisions=(2,2,2), meshOrder=1, position=(0,0,0)):
        """create a structured mesh of a block of tetrahedra, without a mesher: each of the divisions[0] x
        divisions[1] x divisions[2] cells is split into six tetrahedra along its diagonal, Tet4 (meshOrder=1) or Tet10
        (meshOrder=2) in the node order of Abaqus C3D4 or C3D10, with its surface; for tests and examples of
        ObjectSolidFEM

        Args:
            size: the edge lengths of the block in x, y and z
            divisions: the number of cells in x, y and z
            meshOrder: 1 for Tet4, 2 for Tet10 with the mid nodes on the straight edges
            position: the corner of the block with the smallest coordinates

        Returns:
            the number of nodes; the nodes, the elements and the surface are stored in the FEMinterface

        Example:
            fem = FEMinterface()
            fem.CreateTetrahedralBlockMesh(size=[4,1,1], divisions=[8,2,2], meshOrder=2)
        """
        (nx, ny, nz) = divisions
        h = np.array(size, dtype=float)/np.array(divisions)
        nodeIndex = {}
        positions = []
        def Node(key): #key: twice the grid index, so that the mid nodes are integers as well
            if key not in nodeIndex:
                nodeIndex[key] = len(positions)
                positions.append(np.array(position, dtype=float) + 0.5*np.array(key)*h)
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
                        if meshOrder == 2:
                            element += [Node(tuple((np.array(keys[a]) + np.array(keys[b]))//2)) for (a, b) in edges]
                        elements.append(element)
        self.nodes = {'Position': np.array(positions)}
        self.elements = [{'Name': 'block', ('Tet4' if meshOrder == 1 else 'Tet10'): np.array(elements, dtype=int)}]
        self.elementSets = []
        self.VolumeToSurfaceElements()
        return len(positions)

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def GetSolidElements(self, elementSet=None):
        """the tetrahedra of the mesh as one array, one element per row in the node order of Abaqus C3D4 or C3D10, as
        ImportMeshFromNGsolve and ImportFromAbaqusInputFile store them; with elementSet only the elements of that set

        Args:
            elementSet: None for all elements, or the name or the index of an element set of fem.elementSets, whose
                ElementNumbers are rows of the tetrahedra

        Returns:
            a numpy array of the mesh node numbers, 4 columns (Tet4) or 10 columns (Tet10)
        """
        blocks = [np.array(block[kind]) for block in self.elements for kind in ['Tet4', 'Tet10'] if kind in block]
        if len(blocks) == 0:
            raise ValueError('FEMinterface.GetSolidElements: the mesh has no Tet4 or Tet10 elements')
        if len(set(block.shape[1] for block in blocks)) != 1:
            raise ValueError('FEMinterface.GetSolidElements: the mesh mixes Tet4 and Tet10 elements')
        elements = np.vstack(blocks).astype(int)
        if elementSet is None:
            return elements
        if isinstance(elementSet, str):
            sets = [s for s in self.elementSets if s['Name'] == elementSet]
            if len(sets) != 1:
                raise ValueError('FEMinterface.GetSolidElements: no element set named ' + elementSet)
            elementSet = self.elementSets.index(sets[0])
        return elements[np.array(self.elementSets[elementSet]['ElementNumbers'], dtype=int)]

    def GetSolidElementFaces(self, nodeNumbers, elementSet=None):
        """the faces of the tetrahedra whose three corner nodes are all in nodeNumbers, as rows [element, face] for
        pressureFaces of ObjectSolidFEM: the element a row of GetSolidElements(elementSet), the local face 0..3 in the
        numbering of Abaqus C3D4/C3D10 (face 0 through the corners 0, 1, 2, face 1 through 0, 1, 3, face 2 through 1, 2, 3,
        face 3 through 0, 2, 3); with the nodes of a surface, e.g. of GetNodesInPlane, the faces of that surface

        Args:
            nodeNumbers: the mesh node numbers of the surface
            elementSet: as in GetSolidElements, the same as for CreateSolidFEM

        Returns:
            a numpy array of int with 2 columns, one row [element, face] per face; empty (0 x 2) if no face is found
        """
        elements = self.GetSolidElements(elementSet)
        inSet = np.zeros(len(self.nodes['Position']), dtype=bool)
        inSet[np.array(nodeNumbers, dtype=int)] = True
        faces = []
        for (face, corners) in enumerate([[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]]):
            for e in np.nonzero(np.all(inSet[elements[:, corners]], axis=1))[0]:
                faces.append([int(e), face])
        faces.sort()
        return np.array(faces, dtype=int).reshape(-1, 2)
