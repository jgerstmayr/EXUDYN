#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The sparse matrix helpers and the file-mode helper of exudyn.FEM.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.advancedUtilities import IsListOrArray
import numpy as np

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'CompressedRowSparseToDenseMatrix', 'SparseTripletsToScipySparseCSR',
    ]

def CompressedRowSparseToDenseMatrix(sparseData):
    """convert zero-based sparse matrix data to dense numpy matrix

    Args:
        sparseData: a scipy sparse matrix, or sparse triplets, one [row, column, value] per row

    Returns:
        a dense matrix as np.array
    """
    if IsListOrArray(sparseData):
        #does not work, if there are no entry in highest rows and columns
        n = int(max(np.max(sparseData[:,0]),np.max(sparseData[:,1])))+1 #rows and columns indices are 0-based ==> add 1 for size!
        m = np.zeros((n,n))
        for row in sparseData:
            m[int(row[0]),int(row[1])] += row[2]  #+= for double entries
        return m
    else: #a scipy sparse matrix
        return sparseData.toarray()


#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _VectorDiadicUnitMatrix3D(v):
    """compute diadic product of vector v and a 3D unit matrix = diadic(v,I$_{3x3}$); used for ObjectFFRF and CMS implementation
    """
    return np.kron(np.array(v), np.eye(3)).T


#+++++++++++++++++++++++++++
def _CyclicCompareReversed(list1, list2):
    """compare cyclic two lists, reverse second list; return True, if any cyclic shifted lists are same, False otherwise
    """
    revList1 = np.flip(list1,0)
    for i in range(len(list2)):
        if (revList1 == np.roll(list2,i)).all(): return True
    return False


def SparseTripletsToScipySparseCSR(sparseTriplets):
    """convert list of sparse triplets (or numpy array with one sparse triplet per row) into scipy.sparse csr_matrix
    """
    if IsListOrArray(sparseTriplets):
        if type(sparseTriplets) == list:
            sparseTriplets = np.array(sparseTriplets)
            
        from scipy.sparse import csr_matrix
        X = csr_matrix((sparseTriplets[:,2],(sparseTriplets[:,0].astype(int),sparseTriplets[:,1].astype(int))))
        return X
    else:
        raise ValueError('SparseTripletsToScipySparseCSR: requires sparse triplets as input')

def _ScipySparseToTriplets(scipyCSR):
    """the sparse triplets [row, column, value], one per row, of a scipy sparse matrix
    """
    data=scipyCSR.tocoo()
    sparseData = [data.row,data.col,data.data]
    return np.array(sparseData).T
    
#internal function: convert fileName and mode to unique filename, extension and mode
def _FileNameToMode(fileName, mode):
    if mode not in ['NPZ','PKL','HDF5',None]:
        raise ValueError('FEM.FileNameToMode: Load/Save: legal values for file mode in FEM module are "NPZ", "PKL" and "HDF5"; the NPY format of NumPy 1.x is no longer read or written')

    if fileName.lower().endswith('.npy'):
        raise ValueError('FEM.FileNameToMode: Load/Save: the NPY format of NumPy 1.x is no longer read or written: load the file with an Exudyn before 1.14 and NumPy 1.x and save it again as NPZ')
    if fileName.lower().endswith('.npz'):
        fileExtension = '.npz'
    elif fileName.lower().endswith('.hdf5'):
        fileExtension = '.hdf5'
    elif fileName.lower().endswith('.pkl'):
        fileExtension = '.pkl'
    else:
        if mode is None: #default!
            fileExtension = '.npz'
            mode = 'NPZ'
        else:
            fileExtension = '.'+mode.lower()
    if mode is not None:
        if fileExtension != '.'+mode.lower():
            raise ValueError('FEM.FileNameToMode: Load/Save: inconsistent file extension and mode!')
    else:
        mode = fileExtension[1:].upper()
    if fileName.endswith(fileExtension):
        fileName = fileName[:-len(fileExtension)]

    return [fileName, fileExtension, mode]


def _InterfaceSharedNodes(boundaryNodesList, functionName):
    """the nodes that are in more than one interface of boundaryNodesList, as {node: [interfaces]}; a node twice in
    one interface raises a ValueError"""
    interfacesOfNode = {}
    for (k, nodes) in enumerate(boundaryNodesList):
        if len(set(int(node) for node in nodes)) != len(nodes):
            twice = sorted({int(node) for node in nodes if list(nodes).count(node) > 1})
            raise ValueError(functionName + ': interface ' + str(k) + ' has the nodes ' + str(twice[:10]) + ' more than once')
        for node in nodes:
            interfacesOfNode.setdefault(int(node), []).append(k)
    return {node: interfaces for (node, interfaces) in interfacesOfNode.items() if len(interfaces) > 1}


def _SharedNodesText(sharedNodes):
    """the interfaces that share nodes and the first of these nodes, for a message"""
    pairs = sorted({tuple(interfaces) for interfaces in sharedNodes.values()})
    nodes = sorted(sharedNodes)
    return ('the interfaces ' + ', '.join(str(list(pair)) for pair in pairs) + ' share ' + str(len(nodes)) + ' nodes ('
            + ', '.join(str(node) for node in nodes[:10]) + (', ...' if len(nodes) > 10 else '') + ')')
