#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The deprecated class FEMinterface - FEMmodel with the names and arguments of its earlier functions. Each of
#           them converts its arguments and calls the function of FEMmodel; the data, the files and all other
#           functions are those of FEMmodel. The file is removed with the class.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.advancedUtilities import IsListOrArray
from exudyn.misc.deprecation import Deprecated
from .CMS import HCBframe, HCBstaticModeSelection
from .FEMcore import FEMmodel

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'FEMinterface',
    ]


@Deprecated('1.14.159', 2031, use='FEMmodel (interfaces for boundaryNodesList and boundaryNodesWeights, nEigenModes for '
            'nModes, verbose for verboseMode and timerTreshold, ComputeEigenmodesWithBoundaryNodes, GetNodesInBox)')
class FEMinterface(FEMmodel):
    """DEPRECATED: the earlier name of FEMmodel, with the earlier names and arguments of its functions; use FEMmodel,
    whose functions take interfaces in place of boundaryNodesList and boundaryNodesWeights, nEigenModes in place of
    nModes and verbose in place of verboseMode and timerTreshold, and are named ComputeEigenmodesWithBoundaryNodes and
    GetNodesInBox; the data and the files are the same
    """

    def ComputeEigenmodes(self, nModes, excludeRigidBodyModes=0, useSparseSolver=True):
        """FEMmodel.ComputeEigenmodes with nModes in place of nEigenModes"""
        return FEMmodel.ComputeEigenmodes(self, nModes, excludeRigidBodyModes=excludeRigidBodyModes,
                                          useSparseSolver=useSparseSolver)

    def ComputeEigenModesWithBoundaryNodes(self, boundaryNodes, nEigenModes, useSparseSolver=True):
        """the earlier name of FEMmodel.ComputeEigenmodesWithBoundaryNodes"""
        return self.ComputeEigenmodesWithBoundaryNodes(boundaryNodes, nEigenModes, useSparseSolver=useSparseSolver)

    def ComputeHurtyCraigBamptonModes(self, boundaryNodesList, nEigenModes, useSparseSolver=True,
                                      computationMode=HCBstaticModeSelection.RBE2, boundaryNodesWeights=(),
                                      excludeRigidBodyMotion=True, RBE3secondMomentOfAreaWeighting=True,
                                      numberOfRigidBodyModes=None, verboseMode=False, timerTreshold=20000,
                                      interfaceFields=()):
        """FEMmodel.ComputeHurtyCraigBamptonModes with the node lists boundaryNodesList and their weights
        boundaryNodesWeights in place of interfaces, and verboseMode and timerTreshold (the CPU times printed for more
        coordinates) in place of verbose, and computationMode RBE2 by default"""
        for nodes in boundaryNodesList:
            if not IsListOrArray(nodes, checkIfNoneEmpty=True):
                raise ValueError('ComputeHurtyCraigBamptonModes: boundaryNodesList must contain non-empty node lists')
        if len(boundaryNodesWeights) != 0:
            if len(boundaryNodesWeights) != len(boundaryNodesList):
                raise ValueError('ComputeHurtyCraigBamptonModes: boundaryNodesWeights must be either empty or have same '
                                 'dimension as boundaryNodesList')
            interfaces = [{'nodes': nodes, 'weights': weights} for (nodes, weights) in zip(boundaryNodesList, boundaryNodesWeights)]
        else:
            interfaces = list(boundaryNodesList)
        verbose = verboseMode or self.NumberOfCoordinates() > timerTreshold
        return FEMmodel.ComputeHurtyCraigBamptonModes(self, interfaces, nEigenModes, useSparseSolver=useSparseSolver,
                                                      computationMode=computationMode,
                                                      frame=HCBframe.firstInterface if excludeRigidBodyMotion else HCBframe.none,
                                                      RBE3secondMomentOfAreaWeighting=RBE3secondMomentOfAreaWeighting,
                                                      numberOfRigidBodyModes=numberOfRigidBodyModes, verbose=verbose,
                                                      interfaceFields=interfaceFields)

    def GetNodesInCube(self, pMin, pMax):
        """the earlier name of FEMmodel.GetNodesInBox"""
        return self.GetNodesInBox(pMin, pMax)

    def InternalComputePostprocessingMode(self, parameterList):
        """the postprocessing mode of one mode, [iMode, nodes, modes, elements, material, computeStrains] -> nodes x 6,
        of Tet4 elements; computed as ComputePostProcessingModes does"""
        import exudyn as exu
        from exudyn.cFEM import MeshNodalOutputs
        import numpy as np
        from .CMS import _PositivelyOrientedTets
        from .nonlinear import _SolidMaterialOf
        [iMode, nodes, modes, elements, material, computeStrains] = parameterList
        (nodes, elements) = (np.asarray(nodes, dtype=float), np.asarray(elements, dtype=int))
        return MeshNodalOutputs(nodes, _PositivelyOrientedTets(nodes, elements), modes[:, iMode], None if computeStrains else _SolidMaterialOf(material, 'FEMinterface'),
                                     exu.OutputVariableType.StrainLocal if computeStrains else exu.OutputVariableType.StressLocal, None, 1)

    def ConvertElementsLists2Numpy(self):
        """the element lists of lists as numpy arrays, used internally"""
        self._ConvertElementsLists2Numpy()

    def ConvertSurfaceLists2Numpy(self):
        """the surface lists of lists as numpy arrays, used internally"""
        self._ConvertSurfaceLists2Numpy()

    def NumpyArray2ListOfLists(self, matrix):
        """a numpy array as a list of lists, used internally"""
        return self._NumpyArray2ListOfLists(matrix)

    def ComputeEigenmodesNGsolve(self, bfM, bfK, nModes, maxEigensolveIterations=40, excludeRigidBodyModes=0, verbose=False):
        """FEMmodel.ComputeEigenmodes(nModes, excludeRigidBodyModes, backend='ngsolve'); bfM, bfK and
        maxEigensolveIterations are not used"""
        return FEMmodel.ComputeEigenmodes(self, nModes, excludeRigidBodyModes=excludeRigidBodyModes, backend='ngsolve',
                                          verbose=verbose)

    def ComputeHurtyCraigBamptonModesNGsolve(self, bfM, bfK, boundaryNodesList, nEigenModes, maxEigensolveIterations=40,
                                             verbose=False):
        """FEMmodel.ComputeHurtyCraigBamptonModes(boundaryNodesList, nEigenModes, backend='ngsolve') with rigid (RBE2)
        interfaces, the node lists boundaryNodesList; bfM, bfK and maxEigensolveIterations are not used"""
        return FEMmodel.ComputeHurtyCraigBamptonModes(self, list(boundaryNodesList), nEigenModes,
                                                      computationMode=HCBstaticModeSelection.RBE2, verbose=verbose,
                                                      backend='ngsolve')
