#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Support functions and helper classes for import of meshes, finite element models (ABAQUS, ANSYS, NETGEN) and for generation of FFRF (floating frame of reference) objects.
#           The mass and stiffness matrices of FEMmodel are None or SciPy sparse CSR matrices; the module needs SciPy.
#           The package consists of FEMcore (the class FEMmodel), mesh, meshGenerators, misc, importAbaqus, importAnsys, importGmsh, meshFromGeometry, meshExport, importers, ngsolveInterface, CMS, stiffening, reducedNonlinear, FFRF, nonlinear and
#           legacy (the deprecated FEMinterface); FEMmodel is composed of the mixins of the topic files.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting); Stefan Holzinger (Original co-implementation of the Abaqus and Ansys import utilities); Joachim Schöberl (Original co-implementation of the support for Netgen and NGsolve \cite{Schoeberl1997,NGsolve2014,NGsolve2022} import and eigen computations)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

try: #the matrices are SciPy sparse matrices: the module needs SciPy, the rest of Exudyn does not
    import scipy.sparse                                                          # noqa: F401 - the check of the dependency
except ImportError:
    raise ImportError('exudyn.FEM needs SciPy, which is not installed: pip install scipy (or pip install "exudyn[basic]")') from None

from .misc import *                                                              # noqa: F403
from .mesh import *                                                              # noqa: F403
from .meshGenerators import *                                                    # noqa: F403
from .importAbaqus import *                                                      # noqa: F403
from .importAnsys import *                                                       # noqa: F403
from .importGmsh import *                                                        # noqa: F403
from .meshFromGeometry import *                                                  # noqa: F403
from .meshExport import *                                                        # noqa: F403
from .importers import *                                                         # noqa: F403
from .ngsolveInterface import *                                                  # noqa: F403
from .CMS import *                                                               # noqa: F403
from .stiffening import *                                                        # noqa: F403
from .reducedNonlinear import *                                                  # noqa: F403
from .FFRF import *                                                              # noqa: F403
from .FEMcore import *                                                           # noqa: F403
from .legacy import *                                                            # noqa: F403
from . import nonlinear                                                          # noqa: F401 - exudyn.FEM.nonlinear, not in the star import

#the public names of the package: the __all__ of the topic files in the order of the imports above, as a literal
#for the type checkers; python/testing/test_femPublicInterface.py checks that it matches them
__all__ = [
    #misc
    'CompressedRowSparseToDenseMatrix', 'SparseTripletsToScipySparseCSR',
    #meshGenerators
    'QuadMeshStrip', 'QuadMeshBetweenLines', 'QuadMeshAxisAlignedPolygon',
    #importAnsys
    'ReadMatrixFromAnsysMMF', 'ReadMatrixDOFmappingVectorFromAnsysTxt', 'ReadNodalCoordinatesFromAnsysTxt',
    'ReadElementsFromAnsysTxt',
    #importers
    'ReadNodesFromAbaqusInp',
    #ngsolveInterface
    'KirchhoffMaterial',
    #CMS
    'CMSObjectComputeNorm', 'ObjectFFRFreducedOrderInterface', 'HCBstaticModeSelection', 'HCBframe', 'InterfaceQuadrature',
    #FFRF
    'ObjectFFRFinterface',
    #FEMcore
    'FEMmodel',
    #legacy
    'FEMinterface',
    ]
