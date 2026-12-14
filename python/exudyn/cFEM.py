#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  exudyn.cFEM: the shape functions and the element formulas of the solid elements of the C++ code of Exudyn
#           (ObjectSolidFEM, ObjectSolidElement) on meshes of one element type, without a system: shape functions
#           of the elements and of their faces and their inverse maps, the table of an element type, the Jacobians of
#           the elements, the nodal strains and stresses, the forces and stiffness matrices of a mesh. The functions
#           are compiled (the submodule exudyn._cFEM, src/Pymodules/PySolidMeshOutputs.h, PySolidShapeFunctions.h,
#           PySolidMeshEvaluator.h, declared in definitions/pybindCFEM.py, which also writes their documentation and
#           cFEM.pyi); this module takes them. exudyn.FEM calls them. Documented in the Python-C++ interface, page exudyn.cFEM.
#
# Authors:  Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-11
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn import _compiledModule

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'MeshNodalOutputs', 'MeshJacobians', 'ShapeFunctions', 'FaceShapeFunctions', 'LocalPosition', 'FaceClosestPoint',
    'MeshEvaluator', 'ElementTypeInfo',
    ]

_cFEM = _compiledModule._cFEM

MeshNodalOutputs = _cFEM.MeshNodalOutputs #the postprocessing modes of FEMmodel (#3939)
MeshJacobians = _cFEM.MeshJacobians #the checks of FEMmodel.CheckMesh (#3996)
ShapeFunctions = _cFEM.ShapeFunctions #the shape functions of the solid elements, GetEmbeddedPoint (#3989)
FaceShapeFunctions = _cFEM.FaceShapeFunctions #the shape functions of their faces, TieSurfaces (#3990)
LocalPosition = _cFEM.LocalPosition
FaceClosestPoint = _cFEM.FaceClosestPoint
MeshEvaluator = _cFEM.MeshEvaluator #the element formulas on a mesh, exudyn.FEM.nonlinear.MeshEvaluator (#4052)
ElementTypeInfo = _cFEM.ElementTypeInfo #the table of an element type, the integration points of exudyn.FEM.nonlinear (#4176)
