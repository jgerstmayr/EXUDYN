#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ScaleGeometry for meshes in mm: (1) a block in mm scaled by 1e-3 has the nodes of the block in m,
#           its sets are kept and its modes deleted; with the steel of SI its matrices and eigenfrequencies are those of
#           the block in m; (2) a block in mm-t-s with its matrices (the steel in t, mm, N): ScaleGeometry refuses it,
#           with keepMatrices=True and ScaleMassMatrix(1e3), ScaleStiffnessMatrix(1e3) the mesh and the matrices are
#           those of SI; (3) a factor that is not positive is refused.
#           The result is the number of failed checks plus the first elastic eigenfrequency in kHz.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femScaleGeometryTest: FAILED: ' + message)
        failed += 1

def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False

steelSI = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)        #kg/m^3, N/m^2
steelMM = MaterialSolidBasic(density=7.85e-9, youngsModulus=2.1e5, poissonsRatio=0.3)      #t/mm^3, N/mm^2 = MPa

def Block(size):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=[6, 1, 1], elementType='Tet4')
    return fem

def Frequencies(fem):
    fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)
    return fem.GetEigenFrequenciesHz()

#the reference: the block of 1.2 m x 0.1 m x 0.1 m in SI
reference = Block([1.2, 0.1, 0.1])
reference.ComputeMassAndStiffnessMatrices(steelSI)
frequenciesSI = Frequencies(reference)
exu.Print('femScaleGeometryTest: eigenfrequencies (Hz)', frequenciesSI)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the block in mm, scaled to m before its matrices are computed
fem = Block([1200, 100, 100])
fem.AddNodeSet('end', fem.GetNodesInPlane([1200, 0, 0], [1, 0, 0]))
fem.ScaleGeometry(1e-3)
Check(np.allclose(fem.nodes['Position'], reference.nodes['Position'], rtol=0, atol=1e-15), 'the nodes in m')
Check(np.array_equal(fem.GetNodeSet('end'), reference.GetNodesInPlane([1.2, 0, 0], [1, 0, 0])), 'the node set is kept')
fem.ComputeMassAndStiffnessMatrices(steelSI)
Check(np.allclose(Frequencies(fem), frequenciesSI, rtol=1e-10), 'the eigenfrequencies of the scaled mesh')
fem.massMatrix = None #the modes are deleted by the scaling
fem.stiffnessMatrix = None
fem.ScaleGeometry(2.)
Check(len(fem.modeBasis) == 0 and len(fem.eigenValues) == 0, 'the modes are deleted')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the block in mm-t-s with its matrices; the eigenfrequencies in Hz do not depend on the units
fem = Block([1200, 100, 100])
fem.ComputeMassAndStiffnessMatrices(steelMM)
Check(np.allclose(Frequencies(fem), frequenciesSI, rtol=1e-10), 'the eigenfrequencies in mm-t-s')
Check(Raises(lambda: fem.ScaleGeometry(1e-3)), 'a mesh with matrices is refused')
fem.ScaleGeometry(1e-3, keepMatrices=True)
fem.ScaleMassMatrix(1e3)      #t to kg
fem.ScaleStiffnessMatrix(1e3) #N/mm to N/m
(M, K) = (reference.GetMassMatrix(sparse=False), reference.GetStiffnessMatrix(sparse=False))
Check(np.allclose(fem.nodes['Position'], reference.nodes['Position'], rtol=0, atol=1e-15)
      and np.allclose(fem.GetMassMatrix(sparse=False), M, rtol=0, atol=1e-12*np.max(np.abs(M)))
      and np.allclose(fem.GetStiffnessMatrix(sparse=False), K, rtol=0, atol=1e-12*np.max(np.abs(K))),
      'the mesh and the matrices of mm-t-s converted to SI')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) a factor that is not positive
Check(Raises(lambda: Block([1, 1, 1]).ScaleGeometry(0.)) and Raises(lambda: Block([1, 1, 1]).ScaleGeometry(-1e-3)),
      'a factor that is not positive is refused')

u = failed + 1e-3*frequenciesSI[0]
exu.Print('solution of femScaleGeometryTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenvalues of the dense solver
