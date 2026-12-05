#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMinterface.ComputeHurtyCraigBamptonModes on a block: (1) computationMode noStaticModes gives only the
#           eigen modes of the inner nodes with the boundary nodes fixed, against the dense eigenvalues of Kii, Mii;
#           nEigenModes=0 is refused; (2) the interfaces of FlexibleIE, fem.interfaces, are saved with the
#           FEMinterface and loaded again, in the formats NPZ and PKL (and HDF5 if h5py is installed). The result is
#           the number of failed checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMinterface, HCBstaticModeSelection
from exudyn.basicUtilities import OutputFilePath
import numpy as np
from scipy.linalg import eigh

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('hurtyCraigBamptonModesTest: FAILED: ' + message)
        failed += 1

(L, h) = (1., 0.2)
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
fem = FEMinterface()
fem.CreateTetrahedralBlockMesh(size=[L, h, h], divisions=[6, 2, 2], meshOrder=1, position=[0, -h/2, -h/2])
fem.ComputeMassAndStiffnessMatrices(material)
faces = [list(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])), list(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) noStaticModes: the eigen modes with the boundary fixed
nEigenModes = 4
fem.ComputeHurtyCraigBamptonModes(faces, nEigenModes, computationMode=HCBstaticModeSelection.noStaticModes,
                                  useSparseSolver=False)
modes = fem.modeBasis['matrix']
DOFb = [3*node + i for face in faces for node in face for i in range(3)]
DOFi = np.delete(np.arange(modes.shape[0]), DOFb)
K = fem.GetStiffnessMatrix(sparse=False)
M = fem.GetMassMatrix(sparse=False)
eigenValuesFixed = eigh(K[np.ix_(DOFi, DOFi)], M[np.ix_(DOFi, DOFi)], eigvals_only=True)[:nEigenModes]
Check(modes.shape[1] == nEigenModes, 'noStaticModes gives ' + str(modes.shape[1]) + ' modes')
Check(np.max(np.abs(modes[DOFb, :])) == 0, 'the boundary nodes move in the modes of noStaticModes')
Check(np.allclose(fem.eigenValues[:nEigenModes], eigenValuesFixed, rtol=1e-10), 'the eigenvalues of noStaticModes')
for nModes in [0]:
    try:
        fem.ComputeHurtyCraigBamptonModes(faces, nModes, computationMode=HCBstaticModeSelection.noStaticModes)
        Check(False, 'noStaticModes with nEigenModes=' + str(nModes) + ' not refused')
    except ValueError as e:
        exu.Print('refused as expected:', e)
exu.Print('noStaticModes: fixed-boundary eigen frequencies (Hz):', np.sqrt(eigenValuesFixed)/(2*np.pi))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the interfaces of FlexibleIE saved and loaded with the FEMinterface
fem.ComputeHurtyCraigBamptonModes(faces, 2, computationMode=HCBstaticModeSelection.FlexibleIE, interfaceFields=['stretch'])
Check(len(fem.interfaces) == 2, 'FlexibleIE stores ' + str(len(fem.interfaces)) + ' interfaces')
modes = ['NPZ', 'PKL']
try:
    import h5py #optional
    modes.append('HDF5')
except ImportError:
    pass
fileName = OutputFilePath('solution/testFEM', 'hurtyCraigBamptonModesTest')
for mode in modes:
    fem.SaveToFile(fileName, mode=mode)
    fem2 = FEMinterface()
    fem2.LoadFromFile(fileName, mode=mode)
    Check(len(fem2.interfaces) == len(fem.interfaces), mode + ': ' + str(len(fem2.interfaces)) + ' interfaces loaded')
    for (a, b) in zip(fem.interfaces, fem2.interfaces):
        Check(set(a.keys()) == set(b.keys()), mode + ': the keys of a loaded interface')
        for key in a:
            Check(np.array_equal(np.asarray(a[key]), np.asarray(b[key])), mode + ': the loaded interface differs in ' + key)
    Check(np.array_equal(fem.modeBasis['matrix'], fem2.modeBasis['matrix']), mode + ': the loaded modes differ')

#a FEMinterface without interfaces loads one of a file without the key, as written by older versions
data = fem.GetDictionary()
del data['interfaces']
fem3 = FEMinterface()
fem3.SetWithDictionary(data)
Check(fem3.interfaces == [], 'a dictionary without interfaces')

testResult = failed
exu.Print('solution of hurtyCraigBamptonModesTest=', testResult)
exu.sys['testResult'] = testResult
