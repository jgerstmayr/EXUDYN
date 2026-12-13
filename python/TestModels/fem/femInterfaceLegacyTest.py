#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The deprecated exudyn.FEM.FEMinterface, the subclass of FEMmodel with the earlier names and arguments,
#           gives the results of FEMmodel until it is removed (2031): ComputeEigenmodes with nModes, the Hurty-Craig-
#           Bampton modes with boundaryNodesList and boundaryNodesWeights (RBE2, RBE3, FlexibleIE with interfaceFields)
#           and verboseMode, ComputeEigenModesWithBoundaryNodes, GetNodesInCube, the internal functions of the
#           earlier interface; a file saved by FEMinterface loads into FEMmodel, and mbs.CreateFFRFReducedOrderObject
#           takes a FEMinterface. FEMinterface() warns once per session and counts each use in
#           exu.diagnostics.deprecation. The deprecated argument excludeRigidBodyMotion of
#           FEMmodel.ComputeHurtyCraigBamptonModes gives the frames firstInterface (True) and none (False), contradicts
#           another frame with a ValueError, and each use is counted. The deprecated KirchhoffMaterial gives the stress
#           modes of the MaterialSolidBasic of its values, and each KirchhoffMaterial() is counted. The result is the sum of the eigenfrequencies of the reduced body plus the
#           number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: it tests that the deprecated FEMinterface still works
import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, FEMinterface, HCBstaticModeSelection, HCBframe, ObjectFFRFreducedOrderInterface, KirchhoffMaterial
from exudyn.basicUtilities import OutputFilePath
import numpy as np
import warnings

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femInterfaceLegacyTest: FAILED: ' + message)
        failed += 1

def Same(a, b, tolerance=1e-12):
    """the same arrays, to rounding relative to their size"""
    (a, b) = (np.asarray(a, dtype=float), np.asarray(b, dtype=float))
    return a.shape == b.shape and np.max(np.abs(a - b), initial=0) <= tolerance*max(1., np.max(np.abs(a), initial=0))

def Uses():
    return exu.diagnostics.deprecation.counts.get('library.FEM.legacy.FEMinterface', 0)

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the warning: once per session, every use counted
deprecations = exu.special.deprecations
warnOnceStored = deprecations.warnOnce
deprecations.warnOnce = True
deprecations.Reset()
used = Uses()
with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter('always')
    old = FEMinterface()
    oldB = FEMinterface()
    new = FEMmodel()
caught = [entry for entry in caught if issubclass(entry.category, DeprecationWarning)]
deprecations.warnOnce = warnOnceStored
Check(len(caught) == 1 and 'use FEMmodel' in str(caught[0].message), 'FEMinterface() warns once: ' + str([str(c.message) for c in caught]))
Check(Uses() == used + 2, 'every FEMinterface() is counted')
Check(isinstance(old, FEMmodel), 'a FEMinterface is a FEMmodel')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the same mesh and matrices in both
(L, h) = (1., 0.2)
material = MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3)
for fem in [old, oldB, new]:
    fem.CreateBlockMesh(size=[L, h, h], divisions=[6, 2, 2], elementType='Tet4', transformation=exu.HT(translation=[0, -h/2, -h/2]))
    fem.ComputeMassAndStiffnessMatrices(material)
faces = [list(new.GetNodesInPlane([0, 0, 0], [1, 0, 0])), list(new.GetNodesInPlane([L, 0, 0], [1, 0, 0]))]
weights = [new.GetNodeWeightsFromSurfaceAreas(face) for face in faces]

#ComputeEigenmodes with nModes
old.ComputeEigenmodes(nModes=4, excludeRigidBodyModes=6)
new.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6)
Check(Same(old.eigenValues, new.eigenValues, 1e-10), 'ComputeEigenmodes(nModes)')

#the Hurty-Craig-Bampton modes with boundaryNodesList and boundaryNodesWeights, verboseMode and timerTreshold
for mode in [HCBstaticModeSelection.RBE2, HCBstaticModeSelection.RBE3]:
    old.ComputeHurtyCraigBamptonModes(boundaryNodesList=faces, nEigenModes=2, computationMode=mode,
                                      boundaryNodesWeights=weights, verboseMode=False, timerTreshold=100000)
    new.ComputeHurtyCraigBamptonModes(interfaces=[new.GetInterface(n, w) for (n, w) in zip(faces, weights)],
                                      nEigenModes=2, computationMode=mode)
    Check(Same(old.modeBasis['matrix'], new.modeBasis['matrix'], 1e-8), 'the HCB modes of ' + mode.name)
    Check(Same(old.eigenValues, new.eigenValues, 1e-10), 'the HCB eigenvalues of ' + mode.name)
#node lists without weights are weighted equally
old.ComputeHurtyCraigBamptonModes(faces, 2)
new.ComputeHurtyCraigBamptonModes(faces, 2, computationMode=HCBstaticModeSelection.RBE2)
Check(Same(old.modeBasis['matrix'], new.modeBasis['matrix'], 1e-8), 'the HCB modes of node lists')
#FlexibleIE with the fields of interfaceFields
old.ComputeHurtyCraigBamptonModes(faces, 2, computationMode=HCBstaticModeSelection.FlexibleIE,
                                  boundaryNodesWeights=weights, interfaceFields=['stretch'])
new.ComputeHurtyCraigBamptonModes([new.GetInterface(n, w, ['stretch']) for (n, w) in zip(faces, weights)], 2,
                                  computationMode=HCBstaticModeSelection.FlexibleIE)
Check(Same(old.modeBasis['matrix'], new.modeBasis['matrix'], 1e-8), 'the HCB modes of FlexibleIE')
Check(len(old.interfaces) == 2 and Same(old.interfaces[1]['projector'], new.interfaces[1]['projector']),
      'the interfaces of FlexibleIE')

#ComputeEigenModesWithBoundaryNodes, GetNodesInCube
old.ComputeEigenModesWithBoundaryNodes(faces[0], 3, useSparseSolver=False)
new.ComputeEigenmodesWithBoundaryNodes(faces[0], 3, useSparseSolver=False)
Check(Same(old.eigenValues, new.eigenValues, 1e-10), 'ComputeEigenModesWithBoundaryNodes')
Check(list(old.GetNodesInCube([-0.1, -1, -1], [0.1, 1, 1])) == list(new.GetNodesInBox([-0.1, -1, -1], [0.1, 1, 1])),
      'GetNodesInCube')
#the internal functions of the earlier interface
old.ConvertElementsLists2Numpy()
old.ConvertSurfaceLists2Numpy()
Check(old.NumpyArray2ListOfLists(np.eye(2)) == [[1., 0.], [0., 1.]], 'NumpyArray2ListOfLists')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the deprecated argument excludeRigidBodyMotion of FEMmodel: the frames firstInterface and none, each use counted
def ExcludeRigidBodyMotionUses():
    return exu.diagnostics.deprecation.counts.get('library.FEMmodel.ComputeHurtyCraigBamptonModes.excludeRigidBodyMotion', 0)
used = ExcludeRigidBodyMotionUses()
for (exclude, frame) in [(True, HCBframe.firstInterface), (False, HCBframe.none)]:
    new.ComputeHurtyCraigBamptonModes(faces, 2, frame=frame, computationMode=HCBstaticModeSelection.RBE2)
    modes = new.modeBasis['matrix']
    new.ComputeHurtyCraigBamptonModes(faces, 2, excludeRigidBodyMotion=exclude, computationMode=HCBstaticModeSelection.RBE2)
    Check(np.array_equal(new.modeBasis['matrix'], modes), 'excludeRigidBodyMotion=' + str(exclude) + ' is the frame ' + frame.name)
try:
    new.ComputeHurtyCraigBamptonModes(faces, 2, excludeRigidBodyMotion=False, frame=HCBframe.meanAxis, computationMode=HCBstaticModeSelection.RBE2)
    Check(False, 'excludeRigidBodyMotion=False and frame meanAxis refused')
except ValueError as e:
    exu.Print('femInterfaceLegacyTest: refused as expected:', str(e)[:90] + '...')
Check(ExcludeRigidBodyMotionUses() == used + 3, 'each use of excludeRigidBodyMotion is counted')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the deprecated KirchhoffMaterial: the stress modes of the MaterialSolidBasic of its values, each use counted
def KirchhoffMaterialUses():
    return exu.diagnostics.deprecation.counts.get('library.FEM.ngsolveInterface.KirchhoffMaterial', 0)
used = KirchhoffMaterialUses()
new.ComputePostProcessingModes(material=material)
stressModes = new.postProcessingModes['matrix']
new.ComputePostProcessingModes(material=KirchhoffMaterial(youngsModulus=1e7, poissonsRatio=0.3, density=1000))
Check(np.array_equal(new.postProcessingModes['matrix'], stressModes), 'a KirchhoffMaterial is the MaterialSolidBasic of its values')
Check(KirchhoffMaterialUses() == used + 1, 'KirchhoffMaterial() is counted')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a file of FEMinterface loads into FEMmodel
old.ComputeHurtyCraigBamptonModes(boundaryNodesList=faces[:1], nEigenModes=4, boundaryNodesWeights=weights[:1])
fileName = OutputFilePath('solution/testFEM', 'femInterfaceLegacyTest')
old.SaveToFile(fileName)
loaded = FEMmodel()
loaded.LoadFromFile(fileName)
Check(Same(loaded.modeBasis['matrix'], old.modeBasis['matrix'], 0) and Same(loaded.massMatrix.toarray(), old.massMatrix.toarray(), 0),
      'the file of FEMinterface loaded into FEMmodel')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#mbs.CreateFFRFReducedOrderObject and ObjectFFRFreducedOrderInterface take a FEMinterface
SC = exu.SystemContainer()
mbs = SC.AddSystem()
body = mbs.CreateFFRFReducedOrderObject(name='legacy', femInterface=old, gravity=[0, -9.81, 0])
body2 = ObjectFFRFreducedOrderInterface(old).AddObjectFFRFreducedOrder(mbs, positionRef=[0, 1, 0])
Check(body['FFRFReducedOrderObjectDict']['oFFRFreducedOrder'] != body2['oFFRFreducedOrder'], 'two reduced bodies of a FEMinterface')

frequencies = old.GetEigenFrequenciesHz()
exu.Print('femInterfaceLegacyTest: eigenfrequencies (Hz):', np.round(frequencies, 4), ', failed checks:', failed)
u = np.sum(frequencies) + failed
exu.Print('solution of femInterfaceLegacyTest=', u)
exu.sys['testResult'] = u
