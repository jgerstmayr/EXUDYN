#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  NGsolve as the backend of the FEMmodel functions: ComputeEigenmodes, ComputeHurtyCraigBamptonModes and
#           ComputePostProcessingModes with backend='native' and backend='ngsolve' on the same mesh. The eigenmodes
#           and the Hurty-Craig-Bampton modes (an RBE2 and an RBE3 interface) of a block mesh of FEMmodel, whose matrices
#           come from ComputeMassAndStiffnessMatrices, agree to the accuracy of the eigensolver; on a mesh of two
#           materials imported from NGsolve, the stress modes of NGsolve agree with those of the C++ code away from
#           the interface of the materials, where NGsolve averages over the elements of both and the C++ code over those
#           of the first material, the
#           eigenfrequencies of the matrices of NGsolve with those of ComputeMassAndStiffnessMatrices on the same
#           elements, and the deprecated ...NGsolve functions still give the results of the backend, each use counted
#           in exu.diagnostics.deprecation. A wrong backend and a mesh that
#           NGsolve did not make raise a ValueError. The result is the sum of the first four elastic eigenfrequencies
#           of the block mesh in kHz plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

#uses deprecated names on purpose: it tests that the deprecated ...NGsolve functions still work
import exudyn as exu
from exudyn.itemInterface import MaterialSolidBasic
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
import numpy as np
import ngsolve as ngs
import netgen.occ as occ

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('NGsolveBackendTest: FAILED: ' + message)
        failed += 1

def Raises(function, message):
    try:
        function()
    except ValueError:
        return
    Check(False, message + ' raises no ValueError')

def RelativeDifference(A, B):
    """the largest difference of the columns of A and B relative to the largest entry of B, each column of A with the
    sign of B (an eigenvector may change its sign)"""
    A = np.asarray(A)
    B = np.asarray(B)
    if A.ndim == 2:
        A = A*np.sign(np.sum(A*B, axis=0))
    return np.max(np.abs(A - B))/np.max(np.abs(B))

steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
aluminium = MaterialSolidBasic(density=2700, youngsModulus=7e10, poissonsRatio=0.33)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a block mesh of FEMmodel: the same computation with the factorization of scipy and of NGsolve
fem = FEMmodel()
fem.CreateBlockMesh(size=[1, 0.1, 0.1], divisions=[8, 1, 1], elementType='Tet10')
fem.ComputeMassAndStiffnessMatrices(material=steel)

results = {}
for backend in ['native', 'ngsolve']:
    fem.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, backend=backend)
    results[backend] = [fem.GetEigenFrequenciesHz(), fem.modeBasis['matrix']]
frequencies = results['native'][0]
exu.Print('free-free eigenfrequencies (Hz):', frequencies)
Check(RelativeDifference(results['ngsolve'][0], frequencies) < 1e-10, 'the free-free eigenfrequencies of both backends')
Check(RelativeDifference(results['ngsolve'][1], results['native'][1]) < 1e-6, 'the free-free eigenmodes of both backends')

left = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
right = fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])
interfaces = [fem.GetInterface(left), fem.GetInterface(right)]
interfaces[0]['type'] = 'RBE2'
interfaces[1]['type'] = 'RBE3'
for backend in ['native', 'ngsolve']:
    fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes=4, backend=backend, computationMode=HCBstaticModeSelection.RBE2)
    results[backend] = [fem.GetEigenFrequenciesHz(), fem.modeBasis['matrix']]
exu.Print('eigenfrequencies of the Hurty-Craig-Bampton modes (Hz):', results['native'][0])
Check(RelativeDifference(results['ngsolve'][0], results['native'][0]) < 1e-12, 'the HCB eigenfrequencies of both backends')
Check(RelativeDifference(results['ngsolve'][1], results['native'][1]) < 1e-10, 'the HCB modes of both backends')

Raises(lambda: fem.ComputeEigenmodes(4, backend='scipy'), "backend='scipy'")
Raises(lambda: fem.ComputePostProcessingModes(material=steel, backend='ngsolve'), 'the stress modes of NGsolve on a block mesh')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#a mesh of NGsolve with two materials: the stress modes and the matrices of both
box0 = occ.Box(occ.Pnt(0, 0, 0), occ.Pnt(1, 0.2, 0.1))
box0.mat('steel')
box1 = occ.Box(occ.Pnt(1, 0, 0), occ.Pnt(1.6, 0.2, 0.1))
box1.mat('aluminium')
mesh = ngs.Mesh(occ.OCCGeometry(occ.Glue([box0, box1])).GenerateMesh(maxh=0.2))

femNG = FEMmodel()
[bfM, bfK, fes] = femNG.ImportMeshFromNGsolve(mesh, material={'steel': steel, 'aluminium': aluminium}, meshOrder=2)
femNG.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6, backend='ngsolve')
frequenciesNG = femNG.GetEigenFrequenciesHz()
modes = femNG.modeBasis['matrix']
exu.Print('eigenfrequencies of the NGsolve mesh (Hz):', frequenciesNG)

#the materials of ImportMeshFromNGsolve are stored per element set and serve both backends
stress = {}
for backend in ['native', 'ngsolve']:
    femNG.ComputePostProcessingModes(outputVariableType=exu.OutputVariableType.StressLocal, backend=backend)
    stress[backend] = femNG.postProcessingModes['matrix']
interface = np.abs(femNG.GetNodePositionsAsArray()[:, 0] - 1) < 1e-10 #NGsolve averages over both materials there
Check(np.sum(interface) > 0 and RelativeDifference(stress['ngsolve'][~interface], stress['native'][~interface]) < 1e-12,
      'the stress modes of both backends away from the interface')

#the deprecated ...NGsolve functions: the backend, each use counted
def Uses(name):
    return exu.diagnostics.deprecation.counts.get('library.FEMmodel.' + name, 0)
deprecatedNames = ['ComputeEigenmodesNGsolve', 'ComputeHurtyCraigBamptonModesNGsolve', 'ComputePostProcessingModesNGsolve']
used = [Uses(name) for name in deprecatedNames]
facesNG = [femNG.GetNodesInPlane([0, 0, 0], [1, 0, 0]), femNG.GetNodesInPlane([1.6, 0, 0], [1, 0, 0])]
femNG.ComputeHurtyCraigBamptonModes(facesNG, nEigenModes=2, backend='ngsolve', computationMode=HCBstaticModeSelection.RBE2)
modesHCB = femNG.modeBasis['matrix']
femNG.ComputeHurtyCraigBamptonModesNGsolve(bfM, bfK, facesNG, nEigenModes=2)
Check(RelativeDifference(femNG.modeBasis['matrix'], modesHCB) < 1e-11, 'ComputeHurtyCraigBamptonModesNGsolve is the backend')
femNG.ComputeEigenmodesNGsolve(bfM, bfK, nEigenModes=4, excludeRigidBodyModes=6)
Check(RelativeDifference(femNG.GetEigenFrequenciesHz(), frequenciesNG) < 1e-11, 'ComputeEigenmodesNGsolve is the backend')
femNG.ComputePostProcessingModesNGsolve(fes, material={'steel': steel, 'aluminium': aluminium})
Check(RelativeDifference(femNG.postProcessingModes['matrix'], stress['ngsolve']) < 1e-11, 'ComputePostProcessingModesNGsolve is the backend')
Check([Uses(name) for name in deprecatedNames] == [n + 1 for n in used], 'each use of the ...NGsolve functions is counted')

#the same elements with the matrices of ComputeMassAndStiffnessMatrices, from the materials stored by the import
femKernel = FEMmodel()
femKernel.SetWithDictionary(femNG.GetDictionary())
femKernel.ComputeMassAndStiffnessMatrices()
femKernel.ComputeEigenmodes(nEigenModes=4, excludeRigidBodyModes=6)
Check(RelativeDifference(femKernel.GetEigenFrequenciesHz(), frequenciesNG) < 1e-8,
      'the eigenfrequencies of the matrices of NGsolve and of ComputeMassAndStiffnessMatrices')
femKernel.modeBasis = {'matrix': modes, 'type': 'NormalModes'}
Raises(lambda: femKernel.ComputePostProcessingModes(backend='ngsolve'), 'the stress modes of NGsolve on a loaded mesh')

exu.Print('failed checks:', failed)
u = 1e-3*sum(frequencies) + failed #kHz
exu.Print('solution of NGsolveBackendTest=', u)
exu.sys['testResult'] = u
