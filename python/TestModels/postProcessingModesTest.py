#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.ComputePostProcessingModes and exudyn.cUtilities.SolidMeshNodalOutputs, the stress and strain modes
#           of a reduced body from the element formulas of ObjectSolidFEM in C++, on a block of Tet4 and of Tet10:
#           (1) a uniform stretch gives the exact strain and stress at every node; (2) the stress modes of the
#           eigenmodes are the StressLocal of an ObjectSolidFEM (linearKinematics) in the state of each mode, and the
#           strain modes the StrainLocal; (3) the material per element set (SetMaterial, material=None) gives at a
#           node inside a set the stress of the ObjectSolidFEM of that set; (4) the same bits on 1 thread and on all, and with the elements negatively oriented (as NETGEN stores them);
#           a KirchhoffMaterial gives the stresses of the MaterialSolidBasic of its values.
#           The result is 1e-3 times the largest stress of the first mode over its eigenvalue and the number of failed
#           checks.
#
# Author:   Johannes Gerstmayr
# Date:     2026-12-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, KirchhoffMaterial
from exudyn.FEM.nonlinear import CreateSolidFEM
import exudyn.cUtilities as cu
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('postProcessingModesTest: FAILED: ' + message)
        failed += 1

(L, h) = (1., 0.2)
(E, nu) = (2e7, 0.3)
steel = MaterialSolidBasic(density=7800, youngsModulus=E, poissonsRatio=nu)
aluminium = MaterialSolidBasic(density=2700, youngsModulus=E/3, poissonsRatio=0.33)
(SL, ST) = (exu.OutputVariableType.StrainLocal, exu.OutputVariableType.StressLocal)
nModes = 4
result = 0.

for meshOrder in [1, 2]:
    name = 'Tet4' if meshOrder == 1 else 'Tet10'
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[6, 2, 2], elementType=('Tet4' if meshOrder == 1 else 'Tet10'), transformation=exu.HT(translation=[0, -h/2, -h/2]))
    fem.ComputeMassAndStiffnessMatrices(steel)
    positions = fem.GetNodePositionsAsArray()
    elements = fem.GetSolidElements()
    n = len(positions)

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(1) a uniform stretch eps along x: the strain [eps, 0, ...], the stress C eps, at every node
    eps = 1e-3
    stretch = np.zeros(3*n)
    stretch[0::3] = eps*positions[:, 0]
    strains = cu.SolidMeshNodalOutputs(positions, elements, stretch, None, SL)
    stresses = cu.SolidMeshNodalOutputs(positions, elements, stretch, steel, ST)
    lam = E*nu/((1 + nu)*(1 - 2*nu))
    mu = E/(2*(1 + nu))
    Check(np.allclose(strains, [eps, 0, 0, 0, 0, 0], atol=1e-15), name + ': the strains of a uniform stretch')
    Check(np.allclose(stresses, [(lam + 2*mu)*eps, lam*eps, lam*eps, 0, 0, 0], rtol=1e-12, atol=1e-9*E*eps),
          name + ': the stresses of a uniform stretch')

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(2) the modes against an ObjectSolidFEM in the state of each mode
    fem.ComputeEigenmodes(nModes, excludeRigidBodyModes=6)
    modes = fem.modeBasis['matrix']
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    [oSolid, nodeNumbers] = CreateSolidFEM(mbs, fem, steel, linearKinematics=True)
    mbs.Assemble()
    ODE2 = np.array([mbs.GetNodeODE2Index(node) + i for node in nodeNumbers for i in range(3)])
    for (variableType, material) in [(ST, None), (SL, None)]:
        fem.ComputePostProcessingModes(material=material, outputVariableType=variableType) #None: the stored material
        matrix = fem.postProcessingModes['matrix']
        maxError = 0.
        for j in range(nModes):
            q = np.zeros(mbs.systemData.ODE2Size())
            q[ODE2] = modes[:, j]
            mbs.systemData.SetODE2Coordinates(q, configuration=exu.ConfigurationType.Current)
            reference = np.array([mbs.GetObjectOutputSuperElement(oSolid, variableType=variableType, meshNodeNumber=k) for k in range(n)])
            maxError = max(maxError, np.max(np.abs(matrix[:, 6*j:6*j + 6] - reference))/np.max(np.abs(reference)))
        Check(maxError < 1e-13, name + ': ' + str(variableType) + ' of the modes against ObjectSolidFEM, relative error ' + str(maxError))
    if meshOrder == 2:
        fem.ComputePostProcessingModes()
        firstMode = fem.postProcessingModes['matrix'][:, 0:6]
        result += 1e-3*np.max(np.abs(firstMode))/fem.eigenValues[0]

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(3) a material per element set: at a node inside a set, the stress of the ObjectSolidFEM of the set
    centers = positions[elements[:, 0:4]].mean(axis=1)
    fem.AddElementSet('steel', np.nonzero(centers[:, 0] < L/2)[0])
    fem.AddElementSet('aluminium', np.nonzero(centers[:, 0] >= L/2)[0])
    fem.SetMaterial(steel, 'steel')
    fem.SetMaterial(aluminium, 'aluminium')
    fem.ComputePostProcessingModes(material=None, outputVariableType=ST)
    matrix = fem.postProcessingModes['matrix']
    mbs.Reset()
    objects = {}
    nodeNumbers = None
    for setName in ['steel', 'aluminium']:
        [objects[setName], nodeNumbers] = CreateSolidFEM(mbs, fem, None, elementSet=setName, nodeNumbers=nodeNumbers, linearKinematics=True)
    mbs.Assemble()
    ODE2 = np.array([mbs.GetNodeODE2Index(node) + i for node in nodeNumbers for i in range(3)])
    q = np.zeros(mbs.systemData.ODE2Size())
    q[ODE2] = modes[:, 0]
    mbs.systemData.SetODE2Coordinates(q, configuration=exu.ConfigurationType.Current)
    maxError = 0.
    checked = 0
    for setName in ['steel', 'aluminium']:
        setElements = elements[fem.GetElementSet(setName)]
        used = np.unique(setElements)
        inner = [node for node in used if not np.any(np.isin(node, elements[fem.GetElementSet('aluminium' if setName == 'steel' else 'steel')]))]
        local = {int(node): k for (k, node) in enumerate(used)} #the mesh node numbers of the object, in its order
        for node in inner:
            reference = mbs.GetObjectOutputSuperElement(objects[setName], variableType=ST, meshNodeNumber=local[int(node)])
            maxError = max(maxError, np.max(np.abs(matrix[node, 0:6] - reference))/np.max(np.abs(matrix[:, 0:6])))
            checked += 1
    Check(checked > 0 and maxError < 1e-13, name + ': the stresses of the materials per element set at ' + str(checked)
          + ' inner nodes, relative error ' + str(maxError))

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #(4) the threads, and a KirchhoffMaterial
    one = cu.SolidMeshNodalOutputs(positions, elements, modes, steel, ST, numberOfThreads=1)
    Check(np.array_equal(one, cu.SolidMeshNodalOutputs(positions, elements, modes, steel, ST, numberOfThreads=0)),
          name + ': the same bits on 1 thread and on all')
    fem.ComputePostProcessingModes(material=KirchhoffMaterial(E, nu, 7800), outputVariableType=ST)
    Check(np.array_equal(fem.postProcessingModes['matrix'], one), name + ': a KirchhoffMaterial as its MaterialSolidBasic')
    kind = 'Tet4' if meshOrder == 1 else 'Tet10'
    order = [0, 2, 1, 3] if meshOrder == 1 else [0, 2, 1, 3, 6, 5, 4, 7, 9, 8] #corners 1 and 2 swapped: negatively oriented
    fem.elements[0][kind] = np.array(fem.elements[0][kind])[:, order]
    fem.ComputePostProcessingModes(material=steel, outputVariableType=ST)
    Check(np.array_equal(fem.postProcessingModes['matrix'], one), name + ': the elements negatively oriented, as NETGEN stores them')
    for (arguments, error) in [((positions, elements[:, 0:3], modes), ValueError), ((positions, elements, modes[1:]), ValueError),
                               ((positions, elements + n, modes), IndexError)]:
        try:
            cu.SolidMeshNodalOutputs(*arguments, steel, ST)
            Check(False, name + ': wrong arguments not refused')
        except error:
            pass

exu.Print('postProcessingModesTest: largest stress of the first mode over its eigenvalue =', result, ', failed checks:', failed)
u = result + failed
exu.Print('solution of postProcessingModesTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-10 #the eigenmodes of ARPACK, whose last digits differ between compilers
