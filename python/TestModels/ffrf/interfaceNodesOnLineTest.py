#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Interfaces whose nodes do not determine a rotation: the nodes of an interface on a line - an edge of the end
#           face of a block, or its diagonal - or a single node. ComputeHurtyCraigBamptonModes with RBE2 and RBE3 and
#           MarkerSuperElementRigid at Assemble raise an error that names the interface and says why; before, RBE2 gave
#           a zero or a dependent static mode without a message and RBE3 a singular factorization. The first interface
#           of RBE2 without its rigid motion only holds its nodes and may lie on a line: a block hinged on an edge of
#           its first face. The result is the number of errors raised as expected plus the first eigenfrequency of the
#           hinged block in kHz.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

(L, h) = (1., 0.2)
fem = FEMmodel()
fem.CreateBlockMesh(size=[L, h, h], divisions=[5, 2, 2], elementType='Tet4', transformation=exu.HT(translation=[0, -h/2, -h/2]))
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3))
p = fem.nodes['Position']
def Nodes(condition):
    return [i for i in range(len(p)) if condition(p[i])]
clamp = Nodes(lambda x: abs(x[0]) < 1e-9)
end = Nodes(lambda x: abs(x[0] - L) < 1e-9)
lines = {'an edge': [i for i in end if abs(p[i, 1] + h/2) < 1e-9],
         'the diagonal': [i for i in end if abs(p[i, 1] - p[i, 2]) < 1e-9],
         'one node': end[:1]}

errors = 0
for (name, nodes) in lines.items():
    for mode in [HCBstaticModeSelection.RBE2, HCBstaticModeSelection.RBE3]:
        try:
            fem.ComputeHurtyCraigBamptonModes(interfaces=[clamp, nodes], nEigenModes=4, computationMode=mode)
            exu.Print('ERROR:', mode.name, 'accepted the interface on', name)
        except ValueError as error:
            exu.Print(mode.name + ', ' + name + ':', str(error)[:120], '...')
            errors += int('interface 1' in str(error))

    #the marker on the same nodes, on a body with a regular end face
    fem.ComputeHurtyCraigBamptonModes(interfaces=[clamp, end], nEigenModes=4, computationMode=HCBstaticModeSelection.RBE3)
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oBody = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0])['oFFRFreducedOrder']
    mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=nodes, weightingFactors=[1/len(nodes)]*len(nodes),
                                          rotationMode=exu.MarkerRotationMode.Alternative))
    try:
        mbs.Assemble()
        exu.Print('ERROR: MarkerSuperElementRigid accepted the nodes on', name)
    except exu.ModelError as error:
        exu.Print('MarkerSuperElementRigid, ' + name + ':', str(error).split('MarkerSuperElementRigid:')[-1][:100], '...')
        errors += 1

#the block hinged on an edge of its first face: the first interface of RBE2 without its rigid motion holds its nodes
hinge = [i for i in clamp if abs(p[i, 1] + h/2) < 1e-9]
fem.ComputeHurtyCraigBamptonModes(interfaces=[hinge, end], nEigenModes=6, computationMode=HCBstaticModeSelection.RBE2)
frequencies = np.sort(fem.GetEigenFrequenciesHz())
exu.Print('the block hinged on an edge: modes', fem.modeBasis['matrix'].shape[1], ', first eigenfrequencies (Hz):', np.round(frequencies[:3], 4))

testResult = errors + frequencies[0]/1000
exu.Print('solution of interfaceNodesOnLineTest=', testResult)
exu.sys['testResult'] = testResult
