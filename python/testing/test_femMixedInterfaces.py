#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The code of the Hurty-Craig-Bampton modes of interfaces of different types (_MixedInterfaceModes of
#           exudyn.FEM.CMS), given interfaces of one type, gives the modes of the code of that type: RBE2,
#           PolynomialIE (prescribed nodes), RBE3, FlexibleIE (constraint rows); and the refusals of mixed types.
#
# Usage:    pytest python/testing/test_femMixedInterfaces.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-07
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import pytest

pytest.importorskip('scipy')
import exudyn as exu                                                        # noqa: E402
from exudyn.utilities import MaterialSolidBasic                             # noqa: E402
from exudyn.FEM import FEMmodel, HCBstaticModeSelection                     # noqa: E402
from exudyn.FEM import CMS                                                  # noqa: E402

nEigenModes = 4


@pytest.fixture(scope='module')
def block():
    (L, h) = (1., 0.2)
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[6, 2, 2], elementType='Tet4', transformation=exu.HT(translation=[0, -h/2, -h/2]))
    fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=1000, youngsModulus=1e7, poissonsRatio=0.3))
    faces = [list(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])), list(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]))]
    return (fem, faces)


@pytest.mark.parametrize('kind', ['RBE2', 'RBE3', 'FlexibleIE', 'PolynomialIE'])
def test_MixedCodeOfOneType(block, kind):
    (fem, faces) = block
    fields = ['stretch'] if kind in ('FlexibleIE', 'PolynomialIE') else ()
    interfaces = [fem.GetInterface(face, fem.GetNodeWeightsFromSurfaceAreas(face), fields) for face in faces]
    fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection[kind])
    (reference, referenceValues) = (fem.modeBasis['matrix'], fem.eigenValues)

    nodesPos = np.asarray(fem.nodes['Position'])
    centers = [interface['weights'] @ nodesPos[interface['nodes']] for interface in interfaces]
    (modes, values) = CMS._MixedInterfaceModes(fem.GetStiffnessMatrix(sparse=True), fem.GetMassMatrix(sparse=True),
                                               [HCBstaticModeSelection[kind]]*2, faces,
                                               [interface['weights'] for interface in interfaces], centers, nodesPos,
                                               interfaces, nEigenModes, True, True, CMS._StepTimer(False), 'test')
    assert modes.shape == reference.shape
    #the static modes to rounding; the eigenmodes may differ in their sign, their eigenvalues not
    assert np.max(np.abs(modes[:, :-nEigenModes] - reference[:, :-nEigenModes])) < 1e-12*np.max(np.abs(reference))
    assert np.allclose(values, referenceValues, rtol=1e-12)


def test_MixedTypesRefused(block):
    (fem, faces) = block
    interfaces = [fem.GetInterface(face) for face in faces]
    with pytest.raises(ValueError, match='RBE2, RBE3, FlexibleIE or PolynomialIE'):
        fem.ComputeHurtyCraigBamptonModes([dict(interfaces[0], type='allBoundaryNodes'), interfaces[1]], nEigenModes, computationMode=HCBstaticModeSelection.RBE2)
    with pytest.raises(ValueError, match="'type' of interface 1"):
        fem.ComputeHurtyCraigBamptonModes([interfaces[0], dict(interfaces[1], type='RBE4')], nEigenModes, computationMode=HCBstaticModeSelection.RBE2)
    with pytest.raises(ValueError, match='sparse mode'):
        fem.ComputeHurtyCraigBamptonModes([interfaces[0], dict(interfaces[1], type='RBE3')], nEigenModes,
                                          useSparseSolver=False, computationMode=HCBstaticModeSelection.RBE2)
    #a node of a rigid interface in another interface
    shared = dict(fem.GetInterface(faces[1] + faces[0][:1]), type='RBE3')
    with pytest.raises(ValueError, match='may not be in another interface'):
        fem.ComputeHurtyCraigBamptonModes([interfaces[0], shared], nEigenModes, computationMode=HCBstaticModeSelection.RBE2)
