#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.TieSurfaces: two blocks of CreateBlockMesh (Tet4, Tet10 in (1)), merged without joining their nodes
#           and tied at their common face; (1) matching faces: the eigenmodes of the free body, with boundary nodes,
#           the Hurty-Craig-Bampton modes of RBE2 and RBE3 interfaces and the static response against the block meshed
#           at once; (2) non-matching faces, the second block twice as fine: six rigid body modes, the eigenfrequencies
#           between those of the coarse and of the fine block (the spaces are nested), the modes fulfill the ties;
#           (3) the ties saved and loaded; (4) the errors: the dense solver, a slave node off the master faces, Merge
#           after a tie. The result is the sum of the first four elastic eigenfrequencies of the tied non-matching
#           blocks (in kHz) and the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-08
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
from exudyn.basicUtilities import OutputFilePath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('tieSurfacesTest: FAILED: ' + message)
        failed += 1

steel = MaterialSolidBasic(density=7800, youngsModulus=2.1e11, poissonsRatio=0.3)
def Block(x0, length, divisions, meshOrder=1):
    """a block [x0, x0+length] x [0,1] x [0,1] with its matrices"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[length, 1, 1], divisions=divisions, transformation=exu.HT(translation=[x0, 0, 0]), elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    fem.ComputeMassAndStiffnessMatrices(steel)
    return fem

def Tied(divisions, meshOrder=1):
    """the block of 2 x 1 x 1 cells at x=0..2 and a block at x=2..4, their nodes separate, the second tied to the first"""
    fem = Block(0, 2, [2, 1, 1], meshOrder)
    fem.Merge(Block(2, 2, divisions, meshOrder))
    faces = fem.GetSolidElementFaces(fem.GetNodesInPlane([2, 0, 0], [1, 0, 0]))
    fem.AddSurfaceSet('master', faces[faces[:, 0] < 12]) #the 12 elements of the first block
    fem.AddSurfaceSet('slave', faces[faces[:, 0] >= 12])
    fem.TieSurfaces('slave', 'master', tolerance=1e-8)
    return fem

def Faces(fem):
    """the interfaces at the ends x=0 and x=4, with the weights of their areas"""
    ends = [fem.GetNodesInPlane([x, 0, 0], [1, 0, 0]) for x in [0, 4]]
    return [fem.GetInterface(nodes, fem.GetNodeWeightsFromSurfaceAreas(nodes)) for nodes in ends]

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) matching faces against the block meshed at once
whole = Block(0, 4, [4, 1, 1])
tied = Tied([2, 1, 1])
Check(len(tied.ties) == 1 and len(tied.ties[0]['slaveNodes']) == 4, 'the 4 slave nodes of the matching face')
for (name, Compute) in [('ComputeEigenmodes', lambda fem: fem.ComputeEigenmodes(6, excludeRigidBodyModes=6)),
                        ('ComputeEigenmodesWithBoundaryNodes',
                         lambda fem: fem.ComputeEigenmodesWithBoundaryNodes(fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]), 6)),
                        ('RBE2', lambda fem: fem.ComputeHurtyCraigBamptonModes(Faces(fem), 4, computationMode=HCBstaticModeSelection.RBE2)),
                        ('RBE3', lambda fem: fem.ComputeHurtyCraigBamptonModes(Faces(fem), 4, computationMode=HCBstaticModeSelection.RBE3))]:
    values = []
    for fem in [whole, tied]:
        Compute(fem)
        values.append(np.array(fem.eigenValues))
    Check(len(values[1]) == len(values[0]) and np.allclose(values[0], values[1], rtol=1e-8), name + ' of the matching tie')

forces = []
for fem in [whole, tied]:
    f = np.zeros(fem.NumberOfCoordinates())
    f[3*np.array(fem.GetNodesInPlane([4, 0, 0], [1, 0, 0])) + 1] = 1e6 #in y at the end
    tip = fem.GetNodeAtPoint([4, 1, 1])
    fem.ComputeHurtyCraigBamptonModes(Faces(fem), 4, computationMode=HCBstaticModeSelection.RBE2)
    response = fem.CheckStaticResponse(f, fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]))
    forces.append((response['full'][3*tip + 1], response['reduced'][3*tip + 1])) #the error norms differ by the slave nodes
exu.Print("tieSurfacesTest: tip deflection, full and by the modes, whole and tied:", forces)
Check(abs(forces[1][0]/forces[0][0] - 1) < 1e-8 and abs(forces[1][1]/forces[0][1] - 1) < 1e-8,
      'CheckStaticResponse of the matching tie: the full and the reduced solution')

values = [] #Tet10: the quadratic shape functions of the master faces
for fem in [Block(0, 4, [4, 1, 1], 2), Tied([2, 1, 1], 2)]:
    fem.ComputeEigenmodes(4, excludeRigidBodyModes=6)
    values.append(fem.eigenValues)
Check(np.allclose(values[0], values[1], rtol=1e-8), 'ComputeEigenmodes of the matching tie of Tet10')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) non-matching faces: the second block twice as fine
fine = Block(0, 4, [8, 2, 2])
fem = Tied([4, 2, 2])
Check(len(fem.ties[0]['slaveNodes']) == 9, 'the 9 slave nodes of the fine face')
fem.ComputeEigenmodes(8)
Check(np.all(fem.eigenValues[:6] < 1e-6*fem.eigenValues[6]), 'six rigid body modes of the tied blocks')
frequencies = []
for mesh in [whole, fem, fine]:
    mesh.ComputeEigenmodes(4, excludeRigidBodyModes=6)
    frequencies.append(mesh.GetEigenFrequenciesHz())
exu.Print('tieSurfacesTest: eigenfrequencies (Hz) coarse, tied, fine:', np.round(frequencies, 3))
Check(np.all(frequencies[2] < frequencies[1]) and np.all(frequencies[1] < frequencies[0]),
      'the eigenfrequencies of the tie between those of the coarse and the fine block')
C = fem._TieConstraintMatrix()
modes = fem.modeBasis['matrix']
Check(np.max(np.abs(C @ modes)) < 1e-12*np.max(np.abs(modes)), 'the eigenmodes fulfill the ties')
fem.ComputeHurtyCraigBamptonModes(Faces(fem), 4, computationMode=HCBstaticModeSelection.RBE2)
modes = fem.modeBasis['matrix']
Check(np.max(np.abs(C @ modes)) < 1e-12*np.max(np.abs(modes)), 'the Hurty-Craig-Bampton modes fulfill the ties')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the ties saved and loaded
fileName = OutputFilePath('solution/testFEM', 'tieSurfacesTest')
fem.SaveToFile(fileName)
loaded = FEMmodel()
loaded.LoadFromFile(fileName)
Check(len(loaded.ties) == 1 and all(np.array_equal(np.asarray(fem.ties[0][key]), np.asarray(loaded.ties[0][key]))
                                    for key in ['slaveNodes', 'masterNodes', 'weights']), 'the loaded ties')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the errors
def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False
Check(Raises(lambda: fem.ComputeEigenmodes(4, excludeRigidBodyModes=6, useSparseSolver=False)), 'the dense solver with ties')
Check(Raises(lambda: fem.Merge(Block(4, 1, [1, 1, 1]))), 'Merge after a tie')
apart = Block(0, 2, [2, 1, 1])
apart.Merge(Block(2.1, 2, [2, 1, 1])) #a gap of 0.1
faces = apart.GetSolidElementFaces(apart.GetNodesInPlane([2, 0, 0], [1, 0, 0]))
apart.AddSurfaceSet('master', faces)
apart.AddSurfaceSet('slave', apart.GetSolidElementFaces(apart.GetNodesInPlane([2.1, 0, 0], [1, 0, 0])))
Check(Raises(lambda: apart.TieSurfaces('slave', 'master', tolerance=0.01)), 'a slave node off the master faces')

u = 1e-3*np.sum(frequencies[1]) + failed
exu.Print('solution of tieSurfacesTest=', u)
exu.sys['testResult'] = u
exu.sys['testTolerance'] = 1e-8 #the eigenvalues of the sparse solver
