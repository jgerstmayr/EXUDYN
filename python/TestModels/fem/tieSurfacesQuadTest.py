#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.TieSurfaces with quadrilateral master faces: a bar of 4 x 1 x 1, its half x = 0..2 meshed with
#           hexahedra, wedges or pyramids (the master), the half x = 2..4 meshed separately (the slave), tied at x = 2.
#           (1) The ties of a Tet4 slave on the master faces of Hex8, Hex20, Wedge6, Wedge15, Pyramid5 and of a master
#           of quadrilaterals and triangles (Hex8 beside Tet4): the shape functions of the faces reproduce a linear
#           field; (2) the patch test: with Poisson's ratio 0 the bar clamped at x = 0 and pulled at x = 4 has the
#           displacement u_x = sigma x / E, which the tied bar reproduces exactly where the slave faces subdivide the
#           master faces, Hex8 on Hex8, Wedge6 and Pyramid5, Hex20 on Hex20 and Wedge15; (3) the bar of Hex20 tied to
#           Tet10 under its weight against the bars of Hex20 and of Tet10 meshed at once, the deflection at the centre
#           of its end face (GetEmbeddedPoint); (4) Hex8 tied to a finer Hex8, nested spaces: the eigenfrequencies
#           between those of the coarse and of the fine bar; (5) the tied bar of (3) as ObjectFFRFreducedOrder of its
#           Hurty-Craig-Bampton modes, which fulfill the ties, clamped and loaded at its end: the static deflection
#           against CheckStaticResponse in the span of the modes.
#           The result is the deflection of the tied bar of (3) over that of the Hex20 bar plus the number of failed
#           checks.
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
from exudyn.FEM import FEMmodel, HCBstaticModeSelection, ObjectFFRFreducedOrderInterface
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('tieSurfacesQuadTest: FAILED: ' + message)
        failed += 1

(E, L) = (2.1e11, 4.)
def Block(x0, divisions, elementType, y0=0., height=1.):
    """the block [x0, x0+2] x [y0, y0+height] x [0, 1]"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[2, height, 1], divisions=divisions, elementType=elementType,
                        transformation=exu.HT(translation=[x0, y0, 0]))
    return fem

def Tied(master, slave):
    """master at x = 0..2 and slave at x = 2..4 merged with separate nodes, the slave tied to the master at x = 2"""
    nMaster = sum(len(elements) for (numbers, elements) in master.GetSolidElementsByType().values())
    master.Merge(slave)
    faces = master.GetSolidElementFaces(master.GetNodesInPlane([2, 0, 0], [1, 0, 0]))
    master.AddSurfaceSet('master', faces[faces[:, 0] < nMaster])
    master.AddSurfaceSet('slave', faces[faces[:, 0] >= nMaster])
    master.TieSurfaces('slave', 'master', tolerance=1e-10)
    return master

def Bar(elementType, divisions):
    """the bar meshed at once"""
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, 1, 1], divisions=divisions, elementType=elementType)
    return fem

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the ties of a Tet4 slave on every master type reproduce a linear field
def MixedMaster():
    """Hex8 at y = 0..0.5 beside Tet4 at y = 0.5..1, joined at their nodes: the master faces at x = 2 are quadrilaterals
    and triangles"""
    fem = Block(0, [2, 1, 2], 'Hex8', height=0.5)
    fem.Merge(Block(0, [2, 1, 2], 'Tet4', y0=0.5, height=0.5), tolerance=1e-10)
    return fem
A = np.array([[0.3, -0.2, 0.5], [0.1, 0.7, -0.4], [-0.6, 0.2, 0.25]]) #a linear field u = A x + b
for masterType in ['Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5', 'Hex8+Tet4']:
    fem = Tied(MixedMaster() if masterType == 'Hex8+Tet4' else Block(0, [2, 2, 2], masterType), Block(2, [3, 3, 3], 'Tet4'))
    sizes = sorted(np.array(tie['masterNodes']).shape[1] for tie in fem.ties)
    Check(sizes == ([3, 4] if masterType == 'Hex8+Tet4' else [{'Hex20': 8, 'Wedge15': 8}.get(masterType, 4)]),
          masterType + ': the faces of the ties have ' + str(sizes) + ' nodes')
    Check(sum(len(tie['slaveNodes']) for tie in fem.ties) == 16, masterType + ': the 16 slave nodes')
    u = fem.GetNodePositionsAsArray() @ A.T + [1., 2., 3.]
    error = np.max(np.abs(fem._TieConstraintMatrix() @ u.ravel()))
    Check(error < 1e-14, masterType + ': the ties do not reproduce a linear field: ' + str(error))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the patch test: uniaxial stress across the tie, exact where the slave faces subdivide the master faces
sigma = 1e6
steel0 = MaterialSolidBasic(density=7800, youngsModulus=E, poissonsRatio=0)
for (masterType, slaveType) in [('Hex8', 'Hex8'), ('Wedge6', 'Hex8'), ('Pyramid5', 'Hex8'), ('Hex20', 'Hex20'), ('Wedge15', 'Hex20')]:
    fem = Tied(Block(0, [2, 2, 2], masterType), Block(2, [2, 4, 4], slaveType))
    fem.ComputeMassAndStiffnessMatrices(steel0)
    clamped = fem.GetNodesInPlane([0, 0, 0], [1, 0, 0])
    fem.ComputeEigenmodesWithBoundaryNodes(clamped, 1)
    exact = np.zeros((len(fem.GetNodePositionsAsArray()), 3))
    exact[:, 0] = sigma/E*fem.GetNodePositionsAsArray()[:, 0]
    forces = (fem.GetStiffnessMatrix() @ exact.ravel()).reshape(-1, 3) #the consistent forces of sigma on the end face
    inEnd = np.zeros(len(forces), dtype=bool)
    inEnd[fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])] = True
    forces[~inEnd] = 0
    u = fem.CheckStaticResponse(forces.ravel(), clamped)['full'].reshape(-1, 3)
    error = np.max(np.abs(u - exact))/(sigma/E*L)
    exu.Print('tieSurfacesQuadTest: patch test of', slaveType, 'on', masterType, ': relative error', error)
    Check(abs(np.sum(forces[:, 0])/sigma - 1) < 1e-12 and error < 1e-11,
          slaveType + ' on ' + masterType + ': the patch test across the tie, relative error ' + str(error))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the bar under its weight: Hex20 tied to Tet10, against the bars meshed at once
steel = MaterialSolidBasic(density=7800, youngsModulus=E, poissonsRatio=0.3)
meshes = {'Hex20': Bar('Hex20', [4, 2, 2]), 'Tet10': Bar('Tet10', [6, 2, 2]),
          'tied': Tied(Block(0, [2, 2, 2], 'Hex20'), Block(2, [3, 2, 2], 'Tet10'))}
g = 9.81 #the weight along y, the consistent load M g in every mesh
deflection = {}
for (name, fem) in meshes.items():
    fem.ComputeMassAndStiffnessMatrices(steel)
    ends = [fem.GetNodesInPlane([x, 0, 0], [1, 0, 0]) for x in [0, L]]
    fem.ComputeHurtyCraigBamptonModes([fem.GetInterface(nodes) for nodes in ends], 4, computationMode=HCBstaticModeSelection.RBE2) #also the basis of (5)
    u = fem.CheckStaticResponse(fem.GetMassMatrix() @ np.tile([0, g, 0], len(fem.GetNodePositionsAsArray())), ends[0])['full'].reshape(-1, 3)
    embedded = fem.GetEmbeddedPoint([L, 0.5, 0.5]) #the centre of the end face
    deflection[name] = float(np.array(embedded['weights']) @ u[embedded['nodes'], 1])
exu.Print('tieSurfacesQuadTest: deflection of the end, Hex20, Tet10, tied:', deflection, ', Euler-Bernoulli', 7800*g*L**4/(8*E/12))
ratio = deflection['tied']/deflection['Hex20']
#the tied bar is half Hex20, half Tet10: between the two bars meshed at once, which differ by 0.4 %
Check(min(deflection['Hex20'], deflection['Tet10']) < deflection['tied'] < max(deflection['Hex20'], deflection['Tet10'])
      and abs(ratio - 1) < 0.005, 'the tied bar against the bars meshed at once: ' + str(deflection))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) Hex8 tied to a finer Hex8: coarse in tied in fine, the eigenfrequencies between
frequencies = []
for fem in [Bar('Hex8', [4, 1, 1]), Tied(Block(0, [2, 1, 1], 'Hex8'), Block(2, [4, 2, 2], 'Hex8')), Bar('Hex8', [8, 2, 2])]:
    fem.ComputeMassAndStiffnessMatrices(steel)
    fem.ComputeEigenmodes(4, excludeRigidBodyModes=6)
    frequencies.append(fem.GetEigenFrequenciesHz())
exu.Print('tieSurfacesQuadTest: eigenfrequencies (Hz) of Hex8 coarse, tied, fine:', np.round(frequencies, 3))
Check(np.all(frequencies[2] < frequencies[1]) and np.all(frequencies[1] < frequencies[0]),
      'the eigenfrequencies of the tie of Hex8 between those of the coarse and the fine bar')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the tied bar of (3) as ObjectFFRFreducedOrder of its Hurty-Craig-Bampton modes, clamped at x = 0, loaded at x = L
fem = meshes['tied']
modes = fem.modeBasis['matrix']
Check(np.max(np.abs(fem._TieConstraintMatrix() @ modes)) < 1e-12*np.max(np.abs(modes)), 'the Hurty-Craig-Bampton modes fulfill the ties')
ends = [np.array(fem.GetNodesInPlane([x, 0, 0], [1, 0, 0])) for x in [0, L]]
force = 1e6
SC = exu.SystemContainer()
mbs = SC.AddSystem()
body = ObjectFFRFreducedOrderInterface(fem).AddObjectFFRFreducedOrder(mbs, color=[0.2, 0.6, 0.9, 1.])
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.CreateGround(), localHT=exu.HT(translation=[0, 0.5, 0.5])))
mClamped = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=ends[0],
                                                 weightingFactors=np.ones(len(ends[0]))/len(ends[0])))
mbs.AddObject(GenericJoint(markerNumbers=[mGround, mClamped], constrainedAxes=[1]*6))
mEnd = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=body['oFFRFreducedOrder'], meshNodeNumbers=ends[1],
                                                weightingFactors=np.ones(len(ends[1]))/len(ends[1])))
mbs.AddLoad(LoadForceVector(markerNumber=mEnd, loadVector=[0, force, 0]))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.staticSolver.verboseMode = 0
settings.solution.file.write = not testIsActive
mbs.SolveStatic(settings)
forces = np.zeros(fem.NumberOfCoordinates())
forces[3*ends[1] + 1] = force/len(ends[1])
response = fem.CheckStaticResponse(forces, ends[0])
reduced = np.mean(response['reduced'].reshape(-1, 3)[ends[1], 1])
uFFRF = mbs.GetMarkerOutput(mEnd, exu.OutputVariableType.Displacement)[1]
exu.Print('tieSurfacesQuadTest: the end deflection of ObjectFFRFreducedOrder', uFFRF, ', of the modes', reduced,
          ', of the full mesh', np.mean(response['full'].reshape(-1, 3)[ends[1], 1]))
Check(abs(uFFRF/reduced - 1) < 1e-8, 'ObjectFFRFreducedOrder of the tied bar against CheckStaticResponse') #small deformation
if not testIsActive:
    SC.visualizationSettings.bodies.deformationScaleFactor = 200
    mbs.SolutionViewer()

u = ratio + failed
exu.Print('solution of tieSurfacesQuadTest=', u)
exu.sys['testResult'] = u
