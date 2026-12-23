#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The structured meshes of cylinders, tubes and rotors, FEMmodel.CreateCylinderMesh and CreateRotorMesh:
#           (1) full cylinders and tubes of Hex8, Hex20, Tet4 and Tet10: CheckMesh, the mass against the polygon of the
#           linear elements (exact) and against the circle for the quadratic ones, the node and surface sets, the axis
#           placed along x by a transformation; (2) a rotor of bearing seats, shafts, a disk and a hollow shaft: CheckMesh
#           for all four types, the mass of each segment by its element set, the sets of the bearing seats; (3) the
#           first bending eigenfrequencies of a free shaft and of a shaft with a disk against a Timoshenko beam; (4) the
#           bearing seats as RBE3 interfaces of Hurty-Craig-Bampton modes: the centers of the interfaces on the axis, the
#           reduced eigenfrequencies against the full ones; (5) the errors. The result is the sum of the first bending
#           eigenfrequencies of the shaft, the rotor and the reduced rotor (in kHz) and the number of failed checks.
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
from exudyn.FEM import FEMmodel, HCBstaticModeSelection
import numpy as np
import scipy.linalg

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femRotorMeshTest: FAILED: ' + message)
        failed += 1

(rho, E, nu) = (7800., 2.1e11, 0.3)
steel = MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu)
def Mass(fem):
    """the mass of the mesh from the consistent mass matrix: the sum of its x-rows"""
    return fem.GetMassMatrix().sum()/3

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) cylinders and tubes
(L, R, Ri, nCirc) = (0.3, 0.05, 0.03, 16)
for elementType in ['Hex8', 'Hex20', 'Tet4', 'Tet10']:
    for innerRadius in [0, Ri]:
        what = elementType + (' tube' if innerRadius else ' cylinder')
        fem = FEMmodel()
        fem.CreateCylinderMesh(length=L, radius=R, innerRadius=innerRadius, divisions=(nCirc, 2, 3), elementType=elementType)
        Check(fem.CheckMesh(), what + ': CheckMesh')
        fem.ComputeMassAndStiffnessMatrices(steel)
        if elementType in ['Hex8', 'Tet4']: #straight edges: the regular polygon of nCirc corners, exact
            area = 0.5*nCirc*exu.cMath.sin(2*np.pi/nCirc)*(R**2 - innerRadius**2)
            Check(abs(Mass(fem)/(rho*L*area) - 1) < 1e-12, what + ': the mass of the polygon')
        else: #the mid nodes on the circles: the circle up to 5e-5 with 16 elements around
            Check(abs(Mass(fem)/(rho*L*np.pi*(R**2 - innerRadius**2)) - 1) < 1e-4, what + ': the mass of the circle')
        X = fem.nodes['Position']
        outer = fem.GetNodeSet('outer')
        Check(np.allclose(np.linalg.norm(X[outer, :2], axis=1), R, rtol=1e-12)
              and len(outer) == np.sum(np.abs(np.linalg.norm(X[:, :2], axis=1) - R) < 1e-12),
              what + ': the node set outer, all nodes at the radius')
        Check(np.all(X[fem.GetNodeSet('start'), 2] == 0) and np.allclose(X[fem.GetNodeSet('end'), 2], L, rtol=1e-14),
              what + ': the node sets of the end faces')
        nFaces = nCirc*3*(1 if elementType in ['Hex8', 'Hex20'] else 2)
        Check(len(fem.GetSurfaceSet('outer')) == nFaces, what + ': the faces of the surface set outer')
        Check(('inner' in [s['Name'] for s in fem.nodeSets]) == (innerRadius > 0), what + ': the node set inner of a tube')

#the axis along x by a transformation: the same nodes rotated and moved
H = exu.HT(rotation=RotationMatrixY(0.5*np.pi), translation=[1, 2, 3])
alongZ = FEMmodel()
alongZ.CreateCylinderMesh(length=L, radius=R, divisions=(8, 1, 2), elementType='Hex20')
alongX = FEMmodel()
alongX.CreateCylinderMesh(length=L, radius=R, divisions=(8, 1, 2), elementType='Hex20', transformation=H)
Check(np.allclose(alongX.nodes['Position'], alongZ.nodes['Position'] @ np.array(H.rotation).T + [1, 2, 3], atol=1e-15)
      and np.allclose(alongX.nodes['Position'][alongX.GetNodeSet('end'), 0], 1 + L), 'the axis along x by the transformation')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) a rotor: bearing seats, shafts, a disk and a hollow shaft
contour = [{'axialRange': [0, 0.05], 'radius': 0.02, 'name': 'bearing0'},
           [0.05, 0.4, 0.025],
           {'axialRange': [0.4, 0.45], 'radius': 0.12, 'name': 'disk'},
           [0.45, 0.6, 0.025],
           [0.6, 0.8, 0.04, 0.015],
           {'axialRange': [0.8, 0.85], 'radius': 0.04, 'innerRadius': 0.015, 'axialDivisions': 3, 'name': 'bearing1'}]
segments = [[0, 0.05, 0.02, 0], [0.05, 0.4, 0.025, 0], [0.4, 0.45, 0.12, 0], [0.45, 0.6, 0.025, 0], [0.6, 0.8, 0.04, 0.015],
            [0.8, 0.85, 0.04, 0.015]]
names = ['bearing0', 'segment1', 'disk', 'segment3', 'segment4', 'bearing1']
for elementType in ['Hex8', 'Hex20', 'Tet4', 'Tet10']:
    fem = FEMmodel()
    fem.CreateRotorMesh(contour, circumferentialDivisions=8, elementSize=0.05, elementType=elementType)
    Check(fem.CheckMesh(), elementType + ' rotor: CheckMesh')
    Check([s['Name'] for s in fem.elementSets] == names, elementType + ' rotor: the element sets of the segments')
    fem.ComputeMassAndStiffnessMatrices(steel)
    polygon = 0.5*8*exu.cMath.sin(2*np.pi/8) if elementType in ['Hex8', 'Tet4'] else np.pi #the 8 straight edges, or the circle
    masses = []
    for (name, (z0, z1, r, ri)) in zip(names, segments): #the mass of each segment of its element set
        part = FEMmodel()
        part.nodes = fem.nodes
        part.elements = [{'Name': 'part', elementType: fem.GetSolidElements()[fem.GetElementSet(name)]}]
        part.ComputeMassAndStiffnessMatrices(steel)
        masses.append(Mass(part)/(rho*(z1 - z0)*polygon*(r**2 - ri**2)))
    Check(np.allclose(masses, 1, atol=1e-12 if elementType in ['Hex8', 'Tet4'] else 2e-3),
          elementType + ' rotor: the masses of the segments ' + str(masses))
    X = fem.nodes['Position']
    seat = fem.GetNodeSet('bearing1.outer')
    Check(np.allclose(np.linalg.norm(X[seat, :2], axis=1), 0.04, rtol=1e-12) and np.all(X[seat, 2] >= 0.8 - 1e-14)
          and len(fem.GetSurfaceSet('bearing1.outer')) == len(fem.GetSurfaceSet('bearing1.inner'))
          and np.allclose(np.linalg.norm(X[fem.GetNodeSet('bearing1.inner'), :2], axis=1), 0.015, rtol=1e-12),
          elementType + ' rotor: the sets of the hollow bearing seat')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the first bending eigenfrequencies against a Timoshenko beam of 40 elements per segment (exact stiffness of the
#Timoshenko element, consistent mass with rotary inertia; the shear coefficient of Cowper for a circle)
def TimoshenkoBeamFrequencies(sections, elementsPerSection=40, numberOfModes=2):
    """the lowest free-free bending eigenfrequencies in Hz of a beam of full circular sections [(z0, z1, radius)]"""
    G = E/(2*(1 + nu))
    kappa = 6*(1 + nu)/(7 + 6*nu)
    lengths = []
    for (z0, z1, r) in sections:
        lengths += [((z1 - z0)/elementsPerSection, r)]*elementsPerSection
    n = 2*(len(lengths) + 1)
    (K, M) = (np.zeros((n, n)), np.zeros((n, n)))
    for (e, (h, r)) in enumerate(lengths):
        (A, I) = (np.pi*r**2, np.pi*r**4/4)
        Phi = 12*E*I/(kappa*G*A*h**2)
        Ke = E*I/((1 + Phi)*h**3)*np.array([[12, 6*h, -12, 6*h], [6*h, (4 + Phi)*h**2, -6*h, (2 - Phi)*h**2],
                                             [-12, -6*h, 12, -6*h], [6*h, (2 - Phi)*h**2, -6*h, (4 + Phi)*h**2]])
        Mt = rho*A*h/420*np.array([[156, 22*h, 54, -13*h], [22*h, 4*h**2, 13*h, -3*h**2],
                                   [54, 13*h, 156, -22*h], [-13*h, -3*h**2, -22*h, 4*h**2]])
        Mr = rho*I/(30*h)*np.array([[36, 3*h, -36, 3*h], [3*h, 4*h**2, -3*h, -h**2],
                                    [-36, -3*h, 36, -3*h], [3*h, -h**2, -3*h, 4*h**2]])
        rows = np.arange(2*e, 2*e + 4)
        K[np.ix_(rows, rows)] += Ke
        M[np.ix_(rows, rows)] += Mt + Mr
    eigenvalues = scipy.linalg.eigh(K, M, eigvals_only=True)
    return np.sqrt(np.abs(eigenvalues[2:2 + numberOfModes]))/(2*np.pi) #without the two rigid-body modes

#a free shaft, L/D = 20: the 3D solid agrees with the Timoshenko beam to 1.4e-4 (229.39 against 229.42 Hz), as the
#shear coefficient and the Poisson effects are small for this slenderness; Euler-Bernoulli gives 231 Hz
shaft = FEMmodel()
shaft.CreateRotorMesh([[0, 1, 0.025]], circumferentialDivisions=8, elementSize=0.05, elementType='Hex20')
shaft.ComputeMassAndStiffnessMatrices(steel)
shaft.ComputeEigenmodes(4, excludeRigidBodyModes=6)
fShaft = shaft.GetEigenFrequenciesHz()
fBeam = TimoshenkoBeamFrequencies([(0, 1, 0.025)])
Check(abs(fShaft[0] - fShaft[1]) < 1e-5*fShaft[0], 'shaft: two equal bending frequencies of the axisymmetric mesh')
Check(np.all(np.abs(fShaft[[0, 2]]/fBeam - 1) < 1e-3), 'shaft: the bending frequencies ' + str(fShaft[[0, 2]])
      + ' against the Timoshenko beam ' + str(fBeam))

#a shaft with a disk in the middle and bearing seats: the 3D rotor is 4% softer than the beam (269.4 against 279.9 Hz),
#as the disk is not a rigid section of the shaft where the shaft enters it (the shoulders deform); 10% bound
rotorContour = [{'axialRange': [0, 0.05], 'radius': 0.02, 'name': 'bearing0'}, [0.05, 0.4, 0.025],
                {'axialRange': [0.4, 0.45], 'radius': 0.12, 'name': 'disk'}, [0.45, 0.8, 0.025],
                {'axialRange': [0.8, 0.85], 'radius': 0.02, 'name': 'bearing1'}]
rotor = FEMmodel()
rotor.CreateRotorMesh(rotorContour, circumferentialDivisions=8, elementSize=0.05, elementType='Hex20')
Check(rotor.CheckMesh(), 'rotor of Hex20: CheckMesh')
rotor.ComputeMassAndStiffnessMatrices(steel)
rotor.ComputeEigenmodes(4, excludeRigidBodyModes=6)
fRotor = rotor.GetEigenFrequenciesHz()
fRotorBeam = TimoshenkoBeamFrequencies([(0, 0.05, 0.02), (0.05, 0.4, 0.025), (0.4, 0.45, 0.12), (0.45, 0.8, 0.025),
                                        (0.8, 0.85, 0.02)])
Check(0.9 < fRotor[0]/fRotorBeam[0] < 1 and 0.9 < fRotor[2]/fRotorBeam[1] < 1,
      'rotor: the bending frequencies ' + str(fRotor[[0, 2]]) + ' against the Timoshenko beam ' + str(fRotorBeam))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) the bearing seats as RBE3 interfaces: the centers on the axis, the reduced free rotor against the full one
interfaces = [rotor.GetInterface(rotor.GetNodeSet(name + '.outer')) for name in ['bearing0', 'bearing1']]
Check(np.allclose(interfaces[0]['center'], [0, 0, 0.025], atol=1e-14) and np.allclose(interfaces[1]['center'], [0, 0, 0.825], atol=1e-14),
      'the centers of the interfaces of the bearing seats on the axis')
rotor.ComputeHurtyCraigBamptonModes(interfaces=interfaces, nEigenModes=4, computationMode=HCBstaticModeSelection.RBE3,
                                    frame='none')
P = rotor.modeBasis['matrix']
eigenvalues = scipy.linalg.eigh(P.T @ (rotor.GetStiffnessMatrix() @ P), P.T @ (rotor.GetMassMatrix() @ P), eigvals_only=True)
fReduced = np.sqrt(np.abs(eigenvalues[6:10]))/(2*np.pi)
#the reduced basis is stiffer: 270.5 against 269.4 Hz, the second bending 639.6 against 637.1 Hz
Check(np.all(fReduced[[0, 2]] >= fRotor[[0, 2]]) and np.all(fReduced[[0, 2]]/fRotor[[0, 2]] - 1 < 0.01),
      'the reduced rotor ' + str(fReduced) + ' against the full one ' + str(fRotor))

if not testIsActive: #the mesh of the rotor of Hex20, as a linear body
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    rotor.CreateLinearFEMObjectGenericODE2(mbs)
    mbs.Assemble()
    SC.visualizationSettings.nodes.show = False
    SC.visualizationSettings.view0.scene.showMeshEdges = True
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) the errors
def Raises(Function):
    try:
        Function()
    except ValueError:
        return True
    return False
fem = FEMmodel()
Check(Raises(lambda: fem.CreateRotorMesh([[0, 1, 0.1], [1.1, 2, 0.1]])), 'a gap between the segments')
Check(Raises(lambda: fem.CreateRotorMesh([[0, 1, 0.1], [1, 2, 0.3, 0.2]])), 'segments without a common range of radii')
Check(Raises(lambda: fem.CreateRotorMesh([[0, 1, 0.1]], circumferentialDivisions=10)), 'a full section needs a multiple of 4 around')
Check(Raises(lambda: fem.CreateRotorMesh([[0, 1, 0.1]], elementType='Wedge6')), 'an element type not available')
Check(Raises(lambda: fem.CreateRotorMesh([{'axialRange': [0, 1], 'radius': 0.1, 'outerRadius': 0.2}])), 'an unknown key of a segment')
Check(Raises(lambda: fem.CreateRotorMesh([[0, 1, 0.1, 0.1]])), 'innerRadius as large as radius')
fem.CreateRotorMesh([[0, 1, 0.1, 0.05]], circumferentialDivisions=6, elementSize=0.1)
Check(fem.CheckMesh() and len(fem.GetSolidElements()) == 6*1*10, 'a tube may have any number >= 4 of elements around')

result = 1e-3*(fShaft[0] + fRotor[0] + fReduced[0]) + failed
exu.Print('femRotorMeshTest: failed checks =', failed, ', result =', result)
exu.sys['testTolerance'] = 1e-7 #the eigensolver of scipy (ARPACK): 5e-12 between runs with threaded BLAS, 1.2e-9 with the BLAS kernels of another CPU, 1.1e-8 on arm64
exu.sys['testResult'] = result
