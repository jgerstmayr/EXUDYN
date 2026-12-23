#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  FEMmodel.GetSurfaceLoadVector, the consistent nodal loads of a pressure and a traction on surface sets:
#           (1) blocks of all seven element types: a constant pressure on the closed surface has no resultant and no
#           moment, a pressure and a traction on the top face give the force and the moment of the load at its center;
#           (2) the nodal loads of single faces: the corners and mid nodes of the 6-node triangle (0, 1/3) and of the
#           8-node quadrilateral (-1/12, 1/3); (3) cylinders of Tet4, Tet10, Hex8 and Hex20, the quadratic ones with
#           curved faces: the pressure on the half of the outer face is the pressure times the projected area 2 R L;
#           (4) a cantilever of Hex20 (ObjectSolidElement) under an end traction, against the Timoshenko beam, and
#           a cantilever of Tet10 (ObjectSolidFEM) under a pressure on its top face, as nodal loads against
#           LoadSurfacePressure on the reference faces.
#           The result is the number of failed checks plus the tip deflection of the cantilever in mm.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('femSurfaceLoadTest: FAILED: ' + message)
        failed += 1

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) blocks: the resultant and the moment of the loads
(size, p, t) = (np.array([2., 1., 0.5]), 3., np.array([1., -2., 0.5]))
for elementType in ['Tet4', 'Tet10', 'Hex8', 'Hex20', 'Wedge6', 'Wedge15', 'Pyramid5']:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=size, divisions=[3, 2, 2], elementType=elementType)
    positions = fem.GetNodePositionsAsArray()
    f = fem.GetSurfaceLoadVector(fem.GetSolidSurfaceFaces(), pressure=p).reshape(-1, 3)
    Check(np.max(np.abs(f.sum(axis=0))) < 1e-13 and np.max(np.abs(np.cross(positions, f).sum(axis=0))) < 1e-13,
          elementType + ': the pressure on the closed surface has no resultant and no moment')
    fem.AddSurfaceSet('top', fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, size[2]], [0, 0, 1])))
    f = fem.GetSurfaceLoadVector('top', pressure=p, traction=t).reshape(-1, 3)
    area = size[0]*size[1]
    force = area*(t - p*np.array([0, 0, 1.]))
    Check(np.allclose(f.sum(axis=0), force, rtol=0, atol=1e-13)
          and np.allclose(np.cross(positions, f).sum(axis=0), np.cross(0.5*np.array([size[0], size[1], 2*size[2]]), force), rtol=0, atol=1e-13),
          elementType + ': the force and the moment of the load on the top face')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the nodal loads of the faces of the unit cube, a pressure 1 on its top face: the loads in z are minus the weights
#times the area of each face
for (elementType, cornerLoad, midLoads) in [('Tet4', [-1/3, -1/6], []), ('Tet10', [0], [-1/3, -1/6]),
                                            ('Hex8', [-1/4], []), ('Hex20', [1/12], [-1/3])]:
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[1, 1, 1], elementType=elementType)
    top = fem.GetNodesInPlane([0, 0, 1], [0, 0, 1])
    f = fem.GetSurfaceLoadVector(fem.GetSolidElementFaces(top), pressure=1.).reshape(-1, 3)
    corner = np.array([i for i in top if i in fem.GetSolidElements()[:, :8 if 'Hex' in elementType else 4]], dtype=int)
    mid = np.setdiff1d(top, corner)
    Check(np.allclose(np.unique(np.round(f[corner, 2], 14)), cornerLoad, rtol=0, atol=1e-14)
          and np.allclose(np.unique(np.round(f[mid, 2], 14)), midLoads, rtol=0, atol=1e-14)
          and np.max(np.abs(f[:, :2])) < 1e-15,
          elementType + ': the loads of the corners ' + str(np.unique(np.round(f[corner, 2], 14))) + ' and mid nodes '
          + str(np.unique(np.round(f[mid, 2], 14))))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) cylinders: the pressure on the closed surface, and on the half of the outer face on one side of the plane through
#the axis and two opposite nodes at the angle phi: its resultant is the pressure times the projected area 2 R L
(radius, length) = (0.1, 0.3)
for elementType in ['Tet4', 'Tet10', 'Hex8', 'Hex20']:
    fem = FEMmodel()
    fem.CreateCylinderMesh(length=length, radius=radius, divisions=(12, 2, 3), elementType=elementType)
    positions = fem.GetNodePositionsAsArray()
    f = fem.GetSurfaceLoadVector(fem.GetSolidSurfaceFaces(), pressure=p)
    Check(np.max(np.abs(f.reshape(-1, 3).sum(axis=0))) < 1e-14, elementType + ': the pressure on the closed surface of the cylinder')
    outer = fem.GetSurfaceSet('outer')
    first = fem.GetNodeSet('outer')[0]
    phi = cMath.atan2(positions[first, 1], positions[first, 0])
    normal = np.array([-cMath.sin(phi), cMath.cos(phi), 0])
    centers = np.array([np.mean(positions[nodes], axis=0) for nodes in fem.GetSolidElementFaceNodes(outer)])
    total = fem.GetSurfaceLoadVector(outer[centers @ normal > 0], pressure=p).reshape(-1, 3).sum(axis=0)
    Check(np.allclose(total, -p*2*radius*length*normal, rtol=0, atol=1e-14),
          elementType + ': the pressure on the half of the outer face, ' + str(total))

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a cantilever, clamped at x = 0, of ObjectSolidElement (Hex20) and ObjectSolidFEM (Tet10)
(L, h, E) = (1., 0.1, 2.1e11)
def CantileverMesh(elementType, divisions):
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=divisions, elementType=elementType)
    fem.AddSurfaceSet('end', fem.GetSolidElementFaces(fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])))
    fem.AddSurfaceSet('top', fem.GetSolidElementFaces(fem.GetNodesInPlane([0, 0, h], [0, 0, 1])))
    return fem

def Cantilever(fem, loadVector=None, pressureFaces=None, pressure=0., show=False):
    """the static displacements of the cantilever under nodal loads (LoadForceVector) or a pressure on faces
    (LoadSurfacePressure on the reference faces, of the ObjectSolidFEM of tetrahedra); show draws the deflected cantilever"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nMaterial = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=0, density=7850))
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, nMaterial, linearKinematics=True)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for k in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    if loadVector is not None: #the nodal loads, one LoadForceVector per loaded node
        loads = np.array(loadVector).reshape(-1, 3)
        for i in np.nonzero(np.any(loads != 0, axis=1))[0]:
            mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[i])), loadVector=loads[i]))
    if pressureFaces is not None:
        mSurface = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oMesh, faces=fem.GetSolidElementFaceNodes(pressureFaces)))
        mbs.AddLoad(LoadSurfacePressure(markerNumber=mSurface, pressure=pressure, pressureMode=exu.PressureMode.Reference))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(settings)
    if show: #the deflection scaled, its contour
        SC.visualizationSettings.nodes.show = False
        SC.visualizationSettings.view0.scene.showMeshEdges = True
        SC.visualizationSettings.bodies.deformationScaleFactor = 50
        SC.visualizationSettings.contour.outputVariable = exu.OutputVariableType.Displacement
        SC.visualizationSettings.contour.outputVariableComponent = 2
        SC.renderer.Start()
        SC.renderer.DoIdleTasks()
        SC.renderer.Stop()
    return np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement) for n in nodes])

#the end traction q in -z, the force F = q h^2; Timoshenko: F L^3/(3 E I) + F L/(kappa G A), nu = 0, kappa = 5/6
q = 1e6
F = q*h**2
fem = CantileverMesh('Hex20', [16, 2, 2])
u = Cantilever(fem, loadVector=fem.GetSurfaceLoadVector('end', traction=[0, 0, -q]), show=not testIsActive)
tip = np.mean(u[fem.GetNodesInPlane([L, 0, 0], [1, 0, 0]), 2])
timoshenko = -(F*L**3/(3*E*h**4/12) + F*L/(5/6*0.5*E*h**2))
exu.Print('femSurfaceLoadTest: tip deflection', tip, ', Timoshenko beam', timoshenko, ', ratio', tip/timoshenko)
Check(abs(tip/timoshenko - 1) < 1e-3, 'the tip deflection of the cantilever against the Timoshenko beam: ' + str(tip/timoshenko))

#the pressure on the top face as nodal loads and as LoadSurfacePressure on the reference faces
fem = CantileverMesh('Tet10', [8, 1, 1])
uLoads = Cantilever(fem, loadVector=fem.GetSurfaceLoadVector('top', pressure=q))
uPressure = Cantilever(fem, pressureFaces=fem.GetSurfaceSet('top'), pressure=q)
difference = np.max(np.abs(uLoads - uPressure))/np.max(np.abs(uPressure))
exu.Print('femSurfaceLoadTest: the pressure as nodal loads against LoadSurfacePressure, relative difference', difference)
Check(difference < 1e-10, 'the nodal loads of the pressure against LoadSurfacePressure: ' + str(difference))

result = failed - 1e3*tip
exu.Print('femSurfaceLoadTest: failed checks =', failed)
exu.Print('solution of femSurfaceLoadTest=', result)
exu.sys['testResult'] = result
