#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# Details:  The study of MarkerSuperElementRigid on a superelement without a reference frame (#3451, revision2026c
#           step RG22.2): (1) a cantilever of TET10 (ObjectSolidFEM) bent by an end moment on the marker, the rotation
#           of the end face (the best-fit rotation of its nodes) against the elastica phi = M L/(E I), for the
#           standard and the alternative approach; (2) the rate of the best-fit rotation of a deformed node set
#           against the formula omega = (tr(S) I - R S R^T)^-1 sum w (R X_c) x v_c, which the marker would use.
#           Run directly: python tools/benchmarks/markerSuperElementRigidStudy.py (about 2 minutes).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM
import numpy as np

def BestFitRotation(X, x, w):
    """the rotation R of the polar decomposition H = R S, H = sum w (x - x_avg)(X - X_avg)^T, and S"""
    Xc, xc = X - w@X, x - w@x
    H = (w[:, None]*xc).T @ Xc
    U, s, Vt = np.linalg.svd(H)
    R = U@np.diag([1, 1, np.sign(np.linalg.det(U@Vt))])@Vt
    return R, R.T@H

#%%(1) the cantilever with an end moment
(L, h, E) = (1., 0.05, 1e7)
I = h**4/12
def Cantilever(phi, rotationMode):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(youngsModulus=E, poissonsRatio=0.))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[L, h, h], divisions=[40, 2, 2], elementType='Tet10', transformation=exu.HT(translation=[0, -h/2, -h/2]))
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for i in fem.GetNodesInPlane([0, 0, 0], [1, 0, 0]):
        for c in range(3):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=c))]))
    end = fem.GetNodesInPlane([L, 0, 0], [1, 0, 0])
    w = np.array(fem.GetNodeWeightsFromSurfaceAreas(end))
    marker = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oMesh, meshNodeNumbers=end, weightingFactors=list(w),
                                                   rotationMode=rotationMode))
    mbs.AddLoad(LoadTorqueVector(markerNumber=marker, loadVector=[0, -phi*E*I/L, 0]))
    sRotation = mbs.AddSensor(SensorMarker(markerNumber=marker, outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.numberOfLoadSteps = 20
    settings.staticSolver.verboseMode = 0
    settings.staticSolver.newton.relativeTolerance = 1e-10
    settings.staticSolver.newton.maxIterations = 50
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    mbs.SolveStatic(settings)
    X = fem.nodes['Position'][end]
    x = X + np.array([mbs.GetNodeOutput(nodes[i], exu.OutputVariableType.Displacement) for i in end])
    R, S = BestFitRotation(X, x, w/np.sum(w))
    return np.arctan2(R[2, 0], R[0, 0]), -mbs.GetSensorValues(sRotation)[1], mbs.sys['staticSolver'].it.newtonStepsCount

print('(1) the end moment M = phi E I/L; the rotation of the end face (best fit) and of the marker, the Newton steps of 20 load steps')
for phi in [0.1, 0.5, 1., 0.5*np.pi, 2.5]:
    for rotationMode in [exu.MarkerRotationMode.Alternative, exu.MarkerRotationMode.Standard]:
        (phiFace, phiMarker, newtonSteps) = Cantilever(phi, rotationMode)
        print(f'  phi = {phi:.4f}, {str(rotationMode).split('.')[-1]:11}: end face {phiFace:.5f} ({phiFace/phi:.4f} of phi), '
              f'marker {phiMarker:.5f}, Newton steps {newtonSteps}')

#%%(2) the rate of the best-fit rotation
def Rodrigues(theta):
    angle = np.linalg.norm(theta)
    K = np.array([[0, -theta[2], theta[1]], [theta[2], 0, -theta[0]], [-theta[1], theta[0], 0]])/angle
    return np.eye(3) + np.sin(angle)*K + (1 - np.cos(angle))*K@K

rng = np.random.default_rng(3)
n = 9
w = rng.random(n)
w /= w.sum()
X = rng.standard_normal((n, 3))
X -= w@X
x = X@Rodrigues([0.4, -1.9, 1.1]).T + 0.05*rng.standard_normal((n, 3)) #a large rotation and a deformation
v = rng.standard_normal((n, 3))
(R, S) = BestFitRotation(X, x, w)
vc = v - w@v
omega = np.linalg.solve(np.trace(S)*np.eye(3) - R@S@R.T, sum(w[i]*np.cross(R@X[i], vc[i]) for i in range(n)))
hDiff = 1e-6
dR = (BestFitRotation(X, x + hDiff*v, w)[0] - BestFitRotation(X, x - hDiff*v, w)[0])/(2*hDiff)@R.T
omegaNumerical = 0.5*np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
W0 = np.trace((w[:, None]*X).T@X)*np.eye(3) - (w[:, None]*X).T@X
omegaReference = np.linalg.solve(W0, sum(w[i]*np.cross(X[i], vc[i]) for i in range(n))) #the alternative approach, frame-less
print('(2) the rate of the best-fit rotation: formula', omega, ', differences', omegaNumerical, ', error', np.abs(omega - omegaNumerical).max())
print('    the reference geometry of the alternative approach gives', omegaReference)
