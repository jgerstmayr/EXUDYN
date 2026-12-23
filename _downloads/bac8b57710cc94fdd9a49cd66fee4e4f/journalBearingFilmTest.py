#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The film boundary of ObjectJournalBearing (#4114): with filmBoundary=ZeroPressure the film force is the
#           integral of the positive pressure, between the two angles where the pressure vanishes, which move with the
#           rate of the eccentricity. The closed forms of the item are checked against a quadrature of the positive
#           pressure, computed here from the pressure of the short bearing (Ocvirk) and of the long bearing
#           (Sommerfeld, the constants of Alshaer and Lankarani 2023): eccentricity ratios from 0 to 0.99, the wedge
#           velocity of both signs, squeeze rates up to 100 times the wedge term, pure squeeze, a turning attitude;
#           the steady state equal to that of FixedPiFilm; a journal dropped onto the film of a bearing without
#           rotation (pure squeeze) moves along the load with ZeroPressure, while the tangential squeeze force of
#           FixedPiFilm pushes it sideways.
#           The result is the sum of the checks and of the final eccentricity ratios of the dropped journals.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-13
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False)

R, c, L, mu = 0.02, 1e-4, 0.01, 0.04 #journal radius, clearance, bearing length, viscosity
m = 1.
checks = []

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the pressure of the models: theta from the largest gap, positive about the axis z; w = omega - 2 gamma_t
def PressureShort(theta, eps, eps_t, w):
    """in the midplane; parabolic over the length, whose integral times R gives the force"""
    return 3*mu*L**2/(4*c**2)*(w*eps*cMath.sin(theta) - 2*eps_t*cMath.cos(theta))/(1 + eps*cMath.cos(theta))**3

def PressureLong(theta, eps, eps_t, w):
    return 6*mu*R**2/c**2*(w*eps/(2 + eps**2)*cMath.sin(theta) - eps_t*cMath.cos(theta))*(2 + eps*cMath.cos(theta))/(1 + eps*cMath.cos(theta))**2

xGauss, wGauss = np.polynomial.legendre.leggauss(20)
def ForceFromPressure(model, eps, eps_t, w):
    """[Fr, Ft] from the positive pressure: the angles where it changes its sign are found on a grid and by
    bisection, the positive intervals integrated by a composite Gauss rule of 100 panels of 20 points"""
    pressure = PressureShort if model == exu.JournalBearingModel.Short else PressureLong
    factor = 2*L/3*R if model == exu.JournalBearingModel.Short else L*R #the integral over the length
    grid = np.linspace(0.1234, 0.1234 + 2*np.pi, 4001) #a zero at 0 or pi inside, not at the ends
    values = pressure(grid, eps, eps_t, w)
    zeros = []
    for i in range(len(grid) - 1):
        if (values[i] > 0) != (values[i+1] > 0):
            a, b = grid[i], grid[i+1]
            for k in range(60):
                mid = 0.5*(a + b)
                if (pressure(mid, eps, eps_t, w) > 0) == (values[i] > 0): a = mid
                else: b = mid
            zeros.append(0.5*(a + b))
    if len(zeros) == 0: #no sign change: no pressure
        return np.zeros(2)
    #the positive interval: from the zero where p becomes positive, over pi
    start = [z for z in zeros if pressure(z + 1e-3, eps, eps_t, w) > 0][0]
    end = [z for z in zeros if pressure(z - 1e-3, eps, eps_t, w) > 0]
    end = end[0] if end[0] > start else end[0] + 2*np.pi
    F = np.zeros(2)
    edges = np.linspace(start, end, 101)
    for a, b in zip(edges[:-1], edges[1:]):
        theta = 0.5*(a + b) + 0.5*(b - a)*xGauss
        p = pressure(theta, eps, eps_t, w)
        F += 0.5*(b - a)*factor*np.array([np.sum(wGauss*p*cMath.cos(theta)), np.sum(wGauss*p*cMath.sin(theta))])
    return F

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the film force of the item at a state: the journal at the eccentricity eps c in the direction angle0 of the plane,
#moving radially at eps_t c and tangentially at gamma_t e, turning at omega about z; the bearing fixed
angle0 = 0.3
def ItemForce(model, filmBoundary, eps, eps_t, omega, gamma_t=0.):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    ur = np.array([cMath.cos(angle0), cMath.sin(angle0), 0]) if eps > 0 else np.array([1., 0, 0]) #e = 0: the x axis of marker 1
    ut = np.cross([0, 0, 1.], ur)
    velocity = eps_t*c*ur + gamma_t*eps*c*ut
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(eps*c*ur) + eulerParameters0,
                                       initialVelocities=list(velocity) + list(AngularVelocity2EulerParameters_t([0, 0, omega], eulerParameters0))))
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=m, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))
    oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)),
                                                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))],
                                                  journalRadius=R, bearingRadius=R + c, bearingLength=L, viscosity=mu,
                                                  bearingModel=model, filmBoundary=filmBoundary, maximumEccentricityRatio=0.995))
    mbs.Assemble()
    F = np.array(mbs.GetObjectOutput(oBearing, exu.OutputVariableType.Force))
    return np.array([F @ ur, F @ ut])

#the motions [omega, eps_t, gamma_t]; the ratio eps_t/(eps w) up to 100
motions = [[100, 0, 0], [-100, 0, 0], [0, 1, 0], [0, -1, 0], [100, 5, 0], [100, -5, 0], [-50, 20, 0], [0, 0, 30],
           [100, 0.5, 20], [10, 100, 0], [10, -100, 0], [1e-3, 1, 0]]
epsList = [0, 1e-6, 1e-3, 0.1, 0.149, 0.151, 0.4, 0.8, 0.95, 0.99]
errorClosedForm = 0
errorSqueeze = 0 #the tangential force of a pure squeeze motion
for model in [exu.JournalBearingModel.Short, exu.JournalBearingModel.Long]:
    for eps in epsList:
        for (omega, eps_t, gamma_t) in motions:
            if eps == 0 and (eps_t == 0 or gamma_t != 0): continue #no motion of the film
            F = ItemForce(model, exu.JournalBearingFilm.ZeroPressure, eps, eps_t*max(eps, 0.01), omega, gamma_t)
            Fq = ForceFromPressure(model, eps, eps_t*max(eps, 0.01), omega - 2*gamma_t)
            error = np.max(np.abs(F - Fq))/np.max(np.abs(Fq))
            errorClosedForm = max(errorClosedForm, error)
            if omega == 0 and gamma_t == 0:
                errorSqueeze = max(errorSqueeze, abs(F[1])/abs(F[0]))
exu.Print('ZeroPressure against the quadrature of the positive pressure, largest relative error:', errorClosedForm,
          '; the tangential force of pure squeeze relative to the radial one:', errorSqueeze)
checks += [errorClosedForm < 1e-10, errorSqueeze < 1e-12]

#the steady state, eps_t = gamma_t = 0: the film is [0, pi] for both boundaries
errorSteady = 0
for model in [exu.JournalBearingModel.Short, exu.JournalBearingModel.Long]:
    for eps in [0.01, 0.3, 0.7, 0.95]:
        for omega in [100, -100]:
            F0 = ItemForce(model, exu.JournalBearingFilm.ZeroPressure, eps, 0, omega)
            F1 = ItemForce(model, exu.JournalBearingFilm.FixedPiFilm, eps, 0, omega)
            errorSteady = max(errorSteady, np.max(np.abs(F0 - F1))/np.max(np.abs(F1)))
#the fixed pi-film: a tangential force of pure squeeze, 4 K eps eps_t/(1-eps^2)^2 for the short bearing
Fsqueeze = ItemForce(exu.JournalBearingModel.Short, exu.JournalBearingFilm.FixedPiFilm, 0.5, 1, 0)
K = mu*R*L**3/(2*c**2)
errorFixedSqueeze = abs(Fsqueeze[1] - 4*K*0.5*1/(1 - 0.25)**2)/abs(Fsqueeze[1])
exu.Print('the steady state of ZeroPressure against FixedPiFilm:', errorSteady, '; the tangential force of pure squeeze of',
          'FixedPiFilm against its closed form:', errorFixedSqueeze)
checks += [errorSteady < 1e-13, errorFixedSqueeze < 1e-12]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a journal without rotation, pushed down by a force onto the film of a fixed bearing, from the center off by a small
#lateral offset: a pure squeeze motion along the load; the film of ZeroPressure lies about the smallest gap and
#keeps the journal on the line of the load, FixedPiFilm pushes it sideways
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
force = 50.
bearings = {}
for (filmBoundary, x) in [(exu.JournalBearingFilm.ZeroPressure, 0), (exu.JournalBearingFilm.FixedPiFilm, 0.05)]:
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[x, 0, 0] + eulerParameters0))
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=m, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=journal)), loadVector=[0, -force, 0]))
    bearings[filmBoundary] = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)),
                                                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[x, 0, 0])))],
                                                               journalRadius=R, bearingRadius=R + c, bearingLength=L, viscosity=mu,
                                                               filmBoundary=filmBoundary, contactStiffness=1e8, contactDamping=1e3))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 400
simulationSettings.timeIntegration.endTime = 0.2
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-10
simulationSettings.solution.file.write = False
mbs.SolveDynamic(simulationSettings)
eZero = np.array(mbs.GetObjectOutput(bearings[exu.JournalBearingFilm.ZeroPressure], exu.OutputVariableType.Displacement))
eFixed = np.array(mbs.GetObjectOutput(bearings[exu.JournalBearingFilm.FixedPiFilm], exu.OutputVariableType.Displacement))
exu.Print('the journal dropped onto the film without rotation: ZeroPressure e =', eZero/c, 'c, FixedPiFilm e =', eFixed/c, 'c')
checks += [abs(eZero[0]) < 1e-12*c, eZero[1] < -0.5*c, abs(eFixed[0]) > 0.01*c]

u = sum(checks) + cMath.norm(eZero)/c + cMath.norm(eFixed)/c
exu.Print('checks:', checks)
exu.Print('solution of journalBearingFilmTest=', u)
exu.sys['testResult'] = u
