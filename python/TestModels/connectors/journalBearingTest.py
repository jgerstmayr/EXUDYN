#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectJournalBearing (#3335): the film force of the short bearing at the closed-form equilibrium of Ocvirk -
#           the eccentricity ratio of the load capacity W = mu omega R L^3/(4 c^2) eps/(1-eps^2)^2
#           sqrt(pi^2 (1-eps^2) + 16 eps^2) = m g and the attitude angle arctan(pi sqrt(1-eps^2)/(4 eps)) - carries m g;
#           then journals under their weight, turning in fixed bearings (a large polar inertia against the friction torque), float on the
#           film near that equilibrium (a small whirl decays slowly; at eccentricity ratios below about 0.8 a rigid rotor
#           whirls, so the loads are chosen above): the short bearing, the long bearing against the steady force of
#           Sommerfeld, the short bearing of the fixed pi-film with its friction torque as forceUserFunction against the built-in one with
#           filmBoundary=FixedPiFilm, which floats at the same eccentricity as the default ZeroPressure (#4114); without
#           viscosity the journal rests on the contact, m g/k beyond the clearance; journals turning the other way float
#           at the mirrored eccentricities (#3345); a bearing turning about its axis, together with the journal (no film
#           force) and about a journal at rest (the force of the journal turning in a fixed bearing), the user function
#           getting the angular velocity relative to the bearing (#4113); the arguments of the user function for a tilted
#           journal off the center, and its torque on free bodies, whose momentum and angular momentum stay zero (#4119).
#           Run directly, the SolutionViewer shows the seven journals.
#           The result is the sum of the checks and of the eccentricity ratios.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-07
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
from exudyn import cMath
import exudyn.graphics as graphics
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0.25, -0.006], size=0.2, size2=0.65, nTiles=8, nTiles2=26)]) #the x-y plane behind the bearings

m, g = 10., 9.81
R, c, L, mu = 0.02, 1e-4, 0.01, 0.04 #journal radius, clearance, bearing length, viscosity
omegaShort, omegaLong = 100., 10. #loads that give eccentricity ratios above 0.8: below, a rigid rotor whirls (oil whip)
kc = 1e8
checks = []

def Journal(y, omega=omegaShort, displacement=[0, 0, 0], **bearing):
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[0, y, 0] + eulerParameters0, initialCoordinates=displacement + [0]*4,
                                       initialVelocities=[0, 0, 0] + list(AngularVelocity2EulerParameters_t([0, 0, omega], eulerParameters0))))
    #the polar inertia large: the friction torque of the film changes the angular velocity by 1e-5 relative in 2 s
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=m, inertia=[1e-3, 1e-3, 100, 0, 0, 0]))
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=journal)), loadVector=[0, -g, 0]))
    mBearing = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[0, y, 0])))
    return mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)), mBearing],
                                              journalRadius=R, bearingRadius=R + c, bearingLength=L, contactStiffness=kc,
                                              contactDamping=1e3, visualization=VObjectJournalBearing(show=True), **bearing))

def UFshortBearing(mbs, t, itemNumber, relativePosition, relativeVelocity, angularVelocityJournal, angularVelocityBearing,
                   axisBearing, axisJournal):
    #the eccentricity, its rate and the angular velocity about the axis, relative to the bearing as in the item; sums in a
    #fixed order: np.dot and np.cross use the BLAS of the platform, whose last bit differs (#3482)
    a = axisBearing
    dAxial = relativePosition[0]*a[0] + relativePosition[1]*a[1] + relativePosition[2]*a[2]
    vAxial = relativeVelocity[0]*a[0] + relativeVelocity[1]*a[1] + relativeVelocity[2]*a[2]
    eccentricity = [relativePosition[0] - dAxial*a[0], relativePosition[1] - dAxial*a[1], relativePosition[2] - dAxial*a[2]]
    eccentricity_t = [relativeVelocity[0] - vAxial*a[0], relativeVelocity[1] - vAxial*a[1], relativeVelocity[2] - vAxial*a[2]]
    angularVelocity = ((angularVelocityJournal[0] - angularVelocityBearing[0])*a[0] + (angularVelocityJournal[1] - angularVelocityBearing[1])*a[1]
                       + (angularVelocityJournal[2] - angularVelocityBearing[2])*a[2])
    e = cMath.norm(eccentricity)
    if e == 0:
        return [0]*6
    ur = [eccentricity[0]/e, eccentricity[1]/e, eccentricity[2]/e]
    ut = [a[1]*ur[2] - a[2]*ur[1], a[2]*ur[0] - a[0]*ur[2], a[0]*ur[1] - a[1]*ur[0]]
    eps = min(e/c, 0.99)
    eps_t = (eccentricity_t[0]*ur[0] + eccentricity_t[1]*ur[1] + eccentricity_t[2]*ur[2])/c
    gamma_t = (eccentricity_t[0]*ut[0] + eccentricity_t[1]*ut[1] + eccentricity_t[2]*ut[2])/e
    K = mu*R*L*L*L/(2*c*c)
    w = angularVelocity - 2*gamma_t
    #products instead of **, which calls the pow of the C library and differs in its last bit (#3482)
    e2 = eps*eps
    s = 1 - e2
    Fr = -K*(2*e2*w/(s*s) + np.pi*(1 + 2*e2)*eps_t/((s*s)*cMath.sqrt(s)))
    Ft = K*(np.pi*eps*w/(2*s*cMath.sqrt(s)) + 4*eps*eps_t/(s*s))
    #the friction torque: the Couette shear over the circumference, the integral of R/h is 2 pi/sqrt(1-eps^2), and the
    #moment of the film force
    M = -mu*angularVelocity*R*R*R*L/c*2*np.pi/cMath.sqrt(s) - 0.5*eps*c*Ft
    return [Fr*ur[0] + Ft*ut[0], Fr*ur[1] + Ft*ut[1], Fr*ur[2] + Ft*ut[2], M*a[0], M*a[1], M*a[2]] #the force and the torque

bShort = Journal(0, viscosity=mu, bearingModel=exu.JournalBearingModel.Short)
bLong = Journal(0.1, omega=omegaLong, viscosity=mu, bearingModel=exu.JournalBearingModel.Long)
bUser = Journal(0.2, viscosity=mu, forceUserFunction=UFshortBearing)
bDry = Journal(0.3, displacement=[0, -(c + m*g/kc), 0]) #starts at rest on the contact
bShortReverse = Journal(0.4, omega=-omegaShort, viscosity=mu, bearingModel=exu.JournalBearingModel.Short) #turning the other way (#3345)
bLongReverse = Journal(0.5, omega=-omegaLong, viscosity=mu, bearingModel=exu.JournalBearingModel.Long)
bShortFixed = Journal(0.6, viscosity=mu, bearingModel=exu.JournalBearingModel.Short, filmBoundary=exu.JournalBearingFilm.FixedPiFilm)
mbs.Assemble()

#the film force at the closed-form equilibrium of the short bearing: the journal placed at the eccentricity ratio of
#the load capacity m g (by bisection) and the attitude angle, turning at omegaShort; the force carries m g along +y
def LoadCapacityShort(eps):
    return mu*omegaShort*R*L**3/(4*c**2)*eps/(1 - eps**2)**2*cMath.sqrt(np.pi**2*(1 - eps**2) + 16*eps**2)
lo, hi = 0., 0.99
for i in range(100):
    epsEquilibrium = 0.5*(lo + hi)
    if LoadCapacityShort(epsEquilibrium) < m*g: lo = epsEquilibrium
    else: hi = epsEquilibrium
attitudeEquilibrium = cMath.atan(np.pi*cMath.sqrt(1 - epsEquilibrium**2)/(4*epsEquilibrium))
eEquilibrium = [cMath.sin(attitudeEquilibrium)*epsEquilibrium*c, -cMath.cos(attitudeEquilibrium)*epsEquilibrium*c]
mbs.SetNodeParameter(mbs.GetObject(mbs.GetMarker(mbs.GetObject(bShort)['markerNumbers'][0])['bodyNumber'])['nodeNumber'],
                     'referenceCoordinates', eEquilibrium + [0] + eulerParameters0)
mbs.Assemble()
fEquilibrium = np.array(mbs.GetObjectOutput(bShort, exu.OutputVariableType.Force))
exu.Print('short bearing at the closed-form equilibrium eps =', epsEquilibrium, ': film force', fEquilibrium)
checks += [cMath.norm(fEquilibrium - [0, m*g, 0]) < 1e-10*m*g]
mbs.SetNodeParameter(mbs.GetObject(mbs.GetMarker(mbs.GetObject(bShort)['markerNumbers'][0])['bodyNumber'])['nodeNumber'],
                     'referenceCoordinates', [0, 0, 0] + eulerParameters0)
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 2000
simulationSettings.timeIntegration.endTime = 2
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-10 #the film forces are small against the contact of the dry journal
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(simulationSettings)

def Eccentricity(b):
    return np.array(mbs.GetObjectOutput(b, exu.OutputVariableType.Displacement))
eShort, eLong, eUser, eDry = [Eccentricity(b) for b in [bShort, bLong, bUser, bDry]]
#the short bearing: the closed-form load capacity and the attitude angle, from the load direction -y
eps = cMath.norm(eShort)/c
W = mu*omegaShort*R*L**3/(4*c**2)*eps/(1 - eps**2)**2*cMath.sqrt(np.pi**2*(1 - eps**2) + 16*eps**2)
attitude = cMath.atan2(eShort[0], -eShort[1])
exu.Print('short bearing: eps =', eps, ', load capacity', W, 'against m g =', m*g, '; attitude angle', attitude,
          'against', cMath.atan(np.pi*cMath.sqrt(1 - eps**2)/(4*eps)))
checks += [abs(W - m*g) < 1e-3*m*g, abs(eps - epsEquilibrium) < 1e-4] #a small whirl about the equilibrium decays slowly
#the long bearing: the steady force of Sommerfeld at its eccentricity
epsL = cMath.norm(eLong)/c
K = 12*mu*L*R**3/c**2
Fr = -K*epsL**2*omegaLong/((2 + epsL**2)*(1 - epsL**2))
Ft = K*np.pi*epsL*omegaLong/(2*(2 + epsL**2)*cMath.sqrt(1 - epsL**2))
exu.Print('long bearing: eps =', epsL, ', force', cMath.sqrt(Fr**2 + Ft**2), 'against m g')
checks += [abs(cMath.sqrt(Fr**2 + Ft**2) - m*g) < 1e-3*m*g]
#the user function against the built-in fixed pi-film, which floats at the eccentricity of ZeroPressure; the dry contact
eShortFixed = Eccentricity(bShortFixed)
errorUser = cMath.norm(eUser - eShortFixed)
errorFilmBoundary = cMath.norm(eShortFixed - eShort)
exu.Print('the user function against the built-in short bearing with FixedPiFilm:', errorUser, '; FixedPiFilm against ZeroPressure:',
          errorFilmBoundary, '; dry: e - c =', cMath.norm(eDry) - c, 'against m g/k =', m*g/kc)
checks += [errorUser < 1e-12, errorFilmBoundary < 1e-4*c, abs(cMath.norm(eDry) - c - m*g/kc) < 1e-10]
#turning the other way: the mirrored eccentricities
eShortReverse, eLongReverse = Eccentricity(bShortReverse), Eccentricity(bLongReverse)
errorReverse = max(cMath.norm(eShortReverse - eShort*np.array([-1, 1, 1])), cMath.norm(eLongReverse - eLong*np.array([-1, 1, 1])))
exu.Print('turning the other way, the eccentricities against the mirrored ones:', errorReverse)
checks += [errorReverse < 1e-12*c] #with ZeroPressure the film of the other side, also during the transient

#a turning bearing (#4113): the rates and the angular velocity are seen from the bearing. A journal and a bearing turning
#together at Omega with a fixed eccentricity get no film force; a bearing turning at Omega about a journal at rest gives
#the force of a journal turning at Omega in a fixed bearing (the wedge velocity omega_J + omega_B - 2 gamma_t of a fixed
#frame); the user function gets omega_J - omega_B
userAngularVelocities = []
def UFrecord(mbs, t, itemNumber, relativePosition, relativeVelocity, angularVelocityJournal, angularVelocityBearing,
             axisBearing, axisJournal):
    userAngularVelocities.append(np.dot(np.array(angularVelocityJournal) - angularVelocityBearing, axisBearing))
    return UFshortBearing(mbs, t, itemNumber, relativePosition, relativeVelocity, angularVelocityJournal, angularVelocityBearing,
                          axisBearing, axisJournal)

def FilmForceTurning(omegaJournal, omegaBearing, **bearing):
    """the film force at the initial state of a journal at the offset [0.5c, 0.3c] in a bearing at the origin, both free
    rigid bodies turning about z; turning together, the journal center moves with the bearing"""
    SCturning = exu.SystemContainer()
    mbsTurning = SCturning.AddSystem()
    offset = [0.5*c, 0.3*c, 0]
    markers = []
    for (position, omega) in [(offset, omegaJournal), ([0, 0, 0], omegaBearing)]:
        velocity = [-omegaBearing*position[1], omegaBearing*position[0], 0] if omegaJournal == omegaBearing else [0, 0, 0]
        node = mbsTurning.AddNode(NodeRigidBodyEP(referenceCoordinates=position + eulerParameters0,
                                                  initialVelocities=velocity + list(AngularVelocity2EulerParameters_t([0, 0, omega], eulerParameters0))))
        body = mbsTurning.AddObject(ObjectRigidBody(nodeNumber=node, mass=m, inertia=[1e-3, 1e-3, 2e-3, 0, 0, 0]))
        markers += [mbsTurning.AddMarker(MarkerBodyRigid(bodyNumber=body))]
    oBearing = mbsTurning.AddObject(ObjectJournalBearing(markerNumbers=markers, journalRadius=R, bearingRadius=R + c,
                                                         bearingLength=L, viscosity=mu, **bearing))
    mbsTurning.Assemble()
    return np.array(mbsTurning.GetObjectOutput(oBearing, exu.OutputVariableType.Force))

forceTogether = max([cMath.norm(FilmForceTurning(omegaShort, omegaShort, **bearing)) for bearing in
                     [{'bearingModel': exu.JournalBearingModel.Short}, {'bearingModel': exu.JournalBearingModel.Long},
                      {'forceUserFunction': UFrecord}]])
forceFixedBearing = FilmForceTurning(omegaShort, 0)
errorInversion = cMath.norm(FilmForceTurning(0, omegaShort) - forceFixedBearing)
FilmForceTurning(omegaShort, 0.25*omegaShort, forceUserFunction=UFrecord)
exu.Print('turning bearing: the film force turning together', forceTogether, '; the bearing turning about the journal at rest against',
          'the journal turning in the fixed bearing', errorInversion, 'of', cMath.norm(forceFixedBearing),
          '; the angular velocities of the user function', userAngularVelocities)
checks += [forceTogether == 0, errorInversion < 1e-12*cMath.norm(forceFixedBearing),
           abs(userAngularVelocities[-1] - 0.75*omegaShort) < 1e-12*omegaShort]

#the arguments and the torque of the user function (#4119): a tilted journal off the center, also along the axis, both
#turning about several axes; the user function gets the relative position and velocity, seen from the bearing, the
#angular velocities and the axes, all global, and its torque acts on the journal, its negative and the moment of the
#offset on the bearing: free bodies of isotropic inertia from rest, the journal turns at T t/J, the total momentum and
#angular momentum stay zero
def FreeJournalAndBearing(forceUserFunction, velocities=True):
    SCfree = exu.SystemContainer()
    mbsFree = SCfree.AddSystem()
    J = 1e-3
    tilt = RotationMatrixX(0.01)
    bodies, markers = [], []
    for (position, rotation, velocity, omega) in [([0.5*c, 0.3*c, 0.2*L], tilt, [0.1, 0.2, 0.3], [1, 2, 100]),
                                                  ([0, 0, 0], np.eye(3), [0.01, -0.02, 0.03], [0.5, -0.5, 25])]:
        node = mbsFree.AddNode(NodeRigidBodyEP(referenceCoordinates=position + list(RotationMatrix2EulerParameters(rotation)),
                                               initialVelocities=(velocity + list(AngularVelocity2EulerParameters_t(omega, RotationMatrix2EulerParameters(rotation))))
                                               if velocities else [0]*7))
        bodies += [mbsFree.AddObject(ObjectRigidBody(nodeNumber=node, mass=m, inertia=[J, J, J, 0, 0, 0]))]
        markers += [mbsFree.AddMarker(MarkerBodyRigid(bodyNumber=bodies[-1]))]
    oBearing = mbsFree.AddObject(ObjectJournalBearing(markerNumbers=markers, journalRadius=R, bearingRadius=R + c,
                                                      bearingLength=L, forceUserFunction=forceUserFunction))
    mbsFree.Assemble()
    return mbsFree, bodies, oBearing, J

userArguments = []
def UFarguments(mbs, t, itemNumber, *args):
    userArguments.append([np.array(arg) for arg in args])
    return [0]*6
mbsFree, bodies, oBearing, J = FreeJournalAndBearing(UFarguments)
mbsFree.GetObjectOutput(oBearing, exu.OutputVariableType.Force)
def BodyState(mbs, body):
    return [np.array(mbs.GetObjectOutputBody(body, variableType)) for variableType in
            [exu.OutputVariableType.Position, exu.OutputVariableType.Velocity, exu.OutputVariableType.AngularVelocity,
             exu.OutputVariableType.RotationMatrix]]
(pJ, vJ, omegaJ, AJ), (pB, vB, omegaB, AB) = BodyState(mbsFree, bodies[0]), BodyState(mbsFree, bodies[1])
d = pJ - pB
expected = [d, vJ - vB - np.cross(omegaB, d), omegaJ, omegaB, AB.reshape(3, 3)[:, 2], AJ.reshape(3, 3)[:, 2]]
errorArguments = max([cMath.norm(arg - value) for (arg, value) in zip(userArguments[-1], expected)])
exu.Print('the arguments of the user function against the kinematics of the markers:', errorArguments)
checks += [errorArguments < 1e-14]

forceTorque = [3., -2., 1., 0.02, -0.01, 0.03] #constant, on the journal at its center
mbsFree, bodies, oBearing, J = FreeJournalAndBearing(lambda mbs, t, itemNumber, *args: forceTorque, velocities=False)
simulationSettingsFree = exu.SimulationSettings()
simulationSettingsFree.timeIntegration.numberOfSteps = 100
simulationSettingsFree.timeIntegration.endTime = 0.1
simulationSettingsFree.solution.file.write = False
mbsFree.SolveDynamic(simulationSettingsFree)
momentum, angularMomentum = np.zeros(3), np.zeros(3)
for body in bodies:
    (p, v, omega, A) = BodyState(mbsFree, body)
    momentum += m*v
    angularMomentum += m*np.cross(p, v) + J*omega
omegaJournal = BodyState(mbsFree, bodies[0])[2]
errorTorque = cMath.norm(omegaJournal - np.array(forceTorque[3:])*0.1/J)/cMath.norm(np.array(forceTorque[3:])*0.1/J)
exu.Print('the torque of the user function: the angular velocity of the journal against T t/J', errorTorque,
          '; the total momentum', cMath.norm(momentum), 'and angular momentum', cMath.norm(angularMomentum))
#the integration errors are 1e-6 and 1e-9; the torque on the bearing or its moment of the offset missing would give an
#angular momentum of 4e-3 or 7e-4
checks += [errorTorque < 1e-5, cMath.norm(momentum) + cMath.norm(angularMomentum) < 1e-8]

if not testIsActive:
    SC.visualizationSettings.contact.show.cylinders = True
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

u = sum(checks) + eps + epsL
exu.Print('checks:', checks)
exu.Print('solution of journalBearingTest=', u)
exu.sys['testResult'] = u
