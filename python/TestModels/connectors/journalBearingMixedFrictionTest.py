#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The mixed friction of ObjectJournalBearing: the asperity contact below transitionGap with the contact law of
#           the contact primitives (contactStiffnessExponent) and the regularized Coulomb friction (dynamicFriction,
#           frictionProportionalZone) at the sliding velocity seen from the bearing. At fixed states: the normal force
#           against k delta^n + d e_t, the friction force equals mu F_N in full sliding and mu F_N v_s/v_reg below
#           v_reg, its moment R F_f in the torque, the power losses of Info; no friction for a journal turning with the
#           bearing; transitionGap=0 is the contact beyond the clearance, as the former contact. Two free bodies with
#           asperity friction keep their linear and angular momentum. A loaded journal sliding on the asperities
#           climbs the bore to the attitude angle -arctan(dynamicFriction). A run-up of a loaded journal from 0.1 to 3000
#           1/min in a fixed bearing gives the Stribeck curve: the asperities carry the load at a low speed (friction
#           coefficient about dynamicFriction), the film takes it over, the smallest friction coefficient near the
#           speed at which the short bearing theory has h0 = transitionGap, and the film friction at the end.
#           The result is the sum of the checks and of characteristic values of the run-up.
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
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.machines import SommerfeldNumber, JournalBearingState
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

#the bearing of a teaching example: D = 50 mm, B = 25 mm, relative clearance 1e-3, 0.02 Pa s, 5 kN
D, B, psi, mu, F, m = 0.05, 0.025, 1e-3, 0.02, 5000., 20.
R = 0.5*D
c = psi*R
hTr, kAsp, dAsp, muD, vReg = 3e-6, 5e9, 2e5, 0.1, 2e-4 #transition gap, asperity contact, friction
checks = []
OV = exu.OutputVariableType
rpm = 2*np.pi/60

def RelativeError(value, reference):
    return abs(value - reference)/abs(reference)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a bearing at a state: the journal at the eccentricity eps c in the direction angle0, moving at eps_t c radially and
#at gamma_t e tangentially, turning at omega about z; the bearing fixed; the outputs of the initial state
angle0 = 0.3
ur = np.array([cMath.cos(angle0), cMath.sin(angle0), 0])
ut = np.array([-cMath.sin(angle0), cMath.cos(angle0), 0])
def Bearing(eps, eps_t, omega, gamma_t=0., **kwargs):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(eps*c*ur) + eulerParameters0,
                                       initialVelocities=list(eps_t*c*ur + gamma_t*eps*c*ut) +
                                       list(AngularVelocity2EulerParameters_t([0, 0, omega], eulerParameters0))))
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))
    parameters = dict(journalRadius=R, bearingRadius=R + c, bearingLength=B, viscosity=mu, transitionGap=hTr,
                      contactStiffness=kAsp, contactDamping=dAsp, dynamicFriction=muD, frictionProportionalZone=vReg)
    parameters.update(kwargs)
    oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)),
                                                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))], **parameters))
    mbs.Assemble()
    outputs = {variable: np.array(mbs.GetObjectOutput(oBearing, variable)) for variable in
               [OV.Force, OV.ForceLocal, OV.Torque, OV.Info]}
    return mbs, oBearing, outputs

#the asperity contact against its law: the normal force k delta^n + d e_t with delta = hTr - h0, the friction force
#-mu F_N v_s/max(|v_s|, v_reg) along u_t at the sliding velocity v_s = R omega + e_t.u_t, its moment R F_f; the film
#is the same bearing without the contact
errorContact = 0
for (eps, eps_t, omega, gamma_t, n) in [(0.95, 0, 100, 0, 1), (0.95, 0.5, -100, 0, 1), (0.97, -0.2, 0.1, 0, 1.5),
                                        (0.92, 0, 0.002, 0, 1), (0.95, 0, -0.005, 0, 1.5), (0.95, 0.1, 0, 20, 1)]:
    mbs, oBearing, outputs = Bearing(eps, eps_t, omega, gamma_t, contactStiffnessExponent=n)
    film = Bearing(eps, eps_t, omega, gamma_t, contactStiffness=0, contactDamping=0, dynamicFriction=0)[2]
    delta = hTr - c*(1 - eps)
    normalForce = kAsp*delta**n + dAsp*eps_t*c
    slidingVelocity = R*omega + gamma_t*eps*c
    frictionForce = -muD*normalForce*slidingVelocity/max(abs(slidingVelocity), vReg)
    info = outputs[OV.Info]
    errors = [RelativeError(film[OV.ForceLocal][0] - outputs[OV.ForceLocal][0], normalForce),
              RelativeError(outputs[OV.ForceLocal][1] - film[OV.ForceLocal][1], frictionForce),
              RelativeError(outputs[OV.Torque][2] - film[OV.Torque][2], R*frictionForce),
              RelativeError(info[10], normalForce),
              RelativeError(info[11], -frictionForce*slidingVelocity),
              RelativeError(info[9], film[OV.Info][9] + info[11])]
    errorContact = max(errorContact, max(errors))
exu.Print('the asperity contact against its law, relative error:', errorContact)
checks += [errorContact < 1e-10]

#full sliding: the friction force is mu F_N, and the friction coefficient of JournalBearingState for a journal on
#the asperities without film
mbs, oBearing, outputs = Bearing(0.95, 0, 100, viscosity=0)
state = JournalBearingState(mbs, oBearing)
errorSliding = max(RelativeError(abs(outputs[OV.ForceLocal][1]), muD*abs(outputs[OV.ForceLocal][0])),
                   RelativeError(state['frictionTorque'], outputs[OV.Torque][2]),
                   RelativeError(state['frictionCoefficient'], muD/cMath.sqrt(1 + muD**2)),
                   RelativeError(state['contactForce'], kAsp*(hTr - 0.05*c)))
exu.Print('full sliding: |F_f|/F_N, frictionCoefficient and contactForce of JournalBearingState, relative error:', errorSliding)
checks += [errorSliding < 1e-10]

#a journal turning with a bearing body at the same angular velocity, off the center in contact: no sliding, no
#friction and no film force
SC = exu.SystemContainer()
mbs = SC.AddSystem()
Omega = 50.
d0 = np.array([0.98*c, 0, 0])
bodies = []
for position in [d0, np.zeros(3)]:
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(position) + eulerParameters0,
                                       initialVelocities=list(np.cross([0, 0, Omega], position)) +
                                       list(AngularVelocity2EulerParameters_t([0, 0, Omega], eulerParameters0))))
    bodies += [mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))]
oTogether = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodies[0])),
                                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodies[1]))],
                                               journalRadius=R, bearingRadius=R + c, bearingLength=B, viscosity=mu,
                                               transitionGap=hTr, contactStiffness=kAsp, dynamicFriction=muD,
                                               frictionProportionalZone=vReg))
mbs.Assemble()
info = mbs.GetObjectOutput(oTogether, OV.Info)
forceLocal = mbs.GetObjectOutput(oTogether, OV.ForceLocal)
errorTogether = max(abs(forceLocal[1]), abs(mbs.GetObjectOutput(oTogether, OV.Torque)[2]), abs(info[11]))
exu.Print('turning together in contact: F_t, torque, power loss of the contact:', errorTogether, '; normal force', info[10])
checks += [errorTogether < 1e-12 and RelativeError(-forceLocal[0], kAsp*(hTr - 0.02*c)) < 1e-10]

#the default transitionGap=0: the contact beyond the clearance, -(k (e - c) + d e_t) u_r with the film
errorDefault = 0
for (eps, eps_t) in [(1.002, 0), (1.004, -0.5), (0.99, 0)]:
    outputs = Bearing(eps, eps_t, 100, transitionGap=0, dynamicFriction=0)[2]
    film = Bearing(eps, eps_t, 100, contactStiffness=0, contactDamping=0, dynamicFriction=0)[2]
    contact = (kAsp*(eps - 1)*c + dAsp*eps_t*c) if eps > 1 else 0
    errorDefault = max(errorDefault, cMath.norm(outputs[OV.Force] - film[OV.Force] + contact*ur)/F,
                       abs(outputs[OV.Torque][2] - film[OV.Torque][2]))
exu.Print('transitionGap=0, the contact beyond the clearance:', errorDefault)
checks += [errorDefault < 1e-12]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#two free bodies of isotropic inertia, without loads and without film: a spinning journal thrown against the asperities
#of a bearing body bounces in the clearance, the friction of the contacts turns the bearing body; the total linear and
#angular momentum stay (the angular momentum to the error of the time integration, 6e-7 at this step, falling with the
#step; a missing moment of the offset of the friction force on the bearing would give 3e-4)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
mFree, J = 0.5, 2e-4
omega0 = 10.
nodes = []
bodies = []
for (position, velocity, angularVelocity) in [([0.95*c, 0.1*c, 0], [0.005, 0.0025, 0], [0, 0, omega0]), ([0, 0, 0], [0, 0, 0], [0, 0, 0])]:
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=position + eulerParameters0,
                                       initialVelocities=velocity + list(AngularVelocity2EulerParameters_t(angularVelocity, eulerParameters0))))
    nodes += [node]
    bodies += [mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=mFree, inertia=[J, J, J, 0, 0, 0]))]
oFree = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodies[0])),
                                                          mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodies[1]))],
                                           journalRadius=R, bearingRadius=R + c, bearingLength=B, viscosity=0,
                                           transitionGap=hTr, contactStiffness=1e9, contactDamping=10, dynamicFriction=0.3,
                                           frictionProportionalZone=vReg))
sContact = mbs.AddSensor(SensorObject(objectNumber=oFree, outputVariableType=OV.Info, storeInternal=True))
mbs.Assemble()

def Momenta():
    linear = np.zeros(3)
    angular = np.zeros(3)
    for node in nodes:
        velocity = np.array(mbs.GetNodeOutput(node, OV.Velocity))
        linear += mFree*velocity
        angular += mFree*np.cross(mbs.GetNodeOutput(node, OV.Position), velocity) + J*np.array(mbs.GetNodeOutput(node, OV.AngularVelocity))
    return linear, angular

linear0, angular0 = Momenta()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 4000
simulationSettings.timeIntegration.endTime = 0.02
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-12
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1
simulationSettings.solution.file.write = False
simulationSettings.solution.sensors.writePeriod = 0.02/4000
mbs.SolveDynamic(simulationSettings)
linear1, angular1 = Momenta()
omegaJournal = mbs.GetNodeOutput(nodes[0], OV.AngularVelocity)[2]
omegaBearing = mbs.GetNodeOutput(nodes[1], OV.AngularVelocity)[2]
contactData = mbs.GetSensorStoredData(sContact)
contactWork = np.sum(contactData[1:, 12])*simulationSettings.timeIntegration.endTime/simulationSettings.timeIntegration.numberOfSteps
errorMomentum = max(cMath.norm(linear1 - linear0)/(mFree*0.02), cMath.norm(angular1 - angular0)/cMath.norm(angular0))
exu.Print('free bodies: journal', omegaJournal, ', bearing body', omegaBearing, 'rad/s; the work of the asperity friction',
          contactWork, 'J; change of the momenta, relative:', errorMomentum)
checks += [errorMomentum < 1e-5, omegaBearing > 0.1*omega0, contactWork > 0]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the climb of a loaded journal sliding on the asperities without film, at 5 1/min: the friction balances the tangential
#part of the load at the attitude angle -arctan(mu_d) of the center, against the direction of rotation; a damper
#settles the swinging of the journal, which the sliding friction does not damp
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
nClimb = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialCoordinates=[0, -(c - hTr + F/kAsp), 0],
                                     initialVelocities=[0, 0, 5*rpm]))
oClimb = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nClimb, mass=m, inertia=0.5*m*R**2))
mClimb = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oClimb))
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=oClimb)), loadVector=[0, -F, 0]))
oClimbBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mClimb, mGround], journalRadius=R, bearingRadius=R + c,
                                                   bearingLength=B, viscosity=0, transitionGap=hTr, contactStiffness=kAsp,
                                                   contactDamping=dAsp, dynamicFriction=muD, frictionProportionalZone=vReg))
mbs.AddObject(ObjectConnectorCartesianSpringDamper(markerNumbers=[mGround, mClimb], stiffness=[0, 0, 0], damping=[3e5, 3e5, 0]))
mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0)),
                                                       mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nClimb, coordinate=2))],
                                        velocityLevel=True, offset=5*rpm))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 2500
simulationSettings.timeIntegration.endTime = 0.05
simulationSettings.solution.file.write = False
mbs.SolveDynamic(simulationSettings)
eClimb = mbs.GetObjectOutput(oClimbBearing, OV.Displacement)
climbAngle = cMath.atan2(eClimb[0], -eClimb[1]) #from the load direction -y to the eccentricity, positive about z
exu.Print('climb on the asperities: attitude angle', climbAngle, 'against -arctan(mu_d) =', -cMath.atan(muD))
checks += [RelativeError(climbAngle, -cMath.atan(muD)) < 1e-8]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the Stribeck curve: a run-up of a loaded journal (planar rigid body) in a fixed bearing, the angular velocity prescribed
#from 0.1 to 3000 1/min exponentially in 2 s; the friction coefficient mu = M/(F R) of the friction torque
n0, n1, tEnd = 0.1, 3000., 2.
def DriveVelocity(t):
    return n0*rpm*(n1/n0)**min(t/tEnd, 1)

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
nJournal = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialCoordinates=[0, -(c - hTr + F/kAsp), 0],
                                       initialVelocities=[0, 0, DriveVelocity(0)])) #on the asperities at rest
oJournal = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nJournal, mass=m, inertia=0.5*m*R**2))
mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=oJournal)), loadVector=[0, -F, 0]))
oRunUp = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oJournal)),
                                                           mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))],
                                            journalRadius=R, bearingRadius=R + c, bearingLength=B, viscosity=mu,
                                            transitionGap=hTr, contactStiffness=kAsp, contactDamping=dAsp,
                                            dynamicFriction=muD, frictionProportionalZone=vReg))
mDrive = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nJournal, coordinate=2))
mFixed = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
oDrive = mbs.AddObject(ObjectConnectorCoordinate(markerNumbers=[mFixed, mDrive], velocityLevel=True,
                                                 offsetUserFunction_t=lambda mbs, t, itemNumber, lOffset: DriveVelocity(t)))
sInfo = mbs.AddSensor(SensorObject(objectNumber=oRunUp, outputVariableType=OV.Info, storeInternal=True))
sTorque = mbs.AddSensor(SensorObject(objectNumber=oRunUp, outputVariableType=OV.Torque, storeInternal=True))
sForce = mbs.AddSensor(SensorObject(objectNumber=oRunUp, outputVariableType=OV.Force, storeInternal=True))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 10000
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
simulationSettings.solution.file.write = False
simulationSettings.solution.sensors.writePeriod = tEnd/400
mbs.SolveDynamic(simulationSettings)

info = mbs.GetSensorStoredData(sInfo)[:, 1:]
n = info[:, 2]/rpm
muRunUp = -mbs.GetSensorStoredData(sTorque)[:, 3]/(F*R)
normalForce = info[:, 10]
h0 = info[:, 6]
iSlow = np.argmin(abs(n - 1.))          #1 1/min: the asperities carry the load
iMin = np.argmin(muRunUp)               #the smallest friction coefficient
nTransition = F*psi**2/(B*D*mu*SommerfeldNumber(1 - hTr/c, B/D))/rpm #the short bearing theory: h0 = hTr
#the end, 3000 1/min: the film alone, against the steady short bearing at the same eccentricity: Petroff's shear
#2 pi mu omega R^3 L/(c sqrt(1 - eps^2)) and the moment e/2 F sin(beta) of the film force
eps = info[-1, 0]
omega = info[-1, 2]
muFilm = (2*np.pi*mu*omega*R**3*B/(c*cMath.sqrt(1 - eps**2)) + 0.5*eps*c*F*cMath.sin(info[-1, 4]))/(F*R)
exu.Print('Stribeck: at', n[iSlow], '1/min mu =', muRunUp[iSlow], 'with F_N/F =', normalForce[iSlow]/F,
          '; smallest mu =', muRunUp[iMin], 'at', n[iMin], '1/min, h0 =', h0[iMin], '(short bearing theory: h0 = hTr at',
          nTransition, '1/min); at', n[-1], '1/min mu =', muRunUp[-1], ', the steady film', muFilm)
checks += [normalForce[iSlow] > 0.98*F and abs(muRunUp[iSlow] - muD*normalForce[iSlow]/F) < 1e-3*muD,
           abs(n[iMin]/nTransition - 1) < 0.3 and abs(h0[iMin]/hTr - 1) < 0.05 and muRunUp[iMin] < 0.02*muD,
           normalForce[-1] == 0 and RelativeError(muRunUp[-1], muFilm) < 0.01]

u = sum(checks) + muRunUp[iSlow] + 10*muRunUp[iMin] + 10*muRunUp[-1] + n[iMin]/1000 + omegaBearing/omega0
exu.Print('checks:', checks)
exu.Print('solution of journalBearingMixedFrictionTest=', u)
exu.sys['testResult'] = u
