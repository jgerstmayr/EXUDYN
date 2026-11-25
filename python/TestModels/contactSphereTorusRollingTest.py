#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Rolling and drilling resistance and the bristle stiffness of ObjectContactSphereTorus (#3547): a sphere
#           in the groove of a ground torus about z, in the plane of the torus and pressed outwards into the groove
#           with the normal force fN, as a ball on the outer ring of a bearing; no gravity, generalized-alpha, no
#           sliding friction in (1)-(3). (1) Dry rolling resistance: a sphere spinning in place about the axis of the
#           torus stops linearly, the deceleration mu_r r fN / I; the output Torque gives the rolling torque. (2)
#           Viscous rolling resistance: spinning about the tangent of the groove, the angular velocity decays
#           exponentially with the rate mu_rv r^2 fN / I. (3) Drilling: a sphere spinning about the normal stops
#           linearly, the deceleration mu_d a fN / I; the output Torque gives the drilling torque. (4) The bristle
#           stiffness: a disc with three spheres preloaded into the groove, under a torque about the axis below the
#           limit, settles at the rotation M/(3 k_t rC^2), rC the radius of the contact points, and stays; without it
#           the disc creeps; (5) above the limit it slides with the Coulomb torque. (6) The size of the data node: 4,
#           also with rolling and drilling, 8 with the bristle; a wrong size is refused. (7) Refused: drilling
#           without drillingRadius, the bristle without dynamicFriction, a marker 0 without orientation. The result
#           is the number of failed checks plus the angular velocity of (1).
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-18
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the exponential of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the disc sliding in the groove

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactSphereTorusRollingTest: FAILED: ' + message)
        failed += 1

m, r = 1., 0.05          #mass and radius of the sphere
R, rTube = 0.5, 0.055    #major radius of the torus, radius of its groove
k, d = 1e6, 2e3          #normal contact
fN = 10.                 #the normal force of each sphere
mu, vZone = 0.5, 1e-3
rho = R + (rTube - r) + fN/k #the radius of the center of a sphere pressed into the groove by fN
rC = R + rTube + 0.5*fN/k    #the radius of its contact point, at the middle of the penetration

def Settings(endTime, h=1e-3):
    s = exu.SimulationSettings()
    s.solution.file.write = False
    s.timeIntegration.verboseMode = 0
    s.timeIntegration.endTime = endTime
    s.timeIntegration.numberOfSteps = int(endTime/h)
    s.timeIntegration.newton.useModifiedNewton = True
    return s

def DataSize(**contactParameters):
    """the number of data coordinates the object needs for the given parameters"""
    size = 4
    if contactParameters.get('frictionStiffness', 0) != 0:
        size += 4
    return size

def Ground(mbs):
    """the ground with the torus at the origin, a plate below it; returns its marker"""
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.1], size=2),
                                                 graphics.Torus(point=[0, 0, 0], axis=[0, 0, 1], radiusMajor=R, radiusMinor=rTube,
                                                                color=[0.4, 0.4, 0.9, 0.3], nTilesMajor=48, nTilesMinor=16)])
    return mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=[0, 0, 0]))

def AddContact(mbs, mTorus, mBody, localPosition, dynamicFriction=mu, **contactParameters):
    mSphere = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mBody, localPosition=localPosition))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=DataSize(**contactParameters),
                                        initialCoordinates=[-1e-6] + [0]*(DataSize(**contactParameters) - 1)))
    return mbs.AddObject(ObjectContactSphereTorus(markerNumbers=[mSphere, mTorus], nodeNumber=nData, sphereRadius=r,
                         torusMajorRadius=R, torusMinorRadius=rTube, torusAxis=[0, 0, 1], contactStiffness=k, contactDamping=d,
                         dynamicFriction=dynamicFriction, frictionProportionalZone=vZone, **contactParameters))

def Sphere(angularVelocity, **contactParameters):
    """a sphere at [rho, 0, 0], pressed outwards into the groove by fN, spinning in place; no sliding friction"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mTorus = Ground(mbs)
    inertia = InertiaSphere(mass=m, radius=r)
    body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[rho, 0, 0], initialAngularVelocity=angularVelocity,
                               graphicsDataList=[graphics.Sphere(radius=r, color=graphics.color.orange, nTiles=16)])
    contact = AddContact(mbs, mTorus, body, [0, 0, 0], dynamicFriction=0., **contactParameters)
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0])), loadVector=[fN, 0, 0]))
    mbs.Assemble()
    return SC, mbs, body, contact

I = 0.4*m*r**2
omega0 = 20.

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) dry rolling resistance, about the axis of the torus
muR, T = 0.05, 0.5
SC, mbs, body, contact = Sphere([0, 0, omega0], rollingFriction=muR)
mbs.SolveDynamic(Settings(T))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[2]
expected = omega0 - muR*r*fN/I*T
exu.Print('(1) dry rolling: angular velocity after', T, 's', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-2, 'dry rolling resistance: ' + str(omega1) + ' instead of ' + str(expected))
torque = mbs.GetObjectOutput(contact, exu.OutputVariableType.Torque)
Check(abs(torque[2] + muR*r*fN) < 1e-2*muR*r*fN, 'the rolling torque on the sphere in the output Torque: ' + str(torque))
result = omega1

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) viscous rolling resistance, about the tangent of the groove
muRv = 0.05
SC, mbs, body, contact = Sphere([0, omega0, 0], rollingViscousFriction=muRv)
mbs.SolveDynamic(Settings(T))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[1]
expected = omega0*cMath.exp(-muRv*r**2*fN/I*T)
exu.Print('(2) viscous rolling: angular velocity after', T, 's', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-2, 'viscous rolling resistance: ' + str(omega1) + ' instead of ' + str(expected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) drilling, about the normal
muD, a, T = 0.5, 0.005, 0.4
SC, mbs, body, contact = Sphere([omega0, 0, 0], drillingFriction=muD, drillingRadius=a)
mbs.SolveDynamic(Settings(T))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[0]
expected = omega0 - muD*a*fN/I*T
exu.Print('(3) drilling: angular velocity after', T, 's', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-2, 'drilling resistance: ' + str(omega1) + ' instead of ' + str(expected))
torque = mbs.GetObjectOutput(contact, exu.OutputVariableType.Torque)
Check(abs(torque[0] + muD*a*fN) < 1e-2*muD*a*fN, 'the drilling torque on the sphere in the output Torque: ' + str(torque))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4), (5) a disc with three spheres preloaded into the groove by fN, a torque about the axis below and above the
#limit, with and without bristle stiffness; Coulomb's limit torque 3 mu fN rC
kT, dT = 1e4, 50.
inertiaDisc = InertiaCylinder(density=m/(np.pi*0.45**2*0.02), length=0.02, outerRadius=0.45, axis=2)
Jdisc = inertiaDisc.Inertia()[2][2]
def Disc(torque, endTime, **contactParameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mTorus = Ground(mbs)
    angles = [0, 2*np.pi/3, 4*np.pi/3]
    body = mbs.CreateRigidBody(inertia=inertiaDisc, referencePosition=[0, 0, 0],
                               graphicsDataList=[graphics.Cylinder(pAxis=[0, 0, -0.01], vAxis=[0, 0, 0.02], radius=0.45,
                                                                   color=graphics.color.steelblue, nTiles=48)]
                                               + [graphics.Sphere(point=[rho*cMath.cos(phi), rho*cMath.sin(phi), 0], radius=r,
                                                                  color=graphics.color.orange, nTiles=16) for phi in angles])
    for phi in angles:
        AddContact(mbs, mTorus, body, [rho*cMath.cos(phi), rho*cMath.sin(phi), 0], **contactParameters)
    mbs.AddLoad(LoadTorqueVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0])), loadVector=[0, 0, torque]))
    mbs.Assemble()
    settings = Settings(endTime)
    if not testIsActive and endTime > 1: #for the SolutionViewer
        settings.solution.storeInternal = True #for the SolutionViewer
        settings.solution.file.writePeriod = 0.01
    mbs.SolveDynamic(settings)
    #the displacement of the center of the first sphere along the groove, the angular velocity of the disc
    return SC, mbs, mbs.GetObjectOutputBody(body, exu.OutputVariableType.Displacement, [rho, 0, 0])[1], \
           mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[2]

Mlimit = 3*mu*fN*rC
M = 0.4*Mlimit
(SC, mbs, u, omega) = Disc(M, 1., frictionStiffness=kT, frictionDamping=dT)
expected = rho*M/(3*kT*rC**2)
exu.Print('(4) stick with the bristle: displacement', u, ', expected', expected, ', angular velocity', omega)
Check(abs(u - expected) < 1e-2*expected and abs(omega) < 1e-7, 'the stick of the bristle: ' + str((u, omega)))
(SC, mbs, u, omega) = Disc(M, 1.)
creep = M*vZone/(3*mu*fN*rC**2)
exu.Print('    without the bristle: creep angular velocity', omega, ', expected', creep)
Check(abs(omega - creep) < 1e-2*creep, 'the creep without the bristle: ' + str(omega))
M, T = 1.5*Mlimit, 0.5 #long against the build-up of the bristle at the start
(SC, mbs, u, omega) = Disc(M, T, frictionStiffness=kT, frictionDamping=dT)
expected = (M - Mlimit)/Jdisc*T
exu.Print('(5) slip with the bristle: angular velocity after', T, 's', omega, ', expected', expected)
Check(abs(omega - expected) < 1e-2*expected, 'the slip with the bristle: ' + str(omega))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the size of the data node, (7) refused parameters
def Assemble(rigid=True, dataSize=None, **parameters):
    """a sphere in the groove with the parameters; returns the message of the refusal or ''"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mTorus = Ground(mbs)
    body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=m, radius=r), referencePosition=[rho, 0, 0])
    if rigid:
        mSphere = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0]))
    else:
        mSphere = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body, localPosition=[0, 0, 0]))
    size = DataSize(**parameters) if dataSize is None else dataSize
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=size, initialCoordinates=[0]*size))
    mbs.AddObject(ObjectContactSphereTorus(markerNumbers=[mSphere, mTorus], nodeNumber=nData, sphereRadius=r,
                  torusMajorRadius=R, torusMinorRadius=rTube, torusAxis=[0, 0, 1], contactStiffness=k, **parameters))
    try:
        mbs.Assemble()
    except Exception as e:
        return str(e)
    return ''

for (parameters, size) in [({}, 4), ({'rollingFriction': 0.1}, 4), ({'drillingFriction': 0.1, 'drillingRadius': 0.01}, 4),
                           ({'dynamicFriction': mu, 'frictionStiffness': kT}, 8),
                           ({'dynamicFriction': mu, 'rollingFriction': 0.1, 'frictionStiffness': kT}, 8)]:
    Check(DataSize(**parameters) == size, 'the data size of ' + str(parameters))
    Check(Assemble(**parameters) == '', 'the right data size accepted for ' + str(parameters))
    message = Assemble(dataSize=size + 1, **parameters)
    Check('must have ' + str(size) + ' coordinates' in message, 'a wrong data size refused for ' + str(parameters) + ': ' + message)

for (parameters, rigid, text) in [({'drillingFriction': 0.1}, True, 'need a drillingRadius'),
                                  ({'drillingViscousFriction': 0.1}, True, 'need a drillingRadius'),
                                  ({'frictionStiffness': kT}, True, 'frictionStiffness needs dynamicFriction'),
                                  ({'rollingFriction': 0.1}, False, 'marker 0')]:
    message = Assemble(rigid=rigid, **parameters)
    Check(text in message.lower() if text == 'marker 0' else text in message,
          'refused ' + str(parameters) + ', rigid=' + str(rigid) + ': ' + message)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if not testIsActive: #run alone: the disc sliding in the groove under a torque above the limit
    (SC, mbs, u, omega) = Disc(1.1*Mlimit, 2., frictionStiffness=kT, frictionDamping=dT)
    SC.visualizationSettings.contact.show.tori = True
    SC.visualizationSettings.openGL.light0.shadow = 0.3
    mbs.SolutionViewer()

exu.Print('contactSphereTorusRollingTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('contactSphereTorusRollingTest result =', exu.sys['testResult'])
