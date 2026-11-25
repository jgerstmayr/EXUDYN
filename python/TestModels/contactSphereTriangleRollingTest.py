#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Rolling and drilling resistance and the bristle stiffness of ObjectContactSphereTriangle (#2131, #2097),
#           a sphere on the infinite plane of a ground triangle, generalized-alpha. (1) Dry rolling resistance: a
#           sphere rolling with 1 m/s decelerates by 5/7 mu_r g. (2) Viscous rolling resistance: the velocity decays
#           exponentially with the rate 5/7 mu_rv r g. (3) Drilling: a sphere spinning about the normal stops linearly,
#           the deceleration mu_d a m g / I. (4) The bristle stiffness: a block on four spheres under a horizontal force
#           below the limit settles at F/(4 k_t) and stays, without it the block creeps; (5) above the limit it slides
#           with the Coulomb force. (6) The size of the data node: 4, also with rolling and drilling, 8 with the
#           bristle; a wrong size is refused. The result is the number of failed checks plus the velocity of (1).
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import numpy as np
from exudyn import cMath #the exponential of the C++ code, the same bits on every platform

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the rolling sphere

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactSphereTriangleRollingTest: FAILED: ' + message)
        failed += 1

g, m, r = 9.81, 1., 0.1
k, d = 1e6, 2e3 #normal contact
mu, vZone = 0.5, 1e-3
triangle = exu.Vector3DList([[-10, -10, 0], [10, -10, 0], [-10, 10, 0]])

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

def AddContact(mbs, mBody, localPosition, **contactParameters):
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(size=2)])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localPosition=[0, 0, 0]))
    mSphere = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mBody, localPosition=localPosition))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=DataSize(**contactParameters),
                                        initialCoordinates=[-1e-6] + [0]*(DataSize(**contactParameters) - 1)))
    return mbs.AddObject(ObjectContactSphereTriangle(markerNumbers=[mSphere, mGround], nodeNumber=nData, sphereRadius=r,
                         trianglePoints=triangle, infinitePlane=True, contactStiffness=k, contactDamping=d,
                         dynamicFriction=mu, frictionProportionalZone=vZone, **contactParameters))

def Sphere(velocity=[0, 0, 0], angularVelocity=[0, 0, 0], **contactParameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    inertia = InertiaSphere(mass=m, radius=r)
    z0 = r - m*g/k #at rest on the plane
    body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 0, z0], initialVelocity=velocity,
                               initialAngularVelocity=angularVelocity, gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Sphere(radius=r, color=graphics.color.orange, nTiles=16)])
    contact = AddContact(mbs, body, [0, 0, 0], **contactParameters)
    mbs.Assemble()
    return SC, mbs, body, contact

I = 0.4*m*r**2
v0 = 1.

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) dry rolling resistance
muR = 0.05
SC, mbs, body, contact = Sphere(velocity=[v0, 0, 0], angularVelocity=[0, v0/r, 0], rollingFriction=muR)
mbs.SolveDynamic(Settings(1.))
v1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[0]
expected = v0 - 5/7*muR*g*1.
exu.Print('(1) dry rolling: velocity after 1 s', v1, ', expected', expected)
Check(abs(v1 - expected) < 2e-3, 'dry rolling resistance: ' + str(v1) + ' instead of ' + str(expected))
result = v1

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) viscous rolling resistance
muRv = 0.5
SC, mbs, body, contact = Sphere(velocity=[v0, 0, 0], angularVelocity=[0, v0/r, 0], rollingViscousFriction=muRv)
mbs.SolveDynamic(Settings(1.))
v1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[0]
expected = v0*cMath.exp(-muRv*r**2*m*g/(I + m*r**2)*1.)
exu.Print('(2) viscous rolling: velocity after 1 s', v1, ', expected', expected)
Check(abs(v1 - expected) < 2e-3, 'viscous rolling resistance: ' + str(v1) + ' instead of ' + str(expected))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) drilling
muD, a, omega0 = 0.5, 0.01, 10.
SC, mbs, body, contact = Sphere(angularVelocity=[0, 0, omega0], drillingFriction=muD, drillingRadius=a)
mbs.SolveDynamic(Settings(0.4))
omega1 = mbs.GetObjectOutputBody(body, exu.OutputVariableType.AngularVelocity, [0, 0, 0])[2]
expected = omega0 - muD*a*m*g/I*0.4
exu.Print('(3) drilling: angular velocity after 0.4 s', omega1, ', expected', expected)
Check(abs(omega1 - expected) < 1e-2, 'drilling resistance: ' + str(omega1) + ' instead of ' + str(expected))
torque = mbs.GetObjectOutput(contact, exu.OutputVariableType.Torque)
Check(abs(torque[2] + muD*a*m*g) < 1e-2*muD*a*m*g, 'the drilling torque on the sphere in the output Torque: ' + str(torque))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4), (5) a block on four spheres, a horizontal force below and above the limit, with and without bristle stiffness
kT, dT = 1e4, 50.
def Block(force, **contactParameters):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    inertia = InertiaCuboid(density=m/(0.4*0.4*0.1), sideLengths=[0.4, 0.4, 0.1])
    z0 = r - m*g/(4*k)
    body = mbs.CreateRigidBody(inertia=inertia, referencePosition=[0, 0, z0], gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Brick(size=[0.4, 0.4, 0.1], color=graphics.color.steelblue)])
    for x in [-0.2, 0.2]:
        for y in [-0.2, 0.2]:
            AddContact(mbs, body, [x, y, 0], **contactParameters)
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0])), loadVector=[force, 0, 0]))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(1.))
    return mbs.GetObjectOutputBody(body, exu.OutputVariableType.Displacement, [0, 0, 0])[0], \
           mbs.GetObjectOutputBody(body, exu.OutputVariableType.Velocity, [0, 0, 0])[0]

F = 0.4*mu*m*g
(u, v) = Block(F, frictionStiffness=kT, frictionDamping=dT)
exu.Print('(4) stick with the bristle: displacement', u, ', expected', F/(4*kT), ', velocity', v)
Check(abs(u - F/(4*kT)) < 1e-2*F/(4*kT) and abs(v) < 1e-8, 'the stick of the bristle: ' + str((u, v)))
(u, v) = Block(F)
creep = F*vZone/(mu*m*g)
exu.Print('    without the bristle: creep velocity', v, ', expected', creep)
Check(abs(v - creep) < 1e-2*creep, 'the creep without the bristle: ' + str(v))
F = 1.5*mu*m*g
(u, v) = Block(F, frictionStiffness=kT, frictionDamping=dT)
expected = (F - mu*m*g)/m*1.
exu.Print('(5) slip with the bristle: velocity after 1 s', v, ', expected', expected)
Check(abs(v - expected) < 1e-2*expected, 'the slip with the bristle: ' + str(v))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(6) the size of the data node
for (parameters, size) in [({}, 4), ({'rollingFriction': 0.1}, 4), ({'drillingFriction': 0.1, 'drillingRadius': 0.01}, 4),
                           ({'frictionStiffness': kT}, 8), ({'rollingFriction': 0.1, 'frictionStiffness': kT}, 8)]:
    Check(DataSize(**parameters) == size, 'the data size of ' + str(parameters))
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    body = mbs.CreateRigidBody(inertia=InertiaSphere(mass=m, radius=r), referencePosition=[0, 0, r])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=mbs.AddObject(ObjectGround()), localPosition=[0, 0, 0]))
    mSphere = mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localPosition=[0, 0, 0]))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=size + 1, initialCoordinates=[0]*(size + 1)))
    mbs.AddObject(ObjectContactSphereTriangle(markerNumbers=[mSphere, mGround], nodeNumber=nData, sphereRadius=r,
                  trianglePoints=triangle, infinitePlane=True, contactStiffness=k, dynamicFriction=mu, **parameters))
    message = ''
    try:
        mbs.Assemble()
    except Exception as e:
        message = str(e)
    Check('must have ' + str(size) + ' coordinates' in message, 'a wrong data size refused for ' + str(parameters) + ': ' + message)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
if not testIsActive: #run alone: the sphere rolling to rest
    SC, mbs, body, contact = Sphere(velocity=[v0, 0, 0], angularVelocity=[0, v0/r, 0], rollingFriction=muR)
    settings = Settings(3.)
    settings.solution.storeInternal = True #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    SC.visualizationSettings.nodes.showBasis = True
    SC.visualizationSettings.nodes.basisSize = 1.25*r
    SC.visualizationSettings.contact.show.triangles = True
    SC.visualizationSettings.openGL.light0.shadow = 0.2

    mbs.SolveDynamic(settings)
    mbs.SolutionViewer()

exu.Print('contactSphereTriangleRollingTest: failed checks =', failed)
exu.sys['testResult'] = failed + result
exu.Print('contactSphereTriangleRollingTest result =', exu.sys['testResult'])
