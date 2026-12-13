#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  two robots on a round foot hop forward, about 5 cm per hop, balanced by an LQR of a planar model.
#           Each robot has a round foot, a leg, a femoral and a long body (a balancing bar) and moves in the y-z plane:
#           the foot of the first one is a rolling disc (ObjectConnectorRollingDiscPenalty), the foot of the second one
#           a cylinder on the plane of the ground (ObjectContactCylinderTriangle), the recommended contact for a foot:
#           it gives the same gait for step sizes up to 1e-3 and contact stiffnesses from 2e4 to 1e6, while the robot
#           on the disc falls already standing for step sizes from 8e-4. A robot on a round foot without an ankle is an
#           inverted pendulum. On the ground, an LQR with the angular momentum about the contact point as a state and
#           the rates of knee and hip as inputs balances it; its reference moves along the postures of equilibrium from
#           the landing to the crouch, with the gains scheduled by the knee angle. A hop: the reference of the angular
#           momentum moves to a forward value (the robot tips forward), then the knee stretches at an accelerating rate
#           while the hip turns the body forward. In the flight, knee and hip are placed such that the angular momentum
#           about the contact point has a forward value at the touchdown, predicted from the conserved angular momentum
#           about the center of mass and the ballistic flight; the LQR of the stance catches the robot. Knee and hip are
#           torsional spring-dampers whose offsets the PreStepUserFunction sets; a planar joint keeps each body in its
#           plane. The sensors show the lift-off of the foot (normal force zero), the height and the pitch angle of the
#           body; the Riccati equation of the LQR is solved with numpy.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2021-05-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


import exudyn as exu
#a local run must not open a plot window when windows are suppressed (#2477)
if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

from math import sin, cos, pi
import numpy as np

SC = exu.SystemContainer()
mbs = SC.AddSystem()

gz = 9.81           #gravity in m/s^2
g = [0,0,-gz]

#dimensions and masses
rFoot = 0.1
lLeg = 0.4
lFemoral = 0.4
dFoot = 0.05
dLeg = 0.04
dFemoral = 0.05
bodySize = [0.2, 0.8, 0.1] #the body is long in the direction of the hop: its pitch inertia helps the balance
dBody = bodySize[2]

massFoot = 0.1
massLeg = 0.3
massFemoral = 0.5
massBody = 4

inertiaFoot = InertiaCylinder(density=massFoot/(dFoot*rFoot**2*pi), length=dFoot, outerRadius=rFoot, axis=0)
inertiaLeg = InertiaCuboid(density=massLeg/(lLeg*dLeg**2), sideLengths=[dLeg, dLeg, lLeg])
inertiaFemoral = InertiaCuboid(density=massFemoral/(lFemoral*dFemoral**2), sideLengths=[dFemoral, dFemoral, lFemoral])
inertiaBody = InertiaCuboid(density=massBody/(bodySize[0]*bodySize[1]*bodySize[2]), sideLengths=bodySize)

#the contact of the foot with the ground, the same stiffness, damping and friction for both
cStiffness = 5e4 #spring stiffness: 50N==>F/k = u = 0.001m (penetration)
cDamping = cStiffness*0.05
friction = 0.8
frictionZone = 1e-2

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the planar model of the controller: the absolute pitch angles phi = [leg (with the foot), femoral, body], positive
#about the x axis; the foot rolls, its center is at y = -rFoot*phi[0]
masses = [massFoot, massLeg, massFemoral, massBody]
inertias = [inertiaFoot.Inertia()[0,0], inertiaLeg.Inertia()[0,0], inertiaFemoral.Inertia()[0,0], inertiaBody.Inertia()[0,0]]
mTotal = sum(masses)
angleOfBody = [0, 0, 1, 2] #the absolute angle of foot, leg, femoral and body

def Positions(phi):
    """centers of mass [y,z] of foot, leg, femoral and body"""
    d = [np.array([-sin(p), cos(p)]) for p in phi]
    foot = np.array([-rFoot*phi[0], rFoot])
    knee = foot + lLeg*d[0]
    hip = knee + lFemoral*d[1]
    return [foot, foot+0.5*lLeg*d[0], knee+0.5*lFemoral*d[1], hip+0.5*dBody*d[2]]

def Potential(phi):
    return gz*sum(m*p[1] for m, p in zip(masses, Positions(phi)))

def Gradient(f, x, eps=1e-6):
    return np.array([(f(x+eps*e)-f(x-eps*e))/(2*eps) for e in np.eye(len(x))])

def Hessian(f, x, eps=1e-4):
    return np.array([(Gradient(f, x+eps*e)-Gradient(f, x-eps*e))/(2*eps) for e in np.eye(len(x))])

def MassMatrix(phi, eps=1e-6):
    M = np.zeros((3,3))
    for i in range(4):
        J = np.array([(Positions(phi+eps*e)[i]-Positions(phi-eps*e)[i])/(2*eps) for e in np.eye(3)]) #3x2
        M += masses[i]*J@J.T
        M[angleOfBody[i], angleOfBody[i]] += inertias[i]
    return M

#the relative coordinates q = [phi1, knee, hip] = T phi; the joint torques of knee and hip act on phi by TS
T = np.array([[1,0,0],[-1,1,0],[0,-1,1]])
Ti = np.linalg.inv(T)
TS = T.T[:,1:]

def Angles(q):
    return Ti@q

def Com(q):
    """the centers of mass [y,z] of the bodies and of the robot"""
    positions = Positions(Angles(q))
    return positions, sum(m*p for m, p in zip(masses, positions))/mTotal

def ComOffset(q):
    """horizontal position of the center of mass relative to the contact point"""
    return Com(q)[1][0] + rFoot*q[0]

def GravityTorques(q):
    """joint torques of knee and hip that hold the posture q against gravity"""
    return np.linalg.lstsq(TS, Gradient(Potential, Angles(q)), rcond=None)[0]

def Equilibrium(knee):
    """the posture q with the knee angle knee, the body upright and the center of mass above the contact point"""
    def Q(phi1): return np.array([phi1, knee, -phi1-knee])
    phi1 = 0
    for it in range(20):
        phi1 -= ComOffset(Q(phi1))/((ComOffset(Q(phi1+1e-7))-ComOffset(Q(phi1)))/1e-7)
    return Q(phi1)

def CARE(A, B, Q, R):
    """the LQR gain of the continuous algebraic Riccati equation, by the stable eigenvectors of the Hamiltonian matrix"""
    n = A.shape[0]
    Ri = np.linalg.inv(R)
    w, V = np.linalg.eig(np.block([[A, -B@Ri@B.T], [-Q, -A.T]]))
    Vs = V[:, w.real < 0]
    P = np.real(Vs[n:]@np.linalg.inv(Vs[:n]))
    return Ri@B.T@P

def MomentumModel(q0):
    """the model linearized at the posture q0 with the state [phi1, knee, hip, p] and the inputs [knee rate, hip rate]:
    p is the angular momentum about the contact point, which only gravity changes"""
    M = Ti.T@MassMatrix(Angles(q0))@Ti
    Kg = Ti.T@Hessian(Potential, Angles(q0))@Ti
    A = np.zeros((4,4)); B = np.zeros((4,2))
    A[0,3] = 1/M[0,0]; B[0,:] = -M[0,1:]/M[0,0]
    B[1,0] = 1; B[2,1] = 1
    A[3,:3] = -Kg[0,:]
    return A, B

def FlightMomentumCoefficients(q, eps=1e-6):
    """a such that the angular momentum about the center of mass is a.dq/dt in the flight"""
    positions, com = Com(q)
    a = np.zeros(3)
    for j in range(3):
        positionsE, comE = Com(q+eps*np.eye(3)[j])
        omega = Ti[:,j] #the absolute rates of a unit rate of q_j
        for i in range(4):
            r = positions[i]-com; v = (positionsE[i]-comE-r)/eps
            a[j] += masses[i]*(r[0]*v[1]-r[1]*v[0]) + inertias[i]*omega[angleOfBody[i]]
    return a

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the parameters of the controller
pControl = 1000     #stiffness of the joint servos
dControl = 10       #damping of the joint servos
Ts = 0.001          #sampling time of the controller
kneeCrouch = 1.4    #the knee angle of the crouched posture, in which the robot balances and starts a hop
kneePush = 0.2      #the knee angle at the end of the push
tPush = 0.15        #the duration of the push
bodyPush = 0.12     #the body turns forward by this angle during the push
tLean = 0.25        #before the push, the robot starts to tip forward within this time ...
pLean = -0.2        #... to the angular momentum pLean about the contact point (negative: forward, in +y)
pLand = -0.27       #the angular momentum about the contact point at the touchdown: the robot lands moving forward
kneeLand = 1.0      #the knee angle of the landing posture
tHold = 0.025       #after the touchdown the joints hold their angles
tRecover = 0.7      #then the posture returns to the crouch, through the postures of equilibrium
tHops = [0.5, 2.0, 3.5, 5.0, 6.5] #the starts of the hops
vMax = 10           #limits of the joint rates on the ground and in the flight
vMaxFlight = 20
gapLiftOff = 0.0005 #the foot is in the air when its height above the ground exceeds this gap

#the weights of the LQR: foot angle, knee, hip, angular momentum, and the pitch angle of the body phi1+knee+hip
sBody = np.array([1,1,1,0])
QLQR = np.diag([120,10,10,4]) + 20*np.outer(sBody, sBody)
qCrouch = Equilibrium(kneeCrouch)
tauCrouch = GravityTorques(qCrouch)
K = CARE(*MomentumModel(qCrouch), Q=QLQR, R=np.eye(2))

#gain scheduling: the postures of equilibrium and their LQR gains for knee angles between the push and the crouch
kneeTable = np.linspace(0.3, 1.7, 15)
qTable = [Equilibrium(knee) for knee in kneeTable]
KTable = [CARE(*MomentumModel(q), Q=QLQR, R=np.eye(2)) for q in qTable]
def Scheduled(knee):
    """the posture of equilibrium, the LQR gain and the derivative of the posture by the knee angle, interpolated"""
    dKnee = kneeTable[1]-kneeTable[0]
    i = min(int((np.clip(knee, kneeTable[0], kneeTable[-1])-kneeTable[0])/dKnee), len(kneeTable)-2)
    w = np.clip((knee-kneeTable[i])/dKnee, 0, 1)
    return (1-w)*qTable[i]+w*qTable[i+1], (1-w)*KTable[i]+w*KTable[i+1], (qTable[i+1]-qTable[i])/dKnee

#%%++++++++++++++++++++++++++++++++++++++++++++++++
oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0,0,0], size=4)])
markerGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))

def CreateRobot(mbs, footContact, x, color):
    """a robot at the position x, crouched, with the foot contact 'rollingDisc' or 'cylinder'; returns a dict of its items"""
    phi = Angles(qCrouch)
    bodies = []
    for (inertia, position, angle, graphicsBody) in zip([inertiaFoot, inertiaLeg, inertiaFemoral, inertiaBody], Positions(phi), phi[angleOfBody],
            [graphics.Brick(size=[dFoot*1.1,0.7*rFoot,0.7*rFoot], color=graphics.color.lightred),
             graphics.Brick(size=[dLeg, dLeg, lLeg], color=graphics.color.steelblue),
             graphics.Brick(size=[dFemoral, dFemoral, lFemoral], color=graphics.color.lightgrey),
             graphics.Brick(size=bodySize, color=color)]):
        bodies += [mbs.CreateRigidBody(inertia=inertia, nodeType=exu.NodeType.RotationEulerParameters,
                                       referencePosition=[x, position[0]+rFoot*phi[0], position[1]], #the contact point at y=0
                                       referenceRotationMatrix=RotationMatrixX(angle), gravity=g, graphicsDataList=[graphicsBody])]
    [bFoot, bLeg, bFemoral, bBody] = bodies

    markerFoot = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFoot))
    if footContact == 'rollingDisc':
        nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0,0,0], numberOfDataCoordinates=3))
        oContact = mbs.AddObject(ObjectConnectorRollingDiscPenalty(markerNumbers=[markerGround, markerFoot], nodeNumber=nData,
                                 discRadius=rFoot, dryFriction=[friction]*2, dryFrictionProportionalZone=frictionZone,
                                 rollingViscousFriction=0.2, contactStiffness=cStiffness, contactDamping=cDamping,
                                 visualization=VObjectConnectorRollingDiscPenalty(discWidth=dFoot, color=graphics.color.blue)))
    else:
        #the axis of the cylinder is the local z axis of its marker: turned to the x axis of the foot
        mFootCylinder = mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFoot, localHT=HTrotateY(0.5*pi)))
        nData = mbs.AddNode(NodeGenericData(initialCoordinates=[0]*12, numberOfDataCoordinates=12))
        oContact = mbs.AddObject(ObjectContactCylinderTriangle(markerNumbers=[mFootCylinder, markerGround], nodeNumber=nData,
                                 cylinderRadius=rFoot, cylinderLength=dFoot,
                                 trianglePoints=exu.Vector3DList([[0,0,0],[1,0,0],[0,1,0]]), infinitePlane=True,
                                 contactStiffness=cStiffness, contactDamping=cDamping,
                                 dynamicFriction=friction, frictionProportionalZone=frictionZone, rollingViscousFriction=0.2,
                                 visualization=VObjectContactCylinderTriangle(show=True)))

    #the joints: the foot fixed to the leg, the knee and the hip about the x axis
    aR = 0.02
    aL = 0.1
    mbs.AddObject(GenericJoint(markerNumbers=[markerFoot, mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localHT=exu.HT(translation=[0,0,-0.5*lLeg])))],
                               constrainedAxes=[1,1,1,1,1,1], visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bLeg, localHT=exu.HT(translation=[0,0, 0.5*lLeg]))),
                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localHT=exu.HT(translation=[0,0,-0.5*lFemoral])))],
                               constrainedAxes=[1,1,1,0,1,1], visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bFemoral, localHT=exu.HT(translation=[0,0, 0.5*lFemoral]))),
                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=bBody, localHT=exu.HT(translation=[0,0,-0.5*dBody])))],
                               constrainedAxes=[1,1,1,0,1,1], visualization=VGenericJoint(axesRadius=aR, axesLength=aL)))
    #the planar joint: the body moves in the y-z plane and turns about x only; the thin foot would topple sideways
    mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=[x,0,0]))),
                                              mbs.AddMarker(MarkerBodyRigid(bodyNumber=bBody))],
                               constrainedAxes=[1,0,0,0,1,1], visualization=VGenericJoint(show=False)))

    #the joint servos as torsional spring-dampers about the x axes of the joints (the z axes of these markers), whose
    #offsets and velocity offsets the controller sets: the solver has their Jacobian, which torques computed from
    #sensors in a load user function do not give
    def MarkerX(body, z):
        return mbs.AddMarker(MarkerBodyRigid(bodyNumber=body, localHT=HomogeneousTransformation(RotationMatrixY(0.5*pi), [0,0,z])))
    oControlLeg = mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[MarkerX(bLeg, 0.5*lLeg), MarkerX(bFemoral, -0.5*lFemoral)],
                                stiffness=pControl, damping=dControl, visualization=VObjectConnectorTorsionalSpringDamper(show=False)))
    oControlFemoral = mbs.AddObject(ObjectConnectorTorsionalSpringDamper(markerNumbers=[MarkerX(bFemoral, 0.5*lFemoral), MarkerX(bBody, -0.5*dBody)],
                                    stiffness=pControl, damping=dControl, visualization=VObjectConnectorTorsionalSpringDamper(show=False)))

    #the sensors: the foot position (its height shows the flight), the force of the ground on the foot, the position
    #and the pitch angle of the body
    robot = {'oContact':oContact, 'oControlLeg':oControlLeg, 'oControlFemoral':oControlFemoral, 'bodies':bodies,
             'nodes':[mbs.GetObject(b)['nodeNumber'] for b in [bLeg, bFemoral, bBody]]}
    robot['sFootPosition'] = mbs.AddSensor(SensorBody(bodyNumber=bFoot, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    robot['sBodyPosition'] = mbs.AddSensor(SensorBody(bodyNumber=bBody, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
    robot['sBodyRotation'] = mbs.AddSensor(SensorBody(bodyNumber=bBody, outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
    if footContact == 'rollingDisc':
        #ForceLocal of the disc: lateral, longitudinal and normal in the frame of the contact point, the force on the disc
        robot['sContactForce'] = mbs.AddSensor(SensorObject(objectNumber=oContact, outputVariableType=exu.OutputVariableType.ForceLocal, storeInternal=True))
    else:
        #Force of the cylinder contact: the force on marker 0, the foot, in global coordinates
        robot['sContactForce'] = mbs.AddSensor(SensorObject(objectNumber=oContact, outputVariableType=exu.OutputVariableType.Force, storeInternal=True))
    return robot

#the robot with the rolling disc (green) at x=-0.4, the one with the cylinder (orange) at x=0.4
robots = [CreateRobot(mbs, 'rollingDisc', -0.4, graphics.color.green),
          CreateRobot(mbs, 'cylinder', 0.4, graphics.color.orange)]

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#the controller: the phases 'stance', 'lean', 'push' and 'flight' of each robot; the commanded joint angles qCmd of knee
#and hip are the integrated joint rates v
def SmoothStep01(x):
    """smooth step from 0 to 1 for x in [0,1], and its derivative"""
    x = min(max(x, 0), 1)
    return x*x*(3-2*x), 6*x*(1-x)

def BodyStates(robot):
    """positions, velocities and angular velocities (about x) of foot, leg, femoral and body"""
    def Out(b, variable): return np.array(mbs.GetObjectOutputBody(b, variable, [0,0,0]))
    return ([Out(b, exu.OutputVariableType.Position) for b in robot['bodies']],
            [Out(b, exu.OutputVariableType.Velocity) for b in robot['bodies']],
            [Out(b, exu.OutputVariableType.AngularVelocity)[0] for b in robot['bodies']])

def AngularMomentum(positions, velocities, omegas, point, velocity):
    """angular momentum about the x axis through point, which moves with velocity"""
    return sum(m*((p[1]-point[1])*(v[2]-velocity[2])-(p[2]-point[2])*(v[1]-velocity[1])) + I*w
               for p, v, w, m, I in zip(positions, velocities, omegas, masses, inertias))

def FlightTarget(q, x, L, com, vCom):
    """knee and hip x = [knee, hip] at the touchdown, such that the angular momentum about the contact point is pLand
    after the impact, with the body close to upright and the knee close to kneeLand; the leg turns with the change of
    the posture and with the conserved angular momentum L about the center of mass until the touchdown"""
    def Residuals(x):
        a = FlightMomentumCoefficients(np.array([q[0], x[0], x[1]]))
        qLand = np.array([q[0] - (a[1]*(x[0]-q[1]) + a[2]*(x[1]-q[2]))/a[0], x[0], x[1]])
        hCom = Com(qLand)[1][1] #the height of the center of mass at the touchdown
        tLand = (vCom[2] + np.sqrt(max(vCom[2]**2 + 2*gz*(com[2]-hCom), 0)))/gz
        qLand[0] += L/a[0]*tLand
        vzLand = min(vCom[2] - gz*tLand, -0.1)
        yCom = np.clip((pLand - L + mTotal*hCom*vCom[1])/(mTotal*vzLand), -0.1, 0.1) #the center of mass relative to the contact point
        return np.array([(ComOffset(qLand) - yCom)/0.005, qLand.sum()/0.25, (x[0]-kneeLand)/0.5])
    for it in range(6): #Gauss-Newton
        f = Residuals(x)
        J = np.array([(Residuals(x+1e-5*e)-f)/1e-5 for e in np.eye(2)]).T
        x = x - np.clip(np.linalg.lstsq(J, f, rcond=None)[0], -0.2, 0.2)
    return np.array([np.clip(x[0], 0.1, 1.6), x[1]])

for robot in robots:
    robot.update({'phase':'stance', 'tPhase':0, 'qCmd':qCrouch[1:].copy(), 'qTouchdown':qCrouch.copy()})

tNext = [0] #the next time of the controller
def PreStepControl(mbs, t):
    if t < tNext[0]-1e-10: return True
    tNext[0] += Ts
    for robot in robots:
        q = T@np.array([mbs.GetNodeOutput(n, exu.OutputVariableType.Rotation)[0] for n in robot['nodes']])
        positions, velocities, omegas = BodyStates(robot)
        gap = positions[0][2] - rFoot
        phase = robot['phase']
        if phase == 'stance' and any(abs(t-tHop+tLean) < 0.5*Ts for tHop in tHops):
            robot.update({'phase':'lean', 'tPhase':t})
        elif phase == 'lean' and t-robot['tPhase'] > tLean-0.5*Ts:
            robot.update({'phase':'push', 'tPhase':t, 'kneePush0':robot['qCmd'][0], 'bodyAngle0':q.sum()})
        elif phase in ['stance', 'lean', 'push'] and gap > gapLiftOff and t > 0.1:
            robot.update({'phase':'flight', 'tPhase':t, 'xFlight':q[1:].copy()})
        elif (phase == 'flight' and gap < 0) or (phase == 'push' and t-robot['tPhase'] > tPush+0.05):
            robot.update({'phase':'stance', 'tPhase':t, 'qTouchdown':q.copy()})

        if robot['phase'] in ['stance', 'lean']:
            p = AngularMomentum(positions, velocities, omegas, positions[0]-[0,0,rFoot], [0,0,0])
            x, dx = SmoothStep01((t-robot['tPhase'])/(tRecover if robot['phase'] == 'stance' else tLean))
            if robot['phase'] == 'stance':
                #LQR about a reference, which moves along the postures of equilibrium from the knee angle at the
                #touchdown to the crouch, with the gains scheduled by the knee angle; the error of the posture at the
                #touchdown and its angular momentum are caught by the feedback
                kneeTouchdown = np.clip(robot['qTouchdown'][1], kneeTable[0], kneeTable[-1])
                qRef, KRef, dqRef = Scheduled(kneeTouchdown + x*(kneeCrouch-kneeTouchdown))
                v = dqRef[1:]*(kneeCrouch-kneeTouchdown)*dx/tRecover - KRef@(np.hstack([q, p]) - np.hstack([qRef, 0]))
            else:
                #the reference of the angular momentum moves to pLean: the robot starts to tip forward
                qRef = qCrouch
                v = -K@(np.hstack([q, p]) - np.hstack([qCrouch, pLean*x]))
            v = np.clip(v, -vMax, vMax)
            if robot['phase'] == 'stance' and robot['tPhase'] > 0 and t-robot['tPhase'] < tHold: v = 0*v
            tau = GravityTorques(qRef)
        elif robot['phase'] == 'push':
            #the knee stretches at an accelerating rate, the hip turns the body forward by bodyPush
            s = min((t-robot['tPhase'])/tPush, 1)**2
            qPush = np.array([robot['kneePush0'] + (kneePush-robot['kneePush0'])*s, robot['bodyAngle0'] + bodyPush*s - q[0] - q[1]])
            v = (qPush - robot['qCmd'])/Ts
            tau = tauCrouch*(1-s)
        else:
            com = sum(m*p for m, p in zip(masses, positions))/mTotal
            vCom = sum(m*v for m, v in zip(masses, velocities))/mTotal
            L = AngularMomentum(positions, velocities, omegas, com, vCom)
            robot['xFlight'] = FlightTarget(q, robot['xFlight'], L, com, vCom)
            v = np.clip(20*(robot['xFlight'] - robot['qCmd']), -vMaxFlight, vMaxFlight)
            tau = np.zeros(2)
        robot['qCmd'] += v*Ts
        u = robot['qCmd'] + tau/pControl #the offset of the spring includes the torque against gravity
        mbs.SetObjectParameter(robot['oControlLeg'], 'offset', u[0])
        mbs.SetObjectParameter(robot['oControlFemoral'], 'offset', u[1])
        mbs.SetObjectParameter(robot['oControlLeg'], 'velocityOffset', v[0])
        mbs.SetObjectParameter(robot['oControlFemoral'], 'velocityOffset', v[1])
    return True
mbs.SetPreStepUserFunction(PreStepControl)

#%%++++++++++++++++++++++++++++++++++++++++++++++++
#simulate:
mbs.Assemble()

simulationSettings = exu.SimulationSettings() #takes currently set values or default values

tEnd = 8.5
h = 0.0002  #small step size to resolve the contact

simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.write= False
simulationSettings.solution.storeInternal = True
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = 0.002
simulationSettings.timeIntegration.verboseMode = 1

simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.6
simulationSettings.timeIntegration.generalizedAlpha.computeInitialAccelerations=True

SC.visualizationSettings.nodes.show = True
SC.visualizationSettings.nodes.drawSimplified  = False
SC.visualizationSettings.nodes.showBasis = True
SC.visualizationSettings.nodes.basisSize = 0.015

SC.visualizationSettings.openGL.light0.shadow = 0.25
SC.visualizationSettings.openGL.advanced.initialModelRotation = (RotationMatrixX(-1.3)@RotationMatrixZ(-1.2)).T.tolist() #a view from the side
SC.visualizationSettings.contact.show.cylinders = True

useGraphics = True
if useGraphics:
    SC.renderer.Start()
    SC.renderer.RestoreSavedState()
    SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)

if useGraphics:
    mbs.SolutionViewer()
    SC.renderer.Stop() #safely close rendering window!

    #the feet and bodies of both robots: the height of the foot center (rFoot on the ground), the normal force of the
    #ground (the third local component of the disc, the global z component of the cylinder), the height and the
    #pitch angle of the body
    [disc, cylinder] = robots
    mbs.PlotSensor(sensorNumbers=[disc['sFootPosition'], cylinder['sFootPosition']], components=[2,2],
                   labels=['foot z, rolling disc', 'foot z, cylinder'])
    mbs.PlotSensor(sensorNumbers=[disc['sContactForce'], cylinder['sContactForce']], components=[2,2],
                   labels=['normal force, rolling disc', 'normal force, cylinder'], newFigure=True)
    mbs.PlotSensor(sensorNumbers=[disc['sBodyPosition'], cylinder['sBodyPosition']], components=[2,2],
                   labels=['body z, rolling disc', 'body z, cylinder'], newFigure=True)
    mbs.PlotSensor(sensorNumbers=[disc['sBodyRotation'], cylinder['sBodyRotation']], components=[0,0],
                   labels=['body pitch, rolling disc', 'body pitch, cylinder'], newFigure=True)
