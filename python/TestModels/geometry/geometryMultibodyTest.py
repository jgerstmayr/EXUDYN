#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry on netgen.occ: the multibody model of an assembly built in the script (CreateMultibodyModel):
#           a shaft in two bearing blocks with clearance (fixed as ground), an arm pressed on the shaft and a pin
#           on the arm (tied: one body with the shaft), a link on the pin with clearance, a bob in a socket of the
#           link with clearance; the bodies, masses and joints against the drawing (the two bearings give one
#           revolute joint), the densities per part, a pair changed to 'contact' (skipped); the switches of the
#           couplings on a machine: a shaft with a shoulder in a bearing drawn as one ring, a cover held by a screw
#           in a clearance hole, which gives one rotating shaft with couplings='machine' and nothing moving without;
#           the double pendulum with a spherical bob swings under gravity. The result is the sum of the coordinates
#           of the bob at the end plus the number of failed checks.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
import numpy as np
import netgen.occ #noqa: F401 - needs netgen; the test suite skips the model without it
import exudyn.geometry as eg
import exudyn.cMath as cMath
from exudyn.itemInterface import SensorBody

testIsActive = exu.sys.get('testIsActive', False)   #True only while a runner runs this file
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('geometryMultibodyTest: FAILED: ' + message)
        failed += 1

def Near(a, b, tol=1e-9):
    return np.max(np.abs(np.array(a, dtype=float) - np.array(b, dtype=float))) <= tol*max(1., np.max(np.abs(b)))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the assembly: x is the axis of the shaft, the pendulum hangs in -z
r, c = 0.01, 0.0002 #the radius of the shaft, the radial clearance of the bearings and the link
xAxis = [1, 0, 0]
def Block(x0, name):
    return eg.Box([x0, -0.02, -0.02], [x0 + 0.02, 0.02, 0.02], name=name) - eg.Cylinder([x0, 0, 0], xAxis, r + c, 0.02)
baseLeft, baseRight = Block(-0.06, 'baseLeft'), Block(0.04, 'baseRight')
shaft = eg.Cylinder([-0.07, 0, 0], xAxis, r, 0.14, name='shaft')
arm = eg.Box([-0.01, -0.015, -0.15], [0.01, 0.015, 0.015], name='arm') - eg.Cylinder([-0.01, 0, 0], xAxis, r, 0.02)
pin = eg.Cylinder([0.01, 0, -0.13], xAxis, 0.005, 0.035, name='pin')         #its end face on the side of the arm
link = (eg.Box([0.02, -0.01, -0.27], [0.04, 0.01, -0.12], name='link') - eg.Cylinder([0.02, 0, -0.13], xAxis, 0.005 + c, 0.02)
        - eg.Sphere([0.03, 0, -0.27], 0.0081))                               #the socket at the lower end
bob = eg.Sphere([0.03, 0, -0.27], 0.008, name='bob') + eg.Cylinder([0.03, 0, -0.27], [0, 0, -1], 0.003, 0.06)
asm = eg.Assembly([baseLeft, baseRight, shaft, arm, pin, link, bob], name='pendulum')

pairs = asm.ContactPairs(clearance=0.0005)
exu.Print(asm.DescribePairs(pairs))
couplings = sorted((*sorted(p['names']), p['coupling']) for p in pairs)
Check(couplings == sorted([('baseLeft', 'shaft', 'revolute'), ('baseRight', 'shaft', 'revolute'), ('arm', 'shaft', 'tie'),
                           ('arm', 'pin', 'tie'), ('link', 'pin', 'revolute'), ('bob', 'link', 'spherical')]),
      'the pairs of the assembly: ' + str(couplings))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the multibody model
SC = exu.SystemContainer()
mbs = SC.AddSystem()
rho = 7850.
gravity = [0, -9.81, 0] #across the hanging pendulum, so that it swings
model = eg.CreateMultibodyModel(mbs, asm, density={'bob': 2000., '*': rho}, pairs=pairs, ground='base*',
                                gravity=gravity)
exu.Print(model['text'])
bodies = model['bodies']
names = [b['name'] for b in bodies]
Check(sorted(names) == ['arm+shaft+pin', 'bob', 'link'], 'the bodies: ' + str(names))
(iCrank, iLink, iBob) = [names.index(n) for n in ['arm+shaft+pin', 'link', 'bob']] #the bodies are ordered by their solids
Check(model['ground'] is not None and model['ground']['solids'].Names() == ['baseLeft', 'baseRight'], 'the ground solids')
volumes = {g.name: g.Volume() for g in [shaft, arm, pin, link, bob]}
Check(Near(bodies[iCrank]['mass'], rho*(volumes['shaft'] + volumes['arm'] + volumes['pin'])), 'the mass of the crank')
Check(Near(bodies[iBob]['mass'], 2000.*volumes['bob']), 'the mass of the bob, of its own density')
joints = model['joints']
jointList = sorted((j['type'], sorted(j['bodies'])) for j in joints)
Check(jointList == sorted([('revolute', [-1, iCrank]), ('revolute', sorted([iCrank, iLink])), ('spherical', sorted([iLink, iBob]))]),
      'the joints: ' + str(jointList))
joints = sorted(joints, key=lambda j: (j['type'], min(j['bodies']))) #ground-crank, crank-link, link-bob
Check(len(joints[0]['pairs']) == 2 and Near(joints[0]['point'], [0, 0, 0], 1e-12) and Near(np.abs(joints[0]['axis']), xAxis),
      'one revolute joint of the two bearings, between them')
Check(Near(joints[1]['point'], [0.03, 0, -0.13], 1e-12) and Near(joints[2]['point'], [0.03, 0, -0.27], 1e-12),
      'the points of the joints at the pin and the bob')
Check(model['skipped'] == [], 'nothing skipped')

#a pair changed in the script: the bob in contact only, not joined
pairs2 = [dict(p) for p in pairs]
for p in pairs2:
    if p['coupling'] == 'spherical':
        p['coupling'] = 'contact'
mbs2 = exu.SystemContainer().AddSystem()
model2 = eg.CreateMultibodyModel(mbs2, asm, density=rho, pairs=pairs2, ground=asm.Solids(name='base*'))
Check(len(model2['joints']) == 2 and len(model2['skipped']) == 1 and 'contact' in model2['skipped'][0][1],
      'a contact pair is skipped')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the switches of the couplings: a shaft with a shoulder in a bearing (one ring, pressed into the housing), a cover
#screwed on the housing through a clearance hole
zAxis = [0, 0, 1]
housing = (eg.Box([-0.04, -0.04, -0.03], [0.04, 0.04, 0.], name='housing') - eg.Cylinder([0, 0, -0.03], zAxis, 0.02, 0.03)
           - eg.Cylinder([0.03, 0.03, -0.01], zAxis, 0.003, 0.01))                    #the bore and a tapped hole
bearing = eg.Cylinder([0, 0, -0.02], zAxis, 0.02, 0.01, name='bearing') - eg.Cylinder([0, 0, -0.02], zAxis, 0.01, 0.01)
shaft = eg.Cylinder([0, 0, -0.025], zAxis, 0.01, 0.075, name='shaft') + eg.Cylinder([0, 0, -0.01], zAxis, 0.014, 0.01)
cover = eg.Box([0.02, 0.02, 0.], [0.04, 0.04, 0.005], name='cover') - eg.Cylinder([0.03, 0.03, 0.], zAxis, 0.0033, 0.005)
screw = eg.Cylinder([0.03, 0.03, -0.008], zAxis, 0.003, 0.013, name='screw') + eg.Cylinder([0.03, 0.03, 0.005], zAxis, 0.005, 0.003)
machine = eg.Assembly([housing, bearing, shaft, cover, screw], name='machine')
def Couplings(pairs):
    return sorted((*sorted(p['names']), p['kind'], p['coupling']) for p in pairs)
fixed = [('bearing', 'housing', 'cylindrical', 'tie'), ('housing', 'screw', 'cylindrical', 'tie'),
         ('cover', 'housing', 'planar', 'tie'), ('cover', 'screw', 'planar', 'tie')]
mPairs = machine.ContactPairs(clearance=0.0005)
Check(Couplings(mPairs) == sorted(fixed + [('bearing', 'shaft', 'cylindrical', 'tie'), ('bearing', 'shaft', 'planar', 'tie'),
                                           ('cover', 'screw', 'cylindrical', 'revolute')]),
      'the default couplings of the machine: ' + str(Couplings(mPairs)))
mModel = eg.CreateMultibodyModel(exu.SystemContainer().AddSystem(), machine, rho, pairs=mPairs, ground='housing')
Check(len(mModel['bodies']) == 0, 'the default couplings tie the shaft to the housing')
mPairs = machine.ContactPairs(clearance=0.0005, couplings='machine')
exu.Print(machine.DescribePairs(mPairs))
Check(Couplings(mPairs) == sorted(fixed + [('bearing', 'shaft', 'cylindrical', 'revolute'),
                                           ('bearing', 'shaft', 'planar', 'contact'), ('cover', 'screw', 'cylindrical', 'tie')]),
      "the couplings of the machine with couplings='machine': " + str(Couplings(mPairs)))
mModel = eg.CreateMultibodyModel(exu.SystemContainer().AddSystem(), machine, rho, pairs=mPairs, ground='housing')
exu.Print(mModel['text'])
Check([b['name'] for b in mModel['bodies']] == ['shaft'] and len(mModel['joints']) == 1 and
      mModel['joints'][0]['type'] == 'revolute' and Near(np.abs(mModel['joints'][0]['axis']), zAxis),
      'the shaft rotates in the bearing')
cylinders = [c for c in Couplings(machine.ContactPairs(clearance=0.0005, couplings={'cylinder': 'revolute'}))
             if c[2] == 'cylindrical']
Check(cylinders == [('bearing', 'housing', 'cylindrical', 'revolute'), ('bearing', 'shaft', 'cylindrical', 'revolute'),
                    ('cover', 'screw', 'cylindrical', 'revolute'), ('housing', 'screw', 'cylindrical', 'revolute')],
      'all cylinders revolute: ' + str(cylinders))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the pendulum swings
oBob = bodies[iBob]['objectNumber']
sBob = mbs.AddSensor(SensorBody(bodyNumber=oBob, outputVariableType=exu.OutputVariableType.Position,
                                    storeInternal=True))
mbs.Assemble()
simulationSettings = exu.SimulationSettings()
tEnd, h = 0.5, 1e-3
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.verboseMode = 0
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.solution.file.write = not testIsActive
mbs.SolveDynamic(simulationSettings)
if not testIsActive:
    mbs.SolutionViewer()

#the bob keeps its distance from the socket of the link
def Reference(oBody):
    return np.array(mbs.GetNodeOutput(mbs.GetObject(oBody)['nodeNumber'], exu.OutputVariableType.Position,
                                      exu.ConfigurationType.Reference))
oLink = bodies[iLink]['objectNumber']
pBob = mbs.GetSensorValues(sBob)
pSocket = mbs.GetObjectOutputBody(oLink, exu.OutputVariableType.Position, localPosition=joints[2]['point'] - Reference(oLink))
exu.Print('bob at', pBob)
Check(abs(cMath.norm(pBob - pSocket) - cMath.norm(Reference(oBob) - joints[2]['point'])) < 1e-6,
      'the bob stays at its distance from the socket')
Check(cMath.norm(pBob - Reference(oBob)) > 0.1, 'the pendulum swung')

u = float(np.sum(pBob)) + failed
exu.Print('failed checks:', failed)
exu.Print('solution of geometryMultibodyTest=', u)
exu.sys['testResult'] = u
