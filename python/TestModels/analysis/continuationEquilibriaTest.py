#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.analysis.nonlinear.ContinuationOfEquilibria by the pseudo arc length: the snap-through of a shallow
#           two-bar truss (von Mises truss) with its analytic load-deflection curve through both limit points and
#           the unstable part between them; the buckling of a clamped column of ANCF cable elements under an end load,
#           the branch point at the Euler load pi^2 EI/(4 L^2), and with a small transverse load the smooth path
#           compared with the elastica.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.beams import GenerateBeamElementsAlongLine
from exudyn.analysis import ContinuationOfEquilibria
from exudyn import cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the von Mises truss: an apex at height h on two springs of stiffness k to the supports at x = -a and a; the load F
#down on the apex; with u = h - w, the length L = sqrt(a^2 + u^2) of a bar: F = 2 k (L0/L - 1) u; the limit points
#where L^3 = L0 a^2
(a, h, k) = (1., 0.2, 1e4)
L0 = cMath.sqrt(a**2 + h**2)
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nApex = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, h]))
mbs.AddObject(MassPoint2D(nodeNumber=nApex, mass=1))
mApex = mbs.AddMarker(MarkerNodePosition(nodeNumber=nApex))
oGround = mbs.AddObject(ObjectGround())
for x in [-a, a]:
    mSupport = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=[x, 0, 0]))
    mbs.AddObject(SpringDamper(markerNumbers=[mSupport, mApex], stiffness=k, referenceLength=L0))
load = mbs.AddLoad(Force(markerNumber=mApex, loadVector=[0, 0, 0]))
sApex = mbs.AddSensor(SensorNode(nodeNumber=nApex, outputVariableType=exu.OutputVariableType.Displacement,
                                 storeInternal=True, writeToFile=False))
mbs.Assemble()

def SetForce(mbs, F):
    mbs.SetLoadParameter(load, 'loadVector', [0, -F, 0])

settings = exu.SimulationSettings()
result = ContinuationOfEquilibria(mbs, SetForce, 0., 100., stepSize=2., sensorNumbers=[sApex],
                                  simulationSettings=settings)
w = -result['sensorValues'][0][:, 1]
F = result['parameter']
u = h - w
FAnalytic = 2*k*(L0/np.sqrt(a**2 + u**2) - 1)*u
Lc = cMath.cbrt(L0*a**2)
uc = cMath.sqrt(Lc**2 - a**2)
Fmax = 2*k*(L0/Lc - 1)*uc
limits = [(p['parameter'], -p['coordinates'][1]) for p in result['specialPoints']]
exu.Print('von Mises truss:', len(F), 'points, the largest error of F', np.max(abs(F - FAnalytic)), '; limit points',
          limits, ', analytic F = +-', Fmax, 'at w =', h - uc, 'and', h + uc)
checks += [np.max(abs(F - FAnalytic)) < 1e-8*Fmax, w[-1] > 2*h, F[-1] > 100]
checks += [[p['type'] for p in result['specialPoints']] == ['limit', 'limit']]
checks += [abs(limits[0][0] - Fmax) < 1e-8*Fmax, abs(limits[1][0] + Fmax) < 1e-8*Fmax,
           abs(limits[0][1] - (h - uc)) < 1e-8, abs(limits[1][1] - (h + uc)) < 1e-8]
unstable = result['unstableDirections']
checks += [np.all(unstable[(w < h - uc) | (w > h + uc)] == 0), np.all(unstable[(w > h - uc) & (w < h + uc)] == 1)]
checks += [settings.staticSolver.useLoadFactor == True, settings.linearSolver.scaleConstraints == True] #set back
checks += [mbs.systemData.GetSystemState(exu.ConfigurationType.Initial)[0][1] == 0.] #the initial values unchanged

#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a column clamped at x = 0 by coordinate constraints, the load -P along the axis at its free end, optionally with a
#small transverse load imperfection*P
(L, EI, EA) = (1., 1., 1e4)
Pcr = np.pi**2*EI/(4*L**2) #the Euler load of the clamped column

def Column(imperfection):
    SC.Reset()
    mbs = SC.AddSystem()
    cable = ObjectANCFCable2D(massPerLength=1, bendingStiffness=EI, axialStiffness=EA)
    beam = GenerateBeamElementsAlongLine(mbs, [0, 0, 0], [L, 0, 0], 8, cable, groundConstraintsStart=[1, 1, 0, 1])
    nTip = beam['nodes'][-1]
    load = mbs.AddLoad(Force(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nTip)), loadVector=[0, 0, 0]))
    sTip = mbs.AddSensor(SensorNode(nodeNumber=nTip, outputVariableType=exu.OutputVariableType.Coordinates,
                                    storeInternal=True, writeToFile=False))
    mbs.Assemble()
    def SetForce(mbs, P):
        mbs.SetLoadParameter(load, 'loadVector', [-P, imperfection*P, 0])
    return ContinuationOfEquilibria(mbs, SetForce, 0., 2*Pcr, stepSize=0.2, coordinateScale=0.1, sensorNumbers=[sTip])

result = Column(0.)
points = result['specialPoints']
exu.Print('column:', [(p['type'], p['parameter']) for p in points], ', Euler load', Pcr)
checks += [len(points) == 1 and points[0]['type'] == 'branch' and abs(points[0]['parameter']/Pcr - 1) < 1e-3]
checks += [result['algebraicCoordinates'].shape[1] == 3] #the constraints of the clamping

#the elastica: P/Pcr = (2 K(k)/pi)^2 with k = sin(alpha/2) for the rotation alpha of the end; K by the
#arithmetic-geometric mean
def EllipticK(k):
    (a, b) = (1., cMath.sqrt(1 - k**2))
    for i in range(30):
        (a, b) = (0.5*(a + b), cMath.sqrt(a*b))
    return np.pi/(2*a)

result = Column(1e-3)
q = result['sensorValues'][0] #the coordinates of the end [x, y, x', y']
alpha = cMath.atan2(q[:, 3], 1 + q[:, 2])
large = alpha > 1. #where the imperfection does not count
ratio = result['parameter'][large]/Pcr
elastica = np.array([(2*EllipticK(cMath.sin(angle/2))/np.pi)**2 for angle in alpha[large]])
exu.Print('column with an imperfection:', len(alpha), 'points, the end rotated by', alpha[-1], 'at P/Pcr =',
          result['parameter'][-1]/Pcr, '; the largest error against the elastica', np.max(abs(ratio - elastica)))
checks += [len(result['specialPoints']) == 0, np.all(result['unstableDirections'] == 0), alpha[-1] > 1.5]
checks += [np.max(abs(ratio - elastica)) < 2e-3]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of continuationEquilibriaTest=', testResult)
exu.sys['testResult'] = testResult
