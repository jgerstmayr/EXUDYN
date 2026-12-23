#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The temperature of ObjectJournalBearing: exudyn.machines.VogelParameters of an ISO VG 46 oil against its
#           kinematic viscosities at 40 °C and 100 °C and against the equation of Ubbelohde and Walther (ASTM D341);
#           the viscosity of viscosityTemperature at the parameter temperature; the side flow of the short bearing
#           (Info sideFlow) against the axial flow of the pressure at both ends, integrated over the film; the lumped
#           thermal model of a temperatureNode for a journal held at an eccentricity at a constant speed (a constant
#           power loss) against the analytic solution T_ss + (T0 - T_ss) exp(-t/tau); a loaded journal in a bearing
#           with the viscosity of Vogel heats up, its oil becomes thinner and its film thinner.
#           The result is the sum of the checks and of characteristic values.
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
from exudyn import cUtilities
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.machines import VogelParameters, VogelViscosity, WaltherViscosity, JournalBearingState, EccentricityFromSommerfeld, AttitudeAngle
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
OV = exu.OutputVariableType
Short, Long = exu.JournalBearingModel.Short, exu.JournalBearingModel.Long
kelvin = 273.15

def RelativeError(value, reference):
    return abs(value - reference)/abs(reference)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#an ISO VG 46 oil of the viscosity index 100: 46 mm^2/s at 40 °C, 6.8 mm^2/s at 100 °C, 870 kg/m^3
nu40, nu100, rho = 46e-6, 6.8e-6, 870.
vogel = VogelParameters(nu40, nu100, rho)
exu.Print('VogelParameters of ISO VG 46: A =', vogel[0], 'Pa s, B =', vogel[1], 'K, C =', vogel[2], 'K')
errorData = max(RelativeError(VogelViscosity(40 + kelvin, vogel), rho*nu40), RelativeError(VogelViscosity(100 + kelvin, vogel), rho*nu100),
                RelativeError(WaltherViscosity(40 + kelvin, nu40, nu100), nu40), RelativeError(WaltherViscosity(100 + kelvin, nu40, nu100), nu100))
temperatures = np.linspace(40, 100, 61) + kelvin
errorWalther = np.max(np.abs(VogelViscosity(temperatures, vogel)/(rho*WaltherViscosity(temperatures, nu40, nu100)) - 1))
exu.Print('Vogel against the data at 40 and 100 C:', errorData, '; against Walther between them:', errorWalther)
#C of Vogel is about -95 °C for mineral oils; the viscosity halves per about 15 K near 50 °C
checks += [errorData < 1e-12, errorWalther < 2e-3, abs(vogel[2] - kelvin + 95) < 10]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a bearing at a state, the journal at eps c in the direction angle0, moving radially at eps_t c and turning at omega
R, c, L = 0.02, 2e-5, 0.01
angle0 = 0.3
ur = np.array([cMath.cos(angle0), cMath.sin(angle0), 0])
def Bearing(eps, eps_t, omega, **kwargs):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(eps*c*ur) + eulerParameters0,
                                       initialVelocities=list(eps_t*c*ur) + list(AngularVelocity2EulerParameters_t([0, 0, omega], eulerParameters0))))
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))
    oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)),
                                                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))],
                                                  journalRadius=R, bearingRadius=R + c, bearingLength=L, **kwargs))
    mbs.Assemble()
    return mbs, oBearing

#the viscosity of the temperature: Info and JournalBearingState; a hotter film carries less
errorViscosity = 0
forces = []
for T in [40 + kelvin, 80 + kelvin]:
    mbs, oBearing = Bearing(0.5, 0, 200, viscosity=1, viscosityTemperature=vogel, temperature=T)
    state = JournalBearingState(mbs, oBearing)
    reference = Bearing(0.5, 0, 200, viscosity=VogelViscosity(T, vogel))
    forces += [cMath.norm(mbs.GetObjectOutput(oBearing, OV.Force))]
    errorViscosity = max(errorViscosity, RelativeError(state['viscosity'], VogelViscosity(T, vogel)), state['temperature'] - T,
                         cMath.norm(mbs.GetObjectOutput(oBearing, OV.Force) - reference[0].GetObjectOutput(reference[1], OV.Force))/forces[-1],
                         RelativeError(mbs.GetObjectOutput(oBearing, OV.Torque)[2], reference[0].GetObjectOutput(reference[1], OV.Torque)[2]))
exu.Print('the viscosity of the temperature in the film, the force and the torque, relative error:', errorViscosity,
          '; the force at 80 C / at 40 C:', forces[1]/forces[0])
checks += [errorViscosity < 1e-13, abs(forces[1]/forces[0] - VogelViscosity(80 + kelvin, vogel)/VogelViscosity(40 + kelvin, vogel)) < 1e-12]

#the side flow of the short bearing: the oil leaving the region of positive pressure at both axial ends,
#2 int h^3/(12 mu) |dp/dz| R dtheta with p = p_mid (1 - 4 z^2/L^2), against Info; in the steady state eps omega R c L
mu = 0.02
xGauss, wGauss = np.polynomial.legendre.leggauss(40)
def SideFlowQuadrature(eps, eps_t, w, filmBoundary):
    result = 0
    if filmBoundary == exu.JournalBearingFilm.ZeroPressure: #the region of positive pressure [theta1, theta1 + pi]
        theta1 = cMath.atan2(2*eps_t, w*eps)
    else: #the half of the circumference from the largest gap in the direction of rotation
        theta1 = 0 if w >= 0 else np.pi
    edges = np.linspace(theta1, theta1 + np.pi, 21)
    for a, b in zip(edges[:-1], edges[1:]):
        theta = 0.5*(a + b) + 0.5*(b - a)*xGauss
        p = cUtilities.JournalBearingPressure(theta, eps, eps_t, w, R, c, L, mu, Short, filmBoundary)
        h = c*(1 + eps*cMath.cos(theta))
        result += 0.5*(b - a)*np.sum(wGauss*h**3/(12*mu)*4*p/L*R)
    return 2*result

errorSideFlow = 0
errorSteadyFlow = 0
for (eps, eps_t, omega) in [(0.3, 0, 100), (0.7, 0, -100), (0.6, 2, 100), (0.5, -5, 50), (0.4, 3, 0)]:
    for filmBoundary in [exu.JournalBearingFilm.ZeroPressure, exu.JournalBearingFilm.FixedPiFilm]:
        if omega == 0 and filmBoundary == exu.JournalBearingFilm.FixedPiFilm: continue
        mbs, oBearing = Bearing(eps, eps_t*eps, omega, viscosity=mu, filmBoundary=filmBoundary)
        sideFlow = mbs.GetObjectOutput(oBearing, OV.Flow)
        if filmBoundary == exu.JournalBearingFilm.ZeroPressure or eps_t == 0: #FixedPiFilm: the pressure is not limited to the positive part
            errorSideFlow = max(errorSideFlow, RelativeError(sideFlow, SideFlowQuadrature(eps, eps_t*eps, omega, filmBoundary)))
        if eps_t == 0:
            errorSteadyFlow = max(errorSteadyFlow, RelativeError(sideFlow, eps*abs(omega)*R*c*L))
mbs, oBearing = Bearing(0.5, 0, 100, viscosity=mu, bearingModel=Long)
longFlow = mbs.GetObjectOutput(oBearing, OV.Flow)
exu.Print('side flow against the quadrature of the axial flow:', errorSideFlow, '; steady against eps omega R c L:', errorSteadyFlow,
          '; long bearing:', longFlow)
checks += [errorSideFlow < 1e-12, errorSteadyFlow < 1e-14, longFlow == 0]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the lumped thermal model: a journal held at the eccentricity eps0 c, turning at omega0 (planar rigid body, its
#coordinates prescribed), the constant viscosity mu: the power loss P and the side flow Q are constant, so that
#C T_t = P - alphaA (T - T_amb) - rho c_p Q (T - T_in) has T = T_ss + (T0 - T_ss) exp(-t/tau)
eps0, omega0 = 0.6, 300.
heatCapacity, heatTransfer, cp = 50., 2., 1900.
Tamb, Tin, T0 = 20 + kelvin, 40 + kelvin, 30 + kelvin
def DrivenJournal(mbs, viscosityParameters, load=None):
    """the journal: a planar rigid body; without load at eps0 c on the x axis, with a load free in x, y, starting at
    its steady state at the initial temperature; turning at omega0; a bearing with a temperatureNode; returns the
    bearing and the temperature node"""
    oGround = mbs.CreateGround()
    position = [eps0*c, 0]
    if load is not None:
        mu0 = VogelViscosity(T0, viscosityParameters['viscosityTemperature'])
        eps = EccentricityFromSommerfeld(load/(2*R*L)*(c/R)**2/(mu0*omega0), L/(2*R))
        beta = AttitudeAngle(eps)
        position = [eps*c*cMath.sin(beta), -eps*c*cMath.cos(beta)]
    nJournal = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[0, 0, 0], initialCoordinates=position + [0],
                                           initialVelocities=[0, 0, omega0]))
    oJournal = mbs.AddObject(ObjectRigidBody2D(nodeNumber=nJournal, mass=1, inertia=0.5*R**2))
    nGround = mbs.AddNode(NodePointGround())
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    for coordinate in ([0, 1] if load is None else []):
        mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nJournal, coordinate=coordinate))],
                                           offset=eps0*c if coordinate == 0 else 0))
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nJournal, coordinate=2))],
                                       velocityLevel=True, offset=omega0))
    if load is not None:
        mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerBodyPosition(bodyNumber=oJournal)), loadVector=[0, -load, 0]))
    nTemperature = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0], initialCoordinates=[T0], numberOfODE1Coordinates=1))
    oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oJournal)),
                                                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))],
                                                  journalRadius=R, bearingRadius=R + c, bearingLength=L, **viscosityParameters,
                                                  temperatureNode=nTemperature, heatCapacity=heatCapacity, heatTransfer=heatTransfer,
                                                  ambientTemperature=Tamb, oilInletTemperature=Tin, oilDensity=rho, oilHeatCapacity=cp))
    return oBearing, nTemperature

SC = exu.SystemContainer()
mbs = SC.AddSystem()
oBearing, nTemperature = DrivenJournal(mbs, {'viscosity': mu})
sTemperature = mbs.AddSensor(SensorObject(objectNumber=oBearing, outputVariableType=OV.Temperature, storeInternal=True))
mbs.Assemble()
info = mbs.GetObjectOutput(oBearing, OV.Info)
P, Q = info[8], mbs.GetObjectOutput(oBearing, OV.Flow)
transfer = heatTransfer + rho*cp*Q
Tss = (P + heatTransfer*Tamb + rho*cp*Q*Tin)/transfer
tau = heatCapacity/transfer
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 400
simulationSettings.timeIntegration.endTime = 2*tau
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-12
simulationSettings.solution.file.write = False
simulationSettings.solution.sensors.writePeriod = tau/20
mbs.SolveDynamic(simulationSettings)
data = mbs.GetSensorStoredData(sTemperature)
analytic = np.array([Tss + (T0 - Tss)*cMath.exp(-t/tau) for t in data[:, 0]])
errorThermal = np.max(np.abs(data[:, 1] - analytic))/abs(Tss - T0)
errorSteady = 0 #the right-hand side vanishes at the steady temperature: the coordinate set to Tss
mbs.SetNodeParameter(nTemperature, 'initialCoordinates', [Tss])
exu.Print('thermal model: P =', P, 'W, Q =', Q, 'm^3/s, T_ss =', Tss - kelvin, 'C, tau =', tau, 's; the temperature against the',
          'analytic solution, relative to T_ss - T0:', errorThermal)
checks += [errorThermal < 1e-4, data[-1, 1] < Tss and data[-1, 1] > T0 + 0.8*(Tss - T0)]

#a loaded journal at a constant speed with the viscosity of Vogel heats up from 30 °C: thinner oil, thinner film
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oHeated, nHeated = DrivenJournal(mbs, {'viscosity': 0, 'viscosityTemperature': vogel}, load=3000.)
sInfo = mbs.AddSensor(SensorObject(objectNumber=oHeated, outputVariableType=OV.Info, storeInternal=True))
sHeated = mbs.AddSensor(SensorObject(objectNumber=oHeated, outputVariableType=OV.Temperature, storeInternal=True))
sFlow = mbs.AddSensor(SensorObject(objectNumber=oHeated, outputVariableType=OV.Flow, storeInternal=True))
mbs.Assemble()
simulationSettings.timeIntegration.numberOfSteps = 40000
simulationSettings.timeIntegration.endTime = 40.
simulationSettings.solution.sensors.writePeriod = 1.
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
mbs.SolveDynamic(simulationSettings)
info = mbs.GetSensorStoredData(sInfo)[:, 1:]
temperature = mbs.GetSensorStoredData(sHeated)[:, 1]
sideFlow = mbs.GetSensorStoredData(sFlow)[:, 1]
iStart = 0
state = JournalBearingState(mbs, oHeated)
#the steady balance at the end: P = alphaA (T - T_amb) + rho c_p Q (T - T_in), slowly changing
balance = (info[-1, 8] - heatTransfer*(temperature[-1] - Tamb) - rho*cp*sideFlow[-1]*(temperature[-1] - Tin))/info[-1, 8]
exu.Print('heated bearing: T', temperature[iStart] - kelvin, '->', temperature[-1] - kelvin, 'C, viscosity', info[iStart, 11], '->',
          info[-1, 11], 'Pa s, h0', info[iStart, 6], '->', info[-1, 6], 'm, eps', info[iStart, 0], '->', info[-1, 0],
          '; the heat balance at the end, relative:', balance)
checks += [temperature[-1] > temperature[iStart] + 5, info[-1, 11] < 0.8*info[iStart, 11], info[-1, 6] < info[iStart, 6],
           RelativeError(info[-1, 11], VogelViscosity(temperature[-1], vogel)) < 1e-12, abs(balance) < 0.05,
           RelativeError(state['temperature'], temperature[-1]) < 1e-12]

u = sum(checks) + vogel[0]*1e4 + (Tss - kelvin)/100 + (temperature[-1] - kelvin)/100 + info[-1, 0]
exu.Print('checks:', checks)
exu.Print('solution of journalBearingTemperatureTest=', u)
exu.sys['testResult'] = u
