#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The friction torque and the outputs of ObjectJournalBearing (#4115): the torque of the centered journal
#           equals Petroff's -2 pi mu R^3 L omega/c, half of it with cavitatedShear=0; off the center the torque is
#           the Couette shear over the film and, weighted by cavitatedShear, over the cavitated region, and the moment
#           -e/2 Ft of the film force, checked against a quadrature of 1/h over the film; the output Info against the
#           closed forms of the steady state (Sommerfeld number, attitude angle) and against
#           exudyn.machines.JournalBearingState; exudyn.cUtilities.JournalBearingPressure against the pressure of the
#           models; the outputs DisplacementLocal and ForceLocal; the default names of the values of Info in the
#           legends of PlotSensor and of a scope; two free bodies, a journal turning in a bearing body, exchange angular
#           momentum by the friction torque while the total angular momentum stays constant.
#           The result is the sum of the checks and of the angular velocities of the free bodies at the end.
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
from exudyn.machines import SommerfeldNumber, AttitudeAngle, JournalBearingState
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

R, c, L, mu = 0.02, 1e-4, 0.01, 0.04 #journal radius, clearance, bearing length, viscosity
checks = []
Short, Long = exu.JournalBearingModel.Short, exu.JournalBearingModel.Long
OV = exu.OutputVariableType

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a bearing at a state: the journal at the eccentricity eps c in the direction angle0, moving radially at eps_t c,
#turning at omega about z; the bearing fixed; the outputs of the initial state
angle0 = 0.3
def Bearing(model, eps, eps_t, omega, cavitatedShear=1., filmBoundary=exu.JournalBearingFilm.ZeroPressure):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    ur = np.array([cMath.cos(angle0), cMath.sin(angle0), 0])
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=list(eps*c*ur) + eulerParameters0,
                                       initialVelocities=list(eps_t*c*ur) + list(AngularVelocity2EulerParameters_t([0, 0, omega], eulerParameters0))))
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))
    oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)),
                                                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))],
                                                  journalRadius=R, bearingRadius=R + c, bearingLength=L, viscosity=mu,
                                                  bearingModel=model, filmBoundary=filmBoundary, cavitatedShear=cavitatedShear))
    mbs.Assemble()
    outputs = {variable: np.array(mbs.GetObjectOutput(oBearing, variable)) for variable in
               [OV.Displacement, OV.DisplacementLocal, OV.Force, OV.ForceLocal, OV.Torque, OV.Info, OV.Pressure, OV.Flow]}
    return mbs, oBearing, outputs

def RelativeError(value, reference):
    return abs(value - reference)/abs(reference)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#Petroff: the centered journal; with cavitatedShear=0 only the half of the film shears
omega = 100.
petroff = -2*np.pi*mu*R**3*L*omega/c
errorPetroff = 0
for model in [Short, Long]:
    for kappa in [1., 0.]:
        torque = Bearing(model, 0, 0, omega, kappa)[2][OV.Torque]
        errorPetroff = max(errorPetroff, RelativeError(torque[2], petroff*(1 + kappa)/2), cMath.norm(torque[:2])/abs(petroff))
exu.Print('the torque of the centered journal against Petroff, relative error:', errorPetroff)
checks += [errorPetroff < 1e-13]

#the torque off the center: -mu omega R^3 L/c (If + kappa (2 pi/sqrt(1-eps^2) - If)) - e/2 Ft, If the integral of
#R/h = 1/(1 + eps cos) over the film [theta1, theta1 + pi], theta1 = atan2(b, a) of the pressure a sin - b cos
xGauss, wGauss = np.polynomial.legendre.leggauss(40)
def FilmIntegral(theta1, eps):
    result = 0
    edges = np.linspace(theta1, theta1 + np.pi, 21)
    for a, b in zip(edges[:-1], edges[1:]):
        theta = 0.5*(a + b) + 0.5*(b - a)*xGauss
        result += 0.5*(b - a)*np.sum(wGauss/(1 + eps*cMath.cos(theta)))
    return result

errorTorque = 0
for model in [Short, Long]:
    for eps in [0.1, 0.6, 0.95]:
        for (omega, eps_t) in [(100, 0), (-100, 0), (100, 3), (100, -20), (0, 1)]:
            for kappa in [1., 0.4, 0.]:
                mbs, oBearing, outputs = Bearing(model, eps, eps_t*eps, omega, kappa)
                a = omega*eps if model == Short else omega*eps/(2 + eps**2)
                b = 2*eps_t*eps if model == Short else eps_t*eps
                If = FilmIntegral(cMath.atan2(b, a), eps)
                Ft = outputs[OV.ForceLocal][1]
                torque = -mu*omega*R**3*L/c*(If + kappa*(2*np.pi/np.sqrt(1 - eps**2) - If)) - 0.5*eps*c*Ft
                errorTorque = max(errorTorque, abs(outputs[OV.Torque][2] - torque)/max(abs(torque), abs(petroff)*1e-3))
exu.Print('the friction torque off the center against the quadrature, relative error:', errorTorque)
checks += [errorTorque < 1e-11]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the steady state: Info and Pressure against the closed forms and JournalBearingState; DisplacementLocal and ForceLocal
errorInfo = 0
errorAngle = 0
errorState = 0
for model in [Short, Long]:
    for eps in [0.2, 0.6, 0.9]:
        omega = 100.
        mbs, oBearing, outputs = Bearing(model, eps, 0, omega)
        info = outputs[OV.Info]
        F = outputs[OV.Force]
        ur = np.array([cMath.cos(angle0), cMath.sin(angle0), 0])
        ut = np.array([-cMath.sin(angle0), cMath.cos(angle0), 0])
        theta = np.linspace(-np.pi, np.pi, 200001)
        p = cUtilities.JournalBearingPressure(theta, eps, 0, omega, R, c, L, mu, model, exu.JournalBearingFilm.ZeroPressure)
        errors = [abs(info[0] - eps), info[1], info[2] - omega, info[3] - omega,
                  RelativeError(info[4], AttitudeAngle(eps, model)),
                  RelativeError(info[5], SommerfeldNumber(eps, L/(2*R), model)),
                  RelativeError(info[6], c*(1 - eps)),
                  RelativeError(outputs[OV.Pressure], np.max(p)),
                  RelativeError(info[8], -outputs[OV.Torque][2]*omega),
                  cMath.norm(outputs[OV.DisplacementLocal] - outputs[OV.Displacement])/c,
                  cMath.norm(outputs[OV.ForceLocal] - [F @ ur, F @ ut, 0])/cMath.norm(F)]
        errorInfo = max(errorInfo, max(np.abs(errors)))
        errorAngle = max(errorAngle, abs(info[7] - theta[np.argmax(p)])) #the grid of the angles: 3e-5
        state = JournalBearingState(mbs, oBearing)
        errors = [state['sommerfeldNumber'] - info[5], state['attitudeAngle'] - info[4], state['powerLoss'] - info[8],
                  RelativeError(state['pMax'], outputs[OV.Pressure]), RelativeError(state['sideFlow'], outputs[OV.Flow]),
                  RelativeError(state['frictionTorque'], outputs[OV.Torque][2]),
                  state['steadyEccentricity'] - eps, state['steadyAttitudeAngle'] - info[4],
                  RelativeError(state['steadySommerfeldNumber'], info[5]),
                  state['relativeClearance'] - c/R,
                  np.max(np.abs(state['pressure'] - cUtilities.JournalBearingPressure(state['theta'], eps, 0, omega, R, c, L, mu, model,
                                                                                      exu.JournalBearingFilm.ZeroPressure)))/state['pMax']]
        errorState = max(errorState, max(np.abs(errors)))
exu.Print('Info against the closed forms of the steady state:', errorInfo, '; the angle of the largest pressure:', errorAngle,
          '; JournalBearingState against Info:', errorState)
checks += [errorInfo < 1e-6, errorAngle < 5e-5, errorState < 1e-6]

#the pressure of the item against the pressure of the models: the positive part, and the half film of FixedPiFilm
def PressureModel(model, theta, eps, eps_t, w):
    v = 1 + eps*cMath.cos(theta)
    if model == Short:
        return 3*mu*L**2/(4*c**2)*(w*eps*cMath.sin(theta) - 2*eps_t*cMath.cos(theta))/v**3
    return 6*mu*R**2/c**2*(w*eps/(2 + eps**2)*cMath.sin(theta) - eps_t*cMath.cos(theta))*(2 + eps*cMath.cos(theta))/v**2

theta = np.linspace(-np.pi, np.pi, 1001)
errorPressure = 0
for (eps, eps_t, w) in [(0.5, 0, 100), (0.5, 3, 100), (0.8, -10, -50), (0.3, 1, 0)]:
    for model in [Short, Long]:
        p = cUtilities.JournalBearingPressure(theta, eps, eps_t, w, R, c, L, mu, model, exu.JournalBearingFilm.ZeroPressure)
        pModel = np.maximum(PressureModel(model, theta, eps, eps_t, w), 0)
        errorPressure = max(errorPressure, np.max(np.abs(p - pModel))/np.max(pModel))
    if w != 0: #FixedPiFilm, short bearing: the half from the largest gap in the direction of rotation
        p = cUtilities.JournalBearingPressure(theta, eps, eps_t, w, R, c, L, mu, Short, exu.JournalBearingFilm.FixedPiFilm)
        pModel = PressureModel(Short, theta, eps, eps_t, w)*(((theta >= 0) | (theta == -np.pi)) if w > 0 else ((theta < 0) | (theta == np.pi))) #[0, pi], or [pi, 2 pi)
        errorPressure = max(errorPressure, np.max(np.abs(p - pModel))/np.max(np.abs(pModel)))
exu.Print('JournalBearingPressure against the pressure of the models:', errorPressure)
checks += [errorPressure < 1e-13]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#two free bodies of isotropic inertia: a journal turning in a bearing body, both off their common center; the friction
#torque slows the journal and turns the bearing body, the torque acts on both, the total angular momentum stays
SC = exu.SystemContainer()
mbs = SC.AddSystem()
m, J = 0.5, 2e-5
omega0 = 200.
nodes = []
bodies = []
for (position, angularVelocity) in [([0.3*c, 0.1*c, 0], [0, 0, omega0]), ([0, 0, 0], [0, 0, 0])]:
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=position + eulerParameters0,
                                       initialVelocities=[0, 0, 0] + list(AngularVelocity2EulerParameters_t(angularVelocity, eulerParameters0))))
    nodes += [node]
    bodies += [mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=m, inertia=[J, J, J, 0, 0, 0]))]
oFree = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodies[0])),
                                                          mbs.AddMarker(MarkerBodyRigid(bodyNumber=bodies[1]))],
                                           journalRadius=R, bearingRadius=R + c, bearingLength=L, viscosity=mu))
sInfo = mbs.AddSensor(SensorObject(name='bearing', objectNumber=oFree, outputVariableType=OV.Info, storeInternal=True))
mbs.Assemble()

def AngularMomentum():
    result = np.zeros(3)
    for node in nodes:
        result += m*np.cross(mbs.GetNodeOutput(node, OV.Position), mbs.GetNodeOutput(node, OV.Velocity))
        result += J*np.array(mbs.GetNodeOutput(node, OV.AngularVelocity))
    return result

momentum0 = AngularMomentum()
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.numberOfSteps = 5000
simulationSettings.timeIntegration.endTime = 0.05
simulationSettings.timeIntegration.newton.relativeTolerance = 1e-12
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 1
simulationSettings.solution.file.write = False
mbs.SolveDynamic(simulationSettings)
momentum1 = AngularMomentum() #changes by the error of the time integration, 8e-7 at this step, a quarter at half the step
omegaJournal = mbs.GetNodeOutput(nodes[0], OV.AngularVelocity)[2]
omegaBearing = mbs.GetNodeOutput(nodes[1], OV.AngularVelocity)[2]
errorMomentum = cMath.norm(momentum1 - momentum0)/cMath.norm(momentum0)
exu.Print('free bodies: the journal turns at', omegaJournal, ', the bearing body at', omegaBearing,
          '; change of the total angular momentum, relative:', errorMomentum)
checks += [errorMomentum < 1e-5, omegaJournal < 0.99*omega0, omegaBearing > 0.01*omega0]

#the default names of the values of Info: in the type data, in the legend of PlotSensor and of a scope
from exudyn.types import ItemInfo
names = ItemInfo('ObjectJournalBearing')['outputVariableComponentNames']['Info']
checks += [names == ['eps', 'eps_t', 'omega', 'omegaWedge', 'beta', 'So', 'h0', 'thetaPMax', 'powerLoss', 'contactForce',
                     'contactPowerLoss', 'viscosity']]
import matplotlib.pyplot as plt
[_, _, ax, _] = mbs.PlotSensor(sensorNumbers=[sInfo]*2, components=[0, 8], closeAll=True)
labels = ax.get_legend_handles_labels()[1]
exu.Print('PlotSensor labels of Info:', labels)
checks += [labels == ['bearing, eps', 'bearing, powerLoss']]
plt.close('all')

v = SC.visualizationSettings
v.view0.window.renderWindowSize = [960, 720]
v.view0.window.showComputationInfo = False
v.view0.scene.drawCoordinateSystem = 0
v.view0.scene.drawWorldBasis = False
for items in [v.nodes, v.bodies, v.connectors, v.sensors, v.loads]:
    items.show = False
window = v.view0.window
window.showScopes = True
window.scope0.sensors = [[sInfo, 0], [sInfo, 3]]
SC.renderer.ZoomAll()

def LegendLeft():
    """the first column where the legend changes scope 0 at its default place, the top right third of the image"""
    window.scope0.showLegend = False
    without = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)[3:237, 643:957]
    window.scope0.showLegend = True
    region = SC.renderer.RedrawAndGetImage(useRaytracer=True).astype(int)[3:237, 643:957]
    columns = np.nonzero(np.any(region != without, axis=(0, 2)))[0]
    return int(columns[0]) if len(columns) else region.shape[1]

default = LegendLeft()          #bearing-eps, bearing-omegaWedge
mbs.SetSensorParameter(sInfo, 'componentNames', ['eps', 'eps_t', 'omega', 'omegaWedge', 'beta', 'So', 'h0', 'thetaPMax', 'powerLoss',
                                                 'contactForce', 'contactPowerLoss', 'viscosity'])
given = LegendLeft()
mbs.SetSensorParameter(sInfo, 'componentNames', ['e', 'e_t', 'o', 'w', 'b', 'S', 'h', 't', 'P', 'N', 'Q', 'm'])
short = LegendLeft()            #bearing-e, bearing-w
exu.Print('scope legend left edges: default names', default, ', the same names given', given, ', short names', short)
checks += [default == given and short > default + 20]

u = sum(checks) + omegaJournal/omega0 + omegaBearing/omega0
exu.Print('checks:', checks)
exu.Print('solution of journalBearingTorqueTest=', u)
exu.sys['testResult'] = u
