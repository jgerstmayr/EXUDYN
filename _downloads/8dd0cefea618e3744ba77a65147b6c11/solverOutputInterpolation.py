#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The sensor output between the time steps: a double pendulum of two rigid links in a regular (not chaotic)
#           motion of two frequencies, simulated over 10 s with LobattoIIIA4 (order 4) at the large constant step of
#           0.08 s and with GeneralizedAlpha (order 2) at 0.02 s and 0.01 s. The sensors are written every 0.005 s, so
#           the rows between the steps are interpolated, those of LobattoIIIA4 by the quintic Hermite polynomial of the
#           coordinates, velocities and accelerations at both ends of the step. The figure shows the x-position of the
#           tip and the angular velocity of the second link, over the whole run and zoomed into its end: LobattoIIIA4
#           as the interpolated line with markers at its steps, the two GeneralizedAlpha runs as lines, and the
#           reference, LobattoIIIA4 at 0.001 s, as a black line. LobattoIIIA4 follows the reference also between its
#           steps; GeneralizedAlpha needs a step about eight times smaller for the same error, and its numerical
#           damping lowers the peaks. Between its steps the error of LobattoIIIA4 is about three times that at the
#           steps, as the joints constrain the links (its inner stages are less accurate than its steps): the printed
#           errors at and between the steps show it, and the check with half the step size, which lowers the error
#           between the steps by about ten, and with Radau5, whose error between the steps is close to that at them.
#           See the section on the output of the solution and the sensors in the solver chapter of the manual.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-18, the output between the steps 2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
import numpy as np
import time

lengths = [1., 0.7]         #lengths of the two links
angles0 = [1.0, 0.5]        #initial angle of link 1 to the vertical and of link 2 relative to link 1, in rad
endTime = 10.
writePeriod = 0.005         #the sensor output, smaller than the steps: the rows between the steps are interpolated

def CreateModel():
    """double pendulum of two slender steel-like links under gravity, hinged at the origin; returns mbs and the sensors
    of the tip position and of the angular velocity of the second link"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.Sphere(radius=0.04, color=graphics.color.grey)])
    position = np.zeros(3)
    previous = oGround
    angle = 0.
    for i, L in enumerate(lengths):
        angle += angles0[i]
        A = RotationMatrixZ(angle)
        axis = A @ [0, -L, 0]           #from the joint to the end of the link
        size = [0.05, L, 0.05]
        body = mbs.CreateRigidBody(inertia=InertiaCuboid(density=1000, sideLengths=size),
                                   referencePosition=position + 0.5*axis, referenceRotationMatrix=A,
                                   gravity=[0, -9.81, 0],
                                   graphicsDataList=[graphics.Brick(size=size, color=graphics.colorList[i])])
        mbs.CreateRevoluteJoint(itemNumbers=[previous, body], position=position, axis=[0, 0, 1])
        position = position + axis
        previous = body
    sTip = mbs.AddSensor(SensorBody(bodyNumber=previous, localPosition=[0, -0.5*lengths[1], 0], storeInternal=True,
                                    outputVariableType=exu.OutputVariableType.Position))
    sOmega = mbs.AddSensor(SensorBody(bodyNumber=previous, storeInternal=True,
                                      outputVariableType=exu.OutputVariableType.AngularVelocity))
    mbs.Assemble()
    return mbs, sTip, sOmega

def Simulate(solverType, stepSize):
    """one run with constant step size; returns the sensor rows of the tip x-position and of the angular velocity z
    (time in the first column), the steps and the CPU time"""
    mbs, sTip, sOmega = CreateModel()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
    simulationSettings.timeIntegration.automaticStepSize = False #the implicit Runge-Kutta solvers adapt the step by default
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    simulationSettings.solution.sensors.writePeriod = writePeriod
    t0 = time.perf_counter()
    mbs.SolveDynamic(simulationSettings, solverType=solverType)
    cpuTime = time.perf_counter() - t0
    tip = mbs.GetSensorStoredData(sTip)[:, [0, 1]]
    omega = mbs.GetSensorStoredData(sOmega)[:, [0, 3]]
    return tip, omega, mbs.sys['dynamicSolver'].it.currentStepIndex, cpuTime

runs = {}   #name: (solver, step size)
runs['reference, LobattoIIIA4, h=0.001'] = (exu.DynamicSolverType.LobattoIIIA4, 0.001)
runs['LobattoIIIA4, h=0.08'] = (exu.DynamicSolverType.LobattoIIIA4, 0.08)
runs['GeneralizedAlpha, h=0.02'] = (exu.DynamicSolverType.GeneralizedAlpha, 0.02)
runs['GeneralizedAlpha, h=0.01'] = (exu.DynamicSolverType.GeneralizedAlpha, 0.01)
#the checks of the output between the steps, printed but not drawn: half the step size, and Radau5 (order 5)
runs['LobattoIIIA4, h=0.04'] = (exu.DynamicSolverType.LobattoIIIA4, 0.04)
runs['Radau5, h=0.04'] = (exu.DynamicSolverType.Radau5, 0.04)
plotted = list(runs)[:4]

results = {}
for name, (solverType, stepSize) in runs.items():
    results[name] = Simulate(solverType, stepSize)

reference = results['reference, LobattoIIIA4, h=0.001']
for name, (tip, omega, steps, cpuTime) in results.items():
    errorTip = np.max(np.abs(tip[:, 1] - reference[0][:, 1]))
    errorOmega = np.abs(omega[:, 1] - reference[1][:, 1])
    #the rows at the steps are every stride-th row; the others are interpolated
    stride = int(round(runs[name][1]/writePeriod))
    atSteps = np.zeros(len(errorOmega), dtype=bool)
    atSteps[::max(stride, 1)] = True
    exu.Print('{:34s}: {:5d} steps, {:.3f} s CPU; largest error of the tip x {:.1e} m, of the angular velocity {:.1e} rad/s'.format(
        name, steps, cpuTime, errorTip, np.max(errorOmega))
        + (', at the steps {:.1e}, between them {:.1e}'.format(np.max(errorOmega[atSteps]), np.max(errorOmega[~atSteps]))
           if stride > 1 else ''))

#the figure: LobattoIIIA4 interpolated as a line and its steps as markers (every stride-th row), the others as lines;
#left the whole run, right a zoom into the end, where the errors have grown
import matplotlib.pyplot as plt

lobatto = 'LobattoIIIA4, h=0.08'
stride = int(round(runs[lobatto][1]/writePeriod))
styles = {'reference, LobattoIIIA4, h=0.001': dict(color='black', linestyle='-', linewidth=3, zorder=1),
          lobatto: dict(color='tab:cyan', linestyle='-', linewidth=1.2, zorder=4),
          'GeneralizedAlpha, h=0.02': dict(color='tab:red', linestyle='--', linewidth=1.2, zorder=2),
          'GeneralizedAlpha, h=0.01': dict(color='tab:green', linestyle='-.', linewidth=1.2, zorder=3)}
zoom = [8.0, 9.3]
fig, axes = plt.subplots(2, 2, figsize=(13, 7), gridspec_kw=dict(width_ratios=[2, 1]))
for iData, yLabel in [(0, 'tip x-position (m)'), (1, 'angular velocity of link 2 (rad/s)')]:
    for ax in axes[iData]:
        for name in plotted:
            data = results[name][iData]
            ax.plot(data[:, 0], data[:, 1], label=name, **styles[name])
        steps = results[lobatto][iData][::stride]
        ax.plot(steps[:, 0], steps[:, 1], 'o', color='tab:blue', markersize=4, zorder=5, label=lobatto + ', the steps')
        ax.grid(True)
    axes[iData, 0].set_ylabel(yLabel)
    inZoom = (results[lobatto][iData][:, 0] >= zoom[0]) & (results[lobatto][iData][:, 0] <= zoom[1])
    values = np.hstack([results[name][iData][inZoom, 1] for name in plotted])
    margin = 0.05*(values.max() - values.min())
    axes[iData, 1].set_xlim(zoom)
    axes[iData, 1].set_ylim(values.min() - margin, values.max() + margin)
for ax in axes[1]:
    ax.set_xlabel('time (s)')
axes[0, 1].legend(loc='lower right', fontsize=8)
fig.tight_layout()
#the figure goes where the output of a run goes, exudyn.config.outputDirectory
import os
from exudyn.basicUtilities import OutputFilePath
figureFile = OutputFilePath('solverOutputInterpolation.png')
if os.path.dirname(figureFile) != '':
    os.makedirs(os.path.dirname(figureFile), exist_ok=True)
fig.savefig(figureFile)
plt.show()
