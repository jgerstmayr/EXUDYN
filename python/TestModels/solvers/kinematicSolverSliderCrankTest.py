#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  mbs.SolveKinematic: a slider-crank of rigid bodies in 3D, the crank angle prescribed by a GenericJoint
#           with offsetUserFunction (phi = omega t); the joints without redundancy (spherical joint between crank
#           and rod, a universal joint by a GenericJoint between rod and slider); the slider position, velocity and
#           acceleration from a marker output and body sensors against the closed form, with Euler parameters and
#           with Tait-Bryan angles, dense and sparse. Inverse dynamics: the crank torque, measured by the sensor
#           TorqueLocal of the drive, moves the freely rotating crank in a forward simulation along the prescribed
#           angle.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-06
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.cMath as cMath
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
(r, L, omega) = (0.2, 0.6, 3.)   #crank radius, rod length, crank speed
(w, density) = (0.04, 1000.)

def SliderCrank(nodeType, CrankTorque=None):
    """the slider-crank, driven at the crank; with the function CrankTorque(t) the crank rotates freely, moved by
    this torque"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0.3, 0, -0.1], size=1.6, nTiles=8)])
    crank = mbs.CreateRigidBody(inertia=InertiaCuboid(density, [r, w, w]), referencePosition=[0.5*r, 0, 0], nodeType=nodeType,
                                graphicsDataList=[graphics.Brick(size=[r, w, w], color=graphics.color.red)])
    rod = mbs.CreateRigidBody(inertia=InertiaCuboid(density, [L, w, w]), referencePosition=[r + 0.5*L, 0, 0], nodeType=nodeType,
                              graphicsDataList=[graphics.Brick(size=[L, 0.8*w, 0.8*w], color=graphics.color.steelblue)])
    slider = mbs.CreateRigidBody(inertia=InertiaCuboid(density, [0.1, 0.06, 0.06]), referencePosition=[r + L, 0, 0], nodeType=nodeType,
                                 graphicsDataList=[graphics.Brick(size=[0.1, 0.06, 0.06], color=graphics.color.grey)])
    #the drive: the crank fixed to the ground at the origin, its rotation about z prescribed
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    mCrank = mbs.AddMarker(MarkerBodyRigid(bodyNumber=crank, localHT=exu.HT(translation=[-0.5*r, 0, 0])))
    if CrankTorque is None:
        oDrive = mbs.AddObject(GenericJoint(markerNumbers=[mGround, mCrank], constrainedAxes=[1, 1, 1, 1, 1, 1],
                                           offsetUserFunction=lambda mbs, t, itemNumber, offset: [0, 0, 0, 0, 0, omega*t],
                                           visualization=VGenericJoint(axesRadius=0.01, axesLength=0.05)))
    else:
        oDrive = mbs.AddObject(GenericJoint(markerNumbers=[mGround, mCrank], constrainedAxes=[1, 1, 1, 1, 1, 0],
                                           visualization=VGenericJoint(axesRadius=0.01, axesLength=0.05)))
        mbs.AddLoad(LoadTorqueVector(markerNumber=mCrank, loadVectorUserFunction=lambda mbs, t, load: [0, 0, CrankTorque(t)]))
    sTorque = mbs.AddSensor(SensorObject(objectNumber=oDrive, outputVariableType=exu.OutputVariableType.TorqueLocal,
                                         storeInternal=True))
    mbs.CreateSphericalJoint(itemNumbers=[crank, rod], position=[r, 0, 0], useGlobalFrame=True, jointRadius=0.025)
    mbs.CreateGenericJoint(itemNumbers=[rod, slider], position=[r + L, 0, 0], constrainedAxes=[1, 1, 1, 1, 0, 0],
                           useGlobalFrame=True, axesRadius=0.01, axesLength=0.05)
    mbs.CreatePrismaticJoint(itemNumbers=[oGround, slider], position=[r + L, 0, 0], axis=[1, 0, 0], useGlobalFrame=True,
                             axisRadius=0.01, axisLength=0.3)
    mSlider = mbs.AddMarker(MarkerBodyPosition(bodyNumber=slider, name='slider'))
    sVelocity = mbs.AddSensor(SensorBody(bodyNumber=slider, outputVariableType=exu.OutputVariableType.Velocity, name='sliderVelocity'))
    sAcceleration = mbs.AddSensor(SensorBody(bodyNumber=slider, outputVariableType=exu.OutputVariableType.Acceleration,
                                             storeInternal=True))
    mbs.Assemble()
    return SC, mbs, mSlider, sVelocity, sAcceleration, sTorque

def Slider(phi):
    """the closed form of the slider position and its first and second derivatives by the crank angle"""
    s = np.sqrt(L**2 - (r*cMath.sin(phi))**2)
    x = r*cMath.cos(phi) + s
    x_phi = -r*cMath.sin(phi) - r**2*cMath.sin(phi)*cMath.cos(phi)/s
    x_phiphi = -r*cMath.cos(phi) - r**2*cMath.cos(2*phi)/s - (r**2*cMath.sin(phi)*cMath.cos(phi))**2/s**3
    return x, x_phi, x_phiphi

for (nodeType, solverType) in [(exu.NodeType.RotationEulerParameters, exu.LinearSolverType.EXUdense),
                               (exu.NodeType.RotationRxyz, exu.LinearSolverType.EigenSparse)]:
    SC, mbs, mSlider, sVelocity, sAcceleration, sTorque = SliderCrank(nodeType)
    dof = mbs.ComputeSystemDegreeOfFreedom()
    settings = exu.SimulationSettings()
    settings.kinematicSolver.endTime = 2*np.pi/omega   #one turn
    settings.kinematicSolver.numberOfSteps = 72
    settings.kinematicSolver.verboseMode = 0
    settings.linearSolver.solverType = solverType
    settings.solution.file.write = False
    show = not testIsActive and solverType == exu.LinearSolverType.EXUdense
    settings.solution.storeInternal = show #for the SolutionViewer
    result = mbs.SolveKinematic(settings, outputs=[{'marker': mSlider, 'variableType': exu.OutputVariableType.Position},
                                                   {'sensor': sVelocity, 'components': [0]}])
    t = result['time']
    x, x_phi, x_phiphi = Slider(omega*t)
    out = result['outputs']
    errors = [np.max(abs(out[:, 0] - x)), np.max(abs(out[:, 1:3])),   #position; y, z zero
              np.max(abs(out[:, 3] - omega*x_phi)),
              np.max(abs(mbs.GetSensorStoredData(sAcceleration)[:, 1] - omega**2*x_phiphi))]
    exu.Print(str(nodeType), str(solverType), ': degree of freedom', int(dof['degreeOfFreedom']), 'redundant',
              int(dof['redundantConstraints']), '; channels', result['outputNames'], '; errors x, yz, v, a', errors)
    checks += [dof['degreeOfFreedom'] == 0, dof['redundantConstraints'] == 0, len(t) == 73]
    checks += [result['outputNames'] == ['slider.Position.x', 'slider.Position.y', 'slider.Position.z', 'sliderVelocity.x']]
    checks += [errors[0] < 1e-12, errors[1] < 1e-12, errors[2] < 1e-9, errors[3] < 1e-7]
    if show:
        mbs.SolutionViewer()

#inverse dynamics: the torque of the drive on a fine grid; a forward simulation of the freely rotating crank, moved by
#this torque from the state of the kinematic solver at t = 0, follows the prescribed crank angle
SC, mbs, mSlider, sVelocity, sAcceleration, sTorque = SliderCrank(exu.NodeType.RotationEulerParameters)
settings = exu.SimulationSettings()
settings.kinematicSolver.endTime = 2*np.pi/omega
settings.kinematicSolver.numberOfSteps = 720
settings.solution.sensors.writePeriod = 0 #the torque at every time point
settings.kinematicSolver.verboseMode = 0
settings.solution.file.write = False
startState = []
def StoreStart(mbs, t):
    if t == 0:
        startState.extend([mbs.systemData.GetODE2Coordinates(), mbs.systemData.GetODE2Coordinates_t()])
    return True
mbs.SetPostStepUserFunction(StoreStart)
mbs.SolveKinematic(settings)
torque = mbs.GetSensorStoredData(sTorque)
crankTorque = -torque[:, 3] #the torque on the crank, about z: TorqueLocal is the torque on the ground marker, in its frame
exu.Print('crank torque in', [min(crankTorque), max(crankTorque)])

SC, mbs, mSlider, sVelocity, sAcceleration, sTorque = SliderCrank(exu.NodeType.RotationEulerParameters,
                                                                  CrankTorque=lambda t: np.interp(t, torque[:, 0], crankTorque))
sPosition = mbs.AddSensor(SensorMarker(markerNumber=mSlider, outputVariableType=exu.OutputVariableType.Position,
                                       storeInternal=True))
mbs.Assemble()
mbs.systemData.SetODE2Coordinates(startState[0], configuration=exu.ConfigurationType.Initial)
mbs.systemData.SetODE2Coordinates_t(startState[1], configuration=exu.ConfigurationType.Initial)
settings = exu.SimulationSettings()
settings.timeIntegration.endTime = 2*np.pi/omega
settings.timeIntegration.numberOfSteps = 720
settings.timeIntegration.generalizedAlpha.spectralRadius = 1 #no numerical damping
settings.timeIntegration.verboseMode = 0
settings.solution.file.write = False
mbs.SolveDynamic(settings)
data = mbs.GetSensorStoredData(sPosition)
forwardError = np.max(abs(data[:, 1] - Slider(omega*data[:, 0])[0]))
exu.Print('forward simulation with the crank torque: slider position error', forwardError)
checks += [max(abs(crankTorque)) > 0.1, forwardError < 1e-5]

failed = len(checks) - sum(checks)
exu.Print('failed checks:', failed, checks)
testResult = failed
exu.Print('solution of kinematicSolverSliderCrankTest=', testResult)
exu.sys['testResult'] = testResult
