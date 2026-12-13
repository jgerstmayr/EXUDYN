#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A hydraulic crane boom: a slender aluminium plate of 2 m - tapered, with rounded ends, a lug for the
#           cylinder and lightening holes - is made with the OCC kernel of NGsolve and meshed with second order
#           tetrahedra. The material is StandardMaterial(MaterialName.Aluminium), given to ImportMeshFromNGsolve and to
#           ComputePostProcessingModesNGsolve. Hurty-Craig-Bampton modes with the three pin bores as interfaces (RBE2)
#           reduce the boom to an ObjectFFRFreducedOrder on a pivot (a generic joint free about y). A hydraulic
#           cylinder (ObjectConnectorHydraulicActuatorSimple, its valve opened in a PreStepUserFunction) lifts it with
#           a payload of 300 kg hanging on a spherical joint at the tip; when the valve closes, the boom and the
#           payload oscillate. The contour shows the bending stress sigma_xx of the post-processing modes, on the top
#           and the bottom of the boom; the deformation is drawn 30 times enlarged. Needs ngsolve.
#           Printed after the run: the angle of the boom at the start and the end, the static deflection of the tip
#           against a cantilever estimate, and the largest head pressure.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-03
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection
from exudyn.materials import StandardMaterial, MaterialName
from exudyn import cMath
import numpy as np

import ngsolve as ngs
from netgen.occ import WorkPlane, Axes, X, Y, OCCGeometry

SC = exu.SystemContainer()
mbs = SC.AddSystem()
g = 9.81

#the geometry in the x-z plane, extruded along y by the thickness t
L, t = 2.0, 0.025
rRoot, rTip = 0.15, 0.08                    #the rounded ends
pLug, rLug = np.array([0.7, -0.24]), 0.07   #the lug of the cylinder, below the boom
bores = {'root': (np.array([0., 0.]), 0.04), 'tip': (np.array([L, 0.]), 0.03), 'lug': (pLug, 0.03)}
lightening = [(0.42, 0.075), (0.82, 0.07), (1.2, 0.06), (1.55, 0.05), (1.82, 0.03)] #the holes: x and radius

def WP():
    return WorkPlane(Axes((0, 0, 0), n=-Y, h=X)) #the local x is X, the local y is Z

def Polygon(points):
    wp = WP().MoveTo(*points[0])
    for p in points[1:]:
        wp.LineTo(*p)
    return wp.Close().Face()

def Disk(center, r):
    return WP().Circle(center[0], center[1], r).Face()

profile = Polygon([[0, -rRoot], [L, -rTip], [L, rTip], [0, rRoot]]) + Disk([0, 0], rRoot) + Disk([L, 0], rTip)
#the web of the lug, counterclockwise as the other faces, so that the faces fuse into one
profile = profile + Polygon([[pLug[0] - 0.22, -0.12], [pLug[0] - 0.06, pLug[1] - 0.03], [pLug[0] + 0.04, pLug[1] - 0.03], [pLug[0] + 0.2, -0.1]]) + Disk(pLug, rLug)
for (c, r) in bores.values():
    profile = profile - Disk(c, r)
for (x, r) in lightening:
    profile = profile - Disk([x, 0.01], r)
boom = profile.Extrude(t).Move((0, 0.5*t, 0)) #y from -t/2 to t/2
mesh = ngs.Mesh(OCCGeometry(boom).GenerateMesh(maxh=0.04))
mesh.Curve(2)

#mass and stiffness by NGsolve, Craig-Bampton modes with the bores as interfaces (RBE2), the stress modes
aluminium = StandardMaterial(MaterialName.Aluminium)
fem = FEMmodel()
[bfM, bfK, fes] = fem.ImportMeshFromNGsolve(mesh, material=aluminium, meshOrder=2)
boreNodes = {name: fem.GetNodesOnCylinder([c[0], -t, c[1]], [c[0], t, c[1]], r, tolerance=1e-4) for name, (c, r) in bores.items()}
fem.ComputeHurtyCraigBamptonModes(interfaces=[boreNodes['root'], boreNodes['tip'], boreNodes['lug']], nEigenModes=12,
                                  useSparseSolver=True, computationMode=HCBstaticModeSelection.RBE2)
exu.Print('the boom: %d nodes, %d modes; the first eigenfrequencies with the bores fixed (Hz):' % (fem.NumberOfNodes(), fem.modeBasis['matrix'].shape[1]),
          np.round(fem.GetEigenFrequenciesHz()[:3], 1))
fem.ComputePostProcessingModes(material=aluminium, outputVariableType=exu.OutputVariableType.StressLocal, backend='ngsolve')

#the boom on its pivot at the origin, at the angle tilt0 about -y (negative: the tip down)
tilt0 = -0.15
A0 = RotationMatrixY(-tilt0)
cms = ObjectFFRFreducedOrderInterface(fem)
ffrf = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0, 0, 0], rotationMatrixRef=A0, gravity=[0, 0, -g],
                                     stiffnessProportionalDamping=2e-4, color=[0.95, 0.65, 0.1, 1.])
oBoom = ffrf['oFFRFreducedOrder']

def BoreMarker(name, rigid=True):
    """a marker on the nodes of a bore, weighted by their surface areas"""
    nodes = np.array(boreNodes[name])
    weights = fem.GetNodeWeightsFromSurfaceAreas(nodes)
    if rigid:
        return mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBoom, meshNodeNumbers=nodes, weightingFactors=weights))
    return mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBoom, meshNodeNumbers=nodes, weightingFactors=weights))

def BoreCenter(name):
    """the global position of the marker of a bore in the reference configuration, where the joints are placed"""
    nodes = np.array(boreNodes[name])
    return A0 @ (fem.GetNodeWeightsFromSurfaceAreas(nodes) @ fem.GetNodePositionsAsArray()[nodes])

#the base: a column with the pivot at its top and the mount of the cylinder below it
pMount = np.array([0.55, 0, -0.95])
oGround = mbs.CreateGround(graphicsDataList=[
    graphics.Brick(centerPoint=[0, 0, -0.6], size=[0.2, 0.16, 1.2], color=graphics.color.darkgrey, addEdges=True),
    graphics.Brick(centerPoint=[0.3, 0, -1.05], size=[0.9, 0.5, 0.1], color=graphics.color.darkgrey, addEdges=True),
    graphics.Brick(centerPoint=[pMount[0], 0, -0.97], size=[0.12, 0.12, 0.1], color=graphics.color.darkgrey),
    graphics.Cylinder(pAxis=[0, -0.1, 0], vAxis=[0, 0.2, 0], radius=0.035, color=graphics.color.lightgrey, nTiles=24),
    graphics.CheckerBoard(point=[0.8, 0, -1.1], size=4, nTiles=8)])
mbs.AddObject(GenericJoint(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=exu.HT(translation=BoreCenter('root')))), BoreMarker('root')], constrainedAxes=[1, 1, 1, 1, 0, 1],
                           visualization=VGenericJoint(show=False)))

#the hydraulic cylinder from the mount to the lug
pLugGlobal = BoreCenter('lug')
nPressure = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[110e5, 1e5], numberOfODE1Coordinates=2))
oCylinder = mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(
    markerNumbers=[mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround, localPosition=pMount)), BoreMarker('lug', rigid=False)],
    nodeNumbers=[nPressure], offsetLength=cMath.norm(pLugGlobal - pMount) - 0.05, strokeLength=0.5,
    chamberCrossSection0=0.0025, chamberCrossSection1=0.0015, hoseVolume0=5e-4, hoseVolume1=5e-4, valveOpening0=0, valveOpening1=0,
    oilBulkModulus=1.5e9, actuatorDamping=5e3, nominalFlow=1.5e-7, systemPressure=200e5, tankPressure=1e5, useChamberVolumeChange=True,
    visualization=VObjectConnectorHydraulicActuatorSimple(cylinderRadius=0.045, rodRadius=0.025, pistonRadius=0.04, pistonLength=0.03,
                                                          baseMountRadius=0.035, baseMountLength=0.06, rodMountRadius=0.03,
                                                          colorCylinder=graphics.color.steelblue, colorPiston=graphics.color.lightgrey)))

#the payload: a steel block of 300 kg hanging 0.5 m below the tip, on a rigid rod with a spherical joint at the tip bore
mPayload, sizePayload, hang = 300, [0.25, 0.25, 0.3], 0.5
oPayload = mbs.CreateRigidBody(inertia=InertiaCuboid(density=mPayload/np.prod(sizePayload), sideLengths=sizePayload).Translated([0, 0, -hang]),
                               referencePosition=BoreCenter('tip'), gravity=[0, 0, -g],
                               graphicsDataList=[graphics.Cylinder(pAxis=[0, 0, 0], vAxis=[0, 0, -hang + 0.15], radius=0.012, color=graphics.color.grey, nTiles=12),
                                                 graphics.Brick(centerPoint=[0, 0, -hang], size=sizePayload, color=graphics.color.red, addEdges=True)])
mbs.AddObject(SphericalJoint(markerNumbers=[BoreMarker('tip', rigid=False), mbs.AddMarker(MarkerBodyPosition(bodyNumber=oPayload))],
                             visualization=VSphericalJoint(show=False)))

#the valve: opened with a ramp at 0.2 s for tLift seconds, then closed
tLift = 2.5
def PreStep(mbs, t):
    opening = 0. if (t < 0.2 or t > 0.2 + tLift) else min(1., (t - 0.2)/0.3, (0.2 + tLift - t)/0.1)
    mbs.SetObjectParameter(oCylinder, 'valveOpening0', opening)
    mbs.SetObjectParameter(oCylinder, 'valveOpening1', -opening)
    return True
mbs.SetPreStepUserFunction(PreStep)

#the deflection of the tip relative to the frame of the boom, the angle of the boom, the pressures
sTip = mbs.AddSensor(SensorSuperElement(bodyNumber=oBoom, meshNodeNumber=boreNodes['tip'][0], storeInternal=True,
                                        outputVariableType=exu.OutputVariableType.DisplacementLocal))
sAngle = mbs.AddSensor(SensorNode(nodeNumber=ffrf['nRigidBody'], outputVariableType=exu.OutputVariableType.Rotation, storeInternal=True))
sPressure = mbs.AddSensor(SensorNode(nodeNumber=nPressure, outputVariableType=exu.OutputVariableType.Coordinates, storeInternal=True))
mbs.Assemble()

tEnd, h = 5, 1e-3
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
simulationSettings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
simulationSettings.solution.file.write = False
simulationSettings.solution.storeInternal = True #for the SolutionViewer
simulationSettings.solution.file.writePeriod = 0.01
simulationSettings.solution.sensors.writePeriod = 0.01

v = SC.visualizationSettings
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.sensors.show = False
v.contour.outputVariable = exu.OutputVariableType.StressLocal
v.contour.outputVariableComponent = 0 #sigma_xx, the bending stress along the boom
v.contour.automaticRange = False
v.contour.minValue = -1.5e7
v.contour.maxValue = 1.5e7
v.bodies.deformationScaleFactor = 30 #the deformation of the boom drawn 30 times enlarged
v.view0.scene.showMeshEdges = False
v.openGL.light0.position = [1, -2, 4, 1]
v.openGL.light0.shadow = 0.3
v.openGL.light0.lightRadius = 0.1
v.openGL.lightModelAmbient = [0.5, 0.5, 0.5, 1]
v.openGL.advanced.initialModelRotation = RotationMatrixZ(-0.4) @ RotationMatrixX(0.5*np.pi - 0.25)

mbs.SolveDynamic(simulationSettings)

#the static deflection of the tip before the lift against a cantilever clamped at the lug under the payload, of the
#mean height between the lug and the tip, without the holes
angle = mbs.GetSensorStoredData(sAngle)
tip = mbs.GetSensorStoredData(sTip)
pressure = mbs.GetSensorStoredData(sPressure)
lever, height = L - pLug[0], rRoot + (rTip - rRoot)*pLug[0]/L + rTip
estimate = mPayload*g*cMath.cos(tilt0)*lever**3/(3*aluminium.youngsModulus*t*height**3/12)
iStatic = int(np.argmin(abs(tip[:, 0] - 0.15)))
exu.Print('the boom from %.1f deg to %.1f deg; the static deflection of the tip %.2f mm, a cantilever estimate %.2f mm; largest head pressure %.0f bar'
          % (-angle[0, 2]*180/np.pi, -angle[-1, 2]*180/np.pi, 1000*abs(tip[iStatic, 3]), 1000*estimate, pressure[:, 1].max()/1e5))

mbs.SolutionViewer()
