#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The flexible hinge of NGsolveCMStutorial.py without NGsolve: the plate with the round end, the bolt and the
#           bushing meshed by QuadMeshBetweenLines and CreateExtrudedMesh with TET10 elements (curved faces), the mass
#           and stiffness matrices by ComputeMassAndStiffnessMatrices, eigenmodes (or Hurty-Craig-Bampton modes at the
#           bolt and the bushing), stress modes, and the reduced body hinged at the bolt and swinging under gravity.
#           The cross-section of plate, round end and bushing is a 2D quad mesh in the x-z plane: around each pin a
#           core (a square and four patches up to the circle of the bolt) and a ring up to the outer circle, and the
#           bar between the two rings; it is extruded along -y over the width of the plate, the bolt and the bushing
#           tube over their length, and both parts are merged at their coincident nodes
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-09
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
#a local run must not open a plot window when windows are suppressed
if exu.special.userInterface.suppressPlots: import matplotlib; matplotlib.use('Agg')
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import *

import numpy as np
import time

SC = exu.SystemContainer()
mbs = SC.AddSystem()

useGraphics = not exu.special.userInterface.suppressDialogs

#geometrical parameters, as in NGsolveCMStutorial.py:
L = 0.4  #Length of plate (X)
w = 0.04 #width of plate  (Y)
h = 0.02 #height of plate (Z)
d = 0.03    #diameter of bolt
D = d*2 #diameter of bushing
b = 0.05 #length of bolt
R0 = 1.6*h #radius of the round end of the plate at the bolt
nModes = 8

#steel:
rho = 7850
Emodulus=2.1e11
nu=0.3

#test high flexibility
Emodulus=2e8

#mesh: quads per quarter of the bolt circle (even), across the bar, along the bar, layers along y
nQuarter = 4
nBarZ = 2
nBarX = 16
(layersPlate, layersPin) = (2, 3)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the 2D quad meshes of the cross-section in the x-z plane (coordinates x, z), with 9-node quads for TET10
def Arc(center, radius, angles):
    return np.array(center) + radius*np.column_stack([np.cos(angles), np.sin(angles)])

def Disc(center, R, phi):
    """a disc of radius R about center, with the bar leaving in the direction phi: the core of radius d/2 (a square
    of nQuarter x nQuarter quads and four patches up to the circle) and the ring from d/2 to R; returns
    (core, ring, the points on the circle R where the bar starts, from -z to +z)"""
    r = 0.5*d
    N = 4*nQuarter #quads around the circle
    angles = phi - 0.75*np.pi + np.linspace(0, 2*np.pi, 2*N+1) #starts at a corner of the square
    inner = Arc(center, r, angles)
    s = 0.45*r #half the side of the square
    corners = Arc(center, s*np.sqrt(2), angles[::2*nQuarter]) #the first again at the end
    sides = [np.linspace(corners[k], corners[k+1], 2*nQuarter+1) for k in range(4)]
    core = [QuadMeshBetweenLines(sides[0], sides[2][::-1], divisions=nQuarter, quadratic=True)]
    core += [QuadMeshBetweenLines(sides[k], inner[2*nQuarter*k:2*nQuarter*(k+1)+1], divisions=1, quadratic=True)
             for k in range(4)]
    #the outer circle: the bar between the angles phi -/+ a, the remaining quads spread over the circle
    a = np.arcsin(0.5*h/R)
    n1 = int(round((N - nBarZ)*(0.75*np.pi - a)/(2*np.pi - 2*a)))
    n2 = N - nBarZ - n1
    outerAngles = phi + np.concatenate([np.linspace(-0.75*np.pi, -a, 2*n1+1)[:-1], np.linspace(-a, a, 2*nBarZ+1)[:-1],
                                        np.linspace(a, 1.25*np.pi, 2*n2+1)])
    outer = Arc(center, R, outerAngles)
    ring = QuadMeshBetweenLines(inner, outer, divisions=2, quadratic=True)
    barStart = outer[2*n1:2*(n1+nBarZ)+1]
    if np.cos(phi) < 0:
        barStart = barStart[::-1]
    return (core, ring, barStart)

def JoinQuadMeshes(meshes):
    """the quad meshes in one list of points, the coincident points joined; returns (points, [quads of each mesh])"""
    points = np.vstack([m['points'] for m in meshes])
    offsets = np.cumsum([0] + [len(m['points']) for m in meshes])
    (unique, first, inverse) = np.unique(np.round(points, 10) + 0., axis=0, return_index=True, return_inverse=True)
    inverse = inverse.ravel()
    return (points[first], [inverse[m['quads'] + offset] for (m, offset) in zip(meshes, offsets)])

(coreBolt, ringBolt, barStart0) = Disc([0, 0], R0, 0)        #the round end of the plate, its core is the bolt
(coreBushing, ringBushing, barStart1) = Disc([L, 0], 0.5*D, np.pi) #the bushing, its core is solid only in the plate
bar = QuadMeshBetweenLines(barStart0, barStart1, divisions=nBarX, quadratic=True)

(points2D, quads) = JoinQuadMeshes(coreBolt + [ringBolt, bar] + coreBushing + [ringBushing])
quadsPlate = np.vstack(quads)
quadsPins = np.vstack(quads[:5] + quads[-1:]) #the bolt (the core at x = 0) and the tube of the bushing

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the 3D mesh: the 2D meshes in the x-z plane extruded along -y (the local z-axis of the frame is -y)
frame = RotationMatrixX(0.5*np.pi)
fem = FEMmodel()
fem.CreateExtrudedMesh({'points': points2D, 'quads': quadsPlate, 'edges': {}}, layers=layersPlate, height=w,
                       transformation=exu.HT(rotation=frame, translation=[0, w, 0]), elementType='Tet10', setPrefix='plate.')
pins = FEMmodel()
pins.CreateExtrudedMesh({'points': points2D, 'quads': quadsPins, 'edges': {}}, layers=layersPin, height=b,
                        transformation=exu.HT(rotation=frame, translation=[0, 0, 0]), elementType='Tet10', setPrefix='pins.')
fem.Merge(pins, tolerance=1e-8)

mat = MaterialSolidBasic(youngsModulus=Emodulus, poissonsRatio=nu, density=rho)
fem.ComputeMassAndStiffnessMatrices(mat)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#compute Hurty-Craig-Bampton modes
boltP1=[0,0,0]
boltP2=[0,-b,0]
nodesOnBolt = fem.GetNodesOnCylinder(boltP1, boltP2, radius=0.5*d)
nodesOnBoltWeights = fem.GetNodeWeightsFromSurfaceAreas(nodesOnBolt)

bushingP1=[L,0,0]
bushingP2=[L,-b,0]
nodesOnBushing = fem.GetNodesOnCylinder(bushingP1, bushingP2, radius=0.5*d)
nodesOnBushingWeights = fem.GetNodeWeightsFromSurfaceAreas(nodesOnBushing)

exu.Print("nNodes=",fem.NumberOfNodes())

strMode = ''
if True: #pure eigenmodes
    exu.Print("compute eigen modes... ")
    start_time = time.time()
    fem.ComputeEigenmodes(nModes, excludeRigidBodyModes = 6, useSparseSolver = True)
    exu.Print("eigen modes computation needed %.3f seconds" % (time.time() - start_time))
    exu.Print("eigen freq.=", fem.GetEigenFrequenciesHz())
else:
    strMode = 'HCB'
    boundaryList = [nodesOnBolt, nodesOnBushing]

    exu.Print("compute HCB modes... ")
    start_time = time.time()
    fem.ComputeHurtyCraigBamptonModes(interfaces=boundaryList,
                                      nEigenModes=nModes,
                                      useSparseSolver=True,
                                      computationMode = HCBstaticModeSelection.RBE2)

    exu.Print("eigen freq.=", fem.GetEigenFrequenciesHz())
    exu.Print("HCB modes needed %.3f seconds" % (time.time() - start_time))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#compute stress modes for postprocessing (inaccurate for coarse meshes, just for visualization):
varType = exu.OutputVariableType.StressLocal
exu.Print("ComputePostProcessingModes ...")
start_time = time.time()
fem.ComputePostProcessingModes(material=mat, outputVariableType=varType)
exu.Print("   ... needed %.3f seconds" % (time.time() - start_time))
SC.visualizationSettings.contour.reduceRange=True
SC.visualizationSettings.contour.outputVariable = varType
SC.visualizationSettings.contour.outputVariableComponent = 0 #x-component

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
exu.Print("create CMS element ...")
cms = ObjectFFRFreducedOrderInterface(fem)

objFFRF = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0,0,0],
                                        initialVelocity=[0,0,0],
                                        initialAngularVelocity=[0,0,0],
                                        color=[0.9,0.9,0.9,1.],
                                        )

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#add markers and joints
nodeDrawSize = 0.0025 #for joint drawing

boltMidPoint = 0.5*(np.array(boltP1)+boltP2)
oGround = mbs.AddObject(ObjectGround(referencePosition= [0,0,0]))

mBolt = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=objFFRF['oFFRFreducedOrder'],
                                              meshNodeNumbers=np.array(nodesOnBolt), #these are the meshNodeNumbers
                                              rotationMode=exu.MarkerRotationMode.Alternative,
                                              weightingFactors=nodesOnBoltWeights))

mBushing = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=objFFRF['oFFRFreducedOrder'],
                                                 meshNodeNumbers=np.array(nodesOnBushing), #these are the meshNodeNumbers
                                                 rotationMode=exu.MarkerRotationMode.Alternative,
                                                 weightingFactors=nodesOnBushingWeights))

lockedAxes=[1,1,1,1,0,1] #the rotation about the y-axis of the bolt is free
mGroundBolt = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround,
                                            localHT=exu.HT(translation=boltMidPoint),
                                            visualization=VMarkerBodyRigid(show=True)))
mbs.AddObject(GenericJoint(markerNumbers=[mGroundBolt, mBolt],
                           constrainedAxes = lockedAxes,
                           visualization=VGenericJoint(show=False, axesRadius=0.1*b, axesLength=0.1*b)))

#add gravity
oFFRF = objFFRF['oFFRFreducedOrder']
mBody = mbs.AddMarker(MarkerBodyMass(bodyNumber=oFFRF))
mbs.AddLoad(LoadMassProportional(markerNumber=mBody, loadVector= [0,0,-9.81]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
fileDir = 'solution/'
sensBolt = mbs.AddSensor(SensorMarker(markerNumber=mBolt,
                                      fileName=fileDir+'hingeNativeBoltPos'+str(nModes)+strMode+'.txt',
                                      outputVariableType = exu.OutputVariableType.Position))
sensBushingVel= mbs.AddSensor(SensorMarker(markerNumber=mBushing,
                                           fileName=fileDir+'hingeNativeBushingVel'+str(nModes)+strMode+'.txt',
                                           outputVariableType = exu.OutputVariableType.Velocity))
sensBushing= mbs.AddSensor(SensorMarker(markerNumber=mBushing,
                                        fileName=fileDir+'hingeNativeBushing'+str(nModes)+strMode+'.txt',
                                        outputVariableType = exu.OutputVariableType.Position))

mbs.Assemble()

SC.visualizationSettings.markers.show = True
SC.visualizationSettings.markers.defaultSize=0.0075
SC.visualizationSettings.markers.drawSimplified = False
SC.visualizationSettings.loads.show = False

SC.visualizationSettings.nodes.defaultSize = nodeDrawSize
SC.visualizationSettings.nodes.drawSimplified = False
SC.visualizationSettings.connectors.defaultSize = 2*nodeDrawSize
SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.nodes.showBasis = True #of rigid body node of reference frame
SC.visualizationSettings.nodes.basisSize = 0.12
SC.visualizationSettings.bodies.deformationScaleFactor = 1 #use this factor to scale the deformation of modes

SC.visualizationSettings.view0.scene.showFaceEdges = True
SC.visualizationSettings.view0.scene.showFaces = True

SC.visualizationSettings.sensors.show = True
SC.visualizationSettings.sensors.drawSimplified = False
SC.visualizationSettings.sensors.defaultSize = 0.01

SC.visualizationSettings.view0.window.renderWindowSize=[1920,1080]
SC.visualizationSettings.openGL.multiSampling = 4
SC.visualizationSettings.openGL.lineWidth=2

simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.information = "CMStutorial "+str(nModes)+" "+strMode+"modes"

stepSize=1e-3
tEnd = 2

simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.write = True
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.solution.sensors.writePeriod = stepSize
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
simulationSettings.show.computationTime = True

if useGraphics:
    SC.renderer.Start()
    SC.renderer.DoIdleTasks() #press space to continue

mbs.SolveDynamic(simulationSettings=simulationSettings)

mises = CMSObjectComputeNorm(mbs, 0, exu.OutputVariableType.StressLocal, 'Mises')
exu.Print('max von-Mises stress=',mises)
exu.Print('bushing position=', mbs.GetSensorValues(sensBushing))

if useGraphics:
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop() #safely close rendering window!

    mbs.PlotSensor(sensorNumbers=[sensBushingVel], components=[1])
