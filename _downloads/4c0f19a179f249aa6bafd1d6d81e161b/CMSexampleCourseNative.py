#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The flexible link of CMSexampleCourse.py without NGsolve: the link with the bolt at one end and the hole at
#           the other meshed by QuadMeshBetweenLines and CreateExtrudedMesh with TET10 elements (curved faces), the mass
#           and stiffness matrices by ComputeMassAndStiffnessMatrices, Hurty-Craig-Bampton modes with the bolt and the
#           hole as interfaces (or eigenmodes), and the reduced body hinged at the bolt and swinging under gravity.
#           The outline of the link is a 2D quad mesh in the x-y plane: at the bolt a core (a square and four patches
#           up to the circle of the bolt) and a ring up to the outer circle, at the hole a ring, each ring ending in the
#           fillets and a straight edge where the bar starts, and the bar between them; it is extruded along z over the
#           thickness, the bolt over its length, and both parts are merged at their coincident nodes. The roundings
#           and chamfers of 2 mm at the bolt and the hole of CMSexampleCourse.py are left out; the interfaces are the
#           cylinders of the bolt and the hole without the 2 mm at their ends, as there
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
from math import sqrt
import time

SC = exu.SystemContainer()
mbs = SC.AddSystem()

useHCBmodes = True #Hurty-Craig-Bampton modes
computeStresses = False #stress modes for the contour plot

#geometrical parameters, as in CMSexampleCourse.py:
ri = 0.010 #radius of hole/bolt
ra = 0.016 #outer radius
t  = 0.020 #part thickness, bolt length
f  = 0.004 #radius of part rounding
f2 = 0.002 #length of the bolt rounding and of the chamfers, not meshed here
L = 0.250  #distance hole/bolt

hp = ra*sqrt(0.5)-f*(1-sqrt(0.5)) #height of bar
d1 = (ra+1*f)*sqrt(0.5) #length of rounded part

#number of eigenmodes
nModes = 8

rho = 1000
Emodulus=1e8
nu=0.3

#mesh: quads per quarter of the circles (even), along the straight edge where the bar starts, along the bar, layers
nQuarter = 6
nBarY = 4
nBarX = 24
layers = 5 #layers of 4 mm: the nodes of the TET10 elements at 2 mm from the faces

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the 2D quad meshes of the outline in the x-y plane, with 9-node quads for TET10
def Arc(center, radius, angles):
    return np.array(center) + radius*np.column_stack([np.cos(angles), np.sin(angles)])

def Rounded(center, phi, withCore):
    """the end of the link about center, the bar leaving in the direction phi: the ring from ri to the outline - the
    circle ra, the fillets f and the straight edge where the bar starts - and, with withCore, the core of radius ri (a
    square of nQuarter x nQuarter quads and four patches up to the circle); returns (core, ring, the points of the
    straight edge, from -y to +y)"""
    N = 4*nQuarter #quads around the circle
    angles = -0.75*np.pi + np.linspace(0, 2*np.pi, 2*N+1) #starts at a corner of the square
    inner = Arc([0, 0], ri, angles)
    core = []
    if withCore:
        s = 0.45*ri #half the side of the square
        corners = Arc([0, 0], s*np.sqrt(2), angles[::2*nQuarter]) #the first again at the end
        sides = [np.linspace(corners[k], corners[k+1], 2*nQuarter+1) for k in range(4)]
        core = [QuadMeshBetweenLines(sides[0], sides[2][::-1], divisions=nQuarter, quadratic=True)]
        core += [QuadMeshBetweenLines(sides[k], inner[2*nQuarter*k:2*nQuarter*(k+1)+1], divisions=1, quadratic=True)
                 for k in range(4)]
    #the outline, counterclockwise from -135 degrees, for the bar along +x: the quarter -45 to 45 degrees of the circle
    #is replaced by the fillets and the straight edge at x = d1
    nFillet = (nQuarter - nBarY)//2
    pieces = [Arc([0, 0], ra, np.linspace(-0.75*np.pi, -0.25*np.pi, 2*nQuarter+1)),
              Arc([d1, -d1], f, np.linspace(0.75*np.pi, 0.5*np.pi, 2*nFillet+1)),
              np.linspace([d1, -hp], [d1, hp], 2*nBarY+1),
              Arc([d1, d1], f, np.linspace(1.5*np.pi, 1.25*np.pi, 2*nFillet+1)),
              Arc([0, 0], ra, np.linspace(0.25*np.pi, 1.25*np.pi, 4*nQuarter+1))]
    outer = np.vstack([p[:-1] for p in pieces[:-1]] + pieces[-1:])
    ring = QuadMeshBetweenLines(inner, outer, divisions=2, quadratic=True)
    straightEdge = pieces[2]
    #turned by phi about the origin and moved to center
    A = np.array([[np.cos(phi), -np.sin(phi)], [np.sin(phi), np.cos(phi)]])
    for mesh in core + [ring]:
        mesh['points'] = mesh['points'] @ A.T + center
    straightEdge = straightEdge @ A.T + center
    if np.cos(phi) < 0:
        straightEdge = straightEdge[::-1]
    return (core, ring, straightEdge)

def JoinQuadMeshes(meshes):
    """the quad meshes in one list of points, the coincident points joined; returns (points, [quads of each mesh])"""
    points = np.vstack([m['points'] for m in meshes])
    offsets = np.cumsum([0] + [len(m['points']) for m in meshes])
    (unique, first, inverse) = np.unique(np.round(points, 10) + 0., axis=0, return_index=True, return_inverse=True)
    inverse = inverse.ravel()
    return (points[first], [inverse[m['quads'] + offset] for (m, offset) in zip(meshes, offsets)])

(coreBolt, ringBolt, edge0) = Rounded([0, 0], 0, withCore=True)   #the end with the bolt, its core is the bolt
(dummy, ringHole, edge1) = Rounded([L, 0], np.pi, withCore=False) #the end with the hole
bar = QuadMeshBetweenLines(edge0, edge1, divisions=nBarX, quadratic=True)

(points2D, quads) = JoinQuadMeshes(coreBolt + [ringBolt, bar, ringHole])

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the 3D mesh: the link from z = -1.5 t to -0.5 t, the bolt from -0.5 t to 0.5 t
femInterface = FEMmodel()
femInterface.CreateExtrudedMesh({'points': points2D, 'quads': np.vstack(quads), 'edges': {}}, layers=layers, height=t,
                                 transformation=exu.HT(translation=[0, 0, -1.5*t]), elementType='Tet10', setPrefix='link.')
bolt = FEMmodel()
bolt.CreateExtrudedMesh({'points': points2D, 'quads': np.vstack(quads[:5]), 'edges': {}}, layers=layers, height=t,
                        transformation=exu.HT(translation=[0, 0, -0.5*t]), elementType='Tet10', setPrefix='bolt.')
femInterface.Merge(bolt, tolerance=1e-8)

mat = MaterialSolidBasic(youngsModulus=Emodulus, poissonsRatio=nu, density=rho)
femInterface.ComputeMassAndStiffnessMatrices(mat)
print("number of nodes = ", femInterface.NumberOfNodes())

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#interfaces and sensor nodes
pLeft = [0,0,0] #midpoint of bolt
pRight = [L,0,-t] #midpoint of hole
pMid = [0.5*L,hp,-0.5*t] #midpoint of bar
pTip = [L+ra,0,-0.5*t] #tip of the link

nMid = femInterface.GetNodeAtPoint(pMid) #the structured mesh has nodes at both points
print("pMid=",pMid,", nMid=",nMid)
nTip = femInterface.GetNodeAtPoint(pTip)
print("pTip=",pTip,", nTip=",nTip)

tV = np.array([0,0,0.5*t-f2]) #the cylindrical part of bolt and hole in CMSexampleCourse.py
nodesLeft = femInterface.GetNodesOnCylinder(pLeft-tV, pLeft+tV, ri)
nodesRight = femInterface.GetNodesOnCylinder(pRight-tV, pRight+tV, ri)

lenNodesLeft = len(nodesLeft)
weightsNodesLeft = np.array((1./lenNodesLeft)*np.ones(lenNodesLeft))

lenNodesRight = len(nodesRight)
weightsNodesRight = np.array((1./lenNodesRight)*np.ones(lenNodesRight))

boundaryList = [nodesLeft, nodesRight]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#compute modes
print("compute modes... ")
start_time = time.time()

if useHCBmodes:
    femInterface.ComputeHurtyCraigBamptonModes(interfaces=boundaryList,
                                               nEigenModes=nModes,
                                               useSparseSolver=True,
                                               computationMode = HCBstaticModeSelection.RBE2)
else:
    femInterface.ComputeEigenmodes(nModes, excludeRigidBodyModes = 6, useSparseSolver = True)

print("computation of modes needed %.3f seconds" % (time.time() - start_time))
print("eigen freq.=", femInterface.GetEigenFrequenciesHz())

if computeStresses:
    varType = exu.OutputVariableType.StressLocal
    print("ComputePostProcessingModes ...")
    start_time = time.time()
    femInterface.ComputePostProcessingModes(material=mat, outputVariableType=varType)
    print("   ... needed %.3f seconds" % (time.time() - start_time))
    SC.visualizationSettings.contour.reduceRange=False
    SC.visualizationSettings.contour.outputVariable = varType
    SC.visualizationSettings.contour.outputVariableComponent = 0 #x-component

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the flexible body, gravity, the joint at the bolt
cms = ObjectFFRFreducedOrderInterface(femInterface)

objFFRF = cms.AddObjectFFRFreducedOrder(mbs, positionRef=[0,0,0],
                                        initialVelocity=[0,0,0],
                                        initialAngularVelocity=[0,0,0],
                                        color=[0.1,0.9,0.1,1.],
                                        )

oFFRF = objFFRF['oFFRFreducedOrder']
mBody = mbs.AddMarker(MarkerBodyMass(bodyNumber=oFFRF))
mbs.AddLoad(LoadMassProportional(markerNumber=mBody, loadVector= [0,-9.81,0]))

oGround = mbs.AddObject(ObjectGround(referencePosition = [0,0,0]))
mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber = oGround,
                                        localHT=exu.HT(translation=pLeft)))

#the offset compensates a mean of the interface nodes that is not exactly at the joint
mLeft = mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oFFRF,
                                              meshNodeNumbers=np.array(nodesLeft), #these are the meshNodeNumbers
                                              weightingFactors=weightsNodesLeft,
                                              localHT=HTtranslate(-femInterface.GetNodePositionsMean(nodesLeft)),
                                              ))
oJoint = mbs.AddObject(GenericJoint(markerNumbers=[mGround, mLeft],
                                    constrainedAxes = [1,1,1,1,1,0],
                                    visualization=VGenericJoint(axesRadius=0.05*ri, axesLength=1.5*t)))

fileDir = 'solution/'
sMidDispl = mbs.AddSensor(SensorSuperElement(bodyNumber=oFFRF,
                                             meshNodeNumber=nMid, #meshnode number!
                                             fileName=fileDir+'uMidNative'+str(nModes)+'modes.txt',
                                             outputVariableType = exu.OutputVariableType.Displacement))
sTipDispl = mbs.AddSensor(SensorSuperElement(bodyNumber=oFFRF,
                                             meshNodeNumber=nTip, #meshnode number!
                                             fileName=fileDir+'uTipNative'+str(nModes)+'modes.txt',
                                             outputVariableType = exu.OutputVariableType.Displacement))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#visualization
nodeDrawSize = 0.0025 #for joint drawing
SC.visualizationSettings.nodes.defaultSize = nodeDrawSize
SC.visualizationSettings.nodes.drawSimplified = False
SC.visualizationSettings.connectors.defaultSize = nodeDrawSize

SC.visualizationSettings.nodes.show = False
SC.visualizationSettings.nodes.showBasis = True #of rigid body node of reference frame
SC.visualizationSettings.nodes.basisSize = t*4
SC.visualizationSettings.bodies.deformationScaleFactor = 1 #use this factor to scale the deformation of modes

SC.visualizationSettings.view0.scene.showFaceEdges = True
SC.visualizationSettings.view0.scene.showFaces = True

SC.visualizationSettings.sensors.show = True
SC.visualizationSettings.sensors.drawSimplified = False
SC.visualizationSettings.sensors.defaultSize = nodeDrawSize*2
SC.visualizationSettings.markers.drawSimplified = False
SC.visualizationSettings.markers.show = False
SC.visualizationSettings.markers.defaultSize = nodeDrawSize*2

SC.visualizationSettings.loads.drawSimplified = False
SC.visualizationSettings.loads.defaultSize = t*3
SC.visualizationSettings.loads.defaultRadius = 0.05*t

SC.visualizationSettings.view0.window.renderWindowSize=[1280,720]
SC.visualizationSettings.openGL.multiSampling = 4

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#simulation
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
simulationSettings.solution.file.information = "ObjectFFRFreducedOrder test"

h=1e-3
tEnd = 2

simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.solution.file.write = True
simulationSettings.solution.file.writePeriod = h
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.solution.sensors.writePeriod = h
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
simulationSettings.show.computationTime = True

lifeVisualization = True

if lifeVisualization:
    SC.renderer.Start()
    SC.renderer.DoIdleTasks() #press space to continue

mbs.SolveDynamic(simulationSettings=simulationSettings)

uMid = mbs.GetSensorValues(sMidDispl)
print("nModes=", nModes, ", mid displacement=", uMid)

if lifeVisualization:
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop() #safely close rendering window!

mbs.PlotSensor(sensorNumbers=[sMidDispl,sMidDispl,sMidDispl], components=[0,1,2])
