#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A small wind turbine (rotor diameter 3.4 m, hub height 7.3 m) of three reduced flexible bodies
#           (ObjectFFRFreducedOrder) on a concrete foundation, in a field of grass: (1) the rotor: a hollow steel hub
#           with the rotor shaft and a light spinner cap, meshed by netgen (TET10), and three tapered and twisted
#           blades of glass-fibre composite, structured HEX20 lofted through six airfoil sections (chord, thickness and
#           twist interpolated smoothly between them), tied to the hub (TieSurfaces); reduced by Hurty-Craig-Bampton
#           modes of its two bearing seats plus the centrifugal stretch, with the geometric stiffening of the
#           centrifugal prestress (ComputeGeometricStiffeningMatrices); (2) the nacelle: a box of glass-fibre composite
#           with rounded edges and an opening for the shaft, two hollow steel plates inside as the bearing supports
#           and a yaw flange below, meshed by netgen (TET10); (3) the conical steel tower, a tube of HEX20 of
#           CreateCylinderMesh, clamped at its base. The nacelle is tied rigidly to the tower top, the shaft runs in
#           the two bearings of the plates (stiff spring-dampers between the rigid bearing rings,
#           MarkerSuperElementRigid). A drive torque runs the rotor up to about 500 rpm against the damping of the
#           generator between rotor and nacelle; a gusty wind loads tower and nacelle by their drag forces, distributed
#           mass-proportionally, and the blades by their thrust, distributed along the blade (both sinusoidal in time,
#           load vector user functions of time only); gravity on. The wind is that of a strong storm; the thick tower
#           deflects by about one centimeter (visualizationSettings.bodies.deformationScaleFactor shows it larger), the
#           thin blades bend visibly. The bodies are colored by their Mises stress, from the stress modes of the
#           materials of each body (ComputePostProcessingModes, 0 to 25 MPa). The console prints the rotor speed,
#           the tower top and blade tip deflections. The ground is drawn with grass and concrete textures of
#           CommonData_git (OpenGameArt, CC0) beside the Exudyn repository, in plain colors without them.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.FEM import FEMmodel, ObjectFFRFreducedOrderInterface, HCBstaticModeSelection, QuadMeshBetweenLines
from scipy.interpolate import PchipInterpolator
import numpy as np
import os
import time

try:
    import netgen.occ as occ
    from ngsolve import Mesh
except ImportError:
    raise ImportError('windTurbineFlexible.py needs NGsolve for the geometry of rotor and nacelle (netgen.occ): pip install ngsolve')

timer = time.time()
RBE2 = HCBstaticModeSelection.RBE2

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the materials; the spinner is a light foam-filled cap
composite = MaterialSolidBasic(density=1900, youngsModulus=2e10, poissonsRatio=0.3)
steel = MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3)
foam = MaterialSolidBasic(density=300, youngsModulus=2e9, poissonsRatio=0.3)
(white, grey, darkGrey) = ([0.92, 0.92, 0.9, 1], [0.55, 0.57, 0.6, 1], [0.3, 0.3, 0.32, 1])

#the geometry, z up, the rotor axis along x, the rotor upwind at +x, the wind blowing towards -x
(zFoundation, zTop) = (0.3, 7.0)            #the tower from the foundation to its top
(rTowerBase, rTowerTop, wallBase) = (0.21, 0.14, 0.016)
(xNacelle0, xNacelle1, yNacelle, zNacelle0, zNacelle1, wall) = (-0.75, 0.55, 0.3, 7.05, 7.6, 0.025)
zAxis = 7.32                                #the height of the rotor axis
xBearings = [0.35, -0.45]                   #the bearing plates, front and rear
(plateThickness, rBearingHole) = (0.04, 0.05)
xRotor = 0.8                                #the rotor plane, the origin of the rotor mesh
(rHub, hubHalfLength, rShaft, xShaftEnd) = (0.15, 0.15, 0.035, -1.45) #xShaftEnd in rotor coordinates
gravity = [0, 0, -9.81]

#the speed and the loads
rpm = 500
omegaRated = rpm*2*np.pi/60
runUpTime = 0.8                             #the time constant of the run-up
(windMean, windGust, gustFrequency) = (2000., 2000., 0.5) #the drag force of the wind on tower and nacelle together, N
(thrustMean, thrustGust) = (900., 600.)     #N, on the three blades
(bearingStiffness, bearingDamping) = (2e8, 2e4)

nModesRotor = 12
nModesNacelle = 8
nModesTower = 8
endTime = 6
stepSize = 2.5e-3

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def StraightenCurvedElements(fem, minQuality=0.05):
    """netgen curves the TET10 along the geometry, which distorts some of them: their mid nodes are set back to the
    middle of their edges; the mass and stiffness matrices must then be computed again"""
    elements = fem.GetSolidElements()
    for _ in range(3):
        bad = np.nonzero(fem.CheckMesh(returnDetails=True)['minScaledJacobian'] < minQuality)[0]
        if len(bad) == 0:
            break
        positions = fem.GetNodePositionsAsArray()
        for (k, (i, j)) in enumerate([(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]): #the mid nodes in the order of C3D10
            positions[elements[bad, 4 + k]] = 0.5*(positions[elements[bad, i]] + positions[elements[bad, j]])
        fem.nodes['Position'] = positions

#the rotor in its own coordinates: the axis x, the blade plane x = 0; the first blade along +z; hub, shaft and spinner
#of netgen, the hub hollow and open towards the spinner
hubOuter = occ.Cylinder(occ.Pnt(-hubHalfLength, 0, 0), occ.X, rHub, 2*hubHalfLength)
hub = hubOuter - occ.Cylinder(occ.Pnt(-hubHalfLength + 0.03, 0, 0), occ.X, rHub - 0.025, 2*hubHalfLength)
shaft = occ.Cylinder(occ.Pnt(xShaftEnd, 0, 0), occ.X, rShaft, -hubHalfLength - xShaftEnd)
hubShaft = hub + shaft
hubShaft.mat('steel')
spinner = (occ.Ellipsoid(occ.Axes((hubHalfLength, 0, 0), n=occ.X, h=occ.Y), 0.32, rHub)
           * occ.Box(occ.Pnt(hubHalfLength, -1, -1), occ.Pnt(1, 1, 1)))
spinner.mat('spinner')
rotorMesh = Mesh(occ.OCCGeometry(occ.Glue([hubShaft, spinner])).GenerateMesh(maxh=0.04, grading=0.5))
femRotor = FEMmodel()
femRotor.ImportMeshFromNGsolve(rotorMesh, material={'steel': steel, 'spinner': foam}, meshOrder=2)
StraightenCurvedElements(femRotor)

#the blades: structured HEX20 lofted through the sections - radius, chord, thickness and twist, interpolated
#smoothly between them - with an airfoil of the NACA type with a blunt trailing edge, one element through the
#thickness; the blade moves towards -y (rotation about +x), the twist turns the leading edge into the wind, the camber
#towards the lee side; the root lies on the hub, to which it is tied (TieSurfaces); the thin profiles bend visibly
bladeSections = [(rHub, 0.17, 0.36, 20), (0.32, 0.28, 0.15, 20), (0.65, 0.23, 0.11, 13),
                 (1.0, 0.18, 0.09, 8), (1.35, 0.13, 0.08, 5), (1.7, 0.085, 0.07, 3)]
radii = [section[0] for section in bladeSections]
(Chord, Thickness, Twist) = [PchipInterpolator(radii, [section[i] for section in bladeSections]) for i in (1, 2, 3)]
camber = -0.03

def HalfThickness(u, thickness):
    """the half thickness of the airfoil at the chord position u in [0, 1], per chord, with a blunt trailing edge"""
    return 5*thickness*(0.2969*np.sqrt(u) - 0.1260*u - 0.3516*u**2 + 0.2843*u**3 - 0.1015*u**4) + 0.02*u

def CamberLine(u, m=camber, p=0.4):
    return np.where(u < p, m/p**2*(2*p*u - u**2), m/(1 - p)**2*(1 - 2*p + 2*p*u - u**2))

def BladeMesh(k, nChord=10, nSpan=14):
    """the mesh of blade k: a quad mesh of the profile in the parameters (u, s), u along the chord, s in [-1, 1]
    through the thickness, extruded along the span and mapped onto the blade; denser at the leading edge, not at the
    trailing edge, where thin elements, long along the span, give spurious peaks of the stresses"""
    uEnd = 0.92*np.pi
    u = (1 - np.cos(np.linspace(0.35, uEnd, 2*nChord + 1)))/(1 - np.cos(uEnd))
    profile = QuadMeshBetweenLines([[ui, -1] for ui in u], [[ui, 1] for ui in u], divisions=1, quadratic=True)
    fem = FEMmodel()
    fem.CreateExtrudedMesh(profile, layers=nSpan, height=1., elementType='Hex20', setPrefix='blade' + str(k) + '.')
    (u, s, zeta) = fem.GetNodePositionsAsArray().T
    r = radii[0] + (radii[-1] - radii[0])*zeta
    (chord, thickness, twist) = (Chord(r), Thickness(r), -np.radians(Twist(r)))
    x = chord*(CamberLine(u) - s*HalfThickness(u, thickness))
    y = chord*(u - 0.35 - np.where(u == u.min(), 0.3*HalfThickness(u.min(), thickness)*(1 - s**2), 0.)) #the front rounded
    (x, y) = (np.cos(twist)*x + np.sin(twist)*y, -np.sin(twist)*x + np.cos(twist)*y)
    z = r + (np.sqrt(np.maximum(rHub**2 - y**2, 0)) - rHub)*np.clip(1 - (r - rHub)/0.08, 0, 1) #the root on the hub
    fem.nodes['Position'] = np.column_stack([x, y, z]) @ RotationMatrixX(2*np.pi/3*k).T
    return fem

nHub = femRotor.NumberOfNodes()
for k in range(3):
    femRotor.Merge(BladeMesh(k))
femRotor.AddElementSet('blades', femRotor.GetSolidElementsByType()['Hex20'][0])
for (name, material, color) in [('steel', steel, grey), ('spinner', foam, [0.85, 0.15, 0.1, 1]), ('blades', composite, white)]:
    femRotor.SetMaterial(material, name, color=color)
femRotor.ComputeMassAndStiffnessMatrices()
positions = femRotor.GetNodePositionsAsArray()
radial = np.linalg.norm(positions[:, 1:3], axis=1)
hubSurface = np.nonzero((np.arange(len(positions)) < nHub) & (np.abs(radial - rHub) < 1e-3*rHub))[0]
femRotor.AddSurfaceSet('hubSurface', femRotor.GetSolidElementFaces(hubSurface))
for k in range(3):
    femRotor.TieSurfaces('blade' + str(k) + '.bottom', 'hubSurface', tolerance=2e-3)
#the bearing seats: the nodes of the shaft surface at the plates, weighted equally
seats = [np.nonzero((np.abs(radial - rShaft) < 1e-3*rShaft) & (np.abs(positions[:, 0] - (x - xRotor)) <= 0.04))[0] for x in xBearings]
nBladeTip = int(np.argmax(positions[:, 2]))  #the tip of the first blade
femRotor.ComputeHurtyCraigBamptonModes([femRotor.GetInterface(seat, weights=np.ones(len(seat))) for seat in seats], nModesRotor,
                                       computationMode=RBE2, backend='ngsolve')
femRotor.ComputeStaticResponseModes(femRotor.GetInertiaLoadVectors()[:, 0], seats[0]) #the stretch of the spin about x
femRotor.ComputeGeometricStiffeningMatrices()  #the front seat clamped, as the frame
femRotor.ComputePostProcessingModes(outputVariableType=exu.OutputVariableType.StressLocal) #the stresses, by the materials stored

exu.Print('rotor:', femRotor.NumberOfNodes(), 'nodes,', rotorMesh.ne, 'TET10,', len(femRotor.GetSolidElementsByType()['Hex20'][0]),
          'HEX20, mass', round(np.sum(femRotor.GetMassMatrix())/3, 1), 'kg,', femRotor.modeBasis['matrix'].shape[1], 'modes;',
          round(time.time() - timer, 1), 's')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the nacelle in global coordinates: the cover with the opening for the shaft, the plates with the bearing holes, the flange
box = occ.Box(occ.Pnt(xNacelle0, -yNacelle, zNacelle0), occ.Pnt(xNacelle1, yNacelle, zNacelle1))
box = box.MakeFillet(box.edges, 0.1) #rounded edges
inner = occ.Box(occ.Pnt(xNacelle0 + wall, -yNacelle + wall, zNacelle0 + wall), occ.Pnt(xNacelle1 - wall, yNacelle - wall, zNacelle1 - wall))
inner = inner.MakeFillet(inner.edges, 0.1 - wall)
opening = occ.Cylinder(occ.Pnt(xNacelle1 - 2*wall, 0, zAxis), occ.X, 0.09, 4*wall)
cover = box - inner - opening
cover.mat('cover')
supports = []
for (k, x) in enumerate(xBearings):
    plate = occ.Box(occ.Pnt(x - 0.5*plateThickness, -yNacelle + wall, zNacelle0 + wall), occ.Pnt(x + 0.5*plateThickness, yNacelle - wall, zAxis + 0.14))
    hole = occ.Cylinder(occ.Pnt(x - plateThickness, 0, zAxis), occ.X, rBearingHole, 2*plateThickness)
    hole.faces.name = 'bearing' + str(k)
    supports.append(plate - hole)
flange = (occ.Cylinder(occ.Pnt(0, 0, zTop), occ.Z, rTowerTop, zNacelle0 + wall - zTop)
          - occ.Cylinder(occ.Pnt(0, 0, zTop - 0.01), occ.Z, rTowerTop - 0.04, 1))
flange.faces.Min(occ.Z).name = 'yaw'
steelParts = supports[0] + supports[1] + flange
steelParts.mat('steel')
nacelleMesh = Mesh(occ.OCCGeometry(occ.Glue([cover, steelParts])).GenerateMesh(maxh=0.1, grading=0.5))

femNacelle = FEMmodel()
femNacelle.ImportMeshFromNGsolve(nacelleMesh, material={'cover': composite, 'steel': steel}, meshOrder=2)
femNacelle.SetMaterial(composite, 'cover', color=white)
femNacelle.SetMaterial(steel, 'steel', color=darkGrey)

StraightenCurvedElements(femNacelle)
femNacelle.ComputeMassAndStiffnessMatrices()
(yawNodes, bearingNodes) = (femNacelle.GetNodeSet('yaw'), [femNacelle.GetNodeSet('bearing' + str(k)) for k in range(2)])
femNacelle.ComputeHurtyCraigBamptonModes([femNacelle.GetInterface(nodes) for nodes in [yawNodes] + bearingNodes], nModesNacelle,
                                         computationMode=RBE2, backend='ngsolve')
femNacelle.ComputePostProcessingModes(outputVariableType=exu.OutputVariableType.StressLocal)

exu.Print('nacelle:', femNacelle.NumberOfNodes(), 'nodes,', nacelleMesh.ne, 'TET10, mass', round(np.sum(femNacelle.GetMassMatrix())/3, 1), 'kg;',
          round(time.time() - timer, 1), 's')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the tower: a tube of HEX20, made conical by scaling the radius and the wall along the height
femTower = FEMmodel()
femTower.CreateCylinderMesh(length=zTop - zFoundation, radius=rTowerBase, innerRadius=rTowerBase - wallBase, divisions=(24, 1, 20),
                            elementType='Hex20', transformation=exu.HT(translation=[0, 0, zFoundation]))
towerPositions = femTower.GetNodePositionsAsArray()
taper = 1 - (1 - rTowerTop/rTowerBase)*(towerPositions[:, 2] - zFoundation)/(zTop - zFoundation)
towerPositions[:, 0:2] *= taper[:, None]
femTower.nodes['Position'] = towerPositions
femTower.SetMaterial(steel, color=[0.85, 0.86, 0.88, 1])
femTower.ComputeMassAndStiffnessMatrices()
(towerBase, towerTop) = (femTower.GetNodeSet('start'), femTower.GetNodeSet('end'))
femTower.ComputeHurtyCraigBamptonModes([femTower.GetInterface(towerBase), femTower.GetInterface(towerTop)], nModesTower, computationMode=RBE2, backend='ngsolve')
femTower.ComputePostProcessingModes(outputVariableType=exu.OutputVariableType.StressLocal)

exu.Print('tower:', femTower.NumberOfNodes(), 'nodes,', len(femTower.GetSolidElements()), 'HEX20, mass',
          round(np.sum(femTower.GetMassMatrix())/3, 1), 'kg;', round(time.time() - timer, 1), 's')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
SC = exu.SystemContainer()
mbs = SC.AddSystem()

#the ground: a field of grass and a concrete foundation; textures of CommonData_git, plain colors without it
textureFolder = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'CommonData_git', 'data', 'Exudyn',
                             'textures', 'OpenGameArt')
(grassFile, concreteFile) = (os.path.join(textureFolder, 'grass1_0.jpg'), os.path.join(textureFolder, 'concrete468.jpg'))
fs = 50
field = [[-fs, -fs, 0], [fs, -fs, 0], [fs, fs, 0], [-fs, fs, 0]]
foundation = graphics.Cylinder(pAxis=[0, 0, -0.1], vAxis=[0, 0, zFoundation + 0.1], radius=0.75, nTiles=48, color=[0.6, 0.6, 0.58, 1])
if os.path.isfile(grassFile) and os.path.isfile(concreteFile): #the textured look needs these files
    SC.renderer.AddTexture('grass', graphics.ImageFromFile(grassFile), interpretation=exu.TextureInterpretation.RGB)
    SC.renderer.AddTexture('concrete', graphics.ImageFromFile(concreteFile), interpretation=exu.TextureInterpretation.RGB)
    groundGraphics = [graphics.Quad(field, texture='grass', textureTiles=[10, 10]),
                      graphics.ProjectTexture(foundation, 'concrete', projection='cylindrical', size=0.6, tiles=4)]
else:
    groundGraphics = [graphics.Quad(field, color=[0.3, 0.5, 0.2, 1]), foundation]
ground = mbs.CreateGround(graphicsDataList=groundGraphics)

#the bodies: the tower clamped by its frame, the nacelle on it, the rotor in its plane at the axis
def Body(fem, position, color, geometricStiffening=False):
    cms = ObjectFFRFreducedOrderInterface(fem)
    body = cms.AddObjectFFRFreducedOrder(mbs, positionRef=position, gravity=gravity, color=color, stiffnessProportionalDamping=2e-3,
                                         geometricStiffening=geometricStiffening)
    return (cms, body, body['oFFRFreducedOrder'])

def RigidMarker(oBody, fem, nodes, point, rotation=np.eye(3), weights=None):
    """the rigid marker of the mesh nodes, placed at point (in the coordinates of the mesh), which their weighted mean
    misses by a little on the unstructured meshes; rotation turns the marker frame"""
    interface = fem.GetInterface(nodes, weights)
    return mbs.AddMarker(MarkerSuperElementRigid(bodyNumber=oBody, meshNodeNumbers=nodes, weightingFactors=interface['weights'],
                                                 localHT=exu.HT(rotation=rotation, translation=np.array(point) - interface['center'])))

(_, tower, oTower) = Body(femTower, [0, 0, 0], grey)
(_, nacelle, oNacelle) = Body(femNacelle, [0, 0, 0], white)
(cmsRotor, rotor, oRotor) = Body(femRotor, [xRotor, 0, zAxis], white, geometricStiffening=True)

mbs.AddObject(ObjectJointGeneric(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=ground)), mbs.AddMarker(MarkerNodeRigid(nodeNumber=tower['nRigidBody']))],
                                 constrainedAxes=[1]*6, visualization=VObjectJointGeneric(show=False)))
mbs.AddObject(ObjectJointGeneric(markerNumbers=[RigidMarker(oTower, femTower, towerTop, [0, 0, zTop]), RigidMarker(oNacelle, femNacelle, yawNodes, [0, 0, zTop])],
                                 constrainedAxes=[1]*6, visualization=VObjectJointGeneric(show=False)))

#the bearings, the front one also axial; the generator damping between the rear bearing rings, about x
axisX = RotationMatrixY(0.5*np.pi) #the z-axis of the markers along the rotor axis
bearingMarkers = []
for k in range(2):
    mNacelle = RigidMarker(oNacelle, femNacelle, bearingNodes[k], [xBearings[k], 0, zAxis], axisX)
    mRotor = RigidMarker(oRotor, femRotor, seats[k], [xBearings[k] - xRotor, 0, 0], axisX, np.ones(len(seats[k])))
    stiffness = [bearingStiffness if (k == 0 or i > 0) else 0 for i in range(3)]
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mNacelle, mRotor], stiffness=stiffness, damping=[s*bearingDamping/bearingStiffness for s in stiffness],
                                        visualization=VCartesianSpringDamper(show=False)))
    bearingMarkers.append((mNacelle, mRotor))
inertiaAxis = cmsRotor.inertiaLocal[0][0] if np.ndim(cmsRotor.inertiaLocal) == 2 else cmsRotor.inertiaLocal[0]
generatorDamping = inertiaAxis/runUpTime
mbs.AddObject(TorsionalSpringDamper(markerNumbers=list(bearingMarkers[1]), damping=generatorDamping, visualization=VTorsionalSpringDamper(show=False)))

#the loads, of time only: the drive torque of the wind on the rotor, the drag of the wind on tower and nacelle (as an
#acceleration of their mass), the thrust on the blades
masses = [np.sum(fem.GetMassMatrix())/3 for fem in [femTower, femNacelle]]
def Gust(t):
    return np.sin(2*np.pi*gustFrequency*t)
def UFtorque(mbs, t, loadVector):
    return [generatorDamping*omegaRated*(1 + 0.1*Gust(t)), 0, 0]
def UFwind(mbs, t, loadVector):
    return [-(windMean + windGust*Gust(t))/sum(masses), 0, 0]
def UFthrust(mbs, t, loadVector): #per blade
    return [-(thrustMean + thrustGust*Gust(t))/3, 0, 0]
mRotorFrame = mbs.AddMarker(MarkerNodeRigid(nodeNumber=rotor['nRigidBody']))
mbs.AddLoad(LoadTorqueVector(markerNumber=mRotorFrame, loadVector=[1, 0, 0], loadVectorUserFunction=UFtorque))
for oBody in [oTower, oNacelle]:
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=oBody)), loadVector=[1, 0, 0], loadVectorUserFunction=UFwind))
for k in range(3): #the thrust along each blade, on its nodes outside the radius 0.5 m, growing with the radius
    local = positions @ RotationMatrixX(2*np.pi/3*k) #the coordinates turned back to the first blade
    nodes = np.nonzero((np.arange(len(positions)) >= nHub) & (local[:, 2] > 0.5) & (np.abs(local[:, 1]) < 0.3))[0]
    weights = local[nodes, 2]/np.sum(local[nodes, 2])
    mThrust = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oRotor, meshNodeNumbers=nodes, weightingFactors=weights))
    mbs.AddLoad(LoadForceVector(markerNumber=mThrust, loadVector=[1, 0, 0], loadVectorUserFunction=UFthrust))

#the sensors: the rotor speed, the tower top, the flexible deflection of the blade tip in the rotor frame
sSpeed = mbs.AddSensor(SensorNode(nodeNumber=rotor['nRigidBody'], outputVariableType=exu.OutputVariableType.AngularVelocity, storeInternal=True))
mTowerTop = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oTower, meshNodeNumbers=towerTop, weightingFactors=[1/len(towerTop)]*len(towerTop)))
sTowerTop = mbs.AddSensor(SensorMarker(markerNumber=mTowerTop, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))
sTip = mbs.AddSensor(SensorSuperElement(bodyNumber=oRotor, meshNodeNumber=nBladeTip, outputVariableType=exu.OutputVariableType.DisplacementLocal,
                                        storeInternal=True))
mbs.Assemble()
exu.Print('rotor inertia about its axis', round(inertiaAxis, 2), 'kg m^2; the model assembled after', round(time.time() - timer, 1), 's')

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.endTime = endTime
simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.8
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.newton.modifiedNewtonInLocalFrame = True #the Jacobian turned with the rotor
simulationSettings.timeIntegration.newton.maxModifiedNewtonIterations = 6
simulationSettings.solution.storeInternal = True
simulationSettings.solution.file.writePeriod = 0.005
simulationSettings.solution.sensors.writePeriod = 0.005

v = SC.visualizationSettings
v.general.autoFitScene = False
v.view0.scene.drawWorldBasis = False
v.view0.scene.showMeshEdges = False
v.general.useGradientBackground = True
v.general.backgroundColor = [0.45, 0.65, 0.92, 1]
v.general.backgroundColorBottom = [0.85, 0.92, 1, 1]
v.general.showSolverInformation = False
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.connectors.show = False
v.view0.window.renderWindowSize = [1600, 1200]
v.openGL.multiSampling = 4
v.openGL.light0.position = [5, 3, 15, 1]
v.openGL.light0.shadow = 0.25
v.openGL.light0.lightRadius = 0.2
v.openGL.lightModelAmbient = [0.45, 0.45, 0.45, 1]
v.view0.camera.perspective = 0.4
viewRotation = RotationMatrixX(-0.42*np.pi) @ RotationMatrixZ(-0.3*np.pi) #the view from upwind and aside
v.openGL.advanced.initialModelRotation = viewRotation.T.tolist()
v.openGL.advanced.initialCenterPoint = (viewRotation @ [0, 0, 4.7]).tolist() #in the coordinates of the view
v.openGL.advanced.initialZoom = 5.3
v.contour.outputVariable = exu.OutputVariableType.StressLocal
v.contour.outputVariableComponent = -1 #the Mises stress
v.contour.automaticRange = False
(v.contour.minValue, v.contour.maxValue) = (0, 25e6)
v.contour.advanced.colorBarPrecision = 3
v.contour.advanced.contourColorMax = [0.6, 0.05, 0.05, 1]

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

speed = mbs.GetSensorStoredData(sSpeed)
towerTopData = mbs.GetSensorStoredData(sTowerTop)
tip = mbs.GetSensorStoredData(sTip)
exu.Print('computation time', round(time.time() - timer, 1), 's')
exu.Print('rotor speed in the last 2 s:', round(np.mean(speed[speed[:, 0] >= endTime - 2, 1])*60/(2*np.pi), 1), 'rpm on average (driven to', rpm,
          'rpm, the torque oscillating with the gusts)')
exu.Print('tower top deflection along x: min', round(1000*np.min(towerTopData[:, 1] - towerTopData[0, 1]), 1), 'mm, max',
          round(1000*np.max(towerTopData[:, 1] - towerTopData[0, 1]), 1), 'mm')
exu.Print('blade tip deflection in the rotor frame, largest', round(1000*np.max(np.linalg.norm(tip[:, 1:4], axis=1)), 1), 'mm, at the end',
          np.round(1000*tip[-1, 1:4], 1), 'mm')

mbs.SolutionViewer()
