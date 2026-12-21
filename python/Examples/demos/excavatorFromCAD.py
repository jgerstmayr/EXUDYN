#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  A compact excavator from a CAD assembly with exudyn.geometry: the undercarriage with tracks and a dozer
#           blade, the slewing upper carriage with the cab, the boom, the stick, the bucket with its linkage (the
#           rocker and the connecting link) and three hydraulic cylinders, each a barrel and a rod, built in the
#           script, written as STEP and read back as a CAD file would be. ContactPairs finds the pins in their bores
#           (a radial gap of 0.3 mm) and suggests a revolute joint for each; the model description
#           (excavatorFromCAD.json beside this file) says which parts are fixed, the densities and colors, the pairs
#           that connect nothing (a rod in its barrel, the connecting link on the bucket) and the faces where the
#           script attaches the actuators. The GeometryViewer opens with it: choose the body types of the parts and
#           the roles of the faces, save it with 'save...' and close the dialog; CreateMultibodyModel then builds the
#           model of the description and the script simulates it. The shipped description has rigid bodies; with the
#           body type 'ffrf' the boom becomes a reduced flexible body (its options are in the description).
#           A closed loop of revolute joints with parallel axes is a planar mechanism with three redundant
#           constraints in space; the script closes each loop with a joint that constrains only the directions of the
#           plane: a rod slides in its barrel by a prismatic joint of the plane, the connecting link holds the bucket
#           by a revolute joint of the plane, so that the model has four degrees of freedom and no redundant
#           constraint. The cylinders are ObjectConnectorHydraulicActuatorSimple between the pins of barrel and rod,
#           with the pressure build-up of both chambers; their proportional valves follow a digging cycle given by the
#           strokes - reach out, dig with the stick, curl the bucket, lift, swing to the side, dump and swing back -
#           and the slewing drive follows a prescribed angle. The soil acts on the cutting edge below the ground with
#           a force against its motion, growing with the depth, and a support against going deeper. The initial
#           pressures hold the arm in its static equilibrium, from a static solution with the cylinders locked by
#           distance constraints. The console prints the pressures, the deepest cut and the largest soil force. The
#           ground is drawn with the texture dirt2.jpg of OpenGameArt (CC0) from the CommonData repository beside the
#           Exudyn repository, in a plain color without it. Needs netgen.occ (pip install netgen-mesher) and, for the
#           dialog, a Qt binding (pip install PySide6-Essentials); without a dialog the description of the file is
#           used.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import time
import numpy as np
import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
from exudyn.basicUtilities import OutputFilePath
import netgen.occ #noqa: F401 - exudyn.geometry needs netgen.occ
import exudyn.geometry as eg

showDialog = True     #False: no GeometryViewer, the description of the file is simulated
here = os.path.dirname(os.path.abspath(__file__))
descriptionFile = os.path.join(here, 'excavatorFromCAD.json')
timer = time.time()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the parameters, in m: x forward, z up, the arm in the plane y = 0, its pins along y; a machine of about 3.5 t
def U(degrees):
    """the unit vector of an angle in the plane (x, z)"""
    return np.array([np.cos(np.radians(degrees)), np.sin(np.radians(degrees))])

(boomAngle1, boomAngle2, stickAngle, tipAngle) = (55, -20, -60, -125) #the pose of the drawing, in degrees
A = np.array([0.60, 1.00])                  #the foot of the boom on the upper carriage
K = A + 1.40*U(boomAngle1)                  #the bend of the boom
B = K + 1.30*U(boomAngle2)                  #the pin of the stick on the boom
(e, f) = (U(stickAngle), U(stickAngle + 90)) #along the stick, downwards, and normal to it, outwards
C = B + 1.30*e                              #the pin of the bucket on the stick
H = B - 0.32*e + 0.03*f                     #the heel of the stick: the rod of the stick cylinder
P0 = np.array([0.98, 0.62])                 #the barrel of the boom cylinder on the upper carriage
P1 = A + 0.95*U(boomAngle1) + 0.17*U(boomAngle1 - 90) #the rod of the boom cylinder below the boom
S0 = K + 0.22*U(boomAngle1 + 90) - 0.10*U(boomAngle1) #the barrel of the stick cylinder on the boom
Bc = B + 0.20*e + 0.17*f                    #the barrel of the bucket cylinder on the stick
R0 = C - 0.20*e + 0.12*f                    #the pin of the rocker on the stick
D = C + 0.20*U(stickAngle + 60)             #the pin of the connecting link on the bucket
(rockerLength, linkLength) = (0.32, 0.38)
def CircleIntersection(p0, r0, p1, r1):
    """the intersection of two circles in the plane, the one on the left of p0 -> p1"""
    d = np.linalg.norm(p1 - p0)
    a = (r0**2 - r1**2 + d**2)/(2*d)
    n = np.array([-(p1 - p0)[1], (p1 - p0)[0]])/d
    return p0 + a*(p1 - p0)/d + np.sqrt(r0**2 - a**2)*n
Q = CircleIntersection(R0, rockerLength, D, linkLength) #the common pin of rocker, link and bucket cylinder rod
bucketRadius = 0.65                         #from the pin to the cutting edge

#the cylinders: (pin of the barrel, pin of the rod, length at stroke 0, stroke, bore, rod diameter)
cylinders = {'boomCylinder':   (P0, P1, 0.80, 0.55, 0.090, 0.050),
             'stickCylinder':  (S0, H, 1.24, 0.42, 0.080, 0.045),
             'bucketCylinder': (Bc, Q, 0.72, 0.46, 0.070, 0.040)}
(rPin, gap) = (0.03, 3e-4)   #the radius of the pins and the radial gap in their bores
(pSystem, pTank) = (200e5, 2e5)
yAxis = [0, 1, 0]
(steel, glass) = ([0.62, 0.63, 0.65], [0.20, 0.27, 0.32]) #the colors of the pins and the windows

#the materials: the arms are welded box sections and the upper carriage carries the engine and the cab, so their
#density is the mass of the part over the volume of its drawing (a material of steel with that density, added to the
#standard materials of the description); the parts not listed are Steel
densities = {'upperCarriage': 1100., 'boom': 3200., 'stick': 2800.}
(endTime, stepSize) = (11., 1e-3)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the geometry
def X(p, y=0.):
    """a point of the plane (x, z) in space"""
    return [float(p[0]), float(y), float(p[1])]

def Plate(points, y0, y1):
    """a polygon of the plane (x, z) extruded from y0 to y1"""
    return eg.ExtrudePolygon([[float(p[0]), float(p[1])] for p in points], y1 - y0, origin=[0, y1, 0],
                             normal=[0, -1, 0], xAxis=[1, 0, 0])

def Disk(p, r, y0, y1):
    """a cylinder along y at the point p of the plane, from y0 to y1"""
    return eg.Cylinder(X(p, y0), yAxis, r, y1 - y0)

def Pair(solid, y0, y1):
    """a solid of the function solid(y0, y1) and its mirror at the plane y = 0"""
    return solid(y0, y1) + solid(-y1, -y0)

def Lug(p, r, base0, base1):
    """the outline of a lug: around the pin p with radius r, down to the base points base0 and base1"""
    m = 0.5*(base0 + base1)
    n = (p - m)/np.linalg.norm(p - m)
    t = np.array([-n[1], n[0]])
    if np.dot(base1 - base0, t) < 0:
        (base0, base1) = (base1, base0)
    return [base0, base1, p + r*t, p - r*t]

def Clevis(p, r, y0, y1, base0, base1):
    """two lugs from y0 to y1 and mirrored, with the pin across them"""
    lug = lambda a, b: Plate(Lug(p, r, base0, base1), a, b) + Disk(p, r, a, b)
    return Pair(lug, y0, y1) + Disk(p, rPin, -y1, y1)

def Bore(part, p, y):
    """the part with a bore for a pin at p, through |y| <= y"""
    return part - Disk(p, rPin + gap, -y, y)

def Offset(polyline, heights):
    """the outline around a polyline of the plane with a half height at each point (the normals at the corners
    halfway between the segments)"""
    (upper, lower) = ([], [])
    for (i, p) in enumerate(polyline):
        tangents = [polyline[j + 1] - polyline[j] for j in (i - 1, i) if 0 <= j < len(polyline) - 1]
        t = sum(t/np.linalg.norm(t) for t in tangents)
        n = np.array([-t[1], t[0]])/np.linalg.norm(t)
        upper.append(p + heights[i]*n)
        lower.append(p - heights[i]*n)
    return upper + lower[::-1]

def Excavator():
    """the parts of the excavator as an assembly, in the pose of the drawing; the faces of the pins of the
    cylinders, the slewing ring and the cutting edge named"""
    parts = []
    def Part(g, name):
        g.Solids().Name(name)
        g.Faces(surfaceType='cylinder', radius=rPin).Color(steel)
        g.name = name
        parts.append(g)
        return g

    #the undercarriage: the frame with the slewing ring, the tracks and the dozer blade
    frame = eg.Box([-0.60, -0.55, 0.15], [0.60, 0.55, 0.40]) + eg.Cylinder([0, 0, 0.40], [0, 0, 1], 0.45, 0.10)
    frame = frame - eg.Cylinder([0, 0, 0.40], [0, 0, 1], 0.25 + gap, 0.10)
    for s in (-1, 1): #the arms of the blade
        frame = frame + eg.Box([0.55, min(s*0.40, s*0.50), 0.17], [1.09, max(s*0.40, s*0.50), 0.27])
    Part(frame, 'frame')
    for (s, side) in ((-1, 'Right'), (1, 'Left')):
        (y0, y1) = sorted((s*0.55, s*0.85))
        track = (eg.Box([-0.76, y0, 0.], [0.76, y1, 0.48]) + eg.Cylinder([-0.76, y0, 0.24], yAxis, 0.24, 0.30)
                 + eg.Cylinder([0.76, y0, 0.24], yAxis, 0.24, 0.30))
        Part(track, 'track' + side)
    blade = eg.Box([1.09, -0.85, 0.03], [1.17, 0.85, 0.40])
    blade = blade.Fillet(blade.Edges(direction=yAxis, inBox=([1.10, -1, 0.3], [1.2, 1, 0.5])), 0.03)
    Part(blade, 'blade')

    #the upper carriage: the deck with the rounded tail, the counterweight, the cab, the tank and the swing bracket
    tail = [[0.85*np.cos(a), 0.85*np.sin(a)] for a in np.linspace(np.radians(62), np.radians(298), 25)]
    outline = [[0.45, -0.75], [0.45, 0.75]] + tail
    deck = eg.ExtrudePolygon(outline, 0.21, origin=[0, 0, 0.51])
    a0 = np.arccos(-0.15/0.85) #the counterweight: the tail behind x = -0.15
    counterweight = eg.ExtrudePolygon([[0.85*np.cos(a), 0.85*np.sin(a)] for a in np.linspace(a0, 2*np.pi - a0, 13)],
                                      0.55, origin=[0, 0, 0.72])
    counterweight = counterweight.Fillet(counterweight.Edges(direction=yAxis, inBox=([-0.16, -1, 1.26], [-0.14, 1, 1.28])), 0.05)
    cab = eg.Box([-0.40, 0.16, 0.72], [0.42, 0.76, 2.30])
    cab = cab.Fillet(cab.Edges(direction=[0, 0, 1]), 0.06)
    windows = [eg.Box([0.40, 0.22, 1.15], [0.43, 0.70, 2.20]),   #the front
               eg.Box([-0.30, 0.74, 1.10], [0.32, 0.77, 2.20]),  #the door side
               eg.Box([-0.30, 0.15, 1.10], [0.32, 0.18, 2.20])]  #the side of the boom
    for w in windows:
        cab = cab - w
    tank = eg.Box([-0.14, -0.75, 0.72], [0.40, -0.18, 1.05])
    tank = tank.Fillet(tank.Edges(inBox=([-1, -1, 1.04], [1, 1, 1.06])), 0.03)
    bracket = eg.Box([0.30, -0.11, 0.72], [0.70, 0.11, 0.80]) + eg.Box([0.40, -0.09, 0.52], [0.90, 0.09, 0.72])
    bracket = bracket + Clevis(A, 0.09, 0.082, 0.11, np.array([0.35, 0.80]), np.array([0.70, 0.80]))
    bracket = bracket + Clevis(P0, 0.065, 0.062, 0.087, np.array([0.80, 0.52]), np.array([0.90, 0.72]))
    slewPin = eg.Cylinder([0, 0, 0.42], [0, 0, 1], 0.25, 0.09)
    upper = deck + counterweight + cab + tank + bracket + slewPin
    upper.Faces(surfaceType='cylinder', radius=0.25).Expect(1).Name('slewRing')
    for box in [([0.399, 0.2, 1.1], [0.401, 0.72, 2.2]), ([-0.3, 0.739, 1.1], [0.32, 0.741, 2.2]),
                ([-0.3, 0.179, 1.1], [0.32, 0.181, 2.2])]: #the glass at the bottom of the window recesses
        upper.Faces(surfaceType='plane', inBox=box).Expect(1).Color(glass)
    Part(upper, 'upperCarriage')

    #the boom: a bent box section, narrow at the nose that enters the stick
    boom = Plate(Offset([A, K, B], [0.085, 0.13, 0.075]), -0.08, 0.08) + Disk(A, 0.085, -0.08, 0.08)
    boom = boom.Fillet(boom.Edges(direction=yAxis, near=X(K + 0.13*U(boomAngle1 + 90 + 0.5*(boomAngle2 - boomAngle1)))), 0.25)
    boom = boom - Pair(lambda a, b: Disk(B, 0.45, a, b), 0.05, 0.081) + Disk(B, 0.075, -0.05, 0.05)
    boom = boom + Clevis(P1, 0.06, 0.042, 0.065, A + 0.80*U(boomAngle1), A + 1.10*U(boomAngle1))
    boom = boom + Clevis(S0, 0.065, 0.057, 0.08, K - 0.25*U(boomAngle1), K + 0.05*U(boomAngle2))
    Part(Bore(Bore(boom, A, 0.08), B, 0.05), 'boom')

    #the stick: a box section with a slot at the top for the nose of the boom and the eyes of two cylinders
    def Stick(s, t):
        return B + s*e + t*f
    outline = [Stick(-0.36, -0.07), Stick(0.0, -0.11), Stick(1.30, -0.07), Stick(1.30, 0.07), Stick(1.16, 0.08),
               Stick(1.10, 0.17), Stick(1.02, 0.17), Stick(0.92, 0.10), Stick(0.40, 0.12), Stick(0.30, 0.23),
               Stick(0.12, 0.23), Stick(0.02, 0.12), Stick(-0.36, 0.09)]
    stick = Plate(outline, -0.09, 0.09) + Disk(H, 0.065, -0.09, 0.09) + Disk(B, 0.09, -0.09, 0.09)
    stick = stick + Disk(Bc, 0.065, -0.09, 0.09) + Disk(R0, 0.055, -0.09, 0.09)
    stick = stick - Disk(B, 0.46, -0.052, 0.052)
    stick = stick + Disk(B, rPin, -0.09, 0.09) + Disk(H, rPin, -0.09, 0.09) + Disk(Bc, rPin, -0.09, 0.09)
    stick = stick + Disk(C, 0.07, -0.118, 0.118) + Disk(R0, rPin, -0.115, 0.115)
    Part(Bore(stick, C, 0.118), 'stick')

    #the bucket, in the coordinates u from the pin C to the cutting edge and v to its back
    tip = U(tipAngle)
    back = np.array([-tip[1], tip[0]])
    if np.dot(back, D - C) < 0:
        back = -back
    def Bucket(u, v):
        return C + u*tip + v*back
    (width, thickness) = (0.55, 0.012)
    outer = [Bucket(u, v) for (u, v) in [(bucketRadius, 0.), (0.60, 0.14), (0.50, 0.25), (0.36, 0.31), (0.20, 0.32),
                                          (0.09, 0.27), (0.06, 0.18), (0.06, -0.20), (0.11, -0.27)]]
    inner = [Bucket(u, v) for (u, v) in [(0.632, 0.), (0.585, 0.133), (0.49, 0.236), (0.355, 0.295), (0.205, 0.305),
                                          (0.10, 0.258), (0.073, 0.18), (0.073, -0.195), (0.125, -0.33), (0.70, -0.10)]]
    bucket = (Plate(outer, -0.5*width, 0.5*width)
              - Plate(inner, -0.5*width + thickness, 0.5*width - thickness))
    for y in (-0.21, -0.07, 0.07, 0.21): #the teeth
        tooth = [Bucket(u, v) for (u, v) in [(0.58, 0.05), (bucketRadius + 0.02, 0.025), (bucketRadius + 0.09, -0.10),
                                              (0.60, -0.03)]]
        bucket = bucket + Plate(tooth, y - 0.025, y + 0.025)
    (dU, dV) = (np.dot(D - C, tip), np.dot(D - C, back)) #the lugs of the pins C and D
    lugOutline = [Bucket(u, v) for (u, v) in [(0.07, -0.10), (0.07, 0.26), (dU, dV + 0.055), (dU - 0.055, dV),
                                                (-0.06, 0.), (0., -0.06)]]
    bucket = bucket + Pair(lambda a, b: Plate(lugOutline, a, b) + Disk(C, 0.06, a, b) + Disk(D, 0.055, a, b), 0.12, 0.15)
    bucket = bucket + Disk(C, rPin, -0.15, 0.15) + Disk(D, rPin, -0.15, 0.15)
    bucket.Faces(surfaceType='plane', near=X(Bucket(0.625, 0.07))).Expect(1).Name('cuttingEdge')
    bucket.Faces(surfaceType='cylinder', radius=rPin, near=X(D, 0.)).Expect(1).Name('bucketLinkPin')
    Part(bucket, 'bucket')

    #the linkage: the rocker of two plates with the common pin, the connecting link with a slot for the rod eye
    rocker = Pair(lambda a, b: Plate(Lug(Q, 0.045, R0 + 0.045*f, R0 - 0.045*f), a, b) + Disk(R0, 0.045, a, b)
                  + Disk(Q, 0.045, a, b), 0.095, 0.115)
    Part(Bore(rocker + Disk(Q, rPin, -0.115, 0.115), R0, 0.115), 'rocker')
    normal = np.array([D[1] - Q[1], Q[0] - D[0]])/linkLength
    link = Plate(Lug(Q, 0.05, D + 0.05*normal, D - 0.05*normal), -0.07, 0.07) + Disk(D, 0.05, -0.07, 0.07)
    link = Bore(Bore(link - Disk(Q, 0.075, -0.042, 0.042), Q, 0.07), D, 0.07)
    link.Faces(surfaceType='cylinder', radius=rPin + gap, near=X(D)).Expect(1).Name('linkBucketBore')
    Part(link, 'link')

    #the hydraulic cylinders: the barrel with the bore of the rod, the rod with its eye
    for (name, (p, q, length0, stroke, bore, rod)) in cylinders.items():
        dPlane = (q - p)/np.linalg.norm(q - p)
        d = X(dPlane)
        rBarrel = 0.5*bore + 0.01
        (rEye, eyeWidth) = (rBarrel + 0.005, 2*rBarrel + 0.01)
        lengthBarrel = length0 - 0.06                       #from its pin to the gland
        lengthRod = length0 + stroke - lengthBarrel + 0.04  #from its pin to the piston, inside at full stroke
        start = rPin + 0.015
        barrel = (Disk(p, rEye, -0.5*eyeWidth, 0.5*eyeWidth)
                  + eg.Cylinder(X(p + start*dPlane), d, rBarrel, lengthBarrel - start))
        barrel = barrel - eg.Cylinder(X(p + 0.5*lengthBarrel*dPlane), d, 0.5*rod + gap, 0.5*lengthBarrel)
        barrel = Bore(barrel, p, 0.5*eyeWidth)
        barrel.Faces(surfaceType='cylinder', radius=rPin + gap).Expect(1).Name(name + 'Barrel')
        Part(barrel, name + 'Barrel')
        rodPart = (eg.Cylinder(X(q - lengthRod*dPlane), d, 0.5*rod, lengthRod - rPin - 0.005)
                   + Disk(q, 0.045, -0.038, 0.038))
        rodPart = Bore(rodPart, q, 0.038)
        rodPart.Faces(surfaceType='cylinder', radius=rPin + gap).Expect(1).Name(name + 'Rod')
        Part(rodPart, name + 'Rod')
    return eg.Assembly(parts, name='excavator')


def DefaultDescription(geo):
    """the description shipped as excavatorFromCAD.json: the undercarriage fixed, rigid bodies of the materials, the
    colors of an excavator, the rods free in their barrels, the link free on the bucket, the faces of the actuators"""
    desc = eg.ModelDescription(geo, parts='solids', pairOptions={'clearance': 5e-4})
    for name in ['frame', 'track*', 'blade']:
        desc.SetPart(name, bodyType='ground')
    desc.SetPart('boom', options={'nModes': 6, 'maxMeshSize': 0.05}) #used if the boom is made a flexible body
    for (name, density) in densities.items():
        desc.AddMaterial(name + 'Steel', density=density, youngsModulus=2.1e11, poissonsRatio=0.3)
        desc.SetPart(name, material=name + 'Steel')
    yellow = [0.95, 0.68, 0.05]
    for (name, color) in [('frame', [0.22, 0.22, 0.23]), ('track*', [0.07, 0.07, 0.07]), ('blade', yellow),
                          ('upperCarriage', yellow), ('boom', yellow), ('stick', yellow), ('bucket', [0.18, 0.18, 0.19]),
                          ('rocker', [0.18, 0.18, 0.19]), ('link', [0.18, 0.18, 0.19]), ('*Barrel', yellow),
                          ('*Rod', [0.86, 0.87, 0.89])]:
        desc.SetPart(name, color=color)
    for name in cylinders: #the rod slides in the barrel: the script adds the prismatic joint
        desc.SetCoupling('none', parts=[name + 'Barrel', name + 'Rod'])
    desc.SetCoupling('none', parts=['link', 'bucket']) #the script closes the loop of the linkage
    for name in loadFaces:
        desc.SetFace(geo.Faces(name=name).Expect(1), role='load')
    return desc


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the CAD file: written and read back
stepFile = OutputFilePath('solution/excavatorFromCAD.step')
Excavator().SaveSTEP(stepFile)
geo = eg.ImportSTEP(stepFile)
print(geo.Describe(maxLines=8))

#the faces of the actuators and the loads, named in the CAD geometry
loadFaces = ['slewRing', 'cuttingEdge', 'bucketLinkPin', 'linkBucketBore'] + [name + part for name in cylinders
                                                                           for part in ('Barrel', 'Rod')]
if os.path.isfile(descriptionFile):
    desc = eg.ModelDescription.Load(descriptionFile, geo)
else:
    desc = DefaultDescription(geo)
    desc.Save(descriptionFile)
if showDialog: #choose the body types and the interfaces; 'save...' writes the file, close to simulate
    desc = eg.GeometryViewer(geo, description=desc, fileName=descriptionFile,
                             title='excavatorFromCAD: body types and faces; close to simulate').description
for name in loadFaces: #the actuators need a marker: a face without a role becomes a load face
    face = geo.Faces(name=name).Expect(1).Ids()[0]
    if not desc.faces.get(face, {}).get('role'):
        desc.SetFace(face, role='load')
print(desc.BodiesText())
print('geometry and description after', round(time.time() - timer, 1), 's')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the multibody model of the description
SC = exu.SystemContainer()
mbs = SC.AddSystem()
model = eg.CreateMultibodyModel(mbs, geo, description=desc, gravity=[0, 0, -9.81], addEdges=False)
print(model['text'])
oGround = model['ground']['objectNumber']
markers = {name: m for body in model['bodies'] + [model['ground']] for (name, m) in body['markers'].items()}

def JointMarker(name, direction):
    """the marker of a named face turned into a joint frame: x along a direction of the plane (x, z), z along the
    pins; a copy of the marker of the face with the rotation in its localHT, so that it holds for every body type"""
    x = np.array(X(direction))
    rotation = np.array([x, np.cross([0, -1, 0], x), [0, -1, 0]]).T
    marker = mbs.GetMarker(markers[name])
    for key in ('name', 'localPosition'):
        marker.pop(key, None)
    marker['localHT'] = np.array(marker['localHT'])
    marker['localHT'][:3, :3] = marker['localHT'][:3, :3] @ rotation
    return mbs.AddMarker(marker)

#the loops closed in the plane: the rods slide in the barrels (prismatic: only the translation normal to the axis
#and the rotation about the pins constrained), the link holds the bucket (revolute: only the translations of the
#plane constrained)
for (name, (p, q, length0, stroke, bore, rod)) in cylinders.items():
    axis = (q - p)/np.linalg.norm(q - p)
    mbs.AddObject(ObjectJointGeneric(markerNumbers=[JointMarker(name + 'Barrel', axis), JointMarker(name + 'Rod', axis)],
                                     constrainedAxes=[0, 1, 0, 0, 0, 1], visualization=VGenericJoint(show=False)))
mbs.AddObject(ObjectJointGeneric(markerNumbers=[JointMarker('linkBucketBore', [1, 0]), JointMarker('bucketLinkPin', [1, 0])],
                                 constrainedAxes=[1, 1, 0, 0, 0, 0], visualization=VGenericJoint(show=False)))

#the hydraulic cylinders between the pins of barrel and rod, their pressures set after the static solution
actuators = {}
for (name, (p, q, length0, stroke, bore, rod)) in cylinders.items():
    (A0, A1) = (0.25*np.pi*bore**2, 0.25*np.pi*(bore**2 - rod**2)) #the head and the rod side
    nPressure = mbs.AddNode(NodeGenericODE1(referenceCoordinates=[0, 0], initialCoordinates=[pTank, pTank],
                                            numberOfODE1Coordinates=2))
    oCylinder = mbs.AddObject(ObjectConnectorHydraulicActuatorSimple(
        markerNumbers=[markers[name + 'Barrel'], markers[name + 'Rod']], nodeNumbers=[nPressure],
        offsetLength=length0, strokeLength=stroke, chamberCrossSection0=A0, chamberCrossSection1=A1,
        hoseVolume0=1e-3, hoseVolume1=1e-3, valveOpening0=0, valveOpening1=0, oilBulkModulus=1.5e9,
        actuatorDamping=3e4, nominalFlow=2.5e-7*A0/4e-3, systemPressure=pSystem, tankPressure=pTank,
        useChamberVolumeChange=True, activeConnector=False,
        visualization=VObjectConnectorHydraulicActuatorSimple(show=False)))
    oLock = mbs.AddObject(ObjectConnectorDistance(markerNumbers=[markers[name + 'Barrel'], markers[name + 'Rod']],
                                                  distance=np.linalg.norm(q - p), visualization=VDistanceConstraint(show=False)))
    actuators[name] = {'cylinder': oCylinder, 'pressures': nPressure, 'lock': oLock, 'areas': (A0, A1),
                       'stroke': stroke, 'length0': length0}

#the slewing drive: a stiff controller on the angle of the upper carriage about z
center = geo._table['face']['center'][geo.Faces(name='slewRing').Ids()[0]]
mGroundSlew = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround, localHT=HTtranslate(center)))
mSlew = mbs.AddMarker(MarkerRelativeRotationCoordinate(markerNumbers=[mGroundSlew, markers['slewRing']],
                      nodeNumber=mbs.AddNode(NodeGenericData(initialCoordinates=[0], numberOfDataCoordinates=1)),
                      axis0=[0, 0, 1]))
mGroundCoordinate = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
oSlew = mbs.AddObject(ObjectConnectorCoordinateSpringDamperExt(markerNumbers=[mGroundCoordinate, mSlew],
                      stiffness=4e5, damping=4e4, visualization=VObjectConnectorCoordinateSpringDamperExt(show=False)))

#the digging cycle: the times and the strokes of boom, stick and bucket cylinder (0: retracted, 1: extended) and the
#slewing angle in degrees; boom up, stick in and bucket curled by extending
reference = [(np.linalg.norm(q - p) - length0)/stroke for (p, q, length0, stroke, bore, rod) in cylinders.values()]
cycle = np.array([[0.0] + reference + [0],     #the pose of the drawing
                  [0.5] + reference + [0],
                  [2.0, 0.55, 0.15, 0.05, 0],   #reach out, the bucket open
                  [3.0, 0.50, 0.30, 0.15, 0],   #into the soil
                  [4.5, 0.45, 0.60, 0.50, 0],   #dig: the stick pulls the bucket through the soil
                  [5.5, 0.45, 0.65, 0.95, 0],   #curl the bucket
                  [6.5, 0.90, 0.50, 0.95, 0],   #lift
                  [8.0, 0.90, 0.50, 0.95, -90], #swing to the side
                  [9.0, 0.95, 0.45, 0.05, -90], #dump
                  [10.5] + reference + [0],     #swing back
                  [11.0] + reference + [0]])
def CycleTarget(t):
    """the strokes and the slewing angle at time t, smooth between the poses of the cycle"""
    k = min(max(np.searchsorted(cycle[:, 0], t, side='right') - 1, 0), len(cycle) - 2)
    s = min(max((t - cycle[k, 0])/(cycle[k + 1, 0] - cycle[k, 0]), 0.), 1.)
    w = s*s*(3 - 2*s)
    dw = 6*s*(1 - s)/(cycle[k + 1, 0] - cycle[k, 0])
    return (cycle[k, 1:] + w*(cycle[k + 1, 1:] - cycle[k, 1:]), dw*(cycle[k + 1, 1:] - cycle[k, 1:]))

#the soil: below the ground, a force against the motion of the cutting edge, growing with the depth up to 10 kN,
#and a support against going deeper; set at the beginning of each step
mEdge = markers['cuttingEdge']
oSoil = mbs.AddLoad(LoadForceVector(markerNumber=mEdge, loadVector=[0, 0, 0]))
soilForce = [0.]
def SoilForce(mbs):
    depth = -mbs.GetMarkerOutput(mEdge, exu.OutputVariableType.Position)[2]
    if depth <= 0:
        return np.zeros(3)
    v = mbs.GetMarkerOutput(mEdge, exu.OutputVariableType.Velocity)
    force = -min(6e4*depth, 1e4)*v/(np.linalg.norm(v) + 0.05) + np.array([0, 0, 6e4*depth])
    soilForce[0] = max(soilForce[0], np.linalg.norm(force))
    return force

def PreStepUserFunction(mbs, t):
    (target, rate) = CycleTarget(t)
    for (k, a) in enumerate(actuators.values()): #a proportional valve on the error of the stroke
        stroke = mbs.GetObjectOutput(a['cylinder'], exu.OutputVariableType.Distance) - a['length0']
        opening = np.clip((target[k]*a['stroke'] - stroke)/0.04, -1., 1.)
        mbs.SetObjectParameter(a['cylinder'], 'valveOpening0', opening)
        mbs.SetObjectParameter(a['cylinder'], 'valveOpening1', -opening)
    mbs.SetObjectParameter(oSlew, 'offset', np.radians(target[3]))
    mbs.SetObjectParameter(oSlew, 'velocityOffset', np.radians(rate[3]))
    mbs.SetLoadParameter(oSoil, 'loadVector', SoilForce(mbs))
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)

sPressures = [mbs.AddSensor(SensorNode(nodeNumber=a['pressures'], outputVariableType=exu.OutputVariableType.Coordinates,
                                       storeInternal=True)) for a in actuators.values()]
sEdge = mbs.AddSensor(SensorMarker(markerNumber=mEdge, outputVariableType=exu.OutputVariableType.Position, storeInternal=True))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the ground with a heap of soil where the bucket dumps
textureFolder = os.path.join(here, '..', '..', '..', '..', 'CommonData_git', 'data', 'Exudyn', 'textures', 'OpenGameArt')
dirtFile = os.path.join(textureFolder, 'dirt2.jpg')
ground = [[-12, -12, 0], [12, -12, 0], [12, 12, 0], [-12, 12, 0]]
soilColor = [0.47, 0.42, 0.36, 1]
if os.path.isfile(dirtFile): #the textured look needs this file
    SC.renderer.AddTexture('dirt', graphics.ImageFromFile(dirtFile), interpretation=exu.TextureInterpretation.RGB)
    groundGraphics = [graphics.Quad(ground, texture='dirt', textureTiles=[12, 12])]
else:
    groundGraphics = [graphics.Quad(ground, color=soilColor)]
groundGraphics += [graphics.SolidOfRevolution(pAxis=[0.1, -2.9, 0], vAxis=[0, 0, 1], contour=[[0, 0], [0, 0.8], [0.1, 0.72],
                   [0.25, 0.55], [0.38, 0.3], [0.45, 0.]], color=[0.42, 0.36, 0.29, 1], nTiles=32)]
mbs.CreateGround(graphicsDataList=groundGraphics)
mbs.Assemble()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the initial pressures: the forces of the locked cylinders in the static equilibrium, the other side at 20 bar
simulationSettings = exu.SimulationSettings()
simulationSettings.staticSolver.constrainODE1Coordinates = True
simulationSettings.staticSolver.verboseMode = 0
mbs.SolveStatic(simulationSettings)
for a in actuators.values():
    force = mbs.GetObjectOutput(a['lock'], exu.OutputVariableType.Force) #the tension of the locked cylinder
    (A0, A1) = a['areas']
    if force < 0: #the tension of the cylinder is p1*A1 - p0*A0
        (p0, p1) = ((20e5*A1 - force)/A0, 20e5)
    else:
        (p0, p1) = (20e5, (force + 20e5*A0)/A1)
    mbs.SetNodeParameter(a['pressures'], 'initialCoordinates', [p0, p1])
    mbs.SetObjectParameter(a['lock'], 'activeConnector', False)
    mbs.SetObjectParameter(a['cylinder'], 'activeConnector', True)
mbs.Assemble()

simulationSettings.timeIntegration.endTime = endTime
simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/stepSize))
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.generalizedAlpha.spectralRadius = 0.7
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.solution.storeInternal = True
simulationSettings.solution.file.write = False
simulationSettings.solution.file.writePeriod = 0.02
simulationSettings.solution.sensors.writePeriod = 0.01

v = SC.visualizationSettings
v.general.autoFitScene = False
v.view0.scene.drawWorldBasis = False
v.view0.scene.drawCoordinateSystem = False
v.view0.scene.showMeshEdges = False
v.general.useGradientBackground = True
v.general.backgroundColor = [0.45, 0.60, 0.80, 1]
v.general.backgroundColorBottom = [0.85, 0.90, 0.95, 1]
v.general.showSolverInformation = False
v.nodes.show = False
v.markers.show = False
v.loads.show = False
v.connectors.show = False
v.view0.window.renderWindowSize = [1600, 1200]
v.openGL.multiSampling = 4
v.openGL.light0.position = [3, -5, 8, 1]
v.openGL.light0.shadow = 0.35
v.openGL.light0.lightRadius = 0.2
v.openGL.lightModelAmbient = [0.45, 0.45, 0.45, 1]
v.view0.camera.perspective = 0.5
viewRotation = RotationMatrixX(-0.40*np.pi) @ RotationMatrixZ(-0.30*np.pi) #from the front right, above
v.openGL.advanced.initialModelRotation = viewRotation.T.tolist()
v.openGL.advanced.initialCenterPoint = (viewRotation @ [1.4, -1.2, 0.9]).tolist() #in the coordinates of the view
v.openGL.advanced.initialZoom = 3.4

SC.renderer.Start()
SC.renderer.DoIdleTasks()
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the results: the pressures, the deepest cut and the largest soil force
exu.Print('computation time', round(time.time() - timer, 1), 's')
for (name, s) in zip(actuators, sPressures): #the pressures of both chambers stay between tank and system pressure
    p = mbs.GetSensorStoredData(s)[:, 1:]*1e-5
    exu.Print(name + ': pressures from', round(p.min(), 1), 'to', round(p.max(), 1), 'bar')
edge = mbs.GetSensorStoredData(sEdge)
exu.Print('deepest cut', round(-edge[:, 3].min(), 3), 'm; largest soil force', round(soilForce[0]*1e-3, 1), 'kN')

mbs.SolutionViewer()
