#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The drawing of ObjectJournalBearing with visualizationSettings.connectors.journalBearings (#4117): with the
#           defaults the graphics data equal those of the drawing before the settings existed (counts and sums of the
#           points and colors); the triangles of the film and of the pressure hill counted with the switches and the
#           tiling, for the short and the long bearing and with a user function (no pressure); the cavitated half of
#           the film white, the colors of the hill from the color bar of contour in the range of contour (automatic,
#           or contour.minValue to maxValue, beyond it contourColorMax), its normals outward; the film, its
#           white part included, and the hill with the opacity alphaTransparency; the surfaceGap between the tube and
#           the bore of the film and the foot of the hill (no coinciding surfaces, #4145). On raytraced
#           images along the axis: the drawn journal at the center plus k times the eccentricity with the radius
#           R_B - k c, k limited to 0.7 R_B/c; the farthest point of the hill at (1.2+g) R_B + s pMax, in the direction of
#           the angle thetaPMax of the output Info; the color bar of the pressure. The force arrows on the line of the
#           force through the journal axis, meeting at the journal surface on the side of the pressure. The bases of
#           the drawn journal and of the bearing (showBasisJournal, showBasisBearing) at their drawn centers.
#           The result is the number of checks passed plus the triangle counts divided by 1e4.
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
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

R, c, L, mu = 0.02, 1e-4, 0.01, 0.04 #bearing radius, clearance, bearing length, viscosity
OV = exu.OutputVariableType
checks = []
counts = 0
def Check(condition, message):
    checks.append(bool(condition))
    if not condition:
        exu.Print('journalBearingDrawingTest failed:', message)

def UFforce(mbs, t, itemNumber, relativePosition, relativeVelocity, angularVelocityJournal, angularVelocityBearing,
            axisBearing, axisJournal):
    return [0]*6

#a bearing on the ground with the journal at the eccentricity eps c along x, turned by angle and turning at omega about z
def Bearing(model=exu.JournalBearingModel.Short, eps=0.5, omega=200., userFunction=0, angle=0.):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oGround = mbs.CreateGround()
    ep0 = eulerParameters0 if angle == 0 else list(RotationMatrix2EulerParameters(RotationMatrixZ(angle)))
    node = mbs.AddNode(NodeRigidBodyEP(referenceCoordinates=[eps*c, 0, 0] + ep0,
                                       initialVelocities=[0, 0, 0] + list(AngularVelocity2EulerParameters_t([0, 0, omega], ep0))))
    journal = mbs.AddObject(ObjectRigidBody(nodeNumber=node, mass=1, inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0]))
    oBearing = mbs.AddObject(ObjectJournalBearing(markerNumbers=[mbs.AddMarker(MarkerBodyRigid(bodyNumber=journal)),
                                                                 mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))],
                                                  journalRadius=R - c, bearingRadius=R, bearingLength=L, viscosity=mu,
                                                  bearingModel=model, forceUserFunction=userFunction,
                                                  visualization=VObjectJournalBearing(show=True)))
    mbs.Assemble()
    return SC, mbs, oBearing

def Triangles(SC):
    return SC.renderer.GetGraphicsData()['triangles']

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the defaults: the drawing of the bearing, the journal and the force as before the settings existed (1.14.349), the
#force arrows through the axis (2026-12-13, #4138)
reference = {exu.JournalBearingModel.Short: [34.227970123291016, 2951.999755859375],
             exu.JournalBearingModel.Long: [108.48585510253906, 2951.999755859375]}
for model in [exu.JournalBearingModel.Short, exu.JournalBearingModel.Long]:
    SC, mbs, oBearing = Bearing(model)
    v = SC.visualizationSettings
    v.contact.show.cylinders = True
    v.contact.show.forces = True
    jb = v.connectors.journalBearings
    Check(jb.gapMagnification == 1 and not jb.showFilm and not jb.showPressure and jb.pressureScale == 0
          and list(jb.pressureTiling) == [72, 8]
          and jb.alphaTransparency == 1 and abs(jb.surfaceGap - 0.002) < 1e-7, 'the defaults of journalBearings')
    triangles = Triangles(SC)
    lines = SC.renderer.GetGraphicsData()['lines']
    pointSum = float(np.sum(np.abs(np.array(triangles['points']))))
    colorSum = float(np.sum(np.array(triangles['colors'])))
    exu.Print(model, 'defaults:', len(triangles['points']), 'triangles,', len(lines['points']), 'lines, sums', pointSum, colorSum)
    Check(len(triangles['points']) == 384 and len(lines['points']) == 12, 'the counts of the defaults')
    Check(abs(pointSum - reference[model][0]) < 1e-5*reference[model][0] and abs(colorSum - reference[model][1]) < 1e-5*reference[model][1],
          'the points and colors of the defaults')
    #without the switches, the other settings change nothing
    jb.pressureScale = 1e-6
    jb.pressureTiling = [10, 3]
    v.contour.automaticRange = False
    v.contour.maxValue = 1e5
    jb.alphaTransparency = 0.5
    jb.surfaceGap = 0.1
    Check(len(Triangles(SC)['points']) == 384, 'the scale, tiling and range alone draw nothing')

#the force arrows alone: every point near the line of the force through the journal axis, the two arrows meeting at
#the journal surface on the side of the pressure, the far end of the red one outside the journal
for model in [exu.JournalBearingModel.Short, exu.JournalBearingModel.Long]:
    SC, mbs, oBearing = Bearing(model)
    v = SC.visualizationSettings
    v.contact.show.forces = True
    force = np.array(mbs.GetObjectOutput(oBearing, OV.Force))
    direction = force/cMath.norm(force)
    v.contact.forcesFactor = 0.5*R/cMath.norm(force) #arrows of half the radius
    v.contact.forcesRadius = 0.02*R
    center = np.array([0.5*c, 0, 0])
    points = np.array(Triangles(SC)['points']).reshape(-1, 3) - center
    along = points @ direction
    distance = np.sqrt(np.sum((points - np.outer(along, direction))**2, axis=1))
    exu.Print(model, 'force arrows: largest distance from the line', np.max(distance), ', along the line', np.min(along), 'to', np.max(along))
    Check(np.max(distance) < 0.2*(R - c) and np.min(along) < -(R - c) and abs(np.sort(along)[len(along)//2] + (R - c)) < R,
          'the force arrows on the line through the axis, at the surface on the side of the pressure')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the counts of the film and the hill: nHalf facets over each half of the circumference, nLength over the length; the
#film 6 triangles per facet over the whole circumference (both end faces and the bore), the hill 2 per facet over the
#film and the length, and for the long bearing its end faces
def DrawnCounts(model, tiling=[72, 8], userFunction=0):
    SC, mbs, oBearing = Bearing(model, userFunction=userFunction)
    v = SC.visualizationSettings
    jb = v.connectors.journalBearings
    jb.pressureTiling = tiling
    n0 = len(Triangles(SC)['points'])
    jb.showFilm = True
    nFilm = len(Triangles(SC)['points']) - n0
    jb.showFilm = False
    jb.showPressure = True
    nHill = len(Triangles(SC)['points']) - n0
    return n0, nFilm, nHill

nHalf, nLength = 36, 8
for (model, tiling, userFunction, film, hill) in [(exu.JournalBearingModel.Short, [72, 8], 0, 12*nHalf, 2*nHalf*nLength),
                                                  (exu.JournalBearingModel.Long, [72, 8], 0, 12*nHalf, 2*nHalf*nLength + 4*nHalf),
                                                  (exu.JournalBearingModel.Short, [10, 3], 0, 12*5, 2*5*3),
                                                  (exu.JournalBearingModel.Short, [72, 8], UFforce, 12*nHalf, 0)]:
    n0, nFilm, nHill = DrawnCounts(model, tiling, userFunction)
    exu.Print(model, tiling, 'user function' if userFunction else '', ': film', nFilm, 'hill', nHill, 'triangles')
    Check(n0 == 0 and nFilm == film and nHill == hill, 'the counts of film and hill')
    counts += nFilm + nHill

#the colors: the cavitated half of the film white, the film and the hill in the colors of the color bar of contour
SC, mbs, oBearing = Bearing()
v = SC.visualizationSettings
jb = v.connectors.journalBearings
info = mbs.GetObjectOutput(oBearing, OV.Info)
pMax, thetaPMax = mbs.GetObjectOutput(oBearing, OV.Pressure), info[7]
jb.showFilm = True
colors = np.array(Triangles(SC)['colors'])
white = np.all(np.abs(colors - 1) < 1e-6, axis=2)
Check(np.sum(np.all(white, axis=1)) == 6*nHalf, 'the cavitated half of the film white')
color0 = np.array(v.contour.advanced.contourColor0[0:3])
color4 = np.array(v.contour.advanced.contourColor4[0:3])
jb.showFilm = False
jb.showPressure = True
triangles = Triangles(SC)
hillColors = np.array(triangles['colors']).reshape(-1, 4)[:, 0:3]
def HasColor(color):
    return np.any(np.all(np.abs(hillColors - color) < 1e-5, axis=1))
Check(HasColor(color0) and HasColor(color4), 'the hill from contourColor0 at the boundary to contourColor4 at the largest pressure')
v.contour.automaticRange = False #the range of contour: the largest pressure in the middle of the range
v.contour.minValue = 0
v.contour.maxValue = 2*pMax
hillColors = np.array(Triangles(SC)['colors']).reshape(-1, 4)[:, 0:3]
Check(not HasColor(color4) and np.any(np.all(np.abs(hillColors - np.array(v.contour.advanced.contourColor2[0:3])) < 0.05, axis=1)),
      'contour.minValue, maxValue: the largest pressure near contourColor2')
v.contour.maxValue = 0.5*pMax #beyond the range: contourColorMax
hillColors = np.array(Triangles(SC)['colors']).reshape(-1, 4)[:, 0:3]
Check(HasColor(np.array(v.contour.advanced.contourColorMax[0:3])) and HasColor(color0),
      'contour.maxValue below the largest pressure: contourColorMax')
v.contour.automaticRange = True
v.contour.maxValue = 1
#the normals of the hill outward, away from the axis
points = np.array(triangles['points'])
normals = np.array(triangles['normals'])
outward = np.sum(normals[:, 0, 0:2]*np.mean(points[:, :, 0:2], axis=1), axis=1)
Check(np.all(outward > 0), 'the normals of the hill outward')
#the foot of the hill a gap outside the tube: (1.2+g) R_B
g = jb.surfaceGap
radii = np.sqrt(np.sum(points[:, :, 0:2]**2, axis=2))
Check(abs(np.min(radii) - (1.2 + g)*R) < 1e-6*R, 'the foot of the hill at (1.2+g) R_B')

#the opacity alphaTransparency for the film, its white part included, and the hill
jb.alphaTransparency = 0.4
jb.showFilm = True
colors = np.array(Triangles(SC)['colors'])
Check(np.all(np.abs(colors[:, :, 3] - 0.4) < 1e-6), 'the film and the hill with the opacity alphaTransparency')
jb.alphaTransparency = 1
#the tube and the film: the bore of the film at R_B, the bore of the tube at (1+g) R_B, no surface of the tube at R_B
jb.showPressure = False
def PointsAtRadius(radius):
    points = np.array(Triangles(SC)['points']).reshape(-1, 3)
    return int(np.sum(np.abs(np.sqrt(np.sum(points[:, 0:2]**2, axis=1)) - radius) < 1e-6*R))
nFilmBore = PointsAtRadius(R)
v.contact.show.cylinders = True
Check(nFilmBore > 0 and PointsAtRadius(R) == nFilmBore and PointsAtRadius((1 + g)*R) > 0, 'the bore of the tube a gap outside the film')
jb.surfaceGap = 0 #coinciding surfaces, as drawn without the gap
Check(PointsAtRadius(R) > nFilmBore, 'surfaceGap 0: the bore of the tube at R_B')
jb.surfaceGap = g
v.contact.show.cylinders = False

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the bases of the drawn journal and of the bearing: three lines each from the drawn center along the axes of the marker
#orientation, of length basisSize; arrows instead of lines without nodes.drawSimplified
SC, mbs, oBearing = Bearing(eps=0.5, omega=0, angle=0.3)
v = SC.visualizationSettings
jb = v.connectors.journalBearings
Check(not jb.showBasisJournal and not jb.showBasisBearing and abs(jb.basisSize - 0.2) < 1e-7, 'the defaults of the bases')
jb.gapMagnification = 50
jb.basisSize = 0.5*R
def Lines(SC):
    return np.array(SC.renderer.GetGraphicsData()['lines']['points'])
def BasisError(lines, center, A):
    """the largest distance of the lines starting at center from the axes basisSize A[:, i] of the basis there"""
    lines = [line for line in lines if cMath.norm(line[0] - center) < 1e-6*R]
    if len(lines) != 3: return 1.
    return max(cMath.norm(lines[i][1] - center - jb.basisSize*A[:, i]) for i in range(3))
n0 = len(Lines(SC))
jb.showBasisJournal = True
centerJournal = np.array([50*0.5*c, 0, 0]) #the drawn journal at the center plus k e, k = gapMagnification
errorJournal = BasisError(Lines(SC), centerJournal, np.array(RotationMatrixZ(0.3)))
nJournal = len(Lines(SC)) - n0
jb.showBasisJournal = False
jb.showBasisBearing = True
errorBearing = BasisError(Lines(SC), np.zeros(3), np.eye(3))
exu.Print('bases: the drawn journal', errorJournal, 'with', nJournal, 'lines; the bearing', errorBearing)
Check(errorJournal < 1e-6*R and nJournal == 3, 'the basis of the drawn journal: 3 lines at the center plus k e, turned with the journal')
Check(errorBearing < 1e-6*R and len(Lines(SC)) == n0 + 3, 'the basis of the bearing: 3 lines at its center')
v.nodes.drawSimplified = False
Check(len(Lines(SC)) == n0 and len(Triangles(SC)['points']) > 0, 'the bases as arrows without nodes.drawSimplified')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#raytraced images along the axis, orthographic: the drawn journal and the hill
size = 600
zoom = 0.03 #half the visible height
pixelsPerMeter = size/(2*zoom)
def ImageSettings(SC):
    v = SC.visualizationSettings
    v.view0.window.renderWindowSize = [size, size]
    v.view0.window.showComputationInfo = False
    v.view0.scene.drawWorldBasis = False
    v.view0.scene.drawCoordinateSystem = 0
    v.nodes.show = False
    v.markers.show = False
    v.general.cylinderTiling = 128
    v.contact.show.cylinders = True
    SC.renderer.SetModelView(zoom=zoom, rotationVector=[0, 0, 0], centerPoint=[0, 0, 0])
def Image(SC):
    return SC.renderer.RedrawAndGetImage(useRaytracer=True)[:, :, :3].astype(int)

def Segments(row):
    """the runs of pixels that are not the white background along a row: [first, last] each"""
    drawn = np.any(row < 250, axis=1)
    edges = np.flatnonzero(np.diff(drawn.astype(int)))
    starts = [i+1 for i in edges if not drawn[i]]
    ends = [i for i in edges if drawn[i]]
    return list(zip(starts, ends))

eps = 0.5
for (gapMagnification, k) in [(50, 50), (1000, 0.7*R/c)]:
    SC, mbs, oBearing = Bearing(eps=eps, omega=0)
    ImageSettings(SC)
    SC.visualizationSettings.connectors.journalBearings.gapMagnification = gapMagnification
    image = Image(SC)
    segments = Segments(image[size//2])
    #the tube, the gap, the journal, the gap, the tube
    Check(len(segments) == 3, 'three segments along the middle row: ' + str(segments))
    if len(segments) == 3:
        tubeOuter = (segments[2][1] - segments[0][0] + 1)/2/pixelsPerMeter
        journalCenter = ((segments[1][0] + segments[1][1] + 1)/2 - size/2)/pixelsPerMeter
        journalRadius = (segments[1][1] - segments[1][0] + 1)/2/pixelsPerMeter
        exu.Print('gapMagnification', gapMagnification, ': tube', tubeOuter, 'journal at', journalCenter, 'radius', journalRadius,
                  ', expected', 1.2*R, k*eps*c, R - k*c)
        tolerance = 1.5/pixelsPerMeter
        Check(abs(tubeOuter - 1.2*R) < tolerance, 'the outer radius of the tube')
        Check(abs(journalCenter - k*eps*c) < tolerance, 'the drawn journal at the center plus k e')
        Check(abs(journalRadius - (R - k*c)) < tolerance, 'the radius of the drawn journal R_B - k c')

#the hill of a steady state, the pressure scale given: its farthest point at 1.2 R_B + s pMax, at the angle thetaPMax from
#the largest gap (at -x), positive about z
SC, mbs, oBearing = Bearing(eps=eps, omega=200.)
ImageSettings(SC)
v = SC.visualizationSettings
jb = v.connectors.journalBearings
jb.gapMagnification = 50
jb.showFilm = True
jb.showPressure = True
s = 0.3*R/pMax
jb.pressureScale = s
image = Image(SC)
colorBarRegion = (slice(size//5, 5*size//12), slice(0, size//15)) #the boxes of the color bar, left of the tube
colorBarShown = np.any(image[colorBarRegion] < 250)
v.contour.advanced.showColorBar = False
image = Image(SC)
Check(colorBarShown and not np.any(image[colorBarRegion] < 250), 'the color bar of the pressure')
rows, columns = np.nonzero(np.any(image < 250, axis=2))
x = (columns + 0.5 - size/2)/pixelsPerMeter
y = (size/2 - rows - 0.5)/pixelsPerMeter
radius = np.sqrt(x**2 + y**2)
radius[radius > 2*R] = 0 #the texts at the border of the image
farthest = np.argmax(radius)
angleExpected = cMath.atan2(-cMath.sin(thetaPMax), -cMath.cos(thetaPMax)) #u(theta) = -(cos(theta) e_x + sin(theta) e_y)
angleError = abs((cMath.atan2(y[farthest], x[farthest]) - angleExpected + np.pi) % (2*np.pi) - np.pi)
exu.Print('hill: farthest at', radius[farthest], ', expected', (1.2 + g)*R + s*pMax, '; angle error', angleError*180/np.pi, 'deg')
Check(abs(radius[farthest] - ((1.2 + g)*R + s*pMax)) < 2/pixelsPerMeter, 'the height of the hill s pMax')
Check(angleError < 4*np.pi/180, 'the largest pressure at the angle thetaPMax')

if not testIsActive: #the bearing of the last image, with the color bar
    v.contour.advanced.showColorBar = True
    SC.renderer.Start()
    SC.renderer.DoIdleTasks()
    SC.renderer.Stop()

result = sum(checks) + counts*1e-4
exu.Print('journalBearingDrawingTest:', sum(checks), 'of', len(checks), 'checks passed; result =', result)
exu.sys['testResult'] = result
