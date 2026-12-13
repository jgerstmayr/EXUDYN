#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Curves in 3D for the curve markers, exudyn.cUtilities.Curve and the constructors of exudyn.curves: screw
#           segments against the exact line, circle and helix (position, frame, curvature vector); the derivatives of
#           the position, the frame and the curvature vector of cubic and quintic splines against central differences;
#           the continuity at the joints of the segments (C2 for the cubic, C3 and more for the quintic spline, C2
#           with a quintic transition from a line into an arc); splines through points of a circle against the circle;
#           the boxes contain their segments; the closest point against sampling; the switch of the segment with
#           hysteresis; the rotation-minimizing director of a plane curve and of a closed curve; wrong data refused.
#           The result is the number of passed checks plus the sum of some values.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.cUtilities import Curve, Skew
from exudyn.curves import *
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

checks = {} #name: passed
values = 0. #the sum of some values, for the result

def Check(name, condition):
    checks[name] = bool(condition)
    if not condition:
        exu.Print('curvesTest: FAILED:', name)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#screw segments: a line, a circle and a helix against their exact form
a, c = 0.5, 0.2 #a helix of radius a and pitch 2 pi c
w = cMath.sqrt(a**2 + c**2)
def HelixExact(s):
    return np.array([a*cMath.cos(s/w), a*cMath.sin(s/w), c*s/w])
helix = Curve(CurveMatrix([HelixSegment([a, 0, 0], [0, a/w, c/w], [-1, 0, 0], a/w**2, c/w**2, 10.)]))
error = max(cMath.norm(helix.Position(0, s) - HelixExact(s)) for s in np.linspace(-1, 11, 25)) #also beyond the ends
p = helix.Evaluate(0, 7.)
Check('helix position', error < 1e-13)
Check('helix tangent and curvature vector', cMath.norm(p['frame'][:, 0] - np.array([-a*cMath.sin(7/w), a*cMath.cos(7/w), c])/w) < 1e-14
      and cMath.norm(p['curvature'] - [0, 0, 1/w]) < 1e-14 and cMath.norm(p['curvature_s']) == 0)
Check('helix normal towards the axis', cMath.norm(p['frame'][:, 1] - [-cMath.cos(7/w), -cMath.sin(7/w), 0]) < 1e-14)

arc = Curve(CurveMatrix([ArcSegment([1, 0, 0], [0, 1, 0], [-1, 0, 0], 1., np.pi)]))
Check('arc on the circle', max(abs(cMath.norm(arc.Position(0, s)) - 1) for s in np.linspace(0, np.pi, 13)) < 1e-14
      and cMath.norm(arc.Position(0, np.pi) - [-1, 0, 0]) < 1e-14)
line = Curve(CurveMatrix([LineSegment([1, 2, 3], [4, 6, 3])]))
Check('line', line.Length() == 5. and cMath.norm(line.Position(0, 2.5) - [2.5, 4, 3]) < 1e-14)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#splines through 12 points of the helix: derivatives against central differences
points = [HelixExact(s) for s in np.linspace(0, 8, 12)]
splines = {degree: Curve(SplineCurve(points, degree=degree)) for degree in [3, 5]}
h = 1e-5
for (degree, curve) in splines.items():
    errors = []
    for (segment, s) in [(1, 1.5), (5, 4.3), (9, 7.)]:
        p0, pm, pp = curve.Evaluate(segment, s), curve.Evaluate(segment, s - h), curve.Evaluate(segment, s + h)
        scale = 1 + max(cMath.norm(v) for v in p0['position'])
        for k in range(3):
            errors.append(cMath.norm((pp['position'][k] - pm['position'][k])/(2*h) - p0['position'][k + 1])/scale)
        errors.append(cMath.norm((pp['frame'] - pm['frame'])/(2*h) - p0['frame_s'])/scale)
        errors.append(cMath.norm(p0['frame_s'] - Skew(p0['curvature']) @ p0['frame'])) #R' = kappa~ R
        errors.append(cMath.norm((pp['curvature'] - pm['curvature'])/(2*h) - p0['curvature_s'])/scale)
        errors.append(cMath.norm(p0['frame'].T @ p0['frame'] - np.eye(3)))
    Check('derivatives of the spline of degree ' + str(degree), max(errors) < 1e-7)
    values += max(errors) < 1e-7

#continuity at the joints: C2 for the cubic spline, the third derivative jumps; the quintic C3 (C4 in fact)
jumps3 = [max(splines[3].JointJump(i, k) for i in range(10)) for k in range(4)]
jumps5 = [max(splines[5].JointJump(i, k) for i in range(10)) for k in range(4)]
Check('cubic spline C2', max(jumps3[:3]) < 1e-12 and jumps3[3] > 1e-4)
Check('quintic spline C3', max(jumps5) < 1e-11)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#closed splines through 16 points of the unit circle: the deviation from the circle, smaller for the quintic
circlePoints = [[cMath.cos(phi), cMath.sin(phi), 0] for phi in np.linspace(0, 2*np.pi, 17)[:-1]]
deviation = {}
for degree in [3, 5]:
    curve = Curve(SplineCurve(circlePoints, degree=degree, closed=True, normal0=[0, 0, 1]))
    deviation[degree] = max(abs(cMath.norm(curve.Position(curve.FindSegment(s), s)) - 1) for s in np.linspace(0, curve.Length(), 161))
    #the director of a plane curve, rotation minimizing from the plane normal, stays the plane normal
    directorError = max(cMath.norm(curve.Evaluate(curve.FindSegment(s), s)['frame'][:, 1] - [0, 0, 1]) for s in np.linspace(0, curve.Length(), 33))
    Check('closed spline of degree ' + str(degree) + ': the director of a plane curve', directorError < 1e-12)
    pEnd, pStart = curve.Evaluate(15, curve.Length()), curve.Evaluate(0, 0.)
    Check('closed spline of degree ' + str(degree) + ': periodic', max(cMath.norm(pEnd['position'][k] - pStart['position'][k]) for k in range(4 if degree == 5 else 3)) < 1e-11)
exu.Print('the deviation of the closed splines from the circle: cubic', deviation[3], ', quintic', deviation[5])
Check('splines on the circle', deviation[3] < 2e-4 and deviation[5] < deviation[3])
values += deviation[3]

#a closed curve out of the plane: the director carried around and its end twist distributed, so that the frames close
knot = [[cMath.cos(phi) + 0.3*cMath.cos(2*phi), cMath.sin(phi), 0.4*cMath.sin(3*phi)] for phi in np.linspace(0, 2*np.pi, 21)[:-1]]
knotCurve = Curve(SplineCurve(knot, closed=True))
frame0, frame1 = knotCurve.Evaluate(0, 0.)['frame'], knotCurve.Evaluate(19, knotCurve.Length())['frame']
Check('closed curve: the frames close', cMath.norm(frame0 - frame1) < 1e-12)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#a quintic transition from a line into an arc keeps the curvature continuous; without it the curvature jumps
lineRow = LineSegment([0, 0, 0], [2, 0, 0], normal=[0, 1, 0])
arcRow = ArcSegment([3, 0.2, 0], [1, 0.4, 0], [-0.4, 1, 0], 1.5, 1.)
transition = TransitionSegment(CurveState(lineRow), CurveState(arcRow, 0.))
track = Curve(CurveMatrix([lineRow, transition, arcRow]))
jumps = [max(track.JointJump(i, k) for i in range(2)) for k in range(3)]
Check('transition: C2', max(jumps) < 1e-13)
direct = Curve(CurveMatrix([LineSegment([0, 0, 0], [2, 0, 0], normal=[0, 1, 0]), ArcSegment([2, 0, 0], [1, 0, 0], [0, 1, 0], 1.5, 1.)]))
Check('line and arc: the curvature jumps', direct.JointJump(0, 1) < 1e-14 and abs(direct.JointJump(0, 2) - 1/1.5) < 1e-14)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the boxes contain their segments
inside = True
for curve in [splines[3], splines[5], helix, track]:
    for i in range(curve.NumberOfSegments()):
        (pMin, pMax) = curve.BoundingBox(i)
        (s0, s1) = curve.SegmentRange(i)
        for s in np.linspace(s0, s1, 21):
            x = curve.Position(i, s)
            inside = inside and all(x >= pMin - 1e-14) and all(x <= pMax + 1e-14)
Check('boxes', inside)

#the closest point of points near the spline against sampling, started at the closest point of the last
rng = np.random.default_rng(1)
curve = splines[5]
segment, s = 0, 0.
closestErrors, iterations = [], []
for x in np.linspace(0.2, 7.8, 20):
    point = HelixExact(x) + 0.05*(rng.random(3) - 0.5)
    (segment, s, n) = curve.ClosestPoint(point, segment, s)
    iterations.append(n)
    samples = np.linspace(0, curve.Length(), 8001)
    sampled = min(cMath.norm(curve.Position(curve.FindSegment(si), si) - point) for si in samples)
    p = curve.Evaluate(segment, s)
    closestErrors.append(max(cMath.norm(p['position'][0] - point) - sampled, 0) + abs((p['position'][0] - point) @ p['position'][1]))
Check('closest point', max(closestErrors) < 1e-6 and min(iterations) >= 1 and max(iterations) <= 20)
#started a segment away: the closest point on the curve (the spline is within 1e-3 of the helix); from farther away
#the iteration may end in another local minimum, a turn of the helix before
start = curve.FindSegment(4.) - 1
(segment, s, n) = curve.ClosestPoint(HelixExact(4.), start, curve.SegmentRange(start)[0])
Check('closest point from the neighbouring segment', cMath.norm(curve.Position(segment, s) - HelixExact(4.)) < 1e-3 and n >= 0)

#the switch of the segment with hysteresis
(s0, s1) = curve.SegmentRange(4)
Check('switch: stays within the hysteresis', curve.SwitchSegment(4, s1 + 1e-3, 1e-2) == (4, 0))
Check('switch: to the next', curve.SwitchSegment(4, s1 + 2e-2, 1e-2) == (5, 1))
Check('switch: over three segments', curve.SwitchSegment(4, curve.SegmentRange(7)[0] + 0.01, 1e-2) == (7, 3))
Check('switch: not beyond the ends', curve.SwitchSegment(0, -1., 1e-2) == (0, 0))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused data
for segments in [[[2, 1.] + [0]*24], [[3, -1.] + [0]*24], [[3, 1.] + [0]*10], [[1, 1.] + [0]*15],
                 [[3, 1.] + [0]*24 + [1]]]:
    name = 'refused: ' + str(segments[0][:2]) + ', ' + str(len(segments[0])) + ' columns'
    try:
        Curve(segments)
        Check(name, False)
    except ValueError:
        Check(name, True)

if not testIsActive:
    for (name, passed) in checks.items():
        print(name, passed)

u = float(sum(checks.values()) + values)
exu.Print('curvesTest: passed', sum(checks.values()), 'of', len(checks))
exu.Print('solution of curvesTest=', u)
exu.sys['testResult'] = u
