#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The constructors of curves in 3D for the curve markers: the matrix of the segments that exudyn.cUtilities.Curve
#           and the curve markers take, one row per segment - screw segments (lines, circular arcs, helices), polynomial
#           segments from Hermite data, quintic transitions between two curves, and C2 cubic and C4 quintic splines
#           through points, with a rotation-minimizing director.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-22
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.cUtilities import Curve, ComputeOrthonormalBasisVectors

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'CurveMatrix', 'CurveState', 'PolynomialSegment', 'ScrewSegment', 'LineSegment', 'ArcSegment', 'HelixSegment',
    'HermiteSegment', 'TransitionSegment', 'RotationMinimizingDirectors', 'SplineCurve',
    'CurveBuilder',
    ]

_screwType = 1


def _Vector(v, name):
    v = np.array(v, dtype=float).flatten()
    if v.size != 3:
        raise ValueError('curves: ' + name + ' must have 3 components, not ' + str(v.size))
    return v


def _Frame(tangent, normal, name):
    """the rotation matrix of the columns t, n, t x n: t the unit tangent, n the unit part of normal normal to t; a
    normal of the tangent if normal is None"""
    t = _Vector(tangent, name + ': tangent')
    if not cMath.norm(t) > 0:
        raise ValueError('curves: ' + name + ': the tangent must not be zero')
    t = t/cMath.norm(t)
    if normal is None:
        n = ComputeOrthonormalBasisVectors(t)[1]
    else:
        n = _Vector(normal, name + ': normal')
        n = n - (n @ t)*t
        if not cMath.norm(n) > 1e-12:
            raise ValueError('curves: ' + name + ': the normal must not be parallel to the tangent')
        n = n/cMath.norm(n)
    return np.array([t, n, np.cross(t, n)]).T


def CurveMatrix(segments):
    """
    the matrix of a curve from its segments, one row per segment as PolynomialSegment, ScrewSegment, ... return them,
    padded with zeros to the longest row; the curve markers and exudyn.cUtilities.Curve take it
    Args:
        segments: a list of rows of segments, or of matrices of several segments (CurveMatrix or SplineCurve)
    Returns:
        the numpy array with one row per segment
    """
    rows = []
    for segment in segments:
        segment = np.array(segment, dtype=float)
        rows += [segment] if segment.ndim == 1 else list(segment)
    width = max(len(row) for row in rows)
    matrix = np.zeros((len(rows), width))
    for (i, row) in enumerate(rows):
        matrix[i, :len(row)] = row
    return matrix


def CurveState(segments, s=None):
    """
    the curve at the curve parameter s (default: its end), evaluated with the segment that contains s, as the dict of
    exudyn.cUtilities.Curve.Evaluate: 'position' (r, r', r'', r''' by s), 'frame', 'frame_s', 'curvature',
    'curvature_s'; for chaining segments and for TransitionSegment
    Args:
        segments: the matrix of the curve (CurveMatrix), or the row of one segment
        s: the curve parameter, None for the end of the curve
    Returns:
        the dict of the curve at s
    """
    curve = Curve(CurveMatrix([segments]))
    if s is None:
        s = curve.Length()
    return curve.Evaluate(curve.FindSegment(s), s)


def PolynomialSegment(controlPoints, directorPoints, length):
    """
    the row of a polynomial segment in Bernstein form, cubic or quintic
    Args:
        controlPoints: the 4 (cubic) or 6 (quintic) control points of the position, as rows of 3 coordinates
        directorPoints: the control points of the director, as many as controlPoints
        length: the range of the curve parameter s of the segment
    Returns:
        the row of the segment, for CurveMatrix
    """
    points = np.array(controlPoints, dtype=float)
    directors = np.array(directorPoints, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or points.shape[0] not in [4, 6]:
        raise ValueError('PolynomialSegment: controlPoints must be 4 or 6 rows of 3 coordinates; received shape ' + str(points.shape))
    if directors.shape != points.shape:
        raise ValueError('PolynomialSegment: directorPoints must have the shape of controlPoints, ' + str(points.shape) + '; received ' + str(directors.shape))
    if not length > 0:
        raise ValueError('PolynomialSegment: length must be positive')
    return np.concatenate([[points.shape[0] - 1, length], points.flatten(), directors.flatten()])


def ScrewSegment(position, rotationMatrix, curvature, length):
    """
    the row of a screw segment: the frame R(s) = R0 exp(s omega~) along the unit tangent R(s) e_x, exact in position,
    frame, curvature and torsion
    Args:
        position: the position at the start
        rotationMatrix: R0, the frame at the start; its first column is the tangent
        curvature: omega, the curvature vector in the frame: [torsion, 0, curvature] gives a helix with the normal
            in the second column of the frame, [0, 0, 1/radius] a circular arc, zeros a line
        length: the arc length of the segment
    Returns:
        the row of the segment, for CurveMatrix
    """
    R0 = np.array(rotationMatrix, dtype=float)
    if R0.shape != (3, 3):
        raise ValueError('ScrewSegment: rotationMatrix must be a 3x3 matrix')
    if not length > 0:
        raise ValueError('ScrewSegment: length must be positive')
    return np.concatenate([[_screwType, length], _Vector(position, 'ScrewSegment: position'), R0.flatten(),
                           _Vector(curvature, 'ScrewSegment: curvature')])


def LineSegment(start, end, normal=None):
    """
    the row of a straight segment from start to end, a screw segment without curvature
    Args:
        start: the point at the start
        end: the point at the end
        normal: a vector not parallel to the line, whose part normal to it is the normal of the frame; None for any
    Returns:
        the row of the segment, for CurveMatrix
    """
    start, end = _Vector(start, 'LineSegment: start'), _Vector(end, 'LineSegment: end')
    length = cMath.norm(end - start)
    return ScrewSegment(start, _Frame(end - start, normal, 'LineSegment'), [0, 0, 0], length)


def ArcSegment(start, tangent, normal, radius, angle):
    """
    the row of a circular arc, a screw segment
    Args:
        start: the point at the start
        tangent: the direction at the start
        normal: the direction from the start towards the center (its part normal to tangent)
        radius: the radius
        angle: the angle of the arc in radians
    Returns:
        the row of the segment, for CurveMatrix
    """
    if not (radius > 0 and angle > 0):
        raise ValueError('ArcSegment: radius and angle must be positive')
    return ScrewSegment(start, _Frame(tangent, normal, 'ArcSegment'), [0, 0, 1/radius], radius*angle)


def HelixSegment(start, tangent, normal, curvature, torsion, length):
    """
    the row of a helix, a screw segment with constant curvature and torsion
    Args:
        start: the point at the start
        tangent: the direction at the start
        normal: the principal normal at the start (its part normal to tangent), towards the axis of the helix
        curvature: the curvature, 1/radius of the osculating circle
        torsion: the torsion; a helix of radius a and pitch 2 pi c has curvature a/(a^2+c^2) and torsion c/(a^2+c^2)
        length: the arc length
    Returns:
        the row of the segment, for CurveMatrix
    """
    return ScrewSegment(start, _Frame(tangent, normal, 'HelixSegment'), [torsion, 0, curvature], length)


def _Bernstein(coefficients):
    """the Bernstein control points of a polynomial given by its coefficients in powers of u in [0, 1] (rows)"""
    degree = len(coefficients) - 1
    def binomial(n, k):
        return float(np.prod([(n - k + i)/i for i in range(1, k + 1)]))
    return np.array([sum(binomial(j, k)/binomial(degree, k)*coefficients[k] for k in range(j + 1)) for j in range(degree + 1)])


def HermiteSegment(position0, position1, tangent0, tangent1, length=None, secondDerivative0=None, secondDerivative1=None,
                   director0=None, director1=None):
    """
    the row of a polynomial segment from Hermite data at its ends: cubic from the positions and the first derivatives
    by s, quintic with the second derivatives as well; the director interpolated linearly between director0 and
    director1
    Args:
        position0: the position at the start
        position1: the position at the end
        tangent0: the first derivative by the curve parameter s at the start (a unit vector for s the arc length)
        tangent1: the first derivative by s at the end
        length: the range of s; None for the distance of the ends
        secondDerivative0: the second derivative by s at the start; give both or none
        secondDerivative1: the second derivative by s at the end
        director0: the director at the start; None for a normal of tangent0
        director1: the director at the end; None for director0
    Returns:
        the row of the segment, for CurveMatrix
    """
    p0, p1 = _Vector(position0, 'HermiteSegment: position0'), _Vector(position1, 'HermiteSegment: position1')
    r0, r1 = _Vector(tangent0, 'HermiteSegment: tangent0'), _Vector(tangent1, 'HermiteSegment: tangent1')
    L = cMath.norm(p1 - p0) if length is None else length
    if (secondDerivative0 is None) != (secondDerivative1 is None):
        raise ValueError('HermiteSegment: give both second derivatives or none')
    if secondDerivative0 is None:
        points = [p0, p0 + L/3*r0, p1 - L/3*r1, p1]
    else:
        a0 = _Vector(secondDerivative0, 'HermiteSegment: secondDerivative0')
        a1 = _Vector(secondDerivative1, 'HermiteSegment: secondDerivative1')
        points = [p0, p0 + L/5*r0, p0 + 2*L/5*r0 + L**2/20*a0, p1 - 2*L/5*r1 + L**2/20*a1, p1 - L/5*r1, p1]
    d0 = _Frame(r0, None, 'HermiteSegment')[:, 1] if director0 is None else _Vector(director0, 'HermiteSegment: director0')
    d1 = d0 if director1 is None else _Vector(director1, 'HermiteSegment: director1')
    n = len(points) - 1
    directors = [d0 + j/n*(d1 - d0) for j in range(n + 1)]
    return PolynomialSegment(points, directors, L)


def TransitionSegment(state0, state1, length=None):
    """
    the row of a quintic segment from the end of one curve to the start of another with the same position, tangent
    and curvature at both ends (the role of the clothoid in track design), so that the curve stays C2 from a line
    into an arc; the director from the normals of the frames
    Args:
        state0: the curve at the start, as CurveState returns it, e.g. CurveState(curve0)
        state1: the curve at the end, e.g. CurveState(curve1, 0)
        length: the range of s; None for the distance of the ends
    Returns:
        the row of the segment, for CurveMatrix
    """
    r0, r1 = np.array(state0['position']), np.array(state1['position'])
    return HermiteSegment(r0[0], r1[0], r0[1], r1[1], length, r0[2], r1[2],
                          np.array(state0['frame'])[:, 1], np.array(state1['frame'])[:, 1])


def RotationMinimizingDirectors(positions, tangents, normal0=None, closed=False):
    """
    the rotation-minimizing frame along points of a curve by the double reflection of Wang et al. (2008): the normal
    of each point from the previous one, without rotation about the tangent
    Args:
        positions: the points of the curve, as rows, dense enough to follow it
        tangents: the tangents at the points
        normal0: the normal at the first point (its part normal to the first tangent); None for any
        closed: True for a closed curve: the end twist, the angle between the normal carried around the curve and
            normal0, is distributed linearly over the points, so that the normals close
    Returns:
        the unit normals at the points, as rows, and the end twist in radians (0 for an open curve)
    """
    x = np.array(positions, dtype=float)
    t = np.array([v/cMath.norm(v) for v in np.array(tangents, dtype=float)])
    normals = [_Frame(t[0], normal0, 'RotationMinimizingDirectors')[:, 1]]
    for i in range(len(x) - 1):
        v1 = x[i + 1] - x[i]
        c1 = v1 @ v1
        r = normals[-1]
        if c1 > 0:
            rL = r - (2/c1*(v1 @ r))*v1
            tL = t[i] - (2/c1*(v1 @ t[i]))*v1
        else:
            rL, tL = r, t[i]
        v2 = t[i + 1] - tL
        c2 = v2 @ v2
        r = rL - (2/c2*(v2 @ rL))*v2 if c2 > 0 else rL
        r = r - (r @ t[i + 1])*t[i + 1]
        normals.append(r/cMath.norm(r))
    normals = np.array(normals)
    twist = 0.
    if closed:
        #the angle about the first tangent from the carried normal to the first normal
        n0, nEnd = normals[0], normals[-1]
        twist = cMath.atan2(np.cross(nEnd, n0) @ t[0], nEnd @ n0)
        arc = np.concatenate([[0], np.cumsum([cMath.norm(x[i + 1] - x[i]) for i in range(len(x) - 1)])])
        for i in range(len(x)):
            angle = twist*arc[i]/arc[-1]
            n, b = normals[i], np.cross(t[i], normals[i])
            normals[i] = cMath.cos(angle)*n + cMath.sin(angle)*b
    return normals, twist


def _SplineCoefficients(values, lengths, degree, closed):
    """the coefficients in powers of u in [0, 1] of the C(degree-1) spline through values with the parameter ranges
    lengths: interpolation at both ends of each segment, continuity of the derivatives 1 to degree-1 by s at the joints
    (and at the closing joint of a closed curve), else the derivatives (degree+1)/2 to degree-1 zero at both ends"""
    nSegments = len(lengths)
    p = degree
    nUnknowns = nSegments*(p + 1)
    A = np.zeros((nUnknowns, nUnknowns))
    b = np.zeros((nUnknowns, values.shape[1]))
    row = 0
    def factorial(k):
        return float(np.prod(range(1, k + 1)))
    def Derivative(segment, m, u, factor=1.):
        #the row of the m-th derivative by s of segment at u (0 or 1)
        coefficients = np.zeros(nUnknowns)
        for k in range(m, p + 1):
            coefficients[segment*(p + 1) + k] = factor*factorial(k)/factorial(k - m)*u**(k - m)/lengths[segment]**m
        return coefficients
    for i in range(nSegments):
        A[row] = Derivative(i, 0, 0.)
        b[row] = values[i]
        A[row + 1] = Derivative(i, 0, 1.)
        b[row + 1] = values[(i + 1) % len(values)]
        row += 2
    joints = nSegments if closed else nSegments - 1
    for i in range(joints):
        for m in range(1, p):
            A[row] = Derivative(i, m, 1.) - Derivative((i + 1) % nSegments, m, 0.)
            row += 1
    if not closed:
        for m in range((p + 1)//2, p):
            A[row] = Derivative(0, m, 0.)
            A[row + 1] = Derivative(nSegments - 1, m, 1.)
            row += 2
    solution = np.linalg.solve(A, b)
    return [solution[i*(p + 1):(i + 1)*(p + 1)] for i in range(nSegments)]


def SplineCurve(points, degree=3, closed=False, directors=None, normal0=None):
    """
    the matrix of a spline through points: cubic (degree=3), C2, or quintic (degree=5), C4, with the curve parameter
    s the length of the chords between the points (close to the arc length); an open curve with the natural ends
    (the derivatives from (degree+1)/2 to degree-1 zero at both ends), a closed curve periodic
    Args:
        points: the points, as rows of 3 coordinates, at least 2 (open) or 3 (closed); a closed curve returns to the
            first point
        degree: 3 or 5
        closed: True for a closed curve
        directors: the directors at the points, as rows, interpolated by the same spline; None for the
            rotation-minimizing director (RotationMinimizingDirectors) starting with normal0, with the end twist
            distributed for a closed curve
        normal0: the normal at the first point, if directors is None; None for any
    Returns:
        the matrix of the segments, one per pair of neighbouring points
    """
    x = np.array(points, dtype=float)
    if degree not in [3, 5]:
        raise ValueError('SplineCurve: degree must be 3 or 5')
    if x.ndim != 2 or x.shape[1] != 3 or len(x) < (3 if closed else 2):
        raise ValueError('SplineCurve: points must be at least ' + ('3' if closed else '2') + ' rows of 3 coordinates; received shape ' + str(x.shape))
    nSegments = len(x) if closed else len(x) - 1
    lengths = np.array([cMath.norm(x[(i + 1) % len(x)] - x[i]) for i in range(nSegments)])
    if not min(lengths) > 0:
        raise ValueError('SplineCurve: neighbouring points must not coincide')
    position = _SplineCoefficients(x, lengths, degree, closed)
    if directors is None:
        #the rotation-minimizing director along 8 points per segment, taken at the points
        substeps = 8
        samples, tangents = [], []
        for i in range(nSegments):
            for j in range(substeps + (0 if closed or i < nSegments - 1 else 1)):
                u = j/substeps
                samples.append(sum(position[i][k]*u**k for k in range(degree + 1)))
                tangents.append(sum(k*position[i][k]*u**(k - 1) for k in range(1, degree + 1)))
        if closed:
            samples.append(samples[0])
            tangents.append(tangents[0])
        normals = RotationMinimizingDirectors(samples, tangents, normal0, closed)[0]
        d = normals[::substeps][:len(x)]
    else:
        d = np.array(directors, dtype=float)
        if d.shape != x.shape:
            raise ValueError('SplineCurve: directors must have the shape of points, ' + str(x.shape) + '; received ' + str(d.shape))
    director = _SplineCoefficients(d, lengths, degree, closed)
    return CurveMatrix([PolynomialSegment(_Bernstein(position[i]), _Bernstein(director[i]), lengths[i]) for i in range(nSegments)])


def _CircleDerivatives(p0, p1, p2):
    """the unit tangent and the second derivative by the arc length at p1 of the circle through p0, p1, p2 (a line
    if they are collinear), and the arc lengths p0-p1 and p1-p2 on it"""
    a, b = p1 - p0, p2 - p1
    la, lb = cMath.norm(a), cMath.norm(b)
    c = p2 - p0
    cross = np.cross(a, b)
    area2 = cMath.norm(cross) #twice the area of the triangle
    if area2 <= 1e-14*la*lb:
        t = c/cMath.norm(c)
        return t, np.zeros(3), la, lb
    kappa = 2*area2/(la*lb*cMath.norm(c)) #1/R of the circumscribed circle
    axis = cross/area2
    #the tangent at p1: the chord p0-p1 turned in the plane of the circle by half the central angle of the arc p0-p1
    u = a/la
    w = np.cross(axis, u)
    alpha = cMath.asin(min(1., 0.5*la*kappa))
    t = cMath.cos(alpha)*u + cMath.sin(alpha)*w
    normal = np.cross(axis, t)
    def Arc(chord): return 2/kappa*cMath.asin(min(1., 0.5*chord*kappa))
    return t, kappa*normal, Arc(la), Arc(lb)


class CurveBuilder:
    """
    a curve built piece by piece for exudyn.curves, independent of items: each piece starts with the position and the
    frame where the previous one ends, so the curve is continuous in position, tangent and director; Segments() gives
    the matrix of the segments for MarkerRigidCurve, MarkerBeamCurve, cUtilities.Curve and
    beams.GenerateBeamElementsAlongCurve. The frame is [t, n, b], the unit tangent, the director n (the local y-axis of a
    cross section) and b = t x n. The director follows the pieces without twist (rotation-minimizing) unless a twist or
    frames are given; with up, the pieces through points take the part of up normal to the tangent as director.
    Lines, arcs, helices and twists are exact screw segments; Points and Function are quintic splines, C2 inside and
    with the curvature of the previous piece at the start; a jump of the curvature between pieces (a line into an arc)
    is removed by a Transition piece.

    Example:
        import numpy as np
        import exudyn.curves as curves
        c = curves.CurveBuilder(position=[0, 0, 0], tangent=[1, 0, 0], up=[0, 0, 1])
        c.Line(2.)
        c.Transition(1., radius=1.5, bank=-np.pi/2)   #from the line into the curvature of the arc, to the left (+y)
        c.Arc(radius=1.5, angle=np.pi/2, bank=-np.pi/2)
        c.Helix(radius=0.5, pitch=0.3, turns=2)
        c.Points([[5, 4, 1], [3, 6, 1.5]])
        segments = c.Segments()
    """
    def __init__(self, position=[0, 0, 0], rotationMatrix=None, tangent=[1, 0, 0], up=None):
        """
        the builder at the start of the curve

        Args:
            position: the start of the curve
            rotationMatrix: the frame [t, n, b] at the start as a 3x3 matrix; None for the frame of tangent and up
            tangent: the tangent at the start, if rotationMatrix is None
            up: a direction whose part normal to the tangent is the director: at the start, if rotationMatrix is None,
                and at the points of Points and Function; None for any normal at the start and the rotation-minimizing
                director
        """
        self.up = None if up is None else _Vector(up, 'CurveBuilder: up')
        if rotationMatrix is None:
            R = _Frame(tangent, self.up, 'CurveBuilder')
        else:
            R = np.array(rotationMatrix, dtype=float)
            if R.shape != (3, 3):
                raise ValueError('CurveBuilder: rotationMatrix must be a 3x3 matrix')
        self.rows = []         #the rows of the segments
        self.joints = [0.]     #the curve parameters of the joints of the pieces
        self.closed = False
        self.deviations = []   #the largest deviation of each Function piece from its function
        self._start = (_Vector(position, 'CurveBuilder: position'), R)
        self._position = self._start[0]
        self._frame = R
        self._secondDerivative = np.zeros(3)

    def _Add(self, rows):
        """add the rows of a piece and take its end state"""
        for row in rows: self.rows.append(np.array(row, dtype=float))
        state = CurveState(CurveMatrix(rows))
        self.joints.append(self.joints[-1] + sum(row[1] for row in rows))
        self._position = np.array(state['position'][0])
        self._frame = np.array(state['frame'])
        r1 = np.array(state['position'][1])
        self._secondDerivative = np.array(state['position'][2])/max(r1 @ r1, 1e-300) #by the arc length, approximately
        return self

    def _Screw(self, frame, curvature, length):
        return self._Add([ScrewSegment(self._position, frame, curvature, length)])

    def Line(self, length):
        """a straight piece of length along the current tangent"""
        if not length > 0: raise ValueError('CurveBuilder.Line: length must be positive')
        return self._Screw(self._frame, [0, 0, 0], length)

    def Twist(self, angle, length):
        """a straight piece of length along which the director turns by angle (radians) about the tangent"""
        if not length > 0: raise ValueError('CurveBuilder.Twist: length must be positive')
        return self._Screw(self._frame, [angle/length, 0, 0], length)

    def Arc(self, radius, angle, bank=0.):
        """a circular arc of radius and angle (radians), towards the director turned by bank (radians) about the
        tangent: bank 0 bends towards n, pi/2 towards b = t x n (with up = z: to the right), -pi/2 to the left; the frame
        turns with the arc, without twist"""
        if not (radius > 0 and angle > 0): raise ValueError('CurveBuilder.Arc: radius and angle must be positive')
        return self._Screw(self._frame, [0, -cMath.sin(bank)/radius, cMath.cos(bank)/radius], radius*angle)

    def Helix(self, radius, pitch, turns, bank=0., rightHanded=True):
        """a helix of radius and pitch (the rise per turn) with turns turns, starting along the current tangent, its
        axis on the side of the director turned by bank; the director of the helix is its principal normal (the
        frame of the screw), towards the axis"""
        if not (radius > 0 and turns > 0): raise ValueError('CurveBuilder.Helix: radius and turns must be positive')
        c = pitch/(2*np.pi)
        h = radius**2 + c**2
        R0 = self._frame @ np.array([[1, 0, 0], [0, cMath.cos(bank), -cMath.sin(bank)], [0, cMath.sin(bank), cMath.cos(bank)]])
        torsion = (c if rightHanded else -c)/h
        return self._Screw(R0, [torsion, 0, radius/h], turns*2*np.pi*cMath.sqrt(h))

    def Transition(self, length, radius=None, bank=0.):
        """a quintic piece of length from the current curvature to the curvature 1/radius (None: a straight end)
        towards the director turned by bank, the curvature changing linearly along it as in a clothoid; it joins a
        line and an arc with continuous curvature (C2)"""
        if not length > 0: raise ValueError('CurveBuilder.Transition: length must be positive')
        t, n, b = self._frame[:, 0], self._frame[:, 1], self._frame[:, 2]
        k0 = self._secondDerivative
        omega0 = np.array([0., -(k0 @ b), k0 @ n]) #the curvature vector in the frame
        omega1 = np.zeros(3) if radius is None else np.array([0., -cMath.sin(bank), cMath.cos(bank)])/radius
        #the clothoid: dp/ds = t, dR/ds = R Skew(omega(s)), omega linear in s; integrated by the midpoint rule
        steps = 400
        ds = length/steps
        p, R = self._position.copy(), self._frame.copy()
        def Rotation(w):
            angle = cMath.norm(w)
            if angle == 0: return np.eye(3)
            k = w/angle
            K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            return np.eye(3) + cMath.sin(angle)*K + (1 - cMath.cos(angle))*(K @ K)
        for i in range(steps):
            w = omega0 + (omega1 - omega0)*(i + 0.5)/steps
            Rhalf = R @ Rotation(0.5*ds*w)
            p = p + ds*Rhalf[:, 0]
            R = R @ Rotation(ds*w)
        a0 = k0
        a1 = R @ np.array([0., omega1[2], -omega1[1]])
        return self._Add([HermiteSegment(self._position, p, t, R[:, 0], length, a0, a1, n, R[:, 1])])

    def _Hermite(self, points, tangents, accelerations, directors, lengths):
        rows = [HermiteSegment(points[i], points[i + 1], tangents[i], tangents[i + 1], lengths[i], accelerations[i],
                               accelerations[i + 1], directors[i], directors[i + 1]) for i in range(len(points) - 1)]
        return self._Add(rows)

    def _Directors(self, points, tangents, frames, twist):
        """the directors at the points: of the frames, of up, or rotation-minimizing from the current director; plus
        the twist distributed along the points"""
        if frames is not None:
            d = [np.array(f, dtype=float)[0:3, 1] for f in frames]
            d = [self._frame[:, 1]] + d
        elif self.up is not None:
            d = [self._frame[:, 1]] + [_Frame(t, self.up, 'CurveBuilder')[:, 1] for t in tangents[1:]]
        else:
            d = list(RotationMinimizingDirectors(points, tangents, self._frame[:, 1])[0])
        if twist != 0.:
            arc = np.concatenate([[0], np.cumsum([cMath.norm(points[i + 1] - points[i]) for i in range(len(points) - 1)])])
            for i in range(1, len(points)):
                angle = twist*arc[i]/arc[-1]
                t = tangents[i]/cMath.norm(tangents[i])
                n = d[i] - (d[i] @ t)*t
                n = n/cMath.norm(n)
                d[i] = cMath.cos(angle)*n + cMath.sin(angle)*np.cross(t, n)
        return d

    def Points(self, points, frames=None, twist=0.):
        """a C2 quintic spline from the current position through points; the tangent and the second derivative at
        each point from the circle through it and its neighbours, so that circles and lines are kept to round-off;
        the curve parameter close to the arc length
        Args:
            points: the further points, as rows
            frames: None, or for each point a rotation matrix or homogeneous transformation whose first column is
                the tangent and whose second column the director there
            twist: the angle (radians) by which the director turns about the tangent over the piece

        Returns:
            the builder, for the next piece
        """
        x = [self._position] + [_Vector(p, 'CurveBuilder.Points: point') for p in points]
        n = len(x)
        if n < 2: raise ValueError('CurveBuilder.Points: at least one point needed')
        if frames is not None and len(frames) != n - 1:
            raise ValueError('CurveBuilder.Points: one frame per point needed')
        tangents, accelerations, arcs = [self._frame[:, 0]], [self._secondDerivative], []
        if not self.rows and n >= 3: #the first piece: the curvature at the start from the circle through the first three points
            tm, am, la0, lb0 = _CircleDerivatives(x[0], x[1], x[2])
            kappa = cMath.norm(am)
            if kappa > 0:
                phi = la0*kappa
                a0 = kappa*(cMath.cos(phi)*am/kappa + cMath.sin(phi)*tm)
                accelerations[0] = a0 - (a0 @ tangents[0])*tangents[0]
        for i in range(1, n):
            if i < n - 1:
                t, a, la, lb = _CircleDerivatives(x[i - 1], x[i], x[i + 1])
            else: #the last point: the circle through the last three points, or the line of the last two
                if n >= 3:
                    tm, am, la0, lb0 = _CircleDerivatives(x[i - 2], x[i - 1], x[i])
                    #the tangent at the end of the arc through the last three points: turned by the angle of the last arc
                    kappa = cMath.norm(am)
                    if kappa > 0:
                        nm = am/kappa
                        phi = lb0*kappa
                        t = cMath.cos(phi)*tm + cMath.sin(phi)*nm
                        a = kappa*(cMath.cos(phi)*nm - cMath.sin(phi)*tm)
                    else:
                        t, a = tm, np.zeros(3)
                else:
                    t, a = (x[1] - x[0])/cMath.norm(x[1] - x[0]), np.zeros(3)
            if frames is not None:
                ft = np.array(frames[i - 1], dtype=float)[0:3, 0]
                t = ft/cMath.norm(ft)
                a = a - (a @ t)*t
            tangents.append(t)
            accelerations.append(a)
        for i in range(n - 1): #the arc length of each segment, from the angle between its end tangents
            chord = cMath.norm(x[i + 1] - x[i])
            if not chord > 0: raise ValueError('CurveBuilder.Points: neighbouring points must not coincide')
            c = max(-1., min(1., tangents[i] @ tangents[i + 1]))
            phi = cMath.acos(c)
            arcs.append(chord if phi < 1e-8 else chord*phi/(2*cMath.sin(0.5*phi)))
        return self._Hermite(x, tangents, accelerations, self._Directors(np.array(x), tangents, frames, twist), arcs)

    def Function(self, r, t0, t1, tolerance=1e-6, twist=0., maxSegments=4096):
        """a curve r(t) for t from t0 to t1, as a C2 quintic spline whose curve parameter is the arc length: the
        points at equal arc length, with the tangent and the curvature of r there; the number of segments doubled
        until the largest deviation from r at the middles of the segments is below tolerance, which deviations then
        records; the curve is moved so that r(t0) lies at the current position, and it should start along the
        current tangent for a smooth joint
        Args:
            r: a function of t returning [x, y, z]; with exu.symbolic.Real (exudyn.symbolic.sin, ...) the first
                derivative is exact, else by central differences
            t0: the start of the parameter
            t1: the end of the parameter
            tolerance: the largest deviation from r
            twist: the angle (radians) by which the director turns about the tangent over the piece
            maxSegments: the largest number of segments

        Returns:
            the builder, for the next piece
        """
        import exudyn
        SymReal = exudyn.symbolic.Real
        dtFD = 1e-5*abs(t1 - t0)
        def R(t): return np.array([float(v.Evaluate()) if hasattr(v, 'Evaluate') else float(v) for v in r(float(t))])
        def R1(t):
            try:
                scope = exudyn.symbolic.VariableSet()
                tt = SymReal('t', float(t), scope=scope)
                v = r(tt)
                d = np.array([float(c.Diff(tt)) if hasattr(c, 'Diff') else 0. for c in v])
                if any(hasattr(c, 'Diff') for c in v): return d
            except (TypeError, ValueError, AttributeError):
                pass
            return (R(t + dtFD) - R(t - dtFD))/(2*dtFD)
        def R2(t): return (R1(t + dtFD) - R1(t - dtFD))/(2*dtFD)
        #the arc length s(t) by Gauss integration on a fine grid
        nGrid = 512
        gx, gw = np.polynomial.legendre.leggauss(5)
        tg = np.linspace(t0, t1, nGrid + 1)
        sg = [0.]
        for k in range(nGrid):
            a, b = tg[k], tg[k + 1]
            sg.append(sg[-1] + 0.5*(b - a)*sum(w*cMath.norm(R1(0.5*(b - a)*x + 0.5*(b + a))) for x, w in zip(gx, gw)))
        sg = np.array(sg)
        def TofS(s): #Newton on s(t) = s from the grid
            k = min(max(int(np.searchsorted(sg, s)) - 1, 0), nGrid - 1)
            t = tg[k] + (s - sg[k])/max(sg[k + 1] - sg[k], 1e-300)*(tg[k + 1] - tg[k])
            for it in range(8):
                gk = 0.5*(t - tg[k])*sum(w*cMath.norm(R1(0.5*(t - tg[k])*x + 0.5*(t + tg[k]))) for x, w in zip(gx, gw))
                t -= (sg[k] + gk - s)/cMath.norm(R1(t))
            return t
        length = sg[-1]
        offset = self._position - R(t0)
        nSegments = 4
        while True:
            s = np.linspace(0, length, nSegments + 1)
            ts = [TofS(si) for si in s]
            x, tangents, accelerations = [], [], []
            for t in ts:
                d1, d2 = R1(t), R2(t)
                speed = cMath.norm(d1)
                tn = d1/speed
                x.append(R(t) + offset)
                tangents.append(tn)
                accelerations.append((d2 - (d2 @ tn)*tn)/speed**2)
            rows = [HermiteSegment(x[i], x[i + 1], tangents[i], tangents[i + 1], s[i + 1] - s[i], accelerations[i], accelerations[i + 1])
                    for i in range(nSegments)]
            curve = Curve(CurveMatrix(rows))
            deviation = max(cMath.norm(curve.Position(i, 0.5*(s[i] + s[i + 1])) - (R(TofS(0.5*(s[i] + s[i + 1]))) + offset)) for i in range(nSegments))
            if deviation <= tolerance or 2*nSegments > maxSegments: break
            nSegments *= 2
        self.deviations.append(deviation)
        return self._Hermite(x, tangents, accelerations, self._Directors(np.array(x), tangents, None, twist), list(np.diff(s)))

    def Close(self):
        """a quintic piece from the current position back to the start, with the tangents, curvatures and directors of
        both ends, so that the curve is closed and C2 at the start (for a C1 start, the start of the first piece)"""
        p0, R0 = self._start
        first = Curve(CurveMatrix([self.rows[0]]))
        e = first.Evaluate(0, 0.)
        r1 = np.array(e['position'][1])
        a0 = np.array(e['position'][2])/max(r1 @ r1, 1e-300)
        t1 = np.array(e['frame'])[:, 0]
        chord = cMath.norm(p0 - self._position)
        if not chord > 0: raise ValueError('CurveBuilder.Close: the curve is closed already, or remove the last piece')
        phi = cMath.acos(max(-1., min(1., self._frame[:, 0] @ t1)))
        length = chord if phi < 1e-8 else chord*phi/(2*cMath.sin(0.5*phi))
        self._Add([HermiteSegment(self._position, p0, self._frame[:, 0], t1, length, self._secondDerivative, a0,
                                  self._frame[:, 1], np.array(e['frame'])[:, 1])])
        self.closed = True
        return self

    def Segments(self):
        """the matrix of the segments, for the curve markers, cUtilities.Curve and GenerateBeamElementsAlongCurve"""
        if not self.rows: raise ValueError('CurveBuilder.Segments: the curve has no piece')
        return CurveMatrix(self.rows)

    def Length(self):
        """the curve parameter at the end, the sum of the lengths of the segments"""
        return self.joints[-1]

    def State(self):
        """the position, the frame and the second derivative by the arc length at the current end of the curve"""
        return {'position': self._position.copy(), 'frame': self._frame.copy(), 'secondDerivative': self._secondDerivative.copy()}
