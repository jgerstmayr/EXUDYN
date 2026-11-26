#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The constructors of surfaces in 3D for the surface markers: the matrix of the patches that
#           exudyn.cUtilities.Surface and the surface markers take, one row per patch - planes, parts of cylinders, of
#           ellipsoids and spheres, exact, and Bezier patches.
#
# Author:   Johannes Gerstmayr
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

#public API of this module; kept complete by tools/checkAll.py
__all__ = [
    'SurfaceMatrix', 'PlanePatch', 'CylinderPatch', 'EllipsoidPatch', 'SpherePatch', 'BezierPatch',
    ]

_planeType = 1
_cylinderType = 2
_ellipsoidType = 3
_bezierType = 4


def _Vector(v, name):
    v = np.array(v, dtype=float).flatten()
    if v.size != 3:
        raise ValueError('surfaces: ' + name + ' must have 3 components, not ' + str(v.size))
    return v


def _Range(r, name):
    r = np.array(r, dtype=float).flatten()
    if r.size != 2 or r[0] == r[1]:
        raise ValueError('surfaces: ' + name + ' must be two different values [start, end]')
    return r


def _Rotation(rotationMatrix, name):
    R = np.array(rotationMatrix, dtype=float)
    if R.shape != (3, 3) or np.max(np.abs(R.T @ R - np.eye(3))) > 1e-10 or np.linalg.det(R) < 0:
        raise ValueError('surfaces: ' + name + ': rotationMatrix must be a 3 x 3 rotation matrix')
    return R


def SurfaceMatrix(patches):
    """
    the matrix of a surface from its patches, one row per patch as PlanePatch, CylinderPatch, ... return them, padded
    with zeros to the longest row; the surface markers and exudyn.cUtilities.Surface take it
    Args:
        patches: a list of rows of patches, or of matrices of several patches (SurfaceMatrix)
    Returns:
        the numpy array with one row per patch
    """
    rows = []
    for patch in patches:
        patch = np.array(patch, dtype=float)
        rows += [patch] if patch.ndim == 1 else list(patch)
    width = max(len(row) for row in rows)
    matrix = np.zeros((len(rows), width))
    for (i, row) in enumerate(rows):
        matrix[i, :len(row)] = row
    return matrix


def PlanePatch(corner, edgeU, edgeV):
    """
    the row of a plane patch, the parallelogram r = corner + u edgeU + v edgeV; its normal is edgeU x edgeV normalized
    Args:
        corner: the point at (u, v) = (0, 0)
        edgeU: the edge along u
        edgeV: the edge along v, not parallel to edgeU
    Returns:
        the row of the patch, for SurfaceMatrix
    """
    a = _Vector(edgeU, 'PlanePatch: edgeU')
    b = _Vector(edgeV, 'PlanePatch: edgeV')
    if not cMath.norm(np.cross(a, b)) > 0:
        raise ValueError('PlanePatch: edgeU and edgeV must not be parallel or zero')
    return np.concatenate([[_planeType], _Vector(corner, 'PlanePatch: corner'), a, b])


def CylinderPatch(center, radius, heightRange, angleRange=[0, 2*np.pi], rotationMatrix=np.eye(3), inward=False):
    """
    the row of a part of a cylinder, exact: r = center + rotationMatrix [radius cos(phi), radius sin(phi), z], phi from
    angleRange[0] to angleRange[1] along u, z from heightRange[0] to heightRange[1] along v; the axis is the third column
    of rotationMatrix
    Args:
        center: the point of the axis at z = 0
        radius: the radius
        heightRange: [z0, z1], the range of the height along the axis
        angleRange: [phi0, phi1], the range of the angle about the axis, from the first column of rotationMatrix
        rotationMatrix: the rotation matrix of the frame of the cylinder
        inward: False: the normal points away from the axis; True: towards it, for a contact inside the cylinder
    Returns:
        the row of the patch, for SurfaceMatrix
    """
    if not radius > 0:
        raise ValueError('CylinderPatch: radius must be positive')
    R = _Rotation(rotationMatrix, 'CylinderPatch')
    return np.concatenate([[_cylinderType], _Vector(center, 'CylinderPatch: center'), R.flatten(), [radius],
                           _Range(angleRange, 'CylinderPatch: angleRange'), _Range(heightRange, 'CylinderPatch: heightRange'),
                           [-1 if inward else 1]])


def EllipsoidPatch(center, semiAxes, longitudeRange=[0, 2*np.pi], latitudeRange=[-0.5*np.pi, 0.5*np.pi], rotationMatrix=np.eye(3), inward=False):
    """
    the row of a part of an ellipsoid, exact: r = center + rotationMatrix [a cos(theta) cos(phi), b cos(theta) sin(phi),
    c sin(theta)], the longitude phi along u, the latitude theta along v; at the poles theta = +-pi/2 the normal is
    defined, but r does not depend on u, so a contact is better kept away from them by rotationMatrix
    Args:
        center: the center
        semiAxes: [a, b, c], the semi-axes along the columns of rotationMatrix
        longitudeRange: [phi0, phi1], the range of the longitude about the third axis
        latitudeRange: [theta0, theta1], the range of the latitude, in [-pi/2, pi/2]
        rotationMatrix: the rotation matrix of the frame of the ellipsoid
        inward: False: the normal points outward; True: inward, for a contact inside the ellipsoid
    Returns:
        the row of the patch, for SurfaceMatrix
    """
    axes = _Vector(semiAxes, 'EllipsoidPatch: semiAxes')
    if not np.min(axes) > 0:
        raise ValueError('EllipsoidPatch: semiAxes must be positive')
    latitudes = _Range(latitudeRange, 'EllipsoidPatch: latitudeRange')
    if np.max(np.abs(latitudes)) > 0.5*np.pi*(1 + 1e-14):
        raise ValueError('EllipsoidPatch: latitudeRange must be in [-pi/2, pi/2]')
    R = _Rotation(rotationMatrix, 'EllipsoidPatch')
    return np.concatenate([[_ellipsoidType], _Vector(center, 'EllipsoidPatch: center'), R.flatten(), axes,
                           _Range(longitudeRange, 'EllipsoidPatch: longitudeRange'), latitudes, [-1 if inward else 1]])


def SpherePatch(center, radius, longitudeRange=[0, 2*np.pi], latitudeRange=[-0.5*np.pi, 0.5*np.pi], rotationMatrix=np.eye(3), inward=False):
    """
    the row of a part of a sphere, the EllipsoidPatch of equal semi-axes
    Args:
        center: the center
        radius: the radius
        longitudeRange: [phi0, phi1], the range of the longitude about the third axis of rotationMatrix
        latitudeRange: [theta0, theta1], the range of the latitude, in [-pi/2, pi/2]
        rotationMatrix: the rotation matrix of the frame of the sphere, which places its poles
        inward: False: the normal points outward; True: inward, for a contact inside the sphere
    Returns:
        the row of the patch, for SurfaceMatrix
    """
    return EllipsoidPatch(center, [radius]*3, longitudeRange, latitudeRange, rotationMatrix, inward)


def BezierPatch(controlPoints):
    """
    the row of a tensor-product Bezier patch, r = sum_ij B_i^p(u) B_j^q(v) P_ij, of degrees p and q from 1 to 5; its
    normal is r_u x r_v normalized
    Args:
        controlPoints: the control points P_ij as an array of shape (p+1, q+1, 3), i along u, j along v
    Returns:
        the row of the patch, for SurfaceMatrix
    """
    points = np.array(controlPoints, dtype=float)
    if points.ndim != 3 or points.shape[2] != 3 or not (2 <= points.shape[0] <= 6 and 2 <= points.shape[1] <= 6):
        raise ValueError('BezierPatch: controlPoints must have the shape (p+1, q+1, 3) with the degrees p, q from 1 to 5; received ' + str(points.shape))
    return np.concatenate([[_bezierType, points.shape[0] - 1, points.shape[1] - 1], points.flatten()])
