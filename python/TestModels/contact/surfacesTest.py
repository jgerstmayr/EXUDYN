#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  Surfaces in 3D for the surface markers, exudyn.cUtilities.Surface and the constructors of
#           exudyn.surfaces: the plane, the cylinder, the sphere and the ellipsoid against their exact form (position,
#           normal, also inward and at the poles); the derivatives of the position and of the normal of every patch type
#           against central differences; a biquadratic Bezier patch that is a parabolic cylinder exactly, and a
#           bilinear one that is the plane; the boxes contain their patches, also for angular ranges across 0; the
#           closest point against the exact one and against sampling, bounded to the patch; the closest point over the
#           patches of a cylinder of four quarters, and none out of reach; wrong data refused. The result is the
#           number of passed checks plus the sum of some values.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-26
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.cUtilities import Surface, RotationMatrixX, RotationMatrixZ
from exudyn.surfaces import *
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)

checks = {} #name: passed
values = 0. #the sum of some values, for the result

def Check(name, condition):
    checks[name] = bool(condition)
    if not condition:
        exu.Print('surfacesTest: FAILED:', name)

R = RotationMatrixX(0.3) @ RotationMatrixZ(0.7) #a general frame
center = np.array([0.2, -0.4, 0.5])

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the exact forms
plane = Surface(SurfaceMatrix([PlanePatch([1, 2, 3], [2, 0, 0], [0, 0.5, 0.5])]))
p = plane.Evaluate(0, 0.25, 0.5)
Check('plane position and normal', cMath.norm(p['position'] - [1.5, 2.25, 3.25]) < 1e-15
      and cMath.norm(p['normal'] - np.array([0, -1, 1])/cMath.sqrt(2)) < 1e-15 and cMath.norm(p['normal_u']) == 0)

rho = 0.6
cylinder = Surface(SurfaceMatrix([CylinderPatch(center, rho, [-0.5, 1.5], [-1, 2], R),
                                  CylinderPatch(center, rho, [-0.5, 1.5], [-1, 2], R, inward=True)]))
(u, v) = (0.3, 0.8)
(phi, z) = (-1 + 3*u, -0.5 + 2*v)
p = cylinder.Evaluate(0, u, v)
radial = R @ [cMath.cos(phi), cMath.sin(phi), 0]
Check('cylinder position and normal', cMath.norm(p['position'] - center - R @ [rho*cMath.cos(phi), rho*cMath.sin(phi), z]) < 1e-15
      and cMath.norm(p['normal'] - radial) < 1e-15 and cMath.norm(cylinder.Evaluate(1, u, v)['normal'] + radial) < 1e-15)

radius = 0.8
sphere = Surface(SurfaceMatrix([SpherePatch(center, radius, rotationMatrix=R)]))
error = 0.
for (u, v) in [(0.1, 0.2), (0.5, 0.5), (0.9, 0.95), (0.3, 1.), (0.7, 0.)]: #also the poles
    p = sphere.Evaluate(0, u, v)
    error = max(error, abs(cMath.norm(p['position'] - center) - radius), cMath.norm(p['normal'] - (p['position'] - center)/radius))
Check('sphere position and normal, also at the poles', error < 1e-15)

axes = np.array([0.5, 0.3, 0.2])
ellipsoid = Surface(SurfaceMatrix([EllipsoidPatch(center, axes, [-2, 2.5], [-1.2, 1.4], R)]))
error = 0.
for (u, v) in [(0.1, 0.2), (0.5, 0.5), (0.9, 0.95)]:
    p = ellipsoid.Evaluate(0, u, v)
    q = R.T @ (p['position'] - center)
    gradient = R @ (q/axes**2)
    error = max(error, abs(np.sum((q/axes)**2) - 1), cMath.norm(p['normal'] - gradient/cMath.norm(gradient)),
                abs(p['normal'] @ p['r_u']), abs(p['normal'] @ p['r_v']))
Check('ellipsoid position and normal', error < 1e-14)

#a biquadratic Bezier patch with z = u^2 is a parabolic cylinder; a bilinear one the plane
points = np.zeros((3, 3, 3))
for i in range(3):
    for j in range(3):
        points[i, j] = [i/2, j/2, 1. if i == 2 else 0.]
parabolic = Surface(SurfaceMatrix([BezierPatch(points)]))
error = max(cMath.norm(parabolic.Position(0, u, v) - [u, v, u**2]) for u in np.linspace(0, 1, 5) for v in np.linspace(0, 1, 5))
p = parabolic.Evaluate(0, 0.5, 0.3)
Check('Bezier parabolic cylinder', error < 1e-15 and cMath.norm(p['r_uu'] - [0, 0, 2]) < 1e-14
      and cMath.norm(p['normal'] - np.array([-1, 0, 1])/cMath.sqrt(2)) < 1e-15)
bilinear = Surface(SurfaceMatrix([BezierPatch([[[1, 2, 3], [1, 2.5, 3.5]], [[3, 2, 3], [3, 2.5, 3.5]]])]))
Check('Bezier bilinear is the plane', max(cMath.norm(bilinear.Position(0, u, v) - plane.Position(0, u, v))
                                          for u in np.linspace(-0.5, 1.5, 5) for v in np.linspace(0, 1, 3)) < 1e-15)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the derivatives against central differences, for every patch type
rng = np.random.default_rng(1)
quintic = rng.random((6, 4, 3)) #a general Bezier patch of degrees 5 and 3
for i in range(6):
    for j in range(4):
        quintic[i, j] += [i/5, j/3, 0]
generalMatrix = SurfaceMatrix([PlanePatch([0, 0, 0], [1, 0.2, 0], [0.1, 1, 0.3]), CylinderPatch(center, rho, [-0.5, 1.5], [-1, 2], R, inward=True),
                                 EllipsoidPatch(center, axes, [-2, 2.5], [-1.2, 1.4], R), BezierPatch(quintic), BezierPatch(points)])
general = Surface(generalMatrix)
h = 1e-4
derivativeErrors = []
for patch in range(general.NumberOfPatches()):
    error = 0.
    for (u, v) in [(0.2, 0.3), (0.7, 0.6), (1.2, -0.1)]: #also outside [0, 1]^2
        p = general.Evaluate(patch, u, v)
        def Difference(name, du, dv): #of fourth order
            (m2, m1, p1, p2) = [general.Evaluate(patch, u + k*du, v + k*dv)[name] for k in [-2, -1, 1, 2]]
            return (m2 - 8*m1 + 8*p1 - p2)/(12*h)
        scale = max(cMath.norm(p['r_u']), cMath.norm(p['r_v']), 1)
        for (name, nameU, nameV) in [('position', 'r_u', 'r_v'), ('r_u', 'r_uu', 'r_uv'), ('r_v', 'r_uv', 'r_vv'), ('normal', 'normal_u', 'normal_v')]:
            error = max(error, cMath.norm(Difference(name, h, 0) - p[nameU])/scale, cMath.norm(Difference(name, 0, h) - p[nameV])/scale)
    derivativeErrors.append(error)
exu.Print('the largest errors of the derivatives against central differences:', derivativeErrors)
Check('derivatives against central differences', max(derivativeErrors) < 1e-10)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the boxes contain their patches, also for an angular range across 0 and a part of a sphere; in the axes of the
#local frame the boxes of the analytic patches are tight
boxes = Surface(SurfaceMatrix([generalMatrix, CylinderPatch(center, rho, [0, 1], [-0.5, 0.4]), SpherePatch(center, radius, [2.8, 3.6], [0.2, 1.5])]))
inside = True
tight = 0. #how close the boxes come to the patch: the largest gap per patch and axis, relative to the size
for patch in range(boxes.NumberOfPatches()):
    (pMin, pMax) = boxes.BoundingBox(patch)
    samples = np.array([boxes.Position(patch, u, v) for u in np.linspace(0, 1, 41) for v in np.linspace(0, 1, 41)])
    inside = inside and np.all(samples >= pMin - 1e-14) and np.all(samples <= pMax + 1e-14)
    if patch in [5, 6]: #the analytic patches in the global axes: their boxes follow the ranges
        tight = max(tight, np.max(np.minimum(np.min(samples, axis=0) - pMin, pMax - np.max(samples, axis=0))/cMath.norm(pMax - pMin)))
Check('boxes contain their patches', inside)
exu.Print('the boxes of the analytic patches: the largest gap of the tighter side', tight)
Check('boxes of the analytic patches tight on one side of each axis', tight < 1e-3)

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the closest point: exact on the cylinder and the sphere, against sampling on the Bezier patch and the ellipsoid
(u, v) = (0.5, 0.5)
errors = []
for x in np.linspace(0.1, 0.9, 9):
    point = center + R @ [0.9*cMath.cos(-1 + 2.8*x), 0.9*cMath.sin(-1 + 2.8*x), 0.5 - x]
    (u, v, n) = cylinder.ClosestPoint(point, 0, u, v)
    q = R.T @ (point - center)
    exact = center + R @ [rho*q[0]/cMath.norm(q[:2]), rho*q[1]/cMath.norm(q[:2]), q[2]]
    errors.append(cMath.norm(cylinder.Position(0, u, v) - exact) + (n < 0))
(u, v, n) = sphere.ClosestPoint(center + [1, 0.5, -0.2], 0, 0.5, 0.5)
errors.append(cMath.norm(sphere.Position(0, u, v) - center - radius*np.array([1, 0.5, -0.2])/cMath.norm([1, 0.5, -0.2])) + (n < 0))
Check('closest point exact on the cylinder and the sphere', max(errors) < 1e-12)

samplingErrors = []
for (surface, patch) in [(general, 3), (general, 2)]:
    (u, v) = (0.5, 0.5)
    uv = np.linspace(0, 1, 201)
    grid = np.array([surface.Position(patch, ui, vi) for ui in uv for vi in uv])
    for k in range(6):
        p = surface.Evaluate(patch, 0.15 + 0.14*k, 0.8 - 0.12*k)
        point = p['position'] + 0.03*p['normal'] + 0.01*(rng.random(3) - 0.5)
        (u, v, n) = surface.ClosestPoint(point, patch, u, v)
        distance = cMath.norm(surface.Position(patch, u, v) - point)
        sampled = np.min(np.sqrt(np.sum((grid - point)**2, axis=1)))
        samplingErrors.append(max(distance - sampled, 0) + (n < 0))
        values += distance
Check('closest point against sampling', max(samplingErrors) < 1e-10)

#bounded to the patch: a point beyond an edge gets the edge, beyond a corner the corner
(u, v, n) = plane.ClosestPoint([4, 2.2, 3.3], 0, 0.5, 0.5)
Check('closest point bounded to an edge', abs(u - 1) == 0 and abs(v - 0.5) < 1e-12 and n > 0)
(u, v, n) = plane.ClosestPoint([-1, 0, 0], 0, 0.5, 0.5)
Check('closest point bounded to a corner', u == 0 and v == 0 and n > 0)

#over the patches of a cylinder of four quarters, and none out of reach
quarters = Surface(SurfaceMatrix([CylinderPatch(center, rho, [0, 1], [k*0.5*np.pi, (k + 1)*0.5*np.pi], R) for k in range(4)]))
point = center + R @ [cMath.cos(2.), cMath.sin(2.), 0.4]
(patch, u, v, distance) = quarters.FindClosestPoint(point, 1.)
Check('closest point over the patches', patch == 1 and abs(distance - (1 - rho)) < 1e-12 and abs(u - (2 - 0.5*np.pi)/(0.5*np.pi)) < 1e-12)
values += distance
Check('closest point: no patch in reach', quarters.FindClosestPoint(center + [10, 0, 0], 1.) == (-1, 0., 0., -1.))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#refused data
for (name, patches) in [('type', [[5] + [0]*9]), ('columns', [[1, 0, 0, 0, 1, 0, 0]]), ('padding', [[1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 1]]),
                        ('parallel edges', [[1, 0, 0, 0, 1, 0, 0, 2, 0, 0]]), ('radius', [list(CylinderPatch(center, 1, [0, 1], [0, 1]))[:13] + [-1, 0, 1, 0, 1, 1]]),
                        ('no rotation', [[2, 0, 0, 0] + [2, 0, 0, 0, 1, 0, 0, 0, 1] + [1, 0, 1, 0, 1, 1]]),
                        ('latitude', [list(SpherePatch(center, 1))[:18] + [-2, 1, 1]]), ('orientation', [list(CylinderPatch(center, 1, [0, 1], [0, 1]))[:18] + [0]]),
                        ('degree', [[4, 6, 1] + [0]*42]), ('empty range', [list(CylinderPatch(center, 1, [0, 1], [0, 1]))[:14] + [1, 1, 0, 1, 1]])]:
    try:
        Surface(patches)
        Check('refused: ' + name, False)
    except ValueError:
        Check('refused: ' + name, True)

if not testIsActive:
    for (name, passed) in checks.items():
        print(name, passed)

u = float(sum(checks.values()) + values)
exu.Print('surfacesTest: passed', sum(checks.values()), 'of', len(checks))
exu.Print('solution of surfacesTest=', u)
exu.sys['testResult'] = u
