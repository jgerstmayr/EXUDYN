#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The multibody model of an assembly: one rigid body per group of parts that are tied together, the parts
#           named as ground fixed, and joints from the contact pairs with a revolute or spherical coupling.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import fnmatch
import numpy as np
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform

from exudyn.geometry.geometryCore import Geometry, Selection, _Fmt, _UnionFind

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = ['CreateMultibodyModel']

#the couplings that become joints, and those that join the solids of a body
_jointCouplings = ('revolute', 'spherical')
_mergeCouplings = ('tie', 'shared')


def _Groups(n, links):
    """the groups of 0..n-1 connected by the links (pairs of indices), each sorted, ordered by their first index"""
    groups = _UnionFind(n)
    for (a, b) in links:
        groups.Union(a, b)
    return groups.Groups()

def _GroundSolids(geometry, ground):
    """the ids of the solids that are fixed: a Selection of solids, or names of solids or parts (wildcards)"""
    if ground is None:
        return set()
    if isinstance(ground, Selection):
        if ground.geometry is not geometry or ground.kind != 'solid':
            raise TypeError('CreateMultibodyModel: ground must be a Selection of solids of the geometry, or names')
        return set(ground.Ids())
    patterns = [ground] if isinstance(ground, str) else list(ground)
    ids = set()
    names = geometry._table['solid']['name']
    for s in range(len(names)):
        candidates = [names[s], geometry._SolidName(s)]
        for p in geometry._parts:
            if s in p['solids']:
                candidates += [p['name'], p['instance']]
        if any(c and fnmatch.fnmatchcase(c, str(pattern)) for c in candidates for pattern in patterns):
            ids.add(s)
    if not ids:
        raise ValueError('CreateMultibodyModel: no solid or part matches ground=' + str(ground) + '; the solids are ' +
                         ', '.join(sorted({str(geometry._SolidName(s)) for s in range(len(names))}))[:300])
    return ids

def _BodyName(geometry, solids, used, description=None):
    """a unique name of a body from the names of its solids, or of its parts in the description"""
    names = []
    for s in solids:
        n = (description.parts[description.PartOfSolid(s)]['name'] if description is not None else
             geometry._SolidName(s) or 'solid' + str(s))
        if n not in names:
            names.append(n)
    name = '+'.join(names[:3]) + ('+...' if len(names) > 3 else '')
    base, k = name, 1
    while name in used:
        k += 1
        name = base + '-' + str(k)
    used.add(name)
    return name

def _Joint(pairs, tol):
    """the one joint of the joint pairs between two bodies: (type, point, axis, pairs used, pairs left over); revolute
    pairs on one axis give one revolute joint at their mean point, spherical pairs at one point a spherical joint, a
    spherical pair on the axis of revolute pairs adds nothing"""
    revolute = [p for p in pairs if p['coupling'] == 'revolute']
    spherical = [p for p in pairs if p['coupling'] == 'spherical']
    if revolute:
        (point, axis) = (np.array(revolute[0]['point'], dtype=float), np.array(revolute[0]['axis'], dtype=float))
        def OnAxis(q):
            d = np.array(q, dtype=float) - point
            return cMath.norm(d - (d @ axis)*axis) <= tol
        used = [p for p in revolute if abs(abs(np.array(p['axis']) @ axis) - 1.) <= 1e-9 and OnAxis(p['point'])]
        used += [p for p in spherical if OnAxis(p['point'])]
        s = np.mean([(np.array(p['point']) - point) @ axis for p in used if p['coupling'] == 'revolute'])
        point = point + s*axis
        return ('revolute', point, axis, used, [p for p in pairs if not any(p is u for u in used)])
    point = np.array(spherical[0]['point'], dtype=float)
    used = [p for p in spherical if cMath.norm(np.array(p['point']) - point) <= tol]
    return ('spherical', point, None, used, [p for p in pairs if not any(p is u for u in used)])


def CreateMultibodyModel(mbs, geometry, density=None, pairs=None, ground=None, gravity=[0., 0., 0.], colors=None,
                         addEdges=True, showJoints=True, deflection=None, angle=None, description=None):
    """the multibody model of an assembly: the solids tied to each other (coupling 'tie' or 'shared' of the contact
    pairs) and the solids of one part form one rigid body with its exact mass, inertia and graphics; the solids of
    ground are fixed; the pairs with the coupling 'revolute' or 'spherical' become joints, one per two bodies (the
    pairs of a shaft in two bearings give one revolute joint); the pairs with other couplings ('contact', ...) are
    listed as skipped; the bodies are placed where the parts are, at rest; with a ModelDescription, the densities,
    the ground, the couplings and the colors come from it

    Args:
        mbs: the MainSystem to which the bodies and joints are added
        geometry: a Geometry with several solids: an assembly from STEP or of Assembly
        density: the density in kg/m^3 of all solids, or a dict {name: density} of the names of solids or parts
            (wildcards * and ?), the first matching; a solid without a match raises an error; not given with a
            description
        pairs: the contact pairs, as ContactPairs gives them, possibly with the coupling changed (by FaceRoles or
            in the script); default geometry.ContactPairs()
        ground: the solids fixed to the ground: a Selection of solids, or a name or a list of names of solids or
            parts (wildcards); None for no fixed solid
        gravity: the gravity vector in m/s^2, applied to each body
        colors: a list of colors [r, g, b, a] used per body in turn; default the colors of exudyn.graphics.colorList;
            the colors of the faces in the geometry (from STEP) are kept
        addEdges: if True, the edges of the B-rep are drawn as lines
        showJoints: if True, the joints are drawn
        deflection, angle: of the tessellation, see Geometry.Tessellate; angle default 0.15, and 0.5 for more than
            2000 faces (as GeometryViewer: a large assembly is tessellated faster, with coarser curved faces)
        description: a ModelDescription of the geometry (edited in the GeometryViewer or read from JSON): the
            density and body type of each part (the parts 'ground' fixed), the couplings of the pairs and the colors
            of the parts; the body types 'ffrf' and 'fem' are not built yet and raise an error

    Returns:
        dict with 'bodies' (a list of dicts with 'objectNumber', 'name', 'solids' (a Selection), 'mass'), 'ground'
        (the dict of the fixed solids with 'objectNumber' and 'solids', or None), 'joints' (a list of dicts with
        'objectNumber', 'type', 'bodies' (indices into 'bodies', -1 for the ground), 'point', 'axis', 'pairs'
        (indices into pairs)), 'skipped' (a list of (pair index, reason)), 'solidBodies' (the body index of each
        solid, -1 for the ground) and 'text' (a description of the model, ending with the bodies without a joint)

    Example:
        geo = eg.ImportSTEP('pendulum.step')
        pairs = geo.ContactPairs(clearance=2e-4)
        model = eg.CreateMultibodyModel(mbs, geo, density=7850, pairs=pairs, ground='Base*', gravity=[0, 0, -9.81])
        print(model['text'])
        mbs.Assemble()
    """
    import exudyn.graphics as graphics
    if not isinstance(geometry, Geometry):
        raise TypeError('CreateMultibodyModel: geometry must be a Geometry')
    nSolids = len(geometry._entities['solid'])
    if nSolids == 0:
        raise ValueError('CreateMultibodyModel: the geometry has no solid')
    partOfSolid = None
    if description is not None:
        from exudyn.geometry.modelDescription import ModelDescription
        if not isinstance(description, ModelDescription) or description.geometry is not geometry:
            raise ValueError('CreateMultibodyModel: description must be a ModelDescription of the geometry')
        if density is not None or ground is not None:
            raise ValueError('CreateMultibodyModel: density and ground come from the description; do not give them')
        flexible = [p['name'] + " ('" + p['bodyType'] + "')" for p in description.parts if p['bodyType'] in ('ffrf', 'fem')]
        if flexible:
            raise ValueError('CreateMultibodyModel: the body types ffrf and fem are not built yet; set the parts ' +
                             ', '.join(flexible[:10]) + (', ...' if len(flexible) > 10 else '') + " to 'rigid' or 'ground'")
        partOfSolid = description._partOfSolid
        if pairs is None:
            pairs = description.Pairs()
        groundIds = [s for p in description.parts if p['bodyType'] == 'ground' for s in p['solids']]
        ground = Selection(geometry, 'solid', groundIds) if groundIds else None
    elif density is None:
        raise ValueError('CreateMultibodyModel: give density (or a description)')
    if pairs is None:
        pairs = geometry.ContactPairs()
    tol = 1e-6*geometry._diagonal
    if angle is None:
        angle = 0.15 if len(geometry._entities['face']) <= 2000 else 0.5
    tess = {'deflection': deflection, 'angle': angle}
    groundSolids = _GroundSolids(geometry, ground)

    #the solids of a body: tied pairs, the solids of one part, the ground
    links = [tuple(p['solids']) for p in pairs if p['coupling'] in _mergeCouplings]
    for part in (geometry._parts if description is None else description.parts):
        links += [(part['solids'][0], s) for s in part['solids'][1:]]
    gs = sorted(groundSolids)
    links += [(gs[0], s) for s in gs[1:]]
    groups = _Groups(nSolids, links)

    #the density of each solid
    def Density(s):
        if description is not None:
            return description.parts[partOfSolid[s]]['density']
        if not isinstance(density, dict):
            return float(density)
        names = [geometry._table['solid']['name'][s], geometry._SolidName(s)]
        names += [n for p in geometry._parts if s in p['solids'] for n in (p['name'], p['instance'])]
        for (pattern, value) in density.items():
            if any(n and fnmatch.fnmatchcase(n, pattern) for n in names):
                return float(value)
        raise ValueError("CreateMultibodyModel: no density for the solid '" + str(geometry._SolidName(s)) + "'")

    colorList = list(colors) if colors is not None else list(graphics.colorList)
    solidBodies = [-1]*nSolids
    bodies, groundDict, usedNames = [], None, set()
    for group in groups:
        sel = Selection(geometry, 'solid', group)
        if groundSolids & set(group):
            if not groundSolids >= set(group):
                #a moving solid tied to a fixed one is fixed as well
                groundSolids |= set(group)
            gData = geometry.GraphicsData(color=[0.6, 0.6, 0.6, 1.], faces=geometry.Faces(ofSolids=sel),
                                          addEdges=addEdges, **tess)
            oGround = mbs.CreateGround(name='ground', graphicsDataList=[gData])
            groundDict = {'objectNumber': oGround, 'solids': sel}
            continue
        densities = {Density(s) for s in group}
        name = _BodyName(geometry, group, usedNames, description)
        color = colorList[len(bodies) % len(colorList)]
        if description is not None and colors is None:
            color = list(description.parts[partOfSolid[group[0]]]['color'][:3]) + [1.]
        if len(densities) == 1:
            rho = densities.pop()
            d = geometry.RigidBodyParameters(rho, color=color, addEdges=addEdges, solids=sel, **tess)
        else:
            d = _MixedBody(geometry, group, Density, color, addEdges, tess)
        oBody = mbs.CreateRigidBody(name=name, **d, gravity=gravity)
        for s in group:
            solidBodies[s] = len(bodies)
        bodies.append({'objectNumber': oBody, 'name': name, 'solids': sel, 'mass': d['inertia'].mass})

    #the joints: per two bodies one
    skipped = []
    jointPairs = {}
    for (k, p) in enumerate(pairs):
        (a, b) = (solidBodies[p['solids'][0]], solidBodies[p['solids'][1]])
        if p['coupling'] in _mergeCouplings:
            continue
        if a == b:
            skipped.append((k, 'both solids in one body'))
        elif p['coupling'] not in _jointCouplings:
            skipped.append((k, "coupling '" + str(p['coupling']) + "' is not modeled"))
        elif p['point'] is None or (p['coupling'] == 'revolute' and p['axis'] is None):
            skipped.append((k, "coupling '" + p['coupling'] + "' without " + ('point' if p['point'] is None else 'axis')))
        else:
            jointPairs.setdefault((min(a, b), max(a, b)), []).append(k)
    joints = []
    t = geometry._table['face']
    for ((a, b), ks) in sorted(jointPairs.items()):
        left = [pairs[k] for k in ks]
        while left:
            (jointType, point, axis, used, left) = _Joint(left, tol)
            usedIds = [k for k in ks if any(pairs[k] is u for u in used)]
            if joints and any(j['bodies'] == [a, b] for j in joints):
                skipped += [(k, 'a second joint between the same bodies') for k in usedIds]
                continue
            point = np.where(np.abs(point) > 1e-12*geometry._diagonal, point, 0.) #the round-off of the mean
            items = [groundDict['objectNumber'] if i < 0 else bodies[i]['objectNumber'] for i in (a, b)]
            r = min(float(t['radius'][f]) for k in usedIds for f in pairs[k]['faces'])
            if not np.isfinite(r):
                r = 0.01*geometry._diagonal #the joint size of a pair of planes
            if jointType == 'revolute':
                oJoint = mbs.CreateRevoluteJoint(bodyNumbers=items, position=list(point), axis=list(axis),
                                                 useGlobalFrame=True, show=showJoints, axisRadius=0.5*r,
                                                 axisLength=3*r)
            else:
                oJoint = mbs.CreateSphericalJoint(bodyNumbers=items, position=list(point), useGlobalFrame=True,
                                                  show=showJoints, jointRadius=0.5*r)
            joints.append({'objectNumber': oJoint, 'type': jointType, 'bodies': [a, b], 'point': point, 'axis': axis,
                           'pairs': usedIds})

    #the text
    def BodyText(i):
        return 'ground' if i < 0 else "'" + bodies[i]['name'] + "'"
    lines = ['multibody model of ' + (repr(geometry.name) if geometry.name else 'the geometry') + ': ' +
             str(len(bodies)) + ' bodies, ' + str(len(joints)) + ' joints' +
             (', ' + str(len(groundDict['solids'])) + ' solids fixed' if groundDict else ', no ground')]
    for (i, body) in enumerate(bodies):
        n = len(body['solids'])
        lines.append('body ' + str(i) + " '" + body['name'] + "': " + str(n) + (' solid' if n == 1 else ' solids') + ', mass ' +
                     _Fmt(body['mass']) + ' kg')
    for j in joints:
        lines.append(j['type'] + ' joint ' + BodyText(j['bodies'][0]) + ' - ' + BodyText(j['bodies'][1]) + ' at ' +
                     _Fmt(j['point']) + ('' if j['axis'] is None else ', axis ' + _Fmt(j['axis'])) + '; pairs ' +
                     ', '.join(str(k) for k in j['pairs']))
    for (k, reason) in skipped:
        lines.append('pair ' + str(k) + ' skipped: ' + reason)
    jointBodies = {i for j in joints for i in j['bodies']}
    free = [i for i in range(len(bodies)) if i not in jointBodies]
    if free:
        lines.append('without a joint, moving freely: ' + ', '.join(BodyText(i) for i in free))
    return {'bodies': bodies, 'ground': groundDict, 'joints': joints, 'skipped': skipped,
            'solidBodies': solidBodies, 'text': '\n'.join(lines)}


def _MixedBody(geometry, group, Density, color, addEdges, tess):
    """the parameters of CreateRigidBody of solids of different densities: the inertias summed about the common
    center of mass"""
    from exudyn.rigidBodyUtilities import RigidBodyInertia
    import exudyn.graphics as graphics
    inertia = None
    for s in group:
        i = geometry.MassProperties(Density(s), solids=Selection(geometry, 'solid', [s]))
        inertia = i if inertia is None else inertia + i
    com = np.array(inertia.COM())
    bodyInertia = RigidBodyInertia(mass=inertia.mass, inertiaTensor=inertia.InertiaCOM(), com=[0., 0., 0.],
                                   inertiaTensorAtCOM=True)
    sel = Selection(geometry, 'solid', group)
    gData = graphics.Move(geometry.GraphicsData(color=color, faces=geometry.Faces(ofSolids=sel), addEdges=addEdges,
                                                **tess), -com, np.eye(3))
    return {'referencePosition': com.tolist(), 'inertia': bodyInertia, 'graphicsDataList': [gData]}
