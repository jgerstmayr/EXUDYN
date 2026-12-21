#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The multibody model of an assembly: one rigid body per group of parts that are tied together, the parts
#           named as ground fixed, joints from the contact pairs with a revolute or spherical coupling; with a model
#           description, the parts of the body types 'ffrf' and 'fem' meshed by netgen as reduced flexible bodies
#           (ObjectFFRFreducedOrder) or nonlinear finite element bodies (ObjectSolidFEM), their joints on interfaces.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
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

#the flexible body types, the options of each in the parts of a ModelDescription with their defaults, and the roles
#of faces that are interfaces of the reduction
_flexibleTypes = ('ffrf', 'fem')
_bodyOptions = {'ffrf': {'nModes': 8, 'maxMeshSize': None, 'order': 2},
                'fem': {'maxMeshSize': None, 'order': 2}}
_interfaceRoles = ('RBE2', 'RBE3', 'FlexibleIE')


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
    """the one joint of the joint pairs between two bodies: (type, point, axis, pairs used, pairs left over); pairs
    'fixed' (ties of a flexible body) give one fixed joint at their mean point, which takes all pairs; revolute pairs
    on one axis give one revolute joint at their mean point, spherical pairs at one point a spherical joint, a
    spherical pair on the axis of revolute pairs adds nothing"""
    fixed = [p for p in pairs if p['coupling'] == 'fixed']
    if fixed:
        return ('fixed', np.mean([np.array(p['point'], dtype=float) for p in fixed], axis=0), None, list(pairs), [])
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

def _FlexibleParts(description):
    """the indices of the parts of the flexible body types, their options checked and completed by the defaults; an
    option of the other flexible type is ignored, so that the body type can be switched in the GeometryViewer"""
    flexible = {}
    known = {key for options in _bodyOptions.values() for key in options}
    for (i, p) in enumerate(description.parts):
        if p['bodyType'] not in _flexibleTypes:
            continue
        defaults = _bodyOptions[p['bodyType']]
        unknown = [key for key in p['options'] if key not in known]
        if unknown:
            raise ValueError("CreateMultibodyModel: the part '" + p['name'] + "' of body type '" + p['bodyType'] +
                             "' has the unknown options " + ', '.join(unknown) + '; the options are ' +
                             ', '.join(key + '=' + repr(v) for (key, v) in defaults.items()) +
                             ('; density, youngsModulus and poissonsRatio come from the material of the part '
                              '(SetPart(material=...), AddMaterial)' if {'density', 'youngsModulus', 'poissonsRatio'} & set(unknown) else ''))
        if len(p['solids']) != 1:
            raise ValueError("CreateMultibodyModel: the part '" + p['name'] + "' of body type '" + p['bodyType'] +
                             "' has " + str(len(p['solids'])) + ' solids; a flexible body is meshed from one solid')
        flexible[i] = {**defaults, **{key: v for (key, v) in p['options'].items() if key in defaults}}
    return flexible


def CreateMultibodyModel(mbs, geometry, density=None, pairs=None, ground=None, gravity=[0., 0., 0.], colors=None,
                         addEdges=True, showJoints=True, deflection=None, angle=None, description=None):
    """the multibody model of an assembly: the solids tied to each other (coupling 'tie' or 'shared' of the contact
    pairs) and the solids of one part form one rigid body with its exact mass, inertia and graphics; the solids of
    ground are fixed; the pairs with the coupling 'revolute' or 'spherical' become joints, one per two bodies (the
    pairs of a shaft in two bearings give one revolute joint); the pairs with the coupling 'none' connect nothing,
    those with other couplings ('contact', ...) are listed as skipped; the bodies are placed where the parts are, at rest; with a ModelDescription, the materials,
    the ground, the couplings and the colors come from it, and the parts of the body types 'ffrf' and 'fem' become
    flexible bodies, each of one solid, meshed by netgen (FEMmodel.MeshFromGeometry, Tet10 by default) with the
    material of the part (MaterialSolidBasic with its density, Young's modulus and Poisson's ratio):
    - 'ffrf': a reduced body (ObjectFFRFreducedOrder of mbs.CreateFFRFReducedOrderObject) with the Hurty-Craig-Bampton
      modes of its interfaces and nModes eigenmodes (the free-free eigenmodes without interfaces), its frame at the
      first interface, and the stress modes of these modes (FEMmodel.ComputePostProcessingModes), so that the contour
      shows the stresses (StressLocal) as well as the displacements;
    - 'fem': the nonlinear finite elements of the mesh (ObjectSolidFEM of FEM.nonlinear.CreateSolidFEM), its
      interface markers with the best-fit rotation;
    the interfaces of a flexible body are the faces of its joints (the faces of the pairs of one joint together) and
    its named faces with a role of the description: 'RBE2', 'RBE3', 'FlexibleIE', 'load' (RBE3) and 'fixed', fixed to
    the ground (RBE2 and a fixed joint for 'ffrf', the nodes fixed for 'fem'); a joint face takes the type of its role,
    else RBE3; each interface has a MarkerSuperElementRigid; a tied pair ('tie', 'shared') of a flexible part does not
    join it to the other body, it becomes a fixed joint (ObjectJointGeneric) on the interface of its faces; a face
    with a role on a rigid body or the ground gets a MarkerBodyRigid at its center, parallel to the global frame, so
    that loads, drives and sensors find their marker by the name of the face whatever the body type of the part; with
    a description each part is drawn in its color and each face with a color of the description in that color, on a
    flexible body the faces of its mesh on that face (the contour replaces them)

    Args:
        mbs: the MainSystem to which the bodies and joints are added
        geometry: a Geometry with several solids: an assembly from STEP or of Assembly
        density: the density in kg/m^3 of all solids, or a dict {name: density} of the names of solids or parts
            (wildcards * and ?), the first matching; a solid without a match raises an error; not given with a
            description, whose parts have their materials
        pairs: the contact pairs, as ContactPairs gives them, possibly with the coupling changed (by FaceRoles or
            in the script); default geometry.ContactPairs()
        ground: the solids fixed to the ground: a Selection of solids, or a name or a list of names of solids or
            parts (wildcards); None for no fixed solid
        gravity: the gravity vector in m/s^2, applied to each body
        colors: a list of colors [r, g, b, a] used per body in turn; default the colors of exudyn.graphics.colorList;
            the colors of the faces in the geometry (from STEP) and in the description are kept
        addEdges: if True, the edges of the B-rep are drawn as lines
        showJoints: if True, the joints are drawn
        deflection: of the tessellation, see Geometry.Tessellate
        angle: of the tessellation, see Geometry.Tessellate; default 0.15, and 0.5 for more than 2000 faces (as
            GeometryViewer: a large assembly is tessellated faster, with coarser curved faces)
        description: a ModelDescription of the geometry (edited in the GeometryViewer or read from JSON): the
            material and body type of each part (the parts 'ground' fixed, 'ffrf' and 'fem' flexible), the options
            of the flexible parts (ffrf: nModes 8, maxMeshSize None (a tenth of the diagonal of the part), order 2;
            fem: the same, nModes ignored), the names and roles of the faces, the couplings of the pairs and the
            colors of the parts

    Returns:
        dict with 'bodies' (a list of dicts with 'objectNumber', 'name', 'solids' (a Selection), 'mass',
        'bodyType' ('rigid', 'ffrf' or 'fem'), 'markers' (a dict {name: marker}: on a rigid body the MarkerBodyRigid
        of each name of its faces with a role, at the center of these faces; on a flexible body the
        MarkerSuperElementRigid of each interface, the name that of the face, or of the faces of a joint joined by
        '+'); the flexible ones also with 'fem' (the FEMmodel with the mesh and its sets), 'interfaces' (a list of
        dicts with 'name', 'faces' (face ids), 'type', 'nodes' and 'weights' (of the mesh) and 'center') and, for
        'fem', 'nodeNumbers' (the nodes of the mesh in mbs)), 'ground' (the dict of the fixed solids with
        'objectNumber', 'solids' and 'markers' (as of a rigid body), or None), 'joints' (a list of dicts with 'objectNumber',
        'type' ('revolute', 'spherical' or 'fixed'), 'bodies' (indices into 'bodies', -1 for the ground), 'point',
        'axis', 'pairs' (indices into pairs)), 'skipped' (a list of (pair index, reason)), 'solidBodies' (the body
        index of each solid, -1 for the ground) and 'text' (a description of the model, ending with the bodies
        without a joint)

    Example:
        geo = eg.ImportSTEP('pendulum.step')
        pairs = geo.ContactPairs(clearance=2e-4)
        model = eg.CreateMultibodyModel(mbs, geo, density=7850, pairs=pairs, ground='Base*', gravity=[0, 0, -9.81])
        print(model['text'])
        mbs.Assemble()
        #flexible parts by the description: the link a reduced body with 10 modes
        desc = eg.ModelDescription(geo, pairOptions={'clearance': 2e-4})
        desc.SetPart('link', bodyType='ffrf', material='Aluminium', options={'nModes': 10, 'maxMeshSize': 0.004})
        desc.SetFace(geo.Faces(normal=[0, 0, -1], extreme='min z').Expect(1), name='tip', role='load')
        model = eg.CreateMultibodyModel(mbs, geo, description=desc)
        markers = model['bodies'][1]['markers'] #the interface markers of the link, for loads and sensors
        #the marker of a named face with a role, whatever the body type of its part
        mTip = {n: m for b in model['bodies'] for (n, m) in b['markers'].items()}['tip']
    """
    import exudyn.graphics as graphics
    if not isinstance(geometry, Geometry):
        raise TypeError('CreateMultibodyModel: geometry must be a Geometry')
    nSolids = len(geometry._entities['solid'])
    if nSolids == 0:
        raise ValueError('CreateMultibodyModel: the geometry has no solid')
    partOfSolid = None
    flexible = {} #part index -> options
    if description is not None:
        from exudyn.geometry.modelDescription import ModelDescription
        if not isinstance(description, ModelDescription) or description.geometry is not geometry:
            raise ValueError('CreateMultibodyModel: description must be a ModelDescription of the geometry')
        if density is not None or ground is not None:
            raise ValueError('CreateMultibodyModel: the materials and the ground come from the description; do not '
                             'give density or ground')
        flexible = _FlexibleParts(description)
        partOfSolid = description._partOfSolid
        if pairs is None:
            pairs = description.Pairs()
        groundIds = [s for p in description.parts if p['bodyType'] == 'ground' for s in p['solids']]
        ground = Selection(geometry, 'solid', groundIds) if groundIds else None
    elif density is None:
        raise ValueError('CreateMultibodyModel: give density (or a description)')
    if pairs is None:
        pairs = geometry.ContactPairs()
    flexibleSolids = {s for i in flexible for s in description.parts[i]['solids']}
    tol = 1e-6*geometry._diagonal
    if angle is None:
        angle = 0.15 if len(geometry._entities['face']) <= 2000 else 0.5
    tess = {'deflection': deflection, 'angle': angle}
    groundSolids = _GroundSolids(geometry, ground)

    #the coupling of each pair as modeled: a tie of a flexible solid becomes a fixed joint
    def Coupling(p):
        if p['coupling'] in _mergeCouplings and (p['solids'][0] in flexibleSolids or p['solids'][1] in flexibleSolids):
            return 'fixed'
        return p['coupling']

    #the solids of a body: tied pairs, the solids of one part, the ground
    links = [tuple(p['solids']) for p in pairs if Coupling(p) in _mergeCouplings]
    for part in (geometry._parts if description is None else description.parts):
        links += [(part['solids'][0], s) for s in part['solids'][1:]]
    gs = sorted(groundSolids)
    links += [(gs[0], s) for s in gs[1:]]
    groups = _Groups(nSolids, links)

    #the density of each solid
    def Density(s):
        if description is not None:
            return description.PartDensity(int(partOfSolid[s]))
        if not isinstance(density, dict):
            return float(density)
        names = [geometry._table['solid']['name'][s], geometry._SolidName(s)]
        names += [n for p in geometry._parts if s in p['solids'] for n in (p['name'], p['instance'])]
        for (pattern, value) in density.items():
            if any(n and fnmatch.fnmatchcase(n, pattern) for n in names):
                return float(value)
        raise ValueError("CreateMultibodyModel: no density for the solid '" + str(geometry._SolidName(s)) + "'")

    #the body of each solid: -1 for the ground; the groups of the bodies in order
    solidBodies = [-1]*nSolids
    bodyGroups, groundGroup = [], None
    for group in groups:
        if groundSolids & set(group):
            groundSolids |= set(group) #a moving solid tied to a fixed one is fixed as well
            groundGroup = group
            continue
        for s in group:
            solidBodies[s] = len(bodyGroups)
        bodyGroups.append(group)
    if groundGroup is not None and groundSolids & flexibleSolids:
        raise ValueError('CreateMultibodyModel: a flexible part is fixed to the ground')

    #the joints: per two bodies one
    skipped = []
    jointPairs = {}
    for (k, p) in enumerate(pairs):
        (a, b) = (solidBodies[p['solids'][0]], solidBodies[p['solids'][1]])
        coupling = Coupling(p)
        if coupling in _mergeCouplings or coupling == 'none':
            continue
        if a == b:
            skipped.append((k, 'both solids in one body'))
        elif coupling not in _jointCouplings + ('fixed',):
            skipped.append((k, "coupling '" + str(coupling) + "' is not modeled"))
        elif p['point'] is None or (coupling == 'revolute' and p['axis'] is None):
            skipped.append((k, "coupling '" + coupling + "' without " + ('point' if p['point'] is None else 'axis')))
        else:
            jointPairs.setdefault((min(a, b), max(a, b)), []).append(k)
    joints = []
    t = geometry._table['face']
    for ((a, b), ks) in sorted(jointPairs.items()):
        left = [dict(pairs[k], coupling=Coupling(pairs[k])) for k in ks]
        copies = list(left)
        while left:
            (jointType, point, axis, used, left) = _Joint(left, tol)
            usedIds = [k for (k, c) in zip(ks, copies) if any(c is u for u in used)]
            if joints and any(j['bodies'] == [a, b] for j in joints):
                skipped += [(k, 'a second joint between the same bodies') for k in usedIds]
                continue
            point = np.where(np.abs(point) > 1e-12*geometry._diagonal, point, 0.) #the round-off of the mean
            joints.append({'objectNumber': None, 'type': jointType, 'bodies': [a, b], 'point': point, 'axis': axis,
                           'pairs': usedIds})

    #the interfaces of the flexible bodies: the faces of their joints and the faces with a role
    interfaces = {} #body index -> list of dicts with 'name', 'faces', 'type', 'fixed', 'joint'
    faceSolids = geometry._FaceSolids()
    for (j, joint) in enumerate(joints):
        for i in joint['bodies']:
            if i < 0 or bodyGroups[i][0] not in flexibleSolids:
                continue
            own = [(f, g) for k in joint['pairs'] for (f, g) in (pairs[k]['faces'], pairs[k]['faces'][::-1])
                   if bodyGroups[i][0] in faceSolids[f]] #the face of the body and the face it touches
            interfaces.setdefault(i, []).append({'faces': sorted({f for (f, g) in own}), 'joint': j, 'fixed': False,
                                                 'touching': own, 'gap': max(abs(pairs[k]['gap']) for k in joint['pairs'])})
    if description is not None:
        roleFaces = {}
        for (f, entry) in sorted(description.faces.items()):
            role = entry.get('role', '')
            solids = [s for s in faceSolids[f] if s in flexibleSolids]
            if role and solids:
                roleFaces.setdefault((solidBodies[solids[0]], description.FaceName(f), role), []).append(f)
        for ((i, name, role), faces) in roleFaces.items():
            if not any(set(faces) <= set(x['faces']) for x in interfaces.get(i, [])):
                interfaces.setdefault(i, []).append({'faces': faces, 'joint': None, 'fixed': role == 'fixed'})
    for (i, items) in interfaces.items():
        for x in items:
            roles = [description.faces.get(f, {}).get('role', '') for f in x['faces']]
            x['type'] = 'RBE2' if x['fixed'] else next((r for r in roles if r in _interfaceRoles), 'RBE3')
            (base, k) = ('+'.join(description.FaceName(f) for f in x['faces']), 1)
            x['name'] = base
            while any(y is not x and y.get('name') == x['name'] for y in items):
                k += 1
                x['name'] = base + '-' + str(k) #a face in two joints, e.g. a shaft in a bearing and a hub

    #the bodies and the ground; with a description each part drawn in its color
    colorList = list(colors) if colors is not None else list(graphics.colorList)
    partColors = description is not None and colors is None
    faceColors = _FaceColors(description)
    def Graphics(group, color, shift):
        if not partColors:
            return [graphics.Move(geometry.GraphicsData(color=color, faceColors=faceColors, faces=geometry.Faces(
                ofSolids=Selection(geometry, 'solid', group)), addEdges=addEdges, **tess), shift, np.eye(3))]
        byPart = {}
        for s in group:
            byPart.setdefault(int(partOfSolid[s]), []).append(s)
        return [graphics.Move(geometry.GraphicsData(color=list(description.parts[i]['color'][:3]) + [1.],
                                                    faceColors=faceColors, faces=geometry.Faces(ofSolids=Selection(geometry, 'solid', solids)),
                                                    addEdges=addEdges, **tess), shift, np.eye(3))
                for (i, solids) in sorted(byPart.items())]
    bodies, groundDict, usedNames = [], None, set()
    for group in groups:
        sel = Selection(geometry, 'solid', group)
        if group is groundGroup:
            oGround = mbs.CreateGround(name='ground', graphicsDataList=Graphics(group, [0.6, 0.6, 0.6, 1.], np.zeros(3)))
            groundDict = {'objectNumber': oGround, 'solids': sel,
                          'markers': _RoleMarkers(mbs, geometry, description, group, oGround, np.zeros(3), 'ground')}
            continue
        name = _BodyName(geometry, group, usedNames, description)
        color = colorList[len(bodies) % len(colorList)]
        if partColors:
            color = list(description.parts[partOfSolid[group[0]]]['color'][:3]) + [1.]
        if group[0] in flexibleSolids:
            iPart = partOfSolid[group[0]]
            bodies.append(_FlexibleBody(mbs, geometry, description, iPart, flexible[iPart], name, sel,
                                        interfaces.get(len(bodies), []), color, gravity, faceColors))
            continue
        densities = {Density(s) for s in group}
        if len(densities) == 1:
            rho = densities.pop()
            d = geometry.RigidBodyParameters(rho, color=color, faceColors=faceColors, addEdges=addEdges, solids=sel, **tess)
        else:
            d = _MixedBody(geometry, group, Density, color, faceColors, addEdges, tess)
        if partColors:
            d['graphicsDataList'] = Graphics(group, color, -np.array(d['referencePosition'], dtype=float))
        oBody = mbs.CreateRigidBody(name=name, **d, gravity=gravity)
        referencePosition = np.array(d['referencePosition'], dtype=float)
        bodies.append({'objectNumber': oBody, 'name': name, 'solids': sel, 'mass': d['inertia'].mass,
                       'bodyType': 'rigid', 'referencePosition': referencePosition,
                       'markers': _RoleMarkers(mbs, geometry, description, group, oBody, referencePosition, name)})

    #the joint objects
    groundForJoints = [None if groundDict is None else groundDict['objectNumber']]
    def Ground():
        if groundForJoints[0] is None:
            groundForJoints[0] = mbs.CreateGround(name='ground')
        return groundForJoints[0]
    for (j, joint) in enumerate(joints):
        (a, b) = joint['bodies']
        (point, axis, jointType) = (joint['point'], joint['axis'], joint['type'])
        usedIds = joint['pairs']
        r = min(float(t['radius'][f]) for k in usedIds for f in pairs[k]['faces'])
        if not np.isfinite(r):
            r = 0.01*geometry._diagonal #the joint size of a pair of planes
        if all(i < 0 or bodies[i]['bodyType'] == 'rigid' for i in (a, b)):
            items = [Ground() if i < 0 else bodies[i]['objectNumber'] for i in (a, b)]
            if jointType == 'revolute':
                joint['objectNumber'] = mbs.CreateRevoluteJoint(itemNumbers=items, position=list(point), axis=list(axis),
                                                                useGlobalFrame=True, show=showJoints, axisRadius=0.5*r,
                                                                axisLength=3*r)
            else:
                joint['objectNumber'] = mbs.CreateSphericalJoint(itemNumbers=items, position=list(point),
                                                                 useGlobalFrame=True, show=showJoints, jointRadius=0.5*r)
            continue
        markers = [_JointMarker(mbs, None if i < 0 else bodies[i], j, Ground, point, axis) for i in (a, b)]
        joint['markers'] = markers
        joint['objectNumber'] = _AddJoint(mbs, jointType, markers, showJoints, r)
    for (i, body) in enumerate(bodies):
        for x in body.get('fixedInterfaces', []):
            #a face with the role 'fixed' of a reduced body: its interface fixed to the ground
            m0 = _RigidMarker(mbs, Ground(), x['center'], np.eye(3))
            mbs.AddObject(_JointItem('fixed', [m0, body['markers'][x['name']]], showJoints, 0.01*geometry._diagonal))
        body.pop('fixedInterfaces', None)
        body.pop('rotationMode', None)

    #the text
    def BodyText(i):
        return 'ground' if i < 0 else "'" + bodies[i]['name'] + "'"
    lines = ['multibody model of ' + (repr(geometry.name) if geometry.name else 'the geometry') + ': ' +
             str(len(bodies)) + ' bodies, ' + str(len(joints)) + ' joints' +
             (', ' + str(len(groundDict['solids'])) + ' solids fixed' if groundDict else ', no ground')]
    for (i, body) in enumerate(bodies):
        n = len(body['solids'])
        kind = ''
        if body['bodyType'] != 'rigid':
            fem = body['fem']
            kind = (' (' + body['bodyType'] + ': ' + str(fem.NumberOfNodes()) + ' nodes' +
                    (', ' + str(fem.modeBasis['matrix'].shape[1]) + ' modes' if body['bodyType'] == 'ffrf' else '') +
                    ('; interfaces ' + ', '.join(body['markers']) if body['markers'] else '') + ')')
        lines.append('body ' + str(i) + " '" + body['name'] + "'" + kind + ': ' + str(n) + (' solid' if n == 1 else ' solids') +
                     ', mass ' + _Fmt(body['mass']) + ' kg')
    for j in joints:
        lines.append(j['type'] + ' joint ' + BodyText(j['bodies'][0]) + ' - ' + BodyText(j['bodies'][1]) + ' at ' +
                     _Fmt(j['point']) + ('' if j['axis'] is None else ', axis ' + _Fmt(j['axis'])) + '; pairs ' +
                     ', '.join(str(k) for k in j['pairs']))
    for (k, reason) in skipped:
        lines.append('pair ' + str(k) + ' skipped: ' + reason)
    jointBodies = {i for j in joints for i in j['bodies']}
    fixedBodies = {i for (i, items) in interfaces.items() if any(x['fixed'] for x in items)}
    free = [i for i in range(len(bodies)) if i not in jointBodies and i not in fixedBodies]
    if free:
        lines.append('without a joint, moving freely: ' + ', '.join(BodyText(i) for i in free))
    for body in bodies:
        body.pop('referencePosition', None)
    return {'bodies': bodies, 'ground': groundDict, 'joints': joints, 'skipped': skipped,
            'solidBodies': solidBodies, 'text': '\n'.join(lines)}


def _RoleMarkers(mbs, geometry, description, group, objectNumber, referencePosition, bodyName):
    """the markers of the faces with a role of a rigid body or the ground: a MarkerBodyRigid at the center of the
    faces of one name (their mean weighted by the areas), parallel to the global frame, by the name of the face"""
    if description is None:
        return {}
    import exudyn as exu
    import exudyn.itemInterface as eii
    t = geometry._table['face']
    faceSolids = geometry._FaceSolids()
    inGroup = set(group)
    byName = {}
    for (f, entry) in sorted(description.faces.items()):
        if entry.get('role', '') and inGroup & set(faceSolids[f]):
            byName.setdefault(description.FaceName(f), []).append(f)
    markers = {}
    for (name, faces) in byName.items():
        areas = np.array([float(t['size'][f]) for f in faces])
        center = areas @ np.array([t['center'][f] for f in faces], dtype=float)/np.sum(areas)
        markers[name] = mbs.AddMarker(eii.MarkerBodyRigid(name=bodyName + ':' + name, bodyNumber=objectNumber,
                                                          localHT=exu.HT(rotation=np.eye(3), translation=list(center - referencePosition))))
    return markers

def _MixedBody(geometry, group, Density, color, faceColors, addEdges, tess):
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
    gData = graphics.Move(geometry.GraphicsData(color=color, faceColors=faceColors, faces=geometry.Faces(ofSolids=sel),
                                                addEdges=addEdges, **tess), -com, np.eye(3))
    return {'referencePosition': com.tolist(), 'inertia': bodyInertia, 'graphicsDataList': [gData]}


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#the flexible bodies and their joints
def _FlexibleBody(mbs, geometry, description, iPart, options, name, sel, interfaces, color, gravity, faceColors):
    """the body of a part of the body type 'ffrf' or 'fem': its mesh, its interfaces (node sets and markers) and its
    object; returns the dict of the body in the result of CreateMultibodyModel"""
    import exudyn as exu
    import exudyn.itemInterface as eii
    from exudyn.FEM import FEMmodel
    part = description.parts[iPart]
    bodyType = part['bodyType']
    where = "CreateMultibodyModel: the part '" + part['name'] + "' (" + bodyType + ')'
    material = description.MaterialItem(part['material'])
    faceNames = {f: description.FaceName(f) for x in interfaces for f in x['faces']}
    partFaces = set(geometry.Faces(ofSolids=sel).Ids())
    faceNames.update({f: description.FaceName(f) for f in description.faces if f in partFaces})
    fem = FEMmodel()
    fem.MeshFromGeometry(geometry, solids=sel, maxMeshSize=options['maxMeshSize'], order=int(options['order']), faceNames=faceNames)
    positions = fem.GetNodePositionsAsArray()
    for x in interfaces:
        if x['joint'] is None:
            nodes = np.unique(np.concatenate([fem.GetNodeSet(faceNames[f]) for f in x['faces']]))
        else: #the nodes of the faces where they touch the other body: inside the box of the face touched
            margin = x['gap'] + 1e-6*geometry._diagonal
            selected = []
            for (f, g) in x['touching']:
                faceNodes = fem.GetNodeSet(faceNames[f])
                (lower, upper) = geometry._table['face']['box'][g]
                inside = np.all((positions[faceNodes] >= lower - margin) & (positions[faceNodes] <= upper + margin), axis=1)
                selected.append(faceNodes[inside])
            nodes = np.unique(np.concatenate(selected))
        if len(nodes) < 3:
            raise ValueError(where + ": the interface '" + x['name'] + "' has fewer than 3 nodes; make the mesh finer (maxMeshSize)")
        x['nodes'] = nodes
        x['weights'] = fem.GetNodeWeightsFromSurfaceAreas(nodes)
        x['center'] = x['weights'] @ positions[nodes]
    mass = geometry.MassProperties(description.PartDensity(iPart), solids=sel).mass
    body = {'objectNumber': None, 'name': name, 'solids': sel, 'mass': mass, 'bodyType': bodyType, 'fem': fem,
            'markers': {}, 'interfaces': interfaces}
    if bodyType == 'ffrf':
        fem.ComputeMassAndStiffnessMatrices(material)
        nModes = int(options['nModes'])
        if interfaces:
            fem.ComputeHurtyCraigBamptonModes(interfaces=[dict(fem.GetInterface(x['nodes'], x['weights']), type=x['type'])
                                                          for x in interfaces], nEigenModes=nModes)
        else:
            fem.ComputeEigenmodes(nModes, excludeRigidBodyModes=6)
        fem.ComputePostProcessingModes(material) #the stress modes, for the contour StressLocal
        d = mbs.CreateFFRFReducedOrderObject(name=name, femInterface=fem, gravity=list(gravity), color=list(color))
        body['objectNumber'] = d['FFRFReducedOrderObjectDict']['oFFRFreducedOrder']
        rotationMode = exu.MarkerRotationMode.Alternative
    else:
        from exudyn.FEM.nonlinear import CreateSolidFEM
        fem.SetMaterial(material)
        [oMesh, nodeNumbers] = CreateSolidFEM(mbs, fem, color=list(color))
        body['objectNumber'] = oMesh
        body['nodeNumbers'] = nodeNumbers
        if np.any(np.array(gravity, dtype=float) != 0.):
            mbs.AddLoad(eii.LoadMassProportional(markerNumber=mbs.AddMarker(eii.MarkerBodyMass(bodyNumber=oMesh)),
                                                 loadVector=list(gravity)))
        rotationMode = exu.MarkerRotationMode.BestFit
    _SetMeshFaceColors(mbs, body['objectNumber'], fem, {faceNames[f]: c for (f, c) in faceColors.items() if f in partFaces},
                       color)
    body['rotationMode'] = rotationMode
    fixedInterfaces = []
    for x in interfaces:
        if x['joint'] is not None:
            continue #the marker of a joint is made with the joint, at its point and with its axes
        if x['fixed'] and bodyType == 'fem':
            _FixNodes(mbs, [body['nodeNumbers'][n] for n in x['nodes']])
            continue
        body['markers'][x['name']] = mbs.AddMarker(eii.MarkerSuperElementRigid(
            name=name + ':' + x['name'], bodyNumber=body['objectNumber'], meshNodeNumbers=[int(n) for n in x['nodes']],
            weightingFactors=list(x['weights']), rotationMode=rotationMode))
        if x['fixed']:
            fixedInterfaces.append(x)
    body['fixedInterfaces'] = fixedInterfaces
    return body

def _FaceColors(description):
    """the colors of the faces set in the description, {face id: [r, g, b, 1]}"""
    if description is None:
        return {}
    return {f: list(e['color'][:3]) + [1.] for (f, e) in description.faces.items() if 'color' in e}

def _SetMeshFaceColors(mbs, objectNumber, fem, colors, color):
    """the faces of the triangleMesh of a flexible body on the faces of the geometry with a color drawn in it: the
    faceColors of the object, the color of the body for the other faces; colors is {name of the face in fem: color}"""
    if not colors:
        return
    from exudyn.FEM.mesh import _solidElementFaces, _FaceCorners
    byType = fem.GetSolidElementsByType()
    elementNodes = {}
    for (elementType, (numbers, elements)) in byType.items():
        for (number, row) in zip(numbers, elements):
            elementNodes[int(number)] = (elementType, row)
    colorOfFace = {} #the sorted corner nodes of an element face -> color
    for entry in fem.surfaceSets:
        if entry['Name'] in colors:
            for (element, face) in np.asarray(entry['Faces'], dtype=int).reshape(-1, 2):
                (elementType, row) = elementNodes[int(element)]
                corners = row[_FaceCorners(_solidElementFaces[elementType][face])]
                colorOfFace[tuple(sorted(int(n) for n in corners))] = colors[entry['Name']]
    triangleMesh = np.array(mbs.GetObjectParameter(objectNumber, 'VtriangleMesh'), dtype=int)
    rows = [colorOfFace.get(tuple(sorted(int(n) for n in row[:3])), list(color)) for row in triangleMesh]
    mbs.SetObjectParameter(objectNumber, 'VfaceColors', np.array(rows, dtype=float).reshape(-1, 4))

def _FixNodes(mbs, nodeNumbers):
    """the coordinates of the nodes fixed to a ground node"""
    import exudyn.itemInterface as eii
    nGround = mbs.AddNode(eii.NodePointGround())
    mGround = mbs.AddMarker(eii.MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0))
    for n in nodeNumbers:
        for c in range(3):
            mbs.AddObject(eii.CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(
                eii.MarkerNodeCoordinate(nodeNumber=n, coordinate=c))]))

def _JointAxes(axis):
    """the rotation of the joint frame: the axis as its z axis (as in CreateRevoluteJoint), the identity without axis"""
    if axis is None:
        return np.eye(3)
    from exudyn.rigidBodyUtilities import ComputeOrthonormalBasis
    B = ComputeOrthonormalBasis(np.array(axis, dtype=float))
    return np.column_stack([-B[:, 2], B[:, 1], B[:, 0]])

def _RigidMarker(mbs, objectNumber, localPosition, rotation):
    """a MarkerBodyRigid of a rigid body or the ground"""
    import exudyn as exu
    import exudyn.itemInterface as eii
    return mbs.AddMarker(eii.MarkerBodyRigid(bodyNumber=objectNumber, localHT=exu.HT(rotation=rotation,
                                                                                     translation=list(localPosition))))

def _JointMarker(mbs, body, jointIndex, Ground, point, axis):
    """the marker of a joint at the point with the joint axes: on the ground (body None), on a rigid body, or on the
    interface of a flexible body"""
    import exudyn as exu
    import exudyn.itemInterface as eii
    A = _JointAxes(axis)
    if body is None:
        return _RigidMarker(mbs, Ground(), point, A)
    if body['bodyType'] == 'rigid':
        return _RigidMarker(mbs, body['objectNumber'], np.array(point) - body['referencePosition'], A)
    x = next(x for x in body['interfaces'] if x['joint'] == jointIndex)
    marker = mbs.AddMarker(eii.MarkerSuperElementRigid(
        name=body['name'] + ':' + x['name'], bodyNumber=body['objectNumber'], meshNodeNumbers=[int(n) for n in x['nodes']],
        weightingFactors=list(x['weights']), rotationMode=body['rotationMode'],
        localHT=exu.HT(rotation=A, translation=list(np.array(point) - x['center']))))
    body['markers'][x['name']] = marker
    return marker

def _JointItem(jointType, markers, show, r):
    """the joint object of two rigid markers at the same point with the joint axes"""
    import exudyn.itemInterface as eii
    if jointType == 'revolute':
        return eii.ObjectJointRevoluteZ(markerNumbers=markers, visualization=eii.VRevoluteJointZ(
            show=show, axisRadius=0.5*r, axisLength=3*r))
    if jointType == 'spherical':
        return eii.ObjectJointSpherical(markerNumbers=markers, visualization=eii.VSphericalJoint(show=show, jointRadius=0.5*r))
    return eii.ObjectJointGeneric(markerNumbers=markers, constrainedAxes=[1]*6, visualization=eii.VGenericJoint(
        show=show, axesRadius=0.5*r, axesLength=3*r))

def _AddJoint(mbs, jointType, markers, show, r):
    return mbs.AddObject(_JointItem(jointType, markers, show, r))
