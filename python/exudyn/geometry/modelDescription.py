#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The model description of an assembly: its parts with body type, density, color and visibility, the named
#           faces with their roles, and the couplings of the contact pairs by part pair; a dict that is printed, saved
#           as a JSON file beside the script and read again, with queries instead of ids, so that it stays valid for
#           a changed CAD file; edited in the GeometryViewer and built by CreateMultibodyModel.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import copy
import json
import numpy as np

from exudyn.geometry.geometryCore import Geometry, Selection, _pairCouplings, _UnionFind

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'namedColors', 'partColors', 'bodyTypes', 'faceRoles', 'ColorName', 'ColorValue',
    'ModelDescription',
    ]

#the named colors of the parts, given to the parts in turn and chosen in the GeometryViewer
namedColors = {'steel blue': [0.55, 0.65, 0.80], 'orange': [0.85, 0.60, 0.40], 'green': [0.55, 0.78, 0.55],
               'violet': [0.80, 0.55, 0.75], 'yellow': [0.85, 0.80, 0.45], 'cyan': [0.50, 0.75, 0.80],
               'rose': [0.75, 0.50, 0.50], 'grey': [0.65, 0.65, 0.65], 'blue': [0.25, 0.40, 0.85],
               'red': [0.90, 0.25, 0.25], 'dark green': [0.20, 0.55, 0.25], 'purple': [0.55, 0.30, 0.70],
               'gold': [0.90, 0.70, 0.15], 'teal': [0.10, 0.60, 0.60], 'brown': [0.55, 0.35, 0.20],
               'pink': [0.95, 0.60, 0.75], 'olive': [0.55, 0.55, 0.20], 'navy': [0.15, 0.20, 0.50],
               'lime': [0.65, 0.90, 0.30], 'salmon': [0.95, 0.55, 0.45], 'sky': [0.55, 0.80, 0.95],
               'lavender': [0.75, 0.70, 0.95], 'sand': [0.85, 0.75, 0.60], 'dark grey': [0.35, 0.35, 0.35],
               'white': [0.95, 0.95, 0.95], 'black': [0.10, 0.10, 0.10]}
partColors = list(namedColors.values())[:-2] #the parts in turn: not white and black

#the body types of a part: 'rigid' a rigid body, 'ground' fixed, 'ffrf' a reduced flexible body, 'fem' a body of
#nonlinear finite elements
bodyTypes = ['rigid', 'ground', 'ffrf', 'fem']

#the roles of a face (the couplings of a pair: _pairCouplings)
faceRoles = ['', 'RBE2', 'RBE3', 'FlexibleIE', 'fixed', 'load']

_formatName = 'exudyn.geometry.ModelDescription 1'


def ColorName(color):
    """the name of a color [r, g, b(, a)] if it is one of namedColors, otherwise the list [r, g, b]"""
    rgb = [round(float(c), 4) for c in color[:3]]
    for (name, c) in namedColors.items():
        if np.allclose(rgb, c, atol=1e-3):
            return name
    return rgb


def ColorValue(color):
    """[r, g, b] of a color name or a list"""
    if isinstance(color, str):
        if color not in namedColors:
            raise ValueError("ModelDescription: unknown color '" + color + "'; the named colors are " +
                             ', '.join(namedColors))
        return list(namedColors[color])
    return [float(c) for c in color[:3]]


class ModelDescription:
    """the description of the multibody model of an assembly: per part (a part of the STEP structure, or a solid) its
    body type ('rigid', 'ground', 'ffrf', 'fem'), density, color, transparency and visibility; the named faces with
    their FEM roles; the couplings of the contact pairs, set per pair of parts or per pair of faces; the options of
    the view; it is edited in the GeometryViewer or in a script, printed, saved as JSON beside the script and read
    again (the parts and faces are stored as queries, the pairs by the couplings that differ from the suggestion), and
    CreateMultibodyModel builds the model from it

    Args:
        geometry: the Geometry of the assembly
        parts: 'parts' (a part per part of the STEP structure, the solids outside of parts each as a part) or
            'solids' (a part per solid)
        pairs: the contact pairs of geometry.ContactPairs; default: computed with pairOptions
        pairOptions: the arguments of ContactPairs (tolerance, clearance, couplings), stored so that a description
            read again finds the same pairs
        density: the density in kg/m^3 of the parts
        variable: the name of the geometry in the script lines

    Example:
        geo = eg.ImportSTEP('engine.step')
        desc = eg.ModelDescription(geo, pairOptions={'clearance': 0.0002, 'couplings': 'machine'})
        desc.SetPart('Block*', bodyType='ground')
        desc.Save('engine.json')
        model = eg.CreateMultibodyModel(mbs, geo, description=desc, gravity=[0, 0, -9.81])
    """

    def __init__(self, geometry, parts='parts', pairs=None, pairOptions=None, density=7850., variable='geo'):
        if not isinstance(geometry, Geometry):
            raise TypeError('ModelDescription: geometry must be a Geometry')
        if parts not in ('parts', 'solids'):
            raise ValueError("ModelDescription: parts must be 'parts' or 'solids'; got '" + str(parts) + "'")
        if len(geometry.Solids()) == 0:
            raise ValueError('ModelDescription: the geometry has no solid')
        self.geometry = geometry
        self.partsMode = parts
        self.variable = variable
        self.pairOptions = dict(pairOptions or {})
        self.pairs = list(pairs) if pairs is not None else geometry.ContactPairs(**self.pairOptions)
        self.couplings = [p['coupling'] for p in self.pairs] #the coupling of each pair as used
        self.faces = {} #face id -> {'name': ..., 'role': ..., and optional 'color', 'show', 'transparent'}
        self.view = {'explode': 0., 'explodeBy': 'part', 'transparency': 0.3, 'edges': True, 'names': True}
        self.parts = []
        g = geometry
        nSolids = len(g.Solids())
        used = set()
        def Unique(name):
            (base, k) = (name, 1)
            while name in used:
                k += 1
                name = base + '-' + str(k)
            used.add(name)
            return name
        inParts = set()
        if parts == 'parts':
            for p in g.Parts():
                ids = p['solids'].Ids()
                if ids:
                    inParts.update(ids)
                    self._AddPart(Unique(p['instance'] or p['name']), ids, {'part': p['instance'], 'path': p['path']},
                                  density)
        for s in range(nSolids):
            if s not in inParts:
                name = g._SolidName(s) or 'solid' + str(s)
                self._AddPart(Unique(name), [s], None, density)
        self._partOfSolid = np.zeros(nSolids, dtype=int)
        for (i, p) in enumerate(self.parts):
            self._partOfSolid[p['solids']] = i

    def _AddPart(self, name, solids, select, density):
        self.parts.append({'name': name, 'solids': list(solids), 'select': select, 'bodyType': 'rigid',
                           'density': float(density), 'color': list(partColors[len(self.parts) % len(partColors)]),
                           'transparent': True, 'show': True, 'options': {}})

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the parts
    def PartIndex(self, part):
        """the index of a part given by its index or its name"""
        if isinstance(part, (int, np.integer)):
            if not 0 <= int(part) < len(self.parts):
                raise ValueError('ModelDescription: part index ' + str(part) + ' out of range')
            return int(part)
        for (i, p) in enumerate(self.parts):
            if p['name'] == part:
                return i
        raise ValueError("ModelDescription: no part named '" + str(part) + "'")

    def PartsOf(self, pattern):
        """the indices of the parts whose names match the pattern (wildcards * and ?)"""
        import fnmatch
        return [i for (i, p) in enumerate(self.parts) if fnmatch.fnmatchcase(p['name'], str(pattern))]

    def PartOfSolid(self, solid):
        """the index of the part of a solid id"""
        return int(self._partOfSolid[int(solid)])

    def PartOfFace(self, face):
        """the index of the part of a face id (of its first solid)"""
        solids = self.geometry._FaceSolids()[int(face)]
        return self.PartOfSolid(solids[0]) if solids else -1

    def SetPart(self, part, bodyType=None, density=None, color=None, transparent=None, show=None, options=None):
        """set the values of the parts given by an index, a name or a name pattern (wildcards); None keeps a value

        Args:
            part: an index, a name or a pattern of names
            bodyType: 'rigid', 'ground', 'ffrf' (a reduced flexible body) or 'fem' (nonlinear finite elements)
            density: in kg/m^3
            color: a name of namedColors or [r, g, b]
            transparent: True (the default) draws the part transparent in the viewer
            show: False hides it in the viewer
            options: a dict of the options of the flexible body types, read by CreateMultibodyModel: for 'ffrf'
                nModes (the number of eigenmodes beside the static modes of the interfaces, default 8), maxMeshSize (the
                mesh size in meters, default a tenth of the diagonal of the part), order (1: Tet4, 2: Tet10, the
                default), youngsModulus (default 2.1e11) and poissonsRatio (default 0.3); for 'fem' the same, nModes
                ignored, so that the options stay when the body type is switched
        """
        if isinstance(part, str) and any(c in part for c in '*?['):
            indices = self.PartsOf(part)
            if not indices:
                raise ValueError("ModelDescription.SetPart: no part matches '" + part + "'")
        else:
            indices = [self.PartIndex(part)]
        if bodyType is not None and bodyType not in bodyTypes:
            raise ValueError('ModelDescription.SetPart: bodyType must be one of ' + ', '.join(bodyTypes))
        for i in indices:
            p = self.parts[i]
            if bodyType is not None:
                p['bodyType'] = bodyType
            if density is not None:
                if not float(density) > 0:
                    raise ValueError('ModelDescription.SetPart: density must be > 0')
                p['density'] = float(density)
            if color is not None:
                p['color'] = ColorValue(color)
            if transparent is not None:
                p['transparent'] = bool(transparent)
            if show is not None:
                p['show'] = bool(show)
            if options is not None:
                p['options'] = dict(options)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the faces
    def SetFace(self, face, name=None, role=None, color=None, transparent=None, show=None):
        """name a face, give it a role or set how it is drawn; None keeps a value

        Args:
            face: a face id or a Selection of one face
            name: the name of the face in the script and in the FEM model (node and surface sets)
            role: '' (none), 'RBE2', 'RBE3', 'FlexibleIE' (an interface of a reduced body), 'fixed' or 'load'
            color: a name of namedColors or [r, g, b]; '' removes it (the color of the part)
            transparent, show: of the face, over those of its part; '' removes it
        """
        if isinstance(face, Selection):
            if face.geometry is not self.geometry or face.kind != 'face' or len(face) != 1:
                raise ValueError('ModelDescription.SetFace: face must be a Selection of one face of the geometry')
            face = face.Ids()[0]
        i = int(face)
        if not 0 <= i < len(self.geometry.Faces()):
            raise ValueError('ModelDescription.SetFace: face id ' + str(i) + ' out of range')
        if role is not None and role not in faceRoles:
            raise ValueError('ModelDescription.SetFace: role must be one of ' + ', '.join(repr(r) for r in faceRoles))
        e = self.faces.setdefault(i, {'name': None, 'role': ''})
        if name is not None:
            if not isinstance(name, str) or not name:
                raise ValueError('ModelDescription.SetFace: name must be a non-empty string')
            e['name'] = name
        if role is not None:
            e['role'] = role
        for (key, value) in (('color', color), ('transparent', transparent), ('show', show)):
            if value is None:
                continue
            if value == '':
                e.pop(key, None)
            else:
                e[key] = ColorValue(value) if key == 'color' else bool(value)

    def FaceName(self, face):
        """the name of a face: the one set, the one from CAD, or the name of its solid with the id"""
        i = int(face)
        g = self.geometry
        name = self.faces.get(i, {}).get('name') or g._table['face']['name'][i]
        if name:
            return name
        solids = g._FaceSolids()[i]
        solidName = g._SolidName(solids[0]) if solids else None
        return ''.join(c if c.isalnum() else '_' for c in (solidName or 'face')) + '_' + str(i)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the pairs
    def PartPairs(self):
        """the contact pairs grouped by the two parts: a dict (part index a, part index b), a < b, -> list of pair
        indices; pairs within one part are under (a, a)"""
        groups = {}
        for (k, p) in enumerate(self.pairs):
            (a, b) = sorted((self.PartOfSolid(p['solids'][0]), self.PartOfSolid(p['solids'][1])))
            groups.setdefault((a, b), []).append(k)
        return groups

    def SetCoupling(self, coupling, pair=None, parts=None):
        """set the coupling of one contact pair (its index) or of all pairs between two parts (names or indices)

        Args:
            coupling: 'tie', 'revolute', 'cylindrical', 'spherical', 'planar', 'contact' (not modeled), 'interface',
                'shared', 'none' (the parts are not connected at the pair), or None for the suggestion of ContactPairs
            pair: the index of a pair in pairs
            parts: [part1, part2] by name or index
        """
        if coupling is not None and coupling not in _pairCouplings:
            raise ValueError('ModelDescription.SetCoupling: coupling must be one of ' + ', '.join(_pairCouplings))
        if (pair is None) == (parts is None):
            raise ValueError('ModelDescription.SetCoupling: give either pair or parts')
        if pair is not None:
            ks = [int(pair)]
        else:
            key = tuple(sorted(self.PartIndex(x) for x in parts))
            ks = self.PartPairs().get(key, [])
            if not ks:
                raise ValueError('ModelDescription.SetCoupling: the parts ' + str(parts) + ' have no contact pair')
        for k in ks:
            self.couplings[k] = self.pairs[k]['coupling'] if coupling is None else coupling

    def PairOf(self, face1, face2):
        """the index of the contact pair of two faces (ids or Selections of one face)"""
        ids = sorted(f.Ids()[0] if isinstance(f, Selection) else int(f) for f in (face1, face2))
        for (k, p) in enumerate(self.pairs):
            if sorted(p['faces']) == ids:
                return k
        raise ValueError('ModelDescription.PairOf: the faces ' + str(ids) + ' are not a contact pair')

    def Pairs(self):
        """the contact pairs with the couplings as set, for CreateMultibodyModel"""
        result = copy.deepcopy(self.pairs)
        for (p, c) in zip(result, self.couplings):
            p['coupling'] = c
        return result

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the bodies
    def BodyGroups(self):
        """the bodies the model would have, without building it: (list of lists of part indices of the moving
        bodies, list of part indices fixed to the ground); parts tied by a coupling 'tie' or 'shared' form one body,
        a part tied to a ground part is fixed; a flexible part (ffrf, fem) is a body of its own, its ties are fixed
        joints"""
        n = len(self.parts)
        uf = _UnionFind(n)
        for (p, c) in zip(self.pairs, self.couplings):
            (a, b) = (self.PartOfSolid(p['solids'][0]), self.PartOfSolid(p['solids'][1]))
            if c in ('tie', 'shared') and not self._Flexible(a) and not self._Flexible(b):
                uf.Union(a, b)
        groundParts = [i for (i, p) in enumerate(self.parts) if p['bodyType'] == 'ground']
        for i in groundParts[1:]:
            uf.Union(groundParts[0], i)
        groups = uf.Groups()
        fixed = []
        bodies = []
        for grp in groups:
            if groundParts and uf.Root(grp[0]) == uf.Root(groundParts[0]):
                fixed = list(grp)
            else:
                bodies.append(list(grp))
        return (bodies, fixed)

    def _Flexible(self, part):
        """True if the part (an index) has a flexible body type"""
        return self.parts[part]['bodyType'] in ('ffrf', 'fem')

    def BodiesText(self, maxLines=30):
        """a short text of the bodies and joints the model would have"""
        (bodies, fixed) = self.BodyGroups()
        bodyOf = {}
        for (j, grp) in enumerate(bodies):
            for i in grp:
                bodyOf[i] = j
        joints = set()
        for (p, c) in zip(self.pairs, self.couplings):
            (pa, pb) = (self.PartOfSolid(p['solids'][0]), self.PartOfSolid(p['solids'][1]))
            if c in ('revolute', 'spherical') or (c in ('tie', 'shared') and (self._Flexible(pa) or self._Flexible(pb))):
                (a, b) = (bodyOf.get(pa, -1), bodyOf.get(pb, -1))
                if a != b:
                    joints.add((min(a, b), max(a, b)))
        names = lambda grp: '+'.join(self.parts[i]['name'] for i in grp[:3]) + ('+...' if len(grp) > 3 else '')
        lines = [str(len(bodies)) + ' bodies, ' + str(len(joints)) + ' joints, ' + str(len(fixed)) + ' parts fixed']
        for (j, grp) in enumerate(bodies[:maxLines]):
            kind = self.parts[grp[0]]['bodyType']
            lines.append('body ' + str(j) + ': ' + names(grp) + (' (' + kind + ')' if self._Flexible(grp[0]) else ''))
        if len(bodies) > maxLines:
            lines.append('...')
        return '\n'.join(lines)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #dict, JSON and script
    def _PartSelect(self, p):
        """the query of a part as data"""
        if p['select'] is not None:
            return dict(p['select'])
        return {'solids': [Selection(self.geometry, 'solid', [s]).QueryArgs() for s in p['solids']]}

    def ToDict(self):
        """the description as a dict of plain types, as written to JSON: the parts with their queries, the named
        faces with theirs, the couplings that differ from the suggestion (by part pair where all pairs of two parts
        have it, else by face pair), the options of ContactPairs and of the view"""
        g = self.geometry
        d = {'format': _formatName,
             'geometry': {'name': g.name, 'source': g.source, 'solids': len(g.Solids()), 'faces': len(g.Faces())},
             'partsMode': self.partsMode, 'pairOptions': self.pairOptions, 'parts': [], 'faces': {}, 'couplings': [],
             'view': dict(self.view)}
        for p in self.parts:
            entry = {'name': p['name'], 'select': self._PartSelect(p), 'bodyType': p['bodyType'],
                     'density': p['density'], 'color': ColorName(p['color']), 'transparent': p['transparent'],
                     'show': p['show']}
            if p['options']:
                entry['options'] = dict(p['options'])
            d['parts'].append(entry)
        for (i, e) in sorted(self.faces.items()):
            entry = {'query': Selection(g, 'face', [i]).QueryArgs(), 'role': e.get('role', '')}
            for key in ('color', 'transparent', 'show'):
                if key in e:
                    entry[key] = ColorName(e[key]) if key == 'color' else e[key]
            d['faces'][self.FaceName(i)] = entry
        for ((a, b), ks) in sorted(self.PartPairs().items()):
            used = {self.couplings[k] for k in ks}
            changed = [k for k in ks if self.couplings[k] != self.pairs[k]['coupling']]
            if not changed:
                continue
            if len(used) == 1:
                d['couplings'].append({'parts': [self.parts[a]['name'], self.parts[b]['name']],
                                       'coupling': self.couplings[ks[0]]})
            else:
                for k in changed:
                    d['couplings'].append({'faces': [Selection(g, 'face', [f]).QueryArgs() for f in self.pairs[k]['faces']],
                                           'coupling': self.couplings[k]})
        return d

    def __repr__(self):
        return json.dumps(self.ToDict(), indent=1)

    def Save(self, fileName):
        """write the description to a JSON file"""
        with open(fileName, 'w', encoding='utf-8') as f:
            json.dump(self.ToDict(), f, indent=1)

    @staticmethod
    def Load(fileName, geometry, pairs=None):
        """read a description from a JSON file for the geometry (see FromDict)"""
        with open(fileName, encoding='utf-8') as f:
            d = json.load(f)
        return ModelDescription.FromDict(d, geometry, pairs=pairs)

    @staticmethod
    def FromDict(d, geometry, pairs=None):
        """a description from its dict (ToDict) for the geometry: the queries of the parts and faces are run on the
        geometry and raise an error if a part or face is not found again; the pairs are computed with the stored
        pairOptions unless given; parts of the geometry that the dict does not name get the defaults

        Returns:
            the ModelDescription
        """
        if not isinstance(d, dict) or d.get('format') != _formatName:
            raise ValueError("ModelDescription.FromDict: not a model description (format '" + _formatName + "')")
        desc = ModelDescription(geometry, parts=d.get('partsMode', 'parts'), pairs=pairs,
                                pairOptions=d.get('pairOptions'))
        g = geometry
        found = set()
        for entry in d.get('parts', []):
            select = entry['select']
            if 'part' in select:
                matches = [p for p in g.Parts() if p['instance'] == select['part'] and
                           list(p['path']) == list(select.get('path', p['path']))]
                if len(matches) != 1:
                    raise ValueError("ModelDescription: the part '" + str(entry['name']) + "' (instance '" +
                                     str(select['part']) + "') is found " + str(len(matches)) + ' times in the geometry')
                solids = matches[0]['solids'].Ids()
            else:
                solids = sorted({s for q in select['solids'] for s in g.Select(q).Ids()})
            indices = sorted({desc.PartOfSolid(s) for s in solids})
            if len(indices) != 1 or sorted(desc.parts[indices[0]]['solids']) != solids:
                raise ValueError("ModelDescription: the part '" + str(entry['name']) + "' does not match a part of the "
                                 "geometry in mode '" + desc.partsMode + "'")
            i = indices[0]
            found.add(i)
            p = desc.parts[i]
            p['name'] = str(entry['name'])
            desc.SetPart(i, bodyType=entry.get('bodyType'), density=entry.get('density'), color=entry.get('color'),
                         transparent=entry.get('transparent'), show=entry.get('show'), options=entry.get('options'))
        for (name, entry) in d.get('faces', {}).items():
            i = g.Select(entry['query']).Ids()[0]
            desc.SetFace(i, name=name, role=entry.get('role', ''), color=entry.get('color'),
                         transparent=entry.get('transparent'), show=entry.get('show'))
        for c in d.get('couplings', []):
            if 'parts' in c:
                desc.SetCoupling(c['coupling'], parts=c['parts'])
            else:
                desc.SetCoupling(c['coupling'], pair=desc.PairOf(*[g.Select(q) for q in c['faces']]))
        desc.view.update(d.get('view', {}))
        desc.newParts = [desc.parts[i]['name'] for i in range(len(desc.parts)) if i not in found]
        return desc

    def Script(self):
        """the lines of a script that make the same description, for the user who prefers the script"""
        v = self.variable
        lines = ['desc = eg.ModelDescription(' + v + ', parts=' + repr(self.partsMode) +
                 (', pairOptions=' + repr(self.pairOptions) if self.pairOptions else '') + ')']
        for (i, p) in enumerate(self.parts):
            args = []
            if p['bodyType'] != 'rigid':
                args.append('bodyType=' + repr(p['bodyType']))
            if p['density'] != 7850.:
                args.append('density=' + repr(p['density']))
            if ColorName(p['color']) != ColorName(partColors[i % len(partColors)]):
                args.append('color=' + repr(ColorName(p['color'])))
            if not p['transparent']:
                args.append('transparent=False')
            if not p['show']:
                args.append('show=False')
            if p['options']:
                args.append('options=' + repr(p['options']))
            if args:
                lines.append('desc.SetPart(' + repr(p['name']) + ', ' + ', '.join(args) + ')')
        for (i, e) in sorted(self.faces.items()):
            q = Selection(self.geometry, 'face', [i]).Query(v)
            extra = ''.join(', ' + key + '=' + repr(ColorName(e[key]) if key == 'color' else e[key])
                            for key in ('color', 'transparent', 'show') if key in e)
            lines.append('desc.SetFace(' + q + ', name=' + repr(self.FaceName(i)) +
                         (', role=' + repr(e['role']) if e.get('role') else '') + extra + ')')
        for c in self.ToDict()['couplings']:
            if 'parts' in c:
                lines.append('desc.SetCoupling(' + repr(c['coupling']) + ', parts=' + repr(c['parts']) + ')')
            else:
                from exudyn.geometry.geometryCore import _QueryText
                faces = ', '.join(_QueryText(q, v) for q in c['faces'])
                lines.append('desc.SetCoupling(' + repr(c['coupling']) + ', pair=desc.PairOf(' + faces + '))')
        return '\n'.join(lines)
