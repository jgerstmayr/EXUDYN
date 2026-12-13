#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.curves.CurveBuilder and beams.GenerateBeamElementsAlongCurve:
#           (a) a curve of a line, a transition, an arc, a transition, a line, a helix, points and a twist: position,
#               tangent and frame continuous at all joints, the curvature at the joints with a transition;
#           (b) Points on a circle keep the radius, Function of a helix has its arc length, Close closes a curve;
#           (c) a quarter circle of each beam type (ObjectANCFCable2D, ObjectBeamGeometricallyExact2D, ObjectANCFCable,
#               ObjectANCFBeam with 2 and 3 nodes, ObjectBeamGeometricallyExact), clamped at the start: stress-free in the
#               reference configuration, and under a tip force the deflection against Castigliano,
#               delta = (3 pi/4 - 2) F R^3/EI;
#           (d) a closed ring of geometrically exact beams with its curve marker: the marker on the reference curve.
#           The result is the number of passed checks plus the deflection of the 3-node ObjectANCFBeam.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-24
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
from exudyn.beams import GenerateBeamElementsAlongCurve
import exudyn.curves as curves
from exudyn.cUtilities import Curve
import numpy as np
from exudyn import cMath

testIsActive = exu.sys.get('testIsActive', False)
checks = []

#(a) continuity at the joints
c = curves.CurveBuilder(position=[0, 0, 0], tangent=[1, 0, 0], up=[0, 0, 1])
c.Line(2.).Transition(1., radius=1.5, bank=np.pi/2).Arc(1.5, np.pi/2, bank=np.pi/2).Transition(1.).Line(1.)
jointsC2 = len(c.joints) - 2 #the joints so far: with transitions, C2
c.Helix(0.5, 0.3, 2).Points([[2, 6, 1], [0, 7, 1.5], [-2, 6, 1]]).Twist(0.5, 1.)
curve = Curve(c.Segments())
jumps = []
for (k, s) in enumerate(c.joints[1:-1]):
    segment = curve.FindSegment(s + 1e-12)
    a, b = curve.Evaluate(segment - 1, s), curve.Evaluate(segment, s)
    pa, pb = np.array(a['position']), np.array(b['position'])
    jumps.append([cMath.norm(pa[0] - pb[0]), cMath.norm(pa[1]/cMath.norm(pa[1]) - pb[1]/cMath.norm(pb[1])),
                  cMath.norm(np.array(a['frame']) - np.array(b['frame'])), cMath.norm(pa[2] - pb[2]) if k < jointsC2 else 0.])
jumps = np.max(np.array(jumps), axis=0)
exu.Print('(a) the largest jumps at the joints: position', jumps[0], ', tangent', jumps[1], ', frame', jumps[2], ', curvature (with transitions)', jumps[3])
checks += [max(jumps) < 1e-10]

#(b) Points on a circle, Function of a helix, Close
R = 2.
phi = np.linspace(0, np.pi, 9)
cCircle = curves.CurveBuilder(position=[R, 0, 0], tangent=[0, 1, 0])
cCircle.Points([[R*cMath.cos(p), R*cMath.sin(p), 0] for p in phi[1:]])
circle = Curve(cCircle.Segments())
radiusError = max(abs(cMath.norm(circle.Position(circle.FindSegment(s), s)) - R) for s in np.linspace(0, circle.Length(), 201))
cHelix = curves.CurveBuilder(position=[1, 0, 0], tangent=[0, 1, 0.2])
es = exu.symbolic
cHelix.Function(lambda t: [es.cos(t), es.sin(t), 0.2*t], 0., 4*np.pi, tolerance=1e-7)
lengthError = abs(cHelix.Length()/(4*np.pi*cMath.sqrt(1.04)) - 1)
cHelix.Close()
end = Curve(cHelix.Segments())
closeError = cMath.norm(end.Position(end.NumberOfSegments() - 1, end.Length()) - np.array([1, 0, 0]))
exu.Print('(b) radius error of Points on a circle', radiusError, ', helix: deviation', cHelix.deviations[0], 'length error', lengthError, ', closed', cHelix.closed, closeError)
checks += [radiusError < 1e-6 and cHelix.deviations[0] < 1e-7 and lengthError < 1e-10 and cHelix.closed and closeError < 1e-12]

#(c) quarter circles of all beam types
EA, GA, GJ, EI = 1e8, 4e7, 50., 100.
F = 0.01 #small, so that the change of the geometry stays below 1e-4
def Section():
    section = exu.BeamSection()
    section.stiffnessMatrix = np.diag([EA, GA, GA, GJ, EI, EI])
    section.massPerLength = 1.
    section.inertia = 1e-4*np.diag([2, 1, 1])
    return section
deflectionExact = (3*np.pi/4 - 2)*F*R**3/EI
templates = [('ANCFCable2D', ObjectANCFCable2D(nodeNumbers=[0, 0], massPerLength=1, bendingStiffness=EI, axialStiffness=EA), 4),
             ('GE2D2', ObjectBeamGeometricallyExact2D(nodeNumbers=[0, 0], massPerLength=1, bendingStiffness=EI, axialStiffness=EA, shearStiffness=GA), 3),
             ('GE2D3', ObjectBeamGeometricallyExact2D(nodeNumbers=[0, 0, 0], massPerLength=1, bendingStiffness=EI, axialStiffness=EA, shearStiffness=GA), 3),
             ('ANCFCable', ObjectANCFCable(nodeNumbers=[0, 0], massPerLength=1, bendingStiffness=EI, axialStiffness=EA), 6),
             ('ANCFBeam2', ObjectANCFBeam(nodeNumbers=[0, 0], sectionData=Section()), 9),
             ('ANCFBeam3', ObjectANCFBeam(nodeNumbers=[0, 0, 0], sectionData=Section()), 9),
             ('GE', ObjectBeamGeometricallyExact(nodeNumbers=[0, 0], sectionData=Section()), 7)]
for (kind, template, nCoordinates) in templates:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    quarter = curves.CurveBuilder(position=[R, 0, 0], tangent=[0, 1, 0], up=[0, 0, 1])
    quarter.Arc(R, np.pi/2, bank=-np.pi/2) #in the x-y plane, towards the origin
    clamp = [True]*nCoordinates
    if kind == 'GE': clamp[3] = False #the Euler parameters: three fixed, the fourth by their constraint
    beamData = GenerateBeamElementsAlongCurve(mbs, quarter, template, numberOfElements=16, groundConstraintsStart=clamp)
    nodes = beamData['nodes']
    mbs.Assemble()
    settings = exu.SimulationSettings()
    settings.staticSolver.verboseMode = 0
    settings.solution.file.write = False
    mbs.SolveStatic(settings)
    stressFree = max(cMath.norm(mbs.GetNodeOutput(n, exu.OutputVariableType.Displacement)) for n in nodes)
    mbs.AddLoad(LoadForceVector(markerNumber=mbs.AddMarker(MarkerNodePosition(nodeNumber=nodes[-1])), loadVector=[F, 0, 0]))
    mbs.Assemble()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    mbs.SolveStatic(settings)
    deflection = mbs.GetNodeOutput(nodes[-1], exu.OutputVariableType.Displacement)[0]
    tolerance = 1e-2 if kind in ['ANCFBeam2', 'GE'] else 2e-3
    exu.Print('(c)', kind, ': without load the largest displacement', stressFree, ', the deflection', deflection, 'against', deflectionExact)
    stressFreeTolerance = 1e-6 if kind == 'GE2D3' else 1e-10 #the quadratic axis of 3 nodes follows the arc approximately
    checks += [stressFree < stressFreeTolerance and abs(deflection/deflectionExact - 1) < tolerance and len(beamData['elements']) == 16]
    if not testIsActive and kind == 'ANCFBeam3':
        mbs.SolutionViewer()
    if kind == 'ANCFBeam3': deflectionANCF3 = deflection

#(d) a closed ring with its curve marker on the reference curve
SC = exu.SystemContainer()
mbs = SC.AddSystem()
ring = curves.CurveBuilder(position=[R, 0, 0], tangent=[0, 1, 0], up=[0, 0, 1])
ring.Arc(R, np.pi, bank=-np.pi/2).Arc(R, np.pi, bank=-np.pi/2)
ring.closed = True #two half circles end at the start with the start frame
beamData = GenerateBeamElementsAlongCurve(mbs, ring, ObjectBeamGeometricallyExact(nodeNumbers=[0, 0], sectionData=Section()),
                                          globalElementMaxLength=0.5, addCurveMarker=True)
mbs.Assemble()
markerError = max(cMath.norm(mbs.GetMarkerCurveOutput(beamData['curveMarker'], s=s)['position'][0] - np.array([R*cMath.cos(s/R), R*cMath.sin(s/R), 0]))
                  for s in np.linspace(0, 2*np.pi*R, 37))
exu.Print('(d) ring:', len(beamData['elements']), 'elements,', len(beamData['nodes']), 'nodes, the curve marker off the circle by', markerError)
checks += [len(beamData['elements']) == 26 and len(beamData['nodes']) == 26 and markerError < 1e-12]

exu.Print('checks', checks)
u = float(sum(checks) + round(deflectionANCF3, 6))
exu.Print('solution of curveBuilderBeamsTest=', u)
exu.sys['testResult'] = u
