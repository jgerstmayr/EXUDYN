#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The 3D curve contacts with planar bodies: a disc, an ObjectRigidBody2D, on MarkerBeamCurve of planar beams,
#           whose curve and forces lie in the plane z = 0:
#           (a), (b) the disc at rest on the middle of a beam clamped at both ends, of 8 ObjectANCFCable2D and of 32
#               ObjectBeamGeometricallyExact2D, through ObjectContactCircleCurve with circleAxis along z, a static
#               solution: the contact force is m g along y and zero along z, the deflection under the disc against
#               F L^3/(192 EI) (+ F L/(4 GA) for the geometrically exact beam); the analytic Jacobian of the contact
#               against the numerical one;
#           (c) the disc thrown along a track of 16 ObjectANCFCable2D with fixed nodes, sliding and not turning,
#               through ObjectContactSphereCurve with friction (the sphere in the plane is the disc): friction makes it
#               roll, after which it moves with v0/(1 + I/(m R^2)) = 2/3 v0, over several segments of the curve;
#           (d) the geometry out of the plane is refused at Assemble: circleAxis not along z with both markers on
#               planar bodies, a director of MarkerBeamCurve in the plane of ObjectANCFCable2D, a MarkerRigidCurve on
#               an ObjectRigidBody2D whose curve leaves z = 0.
#           The result is the number of passed checks plus the velocity of (c).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-16
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.curves as curves
from exudyn import cMath
from exudyn.systemUtilities import NumericalJacobian
import numpy as np

testIsActive = exu.sys.get('testIsActive', False)

checks = []
viewers = []
g = 9.81
R, rT, k, m = 0.1, 0.01, 1e6, 2.     #the disc: radius, mass; the tube radius of the curve, the contact stiffness
inertiaDisc = 0.5*m*R**2

def Disc(mbs, position, velocity=[0, 0, 0]):
    """a disc of mass m and radius R in the x-y plane under gravity along -y, and its rigid marker"""
    node = mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[position[0], position[1], 0], initialVelocities=velocity))
    disc = mbs.AddObject(ObjectRigidBody2D(nodeNumber=node, mass=m, inertia=inertiaDisc,
                                           visualization=VObjectRigidBody2D(graphicsData=[graphics.Cylinder(pAxis=[0, 0, -0.01],
                                               vAxis=[0, 0, 0.02], radius=R, color=graphics.color.orange, nTiles=32)])))
    mbs.AddLoad(LoadMassProportional(markerNumber=mbs.AddMarker(MarkerBodyMass(bodyNumber=disc)), loadVector=[0, -g, 0]))
    return node, mbs.AddMarker(MarkerBodyRigid(bodyNumber=disc))

def Beam(mbs, nElements, length, kind, EI, GA=1e5):
    """a straight beam of planar elements along x from 0 to length: ObjectANCFCable2D ('cable') or
    ObjectBeamGeometricallyExact2D ('GE2D'); its nodes and elements"""
    h = length/nElements
    if kind == 'cable':
        nodes = [mbs.AddNode(NodePoint2DSlope1(referenceCoordinates=[i*h, 0, 1, 0])) for i in range(nElements + 1)]
        elements = [mbs.AddObject(ObjectANCFCable2D(nodeNumbers=nodes[i:i + 2], length=h, massPerLength=1.,
                                                    bendingStiffness=EI, axialStiffness=1e5)) for i in range(nElements)]
    else:
        nodes = [mbs.AddNode(NodeRigidBody2D(referenceCoordinates=[i*h, 0, 0])) for i in range(nElements + 1)]
        elements = [mbs.AddObject(ObjectBeamGeometricallyExact2D(nodeNumbers=nodes[i:i + 2], length=h, massPerLength=1.,
                                                                 crossSectionInertia=1e-4, bendingStiffness=EI,
                                                                 axialStiffness=1e5, shearStiffness=GA)) for i in range(nElements)]
    return nodes, elements

def Fix(mbs, nodes):
    """all coordinates of the nodes fixed"""
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for node in nodes:
        for c in range(len(mbs.GetNodeOutput(node, exu.OutputVariableType.Coordinates, exu.ConfigurationType.Reference))):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=node, coordinate=c))],
                                               visualization=VCoordinateConstraint(show=False)))

def DataNode(mbs, s0, gap0=0.):
    return mbs.AddNode(NodeGenericData(numberOfDataCoordinates=5, initialCoordinates=[-1, s0, gap0, 0, 0]))

#(a), (b) the disc at rest on the middle of a beam clamped at both ends
L, EI, GA = 1., 100., 1e5 #stiff enough that the axial force of the deflection is negligible
F = m*g
for kind in ['cable', 'GE2D']:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    nElements = 8 if kind == 'cable' else 32 #the linear elements of the geometrically exact beam: 6.6 % too stiff with 8
    nodes, elements = Beam(mbs, nElements, L, kind, EI, GA)
    Fix(mbs, [nodes[0], nodes[-1]])
    mBeam = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
    nDisc, mDisc = Disc(mbs, [0.5*L, R + rT])
    #the rotation of the disc, which the contact without friction does not hold, fixed for the static solution
    mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0)),
                                                      mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nDisc, coordinate=2))]))
    #static: the contact assumed closed at the start (the gap in the data node), else the disc would be free
    contact = mbs.AddObject(ObjectContactCircleCurve(markerNumbers=[mDisc, mBeam], nodeNumber=DataNode(mbs, 0.5*L, -1.),
                                                     circleRadius=R, circleAxis=[0, 0, 1], curveRadius=rT,
                                                     contactStiffness=k, contactDamping=100.))
    mbs.Assemble()
    staticSettings = exu.SimulationSettings()
    staticSettings.staticSolver.verboseMode = 0
    staticSettings.solution.file.write = False
    staticSettings.solution.storeInternal = not testIsActive #for the SolutionViewer
    mbs.SolveStatic(staticSettings)
    force = mbs.GetObjectOutput(contact, exu.OutputVariableType.Force)
    deflection = -mbs.GetNodeOutput(nodes[nElements//2], exu.OutputVariableType.Displacement)[1]
    expected = F*L**3/(192*EI) + (F*L/(4*GA) if kind == 'GE2D' else 0.)
    exu.Print('(' + kind + ') disc at rest on a clamped beam: force on the disc', force, ', deflection', deflection, ', expected', expected)
    checks += [abs(force[1] - F) < 1e-6*F, force[2] == 0., abs(deflection/expected - 1) < 2e-2]
    #the analytic Jacobian of the contact against the numerical one, with some velocities
    mbs.systemData.SetODE2Coordinates_t(0.01*np.array([cMath.sin(i) for i in range(mbs.systemData.ODE2Size())]))
    coordinates = mbs.systemData.GetObjectLTGODE2(contact)
    LHS = lambda: mbs.ComputeItem(contact, exu.ComputeItemType.ODE2LHS)
    for (what, velocityLevel, tolerance) in [(exu.ComputeItemType.JacobianODE2, False, 1e-4), (exu.ComputeItemType.JacobianODE2_t, True, 1e-6)]:
        numerical = NumericalJacobian(mbs, LHS, coordinates, velocityLevel=velocityLevel, epsilon=1e-7)
        error = cMath.norm(mbs.ComputeItem(contact, what) - numerical)/cMath.norm(numerical)
        exu.Print('(' + kind + ') the Jacobian of the contact by the', 'velocities' if velocityLevel else 'coordinates', ': relative difference', error)
        checks += [error < tolerance]
    viewers.append((SC, mbs))

#(c) the disc thrown along a track of fixed nodes with friction: from sliding to rolling
v0, mu = 2., 0.3
SC = exu.SystemContainer()
mbs = SC.AddSystem()
nodes, elements = Beam(mbs, 16, 4., 'cable', 10.)
Fix(mbs, nodes)
mTrack = mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))
nDisc, mDisc = Disc(mbs, [0.5, R + rT - m*g/k], velocity=[v0, 0, 0])
mbs.AddObject(ObjectContactSphereCurve(markerNumbers=[mDisc, mTrack], nodeNumber=DataNode(mbs, 0.5), sphereRadius=R, curveRadius=rT,
                                       contactStiffness=k, contactDamping=2e3, dynamicFriction=mu))
mbs.Assemble()
settings = exu.SimulationSettings()
settings.timeIntegration.verboseMode = 0
settings.timeIntegration.endTime = 1.
settings.timeIntegration.numberOfSteps = 2000
settings.solution.file.write = False
settings.solution.storeInternal = not testIsActive #for the SolutionViewer
mbs.SolveDynamic(settings)
velocities = mbs.GetNodeOutput(nDisc, exu.OutputVariableType.Coordinates_t)
x = mbs.GetNodeOutput(nDisc, exu.OutputVariableType.Position)[0]
vRolling = v0/(1 + inertiaDisc/(m*R**2))
vC = velocities[0]
exu.Print('(c) disc thrown along the track: v =', vC, ', expected', vRolling, ', -omega R =', -velocities[2]*R, ', x =', x)
checks += [abs(vC/vRolling - 1) < 1e-3, abs(-velocities[2]*R/vC - 1) < 1e-3, abs(velocities[1]) < 1e-6, x > 1.5]
viewers.append((SC, mbs))

#(d) out of the plane: refused at Assemble
def Refused(build):
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    build(mbs)
    printToConsole = exu.config.printToConsole
    exu.config.printToConsole = False
    try:
        mbs.Assemble()
        refused = False
    except exu.ExudynError:
        refused = True
    exu.config.printToConsole = printToConsole
    return refused

def TiltedCircle(mbs):
    nodes, elements = Beam(mbs, 4, 1., 'cable', 10.)
    nDisc, mDisc = Disc(mbs, [0.5, R + rT])
    mbs.AddObject(ObjectContactCircleCurve(markerNumbers=[mDisc, mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements))],
                                           nodeNumber=DataNode(mbs, 0.5), circleRadius=R, circleAxis=[0, 1, 1], contactStiffness=k))
def DirectorInPlane(mbs):
    nodes, elements = Beam(mbs, 4, 1., 'cable', 10.)
    mbs.AddMarker(MarkerBeamCurve(bodyNumbers=elements, director=[0, 1, 0]))
def CurveOutOfPlane(mbs):
    nDisc, mDisc = Disc(mbs, [0, 0])
    mbs.AddMarker(MarkerRigidCurve(markerNumber=mDisc, segments=curves.CurveMatrix([curves.LineSegment([0, 0, 0], [1, 0, 0.1], normal=[0, 0, 1])])))
refusals = [Refused(TiltedCircle), Refused(DirectorInPlane), Refused(CurveOutOfPlane)]
exu.Print('(d) refused at Assemble: circleAxis', refusals[0], ', director', refusals[1], ', curve', refusals[2])
checks += refusals

if not testIsActive:
    for (SCv, mbsv) in viewers:
        SCv.visualizationSettings.nodes.show = False
        SCv.visualizationSettings.contact.show.forces = True
        mbsv.SolutionViewer()

exu.Print('checks', checks)
u = float(sum(checks) + round(vC, 6))
exu.Print('solution of contactCurvePlanarBodiesTest=', u)
exu.sys['testResult'] = u
