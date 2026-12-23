#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  ObjectContactSurfaceSurface (#3834), the Gauss points of the patches of one surface marker against another:
#           (1) a rigid cube, given by its six faces, dropped onto a plane patch, at rest at the penetration of the
#           pressure m g/a^2 over the stiffness per area, the force the weight, only the bottom face in contact; (2)
#           the cube sliding with friction stops after v0^2/(2 mu g); (3) the same slide over the top faces of a
#           FEM block (MarkerSuperElementSurface on ObjectSolidFEM), the points switching their patches and
#           with them the coordinates of the item; (4) a plate as two-sided surface 0, its mid-surface with the normal
#           away from the plane, rests on its lower face, with few Newton iterations, one-sided it falls through; (5)
#           patches0 out of range is refused. The result is the number of failed checks plus the sliding distance of (2).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-01
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics
import exudyn.surfaces as surfaces
from exudyn.FEM import FEMmodel
from exudyn import cMath
import numpy as np
from exudyn.FEM.nonlinear import CreateSolidFEM

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the slides

showSurfaces = True #the contact items draw the surfaces of their markers (contact.show.surfaces)
failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('contactSurfaceSurfaceTest: FAILED: ' + message)
        failed += 1

(g, a, m, k, mu, v0, nP) = (9.81, 0.2, 2., 1e8, 0.3, 1., 3)
law = dict(contactStiffness=k, contactDamping=4e5, pointsPerPatch=nP)
def Settings(tEnd, h):
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.solution.file.writePeriod = 0.01
    settings.timeIntegration.endTime = tEnd
    settings.timeIntegration.numberOfSteps = int(tEnd/h)
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.discontinuous.iterationTolerance = 1e-3
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

def CubeFaces():
    """the six faces of the cube of edge a about its center as plane patches, the normals outward"""
    (h, e) = (0.5*a, np.eye(3))
    faces = []
    for i in range(3):
        (j, l) = ((i + 1) % 3, (i + 2) % 3)
        for s in [-1, 1]: #edgeU x edgeV along s e_i
            (eU, eV) = (a*e[j], a*e[l]) if s > 0 else (a*e[l], a*e[j])
            faces.append(surfaces.PlanePatch(list(s*h*e[i] - 0.5*eU - 0.5*eV), list(eU), list(eV)))
    return surfaces.SurfaceMatrix(faces)

def Cube(mbs, position, velocity, mSurface1, numberOfPoints=None, **parameters):
    """the cube as a rigid body with its faces as surface 0 of a contact against mSurface1"""
    oCube = mbs.CreateRigidBody(referencePosition=position, initialVelocity=velocity, inertia=InertiaCuboid(m/a**3, [a, a, a]),
                                gravity=[0, 0, -g], graphicsDataList=[graphics.Brick(size=[a]*3, color=graphics.color.orange, roundness=0.05)])
    mFaces = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oCube)), patches=CubeFaces()))
    n = 6*nP**2 if numberOfPoints is None else numberOfPoints
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*n, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*n))
    oContact = mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mFaces, mSurface1], nodeNumber=nData, **law, **parameters))
    return (oCube, oContact, nData)

def Ground(mbs):
    oGround = mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.0005], size=2)])
    return mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround)),
                                            patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([-1, -1, 0], [2, 0, 0], [0, 2, 0])])))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1) the cube dropped onto the plane
SC = exu.SystemContainer()
mbs = SC.AddSystem()
(oCube, oContact, nData) = Cube(mbs, [0, 0, 0.5*a + 0.005], [0, 0, 0], Ground(mbs))
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 1e-3))
z = mbs.GetObjectOutputBody(oCube, exu.OutputVariableType.Position)[2]
penetration = m*g/(k*a**2)
force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
distance = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Distance)
gaps = mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[3::6]
exu.Print('(1) the cube at rest: z =', z, ', expected', 0.5*a - penetration, ', force', force, ', distance', distance, ', points in contact', np.sum(gaps < 0))
Check(abs(z - (0.5*a - penetration)) < 1e-9, 'the rest height: ' + str(z - (0.5*a - penetration)))
Check(cMath.norm(force - np.array([0, 0, m*g])) < 1e-6*m*g, 'the force on the cube: ' + str(force))
Check(abs(distance + penetration) < 1e-9, 'the distance: ' + str(distance))
Check(np.sum(gaps < 0) == nP**2, 'only the points of the bottom face in contact')

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(2) the cube sliding with friction on the plane
SC = exu.SystemContainer()
mbs = SC.AddSystem()
x0 = -0.3
(oCube, oContact, nData) = Cube(mbs, [x0, 0, 0.5*a - penetration], [v0, 0, 0], Ground(mbs), dynamicFriction=mu, frictionProportionalZone=1e-3)
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 1e-3))
slide = mbs.GetObjectOutputBody(oCube, exu.OutputVariableType.Position)[0] - x0
slideExpected = v0**2/(2*mu*g)
exu.Print('(2) the cube sliding on the plane stops after', slide, ', expected', slideExpected)
Check(abs(slide - slideExpected) < 1e-2*slideExpected, 'the sliding distance on the plane: ' + str(slide - slideExpected))
SCview, mbsView = SC, mbs

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) the same slide over the top faces of an ObjectSolidFEM block of Tet4, its bottom held by springs
SC = exu.SystemContainer()
mbs = SC.AddSystem()
fem = FEMmodel()
fem.CreateBlockMesh(size=[1., 0.4, 0.1], divisions=[6, 2, 1], transformation=exu.HT(translation=[-0.5, -0.2, -0.1]))
[oBlock, nodes] = CreateSolidFEM(mbs, fem, MaterialSolidBasic(density=1000, youngsModulus=1e9, poissonsRatio=0.3), color=[0.6, 0.6, 0.8, 1])
positions = fem.GetNodePositionsAsArray()
triangles = np.array(fem.GetSurfaceTriangles(), dtype=int)
top = triangles[[np.all(np.abs(positions[t, 2]) < 1e-12) for t in triangles]]
mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, -0.1005], size=2)])))
for i in np.nonzero(np.abs(positions[:, 2] + 0.1) < 1e-12)[0]: #the bottom held by stiff springs
    mNode = mbs.AddMarker(MarkerSuperElementPosition(bodyNumber=oBlock, meshNodeNumbers=[int(i)], weightingFactors=[1]))
    mbs.AddObject(CartesianSpringDamper(markerNumbers=[mGround, mNode], offset=positions[i], stiffness=[1e8]*3, damping=[1e4]*3,
                                        visualization=VCartesianSpringDamper(show=False)))
mTop = mbs.AddMarker(MarkerSuperElementSurface(bodyNumber=oBlock, faces=top))
(oCube, oContact, nData) = Cube(mbs, [x0, 0, 0.5*a - penetration], [v0, 0, 0], mTop, dynamicFriction=mu, frictionProportionalZone=1e-3)
patchesUsed = set()
def PreStepUserFunction(mbs, t):
    patchesUsed.update([int(p) for p in mbs.GetNodeOutput(nData, exu.OutputVariableType.Coordinates)[0::6]])
    return True
mbs.SetPreStepUserFunction(PreStepUserFunction)
mbs.Assemble()
mbs.SolveDynamic(Settings(0.5, 1e-3))
slideBlock = mbs.GetObjectOutputBody(oCube, exu.OutputVariableType.Position)[0] - x0
force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
exu.Print('(3) the cube sliding on the FEM block stops after', slideBlock, ', the force', force, ', the patches used', len(patchesUsed))
Check(abs(slideBlock - slide) < 2e-2*slide, 'the sliding distance on the FEM block as on the plane: ' + str(slideBlock - slide))
Check(cMath.norm(force - np.array([0, 0, m*g])) < 1e-3*m*g, 'the force on the cube on the FEM block: ' + str(force))
Check(len(patchesUsed - {-1}) > nP**2, 'the points switch their patches: ' + str(len(patchesUsed)))
SCblock, mbsBlock = SC, mbs

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) a plate of thickness hP as surface 0, its mid-surface with the normal upwards, away from the plane: two-sided it
#    rests on its lower face, its middle hP/2 above the plane, the Jacobian of the contact that of the lower face, so
#    that Newton converges in few iterations; one-sided its points do not face the plane, and it falls through
hP = 0.02
stepsPlate = 300 #the steps of 0.3 s at 1 ms
for twoSided in [True, False]:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    oPlate = mbs.CreateRigidBody(referencePosition=[0, 0, 0.5*hP + 0.002], inertia=InertiaCuboid(m/(a*a*hP), [a, a, hP]), gravity=[0, 0, -g],
                                 graphicsDataList=[graphics.Brick(size=[a, a, hP], color=graphics.color.orange)])
    mMid = mbs.AddMarker(MarkerRigidSurface(markerNumber=mbs.AddMarker(MarkerBodyRigid(bodyNumber=oPlate)), twoSided=twoSided,
                                            thickness=hP if twoSided else 0.,
                                            patches=surfaces.SurfaceMatrix([surfaces.PlanePatch([-0.5*a, -0.5*a, 0], [a, 0, 0], [0, a, 0])])))
    nData = mbs.AddNode(NodeGenericData(numberOfDataCoordinates=6*nP**2, initialCoordinates=[-1, 0.5, 0.5, 1, 0, 0]*nP**2))
    oContact = mbs.AddObject(ObjectContactSurfaceSurface(markerNumbers=[mMid, Ground(mbs)], nodeNumber=nData, **law))
    mbs.Assemble()
    mbs.SolveDynamic(Settings(0.3, 1e-3))
    iterations = mbs.sys['dynamicSolver'].it.newtonStepsCount
    z = mbs.GetObjectOutputBody(oPlate, exu.OutputVariableType.Position)[2]
    force = mbs.GetObjectOutput(oContact, exu.OutputVariableType.Force)
    exu.Print('(4) the plate, twoSided =', twoSided, ': its middle at z =', z, ', the force', force, ', Newton iterations', iterations)
    if twoSided:
        Check(abs(z - (0.5*hP - penetration)) < 1e-9, 'the two-sided plate at rest on its lower face: ' + str(z - (0.5*hP - penetration)))
        Check(cMath.norm(force - np.array([0, 0, m*g])) < 1e-6*m*g, 'the force on the two-sided plate: ' + str(force))
        Check(iterations < 2*stepsPlate, 'the two-sided plate with few Newton iterations: ' + str(iterations))
        SCplate, mbsPlate = SC, mbs
    else:
        Check(z < -0.1, 'the one-sided plate falls through the plane: ' + str(z))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(5) patches0 out of range
try:
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    Cube(mbs, [0, 0, 0.5*a], [0, 0, 0], Ground(mbs), numberOfPoints=nP**2, patches0=[6])
    mbs.Assemble()
    Check(False, 'patches0 out of range is refused')
except Exception as e:
    Check('patches0' in str(e), 'the error names patches0: ' + str(e)[:300])

if not testIsActive:
    for (SCshow, mbsShow) in [(SCview, mbsView), (SCblock, mbsBlock)]: #the cube sliding on the plane, on the FEM block
        SCshow.visualizationSettings.contact.show.forces = True
        SCshow.visualizationSettings.contact.forcesFactor = 0.02
        SCshow.visualizationSettings.openGL.light0.shadow = 0.3
        SCshow.visualizationSettings.contact.show.surfaces = showSurfaces
        mbsShow.SolutionViewer()
    SCplate.visualizationSettings.openGL.light0.shadow = 0.3
    SCplate.visualizationSettings.contact.show.surfaces = showSurfaces
    mbsPlate.SolutionViewer() #the two-sided plate falling onto the plane

exu.Print('contactSurfaceSurfaceTest: failed checks:', failed)
result = failed + round(slide, 6)
exu.Print('solution of contactSurfaceSurfaceTest=', result)
exu.sys['testResult'] = result
