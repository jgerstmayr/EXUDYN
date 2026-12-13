#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  J2 plasticity of ObjectSolidFEM (#3550): MaterialSolidBasic with LawPlasticityJ2, the history of each
#           element in its NodeGenericData of dataNodeNumbers, which FEMmodel.CreateSolidFEM adds. (1) One data
#           node per element, of 7 values per integration point. (2) A unit cube of TET4 and of TET10 in uniaxial
#           stress, linearKinematics, loaded by a prescribed displacement in static steps and unloaded: the reaction
#           force on the loaded face and the stress output at a node, which includes the plastic strain, against the
#           analytic curve. (3) A quasi-static dynamic run with step reductions forced by a post-Newton user function:
#           the rejected steps leave no history, the final state is that of the analytic curve. (4) A plastic material
#           without data nodes is refused. The result is the number of failed checks plus the final stress.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-17
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import numpy as np
from exudyn.FEM import FEMmodel
from exudyn.FEM.nonlinear import CreateSolidFEM

testIsActive = exu.sys.get('testIsActive', False) #run alone: the SolutionViewer of the bar pulled beyond the yield stress

failed = 0  #the number of failed checks
def Check(condition, message):
    global failed
    if not condition:
        exu.Print('solidFEMPlasticityTest: FAILED: ' + message)
        failed += 1

E, nu, density = 1000., 0.3, 100.
yieldStress, H = 10., 100.

def Analytic(strains):
    """the uniaxial stress of linear isotropic hardening along the strain path, and the equivalent plastic strain"""
    stress, plastic, alpha, result = 0., 0., 0., []
    for eps in strains:
        trial = E*(eps - plastic)
        f = abs(trial) - (yieldStress + H*alpha)
        if f > 0:
            dgamma = f/(E + H)
            plastic += dgamma*np.sign(trial)
            alpha += dgamma
            trial = E*(eps - plastic)
        result.append(trial)
    return result, alpha

def Model(meshOrder, dataNodeNumbers=None, density=density):
    """the unit cube of 2 x 2 x 2 cells of TET4 or TET10, the faces x = 0, y = 0, z = 0 on symmetry conditions, the
    face x = 1 pulled by CoordinateConstraints"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    material = mbs.AddMaterial(MaterialSolidBasic(density=density, youngsModulus=E, poissonsRatio=nu,
                                                  plasticity=LawPlasticityJ2(yieldStress=yieldStress, hardeningModulus=H)))
    fem = FEMmodel()
    fem.CreateBlockMesh(size=[1, 1, 1], divisions=[2, 2, 2], elementType=('Tet4' if meshOrder == 1 else 'Tet10'))
    parameters = {} if dataNodeNumbers is None else {'dataNodeNumbers': dataNodeNumbers}
    [oMesh, nodes] = CreateSolidFEM(mbs, fem, material, linearKinematics=True, **parameters)
    mGround = mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=mbs.AddNode(NodePointGround()), coordinate=0))
    for k in range(3):
        for i in fem.GetNodesInPlane([0, 0, 0], list(np.eye(3)[k])):
            mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=k))]))
    loaded = [mbs.AddObject(CoordinateConstraint(markerNumbers=[mGround, mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nodes[i], coordinate=0))]))
              for i in fem.GetNodesInPlane([1, 0, 0], [1, 0, 0])]
    return SC, mbs, fem, oMesh, loaded

def StaticSettings():
    settings = exu.SimulationSettings()
    settings.solution.file.write = False
    settings.staticSolver.verboseMode = 0
    settings.linearSolver.solverType = exu.LinearSolverType.EigenSparse
    return settings

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(1), (2) the data nodes; uniaxial stress, loading and unloading
path = [0.004, 0.008, 0.012, 0.02, 0.03, 0.025, 0.02]
analytic, alphaAnalytic = Analytic(path)
for meshOrder in [1, 2]:
    SC, mbs, fem, oMesh, loaded = Model(meshOrder)
    dataNodes = mbs.GetObject(oMesh)['dataNodeNumbers']
    nPoints = 1 if meshOrder == 1 else 4
    mbs.Assemble()
    Check(len(dataNodes) == len(fem.GetSolidElements()) and all(len(mbs.GetNodeOutput(n, exu.OutputVariableType.Coordinates)) == 7*nPoints
          for n in dataNodes), 'one data node of 7 x ' + str(nPoints) + ' values per element, meshOrder ' + str(meshOrder))
    settings = StaticSettings()
    stresses, nodalStresses = [], []
    for strain in path:
        for c in loaded:
            mbs.SetObjectParameter(c, 'offset', strain)
        mbs.SolveStatic(settings)
        mbs.systemData.SetSystemState(mbs.systemData.GetSystemState(exu.ConfigurationType.Current), exu.ConfigurationType.Initial)
        stresses.append(-sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in loaded)) #Force acts on the ground (marker 0); the face has area 1
        nodalStresses.append(mbs.GetObjectOutputSuperElement(oMesh, exu.OutputVariableType.StressLocal, 0)[0])
    error = max(abs(s - a) for (s, a) in zip(stresses, analytic))
    errorNodal = max(abs(s - a) for (s, a) in zip(nodalStresses, analytic))
    exu.Print('meshOrder', meshOrder, ': stresses', np.round(stresses, 4), ', analytic', np.round(analytic, 4))
    Check(error < 1e-8, 'uniaxial reaction, meshOrder ' + str(meshOrder) + ': ' + str(error))
    Check(errorNodal < 1e-8, 'the stress output with the plastic strain, meshOrder ' + str(meshOrder) + ': ' + str(errorNodal))
    if meshOrder == 1:
        finalStress = stresses[-1]

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(3) quasi-static pulling in a dynamic run; three steps rejected by the post-Newton user function after their
#post-Newton step wrote the history
def Pulled(rejectSteps, endStrain=0.03):
    SC, mbs, fem, oMesh, loaded = Model(1, density=1e-4)
    for c in loaded:
        mbs.SetObjectParameter(c, 'offsetUserFunction', lambda mbs, t, itemNumber, lOffset: endStrain*t)
    rejected = []
    def PostNewton(mbs, t):
        if rejectSteps and t > 0.3 and len(rejected) < 3:
            rejected.append(t)
            return [1e3, 0.03] #an error above the tolerance and a smaller step: the step is repeated
        return [0, -1]
    mbs.SetPostNewtonUserFunction(PostNewton)
    mbs.Assemble()
    settings = StaticSettings()
    settings.solution.file.write = False
    settings.solution.storeInternal = not testIsActive #for the SolutionViewer
    settings.timeIntegration.endTime = 1
    settings.timeIntegration.numberOfSteps = 10
    settings.timeIntegration.verboseMode = 0
    settings.timeIntegration.adaptiveStep = True
    settings.timeIntegration.generalizedAlpha.spectralRadius = 0.5
    mbs.SolveDynamic(settings)
    force = -sum(mbs.GetObjectOutput(c, exu.OutputVariableType.Force) for c in loaded)
    alpha = mbs.GetNodeOutput(mbs.GetObject(oMesh)['dataNodeNumbers'][0], exu.OutputVariableType.Coordinates)[6]
    return force, alpha, rejected, SC, mbs

stressPulled, alphaPulled = Analytic([0.03])
for rejectSteps in [False, True]:
    force, alpha, rejected, SCpulled, mbsPulled = Pulled(rejectSteps)
    exu.Print('pulled, steps rejected at', np.round(rejected, 4), ': force', force, ', alpha', alpha)
    offGrid = rejectSteps and abs(10*rejected[1] - round(10*rejected[1])) > 1e-6 #a reduced step, not on the grid of 0.1
    Check(len(rejected) == (3 if rejectSteps else 0) and (offGrid or not rejectSteps), 'the steps were rejected: ' + str(rejected))
    Check(abs(force - stressPulled[0]) < 1e-5*stressPulled[0] and abs(alpha - alphaPulled) < 1e-6*alphaPulled,
          'the history after rejected steps ' + str(rejectSteps) + ': ' + str([force, alpha]))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#(4) plasticity without data nodes is refused
try:
    SC, mbs, fem, oMesh, loaded = Model(1, dataNodeNumbers=[])
    mbs.Assemble()
    Check(False, 'plasticity without dataNodeNumbers raises')
except Exception as e:
    Check('dataNodeNumbers' in str(e), 'the error names dataNodeNumbers: ' + str(e)[:200])

if not testIsActive: #the bar pulled beyond the yield stress, the equivalent stress as contour
    SCpulled.visualizationSettings.contour.outputVariable = exu.OutputVariableType.StressLocal
    SCpulled.visualizationSettings.contour.outputVariableComponent = 0
    mbsPulled.SolutionViewer()

exu.Print('solidFEMPlasticityTest: failed checks:', failed)
result = failed + round(finalStress, 8)
exu.Print('solution of solidFEMPlasticityTest=', result)
exu.sys['testResult'] = result
