#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  exudyn.geometry: from an assembly to a multibody model. A double pendulum built in the script as an
#           assembly of parts - two bearing blocks, a shaft with a pressed-on arm and a pin, a link on the pin, a bob
#           in a socket of the link, the bearings with radial clearance; ContactPairs finds where the parts touch and
#           suggests the couplings, CreateMultibodyModel makes one rigid body of the tied parts, fixes the bearing
#           blocks and adds the revolute and spherical joints; the pendulum swings under gravity. Give a STEP file
#           of an assembly and the name of its fixed parts as arguments to use it instead, with the couplings
#           preselected for machines with rotating shafts:
#           python geometryAssemblyPendulum.py myAssembly.step "Base*"
#           Needs netgen.occ: pip install netgen-mesher.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import sys
import exudyn as exu
import netgen.occ #noqa: F401 - exudyn.geometry needs netgen.occ
import exudyn.geometry as eg

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the assembly, in meters
if len(sys.argv) > 2 and sys.argv[1].lower().endswith(('.step', '.stp')):
    asm = eg.ImportSTEP(sys.argv[1])
    ground = sys.argv[2]   #the names of the fixed parts, with wildcards
    gravity = [0, 0, -9.81]
    couplings = 'machine'  #shafts in bearings drawn as one solid rotate, screws in clearance holes are tied
else:
    r, c = 0.01, 0.0002    #the radius of the shaft, the radial clearance of the bearings
    xAxis = [1, 0, 0]
    def Block(x0, name):
        """a bearing block with a bore of radius r + c along x"""
        return eg.Box([x0, -0.02, -0.02], [x0 + 0.02, 0.02, 0.02], name=name) - eg.Cylinder([x0, 0, 0], xAxis, r + c, 0.02)
    shaft = eg.Cylinder([-0.07, 0, 0], xAxis, r, 0.14, name='shaft')
    arm = eg.Box([-0.01, -0.015, -0.15], [0.01, 0.015, 0.015], name='arm') - eg.Cylinder([-0.01, 0, 0], xAxis, r, 0.02)
    pin = eg.Cylinder([0.01, 0, -0.13], xAxis, 0.005, 0.035, name='pin')     #its end face on the side of the arm
    link = (eg.Box([0.02, -0.01, -0.27], [0.04, 0.01, -0.12], name='link')
            - eg.Cylinder([0.02, 0, -0.13], xAxis, 0.005 + c, 0.02)         #the bore on the pin, with clearance
            - eg.Sphere([0.03, 0, -0.27], 0.0081))                           #the socket of the bob, with clearance
    bob = eg.Sphere([0.03, 0, -0.27], 0.008, name='bob') + eg.Cylinder([0.03, 0, -0.27], [0, 0, -1], 0.003, 0.06)
    asm = eg.Assembly([Block(-0.06, 'baseLeft'), Block(0.04, 'baseRight'), shaft, arm, pin, link, bob],
                      name='pendulum')
    ground = 'base*'
    gravity = [0, -9.81, 0] #across the hanging pendulum, so that it swings
    couplings = None        #the suggestions: 'tie' for pressed parts, 'revolute' for the seats with clearance

print(asm.Describe(maxLines=10))

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#where the parts touch, with a suggested coupling
pairs = asm.ContactPairs(clearance=0.0005, couplings=couplings)
print(asm.DescribePairs(pairs))
#a suggestion is changed in the script, e.g. a bearing modeled with equal radii in CAD:
#    pairs[3]['coupling'] = 'revolute'

#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
#the multibody model: a rigid body per group of tied parts, the bearing blocks fixed, a joint per two bodies
SC = exu.SystemContainer()
mbs = SC.AddSystem()
model = eg.CreateMultibodyModel(mbs, asm, density=7850., pairs=pairs, ground=ground, gravity=gravity)
print(model['text'])
mbs.Assemble()

simulationSettings = exu.SimulationSettings()
tEnd, h = 2., 1e-3
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/h)
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.newton.useModifiedNewton = True
simulationSettings.solution.file.write = False
simulationSettings.timeIntegration.realtime.active = True

SC.visualizationSettings.loads.show = False
SC.visualizationSettings.connectors.show = False
SC.visualizationSettings.openGL.multiSampling = 4

SC.renderer.Start()
SC.renderer.DoIdleTasks()   #press space to start
mbs.SolveDynamic(simulationSettings)
SC.renderer.DoIdleTasks()
SC.renderer.Stop()
