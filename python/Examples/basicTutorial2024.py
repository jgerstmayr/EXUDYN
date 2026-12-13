#++++++++++++++++++++++++++++++++
#author: Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
#AI-use: Modified by Anthropic Claude Code
#data:   2024-02-15
#++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.utilities import * #includes itemInterface and rigidBodyUtilities
import exudyn.graphics as graphics

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#++++++++++++++++++++++++++++++++++

oGround = mbs.CreateGround() #[0,0,0]

oMass = mbs.CreateMassPoint(name='HeavyMass',
                            referencePosition=[2,0,0],
                            mass=12,
                            gravity=[0,-9.81,0],
                            drawSize=0.2,
                            color=graphics.color.red)

oSD = mbs.CreateSpringDamper(itemNumbers=[oGround, oMass],
                             stiffness=500,
                             damping=10,
                             drawSize=0.1)

mbs.Assemble()

SC.visualizationSettings.nodes.drawSimplified = False
SC.visualizationSettings.view0.scene.drawWorldBasis = True

tEnd = 10
stepSize = 0.02 #smaller gives more accurate results

simulationSettings = exu.SimulationSettings()
simulationSettings.timeIntegration.verboseMode = 1
simulationSettings.timeIntegration.endTime = tEnd
simulationSettings.timeIntegration.numberOfSteps = int(tEnd/stepSize)

mbs.SolveDynamic(simulationSettings=simulationSettings)

mbs.SolutionViewer()

