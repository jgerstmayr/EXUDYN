
(sec-mainsystemextensions-solutionviewer)=
#### Function: SolutionViewer

[`SolutionViewer(mainSystem, solution = None, rowIncrement = 1, timeout = 0.04, runOnStart = True, runMode = 2, fontSize = 12, title = '', checkRenderEngineStopFlag = True, windowSize = None, callPreStepUserFunction = False) -> None`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/interactive.py#L1098)

- **function description**: open interactive dialog and visulation (animate) solution of mbs.GetSolutionData() or loaded with LoadSolutionFile(...); Change slider 'Increment' to change the automatic increment of time frames; Change mode between continuous run, one cycle (fits perfect for animation recording) or 'Static' (to change Solution steps manually with the mouse); update period also lets you change the speed of animation; Press Run / Stop button to start/stop interactive mode (updating of grpahics) - NOTE that this function is added to MainSystem via Python function SolutionViewer.
- **input**:
  - `mainSystem`: the system used for visualization of solution (solution is loaded into visualization state of that system)
  - `solution`: solution dictionary of mbs.GetSolutionData() or exudyn.utilities.LoadSolutionFile(...); will be played from first to last row; if solution==None, it takes mbs.GetSolutionData(): the solution of the previous simulation kept in memory (simulationSettings.solution.storeInternal), else its solution file
  - `rowIncrement`: can be set larger than 1 in order to skip solution frames: e.g. rowIncrement=10 visualizes every 10th row (frame)
  - `timeout`: in seconds is used between frames in order to limit the speed of animation; e.g. use timeout=0.04 to achieve approximately 25 frames per second
  - `runOnStart`: immediately go into 'Run' mode
  - `runMode`: 0=continuous run, 1=one cycle, 2=static (use slider/mouse to vary time steps)
  - `fontSize`: define font size for labels in InteractiveDialog
  - `title`: if empty, it uses default; otherwise define specific title
  - `checkRenderEngineStopFlag`: if True, stopping renderer (pressing Q or Escape) also causes stopping the interactive dialog
  - `windowSize`: [width, height] of the dialog in pixels; None gives the size stored in ~/.exudyn/config.json, or the size of the layout
  - `callPreStepUserFunction`: if True, the PreStepUserFunction of mainSystem is called with the time of each shown solution step before it is drawn; it may move graphics or set prescribed values (e.g. the reference position of a ground object), as it does in the simulation
- **output**: (type: None) updates current visualization state, renders the scene continuously (after pressing button 'Run'); the space key starts in 'Continuous run' and stops in 'Static'

*example*:

```python
  #the solution of the previous simulation, kept in memory with simulationSettings.solution.storeInternal = True
  #or written to its solution file
  mbs.SolutionViewer()
  #a solution file of the same model
  sol = LoadSolutionFile('solution/coordinatesSolution.txt') #the default solution file
  mbs.SolutionViewer(sol) #call via MainSystem
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`addPrismaticJoint.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/addPrismaticJoint.py) (Ex), [`addRevoluteJoint.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/addRevoluteJoint.py) (Ex), [`ANCFcableCantilevered.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFcableCantilevered.py) (Ex), [`ANCFrotatingCable2D.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFrotatingCable2D.py) (Ex), [`ANCFslidingJoint.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFslidingJoint.py) (Ex), [`ACFtest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/ACFtest.py) (TM), [`actuatorLoadsCraneTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/actuatorLoadsCraneTest.py) (TM), [`ANCFBeam3NodeTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeam3NodeTest.py) (TM), ...


(sec-mainsystemextensions-plotsensor)=
#### Function: PlotSensor

[`PlotSensor(mbs, sensorNumbers = [], components = 0, xLabel = None, yLabel = None, labels = [], colorCodeOffset = 0, newFigure = True, closeAll = False, componentsX = [], title = '', figureName = '', fontSize = None, colors = None, lineStyles = None, lineWidths = None, markerStyles = None, markerSizes = None, markerDensity = None, rangeX = [], rangeY = [], majorTicksX = None, majorTicksY = None, offsets = [], factors = [], subPlot = [], sizeInches = None, fileName = '', useXYZcomponents = True, legendArgs = None, **kwargs) -> list`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/plot.py#L373)

- **function description**: Helper function for direct and easy visualization of sensor outputs, without need for loading text files, etc.; PlotSensor can be used to simply plot, e.g., the measured x-Position over time in a figure. PlotSensor provides an interface to matplotlib (which needs to be installed). Default values of many function arguments can be changed using the exudyn.plot function PlotSensorDefaults(), see there for usage. - NOTE that this function is added to MainSystem via Python function PlotSensor.
- **input**:
  - `mbs`: must be a valid MainSystem (mbs)
  - `sensorNumbers`: consists of one or a list of sensor numbers (type SensorIndex or int) as returned by the mbs function AddSensor(...); sensors need to set writeToFile=True and/or storeInternal=True for PlotSensor to work; alternatively, it may contain FILENAMES (incl. path) to stored sensor or solution files OR a numpy array instead of sensor numbers; the format of data (file or numpy array) must contain per row the time and according solution values in columns; if components is a list and sensorNumbers is a scalar, sensorNumbers is adjusted automatically to the components
  - `components`: consists of one or a list of components according to the component of the sensor to be plotted at y-axis; if components is a list and sensorNumbers is a scalar, sensorNumbers is adjusted automatically to the components; as always, components are zero-based, meaning 0=X, 1=Y, etc.; for regular sensor files, time will be component=-1; to show the norm (e.g., of a force vector), use component=[plot.componentNorm] for according sensors; norm will consider all values of sensor except time (for 3D force, it will be $\sqrt{f_0^2+f_1^2+f_2^2}$); offsets and factors are mapped on norm (plot value=factor*(norm(values) + offset) ), not on component values
  - `componentsX`: default componentsX=[] uses time in files; otherwise provide componentsX as list of components (or scalar) representing x components of sensors in plotted curves; DON'T forget to change xLabel accordingly! Using componentsX=[...] with a list of column indices specifies the respective columns used for the x-coordinates in all sensors; by default, values are plotted against the first column in the files, which is time; according to counting in PlotSensor, this represents componentX=-1; plotting y over x in a position sensor thus reads: components=[1], componentsX=[0]; plotting time over x reads: components=[-1], componentsX=[0]; the default value reads componentsX=[-1,-1,...]
  - `xLabel`: string for text at x-axis
  - `yLabel`: string for text at y-axis (default: None==> label is automatically computed from sensor value types)
  - `labels`: string (for one sensor) or list of strings (according to number of sensors resp. components) representing the labels used in legend; if labels=[], automatically generated legend is used: the name of the sensor with its output variable and component, or with the name of the component if the sensor has componentNames
  - `legendArgs`: if string or tuple of floats, they are used for the loc arg of matplotlib legend; if dict, the replace all args of legend
  - `rangeX`: default rangeX=[]: computes range automatically; otherwise use rangeX to set range (limits) for x-axis provided as sorted list of two floats, e.g., rangeX=[0,4]
  - `rangeY`: default rangeY=[]: computes range automatically; otherwise use rangeY to set range (limits) for y-axis provided as sorted list of two floats, e.g., rangeY=[-1,1]
  - `figureName`: optional name for figure, if newFigure=True
  - `fontSize`: change general fontsize of axis, labels, etc. (matplotlib default is 12, default in PlotSensor: 16)
  - `title`: optional string representing plot title
  - `offsets`: provide as scalar, list of scalars (per sensor) or list of 2D numpy.arrays (per sensor, having same rows/columns as sensor data; in this case it will also influence x-axis if componentsX is different from -1) to add offset to each sensor output; for an original value fOrig, the new value reads fNew = factor*(fOrig+offset); for offset provided as numpy array (with same time values), the 'time' column is ignored in the offset computation; can be used to compute difference of sensors; if offsets=[], no offset is used
  - `factors`: provide as scalar or list (per sensor) to add factor to each sensor output; for an original value fOrig, the new value reads fNew = factor*(fOrig+offset); if factor=[], no factor is used
  - `majorTicksX`: number of major ticks on x-axis; default: 10
  - `majorTicksY`: number of major ticks on y-axis; default: 10
  - `colorCodeOffset`: int offset for color code, color codes going from 0 to 27 (see PlotLineCode(...)); automatic line/color codes are used if no colors and lineStyles are used
  - `colors`: color is automatically selected from colorCodeOffset if colors=[]; otherwise chose from 'b', 'g', 'r', 'c', 'm', 'y', 'k' and many other colors see https://matplotlib.org/stable/gallery/color/named_colors.html
  - `lineStyles`: line style is automatically selected from colorCodeOffset if lineStyles=[]; otherwise define for all lines with string or with list of strings, chosing from '-', '--', '-.', ':', or ''
  - `lineWidths`: float to define line width by float (default=1); either use single float for all sensors or list of floats with length >= number of sensors
  - `markerStyles`: if different from [], marker styles are defined as list of marker style strings or single string for one sensor; chose from '.', 'o', 'x', '+' ... check listMarkerStylesFilled and listMarkerStyles in exudyn.plot and see https://matplotlib.org/stable/api/markers_api.html ; ADD a space to markers to make them empty (transparent), e.g. 'o ' will create an empty circle
  - `markerSizes`: float to define marker size by float (default=6); either use single float for all sensors or list of floats with length >= number of sensors
  - `markerDensity`: if int, it defines approx. the total number of markers used along each graph; if float, this defines the distance of markers relative to the diagonal of the plot (default=0.08); if None, it adds a marker to every data point if marker style is specified for sensor
  - `newFigure`: if True, a new matplotlib.pyplot figure is created; otherwise, existing figures are overwritten
  - `subPlot`: given as list [nx, ny, position] with nx, ny being the number of subplots in x and y direction (nx=cols, ny=rows), and position in [1,..., nx*ny] gives the position in the subplots; use the same structure for first PlotSensor (with newFigure=True) and all subsequent PlotSensor calls with newFigure=False, which creates the according subplots; default=[](no subplots)
  - `sizeInches`: given as list [sizeX, sizeY] with the sizes per (sub)plot given in inches; default: [6.4, 4.8]; in case of sub plots, the total size of the figure is computed from nx*sizeInches[0] and ny*sizeInches[1]
  - `fileName`: if this string is non-empty, figure will be saved to given path and filename (use figName.pdf to safe as PDF or figName.png to save as PNG image); use matplotlib.use('Agg') in order not to open figures if you just want to save them
  - `useXYZcomponents`: of True, it will use X, Y and Z for sensor components, e.g., measuring Position, Velocity, etc. wherever possible
  - `closeAll`: if True, close all figures before opening new one (do this only in first PlotSensor command!) [*kwargs]:
  - `minorTicksXon`: if True, turn minor ticks for x-axis on
  - `minorTicksYon`: if True, turn minor ticks for y-axis on
  - `logScaleX`: use log scale for x-axis
  - `logScaleY`: use log scale for y-axis
  - `fileCommentChar`: if exists, defines the comment character in files (#, %, ...)
  - `fileDelimiterChar`: if exists, defines the character indicating the columns for data (',', ' ', ';', ...)
- **output**: (type: [Any, Any, Any, Any]) plots the sensor data; returns [plt, fig, ax, line] in which plt is matplotlib.pyplot, fig is the figure (or None), ax is the axis (or None) and line is the return value of plt.plot (or None) which could be changed hereafter
- **notes**: adjust default values by modifying the variables exudyn.plot.plotSensorDefault..., e.g., exudyn.plot.plotSensorDefaultFontSize

*example*:

```python
  #assume to have some position-based nodes 0 and 1:
  s0=mbs.AddSensor(SensorNode(nodeNumber=0, fileName='s0.txt',
                              outputVariableType=exu.OutputVariableType.Position))
  s1=mbs.AddSensor(SensorNode(nodeNumber=1, fileName='s1.txt',
                              outputVariableType=exu.OutputVariableType.Position))
  mbs.PlotSensor(s0, 0) #plot x-coordinate
  #plot x for s0 and z for s1:
  mbs.PlotSensor(sensorNumbers=[s0,s1], components=[0,2], yLabel='this is the position in meter')
  mbs.PlotSensor(sensorNumbers=s0, components=plot.componentNorm) #norm of position
  mbs.PlotSensor(sensorNumbers=s0, components=[0,1,2], factors=1000., title='Answers to the big questions')
  mbs.PlotSensor(sensorNumbers=s0, components=[0,1,2,3],
             yLabel='Coordantes with offset 1\nand scaled with $\\frac{1}{1000}$',
             factors=1e-3, offsets=1,fontSize=12, closeAll=True)
  #assume to have body sensor sBody, marker sensor sMarker:
  mbs.PlotSensor(sensorNumbers=[sBody]*3+[sMarker]*3, components=[0,1,2,0,1,2],
             colorCodeOffset=3, newFigure=False, fontSize=10,
             yLabel='Rotation $\\alpha, \\beta, \\gamma$ and\n Position $x,y,z$',
             title='compare marker and body sensor')
  #assume having file plotSensorNode.txt:
  mbs.PlotSensor(sensorNumbers=[s0]*3+ [filedir+'plotSensorNode.txt']*3,
             components=[0,1,2]*2)
  #plot y over x:
  mbs.PlotSensor(sensorNumbers=s0, componentsX=[0], components=[1], xLabel='x-Position', yLabel='y-Position')
  #for further examples, see also Examples/plotSensorExamples.py
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`ANCFALEtest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFALEtest.py) (Ex), [`beltDriveALE.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/beltDriveALE.py) (Ex), [`beltDriveReevingSystem.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/beltDriveReevingSystem.py) (Ex), [`beltDrivesComparison.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/beltDrivesComparison.py) (Ex), [`bicycleIftommBenchmark.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/bicycleIftommBenchmark.py) (Ex), [`ACFtest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/ACFtest.py) (TM), [`ANCFbeltDrive.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/contact/ANCFbeltDrive.py) (TM), [`ANCFCableBeamDampingTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFCableBeamDampingTest.py) (TM), ...


(sec-mainsystemextensions-solvestatic)=
#### Function: SolveStatic

[`SolveStatic(mbs, simulationSettings = None, updateInitialValues = False, storeSolver = True, showHints = False, showCausingItems = True, autoAssemble = True) -> bool`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L158)

- **function description**: solves the static mbs problem using simulationSettings; see MainSolverStatic, {ref}`sec-mainsolverstatic`, for further details of the static solver; mbs.SolveStatic(...) calls this function - NOTE that this function is added to MainSystem via Python function SolveStatic.
- **input**:
  - `mbs`: the MainSystem containing the assembled system; note that mbs may be changed upon several runs of this function
  - `simulationSettings`: specific simulation settings out of exu.SimulationSettings(), as described in {ref}`sec-solutionsettings`; use options for newton, discontinuous settings, etc., from staticSolver sub-items
  - `updateInitialValues`: if True, the results are written to initial values, such at a consecutive simulation uses the results of this simulation as the initial values of the next simulation
  - `storeSolver`: if True, the staticSolver object is stored in the mbs.sys dictionary as mbs.sys['staticSolver'], and simulationSettings are stored as mbs.sys['simulationSettings']
  - `showHints`: show additional hints, if solver fails
  - `showCausingItems`: if linear solver fails, this option helps to identify objects, etc. which are related to a singularity in the linearized system matrix
  - `autoAssemble`: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
- **output**: (type: bool) returns True, if successful, False if fails; if storeSolver = True, mbs.sys contains staticSolver, which allows to investigate solver problems (see {ref}`sec-solversubstructures` and the items described in {ref}`sec-mainsolverstatic`)

*example*:

```python
  import exudyn as exu
  from exudyn.itemInterface import *
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #create simple system:
  ground = mbs.AddObject(ObjectGround())
  mbs.AddNode(NodePoint())
  body = mbs.AddObject(MassPoint(mass=1, nodeNumber=0))
  m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground))
  m1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
  mbs.AddObject(CartesianSpringDamper(markerNumbers=[m0,m1], stiffness=[100,100,100]))
  mbs.AddLoad(LoadForceVector(markerNumber=m1, loadVector=[10,10,10]))
  mbs.Assemble()
  simulationSettings = exu.SimulationSettings()
  simulationSettings.timeIntegration.endTime = 10
  success = mbs.SolveStatic(simulationSettings, storeSolver = True)
  exu.Print("success =", success)
  exu.Print("iterations = ", mbs.sys['staticSolver'].it)
  exu.Print("pos=", mbs.GetObjectOutputBody(body,localPosition=[0,0,0],
        variableType=exu.OutputVariableType.Position))
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`3SpringsDistance.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/3SpringsDistance.py) (Ex), [`ALEANCFpipe.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ALEANCFpipe.py) (Ex), [`ANCFALEtest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFALEtest.py) (Ex), [`ANCFcantileverTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFcantileverTest.py) (Ex), [`ANCFcontactCircle.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFcontactCircle.py) (Ex), [`accessFunctionsTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/system/accessFunctionsTest.py) (TM), [`ANCFBeam3NodeTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeam3NodeTest.py) (TM), [`ANCFBeamGeometricallyExactComparisonTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeamGeometricallyExactComparisonTest.py) (TM), ...


(sec-mainsystemextensions-solvekinematic)=
#### Function: SolveKinematic

[`SolveKinematic(mbs, simulationSettings = None, outputs = None, drives = None, actuators = None, servoConstraints = None, checkDegreeOfFreedom = True, updateInitialValues = False, storeSolver = True, showHints = False, showCausingItems = True, autoAssemble = True) -> dict`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L273)

- **function description**: the motion of mbs prescribed by its constraints with time functions (drives), by the kinematic solver MainSolverKinematic: at the time points of simulationSettings.kinematicSolver the positions, the velocities, the accelerations and the forces of the constraints - in the state, so that sensors, the solution file and the renderer show them, and for the outputs as arrays; see {ref}`sec-kinematicsolversettings` and the section kinematic solver of the manual (solver.md); coordinates that no drive prescribes follow the static equilibrium of their springs (flexible components); a coordinate held by neither a constraint nor a stiffness stops the solver - NOTE that this function is added to MainSystem via Python function SolveKinematic.
- **input**:
  - `mbs`: the MainSystem; it is assembled if needed (autoAssemble)
  - `simulationSettings`: exu.SimulationSettings(); its kinematicSolver sets the time points (startTime, endTime, numberOfSteps), the accelerations (computeAccelerations), the Newton method and the difference step; its solution the files
  - `outputs`: None or a list of the measured quantities: sensor numbers, or dicts with 'sensor', or 'marker' and 'variableType' (an exu.OutputVariableType of mbs.GetMarkerOutput), and optionally 'components' (a list of the components) and 'name' (the name of the channel)
  - `drives`: None or a list of the drives for the transmission ratios: constraint numbers with a time function, or dicts with 'constraint' and 'component' (the row among the algebraic equations of the constraint, default 0)
  - `actuators`: None or a list of load numbers whose magnitudes are computed at each time point, as in mbs.ComputeActuatorLoads; needs servoConstraints
  - `servoConstraints`: None or a list of the constraint numbers whose motion is prescribed but whose forces are not applied (as in mbs.ComputeActuatorLoads); needs actuators
  - `checkDegreeOfFreedom`: if True, mbs.ComputeSystemDegreeOfFreedom checks the model before the run - redundant constraints raise exudyn.ModelError -, and a failed run names the degree of freedom; the check uses dense matrices: set False for large models
  - `updateInitialValues`: if True, the state of the last time point becomes the initial state of mbs
  - `storeSolver`: if True, the solver is stored in mbs.sys['kinematicSolver'] and the settings in mbs.sys['simulationSettings']
  - `showHints`: show additional hints, if the solver fails
  - `showCausingItems`: name the items of a singular Jacobian, if the solver fails
  - `autoAssemble`: if True and mbs.systemIsConsistent is False, mbs.Assemble() is called first
- **output**: (type: dict) 'time' (the time points, $n+1$ values), and with outputs 'outputs' (an array with one row per time point and one column per channel, a channel being one component of an output) and 'outputNames' (the names of the channels, e.g. 'slider.Position.x'), with drives 'transmissionRatios' (an array of the time points x the channels x the drives: the velocity of a channel per unit rate of the offset of a drive, NaN for channels that are no velocity - Velocity, AngularVelocity, AngularVelocityLocal, Coordinates_t) and 'driveNames', and with actuators 'actuatorLoads' (one row per time point, one column per actuator) and 'actuatorResidual' (per time point the residual of mbs.ComputeActuatorLoads; zero when the actuators produce the motion); during the run, mbs.sys['actuatorLoads'] holds the dict of mbs.ComputeActuatorLoads of the current time point, e.g. for a SensorUserFunction; a failed run raises exudyn.SolverError with the time, the solution file and the sensors hold the time points before

*example*:

```python
  import exudyn as exu
  from exudyn.utilities import *
  import numpy as np
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #a mass point on a rod of length 1, its x-coordinate driven
  oGround = mbs.AddObject(ObjectGround())
  nPoint = mbs.AddNode(NodePoint2D(referenceCoordinates=[0, -1]))
  mbs.AddObject(MassPoint2D(mass=1, nodeNumber=nPoint))
  mGround = mbs.AddMarker(MarkerBodyPosition(bodyNumber=oGround))
  mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
  mbs.AddObject(DistanceConstraint(markerNumbers=[mGround, mPoint], distance=1))
  nGround = mbs.AddNode(NodePointGround())
  mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                    mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=0))],
                                     offsetUserFunction=lambda mbs, t, itemNumber, offset: 0.5*np.sin(t)))
  mbs.Assemble()
  simulationSettings = exu.SimulationSettings()
  simulationSettings.kinematicSolver.endTime = 2
  simulationSettings.kinematicSolver.numberOfSteps = 20
  result = mbs.SolveKinematic(simulationSettings, outputs=[{'marker': mPoint, 'variableType': exu.OutputVariableType.Velocity}])
  exu.Print(result['outputNames'], result['outputs'][-1])
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`kinematicSolverFlexibleMechanism.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/kinematicSolverFlexibleMechanism.py) (Ex), [`kinematicSolverRigidMechanism.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/kinematicSolverRigidMechanism.py) (Ex), [`parallelMechanismActuatorLoads.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/parallelMechanismActuatorLoads.py) (Ex), [`actuatorLoadsCraneTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/actuatorLoadsCraneTest.py) (TM), [`kinematicSolverCompliantTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/kinematicSolverCompliantTest.py) (TM), [`kinematicSolverMassPointTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/kinematicSolverMassPointTest.py) (TM), [`kinematicSolverRefusalsTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/kinematicSolverRefusalsTest.py) (TM), [`kinematicSolverRobotTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/kinematicSolverRobotTest.py) (TM), ...


(sec-mainsystemextensions-computeactuatorloads)=
#### Function: ComputeActuatorLoads

[`ComputeActuatorLoads(mbs, actuators, servoConstraints = None, simulationSettings = None, autoAssemble = True) -> dict`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L619)

- **function description**: the magnitudes of actuator loads that produce the motion of the current state (inverse dynamics with actuators that act elsewhere than the prescribed motion): the motion is prescribed by servo constraints - constraints with time functions, e.g. on the position of a crane load -, whose multipliers are no forces of the model; the actuators are loads whose magnitudes are unknown. The equations of motion M q_tt + C_s,q^T lambda_s = f + B u are solved by least squares for the actuator magnitudes u and the multipliers lambda_s of the other (structural) constraints, at the positions, velocities and accelerations of the current state, e.g. after mbs.SolveKinematic, which computes them at each time point with its arguments actuators and servoConstraints. The columns of B are the changes of the forces when the load vector of an actuator goes from zero to its value: a load user function must be linear in the load vector it receives (e.g. its first component times a direction); dense matrices, the ODE2 coordinates only; constraints whose algebraic coordinates are no multipliers (JointSliding2D, JointALEMoving2D) raise a ValueError - NOTE that this function is added to MainSystem via Python function ComputeActuatorLoads.
- **input**:
  - `mbs`: the MainSystem; it is assembled if needed (autoAssemble)
  - `actuators`: a list of load numbers (or dicts {'load': n}); the load vector ('loadVector', or 'load' of a LoadCoordinate) gives the direction and the unit of the actuator, whose magnitude is computed
  - `servoConstraints`: a list of constraint numbers whose motion is prescribed but whose forces are not applied; their rows are left out
  - `simulationSettings`: exu.SimulationSettings(); its parallel.numberOfThreads is used
  - `autoAssemble`: if True and mbs.systemIsConsistent is False, mbs.Assemble() is called first
- **output**: (type: dict) 'actuatorLoads' (the magnitudes, one per actuator, in units of its load vector), 'multipliers' (the vector of the algebraic coordinates with the multipliers of the structural constraints and zero in the rows of the servo constraints), 'residual' (the norm of the residual of the least-squares solve: zero if the actuators produce the motion), 'rank' (of the matrix [C_s,q^T, -B]; smaller than its number of columns for redundant actuators, which get the loads of least norm)

*example*:

```python
  import exudyn as exu
  from exudyn.utilities import *
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #a mass point moved along x by a prescribed motion; a force in x is the actuator
  nGround = mbs.AddNode(NodePointGround())
  nPoint = mbs.AddNode(NodePoint(referenceCoordinates=[0, 0, 0]))
  mbs.AddObject(MassPoint(mass=2, nodeNumber=nPoint))
  mPoint = mbs.AddMarker(MarkerNodePosition(nodeNumber=nPoint))
  lForce = mbs.AddLoad(LoadForceVector(markerNumber=mPoint, loadVector=[1, 0, 0]))
  oServo = mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                             mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=0))],
                                              offsetUserFunction=lambda mbs, t, itemNumber, offset: t**2))
  for k in [1, 2]:
      mbs.AddObject(CoordinateConstraint(markerNumbers=[mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nGround, coordinate=0)),
                                                        mbs.AddMarker(MarkerNodeCoordinate(nodeNumber=nPoint, coordinate=k))]))
  mbs.Assemble()
  simulationSettings = exu.SimulationSettings()
  simulationSettings.kinematicSolver.endTime = 1
  result = mbs.SolveKinematic(simulationSettings, actuators=[lForce], servoConstraints=[oServo])
  exu.Print(result['actuatorLoads'][-1]) #mass 2 times acceleration 2: 4
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`actuatorLoadsCraneTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/actuatorLoadsCraneTest.py) (TM)


(sec-mainsystemextensions-solvedynamic)=
#### Function: SolveDynamic

[`SolveDynamic(mbs, simulationSettings = None, solverType = None, updateInitialValues = False, storeSolver = True, showHints = False, showCausingItems = True, autoAssemble = True, index2CheckConstraints = True) -> bool`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L673)

- **function description**: solves the dynamic mbs problem using simulationSettings and solver type; see MainSolverImplicitSecondOrder, {ref}`sec-mainsolverimplicitsecondorder`, for further details of the dynamic solver; mbs.SolveDynamic(...) calls this function - NOTE that this function is added to MainSystem via Python function SolveDynamic.
- **input**:
  - `mbs`: the MainSystem containing the assembled system; note that mbs may be changed upon several runs of this function
  - `simulationSettings`: specific simulation settings out of exu.SimulationSettings(), as described in {ref}`sec-solutionsettings`; use options for newton, discontinuous settings, etc., from timeIntegration; therein, implicit second order solvers use settings from generalizedAlpha and explict solvers from explicit; be careful with settings, as the influence accuracy (step size!), convergence and performance (see special {ref}`sec-overview-basics-speedup`)
  - `solverType`: an exudyn.DynamicSolverType for this run, which takes the place of simulationSettings.timeIntegration.solverType while the solver runs and is set back afterwards; None (default): the solver given by simulationSettings.timeIntegration.solverType (default GeneralizedAlpha)
  - `updateInitialValues`: if True, the results are written to initial values, such at a consecutive simulation uses the results of this simulation as the initial values of the next simulation
  - `storeSolver`: if True, the dynamicSolver object is stored in the mbs.sys dictionary as mbs.sys['dynamicSolver'], and simulationSettings are stored as mbs.sys['simulationSettings']
  - `showHints`: show additional hints, if solver fails
  - `showCausingItems`: if linear solver fails, this option helps to identify objects, etc. which are related to a singularity in the linearized system matrix
  - `autoAssemble`: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
  - `index2CheckConstraints`: if True, the solver TrapezoidalIndex2, whose velocity-level (index 2) constraints let the positions drift, checks the drift of the position-level constraints during this run, as timeIntegration.generalizedAlpha.checkConstraintDrift = True does, and stops above constraintDriftTolerance
- **output**: (type: bool) returns True, if successful, False if fails; if storeSolver = True, mbs.sys contains dynamicSolver, which allows to investigate solver problems (see {ref}`sec-solversubstructures` and the items described in {ref}`sec-mainsolverimplicitsecondorder`)

*example*:

```python
  import exudyn as exu
  from exudyn.itemInterface import *
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #create simple system:
  ground = mbs.AddObject(ObjectGround())
  mbs.AddNode(NodePoint())
  body = mbs.AddObject(MassPoint(mass=1, nodeNumber=0))
  m0 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=ground))
  m1 = mbs.AddMarker(MarkerBodyPosition(bodyNumber=body))
  mbs.AddObject(CartesianSpringDamper(markerNumbers=[m0,m1], stiffness=[100,100,100]))
  mbs.AddLoad(LoadForceVector(markerNumber=m1, loadVector=[10,10,10]))
  #
  mbs.Assemble()
  simulationSettings = exu.SimulationSettings()
  simulationSettings.timeIntegration.endTime = 10
  success = mbs.SolveDynamic(simulationSettings, storeSolver = True)
  exu.Print("success =", success)
  exu.Print("iterations = ", mbs.sys['dynamicSolver'].it)
  exu.Print("pos=", mbs.GetObjectOutputBody(body,localPosition=[0,0,0],
        variableType=exu.OutputVariableType.Position))
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`3SpringsDistance.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/3SpringsDistance.py) (Ex), [`addPrismaticJoint.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/addPrismaticJoint.py) (Ex), [`addRevoluteJoint.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/addRevoluteJoint.py) (Ex), [`ALEANCFpipe.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ALEANCFpipe.py) (Ex), [`ANCFALEtest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/ANCFALEtest.py) (Ex), [`abaqusImportTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/abaqusImportTest.py) (TM), [`accessFunctionsTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/system/accessFunctionsTest.py) (TM), [`ACFtest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/ACFtest.py) (TM), ...


(sec-mainsystemextensions-computelinearizedsystem)=
#### Function: ComputeLinearizedSystem

[`ComputeLinearizedSystem(mbs, simulationSettings = None, projectIntoConstraintNullspace = False, singularValuesTolerance = 1e-12, returnConstraintJacobian = False, returnConstraintNullspace = False, autoAssemble = True, useSparseMatrices = False, computeAtStaticEquilibrium = False) -> list`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L1032)

- **function description**: compute the linearized equations M ddq + D dq_t + K dq = 0 of the ODE2 part of mbs; the constraints are included on request: returnConstraintJacobian gives C = C_q^T (nODE2 x nAE), returnConstraintNullspace the basis N (nDOF x nODE2) of the motions the constraints allow, q = N^T z, and projectIntoConstraintNullspace the reduced matrices N M N^T, N K N^T, N D N^T - the reduced coordinates z are not unique (any orthonormal basis of the null space), so they are meaningful only together with N; without these flags a system with constraints gives a warning; position-level constraints only, for velocity-level (nonholonomic) constraints see ComputeLinearizedMotion; for the eigenvalues see ComputeODE2Eigenvalues; the linearization is done at the initial state of the mbs, where the loads are not applied: with staticSolver.computeLoadsJacobian (default True) the matrices contain the Jacobian of the loads with a user function, the couplings they add - by the coordinates of their markers and those added by mbs.systemData.AddODE2LoadDependencies, e.g. a controller -, while constant loads such as gravity give no stiffness; with computeAtStaticEquilibrium=True, the static equilibrium of the loads is computed first (SolveStatic) and the linearization is done there, with the Jacobian of all loads and the derivative of the reaction forces of the constraints - at the initial state the reaction forces are those of the initial state, usually 0, so K lacks the stiffness of the reaction forces (e.g. of a pendulum); the initial state of mbs is not changed - NOTE that this function is added to MainSystem via Python function ComputeLinearizedSystem.
- **input**:
  - `mbs`: the MainSystem containing the assembled system
  - `simulationSettings`: specific simulation settings used for computation of jacobian (e.g., sparse mode in static solver enables sparse computation)
  - `projectIntoConstraintNullspace`: if False, algebraic equations (and constraint jacobian) are not considered for the linearized system; if True, the equations are projected into the nullspace of the constraints in the current configuration, using singular value decomposition; in the latter case, the returned list contains [M, K, D, C, N] where C is the constraint jacobian and N is the nullspace matrix (C and N may be an empty list, depending on the following flags)
  - `singularValuesTolerance`: tolerance used to distinguish between zero and nonzero singular values for algebraic constraints projection
  - `returnConstraintJacobian`: if True, the returned list contains [M, K, D, C, N] where C is the constraint jacobian and N is the nullspace matrix (may be empty)
  - `returnConstraintNullspace`: if True, the returned list contains [M, K, D, C, N] where C is the constraint jacobian (may be empty) and N is the nullspace matrix
  - `autoAssemble`: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
  - `useSparseMatrices`: if True, the matrices are computed with the sparse solver and returned as scipy.sparse.csr_matrix, without dense matrices on the way - for large systems; needs scipy; not together with projectIntoConstraintNullspace or returnConstraintNullspace, which need a dense singular value decomposition
  - `computeAtStaticEquilibrium`: if True, the linearization is done at the static equilibrium of the loads, which SolveStatic computes first with simulationSettings, including the stiffness of all loads (e.g. gravity on a pendulum) and of the reaction forces; the initial state of mbs is restored afterwards
- **output**: (type: [ArrayLike, ArrayLike, ArrayLike]) [M, K, D]; list containing numpy mass matrix M, stiffness matrix K and damping matrix D (scipy.sparse.csr_matrix with useSparseMatrices=True); for constraints, see options with arguments above, return values may change to [M, K, D, C, N]
- **notes**: consider paper of Agundez, Vallejo, Freire, Mikkola, "The dependent coordinates in the linearization of constrained multibody systems: Handling and elimination", https://www.sciencedirect.com/science/article/pii/S0020740324000791

*example*:

```python
  import exudyn as exu
  from exudyn.utilities import *
  import numpy as np
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #
  b0 = mbs.CreateMassPoint(referencePosition = [2,0,0],
                           initialVelocity = [2*0,5,0],
                           mass = 1, gravity = [0,-9.81,0],
                           drawSize = 0.5, color=graphics.color.blue)
  #
  oGround = mbs.AddObject(ObjectGround())
  #add vertical spring
  oSD = mbs.CreateSpringDamper(itemNumbers=[oGround, b0],
                               localPosition0=[2,1,0],
                               localPosition1=[0,0,0],
                               stiffness=1e4, damping=1e2,
                               drawSize=0.2)
  #
  mbs.Assemble()
  [M,K,D] = mbs.ComputeLinearizedSystem()
  exu.Print('M=\n',M,'\nK=\n',K,'\nD=\n',D)
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`ANCFBeamEigTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeamEigTest.py) (TM), [`ANCFBeamTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeamTest.py) (TM), [`ANCFThinPlateRevisionTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFThinPlateRevisionTest.py) (TM), [`FEMmaterialArgumentsTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/FEMmaterialArgumentsTest.py) (TM), [`femMeshEvaluatorTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/femMeshEvaluatorTest.py) (TM), [`geometricallyExactBeamTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/beams/geometricallyExactBeamTest.py) (TM), [`linearizedSystemLoadsTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/analysis/linearizedSystemLoadsTest.py) (TM), [`mainSystemExtensionsTests.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/system/mainSystemExtensionsTests.py) (TM), ...


(sec-mainsystemextensions-computeode2eigenvalues)=
#### Function: ComputeODE2Eigenvalues

[`ComputeODE2Eigenvalues(mbs, simulationSettings = None, useSparseSolver = False, numberOfEigenvalues = 0, constrainedCoordinates = [], convert2Frequencies = False, useAbsoluteValues = True, computeComplexEigenvalues = False, ignoreAlgebraicEquations = False, singularValuesTolerance = 1e-12, autoAssemble = True, computeAtStaticEquilibrium = False) -> list`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L1261)

- **function description**: compute eigenvalues for unconstrained ODE2 part of mbs, which represent the square of the eigenfrequencies (in radiant) of the undamped system; the computation may include constraints in case that ignoreAlgebraicEquations=False (however, this currently does not generally work with non-holonomic systems); for algebraic constraints, however, a dense singular value decomposition of the constraint jacobian is used for the nullspace projection; the computation is done for the initial values of the mbs, independently of previous computations. If you would like to use the current state for the eigenvalue computation, you need to copy the current state to the initial state (using GetSystemState, SetSystemState, see {ref}`sec-mbs-systemdata`); with useSparseSolver=True, mass and stiffness matrices are computed and exported as sparse matrices (unless computeComplexEigenvalues or the projection of algebraic equations needs them dense); the stiffness matrix contains the Jacobian of the loads with a user function as in ComputeLinearizedSystem, or with computeAtStaticEquilibrium=True the stiffness of all loads and of the reaction forces at the static equilibrium; a stiffness matrix that is not symmetric (a controller, a follower load) is solved by scipy.linalg.eig (scipy.sparse.linalg.eigs), with a warning, and may give complex eigenvalues; a mass matrix that is not positive definite raises an error naming the coordinates without mass - NOTE that this function is added to MainSystem via Python function ComputeODE2Eigenvalues.
- **input**:
  - `mbs`: the MainSystem containing the assembled system
  - `simulationSettings`: specific simulation settings used for computation of jacobian (e.g., sparse mode in static solver enables sparse computation)
  - `useSparseSolver`: if False (only for small systems), all eigenvalues are computed in dense mode (slow for large systems!); if True, only the numberOfEigenvalues are computed (numberOfEigenvalues must be set!), and mass and stiffness matrices are computed with the sparse solver and exported as scipy sparse matrices, without dense matrices on the way; NOTE that the sparsesolver accuracy is much less than the dense solver
  - `numberOfEigenvalues`: number of eigenvalues and eivenvectors to be computed; if numberOfEigenvalues==0, all eigenvalues will be computed (may be impossible for larger or sparse problems!)
  - `constrainedCoordinates`: if this list is non-empty (and there are no algebraic equations or ignoreAlgebraicEquations=True), the integer indices represent constrained coordinates of the system, which are fixed during eigenvalue/vector computation; according rows/columns of mass and stiffness matrices are erased; in this case, algebraic equations of the system are ignored
  - `convert2Frequencies`: if True, the square root is computed for eigenvalues, they are converted into frequencies (Hz), and the output is [eigenFrequencies, eigenVectors]
  - `useAbsoluteValues`: if True, abs(eigenvalues) is used, which avoids problems for small (close to zero) eigenvalues; needed, when converting to frequencies
  - `computeComplexEigenvalues`: if True, the system is converted into a system of first order differential equations, including damping terms; returned eigenvalues are complex and contain the 'damping' (=real) part and the eigenfrequency (=complex) part; for this case, set useAbsoluteValues=False (otherwise you will not get the complex values; values are unsorted, however!); also, convert2Frequencies must be False in this case! only implemented for dense solver
  - `ignoreAlgebraicEquations`: if True, algebraic equations (and constraint jacobian) are not considered for eigenvalue computation; otherwise, the solver tries to automatically project the system into the nullspace kernel of the constraint jacobian using a SVD; this gives eigenvalues of the constrained system; eigenvectors are not computed
  - `singularValuesTolerance`: tolerance used to distinguish between zero and nonzero singular values for algebraic constraints projection
  - `autoAssemble`: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
  - `computeAtStaticEquilibrium`: if True, the eigenvalues are computed at the static equilibrium of the loads, which SolveStatic computes first with simulationSettings, including the stiffness of all loads (e.g. gravity on a pendulum) and of the reaction forces; the initial state of mbs is restored afterwards
- **output**: (type: [ArrayLike, ArrayLike]) [eigenValues, eigenVectors]; eigenValues being a numpy array of eigen values ($\omega_i^2$, being the squared eigen frequencies in ($\omega_i$ in rad/s)!), eigenVectors a numpy array containing the eigenvectors in every column
- **author**: Johannes Gerstmayr, Michael Pieber

*example*:

```python
   #take any example from the Examples or TestModels folder, e.g., 'cartesianSpringDamper.py' and run it
   #specific example:
  import exudyn as exu
  from exudyn.utilities import *
  import numpy as np
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #
  b0 = mbs.CreateMassPoint(referencePosition = [2,0,0],
                           mass = 1, gravity = [0,-9.81,0],
                           drawSize = 0.5, color=graphics.color.blue)
  #
  oGround = mbs.AddObject(ObjectGround())
  #add vertical spring
  oSD = mbs.CreateSpringDamper(itemNumbers=[oGround, b0],
                               localPosition0=[2,1,0],
                               localPosition1=[0,0,0],
                               stiffness=1e4, damping=1e2,
                               drawSize=0.2)
  #
  mbs.Assemble()
  #
  [eigenvalues, eigenvectors] = mbs.ComputeODE2Eigenvalues()
  #==>eigenvalues contain the eigenvalues of the ODE2 part of the system in the current configuration
  #
  #compute eigenfrequencies in Hz (analytical: 100/2/pi Hz for y-direction):
  [eigenvaluesHz, ev] = mbs.ComputeODE2Eigenvalues(convert2Frequencies=True)
  #
  #compute complex eigenvalues:
  [eigenvaluesComplex, ev] = mbs.ComputeODE2Eigenvalues(computeComplexEigenvalues=True,
                                                        useAbsoluteValues=False)
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`nMassOscillator.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/nMassOscillator.py) (Ex), [`nMassOscillatorEigenmodes.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/nMassOscillatorEigenmodes.py) (Ex), [`nMassOscillatorInteractive.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/nMassOscillatorInteractive.py) (Ex), [`demos/flexibleRobotArmFlanges.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/demos/flexibleRobotArmFlanges.py) (Ex), [`ANCFBeam3NodeTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeam3NodeTest.py) (TM), [`ANCFBeamEigTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFBeamEigTest.py) (TM), [`ANCFThinPlateRevisionTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFThinPlateRevisionTest.py) (TM), [`ANCFThinPlateSchwabPlateTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ancf/ANCFThinPlateSchwabPlateTest.py) (TM), ...


(sec-mainsystemextensions-computelinearizedmotion)=
#### Function: ComputeLinearizedMotion

[`ComputeLinearizedMotion(mbs, simulationSettings = None, leaveOutCyclicCoordinates = True, leaveOutSteadyMotions = True, tolerance = 1e-8, differentiationStep = 1e-6, autoAssemble = True, computeEigenvectors = False) -> list`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L1636)

- **function description**: compute the eigenvalues of the motion given by the initial state of mbs, linearized about it - a steady motion, e.g. a vehicle, a bicycle or a rolling disc at constant speed, also with constraints on velocity level (nonholonomic, e.g. ObjectJointRollingDisc), which ComputeLinearizedSystem and ComputeODE2Eigenvalues cannot linearize; the motion must have constant coordinate velocities and no accelerations, so rotations are given by nodes with Tait-Bryan angles (RotationRxyz) or rotation vectors rather than Euler parameters; the linearized equations follow from central differences of the residuals the solver evaluates: M ddq + D dq_t + K dq + C^T dlambda = 0 with K = -dF/dq + d(C^T lambda0)/dq including the reaction forces lambda0 of the motion, D = -dF/dq_t (gyroscopic terms), and the constraints dg/dq dq + dg/dq_t dq_t = 0 of each constraint at its own level; the reaction forces lambda0 follow by least squares from F = C^T lambda0, and a warning is given if the initial state is not a steady motion (accelerations) or does not fulfill the constraints; dense matrices with 4n evaluations of the residuals and 2n of the constraint Jacobian for n ODE2 coordinates, for small systems; needs scipy; the initial state of mbs is not changed - NOTE that this function is added to MainSystem via Python function ComputeLinearizedMotion.
- **input**:
  - `mbs`: the MainSystem containing the system; the motion is its initial state (initial coordinates and velocities)
  - `simulationSettings`: the settings for the evaluation of the residuals (no solve is done)
  - `leaveOutCyclicCoordinates`: if True, the cyclic coordinates are left out - the position directions without stiffness K s + C^T mu = 0 that fulfill the constraints, e.g. the translation of a vehicle and the rotation of its wheels; they would give zero eigenvalues
  - `leaveOutSteadyMotions`: if True, the neighbouring steady motions are left out - the zero eigenvalues of the reduced system, e.g. a slightly different speed or heading; otherwise their zero eigenvalues are returned
  - `tolerance`: relative tolerance of the singular values that decide the cyclic coordinates, of the matrices scaled by blocks (stiffness, mass, constraints), so that a stiff system keeps its constraints; directions that neither the system matrix nor the mass matrix sees (e.g. the multiplier of a free axis of a joint) are left out; 1e-4*tolerance for the zero eigenvalues of the steady motions; an eigenvalue larger than norm(A)/(sqrt(tolerance) norm(E)) of the system matrices A, E is counted as infinite (those of the constraints, which the central differences only approximate) and left out
  - `differentiationStep`: the step of the central differences, absolute, in the units of the coordinates and velocities
  - `autoAssemble`: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() first
  - `computeEigenvectors`: if True, data also holds 'eigenvectors', the eigenvectors of the ODE2 coordinates (complex, one column of unit norm per eigenvalue, in its order), e.g. for the mode tracking and the whirl of a Campbell diagram
- **output**: (type: [ArrayLike, dict]) [eigenvalues, data]: the eigenvalues, a complex numpy array sorted by real part, then by imaginary part, and a dictionary data of the mass matrix 'M', stiffness 'K', damping 'D', the transposed constraint Jacobian 'CT', the derivatives 'Gq', 'Gv' of the constraints by the coordinates and the velocities, the reaction forces 'lambda0', the largest residuals 'steadyResidual' (of F - C^T lambda0) and 'constraintResidual' and these residuals as vectors 'residual' and 'constraintValues', the cyclic directions 'cyclicDirections' (orthonormal columns), and 'eigenvectors' with computeEigenvectors
- **notes**: the eigenvalues of the benchmark bicycle of Meijaard et al. 2007 over its speed are computed in the test model bicycleLinearizationTest; the cyclic coordinates of a holonomic system are those of a mechanism without stiffness; with leaveOutCyclicCoordinates=False they remain as zero eigenvalues

*example*:

```python
  import exudyn as exu
  from exudyn.utilities import *
  import numpy as np
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #a mass on a spring, moving with constant velocity along x: the x-direction is cyclic
  b0 = mbs.CreateMassPoint(referencePosition=[0,0,0], initialVelocity=[2,0,0], mass=2)
  mbs.CreateCartesianSpringDamper(itemNumbers=[mbs.CreateGround(), b0], stiffness=[0,8,8], damping=[0,0,0.4])
  mbs.Assemble()
  [values, data] = mbs.ComputeLinearizedMotion()
  exu.Print('eigenvalues:', values) #+-2i in y, -0.1+-1.997i in z
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`bicycleLinearizationTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/analysis/bicycleLinearizationTest.py) (TM), [`femModalToolsTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/femModalToolsTest.py) (TM), [`femParametricStiffeningTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/femParametricStiffeningTest.py) (TM), [`femReducedCampbellTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/fem/femReducedCampbellTest.py) (TM), [`ffrfGeometricStiffeningTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ffrf/ffrfGeometricStiffeningTest.py) (TM), [`ffrfRotorCampbellTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/analysis/ffrfRotorCampbellTest.py) (TM), [`flexibleRotorSteadyMotionTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/analysis/flexibleRotorSteadyMotionTest.py) (TM), [`freeFreeDampingTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/ffrf/freeFreeDampingTest.py) (TM), ...


(sec-mainsystemextensions-computesystemdegreeoffreedom)=
#### Function: ComputeSystemDegreeOfFreedom

[`ComputeSystemDegreeOfFreedom(mbs, simulationSettings = None, threshold = 1e-12, verbose = False, useSVD = False, autoAssemble = True) -> dict`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/solver.py#L1747)

- **function description**: compute system DOF numerically, considering Grübler-Kutzbach formula as well as redundant constraints; uses numpy matrix rank or singular value decomposition of scipy (useSVD=True) - NOTE that this function is added to MainSystem via Python function ComputeSystemDegreeOfFreedom.
- **input**:
  - `mbs`: MainSystem for which DOF shall be computed
  - `simulationSettings`: used e.g. for settings regarding numerical differentiation; default settings may be used in most cases
  - `threshold`: threshold factor for singular values which estimate the redundant constraints
  - `useSVD`: use singular value decomposition directly, also showing SVD values if verbose=True
  - `verbose`: if True, it will show the singular values and one may decide if the threshold shall be adapted
  - `autoAssemble`: if True: if mbs.systemIsConsistent=False (system is not assembled), call mbs.Assemble() before solver calls
- **output**: (type: dict) returns dictionary with key words 'degreeOfFreedom', 'redundantConstraints', 'nODE2', 'nODE1', 'nAE', 'nPureAE', where: degreeOfFreedom = the system degree of freedom computed numerically, redundantConstraints=the number of redundant constraints, nODE2=number of ODE2 coordinates, nODE1=number of ODE1 coordinates, nAE=total number of constraints, nPureAE=number of constraints on algebraic variables (e.g., lambda=0) that are not coupled to ODE2 coordinates
- **notes**: this approach could possibly fail with special constraints! Currently only works with dense matrices, thus it will be slow for larger systems

*example*:

```python
  import exudyn as exu
  from exudyn.utilities import *
  import numpy as np
  SC = exu.SystemContainer()
  mbs = SC.AddSystem()
  #
  b0 = mbs.CreateRigidBody(inertia = InertiaCuboid(density=5000,
                                                   sideLengths=[1,0.1,0.1]),
                           referencePosition = [6,0,0],
                           initialAngularVelocity = [0,8,0],
                           gravity = [0,-9.81,0],
                           graphicsDataList = [exu.graphics.Brick(size=[1,0.1,0.1],
                                                                        color=graphics.color.orange)])
  oGround = mbs.AddObject(ObjectGround())
  mbs.CreateGenericJoint(itemNumbers=[oGround, b0], position=[5.5,0,0],
                         constrainedAxes=[1,1,1, 1,0,0],
                         rotationMatrixAxes=RotationMatrixX(0.125*pi), #tilt axes
                         useGlobalFrame=True, axesRadius=0.02, axesLength=0.2)
  #
  mbs.Assemble()
  dof = mbs.ComputeSystemDegreeOfFreedom(verbose=1)['degreeOfFreedom'] #print out details
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`fourBarMechanism3D.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/fourBarMechanism3D.py) (Ex), [`bricardMechanism.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/rigidBodies/bricardMechanism.py) (TM), [`kinematicSolverSliderCrankTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/kinematicSolverSliderCrankTest.py) (TM), [`mainSystemExtensionsTests.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/system/mainSystemExtensionsTests.py) (TM)


(sec-mainsystemextensions-computeconstraintresiduals)=
#### Function: ComputeConstraintResiduals

[`ComputeConstraintResiduals(mbs, velocityLevel = False, autoAssemble = True) -> list`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/systemUtilities.py#L366)

- **function description**: the residuals of all algebraic equations of the system in the current state - the drift of the constraints; computed per item with mbs.ComputeItem, without a solver, so that it can be called at any time, e.g., in a PreStepUserFunction or a SensorUserFunction during a simulation - NOTE that this function is added to MainSystem via Python function ComputeConstraintResiduals.
- **input**:
  - `mbs`: the MainSystem
  - `velocityLevel`: False: the position-level constraints, ComputeItemType.ConstraintDrift - zero for the equations of velocity-level constraints (rolling disc, CoordinateConstraint with velocityLevel=True), which do not drift;
  - `True`: the equations at velocity level, ComputeItemType.AlgebraicEquations_t
  - `autoAssemble`: if True and mbs.systemIsConsistent=False, mbs.Assemble() is called first
- **output**: (type: list) [residuals, items], residuals is a numpy array with one entry per algebraic equation of the system (the numbering of the Lagrange multipliers, mbs.systemData.GetAECoordinates()), items the ObjectIndex or NodeIndex of each entry

*example*:

```python
  [residuals, items] = mbs.ComputeConstraintResiduals()
  k = np.argmax(abs(residuals))
  print('largest drift', residuals[k], 'in', items[k])
```



Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`constraintDriftTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/solvers/constraintDriftTest.py) (TM), [`systemUtilitiesTest.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/system/systemUtilitiesTest.py) (TM)


(sec-mainsystemextensions-drawsystemgraph)=
#### Function: DrawSystemGraph

[`DrawSystemGraph(mbs, showLoads = True, showSensors = True, useItemNames = False, useItemTypes = False, addItemTypeNames = True, multiLine = True, fontSizeFactor = 1., layoutDistanceFactor = 3., layoutIterations = 100, showLegend = True, tightLayout = True, showGraph = True, addItemData = False, addAnnotations = False) -> list`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/exudyn/systemUtilities.py#L611)

- **function description**: draw the graph of a MainSystem with matplotlib, from ComputeSystemGraph; several options adjust the appearance; the layout is random, so it differs from run to run; needs networkx and matplotlib - NOTE that this function is added to MainSystem via Python function DrawSystemGraph.
- **input**:
  - `mbs`: MainSystem to be operated with
  - `showLoads`: toggle appearance of loads in mbs
  - `showSensors`: toggle appearance of sensors in mbs
  - `useItemNames`: if True, object names are shown instead of basic object types (Node, Load, ...)
  - `useItemTypes`: if True, object type names (MassPoint, JointRevolute, ...) are shown instead of basic object types (Node, Load, ...); Note that Node, Object, is omitted at the beginning of itemName (as compared to the reference manual); item classes become clear from the legend
  - `addItemTypeNames`: if True, type nymes (Node, Load, etc.) are added
  - `multiLine`: if True, labels are multiline, improving readability; ignored if showGraph = False
  - `fontSizeFactor`: use this factor to scale fonts, allowing to fit larger graphs on the screen with values < 1
  - `layoutDistanceFactor`: this factor influences the arrangement of labels; larger distance values lead to circle-like results
  - `layoutIterations`: more iterations lead to better arrangement of the layout, but need more time for larger systems (use 1000-10000 to get good results)
  - `showLegend`: shows legend for different item types
  - `tightLayout`: if True, uses matplotlib plt.tight_layout() which may raise warning
  - `showGraph`: if True, graph is plotted with matplotlib
  - `addItemData`: if True, specific data is added to the graph nodes, to be used for deeper analysis of system graphs
  - `addAnnotations`: add data node graphs (not shown), except for graphics data, item numbers, names and types (which are already available in graph data or edges)
- **output**: (type: [Any, Any, Any]) returns [networkx, G, items] with nx being networkx, G the graph and item what is returned by nx.draw_networkx_labels(...)


Relevant Examples (Ex) and TestModels (TM) with weblink to github: [`fourBarMechanism3D.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/fourBarMechanism3D.py) (Ex), [`mainSystemExtensionsTests.py`](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/system/mainSystemExtensionsTests.py) (TM)

