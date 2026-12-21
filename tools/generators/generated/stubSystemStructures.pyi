
#This is the stub file for system structures, such as SimulationSettings and VisualizationSettings
#This file will greatly improve autocompletion


#information for SolutionFileExportSettings
class SolutionFileExportSettings:
    """The quantities written into the coordinates solution file in addition to the coordinates."""
    accelerations: bool
    """add ODE2 accelerations to the solution file."""
    algebraicCoordinates: bool
    """add algebraicCoordinates (=Lagrange multipliers) to the solution file."""
    dataCoordinates: bool
    """add DataCoordinates to the solution file."""
    ODE1Velocities: bool
    """add coordinatesODE1_t to the solution file."""
    velocities: bool
    """add ODE2 velocities to the solution file."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for SolutionFileSettings
class SolutionFileSettings:
    """The coordinates solution file: all coordinates of the system versus time, read by the SolutionViewer and exudyn.utilities.LoadSolutionFile."""
    export: SolutionFileExportSettings
    """which quantities are written in addition to the coordinates."""
    append: bool
    """flag (true/false); if true, the solution and the solver information are appended to existing files (otherwise created); in BINARY mode, files are always replaced and this parameter is ineffective!"""
    binary: bool
    """if true, the solution file is written in binary format for improved speed and smaller file sizes; setting solution.precision >= 8 uses double (8 bytes), otherwise float (4 bytes) is used; note that append is ineffective and files are always replaced without asking! If not provided, file ending will read .sol in case of binary files and .txt in case of text files."""
    flushAboveCoordinates: int
    """number of coordinates above which the buffers of the solution file are always flushed, irrespectively of solution.flushFilesImmediately; for larger files, writing takes so much time that flushing does not add considerable time."""
    information: str
    """special information added to header of solution file (e.g. parameters and settings, modes, ...); character encoding my be UTF-8, restricted to characters in sec-utf8, but for compatibility, it is recommended to use ASCII characters only (95 characters, see wiki)."""
    name: str
    """filename and (relative) path of the solution file containing all multibody system coordinates versus time; the default is in the directory solution/, like every file a run writes by default, so that nothing is written beside the script; directory will be created if it does not exist; character encoding of string is up to your filesystem, but for compatibility, it is recommended to use letters, numbers and '_' only; filename ending will be added automatically if not provided: .txt in case of text mode and .sol in case of binary solution files (binary=True)."""
    write: bool
    """flag (true/false), which determines if the coordinates are written to the solution file; standard quantities that are written are: solution is written as displacements and coordinatesODE1; for additional quantities, see export."""
    writeFooter: bool
    """flag (true/false); if true, information at end of simulation is written: convergence, total solution time, statistics."""
    writeHeader: bool
    """flag (true/false); if true, file header is written (turn off, e.g. for multiple runs of time integration)."""
    writeInitialValues: bool
    """flag (true/false); if true, initial values are exported for the start time; applies to the solution file and the sensor files; this may not be wanted in the append file mode if the initial values are identical to the final values of a previous computation."""
    writePeriod: float
    """time span (period), determines how often the solution file is written during a simulation; the dynamic solvers write at the multiples of writePeriod and at the end, a time within a step by the state interpolated between its start and its end: the ODE2 coordinates by the cubic Hermite polynomial of the coordinates and velocities, the velocities by its derivative, the others linear, the data coordinates of the end of the step; 0 writes every step."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for SolutionSensorsSettings
class SolutionSensorsSettings:
    """Storing and writing of the sensors."""
    active: bool
    """flag (true/false); if false, no sensor files will be created and no sensor data will be stored; this may be advantageous for benchmarking as well as for special solvers which should not overwrite existing results (e.g. ComputeODE2Eigenvalues); settings this value to False may cause problems if sensors are required to perform operations which are needed e.g. in UserSensors as input of loads, etc."""
    append: bool
    """flag (true/false); if true, sensor output is appended to existing file (otherwise created) or in case of internal storage, it is appended to existing currently stored data; this allows storing sensor values over different simulations."""
    writeFooter: bool
    """flag (true/false); if true, file footer is written for sensor output (turn off, e.g. for multiple runs of time integration)."""
    writeHeader: bool
    """flag (true/false); if true, file header is written for sensor output (turn off, e.g. for multiple runs of time integration)."""
    writePeriod: float
    """time span (period), determines how often the sensor output is written to file or internal storage during a simulation; the dynamic solvers write at the multiples of writePeriod and at the end, a time within a step from the state interpolated as for solution.file.writePeriod; 0 writes every step."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for SolutionRestartSettings
class SolutionRestartSettings:
    """The restart file of a dynamic simulation: its state - time, coordinates, velocities, accelerations, the algorithmic accelerations of the generalized-alpha method, the step size and the sizes of the output files - written every writePeriod and at the end, from which the same script continues with continueIfAvailable; for a job that is stopped (e.g. by exudyn.special.solver.timeout or on a cluster) and started again unchanged. The model itself, its user functions and their Python state come from the script; the static solver writes no restart file."""
    continueIfAvailable: bool
    """flag (true/false); if true and the restart file exists, a dynamic solver continues from its state instead of starting at startTime: it takes time, state and step size from the file, appends to the solution and sensor files - shortened to what was written up to that state - and writes no initial values; a file that does not fit the system or the solver raises an error; without a file, the simulation starts as usual. Sensors with storeInternal hold only the values after the restart."""
    name: str
    """filename and (relative) path of the restart file."""
    write: bool
    """flag (true/false); if true, the dynamic solvers write the restart file every writePeriod and at the end of the simulation; the file is written to name.tmp and renamed, the previous one kept as name.bck."""
    writePeriod: float
    """time span (period) in which the restart file is updated."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for SolutionSettings
class SolutionSettings:
    """General settings for exporting the solution (results) of a simulation: the solution file, the sensors and the restart file."""
    file: SolutionFileSettings
    """the coordinates solution file."""
    restart: SolutionRestartSettings
    """the restart file."""
    sensors: SolutionSensorsSettings
    """storing and writing of the sensors."""
    flushFilesImmediately: bool
    """flush file buffers after every period written (solution file and sensor files); if set False, the output is written through a buffer, which is highly efficient, but during simulation, files may be always in an incomplete state; if set True, this may add a large amount of CPU time as the process waits until files are really written to hard disc (especially for simulation of small scale systems, writing 10.000s of time steps; at least 5us per step/file, depending on hardware)."""
    internalSizeLimit: float
    """the memory in MB that storeInternal may use; at the limit the rows stored are kept, further rows are not stored, and a warning is printed once; 0: no limit."""
    precision: int
    """precision for floating point numbers written to the solution and sensor files; the precision of the output to the console is consolePrecision."""
    recordImagesInterval: float
    """record frames of the main view in the renderer (images) during solving: amount of time to wait until next image (frame) is recorded; set recordImages = -1. if no images shall be recorded; set, e.g., recordImages = 0.01 to record an image every 10 milliseconds (requires that the time steps / load steps are sufficiently small!); for file names, etc., see VisualizationSettings.exportImages; note that only the main view (0) can be saved in this way, while for multiple views, you have to aquire data via renderer.RedrawAndGetImage()."""
    solverInformationFileName: str
    """filename and (relative) path of text file showing detailed information during solving; detail level according to yourSolver.verboseModeFile; if file.append is true, the information is appended in every solution step; directory will be created if it does not exist; character encoding of string is up to your filesystem, but for compatibility, it is recommended to use letters, numbers and '_' only."""
    storeInternal: bool
    """flag (true/false); if true, the coordinates are kept in memory at the output times of file.writePeriod, with the quantities of file.export, independently of file.write; mbs.GetSolutionData() returns them and the SolutionViewer shows them without a file; with file.append the rows of the previous runs are kept, else a solver clears them when it starts; a static solver stores its load steps."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for SolutionSettingsDeprecated
class SolutionSettingsDeprecated:
    """The settings of the solution as they were named up to Exudyn 1.11: each forwards to its place in simulationSettings.solution, with a DeprecationWarning."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for NumericalDifferentiationSettings
class NumericalDifferentiationSettings:
    """Settings for numerical differentiation of a function (needed for computation of numerical jacobian e.g. in implizit integration)."""
    addReferenceCoordinatesToEpsilon: bool
    """True: for the size estimation of the differentiation parameter, the reference coordinate :math:`q^{Ref}_i` is added to ODE2 coordinates --> see; False: only the current coordinate is used for size estimation of the differentiation parameter."""
    constraintReactionDerivative: bool
    r"""True: the derivative of the reaction forces :math:`\Cm_{\qv}\tp \tlambda` of the constraints, the bodies and the nodes with algebraic equations by the ODE2 coordinates and velocities is added to the Jacobian, by a numerical differentiation of the reaction forces of each item by its own coordinates at the current Lagrange multipliers, serially; False: it is neglected, in the local and in the system-wide Jacobian; it may improve the convergence of stiff constraints with large reaction forces and large rotations, at the cost of evaluating the constraint Jacobians once per coordinate of each constraint; in the static solver, a load step then starts with the Lagrange multipliers of the previous one, so that a mechanism (e.g. a pendulum) keeps the stiffness of its reaction forces."""
    doSystemWideDifferentiation: bool
    """True: the whole Jacobian by numerical differentiation - the ODE2, ODE1 and algebraic equations by all coordinates -, for comparison and for dependencies outside the coordinates of the items, such as a user function reading a sensor; slow for larger systems; False: the Jacobian of each object, analytic, by automatic differentiation or numerical by its own coordinates."""
    jacobianConnectorDerivative: bool
    """True: for analytic Jacobians of connectors, the Jacobian derivative is computed, causing additional CPU costs and not beeing available for all connectors or markers (thus switching to numerical differentiation); False: Jacobian derivative is neglected in analytic Jacobians (but included in numerical Jacobians), which often has only minor influence on convergence."""
    minimumCoordinateSize: float
    """minimum size of coordinates in relative differentiation parameter."""
    relativeEpsilon: float
    r"""relative differentiation parameter epsilon; the numerical differentiation parameter :math:`\varepsilon` follows from the formula (:math:`\varepsilon = \varepsilon_\mathrm{relative}*max(q_{min}, |q_i + [q^{Ref}_i]|)`, with :math:`\varepsilon_\mathrm{relative}`=relativeEpsilon, :math:`q_{min} = `minimumCoordinateSize, :math:`q_i` is the current coordinate which is differentiated, and :math:`qRef_i` is the reference coordinate of the current coordinate."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for DiscontinuousSettings
class DiscontinuousSettings:
    """Settings for discontinuous iterations, as in contact, friction, plasticity and general switching phenomena."""
    ignoreMaxIterations: bool
    """continue solver if maximum number of discontinuous (post Newton) iterations is reached (ignore tolerance)."""
    iterationTolerance: float
    """absolute tolerance for discontinuous (post Newton) iterations; the errors represent absolute residuals and can be quite high."""
    maxIterations: int
    """maximum number of discontinuous (post Newton) iterations."""
    updateJacobianAfterSwitch: bool
    """if True, the modified Newton method updates the Jacobian for the next discontinuous iteration when an object - a contact, friction, a switching connector - reports that its state switched; False keeps the Jacobian of the previous state, which may need more iterations."""
    useRecommendedStepSize: bool
    """some objects (contact-related) provide a recommendedStepSize; if True, this recommendation is used, but may lead to very small step sizes and solver could fail if restrictions are too hard; set to False to ignore this recommendation."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for NewtonSettings
class NewtonSettings:
    """Settings for Newton method used in static or dynamic simulation."""
    numericalDifferentiation: NumericalDifferentiationSettings
    """numerical differentiation parameters for numerical jacobian (e.g. Newton in static solver or implicit time integration)."""
    absoluteTolerance: float
    """absolute tolerance of residual for Newton (needed e.g. if residual is fulfilled right at beginning); condition: sqrt(q*q)/numberOfCoordinates <= absoluteTolerance."""
    active: bool
    """flag (true/false); false = linear computation, true = use Newton solver for nonlinear solution."""
    adaptInitialResidual: bool
    """flag (true/false); false = standard; True: if initialResidual is very small (or zero), it may increase significantely in the first Newton iteration; to achieve relativeTolerance, the initialResidual will by updated by a higher residual within the first Newton iteration."""
    maximumSolutionNorm: float
    """this is the maximum allowed value for solutionU.L2NormSquared() which is the square of the square norm (i.e., value=:math:`u_1^2`+:math:`u_2^2`+...), and solutionV/A...; if the norm of solution vectors is larger, Newton method is stopped; the default value is chosen such that it would still work for single precision numbers (float)."""
    maxIterations: int
    """maximum number of iterations (including modified + restart Newton iterations); after that total number of iterations, the static/dynamic solver refines the step size or stops with an error."""
    maxModifiedNewtonIterations: int
    """maximum number of iterations for modified Newton (without Jacobian update); after that number of iterations, the modified Newton method gets a jacobian update and is further iterated."""
    maxModifiedNewtonRestartIterations: int
    """maximum number of iterations for modified Newton after a Jacobian update; after that number of iterations, the full Newton method is started for this step."""
    modifiedNewtonContractivity: float
    """maximum contractivity (=reduction of error in every Newton iteration) accepted by modified Newton; if contractivity is greater, a Jacobian update is computed."""
    modifiedNewtonInLocalFrame: bool
    """True: modified Newton in the local frame - where the solver uses modified Newton (useModifiedNewton), the kept Jacobian is turned with the nodes: the residual and the increment are transformed by the rotation of each node since the last Jacobian update, so that a rotating structure needs far fewer Jacobian updates; nodes without a frame, such as point nodes, are not transformed, nor the nodes of rolling discs and journal bearings; no effect with full Newton; False: the kept Jacobian stays in the global frame; a smaller maxModifiedNewtonIterations, such as 6, may lower the number of iterations at the cost of a few more Jacobians, which pays where the iterations are costly; used by GeneralizedAlpha, TrapezoidalIndex2 and the static solver, and by the implicit Runge-Kutta solvers, which keep the stage Jacobian over the steps, also when the automatic step size changes the step size."""
    modifiedNewtonJacUpdatePerStep: bool
    """True: compute Jacobian at every time step (or static step), but not in every Newton iteration (except for bad convergence ==> switch to full Newton)."""
    relativeTolerance: float
    """relative tolerance of residual for Newton (general goal of Newton is to decrease the residual by this factor)."""
    residualMode: int
    """0 ... use residual for computation of error (standard); 1 ... use ODE2 and ODE1 newton increment for error (set relTol and absTol to same values!) ==> may be advantageous if residual is zero, e.g., in kinematic analysis; TAKE CARE with this flag."""
    roundOffFactor: float
    """a Newton iteration that stagnates at the round-off level of the residual is accepted as converged: with a Jacobian computed in this iteration, the residual reduced by no more than stagnationContraction in this and the previous iteration, and the largest increment of the ODE2 and ODE1 coordinates not larger than roundOffFactor times the machine epsilon times the largest absolute value of the coordinates (reference plus current); then the increment cannot be resolved by the coordinates and the residual is the round-off of its evaluation, e.g. of a stiff contact at a position far from the origin; the implicit Runge-Kutta solvers with automaticStepSize accept such an iteration also when the changes of the ODE2 positions and velocities are below a tenth of the tolerances of the step size control, as the round-off of stiff forces moves coordinates of a small mass by more; 0 switches this off; counted as the event newtonRoundOff in exudyn.diagnostics.solver."""
    stagnationContraction: float
    """the ratio of the residual of a Newton iteration to the smallest residual of the iterations before, at and above which an iteration stagnates, for roundOffFactor."""
    useModifiedNewton: bool
    """True: compute Jacobian only at first call to solver; the Jacobian (and its factorizations) is not computed in each Newton iteration, even not in every (time integration) step; False: Jacobian (and factorization) is computed in every Newton iteration, which may be costly; the default is True for timeIntegration.newton and False for staticSolver.newton."""
    weightTolerancePerCoordinate: bool
    """flag (true/false); false = compute error as L2-Norm of residual; true = compute error as (L2-Norm of residual) / (sqrt(number of coordinates)), which can help to use common tolerance independent of system size."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for GeneralizedAlphaSettings
class GeneralizedAlphaSettings:
    """Settings for generalized-alpha, implicit trapezoidal or Newmark time integration methods."""
    checkConstraintDrift: bool
    """True: every constraintDriftCheckPeriod steps, the solver evaluates the position-level constraints - their drift, which grows with velocity-level (index 2) constraints, useIndex2Constraints and the solver TrapezoidalIndex2; a warning names the item once the drift exceeds 0.001 constraintDriftTolerance, the solver stops with an exception above constraintDriftTolerance, the largest drift is in the output of the solver; SolveDynamic switches it on for the solver TrapezoidalIndex2 (its argument index2CheckConstraints); see sec-solver-constraintdrift."""
    checkInitialConstraints: bool
    """True: at the start of the time integration, the constraints are evaluated with the initial positions and with the initial velocities; if the largest residual exceeds initialConstraintsTolerance, a warning names the item - inconsistent initial conditions give large constraint forces and oscillations in the first steps; the residuals are in the output of the solver; False: no check and no warning; see sec-solver-initialconstraints."""
    computeInitialAccelerations: bool
    """True: compute initial accelerations from system EOM in acceleration form, with the derivatives of the constraints by the time, e.g. of their user functions; False: use zero accelerations."""
    constraintDriftCheckPeriod: int
    """the number of steps between two checks of checkConstraintDrift."""
    constraintDriftTolerance: float
    """the largest drift of the position-level constraints that checkConstraintDrift accepts, in the units of the constraint equations (m for a position, rad for an angle); a warning comes at 0.001 of it."""
    initialConstraintsTolerance: float
    """the tolerance of checkInitialConstraints and projectInitialVelocities, relative to 1 plus the largest initial coordinate (positions) or initial velocity coordinate (velocities)."""
    lieGroupAddTangentOperator: bool
    """True: for Lie group nodes, in case that lieGroupSimplifiedKinematicRelations=True, the integrator adds the tangent operator for stiffness and constraint matrices, for improved Newton convergence; not available for sparse matrix mode (EigenSparse)."""
    lieGroupSimplifiedKinematicRelations: bool
    """True: for Lie group nodes, the integrator uses the original kinematic relations of the Bruls and Cardona 2010 paper; False (recommended): higher accuracy as proposed in paper by Holzinger, Arnold, Gerstmayr, sigma-modified Lie group generalized alpha methods for constrained multibody systems, 2025 (to be sumitted)."""
    newmarkBeta: float
    r"""value beta for Newmark method; default value beta = :math:`\frac 1 4` corresponds to (undamped) trapezoidal rule."""
    newmarkGamma: float
    r"""value gamma for Newmark method; default value gamma = :math:`\frac 1 2` corresponds to (undamped) trapezoidal rule."""
    projectInitialVelocities: bool
    r"""True: initial velocities that do not fulfill the constraints are projected onto them, :math:`\dot \qv_0 \leftarrow \dot \qv_0 + \Delta \dot \qv` with :math:`\Mm \Delta \dot \qv + \Cm_q\tp \tmu = \Null`, :math:`\Cm_q \Delta \dot \qv = -\gv_v`, the change of least kinetic energy that makes the velocity-level constraints :math:`\gv_v` zero; the initial positions are not changed."""
    resetAccelerations: bool
    """this flag only affects if computeInitialAccelerations=False: if resetAccelerations=True, accelerations are set zero in the solver function InitializeSolverInitialConditions; this may be unwanted in case of repeatedly called SolveSteps() and in cases where solutions shall be prolonged from previous computations."""
    spectralRadius: float
    """spectral radius for Generalized-alpha solver; set this value to 1 for no damping or to 0 < spectralRadius < 1 for damping of high-frequency dynamics; for position-level constraints (index 3), spectralRadius must be < 1."""
    storeInitialAlgebraicCoordinates: bool
    """True: IF computeInitialAccelerations=True, store initial algebraic coordinates (usually the Lagrange multipliers) in the initial coordinates vector (and thus in the first line of the coordinates solution file); for further details on limitations, see computeInitialAccelerations."""
    useIndex2Constraints: bool
    """set useIndex2Constraints = true in order to use index2 (velocity level constraints) formulation."""
    useNewmark: bool
    """if true, use Newmark method with beta and gamma instead of generalized-Alpha."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for ExplicitIntegrationSettings
class ExplicitIntegrationSettings:
    """Settings for explicit solvers, like Explicit Euler, RK44, ODE23, DOPRI5 and others. The settings may significantely influence performance."""
    computeEndOfStepAccelerations: bool
    """accelerations are computed at stages of the explicit integration scheme; if the user needs accelerations at the end of a step, this flag needs to be activated; if True, this causes a second call to the RHS of the equations, which may DOUBLE COMPUTATIONAL COSTS for one-step-methods; if False, the accelerations are re-used from the last stage, being slightly different."""
    computeMassMatrixInversePerBody: bool
    """If true, the solver computes the inverse of the mass matrix of each body independently and adds them, which needs bodies that share no nodes: bodies sharing a node - two MassPoint objects on one node, a beam with a mass point at its node, the single elements of a mesh or several ObjectSolidFEM of one mesh - are refused when the solver starts, unless the shared coordinates are fixed by a CoordinateConstraint to the ground (with eliminateConstraints), while one ObjectSolidFEM with lumpedMass for the whole mesh works; it may speed up explicit time integration for large systems significantly (multi-threaded) - together with a sparse solver, linearSolver.solverType = exu.LinearSolverType.EigenSparse: with the dense default the inverse is stored as a dense matrix and every step costs O(n^2)."""
    eliminateConstraints: bool
    """True: make explicit solver work for simple CoordinateConstraints, which are eliminated for ground constraints (e.g. fixed nodes in finite element models): the coordinate is set to the value of the constraint equation in every stage and step. False: incompatible constraints are ignored (BE CAREFUL)!"""
    useLieGroupIntegration: bool
    """True: use Lie group integration for rigid body nodes; must be turned on for Lie group nodes (without data coordinates) to work properly; does not work for nodes with data coordinates!"""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for ExplicitIntegrationSettingsDeprecated
class ExplicitIntegrationSettingsDeprecated:
    """The settings of the explicit solvers as they were named up to Exudyn 1.11: each forwards to its place in simulationSettings.timeIntegration, with a DeprecationWarning."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for RealtimeSettings
class RealtimeSettings:
    """Simulation in realtime: the time integration waits until the CPU time has reached the simulation time."""
    active: bool
    """True: simulate in realtime; the solver waits for computation of the next step until the CPU time reached the simulation time; if the simulation is slower than realtime, it simply continues."""
    factor: float
    """if active=True, this factor is used to make the simulation slower than realtime (factor < 1) or faster than realtime (factor > 1); a change during the simulation, e.g. by a slider or a user function, acts from then on, the time simulated so far stays."""
    waitMicroseconds: int
    """if active=True, a loop runs which waits waitMicroseconds until checking again if the realtime is reached; using larger values leads to less CPU usage but less accurate realtime accuracy; smaller values (< 1000) increase CPU usage but improve realtime accuracy."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for TimeIntegrationSettings
class TimeIntegrationSettings:
    """General parameters used in time integration; specific parameters are provided in the according solver settings, e.g. for generalizedAlpha."""
    discontinuous: DiscontinuousSettings
    """parameters for treatment of discontinuities."""
    explicit: ExplicitIntegrationSettings
    """special parameters for explicit time integration."""
    generalizedAlpha: GeneralizedAlphaSettings
    """parameters for generalized-alpha, implicit trapezoidal rule or Newmark (options only apply for these methods)."""
    newton: NewtonSettings
    """parameters for Newton method; used for implicit time integration methods only; the modified Newton method is the default here."""
    realtime: RealtimeSettings
    """simulation in realtime."""
    absoluteTolerance: float
    """: if automaticStepSize=True, absolute tolerance for the error control; must fulfill :math:`a_{tol} > 0`; see sec-explicitsolver."""
    adaptiveStep: bool
    """True: the step size may be reduced if step fails; no automatic stepsize control."""
    adaptiveStepDecrease: float
    """Multiplicative factor (MUST BE: 0 < factor < 1) for step size to decrese due to discontinuousIteration or Newton errors."""
    adaptiveStepIncrease: float
    """Multiplicative factor (MUST BE > 1) for step size to increase after previous step reduction due to discontinuousIteration or Newton errors."""
    adaptiveStepRecoveryIterations: int
    """Number of max. (Newton iterations + discontinuous iterations) at which a step increase is considered; in order to immediately increase steps after reduction, chose a high value."""
    adaptiveStepRecoverySteps: int
    """Number of steps needed after which steps will be increased after previous step reduction due to discontinuousIteration or Newton errors."""
    automaticStepSize: bool
    r"""True: for specific integrators with error control (e.g., DOPRI5), compute automatic step size based on error estimation; False: constant step size (step may be reduced if adaptiveStep=True); the maximum stepSize reads :math:`h = h_{max} = \frac{t_{end} - t_{start}}{n_{steps}}`."""
    computeLoadsJacobian: int
    """0:  jacobian of loads not considered (may lead to slow convergence or Newton failure); 1: in case of implicit integrators, compute (numerical) Jacobian of ODE2 and ODE1 coordinates for loads, causing additional computational costs; this is advantageous in cases where loads are related nonlinearly to coordinates; 2: also compute ODE2_t dependencies for jacobian; note that computeLoadsJacobian has no effect in case of doSystemWideDifferentiation, as this anyway includes all load dependencies."""
    endTime: float
    """: end time of time integration."""
    errorEstimate: str
    """the error estimate of the automatic step size of the implicit Runge-Kutta solvers (TrapezoidalGGL, LobattoIIIA4, LobattoIIIC4GGL, Radau3, Radau5): 'oneStep', against the trapezoidal rule of the first and the last stage, of order 3; 'twoSteps', the quadrature of the method against the polynomial through the stage velocities of the previous and this step, of the order of the method; 'default', twoSteps for the Runge-Kutta methods and oneStep for TrapezoidalGGL; the argument errorEstimate of the solvers of exudyn.symbolics.advancedSolvers."""
    initialStepSize: float
    """: if automaticStepSize=True, initial step size; if initialStepSize==0, max. stepSize, which is (endTime-startTime)/numberOfSteps, is used as initial guess; a good choice of initialStepSize may help the solver to start up faster."""
    minimumStepSize: float
    """: if automaticStepSize=True or adaptiveStep=True: lower limit of time step size, before integrator stops with adaptiveStep; lower limit of automaticStepSize control (continues but raises warning)."""
    numberOfSteps: float
    r""": number of steps in time integration; (maximum) stepSize :math:`h` is computed from :math:`h = \frac{t_{end} - t_{start}}{n_{steps}}`; for automatic stepsize control, this stepSize is the maximum steps size, :math:`h_{max} = h`; numberOfSteps can also be a float type, but must be close to an integer (relative tolerance :math:`100\cdot\varepsilon`) as it is silently rounded to int."""
    relativeTolerance: float
    r""": if automaticStepSize=True, relative tolerance for the error control; must fulfill :math:`r_{tol} \ge 0`; see sec-explicitsolver."""
    reuseConstantMassMatrix: bool
    """True: does not recompute constant mass matrices (e.g. of some finite elements, mass points, etc.); if False, it always recomputes the mass matrix (e.g. needed, if user changes mass parameters via Python)."""
    solverType: DynamicSolverType
    """the solver of mbs.SolveDynamic(...): an implicit one (GeneralizedAlpha, TrapezoidalIndex2, ...) or an explicit one (DOPRI5, ExplicitEuler, RK44, ...), see DynamicSolverType, sec-dynamicsolvertype; the argument solverType of mbs.SolveDynamic, if given, takes its place for that run."""
    startTime: float
    """: start time of time integration (usually set to zero)."""
    stepInformation: int
    """add up the following binary flags: 0 ... show only step time, 1 ... show time to go, 2 ... show newton iterations (Nit) per step or period, 4 ... show Newton jacobians (jac) per step or period, 8 ... show discontinuous iterations (Dit) per step or period, 16 ... show step size (dt), 32 ... show CPU time spent; 64 ... show adaptive step reduction warnings; 128 ... show step increase information; 1024 ... show every time step; time is usually shown in fractions of seconds (s), hours (h), or days."""
    stepSizeMaxIncrease: float
    """: if automaticStepSize=True, maximum increase of step size per step, see sec-explicitsolver; make this factor smaller (but :math:`> 1`) if too many rejected steps."""
    stepSizeSafety: float
    """: if automaticStepSize=True, a safety factor added to estimated optimal step size, in order to prevent from many rejected steps, see sec-explicitsolver. Make this factor smaller if many steps are rejected."""
    verboseMode: int
    """0 ... no output, 1 ... show short step information every 2 seconds (every 30 seconds after 1 hour CPU time), 2 ... show every step information, 3 ... show also solution vector, 4 ... show also mass matrix and jacobian (implicit methods), 5 ... show also Jacobian inverse (implicit methods)."""
    verboseModeFile: int
    """same behaviour as verboseMode, but outputs all solver information to file."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for StaticSolverSettings
class StaticSolverSettings:
    """Settings for static solver linear or nonlinear (Newton)."""
    discontinuous: DiscontinuousSettings
    """parameters for treatment of discontinuities."""
    newton: NewtonSettings
    """parameters for Newton method (e.g. in static solver or time integration)."""
    adaptiveStep: bool
    """True: use step reduction if step fails; False: fixed step size."""
    adaptiveStepDecrease: float
    """Multiplicative factor (MUST BE: 0 < factor < 1) for step size to decrese due to discontinuousIteration or Newton errors."""
    adaptiveStepIncrease: float
    """Multiplicative factor (MUST BE > 1) for step size to increase after previous step reduction due to discontinuousIteration or Newton errors."""
    adaptiveStepRecoveryIterations: int
    """Number of max. (Newton iterations + discontinuous iterations) at which a step increase is considered; in order to immediately increase steps after reduction, chose a high value."""
    adaptiveStepRecoverySteps: int
    """Number of steps needed after which steps will be increased after previous step reduction due to discontinuousIteration or Newton errors."""
    computeLoadsJacobian: bool
    """True: compute (currently numerical) Jacobian for loads, causing additional computational costs; this is advantageous in cases where loads are related nonlinearly to coordinates; False: jacobian of loads not considered (may lead to slow convergence or Newton failure); note that computeLoadsJacobian has no effect in case of doSystemWideDifferentiation, as this anyway includes all load dependencies."""
    constrainODE1Coordinates: bool
    r"""True: the ODE1 coordinates are held at their initial values; False: the ODE1 coordinates are solved for the steady state of their equations, :math:`\dot \mathbf{y} = \mathbf{0}`, as the temperatures of the heat equation; this needs ODE1 equations that depend on their coordinates, otherwise the Jacobian is singular."""
    loadStepDuration: float
    """quasi-time for all load steps (added to current time in load steps)."""
    loadStepGeometric: bool
    """if loadStepGeometric=false, the load steps are incremental (arithmetic series, e.g. 0.1,0.2,0.3,...); if true, the load steps are increased in a geometric series, e.g. for :math:`n=8` numberOfLoadSteps and :math:`d = 1000` loadStepGeometricRange, it follows: :math:`1000^{1/8}/1000=0.00237`, :math:`1000^{2/8}/1000=0.00562`, :math:`1000^{3/8}/1000=0.0133`, ..., :math:`1000^{7/8}/1000=0.422`, :math:`1000^{8/8}/1000=1`."""
    loadStepGeometricRange: float
    """if loadStepGeometric=true, the load steps are increased in a geometric series, see loadStepGeometric."""
    loadStepStart: float
    """a quasi time, which can be used for the output (first column) as well as for time-dependent forces; quasi-time is increased in every step i by loadStepDuration/numberOfLoadSteps; loadStepTime = loadStepStart + i*loadStepDuration/numberOfLoadSteps, but loadStepStart untouched ==> increment by user."""
    minimumStepSize: float
    """lower limit of step size, before nonlinear solver stops."""
    numberOfLoadSteps: int
    """number of load steps; if numberOfLoadSteps=1, no load steps are used and full forces are applied at once."""
    stabilizerODE2term: float
    """add mass-proportional stabilizer term in ODE2 part of jacobian for stabilization (scaled ), e.g. of badly conditioned problems; the diagnoal terms are scaled with :math:`stabilizer = (1-loadStepFactor^2)`, and go to zero at the end of all load steps: :math:`loadStepFactor=1` -> :math:`stabilizer = 0`."""
    stepInformation: int
    """add up the following binary flags: 0 ... show only step time, 1 ... show time to go, 2 ... show newton iterations (Nit) per step or period, 4 ... show Newton jacobians (jac) per step or period, 8 ... show discontinuous iterations (Dit) per step or period, 16 ... show step size (dt), 32 ... show CPU time spent; 64 ... show adaptive step reduction warnings; 128 ... show step increase information; 1024 ... show every time step; time is usually shown in fractions of seconds (s), hours (h), or days."""
    useLoadFactor: bool
    r"""True: compute a load factor :math:`\in [0,1]` from static step time; all loads are scaled by the load factor; False: loads are always scaled with 1 -- use this option if time dependent loads use a userFunction."""
    verboseMode: int
    """0 ... no output, 1 ... show errors and load steps, 2 ... show short Newton step information (error), 3 ... show also solution vector, 4 ... show also jacobian, 5 ... show also Jacobian inverse."""
    verboseModeFile: int
    """same behaviour as verboseMode, but outputs all solver information to file."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for PardisoSettings
class PardisoSettings:
    """The settings of Intel MKL PARDISO, linearSolver.solverType = exu.LinearSolverType.PardisoMKL: its fallback to SparseLU and its parameters; whether PARDISO is available: exudyn.special.solver.PardisoInfo()."""
    fallback: bool
    """if True, a failed factorization or residual check of PARDISO falls back to SparseLU, for this matrix or, after maximumFallbacks, for the rest of the simulation, with a warning; if False, it raises an error."""
    maximumFallbacks: int
    """the number of matrices that may fall back to SparseLU in a simulation: a matrix whose check fails is factorized and solved with SparseLU, the next one with PARDISO again; after this number the simulation continues with SparseLU; 0: the first fallback is for the rest of the simulation; the solver statistics count them as pardisoMatrixFallbacks."""
    parameters: Dict[int,int]
    """for experts: a dict {index: value} of entries of the parameter array iparm of PARDISO, written after pardisoinit and the defaults of Exudyn (iparm[1] = 0, the minimum degree ordering, and iparm[23] = 0, the one-level factorization, which were reliable on all Jacobians studied; iparm[7], the steps of iterative refinement in every solve, is 2 after a factorization with perturbed pivots and 0 otherwise, as two steps in every solve made a solve 2-4 times slower); assign a whole dict, as a change of a returned dict is lost."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for EigenSparseSettings
class EigenSparseSettings:
    """The settings of the sparse LU factorization of Eigen, linearSolver.solverType = exu.LinearSolverType.EigenSparse: the solve by rows and the experimental substitutions on the threads."""
    levelSubstitution: bool
    """experimental: if True, EigenSparse solves forward and backward with the rows of the factors of SparseLU (COLAMD) by their levels - the rows of a level depend only on rows of lower levels -, a level with at least levelSubstitutionMinimumWork nonzeros on the threads of parallel.numberOfThreads and the others serially; needs solveByRows; the solver statistics give levelsForward, levelsBackward and levelsParallel of the last factorization."""
    levelSubstitutionMinimumWork: float
    """the nonzeros of the rows of a level from which levelSubstitution solves it on the threads."""
    parallelSubstitution: bool
    """experimental: if True, EigenSparse factorizes with a nested-dissection ordering (on the coordinates of the objects and the pattern of the Jacobian) and a diagonal pivot threshold of parallelSubstitutionPivotThreshold, and the forward and backward substitution run by the subtrees of the ordering on the threads of parallel.numberOfThreads; the substitution is 2-4 times faster than that of SparseLU, the factorization slower on several threads, so it pays with modified Newton and many solves per factorization; the solver statistics count the factorizations solved serially as parallelSubstitutionSerial, as a pivot coupled two subtrees or the factorization fell back to SparseLU."""
    parallelSubstitutionPivotThreshold: float
    """the diagonal pivot threshold of the factorization with parallelSubstitution: a diagonal entry is taken as pivot if its magnitude is at least this fraction of the largest in its column, which keeps the subtrees independent; the entries are not scaled, so the fraction depends on the coordinates: the slopes of ANCF elements of length h have diagonals about h times the entries of their positions."""
    parallelSubstitutionTreeDepth: int
    """experimental: the levels of the nested dissection of parallelSubstitution, at most 16; deeper levels give smaller subtrees and less fill for meshes; 0: about two subtrees per thread."""
    solveByRows: bool
    """if True, EigenSparse copies the factors of SparseLU into rows after each factorization and solves forward and backward with them, which is about twice as fast as the supernodal solve of Eigen for the small supernodes of multibody systems; False: the solve of Eigen."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for LinearSolverSettings
class LinearSolverSettings:
    """Settings for linear solver, both dense and sparse (Eigen)."""
    eigenSparse: EigenSparseSettings
    """the settings of the sparse LU factorization of Eigen, solverType = exu.LinearSolverType.EigenSparse."""
    pardiso: PardisoSettings
    """the settings of Intel MKL PARDISO, solverType = exu.LinearSolverType.PardisoMKL."""
    dropThreshold: float
    """[ONLY for the sparse solvers] relative threshold for the entries of the Newton Jacobian: an entry whose magnitude is at most dropThreshold times the smaller of the largest magnitudes in its row and in its column is left out before the factorization; such entries are round-off of rotations and of numerical derivatives and cost fill-in; the solution is not changed, as the residual is computed exactly, only the convergence of the Newton iteration can be; 0: only exact zeros are left out."""
    ignoreSingularJacobian: bool
    """[ONLY implemented for dense, Eigen matrix mode] False: standard way, fails if jacobian is singular; True: use Eigen's FullPivLU (thus only works with LinearSolverType.EigenDense) which handles over- and underdetermined systems; can often resolve redundant constraints, but MAY ALSO LEAD TO ERRONEOUS RESULTS!"""
    numberOfThreads: int
    """[ONLY used by PardisoMKL so far] the threads of the factorization and the solves of the linear solver; 0: parallel.numberOfThreads."""
    pivotThreshold: float
    """[ONLY available for EXUdense and EigenDense (FullPivot) solver] threshold for dense linear solver, can be used to detect close to singular solutions, setting this to, e.g., 1e-12; solver then reports on equations that are causing close to singularity."""
    refinementSteps: int
    """[ONLY used by PardisoMKL so far] the steps of iterative refinement on the factorization (a solve with the residual each) when a checked solve is above residualTolerance; they stop when the residual is below the tolerance; a factorization with perturbed pivots typically gains a factor 50 per step; 0: none."""
    residualCheckPeriod: int
    """[ONLY used by PardisoMKL so far] the residual of a solve is checked after the first factorization of a pattern and after every residualCheckPeriod-th factorization; 0: never; 1: every factorization."""
    residualTolerance: float
    """[ONLY used by PardisoMKL so far] the relative residual |A x - b| / |b| of a checked solve above which it is refined (refinementSteps); a solve still above it falls back to SparseLU (pardiso.maximumFallbacks)."""
    reuseAnalyzedPattern: bool
    """[ONLY for EigenSparse] True: the analysis of the pattern by SparseLU (the column ordering and the elimination tree, up to a third of the time of a factorization) is kept while the pattern of the Jacobian is the same, and computed again when it changes; as the analysis depends on the pattern only, the factors are the same as with a new analysis; False: every factorization analyzes the pattern."""
    scaleConstraints: bool
    r"""True: the implicit solvers (static solver, generalized-alpha, Newmark, trapezoidal rule, implicit Runge-Kutta) scale the algebraic equations and the Lagrange multipliers in the Newton Jacobian by :math:`s = 2^{\lfloor \log_2 \max_i |J_{ii}| \rfloor}`, the power of 2 of the largest diagonal entry of the ODE2 rows (the stiffness; in the dynamic solvers about :math:`\mathbf{M} + \beta h^2 \mathbf{K}`), on top of the scaling by the step size, as constraint rows of order 1 against a stiffness of :math:`10^{10}` are otherwise met only to the round-off of the stiffness rows; the residual and the increment are scaled with it in the solve, exactly, as :math:`s` is a power of 2, so the Newton iteration solves the same equations; MainSolver.GetSystemJacobian() returns the scaled Jacobian; not applied with a system Jacobian user function; a Jacobian that is singular with the scaling, as with redundant constraints, is computed again without it for the rest of the run, as the unscaled factorization may still pass on round-off; False: the constraints are scaled by the step size only."""
    showCausingItems: bool
    """False: no output, if solver fails; True: if redundant equations appear, they are resolved such that according solution variables are set to zero; in case of redundant constraints, this may help, but it may lead to erroneous behaviour; for static problems, this may suppress static motion or resolve problems in case of instabilities, but should in general be considered with care!"""
    solverType: LinearSolverType
    """selection of numerical linear solver: exu.LinearSolverType.EXUdense (dense matrix inverse), exu.LinearSolverType.EigenSparse (sparse matrix LU-factorization), ... (enumeration type)."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for LinearSolverSettingsDeprecated
class LinearSolverSettingsDeprecated:
    """The settings of the linear solver as they were named up to Exudyn 1.11: each forwards to its place in simulationSettings.linearSolver, with a DeprecationWarning."""

#information for Parallel
class Parallel:
    """Settings for multithreaded computation: the number of threads, the limits from which the solver computes in parallel, and what the threads do during a factorization."""
    multithreadedLowerLimitJacobians: int
    """compute jacobians (ODE2, AE, ...) multi-threaded; this is the limit number of according objects from which on parallelization is used; flag is copied into MainSystem internal flag at InitializeSolverData(...)."""
    multithreadedLowerLimitLoads: int
    """compute loads multi-threaded; this is the limit number of loads from which on parallelization is used; flag is copied into MainSystem internal flag at InitializeSolverData(...)."""
    multithreadedLowerLimitMassMatrices: int
    """compute bodies mass matrices multi-threaded; this is the limit number of bodies from which on parallelization is used; flag is copied into MainSystem internal flag at InitializeSolverData(...)."""
    multithreadedLowerLimitResiduals: int
    """compute RHS vectors, AE, and reaction forces multi-threaded; this is the limit number of objects from which on parallelization is used; with fewer items in every list, the solver runs serially; 10 objects such as 5 rigid bodies with 5 connectors already pay on 4 threads; flag is copied into MainSystem internal flag at InitializeSolverData(...)."""
    numberOfThreads: int
    """number of threads used for parallel computation (1 == scalar processing); do not use more threads than available threads (in most cases it is good to restrict to the number of cores); currently, only one solver can be started with multithreading; if you use several mbs in parallel (co-simulation), you should use serial computing."""
    suspendWorkersDuringFactorization: bool
    """if True, the worker threads of a multithreaded simulation (numberOfThreads > 1) sleep on a condition variable while a sparse matrix of at least suspendWorkersMinimumSize unknowns is factorized, instead of spinning; this frees the cores for the threads of MKL PARDISO and for other processes, and the first parallel task after the factorization pays the wake-up of the threads."""
    suspendWorkersMinimumSize: int
    """the number of unknowns from which suspendWorkersDuringFactorization lets the workers sleep."""
    taskSplitMinItems: int
    """number of items from which on the tasks are split into subtasks (which slightly increases threading performance; this may be critical for smaller number of objects, should be roughly between 50 and 5000; flag is copied into MainSystem internal flag at InitializeSolverData(...)."""
    taskSplitTasksPerThread: int
    """this is the number of subtasks that every thread receives; minimum is 1, the maximum should not be larger than 100; this factor is 1 as long as the taskSplitMinItems is not reached; flag is copied into MainSystem internal flag at InitializeSolverData(...)."""
    useLoadBalancing: bool
    """if True, parallel computation uses load balancing, which may give better performance in case of non-equilibrated loads; (mobile) Intel CPUs may perform better without load balancing."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for ShowSettings
class ShowSettings:
    """What the solvers show in the console at the end of solving."""
    computationTime: bool
    """display computation time statistics at end of solving."""
    globalTimers: bool
    """display global timer statistics at end of solving (e.g., for contact, but also for internal timings during development)."""
    statistics: bool
    """display general computation information at end of time step (steps, iterations, function calls, step rejections, ..."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for KinematicSolverSettings
class KinematicSolverSettings:
    r"""Settings for the kinematic solver (MainSolverKinematic, mbs.SolveKinematic): the motion prescribed by the constraints with time functions at the time points :math:`t_i = t_\mathrm{start} + i (t_\mathrm{end} - t_\mathrm{start}) / n`, :math:`i = 0 \ldots n` - the positions from the static equilibrium of all forces at rest, the velocities and accelerations as the time derivatives of this equilibrium, and the forces of the constraints with the inertia loads; the kinematic solver reads only these settings, linearSolver, parallel, solution and the general members of the simulation settings."""
    discontinuous: DiscontinuousSettings
    """parameters for the treatment of discontinuities, as in the static solver."""
    newton: NewtonSettings
    """parameters of the Newton method of the positions; the defaults here are residualMode 1, the increment of the coordinates, as the residual of a model without forces is the violation of the constraints alone, and adaptInitialResidual False, so that the increments converge to absoluteTolerance also after a poor prediction, e.g. beyond a dead point."""
    computeAccelerations: bool
    """True: the accelerations, and the Lagrange multipliers with the inertia loads (the inverse dynamics of the drives); False: the velocities only, and the Lagrange multipliers of the static equilibrium."""
    differenceTimeStep: float
    r"""the step :math:`h` (s) of the differences of the residual in time and along the path, of fourth order; a drive of the angular frequency :math:`\omega` gives a relative error of the accelerations of about :math:`(\omega h)^4/90`, the round-off about :math:`10^{-16}/h^2` relative to the forces of the model."""
    endTime: float
    """the last time point (s); larger than startTime."""
    numberOfSteps: int
    """the number :math:`n` of steps between startTime and endTime, on a fixed grid without step reduction: a step that has no solution (a dead point, a coordinate held by no constraint and no stiffness) stops the solver."""
    startTime: float
    """the first time point (s); the solver solves the state at startTime first, which assembles the initial configuration."""
    stepInformation: int
    """the binary flags of staticSolver.stepInformation."""
    verboseMode: int
    """0 ... no output, 1 ... show errors and steps, 2 ... show short Newton step information (error), 3 ... show also solution vector, 4 ... show also jacobian, 5 ... show also Jacobian inverse."""
    verboseModeFile: int
    """same behaviour as verboseMode, but outputs all solver information to file."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for SimulationSettings
class SimulationSettings:
    """General Settings for simulation; according settings for solution and solvers are given in subitems of this structure."""
    kinematicSolver: KinematicSolverSettings
    """kinematic solver parameters."""
    linearSolver: LinearSolverSettings
    """linear solver parameters (used for dense and sparse solvers)."""
    parallel: Parallel
    """parameters for vectorized and parallelized (multi-threaded) computations."""
    show: ShowSettings
    """what the solvers show in the console at the end of solving."""
    solution: SolutionSettings
    """settings for solution files."""
    staticSolver: StaticSolverSettings
    """static solver parameters."""
    timeIntegration: TimeIntegrationSettings
    """time integration parameters."""
    cleanUpMemory: bool
    """True: solvers will free memory at exit (recommended for large systems); False: keep allocated memory for repeated computations to increase performance."""
    consolePrecision: int
    """precision for floating point numbers written to the console, e.g. the values written by the solver; the precision of the solution and sensor files is solution.precision."""
    convergenceWarnings: bool
    """True: at the start, the static solver and the implicit time integrators warn about a combination of the model and the settings that runs but likely converges badly, e.g. a LoadSurfacePressure with pressureMode Follower or BodyFixed or a LoadDistributed with a Centrifugal field while the solver does not compute the Jacobian of the loads (computeLoadsJacobian); the warning says what is wrong and what to set; False: no such warnings; see sec-solver-convergencewarnings."""
    pauseAfterEachStep: bool
    """pause after every time step or static load step(user press SPACE)."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsIconBar
class VSettingsIconBar:
    """The icon bar at the right border of the render window, for all views; whether a view shows it is window.showIconBar of the view, view0.window.showIconBar to view3.window.showIconBar."""
    foldDistance: float
    """distance from the right border of the render window in pixels, at the display scaling, at which the icon bar folds in."""
    scaling: float
    """size of the icons relative to 54 pixels at the display scaling (monitor scaling times general.displayScaleFactor); the icons are made smaller where the window is not high enough for all of them."""
    showInImages: bool
    """True: the icon bar, as far as it is shown, is in the saved images of the window and in the images of RedrawAndGetImage() with the window; False: it is only on the screen."""
    startTime: int
    """time in milliseconds the icon bar is shown when the render window opens, so that it is seen where it is; 0: it folds in only at the mouse."""
    timeout: int
    """time in milliseconds the icon bar stays after the mouse left it, before it folds out."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsGeneral
class VSettingsGeneral:
    """General settings for visualization that influence all windows, default values, autofit, multithreading, etc."""
    iconBar: VSettingsIconBar
    """settings of the icon bar of the render window."""
    autoFitScene: bool
    """automatically fit scene within startup after SC.renderer.Start()."""
    axesTiling: int
    """global number of segments for drawing cylinders for axes and cones for arrows (reduce this number, e.g. to 4, if many axes are drawn)."""
    backgroundColor: Tuple[float,float,float,float]
    """red, green, blue and alpha values for background color of render window (white=[1,1,1,1]; black = [0,0,0,1])."""
    backgroundColorBottom: Tuple[float,float,float,float]
    """red, green, blue and alpha values for bottom background color in case that useGradientBackground = True."""
    boundingBoxZoomAllFactor: float
    """factor on boundingBox for zoom all (without minimum offset)."""
    boundingBoxZoomAllOffset: float
    """minimum offset to bounding box of scene in window - width or height, whatever is smaller, a length; usually boundingBoxZoomAllFactor decides; adjust for very small scenes, see sec-renderer-modelsize; may be negative."""
    circleTiling: int
    """global number of segments for circles; if smaller than 2, 2 segments are used (flat); the circles of the 2D cable contacts (ObjectContactCircleCable2D, ObjectContactFrictionCircleCable2D), large compared to the cable, take 4 times as many."""
    coordinateSystemSize: float
    """size of coordinate system relative to font size."""
    cylinderTiling: int
    """global number of segments for cylinders; if smaller than 2, 2 segments are used (flat); also around the rope of a reeving system and the wire of a spring drawn as a tube; the disc of ObjectJointRollingDisc and ObjectConnectorRollingDiscPenalty, large compared to the joint, takes 4 times as many; space curves use connectors.curveTiling."""
    displayScaleFactor: float
    """factor on the texts of the render window, multiplied with the display scaling of the system (monitor scaling, e.g. 150 percent on Windows, fractional scaling on Linux), which GLFW reads (glfwGetWindowContentScale; on Linux from GLFW 3.3.6 on) and follows when it changes; acts while the renderer runs; the dialogs are scaled with dialogs.fontScaling."""
    graphicsUpdateInterval: float
    """interval of graphics update during simulation in seconds; 0.1 = 10 frames per second; low numbers might slow down computation speed."""
    limitWindowToScreenSize: bool
    """True: size for render window of respective view is limited to screen size; False: larger window sizes (e.g. for rendering) allowed according to renderWindowSize."""
    minSceneSize: float
    """minimum scene size for initial scene size and for autoFitScene: a scene of points (drawn in pixels) and texts has no size; reduce it for models smaller than it, see sec-renderer-modelsize; SET GREATER THAN ZERO."""
    pointSize: float
    """global point size (absolute)."""
    reallyQuitTimeLimit: float
    """number of seconds after the start of the renderer from which Q, ESCAPE or the close button of the window ask a security question before stopping a running simulation (not when no simulation runs); set to 0 in order to always get asked; set to 1e10 to (nearly) never get asked."""
    rendererPrecision: int
    """precision of general floating point numbers shown in render window: total number of digits used  (max. 16)."""
    rendererStartupTimeout: int
    """OpenGL render windows startup timeout in ms (change might be necessary if CPU is very slow)."""
    renderWindowString: str
    """string shown in render window (use this, e.g., for debugging, etc.; written below EXUDYN, similar to information in simulationSettings.solution.file)."""
    showHelpOnStartup: int
    """seconds to show help message on startup (0=deactivate)."""
    showSolutionInformation: bool
    """true = show solution information (from simulationSettings.solution)."""
    showSolverInformation: bool
    """true = solver name and further information shown in render window."""
    showSolverTime: bool
    """true = solver current time shown in render window."""
    sphereTiling: int
    """global number of segments of a half circle for the spheres of connectors and joints and for graphics.Sphere and graphics.Spheres with nTiles=-1 (the default); used as power of 2 (rounded down), as the spheres are drawn from display lists; if smaller than 2, 2 segments are used."""
    textAlwaysInFront: bool
    """if true, text for item numbers and other item-related text is drawn in front; this may be unwanted in case that you only with to see numbers of objects in front; currently does not work with perspective."""
    textColor: Tuple[float,float,float,float]
    """general text color (default); used for system texts in render window."""
    textHasBackground: bool
    """if true, text for item numbers and other item-related text have a background (depending on text color), allowing for better visibility if many numbers are shown; the text itself is black; therefore, dark background colors are ignored and shown as white."""
    textOffsetFactor: float
    """This is an additional out of plane offset for item texts (node number, etc.); the factor is relative to the maximum scene size and is only used, if textAlwaysInFront=False; this factor allows to draw text, e.g., in front of nodes."""
    threadSafeGraphicsUpdate: bool
    """true = updating of visualization is threadsafe, but slower for complicated models; deactivate this to speed up computation, but activate for generation of animations; may be improved in future by adding a safe visualizationUpdate state."""
    useGradientBackground: bool
    """true = use vertical gradient for background;."""
    useMultiThreadedRendering: bool
    """true = rendering is done in separate thread; false = no separate thread, which may be more stable but has lagging interaction for large models (do not interact with models during simulation); you MUST set this parameter BEFORE call to SC.renderer.Start(); MAC OS: uses always false, because MAC OS does not support multi threaded GLFW."""
    zoomAllUseBoundingBox: bool
    """if true, use exact scene bounding box (but not including texts) for zoom; in a model-centric perspective view the zoom and the center fit every point of the scene with its depth, the parts nearer to the eye appearing larger."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsContourAdvanced
class VSettingsContourAdvanced:
    """Advanced settings for contour plots."""
    colorBarPrecision: int
    """precision of floating point values shown in color bar; total number of digits used (max. 16)."""
    colorBarTiling: int
    """number of tiles (segements) shown in the colorbar for the contour plot."""
    contourColor0: Tuple[float,float,float,float]
    """RGBA color for relative value 0 used for contour plot; alpha is ignored."""
    contourColor1: Tuple[float,float,float,float]
    """RGBA color for relative value 0.25 used for contour plot; alpha is ignored."""
    contourColor2: Tuple[float,float,float,float]
    """RGBA color for relative value 0.5 used for contour plot; alpha is ignored."""
    contourColor3: Tuple[float,float,float,float]
    """RGBA color for relative value 0.75 used for contour plot; alpha is ignored."""
    contourColor4: Tuple[float,float,float,float]
    """RGBA color for relative value 1 used for contour plot; alpha is ignored."""
    contourColorMax: Tuple[float,float,float,float]
    """RGBA color if relative value in contour plot is larger than 1 (if automaticRange=False); alpha is ignored."""
    contourColorMin: Tuple[float,float,float,float]
    """RGBA color if relative value in contour plot is smaller than 0 (if automaticRange=False); alpha is ignored."""
    minimumRelativeRange: float
    """with automaticRange, a range (max-min) smaller than minimumRelativeRange times the larger of |min| and |max| is widened symmetrically to that size, which avoids color artifacts of a nearly constant field; not applied if that magnitude is below minimumRelativeRange squared; 0 switches it off."""
    showColorBar: bool
    """show the colour bar with minimum and maximum values for the contour plot."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsContour
class VSettingsContour:
    """Settings for contour plots; use these options to visualize field data, such as displacements, stresses, strains, etc. for bodies, nodes and finite elements. The value is computed at the vertices of the drawn triangles and lines and normalized to the range; between the vertices the raytracer interpolates the value and takes its color from the color bar (contourColor0 to contourColor4), while OpenGL interpolates the colors of the vertices, which differs from the color bar where the value of a triangle spans more than a quarter of the range."""
    advanced: VSettingsContourAdvanced
    """advanced settings for contour."""
    alphaTransparency: float
    """default value for contour alpha transparency (RGB color computed from contour value)."""
    automaticRange: bool
    """if true, the contour plot value range is chosen automatically to the maximum range."""
    maxValue: float
    """maximum value for contour plot; set manually, if automaticRange == False."""
    minValue: float
    """minimum value for contour plot; set manually, if automaticRange == False."""
    nodesColored: bool
    """if true, the contour color is also applied to nodes (except mesh nodes), otherwise node drawing is not influenced by contour settings."""
    outputVariable: OutputVariableType
    """selected contour plot output variable type; select OutputVariableType._None to deactivate contour plotting."""
    outputVariableComponent: int
    """select the component of the chosen output variable; e.g., for displacements, 3 components are available: 0 == x, 1 == y, 2 == z component; for stresses, 6 components are available, see OutputVariableType description; to draw the norm of a outputVariable, set component to -1; if a certain component is not available by certain objects or nodes, no value is drawn (using default color)."""
    reduceRange: bool
    """if true, the contour plot value range is also reduced; better for static computation; in dynamic computation set this option to false, it can reduce visualization artifacts; you should also set minVal to max(float) and maxVal to min(float)."""
    rigidBodiesColored: bool
    """if true, the contour color is also applied to triangular faces of rigid bodies and mass points, otherwise the rigid body drawing are not influenced by contour settings; for general rigid bodies (except for ObjectGround), Position, Displacement, DisplacementLocal(=0), Velocity, VelocityLocal, AngularVelocity, and AngularVelocityLocal are available; may slow down visualization!"""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsNodes
class VSettingsNodes:
    """Visualization settings for nodes."""
    basisSize: float
    """size of basis for nodes."""
    defaultColor: Tuple[float,float,float,float]
    """default RGBA color for nodes; 4th value is alpha-transparency."""
    defaultSize: float
    """global node size; if -1.f, node size is relative to openGL.initialMaxSceneSize."""
    drawSimplified: bool
    """simplified/faster drawing of nodes, as drawSimplified of connectors, markers, loads and sensors; uses general.pointSize as drawing size; the basis of a node is drawn with lines."""
    show: bool
    """flag to decide, whether the nodes are shown."""
    showBasis: bool
    """show the frame (three axes) of the nodes with an orientation: rigid body nodes, and the nodes with slopes that span a frame."""
    showNodalSlopes: bool
    """draw the slope vectors of the nodes with slopes (ANCF elements), in the colors of their axes, of length basisSize times their length; as lines with drawSimplified."""
    showNumbers: bool
    """flag to decide, whether the node number is shown."""
    tiling: int
    """tiling for node if drawn as sphere; used to lower the amount of triangles to draw each node; if drawn as circle, this value is multiplied with 4."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsBeams
class VSettingsBeams:
    """Visualization settings for beam finite elements."""
    axialTiling: int
    """number of segments to discretise the beams axis."""
    crossSectionFilled: bool
    """if implemented for element, cross section is drawn as solid (filled) instead of wire-frame; NOTE: some quantities may not be interpolated correctly over cross section in visualization; equivalent to drawSolid of shells."""
    crossSectionTiling: int
    """number of quads drawn over height of beam, if drawn as flat objects; leads to higher accuracy of components drawn over beam height or with, but also to larger CPU costs for drawing."""
    drawVertical: bool
    """draw contour plot outputVariables 'vertical' along beam height; contour.outputVariable must be set accordingly."""
    drawVerticalColor: Tuple[float,float,float,float]
    """color for outputVariable to be drawn along cross section (vertically)."""
    drawVerticalFactor: float
    """factor for outputVariable to be drawn along cross section (vertically)."""
    drawVerticalLines: bool
    """draw additional vertical lines for better visibility."""
    drawVerticalOffset: float
    """offset for vertical drawn lines; offset is added before multiplication with drawVerticalFactor."""
    drawVerticalValues: bool
    """show values at vertical lines; note that these numbers are interpolated values and may be different from values evaluated directly at this point!"""
    reducedAxialInterploation: bool
    """if True, the interpolation along the beam axis may be lower than the beam element order; this may, however, show more consistent values than a full interpolation, e.g. for strains or forces."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsShells
class VSettingsShells:
    """Visualization settings for plate/shell finite elements."""
    contourZeta: float
    """thickness coordinate in [-1,1] at which the contour is evaluated: the top surface (and the mid surface without drawSolid) at +|contourZeta|, the bottom surface at -|contourZeta|; 0 is the mid surface, 1 the outer fibre."""
    drawNormal: bool
    """if True, the contour value is drawn along the normal of the mid surface, n = r_x x r_y normalized, as lines: an envelope through the points p + drawNormalFactor * value * n, positive values on the side of the normal; contour.outputVariable must be set."""
    drawNormalColor: Tuple[float,float,float,float]
    """color of the lines drawn with drawNormal."""
    drawNormalFactor: float
    """factor of the contour value drawn along the normal with drawNormal."""
    drawNormalLines: bool
    """with drawNormal, also draw the lines from the mid surface to the envelope."""
    drawSolid: bool
    """if true: to draw plates/shells as 3D objects; false: only the element surface is drawn; equivalent to crossSectionFilled in beams."""
    inPlaneTiling: int
    """number of segments along each local direction of an element, which is drawn as inPlaneTiling x inPlaneTiling quads (at least 2), for its shape and for the points at which the contour is evaluated."""
    reducedInterpolation: bool
    """if True, the contour of the strain-type outputs StrainLocal, StressLocal, CurvatureLocal, ForceLocal and TorqueLocal is interpolated bilinearly from the values at the four corners of each element, as beams.reducedAxialInterploation does along a beam; if False, it is evaluated at each point of the drawing."""
    thicknessFactor: float
    """a factor multiplied with the thickness of shells/plates only for visualization (e.g. to make some effects more visible)."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsKinematicTree
class VSettingsKinematicTree:
    """Visualization settings for kinematic trees."""
    frameSize: float
    """size of COM and joint frames."""
    showCOMframes: bool
    """if True, a frame is attached to every center of mass."""
    showFramesNumbers: bool
    """if True, numbers are drawn for joint frames (O[i]J[j]) and COM frames (O[i]COM[j]) for object [i] and local joint [j]."""
    showJointFrames: bool
    """if True, a frame is attached to the origin of every joint frame."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsBodies
class VSettingsBodies:
    """Visualization settings for bodies."""
    beams: VSettingsBeams
    """visualization settings for beams (e.g. ANCFCable or other beam elements)."""
    kinematicTree: VSettingsKinematicTree
    """visualization settings for kinematic tree."""
    shells: VSettingsShells
    """visualization settings for plates and shells."""
    defaultColor: Tuple[float,float,float,float]
    """default RGBA color for bodies; 4th value is alpha-transparency."""
    defaultSize: Tuple[float,float,float]
    """global body size of xyz-cube."""
    deformationScaleFactor: float
    """global deformation scale factor for the drawing of superelements (FFRF, FFRFreducedOrder, GenericODE2 with a mesh, SolidFEM): their mesh nodes and the markers on them are drawn with the local deformation scaled by it; and of the beams (the ANCF cables, ObjectANCFBeam, the geometrically exact beams): their axis is drawn at the reference position plus the scaled displacement, the cross sections with their current rotation; and of ObjectANCFThinPlate: the mid surface and the slopes of the scaled displacements, the thickness along the normal of these slopes; and of the single solid elements (ObjectSolidTetrahedron, ObjectSolidElement): their faces through the nodes at the scaled displacements; contour colors show the unscaled values - for structures that do not move as a whole; markers, connectors and bodies attached to a beam are drawn at their true positions."""
    show: bool
    """flag to decide, whether the bodies are shown."""
    showNumbers: bool
    """flag to decide, whether the body(=object) number is shown."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsJournalBearings
class VSettingsJournalBearings:
    """Visualization settings for journal bearings (ObjectJournalBearing), drawn with the bearing in the frame of the bearing from the state of the visualization: the clearance magnified, the oil film and the pressure. The pressure is colored by the color bar of contour (its colors) in the range of contour: with contour.automaticRange from the smallest pressure (at most 0) to the largest, per frame and bearing (contour.reduceRange is not used), else from contour.minValue to contour.maxValue, which makes the colors of several bearings comparable; the color bar shows this range if contour.outputVariable is _None, for several bearings the range of all."""
    alphaTransparency: float
    """the opacity (alpha) of the film, its cavitated white region included, and of the pressure hill, from 0 (invisible) to 1 (opaque); it replaces contour.alphaTransparency for the bearings."""
    basisSize: float
    """the length of the axes of showBasisJournal and showBasisBearing, drawn as the bases of the nodes: lines with nodes.drawSimplified, else arrows."""
    gapMagnification: float
    """the factor :math:`k` by which the clearance :math:`c` and the eccentricity are drawn: the journal at the center of the bearing plus :math:`k` times the eccentricity, with the radius :math:`R_B - k c`; :math:`k` is at least 1 and limited so that this radius is at least :math:`0.3 R_B`; the body graphics of the journal stay where they are, the user switches them off."""
    pressureScale: float
    """the height :math:`s` of the pressure hill per pressure; 0: automatic, the largest pressure drawn as :math:`0.5 R_B` [SI:m/Pa]."""
    pressureTiling: Tuple[int,int]
    """the number of facets of the film and the pressure hill over the circumference and over the length."""
    showBasisBearing: bool
    """draw the basis of the bearing, the three axes of the orientation of marker 1, at the center of the bearing."""
    showBasisJournal: bool
    """draw the basis of the journal, the three axes of the orientation of marker 0, at the center of the drawn journal: the center of the journal plus :math:`(k-1)` times the eccentricity with the gapMagnification :math:`k`; the basis of its node (nodes.showBasis) stays at the real position."""
    showFilm: bool
    """draw the oil film as a ring between the drawn journal and the bore, colored by the pressure in the midplane over the circumference, white in the cavitated region."""
    showPressure: bool
    r"""draw the pressure as a hill outside the drawn bearing, over the region of the film and the length at the radius :math:`(1.2+g) R_B + s\,p(\theta, z)` with the surfaceGap :math:`g`, colored by the pressure: parabolic over the length for JournalBearingModel.Short, constant for Long."""
    surfaceGap: float
    """the gap :math:`g` between the film and the pressure hill and the surfaces of the drawn bearing tube, relative to the bearing radius :math:`R_B`: with showFilm the bore of the tube is drawn at :math:`(1+g) R_B` (the film keeps the bore :math:`R_B`), and the hill starts at :math:`(1.2+g) R_B`; coinciding surfaces would flicker in OpenGL and in the raytracer (depth fighting); 0 draws them coinciding."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsConnectors
class VSettingsConnectors:
    """Visualization settings for connectors."""
    journalBearings: VSettingsJournalBearings
    """visualization settings for journal bearings (ObjectJournalBearing)."""
    curveTiling: int
    """number of segments of a full turn of a space curve drawn by a connector: a winding of a spring, the arc of a rope on a sheave (ObjectConnectorReevingSystemSprings); an arc gets the share of its angle, at least one segment; circles and cylinders take the tilings of general."""
    defaultColor: Tuple[float,float,float,float]
    """default RGBA color for connectors; 4th value is alpha-transparency."""
    defaultSize: float
    """global connector size; if -1.f, connector size is relative to maxSceneSize."""
    drawSimplified: bool
    """draw connectors with lines: the windings of springs, ObjectConnectorDistance; False draws the windings as a tube with a tenth of the spring radius and the distance connector as a rod of its drawSize."""
    jointAxesLength: float
    """global joint axes length."""
    jointAxesRadius: float
    """global joint axes radius."""
    show: bool
    """flag to decide, whether the connectors are shown."""
    showJointAxes: bool
    """flag to decide, whether contact joint axes of 3D joints are shown."""
    showNumbers: bool
    """flag to decide, whether the connector(=object) number is shown."""
    springNumberOfWindings: int
    """number of windings for springs drawn as helical spring."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsMarkers
class VSettingsMarkers:
    """Visualization settings for markers."""
    basisSize: float
    """size of the frame of the markers."""
    defaultColor: Tuple[float,float,float,float]
    """default RGBA color for markers; 4th value is alpha-transparency."""
    defaultSize: float
    """global marker size; if -1.f, marker size is relative to maxSceneSize."""
    drawSimplified: bool
    """draw markers with simplified symbols."""
    show: bool
    """flag to decide, whether the markers are shown."""
    showBasis: bool
    """show the frame (three axes) of the markers with position and orientation; with drawSimplified as three lines in red, green and blue, else as three arrows, whose heads are half as long as those of a node basis."""
    showNumbers: bool
    """flag to decide, whether the marker numbers are shown."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsLoads
class VSettingsLoads:
    """Visualization settings for loads."""
    defaultColor: Tuple[float,float,float,float]
    """default RGBA color for loads; 4th value is alpha-transparency."""
    defaultRadius: float
    """global radius of load axis if drawn in 3D."""
    defaultSize: float
    """global load size; if -1.f, load size is relative to maxSceneSize."""
    drawSimplified: bool
    """draw loads with simplified symbols."""
    drawWithUserFunction: bool
    """draw loads with the value of their user function, time dependent; make sure that fixedLoadSize=false, while otherwise only the direction will change; a load with a user function is drawn in the main thread for it, as the render thread cannot call Python."""
    fixedLoadSize: bool
    """if true, the load is drawn with a fixed vector length in direction of the load vector, independently of the load size."""
    loadSizeFactor: float
    """if fixedLoadSize=false, then this scaling factor is used to draw the load vector."""
    show: bool
    """flag to decide, whether the loads are shown."""
    showNumbers: bool
    """flag to decide, whether the load numbers are shown."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsTraces
class VSettingsTraces:
    """Visualization settings for traces of sensors. Note that a large number of time points (influenced by simulationSettings.solution.sensors.writePeriod) may lead to slow graphics."""
    lineWidth: float
    """line width for traces."""
    listOfPositionSensors: List[int]
    """list of sensors shown as position trace inside the render window; a listed sensor of any type is drawn if it stores 3 values per row (storeInternal=True), e.g. a SensorUserFunction returning a magnified position; if this list is empty and showPositionTrace=True, all sensors of OutputVariableType Position are shown."""
    listOfTriadSensors: List[int]
    """list of sensors of with OutputVariableType RotationMatrix; this non-empty list needs to coincide in length with the listOfPositionSensors to be shown if showTriads=True; the triad is drawn at the related position."""
    listOfVectorSensors: List[int]
    """list of sensors with 3D vector quantities; this non-empty list needs to coincide in length with the listOfPositionSensors to be shown if showVectors=True; the vector quantity is drawn relative to the related position."""
    positionsShowEvery: int
    """integer value i; out of available sensor data, show every i-th position."""
    sensorsMbsNumber: int
    """number of main system which is used to for sensor lists; if only 1 mbs is in the SystemContainer, use 0; if there are several mbs, it needs to specify the number."""
    showCurrent: bool
    """show current trace position (and especially vector quantity) related to current visualization state; this only works in solution viewer if sensor values are stored at time grid points of the solution file (up to a precision of 1e-10) and may therefore be temporarily unavailable."""
    showFuture: bool
    """show trace future to current visualization state if already computed (e.g. in SolutionViewer)."""
    showPast: bool
    """show trace previous to current visualization state."""
    showPositionTrace: bool
    """show position trace of all sensors of OutputVariableType Position if listOfPositionSensors=[], or of the listed sensors with 3 values; sensors need to activate storeInternal=True."""
    showTriads: bool
    """if True, show basis vectors from rotation matrices provided by sensors."""
    showVectors: bool
    """if True, show vector quantities according to description in showPositionTrace."""
    timeSpan: float
    """maximum trace time span of past or future trace; given in seconds of simulation time; if zero, it is unused."""
    traceColors: List[float]
    """RGBA float values for traces in one array; using 6x4 values gives different colors for 6 traces; in case of triads, the 0/1/2-axes are drawn in red, green, and blue."""
    triadSize: float
    """length of triad axes if shown."""
    triadsShowEvery: int
    """integer value i; out of available sensor data, show every i-th triad."""
    vectorScaling: float
    """scaling of vector quantities; if, e.g., loads, this factor has to be adjusted significantly."""
    vectorsShowEvery: int
    """integer value i; out of available sensor data, show every i-th vector."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsScopes
class VSettingsScopes:
    """The look of all scopes of all views, see VSettingsScope: their colors, line width and font size."""
    axesColor: Tuple[float,float,float,float]
    """RGBA color of the axes, ticks, grid, labels and legend."""
    backgroundColor: Tuple[float,float,float,float]
    """RGBA color of the area of a scope."""
    fontSizeFactor: float
    """the font size of the scopes relative to ``window.globalFontSize`` of the view, which the display scaling multiplies as all texts."""
    frameColor: Tuple[float,float,float,float]
    """RGBA color of the frame around a scope."""
    lineWidth: float
    """width in pixels of the plotted lines, the axes and the ticks; the sub-ticks and the grid have half of it."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsSensors
class VSettingsSensors:
    """Visualization settings for sensors."""
    scopes: VSettingsScopes
    """the look of all scopes: colors, line width and font size; what each scope plots and where is in ``view0.window.scope0``, ..."""
    traces: VSettingsTraces
    """settings for showing (position/triad) sensor traces and vector plots in the render window."""
    defaultColor: Tuple[float,float,float,float]
    """default RGBA color for sensors; 4th value is alpha-transparency."""
    defaultSize: float
    """global sensor size; if -1.f, sensor size is relative to maxSceneSize."""
    drawSimplified: bool
    """draw sensors with simplified symbols."""
    show: bool
    """flag to decide, whether the sensors are shown."""
    showNumbers: bool
    """flag to decide, whether the sensor numbers are shown."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsContactShow
class VSettingsContactShow:
    """Which shapes of the contacts are drawn: of GeneralContact and of the contact items whose visualization has show=True."""
    boundingBoxes: bool
    """show the bounding boxes of the contact objects of every GeneralContact, in color.boundingBoxes; avoid it for a large number of contact objects."""
    circles: bool
    """show the circles of ObjectContactCurveCircles, ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D whose visualization has show=True."""
    cones: bool
    """show the truncated cones of the contact items (ObjectContactConeCone, ObjectContactConeTriangle) whose visualization has show=True."""
    curves: bool
    """show the curves of the contact items whose visualization has show=True, in color.curves: the segments of ObjectContactCurveCircles and ObjectContactCircleCable2D (red: in contact), the segments of ObjectContactFrictionCircleCable2D (in contact red: stick, orange and yellow: slip; cyan: undefined), and as lines the curves of the curve markers of ObjectContactSphereCurve, ObjectContactCircleCurve, ObjectContactCurveCurve, ObjectContactCurveSurface and ObjectContactCurveTriangle."""
    cylinders: bool
    """show the cylinders of the contact items (ObjectContactSphereCylinder, ObjectContactCylinderCylinder, ObjectJournalBearing, ...) whose visualization has show=True."""
    forces: bool
    """show the contact forces: the contact items between spheres, cylinders, cones, triangles, polytopes, curves and surfaces and ObjectJournalBearing whose visualization has show=True draw at each contact point the force on marker 0 as a red arrow and the force on marker 1 as a green one, their heads meeting at the contact point, except with a user function of the force; ObjectContactFrictionCircleCable2D draws the force of the segments in contact as lines; the length per force is contact.forcesFactor."""
    forceValues: bool
    """with show.forces, the values of the contact forces as text, of ObjectContactFrictionCircleCable2D."""
    points: bool
    """show the points of the contact items whose visualization has show=True, of the size contact.pointsSize: the two points of ObjectContactCoordinate (red: in contact), the points along the cable of ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D, the ends of the segments of ObjectContactCurveCircles."""
    searchTree: bool
    """show the outer box of the search tree of every GeneralContact, in color.searchTree."""
    searchTreeCells: bool
    """show all cells of the search tree of every GeneralContact: the empty ones in color.searchTree, those with contact objects redder; avoid it for a large number of cells."""
    spheres: bool
    """show contact spheres (SpheresWithMarker, ...) and the spheres of the contact items (ObjectContactSphereSphere, ...) whose visualization has show=True."""
    surfaceNormals: bool
    """show the normal of each patch of the surfaces of show.surfaces at its middle as a blue arrow of the length contact.surfaceNormalsLength, on the side a contact acts on - of a two-sided surface from both faces of its layer; a wrong order of the points or of the corners of a patch shows as a normal into the body."""
    surfaces: bool
    """show the patches of the surface markers (MarkerRigidSurface, MarkerShellSurface, MarkerSuperElementSurface) of the contact items ObjectContactSphereSurface, ObjectContactCurveSurface and ObjectContactSurfaceSurface whose visualization has show=True, in color.surfaces; each patch subdivided by its curvature as the curved triangles (openGL.advanced.curvedTriangleTilingAngle, at most curvedTriangleMaxTiling times), at least contact.surfaceMinTiling times."""
    tori: bool
    """show the torus of each ObjectContactSphereTorus whose visualization has show=True."""
    triangles: bool
    """show contact triangles (TrianglesRigidBodyBased, ...) and the triangles of the contact items (ObjectContactSphereTriangle, ObjectContactConvexConvex, ...) whose visualization has show=True."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsContactColor
class VSettingsContactColor:
    """The colors of the shapes of the contacts, of GeneralContact and of the contact items, unless an item has its own color; the default alpha value of 0.8 keeps the contact forces drawn inside the shapes visible."""
    boundingBoxes: Tuple[float,float,float,float]
    """RGBA color of the bounding boxes, see show.boundingBoxes."""
    cones: Tuple[float,float,float,float]
    """RGBA color of the contact cones, see show.cones."""
    curves: Tuple[float,float,float,float]
    """RGBA color of the curves of the contact items, see show.curves; the segments in contact are drawn in the colors of the contact state."""
    cylinders: Tuple[float,float,float,float]
    """RGBA color of the contact cylinders, see show.cylinders."""
    searchTree: Tuple[float,float,float,float]
    """RGBA color of the search tree, see show.searchTree."""
    spheres: Tuple[float,float,float,float]
    """RGBA color of the contact spheres, see show.spheres."""
    surfaces: Tuple[float,float,float,float]
    """RGBA color of the surfaces of the contact items, see show.surfaces."""
    tori: Tuple[float,float,float,float]
    """RGBA color of the contact tori, see show.tori."""
    triangles: Tuple[float,float,float,float]
    """RGBA color of the contact triangles, see show.triangles."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsContact
class VSettingsContact:
    """Global visualization settings for GeneralContact. This allows to easily switch on/off during visualization; also used for contact objects, such as ObjectContactSphereSphere or ObjectContactSphereTriangle."""
    color: VSettingsContactColor
    """the colors of the shapes and surfaces of the contacts, the search tree and the bounding boxes."""
    show: VSettingsContactShow
    """what of the contacts is drawn: the shapes, the curves, circles, points and surfaces of the contact items, the forces, the search tree and the bounding boxes of GeneralContact."""
    forcesFactor: float
    """length of the arrows of show.forces per force [SI:m/N]."""
    forcesRadius: float
    """radius of the shaft of the arrows of show.forces [SI:m]; at most a tenth of the length of an arrow."""
    pointsSize: float
    """diameter of the points of show.points [SI:m]; the drawSize of an item, if not -1, takes precedence."""
    surfaceMinTiling: int
    """minimum number of segments along each edge of a patch drawn with show.surfaces; a curved patch is subdivided further by openGL.advanced.curvedTriangleTilingAngle, at most openGL.advanced.curvedTriangleMaxTiling times."""
    surfaceNormalsLength: float
    """length of the arrows of show.surfaceNormals [SI:m]; 0: a quarter of the size of the patch."""
    tilingCurves: int
    """tiling for nonlinear/polynomial curves; higher values give smoother curves."""
    tilingSpheres: int
    """tiling for spheres; higher values give smoother spheres, but may lead to lower frame rates."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsCamera
class VSettingsCamera:
    """Settings for camera like perspective, marker tracking, clipping plane, etc. Note that some options may also be found in openGL settings."""
    cameraPosition: Tuple[float,float,float]
    """if modelCentricView=False: the position of the camera in the model (and, if used, relative to a tracked marker); camera rotation follows modelRotation in renderState; ZoomAll sets it in a perspective view, such that the camera looks at the center of the scene from the distance at which it shows the scene."""
    clippingPlaneDistance: float
    """distance of clipping plane on normal vector; see also clippingPlaneNormal and openGL.advanced.clippingPlaneColor."""
    clippingPlaneNormal: Tuple[float,float,float]
    """normal vector of clipping plane, e.g. [0,0,1] to set a xy-clipping plane; the clipped half-space is in direction of the normal; use [0,0,0] to deactivate clipping plane; Note that clipping is mainly made for triangles in order to visualize hidden objects and currently it only fully clips triangles, but does not exactly cut them; see also clippingPlaneDistance and openGL.advanced.clippingPlaneColor."""
    modelCentricView: bool
    """True: rotations and translations are applied to model, while camera stays far enough away from the model and always captures the whole model (everything is in front of camera plane); False: camera moves and rotates while model stays in physical space; only geometry in front of camera is visible; note that the behavior of trackMarker changes with modelCentricView and some features are not available in case of modelCentricView=False; see sec-renderer-modelcameracentric."""
    nearFarPlaneOffset: Tuple[float,float,float]
    """the three values are [nearPlaneOffset, farPlaneOffset, flag]; if flag=0, the offsets are ignored and computed automatically, using x = 2 * maxSceneSize * zMaxSceneFactor, setting near plane to -x and far plane to +x in case of modelCentricView=True and setting near plane to the minimal offset to the eye point, 0.1 or 0.001 maxSceneSize if smaller, and far plane to +x if modelCentricView=False; with perspective and modelCentricView=True, the near plane is not nearer to the eye than this minimal offset; if flag=1, the near and far plane values are just overwritten; note that positive values for near plane make objects in front of the camera invisible while negative values make objects behind the camera plane visible; in case of camera-centric view, the eyepoint can be shifted backwards using cameraPosition accordingly."""
    perspective: float
    """parameter prescribes amount of perspective (0=no perspective=orthographic projection; positive values increase perspective; feasible values are 0.001 (little perspective) ... 1 (extreme: 5), where larger values are possible but should be used with care; NOTE that the relation to the common field of view (FOV) angle alpha, with alpha=90°, is given by perspective = tan(alpha/2) = 1; mouse coordinates (F3) can not be shown with perspective>0."""
    trackMarker: int
    """if valid marker index is provided and marker provides position (and orientation), the centerpoint of the scene follows the marker (and orientation); depends on trackMarkerPosition and trackMarkerOrientation; by default, only position is tracked; with modelCentricView=False, the camera sits at the marker and graphics around it hide the view - also the box of the inertia that mbs.CreateRigidBody draws for a body without graphicsDataList; a near plane beyond them, set by nearFarPlaneOffset, leaves them out."""
    trackMarkerMbsNumber: int
    """number of main system which is used to track marker; if only 1 mbs is in the SystemContainer, use 0; if there are several mbs, it needs to specify the number."""
    trackMarkerOrientation: Tuple[float,float,float]
    """choose which orientation axes (x,y,z) are tracked; currently can only be all zero or all one."""
    trackMarkerPosition: Tuple[float,float,float]
    """choose which coordinates or marker are tracked (x,y,z)."""
    useRaytracer: bool
    """True: use (software) raytracer for this view; False: use standard OpenGL renderer."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsScene
class VSettingsScene:
    """Settings change scene representation (show edges, show faces, global transparency), adding world basis, etc., in particular settings that are individual to each view. Note that some scene settings that are global to all views may be found in general and in openGL settings."""
    drawCoordinateSystem: int
    """0 = no coordinate system shown, 1 = draw lines with text, 2 = draw arrows, 3 = draw arrows with text."""
    drawWorldBasis: bool
    """true = draw world basis coordinate system at (0,0,0)."""
    facesTransparent: bool
    """True: show faces transparent independent of transparency (A)-value in color of objects; allow to show otherwise hidden node/marker/object numbers."""
    hideMbs: List[int]
    """the numbers of the systems (as in SC.GetSystem(i), in the order of SC.AddSystem) whose graphics this view does not show: their faces, edges, lines, texts and shadows, the sensor traces of traces.sensorsMbsNumber, the zoom of this view and the raytracer image of this view leave them out; numbers without a system are ignored; e.g. [1] to show only mbs 0 in a view."""
    showFaceEdges: bool
    """True: show edges of triangles; using the options showFaces=false and showFaceEdges=true gives are wire frame representation."""
    showFaces: bool
    """True: show faces of triangles, etc.; using the options showFaces=false and showFaceEdges=true gives are wireframe representation."""
    showLines: bool
    """True: show lines (other lines than face and mesh edges)."""
    showMeshEdges: bool
    """True: show edges of finite elements; independent of showFaceEdges."""
    showMeshFaces: bool
    """True: show faces of finite elements; independent of showFaces."""
    worldBasisSize: float
    """size of world basis coordinate system."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsScope
class VSettingsScope:
    """A scope: stored sensor values plotted over time, or over another sensor, in a region of the render window, drawn by OpenGL and the raytracer and part of saved images; each view has three, shown with ``window.showScopes``. The values are those up to the visualization time, as the sensor traces show them, so that the solution viewer plots them in its animations; only sensors with ``storeInternal=True`` have them. Colors, line width and font size are common to all scopes, in ``sensors.scopes``."""
    location: ArrayLike
    """where the scope is in the window, ``[[xmin, ymin], [xmax, ymax]]``, its top left and its bottom right corner relative to the width and the height of the window, measured from its top left corner; e.g. ``[[0.5, 0.], [1., 0.5]]`` is the top right quarter."""
    logX: bool
    """True: a logarithmic horizontal axis, with ticks at the decades, labeled as the linear axis writes numbers (0.001, 100, 1e+05), and at 2 to 9 times them where they fit, labeled if fewer than two decades are in the range; values <= 0 are left out, so that a line breaks there; ``minMaxX`` is the range in values, e.g. ``[0.01, 100]``; a range with a value <= 0 is fitted, to the positive values; the margin of a fitted range, the zoom and the drag with the mouse act on the logarithm."""
    logY: bool
    """True: a logarithmic vertical axis, as ``logX`` for the horizontal one, with the range ``minMaxY``."""
    minMaxX: Tuple[float,float]
    """``[xmin, xmax]`` of the horizontal axis; both 0: fitted to the values, or the last ``timeHistory`` seconds."""
    minMaxY: Tuple[float,float]
    """``[ymin, ymax]`` of the vertical axis; both 0: fitted to the values."""
    sensors: List[List[int]]
    """the lines of the scope, a list of rows of integers, one row per line, all rows of 2 or all of 5 integers: ``[sensorY, componentY]`` plots component ``componentY`` of sensor ``sensorY`` of mbs 0 over time, e.g. ``[[0,1],[2,3]]`` plots component 1 of sensor 0 and component 3 of sensor 2; ``[sensorY, componentY, sensorX, componentX, mbsNumber]`` plots it over component ``componentX`` of sensor ``sensorX``, e.g. ``[[1,1,1,0,0]]`` the y-component of sensor 1 over its x-component, and ``sensorX=-1`` over time; ``componentY=-1`` plots all components of the sensor. The components count from 0, without the time; only sensors with ``storeInternal=True`` can be plotted. If the lists of all three scopes of the view are empty, the scopes show the first three sensors of mbs 0 that store their values, one per scope."""
    showLegend: bool
    """True: the name of the sensor of each line, with ``-`` and the component for a sensor of more than one component, ``m0.Pos-X``, and ``m0.Pos-Y over m0.Pos-X`` for a line over another sensor, in the top right corner of the plot; so the name of a sensor should say what it measures; named lines of ``SC.renderer.scopes`` follow."""
    timeHistory: float
    """-1: all values up to the visualization time; otherwise only those of the last ``timeHistory`` seconds, e.g. 2 shows the last 2 seconds, and a plot over time scrolls."""
    useGrid: int
    """0: no grid; 1: a grid at the ticks; 2: a grid at the ticks and the sub-ticks."""
    xLabel: str
    """label of the horizontal axis."""
    xResolution: float
    """over time: how many values are drawn per pixel of the width of the plot; more values are reduced to the minimum and the maximum of each pixel column, so that peaks stay; 0.25 is a very low resolution. Over another sensor: every stored value, and below 1 every (1/xResolution)-th value, e.g. 0.2 draws every 5th value."""
    yLabel: str
    """label of the vertical axis, drawn upwards left of the tick labels; if empty, the output variable of the lines if they all show the same one (with the component if they show the same one, e.g. Position Y); none for different variables, loads and user function sensors."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsWindow
class VSettingsWindow:
    """Settings for window that are individual to each view; in particular initial size, and behavior. Note that some of the settings are only used during creation of the window."""
    scope0: VSettingsScope
    """the first scope of this view, at the top right corner."""
    scope1: VSettingsScope
    """the second scope of this view, below the first one."""
    scope2: VSettingsScope
    """the third scope of this view, below the second one."""
    alwaysOnTop: bool
    """True: render window of respective view will be always on top of all other windows."""
    globalFontSize: float
    """general text font size (roughly measured in pixels); if useWindowsDisplayScaleFactor=True, the the textSize is multplied with the windows display scaling (monitor scaling; content scaling) factor for larger texts on on high resolution displays; for bitmap fonts, the maximum size of any font (standard/large/huge) is limited to 256 (which is not recommended, especially if you do not have a powerful graphics card)."""
    lockModelView: bool
    """True: all movements (with mouse/keys), rotations, zoom are disabled; the view is either based on initial values (or on the current state) ==> initial zoom, rotation and center point need to be adjusted, approx. 0.4*maxSceneSize is a good value."""
    maximize: bool
    """True: render window of respective view will be maximized at startup."""
    renderWindowPosition: Tuple[int,int]
    """position of the top left corner of the render window of this view, in pixels; a NEGATIVE coordinate - which is the default - means that the window manager places the window, as it did before this setting existed. Set both to place the window, or store them in ``~/.exudyn/config.json`` to have every run start there, see Section sec-usersettings. NOTE: this is the position of the OpenGL area, not of the title bar, so a small value hides part of the title bar and 0 hides it completely - which still leaves the escape key, and is a way to have a view without one. The position is only used while the window is created, and one that lies outside the screens you have now puts the window where you cannot reach it."""
    renderWindowSize: Tuple[int,int]
    """initial size of the render window of this view, in pixels."""
    showComputationInfo: bool
    """true = show (hide) all computation information including Exudyn and version."""
    showIconBar: bool
    """True: the icon bar folds in when the mouse comes near the right border of the render window, without a button pressed; its icons do what keys do; a setting of each view, while the look and the timing of the bar are those of visualizationSettings.general.iconBar for all views."""
    showMouseCoordinates: bool
    """True: show OpenGL coordinates and distance to last left mouse button pressed position in renderer status message; switched on/off with key 'F3'; only works for axis-aligned ortho-projections."""
    showRendererDiagnosis: bool
    """True: show the renderer diagnosis in the status message of this view: the renderer and its graphics device, the frames and graphics updates per second with their times, the triangles, lines, texts and instances drawn; switched on/off with 'CTRL-F2' or the icon of the mouse coordinates with CTRL, which macOS reaches; ``SC.renderer.GetDiagnosis()`` gives the values as a dictionary, also without a window."""
    showRenderStateInfo: bool
    """True: show renderer.state infos regarding zoom, offset and rotation in renderer status message; switched on/off with 'CTRL-F3'."""
    showRuler: bool
    """True: show a ruler along the bottom and the left border of the window, with ticks at 1, 2 or 5 times a power of 10 in model units; in an axis-aligned view the labels are the coordinates of the view, as the mouse coordinates show them, else the distance from the left or bottom end; only shown with perspective=0; switched on/off with key 'F5'."""
    showScopes: bool
    """True: show the scopes ``scope0``, ``scope1`` and ``scope2`` of this view, see VSettingsScope; switched on/off with the scope icon of the icon bar."""
    showWindow: bool
    """True: render window of respective view is shown when created; False: window will be iconified when created (e.g. if you are starting multiple computations automatically)."""
    storeRenderWindowGeometry: bool
    """True: when the render window of this view closes, where it was is written into ``renderWindowSize`` and ``renderWindowPosition`` - so that storing the settings keeps the window where you left it, see Section sec-usersettings. False (default): the settings are only ever what you set, which is why *diff to default* does not report a window position after every run."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsView
class VSettingsView:
    """Settings for view including camera, scene, window, and advanced options to setup a view or view window."""
    camera: VSettingsCamera
    """settings for camera like perspective, marker tracking or clipping plane."""
    scene: VSettingsScene
    """settings which change scene representation, showing edges, faces or world basis."""
    window: VSettingsWindow
    """visualization settings for window that are individual to each view."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsWindowDeprecated
class VSettingsWindowDeprecated:
    """OpenGL Window and interaction settings for visualization; handle changes with care, as they might lead to unexpected results or crashes."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsDialogs
class VSettingsDialogs:
    """Settings related to dialogs (e.g., visualization settings dialog)."""
    alphaTransparency: float
    """alpha-transparency of dialogs; recommended range 0.7 (very transparent) - 1 (not transparent at all)."""
    alwaysTopmost: bool
    """True: dialogs are always topmost (otherwise, they are sometimes hidden)."""
    columnWidthName: float
    """width of the name column of a settings dialog, as a fraction of the width of the dialog; the description column takes what the three columns leave."""
    columnWidthType: float
    """width of the type column of a settings dialog, as a fraction of the width of the dialog."""
    columnWidthValue: float
    """width of the value column of a settings dialog, as a fraction of the width of the dialog."""
    fontScaling: float
    """factor on the font of the dialogs, relative to the display scaling of the system (monitor scaling on Windows, fractional scaling on Linux), which the dialogs follow anyway; 0 = 1 (on MacOS a fixed factor for the settings tree); every widget of the dialogs takes it - text, buttons, edit fields and the settings tree."""
    multiThreadedDialogs: bool
    """True: During dialogs, the OpenGL render windows will still get updates of changes in dialogs, etc., which may cause problems on some platforms or for some (complicated) models; False: changes of dialogs will take effect when dialogs are closed."""
    openTreeView: bool
    """True: all sub-trees of the visusalization dialog are opened when opening the dialog; False: only some sub-trees are opened."""
    storeDialogPositions: bool
    """True: a dialog stores its size and position in ``~/.exudyn/config.json`` when it closes, so that the next dialog of the same kind starts with them. A geometry that IS stored - by this flag, by the store button of the settings dialog, or by a script - is used whenever such a dialog opens, whatever this flag says: the size always, the position only if the window would still be reachable on the current screen. See Section sec-usersettings."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsMaterial
class VSettingsMaterial:
    """A material of the raytracer: the colors of a face, its highlights (Phong), reflection, transparency with refraction and emission; the modern renderer uses them without the mirror image of the scene, roughness and refraction, the OpenGL 1.x renderer does not use them. A face selects a material by the fourth value of its color, 1000 + the index of the material; how, and what each property does, is described in sec-raytracer-materials. The ten predefined materials are raytracer.material0 to material9, whose values are listed in sec-vsettingsraytracer; ``SC.renderer.materials`` holds them and further ones, see sec-graphicsmateriallist."""
    alpha: float
    """opacity of the material, which replaces the alpha value of the color: 1 opaque, 0 fully transparent; a ray through a transparent face is traced further, up to raytracer.maxTransparencyDepth faces, and a shadow lets light through in proportion to 1 - alpha; costs one more ray per transparent face."""
    baseColor: Tuple[float,float,float]
    """RGB color of the faces of this material whose color has the red value -1, e.g. ``graphics.material.steel``; changing it changes the color of all these faces; the OpenGL 1.x renderer draws such faces black."""
    emission: Tuple[float,float,float]
    """RGB color that the faces of this material add by themselves, independent of the lights, e.g. for a lamp; it does not light other faces."""
    ior: float
    """index of refraction of a transparent material (alpha < 1): 1 lets the rays pass straight, 1.5 is glass; a ray enters at a face whose normal points against it and leaves at a face whose normal points along it, so a closed body needs outward normals."""
    name: str
    """the name of the material, by which ``SC.renderer.materials.Get(name)`` and ``Set(name, material)`` find it."""
    reflectivity: float
    """share of the reflected color in the color of a face, in [0,1]: 0 no reflection (rubber), 1 a perfect mirror; a reflected ray is traced up to raytracer.maxReflectionDepth times, and a ray that hits nothing takes raytracer.advanced.backgroundColorReflections; costs one more ray per reflecting pixel."""
    roughness: float
    """the blur of the reflections of a reflective material, as the angular radius in radians of the cone over which the reflected rays spread, e.g. 0.02 for polished and 0.1 for brushed metal; 0 gives sharp, mirror-like reflections; for the faces seen directly, the raytracer traces raytracer.reflectionSamples rays per pixel, which multiplies the cost of their reflections."""
    shininess: float
    """exponent of the highlights (Phong), at least 1: below 5 broad and dull, above 50 small and sharp highlights."""
    specular: Tuple[float,float,float]
    """RGB color of the highlights (Phong), multiplied by the specular value of each light."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsRaytracerAdvanced
class VSettingsRaytracerAdvanced:
    """Advanced settings of the raytracer: the shadow map of soft shadows, savings of shadow rays, the distribution of the work over the threads, and colors for special cases; see sec-raytracer-quality."""
    adaptiveShadowSamples: int
    """if lightRadiusVariations is larger, this number of the samples of a light is traced first for each hit, the innermost and the outermost ones of its disk; if they agree (fully lit or fully in shadow), the other samples take their value without being traced, which saves most of the cost of soft shadows away from their edges; 0 traces all samples; details of a shadow smaller than the spacing of these samples may be missed; range=0..256."""
    backFaceColor: Tuple[float,float,float,float]
    """if the alpha (fourth) value is > 0: faces seen from their back - whose normals point away from the camera, e.g. the inward normals of a closed body - are drawn in this RGB color, without light, by the raytracer and the modern renderer, to check the orientation of the normals of imported meshes, as the one-sided lighting of OpenGL (openGL.advanced.lightModelTwoSide = False) shows them dark; 0: drawn as the front."""
    backgroundColorReflections: Tuple[float,float,float,float]
    """RGBA color of the background seen in reflections and through the last transparent face, also when maxReflectionDepth is reached; the background of the image (general.backgroundColor) is often black or white, which would make reflective objects black or very light, as the scenes are usually not inside a closed room."""
    minimumShadowWeight: float
    """a hit of a reflected or refracted ray casts its shadow rays only if the weight of the ray, its share in the color of the pixel (the product of the reflectivities, 1 - alpha of the transparent faces, divided by the number of rays of a blurred reflection), is at least this value; otherwise it is lit; e.g. 0.2 saves the shadow rays of weak reflections, such as of a floor of reflectivity 0.12, at the cost of their missing shadows; 0 casts all shadow rays; the visible surfaces always cast theirs."""
    searchTreeFactor: int
    """multiplies the number of the cells of the search tree, the grid over the scene by which a ray finds the faces it may hit; a larger factor can be faster for scenes with many small faces in a part of a large scene; range=1..128."""
    shadowScalingFactor: int
    """if a light casts soft shadows (lightRadius > 0, raytracer.lightRadiusVariations > 1), its shadows are computed on a shadow map of the resolution of the window divided by this factor, smoothed (shadowSmoothingSteps) and interpolated to the pixels; the map is used only if shadowScalingFactor x raytracer.multiSampling > 1: with 0, or with 1 and multiSampling = 1, every pixel takes its own samples, without smoothing, which gives grainy soft shadows at about twice the time of the default 3; 2 gives sharper edges of shadows than 3 at about 20 % more time; larger values blur small shadows; range=0..16."""
    shadowSmoothingSteps: int
    """number of smoothing passes over the shadow map of soft shadows (see shadowScalingFactor): each averages the neighbours of similar depth, so that a shadow does not spread across the silhouette of an object, and the pixels interpolate the values of similar depth; 2 to 3 remove the grain of 13 samples (lightRadiusVariations), more passes gain nothing; no effect without a shadow map; range=0..32."""
    showText: bool
    """True: the raytracer draws the texts of the scene (status text, node and object numbers, ..., as the other settings ask for them); False: no text at all in raytraced images."""
    tilesPerThread: int
    """the image is split into numberOfThreads x tilesPerThread tiles, which the threads take one after the other, so that the expensive parts of an image are shared by all threads."""
    zBiasLines: float
    """lines and edges are drawn by this distance in front of the faces, relative to the size of the scene, so that they are not hidden by the faces they lie on."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsRaytracer
class VSettingsRaytracer:
    """Settings of the raytracer, the renderer on the CPU that draws a view with shadows, soft shadows, sharp and blurred reflections, transparency with refraction, emission and fog, through the materials of the faces. It is switched on per view by view0.camera.useRaytracer, and ``SC.renderer.RedrawAndGetImage(useRaytracer=True)`` gives an image without any window. The lights and their shadows, the ambient light, the background, the line width and the clipping plane are taken from the OpenGL, general and view settings. An image takes from a fraction of a second to seconds: start with a small window. See sec-overview-basics-raytracing, and sec-raytracer-quality for the cost of each setting."""
    advanced: VSettingsRaytracerAdvanced
    """advanced settings of the raytracer: the shadow map, savings of shadow rays, threads, and colors for special cases."""
    material0: VSettingsMaterial
    """material 0, selected by the color ``graphics.material.default`` or the index ``graphics.material.indexDefault``."""
    material1: VSettingsMaterial
    """material 1, selected by the color ``graphics.material.matt`` or the index ``graphics.material.indexMatt``."""
    material2: VSettingsMaterial
    """material 2, selected by the color ``graphics.material.steel`` or the index ``graphics.material.indexSteel``."""
    material3: VSettingsMaterial
    """material 3, selected by the color ``graphics.material.plastic`` or the index ``graphics.material.indexPlastic``."""
    material4: VSettingsMaterial
    """material 4, selected by the color ``graphics.material.chrome`` or the index ``graphics.material.indexChrome``."""
    material5: VSettingsMaterial
    """material 5, selected by the color ``graphics.material.shiny`` or the index ``graphics.material.indexShiny``."""
    material6: VSettingsMaterial
    """material 6, selected by the color ``graphics.material.transparent`` or the index ``graphics.material.indexTransparent``."""
    material7: VSettingsMaterial
    """material 7, selected by the color ``graphics.material.glass`` or the index ``graphics.material.indexGlass``."""
    material8: VSettingsMaterial
    """material 8, selected by the color ``graphics.material.mirror`` or the index ``graphics.material.indexMirror``."""
    material9: VSettingsMaterial
    """material 9, selected by the color ``graphics.material.emission`` or the index ``graphics.material.indexEmission``."""
    globalFogColor: Tuple[float,float,float,float]
    """RGBA color of the fog, see globalFogDensity."""
    globalFogDensity: float
    """density of an exponential fog, relative to the size of the scene: a face at the distance d is mixed with globalFogColor by the factor exp(-globalFogDensity d / D), D the diameter of the scene; 0 switches the fog off; it becomes visible from about 1; the modern renderer draws the same fog."""
    imageSizeFactor: int
    """renders the image smaller by this factor in each direction, which is faster (2: 4 times fewer rays), e.g. while adjusting a scene; ``SC.renderer.RedrawAndGetImage`` then returns the smaller image; range=1..16."""
    keepWindowActive: bool
    """special flag, handle with care; True: the raytracer lets the render window process its events during long images (> 2 seconds), as otherwise the window may time out before the image is finished."""
    lightRadiusVariations: int
    """the number of samples of each light with a lightRadius > 0 (openGL.light0.lightRadius, ...), which gives soft shadows on the faces seen directly; 1 gives hard shadows; the samples lie on a spiral over the disk of the light, rotated from hit to hit, so few samples give grain, which the shadow map smooths (advanced.shadowScalingFactor, advanced.shadowSmoothingSteps); the default 12 gives blurred shadows with the default smoothing, 31 for a little more detail at about 10 % more time; the samples are traced at the edges of shadows only (advanced.adaptiveShadowSamples); the modern renderer draws soft shadows if this value is > 1, with its own samples; range=1..256."""
    maxReflectionDepth: int
    """maximum number of reflections traced for one ray, range=0..32; each transparent face passed counts as well; 2 to 4 suffice usually, more cost time where mirrors face each other."""
    maxTransparencyDepth: int
    """maximum number of transparent faces a ray passes, range=0..32; a ray through a closed body passes two faces, so 2 shows the background through one body; each reflection counts as well; beyond it, the face is drawn opaque."""
    multiSampling: int
    """anti-aliasing: each pixel is the mean of multiSampling x multiSampling rays, which smooths edges, lines and text, and the grain of soft shadows and blurred reflections; the cost grows with its square (3: 9 times); range=1..4; this is the setting of the raytracer, not openGL.multiSampling."""
    numberOfThreads: int
    """Number of CPU-threads (max: 256) used by the raytracer; 0: the number of logical processors of the computer, which is the fastest choice in general; the threads belong to the raytracer alone, so it renders in parallel also while a solver runs and from the renderer thread."""
    reflectionSamples: int
    """the number of reflected rays per pixel on a surface whose material has a roughness > 0, spread over its cone for blurred reflections (only for the faces seen directly; a reflection in a reflection is sharp); 1 turns the blur off and gives sharp reflections at the cost of one ray; fewer rays are faster in proportion but grainy: 2 to 3 suffice for a roughness up to about 0.02, or with multiSampling = 2; range=1..256."""
    verbose: int
    """1: print the times and counters of each image; 2 and higher: further debug information."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsOpenGLAdvanced
class VSettingsOpenGLAdvanced:
    """Advanced settings for openGL."""
    clippingPlaneColor: Tuple[float,float,float,float]
    """RGBA color for clipping plane; if alpha-channel is 0, the cutting plane is not drawn; if alpha-channel is 1, the clippingPlaneColor is used; if alpha-channel is 2, the color of the object interior is used as clipping plane color (which may look strange in case of object-in-object); see also view.camera for clipping plane options."""
    curvedTriangleContourMinTiling: int
    """minimum number of subdivisions per edge of a 6-node (curved) triangle or quadratic line with a contour color, at most curvedTriangleMaxTiling, so that the value of a flat quadratic element is not drawn as one flat triangle; 1 subdivides them by their curvature only, as the others; see curvedTriangleTilingAngle."""
    curvedTriangleMaxTiling: int
    """maximum number of subdivisions per edge of a 6-node (curved) triangle or quadratic line; see curvedTriangleTilingAngle."""
    curvedTriangleTilingAngle: float
    """6-node (curved) triangles of a TriangleList (key triangles6) are drawn as flat triangles, split when they are drawn: each edge is subdivided until the angle between its end tangents, and between the given normals of its nodes, falls below this angle (in degrees), at most curvedTriangleMaxTiling times, and the inside follows its three edges - 15 degrees give 24 segments around a full cylinder, and a surface curved in one direction is not subdivided along the other; 0 draws each as 1 flat triangle; used by the raytracer as well."""
    depthSorting: bool
    """OpenGL renderer: True (slower) sorts the triangles by their depth to remove the artifacts of transparency, which works if the triangles do not intersect or come close (refine the triangle meshes); False: no sorting (faster); the modern renderer always sorts the transparent faces and ignores this flag."""
    enableLighting: bool
    """generally enable lighting (otherwise, colors of objects are used); OpenGL: glEnable(GL_LIGHTING)."""
    faceNormalsColor: Tuple[float,float,float,float]
    """global RGBA color for face normals."""
    initialCenterPoint: Tuple[float,float,float]
    """the point at the center of the view at renderer startup, in the coordinates of the view, which initialModelRotation turns: a point p of the model is at the center with initialCenterPoint = R.T @ p, R = initialModelRotation; overwritten if autoFitScene = True; only used in case that modelCentricView=True."""
    initialMaxSceneSize: float
    """initial maximum scene size (auto: diagonal of cube with maximum scene coordinates); used for 'zoom all' functionality and for visibility of objects; overwritten if autoFitScene = True."""
    initialModelRotation: ArrayLike
    """initial model rotation matrix for OpenGl; in python use e.g.: initialModelRotation=[[1,0,0],[0,1,0],[0,0,1]]; the transpose of the rotation matrix of the rotationVector of renderer.SetModelView; only used in case that modelCentricView=True."""
    initialZoom: float
    """initial zoom of scene, half the visible height of the view; overwritten/ignored if autoFitScene = True."""
    lightModelLocalViewer: bool
    """True: the camera origin is used to compute shininess effects (more realistic); maps to OpenGL glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER,...)."""
    lightModelTwoSide: bool
    """enlighten also backside of object; may cause problems on some graphics cards and lead to slower performance; maps to OpenGL glLightModeli(GL_LIGHT_MODEL_TWO_SIDE,...)."""
    lineSmooth: bool
    """draw the lines smooth: the modern renderer fades out their edges over one pixel, the OpenGL renderer uses GL_LINE_SMOOTH."""
    polygonOffset: float
    """general polygon offset for polygons, except for shadows; use this parameter to draw polygons behind lines to reduce artifacts for very large or small models."""
    shadeModelSmooth: bool
    """True: turn on smoothing for shaders, which uses vertex normals to smooth surfaces."""
    shadowMapResolution: int
    """the modern renderer (exudyn.special.renderer.useModern) draws the shadow of a light with light*.shadow > 0 from a shadow map of up to 3 cascades of this many pixels in each direction (at most 4096), which cover the part of the scene the view sees, split along the depth of the view, so that zooming in sharpens the shadows and the near shadows are as sharp as the far ones; a larger map gives sharper shadow edges and costs 12 bytes per pixel and light on the graphics card; the value is rounded to the nearest multiple of 256 in 256..4096, the sizes on which the soft shadows of light*.lightRadius work; the OpenGL renderer draws shadow volumes and ignores this setting."""
    shadowPolygonOffset: float
    """the offset of the shadow volumes of the OpenGL 1.x renderer, in 10 times the depth resolution, the same at every size of the scene; increase it against shadows of a face on itself, reduce it if a shadow starts detached from a thin body; handle with care."""
    showBoundingBox: bool
    """show scene bounding box (red), as available in renderState.boundingBox; NOTE that the bounding box is only updated with ZoomAll or at startup; this is a debug flag and it may show reasongs for strange ZoomAll behavior, as ZoomAll should zoom to the bounding box; does only work for perspective=0."""
    vertexNormalsColor: Tuple[float,float,float,float]
    """global RGBA color for vertex normals."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsLight
class VSettingsLight:
    """Settings for lights."""
    constantAttenuation: float
    """constant attenuation coefficient of this light, this is a constant factor that attenuates the light source; attenuation factor = 1/(kc +kl*d + kq*d*d); (kc,kl,kq)=(1,0,0) means no attenuation; only used for lights, where last component of light position is 1."""
    diffuse: float
    """diffuse value of this light."""
    enable: bool
    """turn this light on or off; the four lights light0 to light3 of visualizationSettings.openGL are OpenGL GL_LIGHT0 to GL_LIGHT3, and each of them can cast a shadow - see shadow below."""
    lightRadius: float
    """radius of the light for soft shadows, used by the raytracer and the modern renderer: if raytracer.lightRadiusVariations>1, this value defines the radius of the light, converting point lights into distributed lights (slower); for a directional light (4th component of position 0), it is the angular radius in radians, e.g. 0.0047 for the sun; the modern renderer draws the penumbra of this size from the shadow map (shadow > 0), the OpenGL 1.x renderer draws hard shadows."""
    linearAttenuation: float
    """linear attenuation coefficient of this light, this is a linear factor for attenuation of the light source with distance."""
    position: Tuple[float,float,float,float]
    """4D position vector of this light; the 4th value should be 0 for directional lights that are (almost) infinitely far away, like the sun, but 1 for position-based lights (and for the attenuation factor to be computed); if this light casts a shadow, its position decides where the shadow falls, so it has to be at a reasonable place for the scene; see opengl manuals."""
    quadraticAttenuation: float
    """quadratic attenuation coefficient of this light, this is a quadratic factor for attenuation of the light source with distance."""
    shadow: float
    r"""in OpenGL renderer, the shadow parameter :math:`\in [0 ... 1]` prescribes the amount of shadow of this light that is added to the scene, using its position (or only its direction); every light can cast a shadow and the effects accumulate; if this parameter is different from 0, rendering of triangles becomes approx. 5 times more expensive, so take care in case of complex scenes; for complex object, such as spheres with fine resolution or for particle systems, the present approach has limitations and leads to artifacts and unrealistic shadows; for raytracer, shadow is included by a physics-based model for each light if shadow>0, accumulating effects of each light source; the openGL renderer computes shadows with shadow volumes and approximates a directional light by enlarging its direction to a multiple of maxSceneSize, while the raytracer uses the direction itself."""
    specular: float
    """specular value of this light."""
    useCameraFrame: bool
    """set False to set light positions and directions relative to model frame; True: lights are in camera frame, not following the visual transformations; this was True up to Exudyn 1.9.174."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsOpenGL
class VSettingsOpenGL:
    """OpenGL settings for 2D and 3D rendering - with many settings also used for raytracer. For further details and backgrounds also see OpenGL 1.3 functionality on the web."""
    advanced: VSettingsOpenGLAdvanced
    """advanced settings for openGL."""
    light0: VSettingsLight
    """settings for light0 and shadow."""
    light1: VSettingsLight
    """settings for light1 and shadow."""
    light2: VSettingsLight
    """settings for light2 and shadow."""
    light3: VSettingsLight
    """settings for light3 and shadow."""
    drawFaceNormals: bool
    """draws triangle normals, e.g. at center of triangles; used for debugging of faces."""
    drawNormalsLength: float
    """length of normals; used for debugging."""
    drawVertexNormals: bool
    """draws vertex normals; used for debugging."""
    faceEdgesColor: Tuple[float,float,float,float]
    """global RGBA color for face edges."""
    faceTransparencyGlobal: float
    """in case that facesTransparent=True this represents the max alpha-transparency."""
    lightModelAmbient: Tuple[float,float,float,float]
    """global ambient light (needed for faces that are close to orthogonal to light or faces in shadow region); maps to OpenGL glLightModeli(GL_LIGHT_MODEL_AMBIENT,[r,g,b,a]); also used by raytracer."""
    lineWidth: float
    """width in pixels of the lines, circles, points and edges of the scene."""
    materialShininess: float
    """shininess of material."""
    materialSpecular: Tuple[float,float,float,float]
    """RGBA specular color of material."""
    multiSampling: int
    """NOTE: this parameter must be set before starting renderer; later changes are not affecting visualization; multi sampling turned off (<=1) or turned on to given values (2, 3, 4, 8 or 16); increases the graphics buffers and might crash due to graphics card memory limitations; only works if supported by hardware; if it does not work, try to change 3D graphics hardware settings!"""
    showTextures: bool
    """True: the triangles of a TriangleList with a texture are drawn with it, by OpenGL and by the raytracer; False: with the colors of their points."""
    zMaxSceneFactor: float
    """factor multiplied with maxSceneSize to avoid clipping of modelview; larger values reduce clipping of near or far objects, but may lead to artifacts (so-called Z-fighting)."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsExportImages
class VSettingsExportImages:
    """Functionality to export images of view0 to files (PNG or TGA format) which can be used to create animations; in order to activate image recording during the solution process, set SolutionSettings.recordImagesInterval accordingly."""
    heightAlignment: int
    """alignment of exported image height; using a value of 2 helps to reduce problems with video conversion (additional horizontal lines are lost)."""
    imageSize: Tuple[int,int]
    """the width and height in pixels of an exported image and of SC.renderer.RedrawAndGetImage() with the modern renderer (exudyn.special.renderer.useModern), which draws the image into an offscreen target of this size independent of the window, so that a hidden window or a small screen does not limit the image; [0, 0]: the size of the window; the OpenGL renderer reads its window and ignores this setting."""
    saveImageFileCounter: int
    """current value of the counter which is used to consecutively save frames (images) with consecutive numbers."""
    saveImageFileName: str
    """filename (without extension!) and (relative) path for image file(s) with consecutive numbering (e.g., frame0000.png, frame0001.png,...); ; directory will be created if it does not exist."""
    saveImageFormat: str
    """format of an exported image, ``PNG`` or ``TGA``; ``TGA`` has the highest compatibility with all platforms. The drawing elements of a scene as data - lines, triangles, texts, each with the item that drew it - are ``SC.renderer.GetGraphicsData()``."""
    saveImageSingleFile: bool
    """True: only save single files with given filename, not adding numbering; False: add numbering to files, see saveImageFileName."""
    saveImageTimeOut: int
    """timeout in milliseconds for saving a frame as image to disk; this is the amount of time waited for redrawing, which also covers slow renderings such as the raytracer, while a renderer that does not respond does not block forever; increase for very complex scenes."""
    widthAlignment: int
    """alignment of exported image width; using a value of 4 helps to reduce problems with video conversion (additional vertical lines are lost)."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsControls
class VSettingsControls:
    """The buttons, sliders and labels of the render window, which SC.renderer.AddButton, AddSlider and AddLabel and exudyn.interactive.WindowControls add: whether they and the scopes are in the images, the shift of all of them, the look of an element added without it, and the column in which WindowControls places the elements without location."""
    backgroundColor: Tuple[float,float,float,float]
    """color of an element added without backgroundColor; its alpha value is the transparency; NOTE: only for elements added afterwards, changing it does not change existing elements."""
    columnWidth: float
    """width of the elements in the column of WindowControls, relative to the window width; NOTE: only for elements added afterwards."""
    fontSize: float
    """size of the text in points, as view0.window.globalFontSize, scaled with the display scaling, of an element added without fontSize; NOTE: only for elements added afterwards, changing it does not change existing elements."""
    left: float
    """left edge of the column of WindowControls, relative to the window width; NOTE: only for elements added afterwards, changing it does not move existing elements, offset moves them."""
    offset: Tuple[float,float]
    """shift [dx, dy] of all buttons, sliders and labels, relative to the window width and height, dy downwards; added to their locations at every frame, for drawing and for the mouse, while GetControls() gives the locations unchanged; a script or the settings dialog moves the elements with it, and dragging an element with CTRL and the left mouse button sets it."""
    rowGap: float
    """vertical space between two elements in the column of WindowControls, relative to the window height; NOTE: only for elements added afterwards."""
    rowHeight: float
    """height of each element in the column of WindowControls, relative to the window height; NOTE: only for elements added afterwards."""
    showInImages: bool
    """True: the buttons, sliders and labels and the scopes are in the images: OpenGL draws them into the saved images of the window and RedrawAndGetImage(), the raytracer into the images it makes without the window, RedrawAndGetImage(useRaytracer=True); False: they are only on the screen; a window with the raytracer has the scopes in its frames anyway."""
    textColor: Tuple[float,float,float,float]
    """color of the text of an element added without color; NOTE: only for elements added afterwards, changing it does not change existing elements."""
    top: float
    """upper edge of the column of WindowControls, relative to the window height from its top; below the texts which the renderer writes at the top left corner; with the color bar of a contour plot shown, about 0.5, so that the column does not overlap it - the value depends on the aspect ratio of the window and the font sizes; NOTE: only for elements added afterwards, changing it does not move existing elements, offset moves them."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsInteractiveAdvanced
class VSettingsInteractiveAdvanced:
    """Advanced settings for interactive."""
    highlightColor: Tuple[float,float,float,float]
    """RGBA color for highlighted item; 4th value is alpha-transparency."""
    highlightOtherColor: Tuple[float,float,float,float]
    """RGBA color for other items (which are not highlighted); 4th value is alpha-transparency."""
    joystickScaleRotation: float
    """rotation scaling factor for joystick input."""
    joystickScaleTranslation: float
    """translation scaling factor for joystick input."""
    keypressRotationStep: float
    """rotation increment per keypress in degree (full rotation = 360 degree)."""
    keypressTranslationStep: float
    """translation increment per keypress relative to window size."""
    mouseMoveRotationFactor: float
    """rotation increment per 1 pixel mouse movement in degree."""
    pauseWithSpacebar: bool
    """True: during simulation, space bar can be pressed to pause simulation."""
    selectionDoubleClick: bool
    """True: a double click with the left mouse button selects an item, and a single click only activates the window, e.g. when coming back from the solution viewer; False: a single click selects, which is quicker for checking many items one after the other."""
    selectionHighlights: bool
    """True: the item selected with the left mouse button is highlighted (default: red)."""
    selectionLeftMouse: bool
    """True: a click with the left mouse button on an item selects it and shows its basic information; a double click or a single click, see selectionDoubleClick."""
    selectionLeftMouseItemTypes: int
    """binary flags (1,2,4,8,16) for (Node,Object,Marker,Load,Sensor) that are selected with the left mouse button."""
    selectionRightMouse: bool
    """True: enable right mouse click on items to show dictionary (read only!)."""
    selectionRightMouseGraphicsData: bool
    """True: right mouse click on items also shows GraphicsData information for inspectation (may sometimes be very large and may not fit into dialog for large graphics objects!)."""
    zoomStepFactor: float
    """change of zoom per keypress (keypad +/-) or mouse wheel increment."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VSettingsInteractive
class VSettingsInteractive:
    """Functionality to interact with render window; includes special rotation and zoom factors, item-highlighting, marker tracking, item selection and keyPressUserFunction."""
    advanced: VSettingsInteractiveAdvanced
    """advanced interactive visualization settings."""
    controls: VSettingsControls
    """settings of the buttons, sliders and labels of the render window."""
    autoRotateModelView: bool
    """True: rotate model view with autorotation."""
    autoRotationVelocity: Tuple[float,float,float]
    """Angular velocity vector for auto-rotation of scene (only visualization view is rotated, not the model itself!)."""
    highlightItemIndex: int
    """index of item that shall be highlighted (e.g., to find item which cauess problems); if set -1, no item is highlighted."""
    highlightItemType: ItemType
    """item type (Node, Object, ...) that shall be highlighted (e.g., to find item which cauess problems)."""
    highlightMbsNumber: int
    """index of main system (mbs) for which the item shall be highlighted; number is related to the ID in SystemContainer (first mbs = 0, second = 1, ...)."""
    ignoreKeys: bool
    """True: ignore keyboard input except escape and 'F2' keys; used for interactive mode, e.g., to perform kinematic analysis; This flag can be switched with key 'F2'; if ignoreKeys=True, then keyPressUserFunction can be used!"""
    keyPressUserFunction: Any
    """add a Python function f(key, action, mods) here, which is called every time a key is pressed; set this parameter to 0 (int) in order to deactivate it; the user function is only called if interactive.ignoreKeys=True; function shall return true, if key has been processed; Example: ``def f(key, action, mods): print('key=',key)``; use chr(key) to convert key codes [32 ...96] to ascii; special key codes (>256) are provided in the exudyn.KeyCode enumeration type; key action needs to be checked (0=released, 1=pressed, 2=repeated); mods provide information (binary) for SHIFT (1), CTRL (2), ALT (4), Super keys (8), CAPSLOCK (16)."""
    logMouseCoordinates: bool
    """True: if showMouseCoordinates=True, also log mouse coordinates (transformed to model coordinates); only works for axis-aligned ortho-projections and shows the coordinates of the current plane."""
    useJoystickInput: bool
    """True: read joystick input (use 6-axis joystick with lowest ID found when starting renderer window) and interpret as (x,y,z) position and (rotx, roty, rotz) rotation: as available from 3Dconnexion space mouse and maybe others as well; set to False, if external joystick makes problems ..."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for VisualizationSettings
class VisualizationSettings:
    """Top structure for all visualization settings in Exudyn."""
    bodies: VSettingsBodies
    """body visualization settings."""
    connectors: VSettingsConnectors
    """connector visualization settings."""
    contact: VSettingsContact
    """contact visualization settings."""
    contour: VSettingsContour
    """contour plot visualization settings."""
    dialogs: VSettingsDialogs
    """dialogs settings."""
    exportImages: VSettingsExportImages
    """settings for exporting (saving) images to files in order to create animations."""
    general: VSettingsGeneral
    """general visualization settings."""
    interactive: VSettingsInteractive
    """Settings for interaction with renderer."""
    loads: VSettingsLoads
    """load visualization settings."""
    markers: VSettingsMarkers
    """marker visualization settings."""
    nodes: VSettingsNodes
    """node visualization settings."""
    openGL: VSettingsOpenGL
    """OpenGL rendering settings."""
    raytracer: VSettingsRaytracer
    """Raytracer settings (builds on OpenGL rendering settings)."""
    sensors: VSettingsSensors
    """sensor visualization settings."""
    view0: VSettingsView
    """Settings for main view 0."""
    view1: VSettingsView
    """Settings for sub-view 1."""
    view2: VSettingsView
    """Settings for sub-view 2."""
    view3: VSettingsView
    """Settings for sub-view 3."""
    def GetDictionary(self) -> dict: ...
    def SetDictionary(self, d: dict) -> None: ...

#information for CSolverTimer
class CSolverTimer:
    """Structure for timing in solver. Each Real variable is used to measure the CPU time which certain parts of the solver need. This structure is only active if the code is not compiled with the __FAST_EXUDYN_LINALG option and if displayComputationTime is set True. Timings will only be filled, if useTimer is True."""
    AERHS: float
    """time for residual evaluation of algebraic equations right-hand-side."""
    errorEstimator: float
    """for explicit solvers, additional evaluation."""
    factorization: float
    """solve or inverse."""
    integrationFormula: float
    """time spent for evaluation of integration formulas."""
    jacobianAE: float
    """jacobian of algebraic equations (not counted in sum)."""
    jacobianODE1: float
    """jacobian w.r.t. coordinates of ODE1 equations (not counted in sum)."""
    jacobianODE2: float
    """jacobian w.r.t. coordinates of ODE2 equations (not counted in sum)."""
    jacobianODE2_t: float
    """jacobian w.r.t. coordinates_t of ODE2 equations (not counted in sum)."""
    massMatrix: float
    """mass matrix computation."""
    newtonIncrement: float
    """Jac:math:`^{-1}` * RHS; backsubstitution."""
    ODE1RHS: float
    """time for residual evaluation of ODE1 right-hand-side."""
    ODE2RHS: float
    """time for residual evaluation of ODE2 right-hand-side."""
    overhead: float
    """overhead, such as initialization, copying and some matrix-vector multiplication."""
    postNewton: float
    """discontinuous iteration / PostNewtonStep."""
    python: float
    """time spent for Python functions."""
    reactionForces: float
    """CqT * lambda."""
    realtimeIdleCPU: float
    """time waited for next frame to compute and draw if timeIntegration.realtime.active is True."""
    @overload
    def Reset(useSolverTimer) -> None: ...
    @overload
    def StartTimer(value) -> None: ...
    @overload
    def StopTimer(value) -> None: ...
    @overload
    def Sum() -> float: ...
    @overload
    def ToString() -> str: ...
    total: float
    """total time measured between start and end of computation (static/dynamics), with the computations of the initialization such as the factorization of the initial accelerations; without opening the files and allocating the data."""
    totalJacobian: float
    """time for all jacobian computations."""
    userFunctions: float
    """time spent in user functions of items and of the system (e.g. preStep), called in the computation thread; within the other timers (not counted in sum)."""
    useTimer: bool
    """flag to decide, whether the timer is used (true) or not."""
    visualization: float
    """time spent for visualization in computation thread."""
    writeSolution: float
    """time for writing solution."""

#information for SolverIterationData
class SolverIterationData:
    """Solver internal structure for counters, steps, step size, time, etc.; solution vectors, residuals, etc. are SolverLocalData. The given default values are overwritten by the simulationSettings when initializing the solver."""
    adaptiveStep: bool
    """True: the step size may be reduced if step fails; no automatic stepsize control."""
    automaticStepSize: bool
    """True: if timeIntegration.automaticStepSize == True AND chosen integrators supports automatic step size control (e.g., DOPRI5); False: constant step size used (step may be reduced if adaptiveStep=True)."""
    automaticStepSizeError: float
    r"""estimated error (relative to atol + rtol*solution) of last step; must be :math:`\le 1`  for a step to be accepted."""
    currentStepIndex: int
    """current step index; :math:`i`."""
    currentStepSize: float
    """stepSize of current step."""
    currentTime: float
    """holds the current simulation time, copy of state.current.time; interval is [startTime,tEnd]; in static solver, duration is loadStepDuration."""
    discontinuousIteration: int
    """number of current discontinuous iteration."""
    discontinuousIterationsCount: int
    """count total number of discontinuous iterations (min. 1 per step)."""
    endTime: float
    """end time of static/dynamic solver."""
    initialStepSize: float
    """initial stepSize for dynamic solver; only used, if automaticStepSize is activated."""
    lastStepSize: float
    """stepSize suggested from last step or by initial step size; only used, if automaticStepSize is activated."""
    maxStepSize: float
    """constant or maximum stepSize."""
    minStepSize: float
    """minimum stepSize for static/dynamic solver; only used, if automaticStepSize is activated."""
    newtonJacobiCount: int
    """count total Newton jacobian computations."""
    newtonSteps: int
    """number of current newton steps."""
    newtonStepsCount: int
    """count total Newton steps."""
    numberOfSteps: int
    """number of time steps (if fixed size); :math:`n`."""
    recommendedStepSize: float
    """recommended step size :math:`h_{recom}` after PostNewton(...): :math:`h_{recom} < 0`: no recommendation, :math:`h_{recom}==0`: use minimum step size, :math:`h_{recom}>0`: use specific step size, if no smaller size requested by other reason."""
    rejectedAutomaticStepSizeSteps: int
    """count the number of rejected steps in case of automatic step size control (rejected steps are repeated with smaller step size)."""
    rejectedModifiedNewtonSteps: int
    """count the number of rejected modified Newton steps (switch to full Newton)."""
    startTime: float
    """time at beginning of time integration."""
    @overload
    def ToString() -> str: ...

#information for SolverConvergenceData
class SolverConvergenceData:
    """Solver internal structure for convergence information: residua, iteration loop errors and error flags. For detailed behavior of these flags, visit the source code!"""
    contractivity: float
    """Newton contractivity = geometric decay of error in every step."""
    discontinuousIterationError: float
    """error of discontinuous iterations (contact, friction, ...) outside of Newton iteration."""
    discontinuousIterationSuccessful: bool
    """true, if last discontinuous iteration had success (failure may be recovered by adaptive step)."""
    errorCoordinateFactor: float
    """factor may include the number of system coordinates to reduce the residual."""
    @overload
    def InitializeData() -> None: ...
    jacobianUpdateRequested: bool
    """true, if a jacobian update is requested in modified Newton (determined in previous step)."""
    lastResidual: float
    """last Newton residual to determine contractivity."""
    linearSolverCausingRow: int
    """-1 if successful, 0 ... n-1, the system equation (=coordinate) index which may have caused the problem, at which the linear solver failed."""
    linearSolverFailed: bool
    """true, if linear solver failed to factorize."""
    massMatrixNotInvertible: bool
    """true, if mass matrix is not invertable during initialization or solution (explicit solver)."""
    newtonConverged: bool
    """true, if Newton has (finally) converged."""
    newtonSolutionDiverged: bool
    """true, if Newton diverged (may be recovered)."""
    residual: float
    """current Newton residual."""
    stepReductionFailed: bool
    """true, if iterations over time/static steps failed (finally, cannot be recovered)."""
    stopNewton: bool
    """set true by Newton, if Newton was stopped, e.g., because of exceeding iterations or linear solver failed."""

#information for SolverOutputData
class SolverOutputData:
    """Solver internal structure for output modes, output timers and counters."""
    constraintDriftItem: str
    """the item of constraintDriftMaximum, as object 5 or node 3."""
    constraintDriftMaximum: float
    """the largest drift of the position-level constraints found by timeIntegration.generalizedAlpha.checkConstraintDrift in this run; -1 if not checked."""
    constraintDriftTime: float
    """the time of constraintDriftMaximum."""
    cpuLastTimePrinted: float
    """CPU time when output has been printed last time."""
    cpuSolverStartTime: float
    """CPU start time of main solver (not including initial conditions); cpuSolverStartTime-cpuStartTime gives time for initialization."""
    cpuStartTime: float
    """CPU start time of computation (starts counting at computation of initial conditions)."""
    finishedSuccessfully: bool
    """flag is false until solver functions SolveSteps)...) or SolveSystem(...) finished successfully (can be used as external trigger)."""
    initialConstraintsResidualPosition: float
    """the largest absolute residual of the constraints with the initial positions, computed at the start of the time integration if timeIntegration.generalizedAlpha.checkInitialConstraints is True; -1 if not computed."""
    initialConstraintsResidualVelocity: float
    """the largest absolute residual of the velocity-level constraints with the initial velocities, after their projection if timeIntegration.generalizedAlpha.projectInitialVelocities is True; -1 if not computed."""
    initializationSuccessful: bool
    """flag is set during call to InitializeSolver(...); reasons for failure are multiple, either inconsistent solver settings are used, files cannot be written (file locked), or initial conditions could not be computed."""
    @overload
    def InitializeData() -> None: ...
    initialVelocitiesProjected: bool
    """True if the initial velocities have been projected onto the constraints (timeIntegration.generalizedAlpha.projectInitialVelocities)."""
    lastDiscontinuousIterationsCount: int
    """discontinuous iterations count when written to console (or file) last time."""
    lastImageRecorded: float
    """simulation time when last image has been recorded."""
    lastNewtonJacobiCount: int
    """jacobian update count when written to console (or file) last time."""
    lastNewtonStepsCount: int
    """newton steps count when written to console (or file) last time."""
    lastRestartWritten: float
    """simulation time when the restart file has been written last."""
    lastSensorsWritten: float
    """simulation time when last sensors have been written."""
    lastSolutionWritten: float
    """simulation time when last solution has been written."""
    lastVerboseStepIndex: int
    """step index when last time written to console (or file)."""
    multiThreadingMode: int
    """multithreading mode that has been used: 0=None (serial), 1=multithreading, 2=multithreading with load balancing; (modes new since 2025-06, V1.9.198)."""
    numberOfThreadsUsed: int
    """number of threads that have been used in simulation."""
    restartTime: float
    """simulation time from which the solver continued with the restart file (solution.restart.continueIfAvailable); -1 if it started at the start time."""
    simulationStoppedByCtrlC: bool
    """flag (initialized false) is set true when the user stopped the simulation by CTRL-C in the console or by the interrupt of an IPython kernel (Spyder); see exudyn.special.solver.throwErrorWithCtrlC."""
    simulationStoppedByUser: bool
    """flag (initialized false) is set true when user stops the simulation (press Q, Escape, CTRL-C, etc.)."""
    simulationStoppedByUserFunction: bool
    """flag (initialized false) is set true when a user function (PreStep, PostNewton, etc.) sends termination signal."""
    simulationTimeout: bool
    """flag (initialized false) is set true when exudyn.special.solver.timeout is reached (and timeout is >= 0)."""
    stepInformation: int
    """this is a copy of the solvers stepInformation used for console output."""
    verboseMode: int
    """this is a copy of the solvers verboseMode used for console output."""
    verboseModeFile: int
    """this is a copy of the solvers verboseModeFile used for file."""
    writeToSolutionFile: bool
    """if false, no solution file is generated and no file is written."""
    writeToSolverFile: bool
    """if false, no solver output file is generated and no file is written."""

#information for MainSolverStatic
class MainSolverStatic:
    """PyBind interface (trampoline) class for static solver. With this interface, the static solver and its substructures can be accessed via Python. NOTE that except from SolveSystem(...), these functions are only intended for experienced users and they need to be handled with care, as unexpected crashes may happen if used inappropriate. Furthermore, the functions have a lot of overhead (performance much lower than internal solver) due to Python interfaces, and should thus be used for small systems. To access the solver in Python, write:; ; ; ``solver = MainSolverStatic()``; ; ; and hereafter you can access all data and functions via 'solver'."""
    conv: SolverConvergenceData
    """all information about tolerances, errors and residua."""
    it: SolverIterationData
    """all information about iterations (steps, discontinuous iteration, newton,...)."""
    newton: NewtonSettings
    """copy of newton settings from timeint or staticSolver."""
    output: SolverOutputData
    """output modes and timers for exporting solver information and solution."""
    timer: CSolverTimer
    """timer which measures the CPU time of solver sub functions."""
    @overload
    def CheckInitialized(mainSystem) -> bool: ...
    @overload
    def ComputeAlgebraicEquations(mainSystem, velocityLevel=False) -> None: ...
    @overload
    def ComputeJacobianAE(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., velocityLevel=False) -> None: ...
    @overload
    def ComputeJacobianODE1RHS(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., computeLoadsJacobian=0) -> None: ...
    @overload
    def ComputeJacobianODE2RHS(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., computeLoadsJacobian=0) -> None: ...
    @overload
    def ComputeLoadFactor(simulationSettings) -> float: ...
    @overload
    def ComputeMassMatrix(mainSystem, scalarFactor=1.) -> None: ...
    @overload
    def ComputeNewtonJacobian(mainSystem, simulationSettings) -> None: ...
    @overload
    def ComputeNewtonResidual(mainSystem, simulationSettings) -> float: ...
    @overload
    def ComputeNewtonUpdate(mainSystem, simulationSettings, initial=True) -> None: ...
    @overload
    def ComputeODE2RHS(mainSystem) -> None: ...
    @overload
    def DiscontinuousIteration(mainSystem, simulationSettings) -> bool: ...
    @overload
    def FinalizeSolver(mainSystem, simulationSettings) -> None: ...
    @overload
    def FinishStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def GetAEsize() -> int: ...
    @overload
    def GetDataSize() -> int: ...
    @overload
    def GetErrorString() -> str: ...
    @overload
    def GetLinearSolverInfo() -> Any: ...
    @overload
    def GetNewtonSolution() -> ArrayLike: ...
    @overload
    def GetODE1size() -> int: ...
    @overload
    def GetODE2size() -> int: ...
    @overload
    def GetSimulationEndTime(simulationSettings) -> float: ...
    @overload
    def GetSolverName() -> str: ...
    @overload
    def GetSystemJacobian(sparse=False) -> Any: ...
    @overload
    def GetSystemMassMatrix(sparse=False) -> Any: ...
    @overload
    def GetSystemResidual() -> ArrayLike: ...
    @overload
    def HasAutomaticStepSizeControl(mainSystem, simulationSettings) -> bool: ...
    @overload
    def IncreaseStepSize(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolver(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeSolverData(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverInitialConditions(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverOutput(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverPreChecks(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def IsStaticSolver() -> bool: ...
    @overload
    def IsVerboseCheck(level) -> bool: ...
    loadStepGeometricFactor: float
    """multiplicative load step factor; this factor is computed from loadStepGeometric parameters in SolveSystem(...)."""
    @overload
    def Newton(mainSystem, simulationSettings) -> bool: ...
    @overload
    def PostInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def PreInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def ReduceStepSize(mainSystem, simulationSettings, severity) -> bool: ...
    @overload
    def SetSystemJacobian(systemJacobian) -> None: ...
    @overload
    def SetSystemMassMatrix(systemMassMatrix) -> None: ...
    @overload
    def SetSystemResidual(systemResidual) -> None: ...
    @overload
    def SolveSteps(mainSystem, simulationSettings) -> bool: ...
    @overload
    def SolveSystem(mainSystem, simulationSettings) -> bool: ...
    @overload
    def UpdateCurrentTime(mainSystem, simulationSettings) -> None: ...
    @overload
    def VerboseWrite(level, str) -> None: ...
    @overload
    def WriteCoordinatesToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSensorsToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSolutionFileHeader(mainSystem, simulationSettings) -> None: ...

#information for MainSolverImplicitSecondOrder
class MainSolverImplicitSecondOrder:
    """PyBind interface (trampoline) class for dynamic implicit solver. Note that this solver includes the classical Newmark method (set useNewmark True; with option of index 2 reduction) as well as the generalized-alpha method. With the interface, the dynamic implicit solver and its substructures can be accessed via Python. NOTE that except from SolveSystem(...), these functions are only intended for experienced users and they need to be handled with care, as unexpected crashes may happen if used inappropriate. Furthermore, the functions have a lot of overhead (still fast, but performance much lower than internal solver) due to Python interfaces, and should thus be used for small systems. To access the solver in Python, write:; ; ; ``solver = MainSolverImplicitSecondOrder()``; ; ; and hereafter you can access all data and functions via 'solver'.; In this solver, user functions are possible to extend the solver at certain parts, while keeping the overal C++ performance. User functions, which are added with SetUserFunction...(...), have the arguments (MainSolver, MainSystem, simulationSettings), except for ComputeNewtonUpdate which adds the initial flag as an additional argument and ComputeNewtonResidual, which returns the scalar residual."""
    conv: SolverConvergenceData
    """all information about tolerances, errors and residua."""
    it: SolverIterationData
    """all information about iterations (steps, discontinuous iteration, newton,...)."""
    newton: NewtonSettings
    """copy of newton settings from timeint or staticSolver."""
    output: SolverOutputData
    """output modes and timers for exporting solver information and solution."""
    timer: CSolverTimer
    """timer which measures the CPU time of solver sub functions; note that solver structures can only be written indirectly, e.g.,  timer=dynamicSolver.timer; timer.useTimer = False; dynamicSolver.timer=timer; however, dynamicSolver.timer.useTimer cannot be written."""
    alphaF: float
    """copy of parameter in timeIntegration.generalizedAlpha."""
    alphaM: float
    """copy of parameter in timeIntegration.generalizedAlpha."""
    @overload
    def CheckInitialized(mainSystem) -> bool: ...
    @overload
    def ComputeAlgebraicEquations(mainSystem, velocityLevel=False) -> None: ...
    @overload
    def ComputeJacobianAE(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., velocityLevel=False) -> None: ...
    @overload
    def ComputeJacobianODE1RHS(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., computeLoadsJacobian=0) -> None: ...
    @overload
    def ComputeJacobianODE2RHS(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., computeLoadsJacobian=0) -> None: ...
    @overload
    def ComputeLoadFactor(simulationSettings) -> float: ...
    @overload
    def ComputeMassMatrix(mainSystem, scalarFactor=1.) -> None: ...
    @overload
    def ComputeNewtonJacobian(mainSystem, simulationSettings) -> None: ...
    @overload
    def ComputeNewtonResidual(mainSystem, simulationSettings) -> float: ...
    @overload
    def ComputeNewtonUpdate(mainSystem, simulationSettings, initial=True) -> None: ...
    @overload
    def ComputeODE1RHS(mainSystem) -> None: ...
    @overload
    def ComputeODE2RHS(mainSystem) -> None: ...
    @overload
    def DiscontinuousIteration(mainSystem, simulationSettings) -> bool: ...
    factJacAlgorithmic: float
    """locally computed parameter from generalizedAlpha parameters."""
    @overload
    def FinalizeSolver(mainSystem, simulationSettings) -> None: ...
    @overload
    def FinishStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def GetAAlgorithmic() -> ArrayLike: ...
    @overload
    def GetAEsize() -> int: ...
    @overload
    def GetDataSize() -> int: ...
    @overload
    def GetErrorString() -> str: ...
    @overload
    def GetLinearSolverInfo() -> Any: ...
    @overload
    def GetNewtonSolution() -> ArrayLike: ...
    @overload
    def GetODE1size() -> int: ...
    @overload
    def GetODE2size() -> int: ...
    @overload
    def GetSimulationEndTime(simulationSettings) -> float: ...
    @overload
    def GetSolverName() -> str: ...
    @overload
    def GetStartOfStepStateAAlgorithmic() -> ArrayLike: ...
    @overload
    def GetSystemJacobian(sparse=False) -> Any: ...
    @overload
    def GetSystemMassMatrix(sparse=False) -> Any: ...
    @overload
    def GetSystemResidual() -> ArrayLike: ...
    @overload
    def HasAutomaticStepSizeControl(mainSystem, simulationSettings) -> bool: ...
    @overload
    def IncreaseStepSize(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolver(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeSolverData(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverInitialConditions(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverOutput(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverPreChecks(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def IsStaticSolver() -> bool: ...
    @overload
    def IsVerboseCheck(level) -> bool: ...
    newmarkBeta: float
    """copy of parameter in timeIntegration.generalizedAlpha."""
    newmarkGamma: float
    """copy of parameter in timeIntegration.generalizedAlpha."""
    @overload
    def Newton(mainSystem, simulationSettings) -> bool: ...
    @overload
    def PostInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def PostNewton(mainSystem, simulationSettings) -> float: ...
    @overload
    def PreInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def ReduceStepSize(mainSystem, simulationSettings, severity) -> bool: ...
    @overload
    def SetSystemJacobian(systemJacobian) -> None: ...
    @overload
    def SetSystemMassMatrix(systemMassMatrix) -> None: ...
    @overload
    def SetSystemResidual(systemResidual) -> None: ...
    @overload
    def SetUserFunctionComputeNewtonJacobian(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionComputeNewtonResidual(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionComputeNewtonUpdate(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionDiscontinuousIteration(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionFinishStep(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionInitializeStep(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionNewton(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionPostNewton(mainSystem, userFunction) -> None: ...
    @overload
    def SetUserFunctionUpdateCurrentTime(mainSystem, userFunction) -> None: ...
    @overload
    def SolveSteps(mainSystem, simulationSettings) -> bool: ...
    @overload
    def SolveSystem(mainSystem, simulationSettings) -> bool: ...
    spectralRadius: float
    """copy of parameter in timeIntegration.generalizedAlpha."""
    @overload
    def UpdateCurrentTime(mainSystem, simulationSettings) -> None: ...
    @overload
    def VerboseWrite(level, str) -> None: ...
    @overload
    def WriteCoordinatesToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSensorsToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSolutionFileHeader(mainSystem, simulationSettings) -> None: ...

#information for MainSolverExplicit
class MainSolverExplicit:
    """PyBind interface (trampoline) class for dynamic explicit solver. Note that this solver includes the 1st order explicit Euler scheme and the 4th order Runge-Kutta scheme with 5th order error estimation (DOPRI5). With the interface, the solver and its substructures can be accessed via Python. NOTE that except from SolveSystem(...), these functions are only intended for experienced users and they need to be handled with care, as unexpected crashes may happen if used inappropriate. Furthermore, the functions have a lot of overhead (still fast, but performance much lower than internal solver) due to Python interfaces, and should thus be used for small systems. To access the solver in Python, write; ; ; ``solver = MainSolverExplicit()``; ; ; and hereafter you can access all data and functions via 'solver'.; In this solver, no user functions are possible, but you can use SolverImplicitSecondOrder instead (turning off Newton gives explicit scheme ...)."""
    conv: SolverConvergenceData
    """all information about tolerances, errors and residua."""
    it: SolverIterationData
    """all information about iterations (steps, discontinuous iteration, newton,...)."""
    output: SolverOutputData
    """output modes and timers for exporting solver information and solution."""
    timer: CSolverTimer
    """timer which measures the CPU time of solver sub functions."""
    @overload
    def ComputeLoadFactor(simulationSettings) -> float: ...
    @overload
    def ComputeMassMatrix(mainSystem, scalarFactor=1.) -> None: ...
    @overload
    def ComputeNewtonJacobian(mainSystem, simulationSettings) -> None: ...
    @overload
    def ComputeNewtonResidual(mainSystem, simulationSettings) -> float: ...
    @overload
    def ComputeNewtonUpdate(mainSystem, simulationSettings, initial=True) -> None: ...
    @overload
    def ComputeODE1RHS(mainSystem) -> None: ...
    @overload
    def ComputeODE2RHS(mainSystem) -> None: ...
    @overload
    def DiscontinuousIteration(mainSystem, simulationSettings) -> bool: ...
    @overload
    def FinalizeSolver(mainSystem, simulationSettings) -> None: ...
    @overload
    def FinishStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def GetAEsize() -> int: ...
    @overload
    def GetDataSize() -> int: ...
    @overload
    def GetErrorString() -> str: ...
    @overload
    def GetLinearSolverInfo() -> Any: ...
    @overload
    def GetMethodOrder() -> int: ...
    @overload
    def GetNumberOfStages() -> int: ...
    @overload
    def GetODE1size() -> int: ...
    @overload
    def GetODE2size() -> int: ...
    @overload
    def GetSimulationEndTime(simulationSettings) -> float: ...
    @overload
    def GetSolverName() -> str: ...
    @overload
    def GetSystemMassMatrix(sparse=False) -> Any: ...
    @overload
    def GetSystemResidual() -> ArrayLike: ...
    @overload
    def HasAutomaticStepSizeControl(mainSystem, simulationSettings) -> bool: ...
    @overload
    def IncreaseStepSize(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolver(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeSolverData(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverInitialConditions(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverOutput(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverPreChecks(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def IsStaticSolver() -> bool: ...
    @overload
    def IsVerboseCheck(level) -> bool: ...
    @overload
    def Newton(mainSystem, simulationSettings) -> bool: ...
    @overload
    def PostInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def PreInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def ReduceStepSize(mainSystem, simulationSettings, severity) -> bool: ...
    @overload
    def SetSystemMassMatrix(systemMassMatrix) -> None: ...
    @overload
    def SetSystemResidual(systemResidual) -> None: ...
    @overload
    def SolveSteps(mainSystem, simulationSettings) -> bool: ...
    @overload
    def SolveSystem(mainSystem, simulationSettings) -> bool: ...
    @overload
    def UpdateCurrentTime(mainSystem, simulationSettings) -> None: ...
    @overload
    def VerboseWrite(level, str) -> None: ...
    @overload
    def WriteCoordinatesToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSensorsToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSolutionFileHeader(mainSystem, simulationSettings) -> None: ...

#information for MainSolverKinematic
class MainSolverKinematic:
    """PyBind interface (trampoline) class for the kinematic solver: the motion prescribed by the constraints with time functions, with positions, velocities, accelerations and the forces of the constraints, at the time points of simulationSettings.kinematicSolver; usually called by mbs.SolveKinematic. As with MainSolverStatic, the functions except SolveSystem(...) are for experienced users. To access the solver in Python, write:; ; ; ``solver = MainSolverKinematic()``; ; ; and hereafter you can access all data and functions via 'solver'."""
    conv: SolverConvergenceData
    """all information about tolerances, errors and residua."""
    it: SolverIterationData
    """all information about iterations (steps, discontinuous iteration, newton,...)."""
    newton: NewtonSettings
    """copy of the newton settings of kinematicSolver."""
    output: SolverOutputData
    """output modes and timers for exporting solver information and solution."""
    timer: CSolverTimer
    """timer which measures the CPU time of solver sub functions."""
    @overload
    def CheckInitialized(mainSystem) -> bool: ...
    @overload
    def ComputeAlgebraicEquations(mainSystem, velocityLevel=False) -> None: ...
    @overload
    def ComputeJacobianAE(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., velocityLevel=False) -> None: ...
    @overload
    def ComputeJacobianODE1RHS(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., computeLoadsJacobian=0) -> None: ...
    @overload
    def ComputeJacobianODE2RHS(mainSystem, scalarFactor_ODE2=1., scalarFactor_ODE2_t=0., scalarFactor_ODE1=1., computeLoadsJacobian=0) -> None: ...
    @overload
    def ComputeMassMatrix(mainSystem, scalarFactor=1.) -> None: ...
    @overload
    def ComputeNewtonJacobian(mainSystem, simulationSettings) -> None: ...
    @overload
    def ComputeNewtonResidual(mainSystem, simulationSettings) -> float: ...
    @overload
    def ComputeNewtonUpdate(mainSystem, simulationSettings, initial=True) -> None: ...
    @overload
    def ComputeODE2RHS(mainSystem) -> None: ...
    @overload
    def DiscontinuousIteration(mainSystem, simulationSettings) -> bool: ...
    @overload
    def FinalizeSolver(mainSystem, simulationSettings) -> None: ...
    @overload
    def FinishStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def GetAEsize() -> int: ...
    @overload
    def GetDataSize() -> int: ...
    @overload
    def GetErrorString() -> str: ...
    @overload
    def GetLinearSolverInfo() -> Any: ...
    @overload
    def GetNewtonSolution() -> ArrayLike: ...
    @overload
    def GetODE1size() -> int: ...
    @overload
    def GetODE2size() -> int: ...
    @overload
    def GetSimulationEndTime(simulationSettings) -> float: ...
    @overload
    def GetSolverName() -> str: ...
    @overload
    def GetSystemJacobian(sparse=False) -> Any: ...
    @overload
    def GetSystemMassMatrix(sparse=False) -> Any: ...
    @overload
    def GetSystemResidual() -> ArrayLike: ...
    @overload
    def HasAutomaticStepSizeControl(mainSystem, simulationSettings) -> bool: ...
    @overload
    def IncreaseStepSize(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolver(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeSolverData(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverInitialConditions(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverOutput(mainSystem, simulationSettings) -> None: ...
    @overload
    def InitializeSolverPreChecks(mainSystem, simulationSettings) -> bool: ...
    @overload
    def InitializeStep(mainSystem, simulationSettings) -> None: ...
    @overload
    def IsStaticSolver() -> bool: ...
    @overload
    def IsVerboseCheck(level) -> bool: ...
    @overload
    def Newton(mainSystem, simulationSettings) -> bool: ...
    @overload
    def PostInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def PreInitializeSolverSpecific(mainSystem, simulationSettings) -> None: ...
    @overload
    def ReduceStepSize(mainSystem, simulationSettings, severity) -> bool: ...
    @overload
    def SetSystemJacobian(systemJacobian) -> None: ...
    @overload
    def SetSystemMassMatrix(systemMassMatrix) -> None: ...
    @overload
    def SetSystemResidual(systemResidual) -> None: ...
    @overload
    def SolveSteps(mainSystem, simulationSettings) -> bool: ...
    @overload
    def SolveSystem(mainSystem, simulationSettings) -> bool: ...
    @overload
    def UpdateCurrentTime(mainSystem, simulationSettings) -> None: ...
    @overload
    def VerboseWrite(level, str) -> None: ...
    @overload
    def WriteCoordinatesToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSensorsToFile(mainSystem, simulationSettings) -> None: ...
    @overload
    def WriteSolutionFileHeader(mainSystem, simulationSettings) -> None: ...
