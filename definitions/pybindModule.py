#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  the functions and attributes of the exudyn module itself (exu.config, exu.special, ...).
#           The calls are recorded by PybindInterface (pybindTypes.py) and replayed by
#           tools/generators/pybindEmitter.py into pybind_manual_classes.h, the stub fragments and
#           the Python-C++ interface documentation.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr (Original implementation / Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2018-05-18 (created in autoGeneratePyBindings.py), 2026-09-14 (moved to definitions/)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from pybindTypes import *
from definitionTypes import Deprecated #every deprecated function: since and the year of removal (#2807)

pb = PybindInterface()

#%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#Access functions to EXUDYN
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
pb.CreateNewRSTfile('Exudyn')
pb.DefPyStartClass('','', '')

pb.AddDocu(r"""These are the access functions to the Exudyn module. General usage is explained in [](#sec-generalpythoninterface) and examples are provided there. The C++ module `exudyn` is the root level object linked between Python and C++.In the installed site-packages, the according file is usually denoted as `exudynCPP.pyd` for the regular module, which is compiled for the baseline instruction set and runs on any 64-bit CPU, and `exudynCPPfast.pyd` for the optional module without range checks, which additionally uses the AVX2 vector extensions (may depend on your installation).""")

pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='module')
pb.DefStartTable('exudyn')

pb.DefPyFunctionAccess('', 'Help', 'PyHelp', 
                               description='Show basic help information',
                               returnType='None',
                               )

pb.DefPyFunctionAccess(cClass='', pyName='StartRenderer', cName='PyStartOpenGLRenderer', 
                                deprecated=Deprecated('1.11.0', 2029),
                        description="Start OpenGL rendering engine (in separate thread) for visualization of rigid or flexible multibody system; use verbose=1 to output information during OpenGL window creation; verbose=2 produces more output and verbose=3 gives a debug level; some of the information will only be seen in windows command (powershell) windows or linux shell, but not inside iPython of e.g., Spyder",
                                argList=['verbose','deprecationWarning'],
                                defaultArgs=['0','True'],
                                returnType='bool',
                                addDocu=False,
                                )

#new, defined in C++ as lambda function:
pb.DefPyFunctionAccess(cClass='', pyName='StopRenderer', cName='PyStopOpenGLRenderer',#'no direct link to C++ here', 
                                deprecated=Deprecated('1.11.0', 2029),
                        description="Stop OpenGL rendering engine",
                                argList=['deprecationWarning'],
                                defaultArgs=['True'],
                                returnType='None', #the only declaration that had none, so it was
                                #the only module function still missing from the stub, #2490
                                addDocu=False,
                                )

pb.DefPyFunctionAccess(cClass='', pyName='IsRendererActive', cName='PyIsRendererActive', 
                                deprecated=Deprecated('1.11.0', 2029),
                        description="returns True if GLFW renderer is available and running; otherwise False",
                                argList=['deprecationWarning'],
                                defaultArgs=['True'],
                                returnType='bool',
                                addDocu=False,
                                )

pb.DefPyFunctionAccess(cClass='', pyName='DoRendererIdleTasks', cName='PyDoRendererIdleTasks', 
                                deprecated=Deprecated('1.11.0', 2029),
                        description="Call this function in order to interact with Renderer window; use waitSeconds in order to run this idle tasks while animating a model (e.g., waitSeconds=0.04), use waitSeconds=0 without waiting, or use waitSeconds=-1 (default) to wait until window is closed",
                                argList=['waitSeconds','deprecationWarning'],
                                defaultArgs=['0','True'],
                                returnType='None',
                                addDocu=False,
                                )

pb.BeginCppWrittenByHand()
pb.DefPyFunctionAccess(cClass='', pyName='SolveStatic', cName='SolveDynamic', 
                               deprecated=Deprecated('1.11.0', 2029),
                        description=r"""Static solver function, mapped from module `solver`, to solve static equations (without inertia terms) of constrained rigid or flexible multibody system; for details on the Python interface see [](#sec-mainsystemextensions-solvestatic); for background on solvers, see [](#sec-solvers)""",
                               argList=['mbs', 'simulationSettings', 'updateInitialValues', 'storeSolver'],
                               defaultArgs=['','exudyn.SimulationSettings()','False','True'],
                               argTypes=['MainSystem','SimulationSettings', '', ''],
                               returnType='bool',
                               addDocu=False,
                               )
                
pb.DefPyFunctionAccess(cClass='', pyName='SolveDynamic', cName='SolveDynamic', 
                               deprecated=Deprecated('1.11.0', 2029),
                        description=r"""Dynamic solver function, mapped from module `solver`, to solve equations of motion of constrained rigid or flexible multibody system; for details on the Python interface see [](#sec-mainsystemextensions-solvedynamic); for background on solvers, see [](#sec-solvers)""",
                               argList=['mbs', 'simulationSettings', 'solverType', 'updateInitialValues', 'storeSolver'],
                               defaultArgs=['','exudyn.SimulationSettings()','exudyn.DynamicSolverType.GeneralizedAlpha','False','True'],
                               argTypes=['MainSystem','SimulationSettings', 'DynamicSolverType', '', ''],
                               returnType='bool',
                               addDocu=False,
                               )
                
pb.DefPyFunctionAccess(cClass='', pyName='ComputeODE2Eigenvalues', cName='ComputeODE2Eigenvalues', 
                               deprecated=Deprecated('1.11.0', 2029),
                        description=r"""Simple interface to scipy eigenvalue solver for eigenvalue analysis of the second order differential equations part in mbs, mapped from module `solver`; for details on the Python interface see [](#sec-mainsystemextensions-computeode2eigenvalues)""",
                               argList=['mbs', 'simulationSettings', 'useSparseSolver', 'numberOfEigenvalues', 'setInitialValues', 'convert2Frequencies'],
                               defaultArgs=['','exudyn.SimulationSettings()','False','-1','True','False'],
                               #argTypes=['MainSystem','SimulationSettings', 'bool', 'int', 'bool', 'bool'],
                               argTypes=['MainSystem','SimulationSettings', '', '', '', ''],
                               returnType='bool',
                               addDocu=False,
                               )
pb.EndCppWrittenByHand()

pb.BeginCppWrittenByHand()
pb.DefPyFunctionAccess('', 'RequireVersion', '', 
                               argList=['requiredVersionString'],
                               description = r"""Checks if the installed version is according to the required version. Major, micro and minor version must agree the required level. This function is defined in the `__init__.py` file""", 
                               example='exu.RequireVersion("1.0.31")',
                               argTypes=['str'],
                               returnType='None',
                               )
pb.EndCppWrittenByHand() #this function is defined in __init__.py ==> do not add to cpp bindings


#print('complete stub file for exudyn module? config?')


pb.DefPyFunctionAccess(cClass='', pyName='SetWriteToFile', cName='PySetWriteToFile', 
                            description=r"""set flag to write (True) or not write to console; default value of flagWriteToFile = False; flagAppend appends output to file, if set True; in order to finalize the file, write `exu.SetWriteToFile('', False)` to close the output file; in case of flagFlushAlways=True, file will be finalized immediately in every print command, but may be slower; the filename is relative to exudyn.config.outputDirectory, which is prepended when the file is opened; an absolute filename together with a non-empty outputDirectory raises an error;""",
                            argList=['filename', 'flagWriteToFile', 'flagAppend', 'flagFlushAlways'],
                            defaultArgs=['', 'True', 'False', 'False'],
                            example=r"""exudyn.config.printToConsole = False #no output to console\\exu.SetWriteToFile(filename='testOutput.log', flagWriteToFile=True, flagAppend=False, flagFlushAlways=False)\\exu.Print('print this to file')\\exu.SetWriteToFile('', False) #terminate writing to file which closes the file""",
                            argTypes=['str','','',''],
                            returnType='None',
                            )

pb.DefPyFunctionAccess(cClass='', pyName='Print', cName='PyPrint', 
                            description="this allows printing via exudyn with similar syntax as in Python print(args) except for keyword arguments: exu.Print('test=',42,sep=' ',end='',flush=True); allows to redirect all output to file given by SetWriteToFile(...); does not print to console in case that exudyn.config.printToConsole is set to False",
                            #argList=[], 
                            #this fails in C++ compilation: ['*args','**kwargs'], and also these:
                            #argList=['args','kwargs'], #shall be: ['py::arg("args" = py::args(), py::arg("kwargs") = py::kwargs()
                            #defaultArgs=['py::args()', 'py::kwargs()'],
                            returnType='None',
                            )

#++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#DEPRECATED:
pb.DefPyFunctionAccess(cClass='', pyName='SetOutputPrecision', cName='PySetOutputPrecisionOld', 
                                deprecated=Deprecated('1.11.0', 2029),
                        description="use set exudyn.config.precision instead",
                                argList=['numberOfDigits'],
                                argTypes=['int'],
                                returnType='None',
                                addDocu=False,
                                )

pb.DefPyFunctionAccess(cClass='', pyName='SetLinalgOutputFormatPython', cName='PySetLinalgOutputFormatPython', 
                                deprecated=Deprecated('1.11.0', 2029),
                        description="True: use Python format for output of vectors and matrices; False: use Matlab format",
                                argList=['flagPythonFormat'],
                                argTypes=['bool'],
                                returnType='None',
                                addDocu=False,
                                )

pb.DefPyFunctionAccess('', 'GetVersionString', 'PyGetVersionString', 
                               deprecated=Deprecated('1.11.0', 2029),
                        description='Get Exudyn built version as string (if addDetails=True, adds more information on compilation Python version, platform, etc.; the Python micro version may differ from that you are working with; AVX2 shows that you are running a AVX2 compiled version)',
                               argList=['addDetails'],
                               defaultArgs=['False'],
                               returnType='str',
                               addDocu=False,
                               )

pb.DefPyFunctionAccess(cClass='', pyName='SetPrintDelayMilliSeconds', cName='PySetPrintDelayMilliSeconds', 
                            deprecated=Deprecated('1.11.0', 2029),
                        description="add some delay (in milliSeconds) to printing to console, in order to let Spyder process the output; default = 0",
                            argList=['delayMilliSeconds'],
                            argTypes=['int'],
                            returnType='None',
                            addDocu=False,
                            )

pb.DefPyFunctionAccess(cClass='', pyName='SuppressWarnings', cName='PySuppressWarningsOld', 
                            deprecated=Deprecated('1.11.0', 2029),
                        description="set flag to suppress (=True) or enable (=False) warnings",
                            argList=['flag'],
                            argTypes=['bool'],
                            returnType='None',
                            addDocu=False,
                            )

pb.DefPyFunctionAccess(cClass='', pyName='InfoStat', cName='PythonInfoStatOld', 
                            deprecated=Deprecated('1.11.0', 2029),
                        description='Retrieve list of information on memory allocation and other counts of the calling thread (the render thread counts its own) as list:[array_new_counts, array_delete_counts, vector_new_counts, vector_delete_counts, matrix_new_counts, matrix_delete_counts, linkedDataVectorCast_counts]; May be extended in future; if writeOutput==True, it additionally prints the statistics; counts for new vectors and matrices should not depend on numberOfSteps, except for some objects such as ObjectGenericODE2 and for (sensor) output to files; Not available if code is compiled with __FAST_EXUDYN_LINALG flag',
                            argList=['writeOutput'],
                            defaultArgs=['True'],
                            argTypes=[''],
                            returnType='List[int]',
                            addDocu=False,
                            )

pb.DefPyFunctionAccess(cClass='', pyName='SetWriteToConsole', cName='PySetWriteToConsole', 
                            deprecated=Deprecated('1.11.0', 2029),
                        description="set flag to write (True) or not write to console; default = True",
                            argList=['flag'],
                            argTypes=['bool'],
                            returnType='None',
                            addDocu=False,
                            )


# pb.DefPyFunctionAccess('', 'Go', 'PythonGo', 'Creates a SystemContainer SC and a main multibody system mbs',
#                             returnType='None',
#                             )

# pb.DefPyFunctionAccess(cClass='', pyName='demos.Demo1', cName='Demo1', 
#                             description="Run simple demo without graphics to check functionality, see exudyn/demos.py",
#                             argList=['showAll'], 
#                             argTypes=['bool'],
#                             returnType='[MainSystem, SystemContainer]',
#                             )
    
# pb.DefPyFunctionAccess(cClass='', pyName='demos.Demo2', cName='Demo2', 
#                             description="Run advanced demo without graphics to check functionality, see exudyn/demos.py",
#                             argList=['showAll'], 
#                             argTypes=['bool'],
#                             returnType='[MainSystem, SystemContainer]',
#                             )
    
pb.DefPyFunctionAccess('', 'InvalidIndex', 'GetInvalidIndex', 
                            "This function provides the invalid index, which may depend on the kind of 32-bit, 64-bit signed or unsigned integer; e.g., node index or item index in list; currently, the InvalidIndex() gives -1, but it may be changed in future versions, therefore you should use this function",
                            returnType='int',
                            )

pb.DefDataAccess('__version__','contains the current version of the Exudyn package',
                       dataType='str', isTopLevel = True,
                       )

pb.DefDataAccess('symbolic','the symbolic submodule for creating symbolic variables in Python, see documentation of Symbolic; For details, see Section Symbolic.',
                       dataType='', isTopLevel = True,
                       )

pb.AddDocu('', section='exudyn.config', sectionLevel=1, sectionLabel='sec-exudyn-config')
#++++++++++
#config
pb.BeginNoStub() #this would not work directly! 
#                  seems that pybind11 provides enough information to get 
#                  type completion working for config, special, ...!

pb.CppCode('        m.attr("config") = py::cast(&pyConfig);\n') 

pb.BeginCppWrittenByHand() #remaining config pybindings added only in C++
pb.DefDataAccess('config','global config settings, like precision, print behavior, warnings, etc.',
                       dataType='Config', isTopLevel = True)
pb.DefDataAccess('config.suppressWarnings','if True, no warning is printed: the warnings, the events of exudyn.diagnostics and the deprecations; they are still counted and stored (default=False)',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('config.outputDirectory','directory which is prepended to all files written by the solver: the coordinates solution file, the solver information file, sensor files and exported images; default="" (files are written exactly as given). An absolute file name together with a non-empty outputDirectory raises an error when the file is opened. NOTE: this setting is global and stays active as long as the exudyn module is loaded, so running two models one after the other in the same process will put both outputs into the same directory; normally you should specify the output folder directly in the file names and use this setting only for a test runner or a batch script. The rule is: everything WRITTEN as output of a run follows the setting, while a file is READ from there only if its name comes from Exudyn itself. Writing: the coordinates solution file, the solver information file, sensor files, exported images, the exudyn.Print log (SetWriteToFile), the figure saved by PlotSensor and the results file of ParameterVariation/GeneticOptimization. Reading: SolutionViewer (name taken from the simulation settings) and PlotSensor for a sensor given by its number (name taken from the sensor). NOT affected: a file name you pass yourself, e.g. to LoadSolutionFile, LoadBinarySolutionFile, RecoverSolutionFile or PlotSensor as a string, and all model data such as mesh import, FEMmodel/ObjectFFRFreducedOrderInterface SaveToFile/LoadFromFile and SaveDictToHDF5/LoadDictFromHDF5; use exudyn.basicUtilities.OutputFilePath(fileName, callerInfo) in your script if you want those in the output directory as well',
                        dataType='str', isTopLevel = True)
pb.DefDataAccess('config.outputPrecision','change precision (number of digits) in C++ and Python output',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('config.linalgOutputFormatPython','True (default): use Python format for output of vectors and matrices; False: use Matlab format',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('config.printDelayMilliSeconds','add some delay (in milliSeconds) to printing to console (exudyn.Print), in order to let console (e.g., Spyder) process the output; default = 0',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('config.printFlushAlways','flush always buffers when using exudyn.Print(...) to write to file or console; this is needed if you are streaming text or showing counters in parameter variation; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('config.printToConsole','enables or disables writing to console with exudyn.Print(...); default=True',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('config.printToFile','flag that shows if writing to file with exudyn.Print(...) is enabled; flag is readonly',
                        dataType='bool', isTopLevel = True, readOnly = True)
pb.DefDataAccess('config.printFileName','file name for writing to file with exudyn.Print(...), as resolved when the file was opened: it is relative to config.outputDirectory, which is prepended by SetWriteToFile(...); flag is readonly',
                        dataType='str', isTopLevel = True, readOnly = True)
pb.DefDataAccess('config.printToFileAppend','flag that shows if append mode is used for writing to file with exudyn.Print(...); flag is readonly',
                        dataType='bool', isTopLevel = True, readOnly = True)


pb.DefPyFunctionAccess(cClass='', pyName='config.Version', cName='unused', 
                        argList=['addDetails'],
                        defaultArgs=['False'],
                        description='Get Exudyn built version as string (if addDetails=True, adds more information on compilation Python version, platform, etc.; the Python micro version may differ from that you are working with; AVX2 shows that you are running a AVX2 compiled version)',
                        returnType='str',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='config.GetDictionary', cName='unused',
                        description='all settings of `exudyn.config` as a dictionary, the way a settings structure gives them; `printToFile`, `printFileName` and `printToFileAppend` are in it but only report what the output is doing',
                        returnType='dict',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='config.SetDictionary', cName='unused',
                        argList=['values'],
                        description='set the settings named in the dictionary and leave the others; a name that `exudyn.config` does not have, and one of the three that only report, is ignored',
                        returnType='None',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='config.GetDefaults', cName='unused',
                        description='the defaults of `exudyn.config`: what Exudyn started with, taken while the module was imported and before a script, an override setting or an environment variable could change one. This is what tells a setting somebody chose from one nobody touched, which is how `overrideSettings.Store(config=...)` knows what to store. They cannot be constructed - `exudyn.config` reads global state, so a second one reports the current values - so they are taken once',
                        returnType='dict',
                        )
pb.EndCppWrittenByHand()

pb.EndNoStub()

pb.AddDocu('', section='exudyn.variables and exudyn.sys', sectionLevel=1, sectionLabel='sec-exudyn-variables')
pb.CppCode('        m.attr("variables") = exudynVariables;\n') 
pb.DefDataAccess('variables','this dictionary may be used by the user to store exudyn-wide data in order to avoid global Python variables; usage: exu.variables["myvar"] = 42; can be used in particular to exchange data between different mbs or between packages by importing exudyn.variables wherever needed.',
                       dataType='dict', isTopLevel = True)

pb.CppCode('        m.attr("sys") = exudynSystemVariables;\n') 
pb.DefDataAccess('sys',"this dictionary is used and reserved by the system, e.g., for testsuite, graphics or system function to store module-wide data in order to avoid global Python variables; the variable exu.sys['renderState'] contains the last render state after SC.renderer.Stop() and can be used for subsequent simulations ",
                       dataType='dict', isTopLevel = True)


pb.BeginNoStub() #exudyn.special and exudyn.experimental, as exudyn.config above

pb.AddDocu('', section='exudyn.special', sectionLevel=1, sectionLabel='sec-exudyn-special')
pb.CppCode('        m.attr("special") = py::cast(&pySpecial);\n') 
pb.DefDataAccess('special','special attributes and functions, such as global (solver) flags or helper functions; not intended for regular users; for available features, see the C++ code class PySpecial',
                        dataType='Special', isTopLevel = True)

pb.BeginCppWrittenByHand() #pybindings added only in C++
pb.DefPyFunctionAccess(cClass='', pyName='special.InfoStat', cName='unused', 
                        description='Retrieve list of information on memory allocation and other counts of the calling thread (the render thread counts its own) as list:[array_new_counts, array_delete_counts, vector_new_counts, vector_delete_counts, matrix_new_counts, matrix_delete_counts, linkedDataVectorCast_counts]; May be extended in future; if writeOutput==True, it additionally prints the statistics; counts for new vectors and matrices should not depend on numberOfSteps, except for some objects such as ObjectGenericODE2 and for (sensor) output to files; Not available if code is compiled with __FAST_EXUDYN_LINALG flag',
                        argList=['writeOutput'],
                        defaultArgs=['True'],
                        argTypes=[''],
                        returnType='List[int]',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.RunLinalgBenchmark', cName='unused',
                        description='the linear algebra micro-benchmark of this build: the time per call in ns of the operations of the computation functions of objects, markers and connectors and of the assembly, with Eigen as the reference: vector add, scale and MultAdd over sizes 3 to 500 and across the threading limit (group vector), Matrix3D, 6 x 6 and transformations (small), J^T f and J^T K J of a 3 x n Jacobian (jacobian), matrix times vector and the dense factorization and solve (dense), local Jacobians into the sparse triplets (assembly), AutoDiff<12> (autodiff), and a matrix of compile-time size as prototype; returns a list of dictionaries with group, library, operation, size, threads, nsPerCall and checkSum; each operation runs for at least minimumTime seconds; numberOfThreads > 1 adds the multithreaded vectors above the threading limit; tools/benchmarks/avx2Benchmark.py is the counterpart on the level of the solvers',
                        argList=['minimumTime', 'numberOfThreads'],
                        defaultArgs=['0.05', '1'],
                        argTypes=['', ''],
                        returnType='List[dict]',
                        )
pb.EndCppWrittenByHand()

pb.DefDataAccess('special.currentRendererSystemContainer',r'the `SystemContainer` the renderer is attached to, or `None`; the render engine can hold one at a time, which is why this is module-wide. It is set when a container attaches to the render engine and cleared when it detaches or is destroyed, and it is what the dialogs of `exudyn.misc.GUI` ask for; not intended for regular users',
                        dataType='Any', isTopLevel = True, readOnly = True)

pb.DefDataAccess('special.overrideSettings',r'the settings that persist between runs, read once by `import exudyn` from `~/.exudyn/config.json`: a dictionary with one key per section, `config`, `visualizationSettings`, `dialogs` and `resultsMonitor`; it is empty unless something was stored, and both Python and the C++ side read it. See Section [](#sec-usersettings)',
                        dataType='dict', isTopLevel = True, readOnly = True)

pb.AddDocu('', section='exudyn.special.solver', sectionLevel=2, sectionLabel='sec-exudyn-special-solver')
pb.DefDataAccess('special.solver','special solver attributes and functions; not intended for regular users; for available features, see the C++ code class PySpecialSolver',
                        dataType='SpecialSolver', isTopLevel = True)

pb.DefDataAccess('special.solver.timeout','if >= 0, the solver stops after reaching accoring CPU time specified with timeout; makes sense for parameter variation, automatic testing or for long-running simulations; default=-1 (no timeout)',
                        dataType='float', isTopLevel = True)
pb.DefDataAccess('special.solver.throwErrorWithCtrlC','CTRL-C in a console, or the interrupt of an IPython kernel (Spyder), during a simulation: the solver stops after the current step, closes its files and prints SIMULATION STOPPED BY USER (CTRL-C); a running Python user function completes; if False (default), the solve returns normally, if True, it then raises KeyboardInterrupt; a second CTRL-C during the same simulation raises KeyboardInterrupt at once, also inside a user function; this holds in the main thread of Python, elsewhere CTRL-C raises KeyboardInterrupt as Python does',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.solver.multiThreadingLoadBalancing','every solve sets it from simulationSettings.parallel.useLoadBalancing, which is the setting',
                        dataType='bool', isTopLevel = True,
                        deprecated=Deprecated('1.13.812', 2031, advice='simulationSettings.parallel.useLoadBalancing'))
pb.DefDataAccess('special.solver.multithreading','the threads of the solvers, which outlive a simulation: where they run, how they wait, and the persistent threads; the number of threads of a simulation is simulationSettings.parallel.numberOfThreads',
                        dataType='SpecialSolverMultithreading', isTopLevel = True)
pb.DefDataAccess('special.solver.multithreading.pinThreadsToCores','if True (=default), the threads of a multithreaded simulation (parallel.numberOfThreads > 1) run each on a physical core of their own while it computes, the cores sharing the L3 cache of the main thread first; the main thread keeps its core and gets its previous affinity back at the end; a thread on the second logical processor of the main thread\'s core would slow the main thread by up to half; only on Windows (processor group 0) and Linux, and only if there are at least as many cores as threads; set False if several processes compute with threads at the same time',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.solver.multithreading.workersIdleSpinTime','the time in seconds that a worker thread waits for its next task by spinning, then it sleeps until the next task wakes it; this keeps waiting threads from slowing the main thread and other processes during long serial parts, e.g. a factorization or Python user functions; < 0: the workers never sleep; default=1e-3',
                        dataType='float', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse','experimental variants of the solver of LinearSolverType.EigenSparse',
                        dataType='SpecialSolverEigenSparse', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse.parallelSubstitution','experimental: if True, EigenSparse factorizes with a nested-dissection ordering (on the coordinates of the objects and the pattern of the Jacobian) and a diagonal pivot threshold of parallelSubstitutionPivotThreshold, and the forward and backward substitution run by the subtrees of the ordering on the threads of parallel.numberOfThreads; the substitution is 2-4 times faster than that of SparseLU, the factorization slower on several threads, so it pays with modified Newton and many solves per factorization; the solver statistics count the factorizations solved serially as parallelSubstitutionSerial, as a pivot coupled two subtrees or the factorization fell back to SparseLU; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse.parallelSubstitutionPivotThreshold','the diagonal pivot threshold of the factorization with parallelSubstitution: a diagonal entry is taken as pivot if its magnitude is at least this fraction of the largest in its column, which keeps the subtrees independent; the entries are not scaled, so the fraction depends on the coordinates: the slopes of ANCF elements of length h have diagonals about h times the entries of their positions; default=1e-6',
                        dataType='float', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse.parallelSubstitutionTreeDepth','experimental: the levels of the nested dissection of parallelSubstitution, at most 16; deeper levels give smaller subtrees and less fill for meshes; 0 (=default): about two subtrees per thread',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse.solveByRows','if True (=default), EigenSparse copies the factors of SparseLU into rows after each factorization and solves forward and backward with them, which is about twice as fast as the supernodal solve of Eigen for the small supernodes of multibody systems; False: the solve of Eigen',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse.levelSubstitution','experimental: if True, EigenSparse solves forward and backward with the rows of the factors of SparseLU (COLAMD) by their levels - the rows of a level depend only on rows of lower levels -, a level with at least levelSubstitutionMinimumWork nonzeros on the threads of parallel.numberOfThreads and the others serially; needs solveByRows; the solver statistics give levelsForward, levelsBackward and levelsParallel of the last factorization; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.solver.eigenSparse.levelSubstitutionMinimumWork','the nonzeros of the rows of a level from which levelSubstitution solves it on the threads; default=2000',
                        dataType='float', isTopLevel = True)
pb.BeginCppWrittenByHand() #bound in Pybind_manual_classes.cpp
pb.DefPyFunctionAccess(cClass='', pyName='special.solver.PardisoInfo', cName='unused',
                        description='whether Intel MKL PARDISO, LinearSolverType.PardisoMKL, is available: the MKL runtime library is searched in the environment variable EXUDYN_MKL_LIBRARY (a full path), in the environment of Python (sys.prefix, sys.base_prefix) and in the system search path, and loaded once; returns a dict with available (bool), library (the path or name loaded), version (of MKL) and message (why it is not available); the settings of PARDISO are in simulationSettings.linearSolver',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='dict',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.solver.multithreading.StartPersistentThreads', cName='unused',
                        description='start numberOfThreads (at least 2, the main thread included) worker threads that stay until StopPersistentThreads or the end of Python; while no computation uses them they sleep on a condition variable; a solver whose parallel.numberOfThreads agrees uses them instead of starting and stopping threads of its own, which pays for many runs of small systems; a solver with another parallel.numberOfThreads (also 1) uses its own number for that run, with a warning, and the persistent threads start again after it; the raytracer does not use them, it has threads of its own; not possible while a computation uses threads',
                        argList=['numberOfThreads'],
                        defaultArgs=[''],
                        argTypes=['int'],
                        returnType='None',
                        example=r"""exu.special.solver.multithreading.StartPersistentThreads(8)\\simulationSettings.parallel.numberOfThreads = 8""",
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.solver.multithreading.StopPersistentThreads', cName='unused',
                        description='stop the threads of StartPersistentThreads; not possible while a computation uses threads',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='None',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.solver.multithreading.PersistentThreads', cName='unused',
                        description='the number of threads of StartPersistentThreads, the main thread included; 0: none',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='int',
                        )
pb.EndCppWrittenByHand()

pb.AddDocu('', section='exudyn.special.exceptions', sectionLevel=2, sectionLabel='sec-exudyn-special-exceptions')
pb.DefDataAccess('special.exceptions','special flags for exceptions and checks; not intended for regular users; for available features, see the C++ code class PySpecialExceptions',
                        dataType='SpecialExceptions', isTopLevel = True)
pb.DefDataAccess('special.exceptions.dictionaryVersionMismatch','if True (=default), SetDictionary(...) of a settings structure warns if the dictionary comes from another version of Exudyn',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.exceptions.dictionaryNonCopyable','if True (=default), GetDictionary(...) raises an error if a value cannot be copied into the dictionary',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.exceptions.writeErrorsToLogFile','if True (=default), the message of a user or system error is also written into the log file of exudyn.SetWriteToFile(...), as a record of an unattended run; set False for a run that provokes and catches many errors, whose exceptions carry the same message',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.exceptions.stopRendererFlag','True after an error ended a run - an exception that ended a solver, an error in a user function or an Exudyn error that ended the script - which closes the render window; an error raised by a function the script calls and caught by the script leaves it False; set False by SC.renderer.Start(); for tests, which may also reset it',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.exceptions.parameterRangeChecks','if True (=default), writing an item or settings parameter outside its range (e.g. a negative mass or a non-positive number of steps) raises an error, on every write path (item classes, dictionaries, SetObjectParameter, ...); set False to accept any value, e.g. if a range limit turns out to be wrong',
                        dataType='bool', isTopLevel = True)

pb.AddDocu('', section='exudyn.special.beams', sectionLevel=2, sectionLabel='sec-exudyn-special-beams')
pb.DefDataAccess('special.beams','switches of the beam elements, for tests and comparisons; a model keeps the defaults; for available features, see the C++ code class PySpecialBeams',
                        dataType='SpecialBeams', isTopLevel = True)
pb.DefDataAccess('special.beams.geometricallyExactLumpedMass','if True, ObjectBeamGeometricallyExact uses the lumped mass matrix of its nodes and their quadratic velocity vector instead of the element-consistent ones (default False); for comparisons and tests',
                        dataType='bool', isTopLevel = True)

pb.AddDocu('', section='exudyn.special.userInterface', sectionLevel=2, sectionLabel='sec-exudyn-special-userinterface')
pb.DefDataAccess('special.userInterface','flags that stop Exudyn from opening windows; meant for automated runs (test runners, CI, AI-assisted development), where a window that waits for a human stops everything; not intended for regular users; for available features, see the C++ code class PySpecialUserInterface',
                        dataType='SpecialUserInterface', isTopLevel = True)
pb.DefDataAccess('special.userInterface.suppressRenderer','if True, SC.renderer.Start() returns immediately without opening a window, IsActive() is False - so that a "while SC.renderer.IsActive()" loop ends at once - and DoIdleTasks() does nothing; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.userInterface.suppressSolutionViewer','if True, mbs.SolutionViewer(...) and AnimateModes(...) return immediately instead of opening the viewer; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.userInterface.suppressPlots','if True, PlotSensor and the other plotting helpers do not show a plot window; figures are still drawn and a figure given a file name is still saved; setting the environment variable EXUDYN_SUPPRESS_UI_WINDOW_OPEN additionally switches matplotlib to the non-interactive Agg backend, which also silences a plt.show() written in a script; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.userInterface.suppressDialogs','if True, InteractiveDialog and the other tkinter dialogs return their defaults instead of opening a window; default=False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.userInterface.hiddenRenderWindow','if True, SC.renderer.Start() creates the render windows hidden and never shows them: the OpenGL renderer draws as with a visible window, SC.renderer.RedrawAndGetImage() reads its images, and nothing appears on the screen; the display scaling of the system is not applied, so that the images are the same on every display; it is read at Start(), and a renderer with hidden windows also starts if suppressRenderer is set; for image tests of the OpenGL renderer; default=False',
                        dataType='bool', isTopLevel = True)

pb.DefDataAccess('special.renderer','the counts of the renderer that tests read; not intended for regular users',
                        dataType='SpecialRenderer', isTopLevel = True)
pb.DefDataAccess('special.renderer.numberOfMeshes','the meshes of body graphics alive in the process; a new graphicsData of an item is a new mesh, the old one lives until the last frame that drew it is gone; for tests',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.numberOfMeshDisplayLists','the meshes the OpenGL renderer holds display lists of; the lists of a dead mesh are deleted at the next frame; for tests',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.hasModernRenderer','True if the module is built with the modern renderer (sokol_gfx), which the default build is; False in a build with exudev build --no-modern-renderer',
                        dataType='bool', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.useModern','True: the modern renderer draws the views, read at renderer.Start(); False: the OpenGL 1.x renderer draws, the fallback, which also draws with a warning where the build has no modern renderer or the context is below OpenGL 4.1; the modern renderer draws what the OpenGL renderer draws, the shadows from shadow maps (openGL.advanced.shadowMapResolution) and the images of exportImages.imageSize offscreen; default: True where the build has the modern renderer, else False',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.renderer.numberOfModernMeshes','the meshes the modern renderer holds GPU buffers of; the buffers of a dead mesh are released at the next frame; for tests',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.modernBackend',"the backend the modern renderer of this build draws with: 'd3d11' (Direct3D 11, the default on Windows), 'metal' (Metal, the default on macOS) or 'opengl' (OpenGL 4.1, Linux and a build with exudev build --modern-gl); '' in a build without the modern renderer",
                        dataType='str', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.sortOnGpu','True: the modern renderer sorts the transparent triangles back to front on the graphics card where its backend has compute shaders (Direct3D 11, Metal), on the CPU with OpenGL; False: on the CPU with every backend; the same order and the same image; read at every frame; default: True',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.renderer.numberOfGpuSortedTriangles','the transparent triangles the last frame of the modern renderer sorted on the graphics card; 0 if it sorted them on the CPU or had none; for tests',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.numberOfSamples','the samples per pixel the renderer drew the views of its last start with, or the images without a window: 1 without multisampling; with OpenGL what the window got, which may be less than openGL.multiSampling asks for (a virtual display such as Xvfb has no multisampling); 0 before the first start; for tests',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('special.renderer.useSoftwareDevice','True: the modern renderer draws with the software rasterizer of the platform instead of the GPU (WARP of Direct3D 11; no effect on Metal and OpenGL), read at renderer.Start(); for tests on machines without a GPU, the same images several times slower; default: False',
                        dataType='bool', isTopLevel = True)

pb.BeginCppWrittenByHand() #bound in Pybind_manual_classes.cpp
pb.DefPyFunctionAccess(cClass='', pyName='special.renderer.ModernRendererSelfTest', cName='unused',
                        description='the self-test of the modern renderer: a hidden window with the device or context of the renderer (Direct3D 11 on Windows, with WARP if useSoftwareDevice is True; Metal on macOS; OpenGL on Linux), sokol_gfx set up, one frame drawn and read back, a second window drawn with the same device or context; returns a dict with the keys context, sgSetup, sequence (ok or what is wrong), depthB, glErrors, sokolLog, secondWindow and cost; raises if the module has no modern renderer or the renderer runs',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='dict',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.renderer.SelectAt', cName='unused',
                        description='select the item drawn at the pixel (x, y) of the window of a view, counted from its top left, at the next frame, as a click of the mouse does: the item is highlighted and named in the window, and renderer.GetState() carries it as mouseSelectionItemType, mouseSelectionItemID, mouseSelectionMbsNumber and mouseSelectionZdepth after the frame (renderer.DoIdleTasks); raises if the renderer does not run; for tests of the selection',
                        argList=['x', 'y', 'viewID'],
                        defaultArgs=['', '', '0'],
                        argTypes=['int', 'int', 'int'],
                        returnType='None',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.userInterface.SuppressAll', cName='unused',
                        description='set all four suppress flags at once; a run either wants windows or does not',
                        argList=['flag'],
                        defaultArgs=['True'],
                        argTypes=['bool'],
                        returnType='None',
                        )
pb.EndCppWrittenByHand()

pb.AddDocu('', section='exudyn.special.deprecations', sectionLevel=2, sectionLabel='sec-exudyn-special-deprecations')
pb.DefDataAccess('special.deprecations','how a deprecated name - a setting, an item parameter, a function - is reported: a DeprecationWarning once per session and name, or on every use; every use is counted in exudyn.diagnostics.deprecation; see the C++ code class PySpecialDeprecations',
                        dataType='SpecialDeprecations', isTopLevel = True)
pb.DefDataAccess('special.deprecations.warnOnce','if True (=default), each deprecated name warns once per session; if False, every use warns, e.g. to find all places in a script that use it',
                        dataType='bool', isTopLevel = True)
pb.DefDataAccess('special.deprecations.userFunctionListArguments','if True, Python user functions get their vector arguments (q, q_t, ...) as lists, as before version 1.13.104, instead of read-only numpy arrays; False (=default); for the transition of scripts that change their arguments or add lists to them',
                        dataType='bool', isTopLevel = True,
                        deprecated=Deprecated('1.13.104', 2031, advice='the read-only numpy arrays of the arguments; copy one to change it'))
pb.DefDataAccess('special.deprecations.symbolicStarProduct','if True, * of two exudyn.symbolic vectors is their scalar product and * with a symbolic matrix the matrix product, as before version 1.13.115; False (=default): it raises a TypeError, because numpy multiplies the components - dot() or @ give the products and multiply() the product of the components, alike for numpy arrays and symbolic vectors; removed when * becomes the product of the components, as in numpy',
                        dataType='bool', isTopLevel = True,
                        deprecated=Deprecated('1.13.115', 2029, advice='dot() or @ for the products, multiply() for the product of the components'))

pb.BeginCppWrittenByHand() #bound in Pybind_manual_classes.cpp
pb.DefPyFunctionAccess(cClass='', pyName='special.deprecations.Reset', cName='unused',
                        description='forget which names were warned about in this session, so that each one warns once more',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='None',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.deprecations.Warn', cName='unused',
                        description='report the use of a deprecated name from Python, as the C++ side does: a DeprecationWarning, once per session unless warnOnce is False, and a count in exudyn.diagnostics.deprecation; stackLevel=2 attributes the warning to the caller of the function that calls Warn',
                        argList=['source', 'name', 'message', 'stackLevel'],
                        defaultArgs=['', '', '', '2'],
                        argTypes=['str', 'str', 'str', 'int'],
                        returnType='None',
                        )
pb.EndCppWrittenByHand()

pb.AddDocu('', section='exudyn.special.userTypes', sectionLevel=2, sectionLabel='sec-exudyn-special-usertypes')
pb.DefDataAccess('special.userTypes','the names of the user types: OutputVariableType, NodeType and MarkerType have the values UserType0 to UserType3 for user items, e.g. a strain of a user element; a name set here is written wherever Exudyn writes the type - the header of a sensor file and so the labels of PlotSensor, messages, str() - and becomes an alias of the value, e.g. exudyn.OutputVariableType.BendingStrain; the name property of the value stays UserType0; see the C++ code class PySpecialUserTypes',
                        dataType='SpecialUserTypes', isTopLevel = True)

pb.BeginCppWrittenByHand() #bound in Pybind_manual_classes.cpp (#2989)
pb.DefPyFunctionAccess(cClass='', pyName='special.userTypes.SetName', cName='unused',
                        description='give userType, UserType0 to UserType3 of OutputVariableType, NodeType or MarkerType, a name, which must be a Python name and not yet a name of the enumeration; a new name replaces the previous one and its alias',
                        argList=['userType', 'name'],
                        defaultArgs=['', ''],
                        argTypes=['OutputVariableType | NodeType | MarkerType', 'str'],
                        returnType='None',
                        example=r"""exu.special.userTypes.SetName(exu.OutputVariableType.UserType0, 'BendingStrain')\\exu.OutputVariableType.BendingStrain #the same value as UserType0""",
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.userTypes.GetName', cName='unused',
                        description='the name of userType: the name that was set, or UserType0, ...',
                        argList=['userType'],
                        defaultArgs=[''],
                        argTypes=['OutputVariableType | NodeType | MarkerType'],
                        returnType='str',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='special.userTypes.Reset', cName='unused',
                        description='remove all names of the user types and their aliases',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='None',
                        )
pb.EndCppWrittenByHand()

#the submodules exudyn.cMath and exudyn.cUtilities (definitions/pybindCMath.py, pybindCUtilities.py; #2958, #2960)
pb.CSubmodulesHere()

pb.AddDocu('', section='exudyn.diagnostics', sectionLevel=1, sectionLabel='sec-exudyn-diagnostics')
pb.CppCode('        m.attr("diagnostics") = py::cast(&pyDiagnostics, py::return_value_policy::reference);\n')
pb.DefDataAccess('diagnostics',r'the counts and records of what happened in a run, by category: events that do not stop a simulation but explain its result. Every event is counted by its name, always; `reportLevel` of a category decides whether it is also stored as a record (1) and printed (2). The solver prints the counts at the end of a run with new events, if `verboseMode` >= 1. See [](#sec-solver-diagnostics)',
                        dataType='Diagnostics', isTopLevel = True)
pb.DefDataAccess('diagnostics.localIterations',r'a category: iterations that an item runs inside its own evaluation - the contact point on the hull of `ObjectContactConvexRoll`, later the closest point on a curve - and that did not converge; the solver continues, the force of the item is wrong in that evaluation; the records carry `iterations` and `residual`; reportLevel 0 by default',
                        dataType='DiagnosticsCategory', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.localIterations.name','the name of the category; the members below are those of every category',
                        dataType='str', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.localIterations.description','what the category counts',
                        dataType='str', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.localIterations.counts','a dict of the event name to the number of its events since the import of exudyn or the last Reset(); always kept',
                        dataType='dict', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.localIterations.numberOfEvents','the number of all events of the category',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.localIterations.droppedRecords','the events that were counted but not stored, as maxReportedRecords was reached',
                        dataType='int', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.localIterations.reportLevel','0: count only; 1: also store a record per event; 2: also print the first maxPrintedEvents events of each name, one line each, after the step in which they happened',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('diagnostics.localIterations.maxReportedRecords','the records stored at most (default 100000, 1000 for warnings); further events are counted only',
                        dataType='int', isTopLevel = True)
pb.DefDataAccess('diagnostics.localIterations.maxPrintedEvents','with reportLevel 2, the events printed per event name (default 10, 1 for itemWarnings and solver)',
                        dataType='int', isTopLevel = True)
pb.BeginCppWrittenByHand() #bound in Pybind_manual_classes.cpp
pb.DefPyFunctionAccess(cClass='', pyName='diagnostics.localIterations.GetRecords', cName='unused',
                        description='the stored records (reportLevel >= 1) as a list of dicts: event, item (the type of the item, the source of a deprecated name, or the place file:line of a warning), itemNumber (-1 if none), systemNumber and time of the step that was solved (-1 and nan outside a solver and before the first step), the values of the category and the message',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='List[dict]',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='diagnostics.localIterations.Reset', cName='unused',
                        description='clear the counts and the records of the category; the report settings stay',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='None',
                        )
pb.EndCppWrittenByHand()
pb.DefDataAccess('diagnostics.itemWarnings',r'a category: an item left its valid range - a sliding joint before the start or beyond the end of its chain (`startOfChain`, `endOfChain`), more contact regions of `ObjectContactCurveCircles` than `maximumContactRegions` (`tooManyContactRegions`); the records carry `value`; reportLevel 2 and maxPrintedEvents 1 by default, so that each event is printed once',
                        dataType='DiagnosticsCategory', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.solver',r'a category: events of the solvers - `initialConstraintsViolations`, the time integrations whose initial positions or velocities do not fulfill the constraints (`timeIntegration.generalizedAlpha.checkInitialConstraints`), and `pardisoFallback`, a matrix that PARDISO failed to solve and SparseLU solved; the test suite reports them per test model; reportLevel 2 and maxPrintedEvents 1 by default, so that each event is printed once',
                        dataType='DiagnosticsCategory', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.deprecation',r'a category: the uses of deprecated names, counted by `source.name`, the source being `simulationSettings`, `visualizationSettings`, `settings`, `items`, `functions` or `library`, e.g. `settings.special.solver.multiThreadingLoadBalancing`; counted also when the warning is not shown, so that a test reads it instead of catching warnings; reportLevel 0 by default',
                        dataType='DiagnosticsCategory', isTopLevel = True, readOnly = True)
pb.DefDataAccess('diagnostics.warnings',r'a category: the warnings of the C++ core and of the Python library that have no category of their own, counted by their class `<area>.<name>`, e.g. `solver.minimumStepSize`, `system.deleteNodeUsed`, `FEM.numpy2`; the records carry the place `file:line` in the user\'s script as item; reportLevel 2, maxPrintedEvents 10 and maxReportedRecords 1000 by default, so that the first 10 warnings of each class are printed; a warning from Python by diagnostics.Warn',
                        dataType='DiagnosticsCategory', isTopLevel = True, readOnly = True)

pb.BeginCppWrittenByHand() #bound in Pybind_manual_classes.cpp
pb.DefPyFunctionAccess(cClass='', pyName='diagnostics.Summary', cName='unused',
                        description='the non-zero counts of all categories: a dict of the category name to its dict of counts, or with asText=True a text with one line per category',
                        argList=['asText'],
                        defaultArgs=['False'],
                        argTypes=['bool'],
                        returnType='Union[dict, str]',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='diagnostics.Warn', cName='unused',
                        description='a warning from Python, e.g. from a function of a library or a script, as the C++ core issues it: counted in diagnostics.warnings under event, its class `<area>.<name>`, stored, and printed as Python WARNING with the file and line of the user\'s script (the first frame outside the exudyn package) for the first maxPrintedEvents of its class, unless config.suppressWarnings',
                        argList=['event', 'message'],
                        defaultArgs=['', ''],
                        argTypes=['str', 'str'],
                        returnType='None',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='diagnostics.HasEvents', cName='unused',
                        description='True if any category has counted an event since the import of exudyn or the last Reset()',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='bool',
                        )
pb.DefPyFunctionAccess(cClass='', pyName='diagnostics.Reset', cName='unused',
                        description='clear the counts and the records of all categories; the report settings stay',
                        argList=[],
                        defaultArgs=[],
                        argTypes=[],
                        returnType='None',
                        )
pb.EndCppWrittenByHand()

pb.AddDocu('', section='exudyn.experimental', sectionLevel=1, sectionLabel='sec-exudyn-experimental')
#++++++++++
pb.CppCode('        m.attr("experimental") = py::cast(&pyExperimental);\n') 
pb.DefDataAccess('experimental','Experimental features, not intended for regular users; for available features, see the C++ code class PyExperimental',
                       dataType='Experimental', isTopLevel = True)

pb.DefDataAccess('experimental.eigenFullPivotLUsolverDebugLevel','debug output of the EigenDense solver with full pivoting: 0 (default) = none, 1 = rank and information, 2 = also the matrices',
                       dataType='int', isTopLevel = True)
pb.DefDataAccess('experimental.markerSuperElementRigidTexpSO3','if nonzero (default), MarkerSuperElementRigid uses the additional tangent operator TexpSO3 of the rotation parameters',
                       dataType='int', isTopLevel = True)
pb.BeginCppWrittenByHand() #pybindings added only in C++
pb.DefPyFunctionAccess(cClass='', pyName='experimental.EvaluateMathFunction', cName='unused',
                        description='evaluate a function of the math library the way the C++ code of Exudyn calls it, to compare the platforms: name is one of sin, cos, tan, asin, acos, atan, atan2, exp, log, pow, sinh, cosh, tanh, cbrt, fmod, sqrt; y is the second argument of atan2, pow and fmod, of the size of x; implementation is std (the C++ library, one call per value), stdLoop (in a loop the compiler may vectorize), portable (the functions of musl libc compiled into Exudyn, the same bits on every platform), exudyn (EM::Sin, ..., what the C++ code of Exudyn calls: the library, or portable with the switch EXUDYN_PORTABLE_MATH) or, on Windows x64, stdNoFMA3 (the UCRT without its FMA3 code path); the evaluation is repeated repetitions times for a timing. Returns the values as numpy array and the time per evaluation in seconds. python/testing/mathFunctionsPlatform.py compares the platforms with it',
                        argList=['name', 'x', 'y', 'implementation', 'repetitions'],
                        defaultArgs=['', '', '[]', "'std'", '1'],
                        argTypes=['str', 'ArrayLike', 'ArrayLike', 'str', 'int'],
                        returnType='Tuple[ArrayLike, float]',
                        )
pb.EndCppWrittenByHand()

pb.EndNoStub()

pb.DefPyFinishClass('')


pb.EndStubSection()
