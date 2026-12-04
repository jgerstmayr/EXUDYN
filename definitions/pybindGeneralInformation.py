#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN definition file
#
# Details:  the introduction of the Python-C++ interface chapter (documentation only).
#           The calls are recorded by PybindInterface (pybindTypes.py) and replayed by
#           tools/generators/pybindEmitter.py into pybind_manual_classes.h, the stub fragments and
#           the Python-C++ interface documentation.
#
#           DESCRIPTIONS: read definitions/README.md, section "Writing a
#           description", before writing or changing one - what the text may
#           contain, and how it is checked.
#
# Author:   Johannes Gerstmayr
# Date:     2018-05-18 (created in autoGeneratePyBindings.py), 2026-09-14 (moved to definitions/)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from pybindTypes import *

pb = PybindInterface()

pb.AddDocu('',section='Python-C++ interface', sectionLevel=0, sectionLabel='sec:PCpp:command:interface')
pb.ResetMarkdown() #the chapter heading lives in the index page

pb.AddDocu(r"""This chapter lists the basic interface functions which can be used to set up a Exudyn model in Python.""")

pb.AddDocu(r"""This chapter lists the basic interface functions which can be used to set up 
a Exudyn model in Python. Note that some functions or classes will be used in examples, which are explained in detail later on.
In the following, some basic steps and concepts for usage are shown, references to all functions are placed hereafter:
""", section='General information on Python-C++ interface', sectionLevel=1, sectionLabel='sec:generalPythonInterface')

pb.AddDocu(r"""To import the module, just include the Exudyn module in Python:""")
pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='import')

#pb.AddDocuList(itemList=['\\texttt{import exudyn as exu}'], itemText='[]')
pb.AddDocu(r"""For compatibility with examples and other users, we recommend to use the `exu` abbreviation throughout. In addition, you may work with a convenient interface for your items, therefore also always include:""")
pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='itemInterface')
#pb.AddDocuList(itemList=['\\texttt{from exudyn.itemInterface import *}'], itemText='[]')
pb.AddDocu(r"""Note that including `exudyn.utilities` will cover `itemInterface`. Also note that `from ... import *` is not recommended in general and it will not work in certain cases, e.g., if you like to compute on a cluster. However, it greatly simplifies life for smaller models and you may replace imports in your files afterwards by removing the star import.""")

pb.AddDocu(r"""The general hub to multibody dynamics models is provided by the classes `SystemContainer` and `MainSystem`, except for some very basic system functionality (which is inside the Exudyn module). 

You can create a new `SystemContainer`, which is a class that is initialized by assigning a system container to a variable, usually denoted as `SC`:""")
pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='systemContainer')
#pb.AddDocuList(itemList=['\\texttt{SC = exu.SystemContainer()}'], itemText='[]')
pb.AddDocu(r"""Note that creating a second `exu.SystemContainer()` will be independent of `SC` and therefore makes no sense if you do not intend to work with two different containers.
""")

pb.AddDocu(r"""To add a MainSystem to system container `SC` and store as variable `mbs`, write:""")

pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='addSystem')
#pb.AddDocuList(itemList=['\\texttt{mbs = SC.AddSystem()}'], itemText='[]')

pb.AddDocu(r"""Furthermore, there are a couple of commands available directly in the `exudyn` module, given in the following subsections. Regarding the **(basic) module access**, functions are related to the `exudyn = exu` module, see these examples:""")

pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='moduleAccess')

pb.AddDocu(r"""Understanding the usage of functions for python object `SystemContainer` of the module `exudyn`, the following examples might help:""")
pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='containers')
pb.AddDocu(r"""If you run a parameter variation (check `Examples/parameterVariationExample.py`), you may reset or delete the created `MainSystem` `mbs` and the `SystemContainer` `SC` before creating new instances in order to avoid memory growth.""")

#+++++++++++++++++++++++++++++++++++
#ITEMINDEX
pb.AddDocu(r"""Many functions will work with node numbers (`NodeIndex`), object numbers (`ObjectIndex`),marker numbers (`MarkerIndex`) and others. These numbers are special Python objects, which have been introduced in order to avoid mixing up, e.g., node and object numbers. 

For example, the command `mbs.AddNode(...)` returns a `NodeIndex`. For these indices, the following rules apply:""",
                section='Item index', sectionLevel=2,sectionLabel='sec:itemIndex')
pb.AddDocuList(itemList=[
r"""`mbs.Add[Node|Object|...](...)` returns a specific `NodeIndex`, `ObjectIndex`, ...""",
r"""You can create any item index, e.g., using `ni = NodeIndex(42)` or `oi = ObjectIndex(42)`""",
'The benefit of these indices comes as they may not be mixed up, e.g., using an object index instead of a node index.',
r"""You can convert any item index, e.g., NodeIndex `ni` into an integer number using `int(ni)` of `ni.GetIndex()`""",
r"""Still, you can use integers as initialization for item numbers, e.g.:

`mbs.AddObject(MassPoint(nodeNumber=13, ...))`

However, it must be a pure integer type.""",
r"""You can make integer calculations with such indices, e.g., `oi = 2*ObjectIndex(42)+1` restricing to addition, subtraction and multiplication. Currently, the result of such calculations is a `int` type andoperating on mixed indices is not checked (but may raise exceptions in future).""",
r"""You can also print item indices, e.g., `print(ni)` as it converts to string by default.""",
r"""If you are unsure about the type of an index, use `ni.GetTypeString()` to show the index type.""",
r"""An index that the system returns (`mbs.Add...`, `mbs.Create...`, `mbs.Get...Number`, an index in a parameter) is a handle of its item: its parameters are attributes, `oMass.mass = 2`, see {ref}`sec-overview-items-handles`; an index created by the user is a number only."""
    ], itemText='[]')

pb.AddDocu(r"""As a key concept to working with Exudyn , most data which is retrieved by C++ interface functions is copied.
Experienced Python users may know that it is a key concept to Python to often use references instead of copying, which is
sometimes error-prone but offers a computationally efficient behavior.
There are only a few very important cases where data is referenced in Exudyn , the main ones are 
`SystemContainer`, 
`MainSystem`, 
`VisualizationSettings`, and
`SimulationSettings` which are always references to internal C++ classes.
The state vectors of a system are copied by default, and referenced on request:
`mbs.systemData.GetSystemStateDict(reference=True)` gives numpy arrays that are the vectors `ODE2Coords`,
`ODE2Coords_t`, `ODE2Coords_tt`, `ODE1Coords`, `ODE1Coords_t`, `AECoords` and `dataCoords` of the system, read and
written in place (`d['ODE2Coords'][:] = q`), and `mbs.systemData.GetODE2Coordinates(copy=False)` the ODE2 coordinates;
such an array is valid only until the system is assembled again, which may allocate the vectors anew, a write into it
is not checked, and the time is not among them (`SetTime`). A loop that writes a state in every step this way saves the conversion of `SetODE2Coordinates`, which
costs about 18 microseconds for 300 coordinates against below one microsecond.
The following code snippets and comments should explain this behavior:
""", section='Copying and referencing C++ objects', sectionLevel=2, sectionLabel='sec:generalPythonInterface:copyref')

pb.AddDocuNotebook('python/Notebooks/reference/generalInformation.ipynb', part='copy')

pb.AddDocu(r"""In short; a function or member marked `returns a reference` in the following sections is one:

| what | gives |
|---|---|
| `SC.AddSystem()`, `SC.GetSystem(i)` | a reference to the MainSystem that `SC` holds |
| `mbs.systemData`, `SC.visualizationSettings`, `SC.renderer` | a reference |
| a sub-structure, e.g. `simulationSettings.timeIntegration` | a reference into the settings |
| `s2 = simulationSettings` | a reference, as every assignment in Python |
| `copy.copy(simulationSettings)`, `copy.deepcopy(...)` | a copy |
| `mbs.GetObject(i)`, `mbs.GetNode(i)`, ... and every other dictionary | a copy: change an item with `mbs.SetObjectParameter(...)` |
| `mbs.systemData.GetODE2Coordinates()`, `mbs.GetSensorStoredData(...)`, ... | a copy of the values |
| an item given to `mbs.AddObject(...)`, `mbs.AddNode(...)`, ... | copied into the system: changing it later changes nothing |
""")

#+++++++++++++++++++++++++++++++++++
#EXCEPTIONS
pb.AddDocu(r"""There are several levels of type and argument checks, leading to different types of errors and exceptions. The according error messages are non-unique, because they may be raised in Python modules or in C++, and they may be raised on different levels of the code. Error messages depend on Python version and on your iPython console. Very often the exception may be called `ValueError`, but it mustnot mean that it is a wrong error, but it could also be, e.g., a wrong order of function calls.""",
                section='Exceptions and Error Messages', sectionLevel=2,sectionLabel='sec:cinterface:exceptions')

pb.AddDocu(r"""As an example, a type conversion error is raised when providing wrong argument types, e.g., try `exu.config.Version('abc')`:""")

pb.AddDocuCodeBlock(code=r"""
Traceback (most recent call last):

File "C:\Users\username\AppData\Local\Temp\ipykernel_24988\2212168679.py", line 1, in <module>
    exu.config.Version('abc')

TypeError: Version(): incompatible function arguments. The following argument types are supported:
    1. (addDetails: bool = False) -> str

Invoked with: 'abc'
""",
pythonStyle=False)

pb.AddDocu('Note that your particular error message may be different.')
pb.AddDocu('Another error results from internal type and range checking, saying User ERROR, '+
                'as it is due to a wrong input of the user. For this, we try')

pb.AddDocuCodeBlock(code="mbs.AddObject('abc')")

pb.AddDocu('Which results in an error message similar to:')
pb.AddDocuCodeBlock(code=r"""
=========================================
User ERROR [file 'C:\Users\username\AppData\Local\Temp\ipykernel_24988\2838049308.py', line 1]: 
Error in AddObject(...):
Check your python code (negative indices, invalid or undefined parameters, ...)

=========================================

Traceback (most recent call last):

  File "C:\Users\username\AppData\Local\Temp\ipykernel_24988\2838049308.py", line 1, in <module>
    mbs.AddObject('abc')

RuntimeError: Exudyn: parsing of Python file terminated due to Python (user) error

""", pythonStyle=False)

pb.AddDocu(r"""Finally, there may be system errors. They may be caused due to previous wrong input, but if there is no reason seen, it may be appropriate to report this error on [github.com/jgerstmayr/EXUDYN/](https://github.com/jgerstmayr/EXUDYN) .""")

pb.AddDocu(r"""Be careful in reading and interpreting such error messages. You should **read them from top to bottom**, as the cause may be in the beginning. Often files and line numbers of errors are provided (e.g., if you have a longer script). In the ultimate case, try to comment parts of your code or deactivate items to see where the error comes from. See also section on Trouble shooting and FAQ.""")
