/** ***********************************************************************************************
* @class        SolutionFileExportSettings
* @brief        The quantities written into the coordinates solution file in addition to the coordinates.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/

#ifndef SIMULATIONSETTINGS__H
#define SIMULATIONSETTINGS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Main/OutputVariable.h"
#include "Linalg/BasicLinalg.h"

class SimulationSettings; //! AUTO: forward declaration for backlink

class SolutionFileExportSettings // AUTO: 
{
public: // AUTO: 
  bool accelerations;                             //!< AUTO: add ABRV:ODE2 accelerations to the solution file
  bool algebraicCoordinates;                      //!< AUTO: add algebraicCoordinates (=Lagrange multipliers) to the solution file
  bool dataCoordinates;                           //!< AUTO: add DataCoordinates to the solution file
  bool ODE1Velocities;                            //!< AUTO: add coordinatesODE1_t to the solution file
  bool velocities;                                //!< AUTO: add ABRV:ODE2 velocities to the solution file

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SolutionFileExportSettings()
  {
    backlink=nullptr;
    accelerations = true;
    algebraicCoordinates = true;
    dataCoordinates = true;
    ODE1Velocities = true;
    velocities = true;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SolutionFileExportSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "accelerations = " << accelerations << "\n";
    os << indent << "algebraicCoordinates = " << algebraicCoordinates << "\n";
    os << indent << "dataCoordinates = " << dataCoordinates << "\n";
    os << indent << "ODE1Velocities = " << ODE1Velocities << "\n";
    os << indent << "velocities = " << velocities << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const SolutionFileExportSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        SolutionFileSettings
* @brief        The coordinates solution file: all coordinates of the system versus time, read by the SolutionViewer and exudyn.utilities.LoadSolutionFile.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class SolutionFileSettings // AUTO: 
{
public: // AUTO: 
  SolutionFileExportSettings exportSettings;      //!< AUTO: which quantities are written in addition to the coordinates
  bool append;                                    //!< AUTO: flag (true/false); if true, the solution and the solver information are appended to existing files (otherwise created); in BINARY mode, files are always replaced and this parameter is ineffective!
  bool binary;                                    //!< AUTO: if true, the solution file is written in binary format for improved speed and smaller file sizes; setting solution.precision >= 8 uses double (8 bytes), otherwise float (4 bytes) is used; note that append is ineffective and files are always replaced without asking! If not provided, file ending will read .sol in case of binary files and .txt in case of text files
  Index flushAboveCoordinates;                    //!< AUTO: must be > 0; number of coordinates above which the buffers of the solution file are always flushed, irrespectively of solution.flushFilesImmediately; for larger files, writing takes so much time that flushing does not add considerable time
  std::string information;                        //!< AUTO: special information added to header of solution file (e.g. parameters and settings, modes, ...); character encoding my be UTF-8, restricted to characters in [](#sec-utf8), but for compatibility, it is recommended to use ASCII characters only (95 characters, see wiki)
  std::string name;                               //!< AUTO: filename and (relative) path of the solution file containing all multibody system coordinates versus time; the default is in the directory solution/, like every file a run writes by default, so that nothing is written beside the script; directory will be created if it does not exist; character encoding of string is up to your filesystem, but for compatibility, it is recommended to use letters, numbers and '_' only; filename ending will be added automatically if not provided: .txt in case of text mode and .sol in case of binary solution files (binary=True)
  bool write;                                     //!< AUTO: flag (true/false), which determines if the coordinates are written to the solution file; standard quantities that are written are: solution is written as displacements and coordinatesODE1; for additional quantities, see export
  bool writeFooter;                               //!< AUTO: flag (true/false); if true, information at end of simulation is written: convergence, total solution time, statistics
  bool writeHeader;                               //!< AUTO: flag (true/false); if true, file header is written (turn off, e.g. for multiple runs of time integration)
  bool writeInitialValues;                        //!< AUTO: flag (true/false); if true, initial values are exported for the start time; applies to the solution file and the sensor files; this may not be wanted in the append file mode if the initial values are identical to the final values of a previous computation
  Real writePeriod;                               //!< AUTO: must be >= 0; time span (period), determines how often the solution file is written during a simulation; the dynamic solvers write at the multiples of writePeriod and at the end, a time within a step by the state interpolated between its start and its end: the ODE2 coordinates by the cubic Hermite polynomial of the coordinates and velocities, the velocities by its derivative, the others linear, the data coordinates of the end of the step; 0 writes every step

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SolutionFileSettings()
  {
    backlink=nullptr;
    append = false;
    binary = false;
    flushAboveCoordinates = 10000;
    name = "solution/coordinatesSolution";
    write = true;
    writeFooter = true;
    writeHeader = true;
    writeInitialValues = true;
    writePeriod = 0.01;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    exportSettings.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SolutionFileSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "append = " << append << "\n";
    os << indent << "binary = " << binary << "\n";
    os << indent << "flushAboveCoordinates = " << flushAboveCoordinates << "\n";
    os << indent << "information = " << information << "\n";
    os << indent << "name = " << name << "\n";
    os << indent << "write = " << write << "\n";
    os << indent << "writeFooter = " << writeFooter << "\n";
    os << indent << "writeHeader = " << writeHeader << "\n";
    os << indent << "writeInitialValues = " << writeInitialValues << "\n";
    os << indent << "writePeriod = " << writePeriod << "\n";
    os << indent << "export:\n";
    (exportSettings).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const SolutionFileSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        SolutionSensorsSettings
* @brief        Storing and writing of the sensors.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class SolutionSensorsSettings // AUTO: 
{
public: // AUTO: 
  bool active;                                    //!< AUTO: flag (true/false); if false, no sensor files will be created and no sensor data will be stored; this may be advantageous for benchmarking as well as for special solvers which should not overwrite existing results (e.g. ComputeODE2Eigenvalues); settings this value to False may cause problems if sensors are required to perform operations which are needed e.g. in UserSensors as input of loads, etc.
  bool append;                                    //!< AUTO: flag (true/false); if true, sensor output is appended to existing file (otherwise created) or in case of internal storage, it is appended to existing currently stored data; this allows storing sensor values over different simulations
  bool writeFooter;                               //!< AUTO: flag (true/false); if true, file footer is written for sensor output (turn off, e.g. for multiple runs of time integration)
  bool writeHeader;                               //!< AUTO: flag (true/false); if true, file header is written for sensor output (turn off, e.g. for multiple runs of time integration)
  Real writePeriod;                               //!< AUTO: must be >= 0; time span (period), determines how often the sensor output is written to file or internal storage during a simulation; the dynamic solvers write at the multiples of writePeriod and at the end, a time within a step from the state interpolated as for solution.file.writePeriod; 0 writes every step

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SolutionSensorsSettings()
  {
    backlink=nullptr;
    active = true;
    append = false;
    writeFooter = false;
    writeHeader = true;
    writePeriod = 0.01;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SolutionSensorsSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "active = " << active << "\n";
    os << indent << "append = " << append << "\n";
    os << indent << "writeFooter = " << writeFooter << "\n";
    os << indent << "writeHeader = " << writeHeader << "\n";
    os << indent << "writePeriod = " << writePeriod << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const SolutionSensorsSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        SolutionRestartSettings
* @brief        The restart file of a dynamic simulation: its state - time, coordinates, velocities, accelerations, the algorithmic accelerations of the generalized-alpha method, the step size and the sizes of the output files - written every writePeriod and at the end, from which the same script continues with continueIfAvailable; for a job that is stopped (e.g. by exudyn.special.solver.timeout or on a cluster) and started again unchanged. The model itself, its user functions and their Python state come from the script; the static solver writes no restart file.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class SolutionRestartSettings // AUTO: 
{
public: // AUTO: 
  bool continueIfAvailable;                       //!< AUTO: flag (true/false); if true and the restart file exists, a dynamic solver continues from its state instead of starting at startTime: it takes time, state and step size from the file, appends to the solution and sensor files - shortened to what was written up to that state - and writes no initial values; a file that does not fit the system or the solver raises an error; without a file, the simulation starts as usual. Sensors with storeInternal hold only the values after the restart.
  std::string name;                               //!< AUTO: filename and (relative) path of the restart file
  bool write;                                     //!< AUTO: flag (true/false); if true, the dynamic solvers write the restart file every writePeriod and at the end of the simulation; the file is written to name.tmp and renamed, the previous one kept as name.bck
  Real writePeriod;                               //!< AUTO: must be >= 0; time span (period) in which the restart file is updated

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SolutionRestartSettings()
  {
    backlink=nullptr;
    continueIfAvailable = false;
    name = "solution/restartFile.txt";
    write = false;
    writePeriod = 0.01;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SolutionRestartSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "continueIfAvailable = " << continueIfAvailable << "\n";
    os << indent << "name = " << name << "\n";
    os << indent << "write = " << write << "\n";
    os << indent << "writePeriod = " << writePeriod << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const SolutionRestartSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        SolutionSettings
* @brief        General settings for exporting the solution (results) of a simulation: the solution file, the sensors and the restart file.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class SolutionSettings // AUTO: 
{
public: // AUTO: 
  SolutionFileSettings file;                      //!< AUTO: the coordinates solution file
  SolutionRestartSettings restart;                //!< AUTO: the restart file
  SolutionSensorsSettings sensors;                //!< AUTO: storing and writing of the sensors
  bool flushFilesImmediately;                     //!< AUTO: flush file buffers after every period written (solution file and sensor files); if set False, the output is written through a buffer, which is highly efficient, but during simulation, files may be always in an incomplete state; if set True, this may add a large amount of CPU time as the process waits until files are really written to hard disc (especially for simulation of small scale systems, writing 10.000s of time steps; at least 5us per step/file, depending on hardware)
  Real internalSizeLimit;                         //!< AUTO: must be >= 0; the memory in MB that storeInternal may use; at the limit the rows stored are kept, further rows are not stored, and a warning is printed once; 0: no limit
  Index precision;                                //!< AUTO: must be >= 0; precision for floating point numbers written to the solution and sensor files; the precision of the output to the console is consolePrecision
  Real recordImagesInterval;                      //!< AUTO: record frames of the main view in the renderer (images) during solving: amount of time to wait until next image (frame) is recorded; set recordImages = -1. if no images shall be recorded; set, e.g., recordImages = 0.01 to record an image every 10 milliseconds (requires that the time steps / load steps are sufficiently small!); for file names, etc., see VisualizationSettings.exportImages; note that only the main view (0) can be saved in this way, while for multiple views, you have to aquire data via renderer.RedrawAndGetImage()
  std::string solverInformationFileName;          //!< AUTO: filename and (relative) path of text file showing detailed information during solving; detail level according to yourSolver.verboseModeFile; if file.append is true, the information is appended in every solution step; directory will be created if it does not exist; character encoding of string is up to your filesystem, but for compatibility, it is recommended to use letters, numbers and '_' only
  bool storeInternal;                             //!< AUTO: flag (true/false); if true, the coordinates are kept in memory at the output times of file.writePeriod, with the quantities of file.export, independently of file.write; mbs.GetSolutionData() returns them and the SolutionViewer shows them without a file; with file.append the rows of the previous runs are kept, else a solver clears them when it starts; a static solver stores its load steps

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SolutionSettings()
  {
    backlink=nullptr;
    flushFilesImmediately = false;
    internalSizeLimit = 50.;
    precision = 10;
    recordImagesInterval = -1.;
    solverInformationFileName = "solution/solverInformation.txt";
    storeInternal = false;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    file.Init(backlinkInit);
    restart.Init(backlinkInit);
    sensors.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SolutionSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "flushFilesImmediately = " << flushFilesImmediately << "\n";
    os << indent << "internalSizeLimit = " << internalSizeLimit << "\n";
    os << indent << "precision = " << precision << "\n";
    os << indent << "recordImagesInterval = " << recordImagesInterval << "\n";
    os << indent << "solverInformationFileName = " << solverInformationFileName << "\n";
    os << indent << "storeInternal = " << storeInternal << "\n";
    os << indent << "file:\n";
    (file).PrintMembers(os, indent + "  ");
    os << indent << "restart:\n";
    (restart).PrintMembers(os, indent + "  ");
    os << indent << "sensors:\n";
    (sensors).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const SolutionSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        SolutionSettingsDeprecated
* @brief        The settings of the solution as they were named up to Exudyn 1.11: each forwards to its place in simulationSettings.solution, with a DeprecationWarning.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class SolutionSettingsDeprecated // AUTO: 
{
private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SolutionSettingsDeprecated()
  {
    backlink=nullptr;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.append
  void PySetAppendToFile(const bool& appendInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.append
  bool PyGetAppendToFile() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.binary
  void PySetBinarySolutionFile(const bool& binaryInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.binary
  bool PyGetBinarySolutionFile() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.name
  void PySetCoordinatesSolutionFileName(const std::string& nameInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.name
  std::string PyGetCoordinatesSolutionFileName() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.export.accelerations
  void PySetExportAccelerations(const bool& accelerationsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.export.accelerations
  bool PyGetExportAccelerations() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.export.algebraicCoordinates
  void PySetExportAlgebraicCoordinates(const bool& algebraicCoordinatesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.export.algebraicCoordinates
  bool PyGetExportAlgebraicCoordinates() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.export.dataCoordinates
  void PySetExportDataCoordinates(const bool& dataCoordinatesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.export.dataCoordinates
  bool PyGetExportDataCoordinates() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.export.ODE1Velocities
  void PySetExportODE1Velocities(const bool& ODE1VelocitiesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.export.ODE1Velocities
  bool PyGetExportODE1Velocities() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.export.velocities
  void PySetExportVelocities(const bool& velocitiesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.export.velocities
  bool PyGetExportVelocities() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.flushAboveCoordinates
  void PySetFlushFilesDOF(const Index& flushAboveCoordinatesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.flushAboveCoordinates
  Index PyGetFlushFilesDOF() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.flushFilesImmediately
  void PySetFlushFilesImmediately(const bool& flushFilesImmediatelyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.flushFilesImmediately
  bool PyGetFlushFilesImmediately() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.precision
  void PySetOutputPrecision(const Index& precisionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.precision
  Index PyGetOutputPrecision() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.recordImagesInterval
  void PySetRecordImagesInterval(const Real& recordImagesIntervalInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.recordImagesInterval
  Real PyGetRecordImagesInterval() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.restart.name
  void PySetRestartFileName(const std::string& nameInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.restart.name
  std::string PyGetRestartFileName() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.restart.writePeriod
  void PySetRestartWritePeriod(const Real& writePeriodInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.restart.writePeriod
  Real PyGetRestartWritePeriod() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.sensors.append
  void PySetSensorsAppendToFile(const bool& appendInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.sensors.append
  bool PyGetSensorsAppendToFile() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.sensors.active
  void PySetSensorsStoreAndWriteFiles(const bool& activeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.sensors.active
  bool PyGetSensorsStoreAndWriteFiles() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.sensors.writeFooter
  void PySetSensorsWriteFileFooter(const bool& writeFooterInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.sensors.writeFooter
  bool PyGetSensorsWriteFileFooter() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.sensors.writeHeader
  void PySetSensorsWriteFileHeader(const bool& writeHeaderInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.sensors.writeHeader
  bool PyGetSensorsWriteFileHeader() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.sensors.writePeriod
  void PySetSensorsWritePeriod(const Real& writePeriodInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.sensors.writePeriod
  Real PyGetSensorsWritePeriod() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.information
  void PySetSolutionInformation(const std::string& informationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.information
  std::string PyGetSolutionInformation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.writePeriod
  void PySetSolutionWritePeriod(const Real& writePeriodInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.writePeriod
  Real PyGetSolutionWritePeriod() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.solverInformationFileName
  void PySetSolverInformationFileName(const std::string& solverInformationFileNameInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.solverInformationFileName
  std::string PyGetSolverInformationFileName() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.writeFooter
  void PySetWriteFileFooter(const bool& writeFooterInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.writeFooter
  bool PyGetWriteFileFooter() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.writeHeader
  void PySetWriteFileHeader(const bool& writeHeaderInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.writeHeader
  bool PyGetWriteFileHeader() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.writeInitialValues
  void PySetWriteInitialValues(const bool& writeInitialValuesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.writeInitialValues
  bool PyGetWriteInitialValues() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.restart.write
  void PySetWriteRestartFile(const bool& writeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.restart.write
  bool PyGetWriteRestartFile() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use solution.file.write
  void PySetWriteSolutionToFile(const bool& writeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use solution.file.write
  bool PyGetWriteSolutionToFile() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SolutionSettingsDeprecated" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
  }

  friend std::ostream& operator<<(std::ostream& os, const SolutionSettingsDeprecated& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        NumericalDifferentiationSettings
* @brief        Settings for numerical differentiation of a function (needed for computation of numerical jacobian e.g. in implizit integration).
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class NumericalDifferentiationSettings // AUTO: 
{
public: // AUTO: 
  bool addReferenceCoordinatesToEpsilon;          //!< AUTO: True: for the size estimation of the differentiation parameter, the reference coordinate \f$q^{Ref}_i\f$ is added to ABRV:ODE2 coordinates --> see; False: only the current coordinate is used for size estimation of the differentiation parameter
  bool constraintReactionDerivative;              //!< AUTO: True: the derivative of the reaction forces \f$\Cm_{\qv}\tp \tlambda\f$ of the constraints, the bodies and the nodes with algebraic equations by the ODE2 coordinates and velocities is added to the Jacobian, by a numerical differentiation of the reaction forces of each item by its own coordinates at the current Lagrange multipliers, serially; False: it is neglected, in the local and in the system-wide Jacobian; it may improve the convergence of stiff constraints with large reaction forces and large rotations, at the cost of evaluating the constraint Jacobians once per coordinate of each constraint; in the static solver, a load step then starts with the Lagrange multipliers of the previous one, so that a mechanism (e.g. a pendulum) keeps the stiffness of its reaction forces
  bool doSystemWideDifferentiation;               //!< AUTO: True: the whole Jacobian by numerical differentiation - the ABRV:ODE2, ABRV:ODE1 and algebraic equations by all coordinates -, for comparison and for dependencies outside the coordinates of the items, such as a user function reading a sensor; slow for larger systems; False: the Jacobian of each object, analytic, by automatic differentiation or numerical by its own coordinates
  bool jacobianConnectorDerivative;               //!< AUTO: True: for analytic Jacobians of connectors, the Jacobian derivative is computed, causing additional CPU costs and not beeing available for all connectors or markers (thus switching to numerical differentiation); False: Jacobian derivative is neglected in analytic Jacobians (but included in numerical Jacobians), which often has only minor influence on convergence
  Real minimumCoordinateSize;                     //!< AUTO: must be >= 0; minimum size of coordinates in relative differentiation parameter
  Real relativeEpsilon;                           //!< AUTO: must be >= 0; relative differentiation parameter epsilon; the numerical differentiation parameter \f$\varepsilon\f$ follows from the formula (\f$\varepsilon = \varepsilon_\mathrm{relative}*max(q_{min}, |q_i + [q^{Ref}_i]|)\f$, with \f$\varepsilon_\mathrm{relative}\f$=relativeEpsilon, \f$q_{min} = \f$minimumCoordinateSize, \f$q_i\f$ is the current coordinate which is differentiated, and \f$qRef_i\f$ is the reference coordinate of the current coordinate
  bool dummyBool;                                 //!< AUTO: unused dummy variable, used to redirect deprecated bool values

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  NumericalDifferentiationSettings()
  {
    backlink=nullptr;
    addReferenceCoordinatesToEpsilon = false;
    constraintReactionDerivative = false;
    doSystemWideDifferentiation = false;
    dummyBool = false;
    jacobianConnectorDerivative = true;
    minimumCoordinateSize = 0.01;
    relativeEpsilon = 1e-7;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use dummyBool
  void PySetForAE(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use dummyBool
  bool PyGetForAE() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use dummyBool
  void PySetForODE2(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use dummyBool
  bool PyGetForODE2() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use dummyBool
  void PySetForODE2Connectors(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use dummyBool
  bool PyGetForODE2Connectors() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use dummyBool
  void PySetForODE2connectors(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use dummyBool
  bool PyGetForODE2connectors() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "NumericalDifferentiationSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "addReferenceCoordinatesToEpsilon = " << addReferenceCoordinatesToEpsilon << "\n";
    os << indent << "constraintReactionDerivative = " << constraintReactionDerivative << "\n";
    os << indent << "doSystemWideDifferentiation = " << doSystemWideDifferentiation << "\n";
    os << indent << "dummyBool = " << dummyBool << "\n";
    os << indent << "jacobianConnectorDerivative = " << jacobianConnectorDerivative << "\n";
    os << indent << "minimumCoordinateSize = " << minimumCoordinateSize << "\n";
    os << indent << "relativeEpsilon = " << relativeEpsilon << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const NumericalDifferentiationSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        DiscontinuousSettings
* @brief        Settings for discontinuous iterations, as in contact, friction, plasticity and general switching phenomena.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class DiscontinuousSettings // AUTO: 
{
public: // AUTO: 
  bool ignoreMaxIterations;                       //!< AUTO: continue solver if maximum number of discontinuous (post Newton) iterations is reached (ignore tolerance)
  Real iterationTolerance;                        //!< AUTO: must be >= 0; absolute tolerance for discontinuous (post Newton) iterations; the errors represent absolute residuals and can be quite high
  Index maxIterations;                            //!< AUTO: must be >= 0; maximum number of discontinuous (post Newton) iterations
  bool updateJacobianAfterSwitch;                 //!< AUTO: if True, the modified Newton method updates the Jacobian for the next discontinuous iteration when an object - a contact, friction, a switching connector - reports that its state switched; False keeps the Jacobian of the previous state, which may need more iterations
  bool useRecommendedStepSize;                    //!< AUTO: some objects (contact-related) provide a recommendedStepSize; if True, this recommendation is used, but may lead to very small step sizes and solver could fail if restrictions are too hard; set to False to ignore this recommendation

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  DiscontinuousSettings()
  {
    backlink=nullptr;
    ignoreMaxIterations = true;
    iterationTolerance = 1;
    maxIterations = 5;
    updateJacobianAfterSwitch = true;
    useRecommendedStepSize = true;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "DiscontinuousSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "ignoreMaxIterations = " << ignoreMaxIterations << "\n";
    os << indent << "iterationTolerance = " << iterationTolerance << "\n";
    os << indent << "maxIterations = " << maxIterations << "\n";
    os << indent << "updateJacobianAfterSwitch = " << updateJacobianAfterSwitch << "\n";
    os << indent << "useRecommendedStepSize = " << useRecommendedStepSize << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const DiscontinuousSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        NewtonSettings
* @brief        Settings for Newton method used in static or dynamic simulation.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class NewtonSettings // AUTO: 
{
public: // AUTO: 
  NumericalDifferentiationSettings numericalDifferentiation;//!< AUTO: numerical differentiation parameters for numerical jacobian (e.g. Newton in static solver or implicit time integration)
  Real absoluteTolerance;                         //!< AUTO: must be >= 0; absolute tolerance of residual for Newton (needed e.g. if residual is fulfilled right at beginning); condition: sqrt(q*q)/numberOfCoordinates <= absoluteTolerance
  bool active;                                    //!< AUTO: flag (true/false); false = linear computation, true = use Newton solver for nonlinear solution
  bool adaptInitialResidual;                      //!< AUTO: flag (true/false); false = standard; True: if initialResidual is very small (or zero), it may increase significantely in the first Newton iteration; to achieve relativeTolerance, the initialResidual will by updated by a higher residual within the first Newton iteration
  Real maximumSolutionNorm;                       //!< AUTO: must be >= 0; this is the maximum allowed value for solutionU.L2NormSquared() which is the square of the square norm (i.e., value=\f$u_1^2\f$+\f$u_2^2\f$+...), and solutionV/A...; if the norm of solution vectors is larger, Newton method is stopped; the default value is chosen such that it would still work for single precision numbers (float)
  Index maxIterations;                            //!< AUTO: must be >= 0; maximum number of iterations (including modified + restart Newton iterations); after that total number of iterations, the static/dynamic solver refines the step size or stops with an error
  Index maxModifiedNewtonIterations;              //!< AUTO: must be >= 0; maximum number of iterations for modified Newton (without Jacobian update); after that number of iterations, the modified Newton method gets a jacobian update and is further iterated
  Index maxModifiedNewtonRestartIterations;       //!< AUTO: must be >= 0; maximum number of iterations for modified Newton after a Jacobian update; after that number of iterations, the full Newton method is started for this step
  Real modifiedNewtonContractivity;               //!< AUTO: must be > 0; maximum contractivity (=reduction of error in every Newton iteration) accepted by modified Newton; if contractivity is greater, a Jacobian update is computed
  bool modifiedNewtonInLocalFrame;                //!< AUTO: True: modified Newton in the local frame - where the solver uses modified Newton (useModifiedNewton), the kept Jacobian is turned with the nodes: the residual and the increment are transformed by the rotation of each node since the last Jacobian update, so that a rotating structure needs far fewer Jacobian updates; nodes without a frame, such as point nodes, are not transformed, nor the nodes of rolling discs and journal bearings; no effect with full Newton; False: the kept Jacobian stays in the global frame; a smaller maxModifiedNewtonIterations, such as 6, may lower the number of iterations at the cost of a few more Jacobians, which pays where the iterations are costly; used by GeneralizedAlpha, TrapezoidalIndex2 and the static solver, and by the implicit Runge-Kutta solvers, which keep the stage Jacobian over the steps, also when the automatic step size changes the step size
  bool modifiedNewtonJacUpdatePerStep;            //!< AUTO: True: compute Jacobian at every time step (or static step), but not in every Newton iteration (except for bad convergence ==> switch to full Newton)
  Real relativeTolerance;                         //!< AUTO: must be >= 0; relative tolerance of residual for Newton (general goal of Newton is to decrease the residual by this factor)
  Index residualMode;                             //!< AUTO: must be >= 0; 0 ... use residual for computation of error (standard); 1 ... use ABRV:ODE2 and ABRV:ODE1 newton increment for error (set relTol and absTol to same values!) ==> may be advantageous if residual is zero, e.g., in kinematic analysis; TAKE CARE with this flag
  Real roundOffFactor;                            //!< AUTO: must be >= 0; a Newton iteration that stagnates at the round-off level of the residual is accepted as converged: with a Jacobian computed in this iteration, the residual reduced by no more than stagnationContraction in this and the previous iteration, and the largest increment of the ABRV:ODE2 and ABRV:ODE1 coordinates not larger than roundOffFactor times the machine epsilon times the largest absolute value of the coordinates (reference plus current); then the increment cannot be resolved by the coordinates and the residual is the round-off of its evaluation, e.g. of a stiff contact at a position far from the origin; the implicit Runge-Kutta solvers with automaticStepSize accept such an iteration also when the changes of the ABRV:ODE2 positions and velocities are below a tenth of the tolerances of the step size control, as the round-off of stiff forces moves coordinates of a small mass by more; 0 switches this off; counted as the event newtonRoundOff in exudyn.diagnostics.solver
  Real stagnationContraction;                     //!< AUTO: must be > 0; the ratio of the residual of a Newton iteration to the smallest residual of the iterations before, at and above which an iteration stagnates, for roundOffFactor
  bool useModifiedNewton;                         //!< AUTO: True: compute Jacobian only at first call to solver; the Jacobian (and its factorizations) is not computed in each Newton iteration, even not in every (time integration) step; False: Jacobian (and factorization) is computed in every Newton iteration, which may be costly; the default is True for timeIntegration.newton and False for staticSolver.newton
  bool weightTolerancePerCoordinate;              //!< AUTO: flag (true/false); false = compute error as L2-Norm of residual; true = compute error as (L2-Norm of residual) / (sqrt(number of coordinates)), which can help to use common tolerance independent of system size

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  NewtonSettings()
  {
    backlink=nullptr;
    absoluteTolerance = 1e-10;
    active = true;
    adaptInitialResidual = true;
    maximumSolutionNorm = 1e38;
    maxIterations = 25;
    maxModifiedNewtonIterations = 8;
    maxModifiedNewtonRestartIterations = 7;
    modifiedNewtonContractivity = 0.5;
    modifiedNewtonInLocalFrame = true;
    modifiedNewtonJacUpdatePerStep = false;
    relativeTolerance = 1e-8;
    residualMode = 0;
    roundOffFactor = 100.;
    stagnationContraction = 0.5;
    useModifiedNewton = false;
    weightTolerancePerCoordinate = false;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    numericalDifferentiation.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use residualMode
  void PySetNewtonResidualMode(const Index& residualModeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use residualMode
  Index PyGetNewtonResidualMode() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use active
  void PySetUseNewtonSolver(const bool& activeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use active
  bool PyGetUseNewtonSolver() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "NewtonSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "absoluteTolerance = " << absoluteTolerance << "\n";
    os << indent << "active = " << active << "\n";
    os << indent << "adaptInitialResidual = " << adaptInitialResidual << "\n";
    os << indent << "maximumSolutionNorm = " << maximumSolutionNorm << "\n";
    os << indent << "maxIterations = " << maxIterations << "\n";
    os << indent << "maxModifiedNewtonIterations = " << maxModifiedNewtonIterations << "\n";
    os << indent << "maxModifiedNewtonRestartIterations = " << maxModifiedNewtonRestartIterations << "\n";
    os << indent << "modifiedNewtonContractivity = " << modifiedNewtonContractivity << "\n";
    os << indent << "modifiedNewtonInLocalFrame = " << modifiedNewtonInLocalFrame << "\n";
    os << indent << "modifiedNewtonJacUpdatePerStep = " << modifiedNewtonJacUpdatePerStep << "\n";
    os << indent << "relativeTolerance = " << relativeTolerance << "\n";
    os << indent << "residualMode = " << residualMode << "\n";
    os << indent << "roundOffFactor = " << roundOffFactor << "\n";
    os << indent << "stagnationContraction = " << stagnationContraction << "\n";
    os << indent << "useModifiedNewton = " << useModifiedNewton << "\n";
    os << indent << "weightTolerancePerCoordinate = " << weightTolerancePerCoordinate << "\n";
    os << indent << "numericalDifferentiation:\n";
    (numericalDifferentiation).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const NewtonSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        GeneralizedAlphaSettings
* @brief        Settings for generalized-alpha, implicit trapezoidal or Newmark time integration methods.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class GeneralizedAlphaSettings // AUTO: 
{
public: // AUTO: 
  bool checkConstraintDrift;                      //!< AUTO: True: every constraintDriftCheckPeriod steps, the solver evaluates the position-level constraints - their drift, which grows with velocity-level (index 2) constraints, useIndex2Constraints and the solver TrapezoidalIndex2; a warning names the item once the drift exceeds 0.001 constraintDriftTolerance, the solver stops with an exception above constraintDriftTolerance, the largest drift is in the output of the solver; SolveDynamic switches it on for the solver TrapezoidalIndex2 (its argument index2CheckConstraints); see [](#sec-solver-constraintdrift)
  bool checkInitialConstraints;                   //!< AUTO: True: at the start of the time integration, the constraints are evaluated with the initial positions and with the initial velocities; if the largest residual exceeds initialConstraintsTolerance, a warning names the item - inconsistent initial conditions give large constraint forces and oscillations in the first steps; the residuals are in the output of the solver; False: no check and no warning; see [](#sec-solver-initialconstraints)
  bool computeInitialAccelerations;               //!< AUTO: True: compute initial accelerations from system EOM in acceleration form, with the derivatives of the constraints by the time, e.g. of their user functions; False: use zero accelerations
  Index constraintDriftCheckPeriod;               //!< AUTO: must be > 0; the number of steps between two checks of checkConstraintDrift
  Real constraintDriftTolerance;                  //!< AUTO: must be >= 0; the largest drift of the position-level constraints that checkConstraintDrift accepts, in the units of the constraint equations (m for a position, rad for an angle); a warning comes at 0.001 of it
  Real initialConstraintsTolerance;               //!< AUTO: must be >= 0; the tolerance of checkInitialConstraints and projectInitialVelocities, relative to 1 plus the largest initial coordinate (positions) or initial velocity coordinate (velocities)
  bool lieGroupAddTangentOperator;                //!< AUTO: True: for Lie group nodes, in case that lieGroupSimplifiedKinematicRelations=True, the integrator adds the tangent operator for stiffness and constraint matrices, for improved Newton convergence; not available for sparse matrix mode (EigenSparse)
  bool lieGroupSimplifiedKinematicRelations;      //!< AUTO: True: for Lie group nodes, the integrator uses the original kinematic relations of the Bruls and Cardona 2010 paper; False (recommended): higher accuracy as proposed in paper by Holzinger, Arnold, Gerstmayr, sigma-modified Lie group generalized alpha methods for constrained multibody systems, 2025 (to be sumitted)
  Real newmarkBeta;                               //!< AUTO: must be >= 0; value beta for Newmark method; default value beta = \f$\frac 1 4\f$ corresponds to (undamped) trapezoidal rule
  Real newmarkGamma;                              //!< AUTO: must be >= 0; value gamma for Newmark method; default value gamma = \f$\frac 1 2\f$ corresponds to (undamped) trapezoidal rule
  bool projectInitialVelocities;                  //!< AUTO: True: initial velocities that do not fulfill the constraints are projected onto them, \f$\dot \qv_0 \leftarrow \dot \qv_0 + \Delta \dot \qv\f$ with \f$\Mm \Delta \dot \qv + \Cm_q\tp \tmu = \Null\f$, \f$\Cm_q \Delta \dot \qv = -\gv_v\f$, the change of least kinetic energy that makes the velocity-level constraints \f$\gv_v\f$ zero; the initial positions are not changed
  bool resetAccelerations;                        //!< AUTO: this flag only affects if computeInitialAccelerations=False: if resetAccelerations=True, accelerations are set zero in the solver function InitializeSolverInitialConditions; this may be unwanted in case of repeatedly called SolveSteps() and in cases where solutions shall be prolonged from previous computations
  Real spectralRadius;                            //!< AUTO: must be >= 0; spectral radius for Generalized-alpha solver; set this value to 1 for no damping or to 0 < spectralRadius < 1 for damping of high-frequency dynamics; for position-level constraints (index 3), spectralRadius must be < 1
  bool storeInitialAlgebraicCoordinates;          //!< AUTO: True: IF computeInitialAccelerations=True, store initial algebraic coordinates (usually the Lagrange multipliers) in the initial coordinates vector (and thus in the first line of the coordinates solution file); for further details on limitations, see computeInitialAccelerations
  bool useIndex2Constraints;                      //!< AUTO: set useIndex2Constraints = true in order to use index2 (velocity level constraints) formulation
  bool useNewmark;                                //!< AUTO: if true, use Newmark method with beta and gamma instead of generalized-Alpha

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  GeneralizedAlphaSettings()
  {
    backlink=nullptr;
    checkConstraintDrift = false;
    checkInitialConstraints = true;
    computeInitialAccelerations = true;
    constraintDriftCheckPeriod = 20;
    constraintDriftTolerance = 1e-5;
    initialConstraintsTolerance = 1e-8;
    lieGroupAddTangentOperator = true;
    lieGroupSimplifiedKinematicRelations = false;
    newmarkBeta = 0.25;
    newmarkGamma = 0.5;
    projectInitialVelocities = false;
    resetAccelerations = false;
    spectralRadius = 0.9;
    storeInitialAlgebraicCoordinates = true;
    useIndex2Constraints = false;
    useNewmark = false;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "GeneralizedAlphaSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "checkConstraintDrift = " << checkConstraintDrift << "\n";
    os << indent << "checkInitialConstraints = " << checkInitialConstraints << "\n";
    os << indent << "computeInitialAccelerations = " << computeInitialAccelerations << "\n";
    os << indent << "constraintDriftCheckPeriod = " << constraintDriftCheckPeriod << "\n";
    os << indent << "constraintDriftTolerance = " << constraintDriftTolerance << "\n";
    os << indent << "initialConstraintsTolerance = " << initialConstraintsTolerance << "\n";
    os << indent << "lieGroupAddTangentOperator = " << lieGroupAddTangentOperator << "\n";
    os << indent << "lieGroupSimplifiedKinematicRelations = " << lieGroupSimplifiedKinematicRelations << "\n";
    os << indent << "newmarkBeta = " << newmarkBeta << "\n";
    os << indent << "newmarkGamma = " << newmarkGamma << "\n";
    os << indent << "projectInitialVelocities = " << projectInitialVelocities << "\n";
    os << indent << "resetAccelerations = " << resetAccelerations << "\n";
    os << indent << "spectralRadius = " << spectralRadius << "\n";
    os << indent << "storeInitialAlgebraicCoordinates = " << storeInitialAlgebraicCoordinates << "\n";
    os << indent << "useIndex2Constraints = " << useIndex2Constraints << "\n";
    os << indent << "useNewmark = " << useNewmark << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const GeneralizedAlphaSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        ExplicitIntegrationSettings
* @brief        Settings for explicit solvers, like Explicit Euler, RK44, ODE23, DOPRI5 and others. The settings may significantely influence performance.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class ExplicitIntegrationSettings // AUTO: 
{
public: // AUTO: 
  bool computeEndOfStepAccelerations;             //!< AUTO: accelerations are computed at stages of the explicit integration scheme; if the user needs accelerations at the end of a step, this flag needs to be activated; if True, this causes a second call to the RHS of the equations, which may DOUBLE COMPUTATIONAL COSTS for one-step-methods; if False, the accelerations are re-used from the last stage, being slightly different
  bool computeMassMatrixInversePerBody;           //!< AUTO: If true, the solver computes the inverse of the mass matrix of each body independently and adds them, which needs bodies that share no nodes: bodies sharing a node - two MassPoint objects on one node, a beam with a mass point at its node, the single elements of a mesh or several ObjectSolidFEM of one mesh - are refused when the solver starts, unless the shared coordinates are fixed by a CoordinateConstraint to the ground (with eliminateConstraints), while one ObjectSolidFEM with lumpedMass for the whole mesh works; it may speed up explicit time integration for large systems significantly (multi-threaded) - together with a sparse solver, linearSolver.solverType = exu.LinearSolverType.EigenSparse: with the dense default the inverse is stored as a dense matrix and every step costs O(n^2)
  bool eliminateConstraints;                      //!< AUTO: True: make explicit solver work for simple CoordinateConstraints, which are eliminated for ground constraints (e.g. fixed nodes in finite element models): the coordinate is set to the value of the constraint equation in every stage and step. False: incompatible constraints are ignored (BE CAREFUL)!
  bool useLieGroupIntegration;                    //!< AUTO: True: use Lie group integration for rigid body nodes; must be turned on for Lie group nodes (without data coordinates) to work properly; does not work for nodes with data coordinates!

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  ExplicitIntegrationSettings()
  {
    backlink=nullptr;
    computeEndOfStepAccelerations = true;
    computeMassMatrixInversePerBody = false;
    eliminateConstraints = true;
    useLieGroupIntegration = true;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "ExplicitIntegrationSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "computeEndOfStepAccelerations = " << computeEndOfStepAccelerations << "\n";
    os << indent << "computeMassMatrixInversePerBody = " << computeMassMatrixInversePerBody << "\n";
    os << indent << "eliminateConstraints = " << eliminateConstraints << "\n";
    os << indent << "useLieGroupIntegration = " << useLieGroupIntegration << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const ExplicitIntegrationSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        ExplicitIntegrationSettingsDeprecated
* @brief        The settings of the explicit solvers as they were named up to Exudyn 1.11: each forwards to its place in simulationSettings.timeIntegration, with a DeprecationWarning.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class ExplicitIntegrationSettingsDeprecated // AUTO: 
{
private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  ExplicitIntegrationSettingsDeprecated()
  {
    backlink=nullptr;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.explicit.computeEndOfStepAccelerations
  void PySetComputeEndOfStepAccelerations(const bool& computeEndOfStepAccelerationsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.explicit.computeEndOfStepAccelerations
  bool PyGetComputeEndOfStepAccelerations() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.explicit.computeMassMatrixInversePerBody
  void PySetComputeMassMatrixInversePerBody(const bool& computeMassMatrixInversePerBodyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.explicit.computeMassMatrixInversePerBody
  bool PyGetComputeMassMatrixInversePerBody() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.solverType
  void PySetDynamicSolverType(const DynamicSolverType& solverTypeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.solverType
  DynamicSolverType PyGetDynamicSolverType() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.explicit.eliminateConstraints
  void PySetEliminateConstraints(const bool& eliminateConstraintsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.explicit.eliminateConstraints
  bool PyGetEliminateConstraints() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.explicit.useLieGroupIntegration
  void PySetUseLieGroupIntegration(const bool& useLieGroupIntegrationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.explicit.useLieGroupIntegration
  bool PyGetUseLieGroupIntegration() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "ExplicitIntegrationSettingsDeprecated" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
  }

  friend std::ostream& operator<<(std::ostream& os, const ExplicitIntegrationSettingsDeprecated& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        RealtimeSettings
* @brief        Simulation in realtime: the time integration waits until the CPU time has reached the simulation time.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class RealtimeSettings // AUTO: 
{
public: // AUTO: 
  bool active;                                    //!< AUTO: True: simulate in realtime; the solver waits for computation of the next step until the CPU time reached the simulation time; if the simulation is slower than realtime, it simply continues
  Real factor;                                    //!< AUTO: must be > 0; if active=True, this factor is used to make the simulation slower than realtime (factor < 1) or faster than realtime (factor > 1); a change during the simulation, e.g. by a slider or a user function, acts from then on, the time simulated so far stays
  Index waitMicroseconds;                         //!< AUTO: must be > 0; if active=True, a loop runs which waits waitMicroseconds until checking again if the realtime is reached; using larger values leads to less CPU usage but less accurate realtime accuracy; smaller values (< 1000) increase CPU usage but improve realtime accuracy

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  RealtimeSettings()
  {
    backlink=nullptr;
    active = false;
    factor = 1;
    waitMicroseconds = 1000;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "RealtimeSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "active = " << active << "\n";
    os << indent << "factor = " << factor << "\n";
    os << indent << "waitMicroseconds = " << waitMicroseconds << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const RealtimeSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        TimeIntegrationSettings
* @brief        General parameters used in time integration; specific parameters are provided in the according solver settings, e.g. for generalizedAlpha.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class TimeIntegrationSettings // AUTO: 
{
public: // AUTO: 
  DiscontinuousSettings discontinuous;            //!< AUTO: parameters for treatment of discontinuities
  ExplicitIntegrationSettings explicitSettings;   //!< AUTO: special parameters for explicit time integration
  ExplicitIntegrationSettingsDeprecated explicitIntegration;//!< AUTO: DEPRECATED; Instead use deprecated, use timeIntegration.explicit and timeIntegration.solverType
  GeneralizedAlphaSettings generalizedAlpha;      //!< AUTO: parameters for generalized-alpha, implicit trapezoidal rule or Newmark (options only apply for these methods)
  NewtonSettings newton;                          //!< AUTO: parameters for Newton method; used for implicit time integration methods only; the modified Newton method is the default here
  RealtimeSettings realtime;                      //!< AUTO: simulation in realtime
  Real absoluteTolerance;                         //!< AUTO: must be >= 0; \f$a_{tol}\f$: if automaticStepSize=True, absolute tolerance for the error control; must fulfill \f$a_{tol} > 0\f$; see [](#sec-explicitsolver)
  bool adaptiveStep;                              //!< AUTO: True: the step size may be reduced if step fails; no automatic stepsize control
  Real adaptiveStepDecrease;                      //!< AUTO: must be >= 0; Multiplicative factor (MUST BE: 0 < factor < 1) for step size to decrese due to discontinuousIteration or Newton errors
  Real adaptiveStepIncrease;                      //!< AUTO: must be >= 0; Multiplicative factor (MUST BE > 1) for step size to increase after previous step reduction due to discontinuousIteration or Newton errors
  Index adaptiveStepRecoveryIterations;           //!< AUTO: must be >= 0; Number of max. (Newton iterations + discontinuous iterations) at which a step increase is considered; in order to immediately increase steps after reduction, chose a high value
  Index adaptiveStepRecoverySteps;                //!< AUTO: must be >= 0; Number of steps needed after which steps will be increased after previous step reduction due to discontinuousIteration or Newton errors
  bool automaticStepSize;                         //!< AUTO: True: for specific integrators with error control (e.g., DOPRI5), compute automatic step size based on error estimation; False: constant step size (step may be reduced if adaptiveStep=True); the maximum stepSize reads \f$h = h_{max} = \frac{t_{end} - t_{start}}{n_{steps}}\f$
  Index computeLoadsJacobian;                     //!< AUTO: must be >= 0; 0:  jacobian of loads not considered (may lead to slow convergence or Newton failure); 1: in case of implicit integrators, compute (numerical) Jacobian of ODE2 and ODE1 coordinates for loads, causing additional computational costs; this is advantageous in cases where loads are related nonlinearly to coordinates; 2: also compute ODE2_t dependencies for jacobian; note that computeLoadsJacobian has no effect in case of doSystemWideDifferentiation, as this anyway includes all load dependencies
  Real endTime;                                   //!< AUTO: must be >= 0; \f$t_{end}\f$: end time of time integration
  std::string errorEstimate;                      //!< AUTO: the error estimate of the automatic step size of the implicit Runge-Kutta solvers (TrapezoidalGGL, LobattoIIIA4, LobattoIIIC4GGL, Radau3, Radau5): 'oneStep', against the trapezoidal rule of the first and the last stage, of order 3; 'twoSteps', the quadrature of the method against the polynomial through the stage velocities of the previous and this step, of the order of the method; 'default', twoSteps for the Runge-Kutta methods and oneStep for TrapezoidalGGL; the argument errorEstimate of the solvers of exudyn.symbolics.advancedSolvers
  Real initialStepSize;                           //!< AUTO: must be >= 0; \f$h_{init}\f$: if automaticStepSize=True, initial step size; if initialStepSize==0, max. stepSize, which is (endTime-startTime)/numberOfSteps, is used as initial guess; a good choice of initialStepSize may help the solver to start up faster.
  Real minimumStepSize;                           //!< AUTO: must be > 0; \f$h_{min}\f$: if automaticStepSize=True or adaptiveStep=True: lower limit of time step size, before integrator stops with adaptiveStep; lower limit of automaticStepSize control (continues but raises warning)
  Real numberOfSteps;                             //!< AUTO: must be > 0; \f$n_{steps}\f$: number of steps in time integration; (maximum) stepSize \f$h\f$ is computed from \f$h = \frac{t_{end} - t_{start}}{n_{steps}}\f$; for automatic stepsize control, this stepSize is the maximum steps size, \f$h_{max} = h\f$; numberOfSteps can also be a float type, but must be close to an integer (relative tolerance \f$100\cdot\varepsilon\f$) as it is silently rounded to int
  Real relativeTolerance;                         //!< AUTO: must be >= 0; \f$r_{tol}\f$: if automaticStepSize=True, relative tolerance for the error control; must fulfill \f$r_{tol} \ge 0\f$; see [](#sec-explicitsolver)
  bool reuseConstantMassMatrix;                   //!< AUTO: True: does not recompute constant mass matrices (e.g. of some finite elements, mass points, etc.); if False, it always recomputes the mass matrix (e.g. needed, if user changes mass parameters via Python)
  DynamicSolverType solverType;                   //!< AUTO: the solver of mbs.SolveDynamic(...): an implicit one (GeneralizedAlpha, TrapezoidalIndex2, ...) or an explicit one (DOPRI5, ExplicitEuler, RK44, ...), see DynamicSolverType, [](#sec-dynamicsolvertype); the argument solverType of mbs.SolveDynamic, if given, takes its place for that run
  Real startTime;                                 //!< AUTO: must be >= 0; \f$t_{start}\f$: start time of time integration (usually set to zero)
  Index stepInformation;                          //!< AUTO: must be >= 0; add up the following binary flags: 0 ... show only step time, 1 ... show time to go, 2 ... show newton iterations (Nit) per step or period, 4 ... show Newton jacobians (jac) per step or period, 8 ... show discontinuous iterations (Dit) per step or period, 16 ... show step size (dt), 32 ... show CPU time spent; 64 ... show adaptive step reduction warnings; 128 ... show step increase information; 1024 ... show every time step; time is usually shown in fractions of seconds (s), hours (h), or days
  Real stepSizeMaxIncrease;                       //!< AUTO: must be >= 0; \f$f_{maxInc}\f$: if automaticStepSize=True, maximum increase of step size per step, see [](#sec-explicitsolver); make this factor smaller (but \f$> 1\f$) if too many rejected steps
  Real stepSizeSafety;                            //!< AUTO: must be >= 0; \f$r_{sfty}\f$: if automaticStepSize=True, a safety factor added to estimated optimal step size, in order to prevent from many rejected steps, see [](#sec-explicitsolver). Make this factor smaller if many steps are rejected.
  Index verboseMode;                              //!< AUTO: must be >= 0; 0 ... no output, 1 ... show short step information every 2 seconds (every 30 seconds after 1 hour CPU time), 2 ... show every step information, 3 ... show also solution vector, 4 ... show also mass matrix and jacobian (implicit methods), 5 ... show also Jacobian inverse (implicit methods)
  Index verboseModeFile;                          //!< AUTO: must be >= 0; same behaviour as verboseMode, but outputs all solver information to file

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  TimeIntegrationSettings()
  {
    backlink=nullptr;
    absoluteTolerance = 1e-8;
    adaptiveStep = true;
    adaptiveStepDecrease = 0.5;
    adaptiveStepIncrease = 2;
    adaptiveStepRecoveryIterations = 7;
    adaptiveStepRecoverySteps = 10;
    automaticStepSize = true;
    computeLoadsJacobian = 0;
    endTime = 1;
    errorEstimate = "default";
    initialStepSize = 0;
    minimumStepSize = 1e-8;
    numberOfSteps = 100;
    relativeTolerance = 1e-8;
    reuseConstantMassMatrix = true;
    solverType = DynamicSolverType::GeneralizedAlpha;
    startTime = 0;
    stepInformation = 67;
    stepSizeMaxIncrease = 2;
    stepSizeSafety = 0.9;
    verboseMode = 0;
    verboseModeFile = 0;
    newton.useModifiedNewton = true;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    discontinuous.Init(backlinkInit);
    explicitSettings.Init(backlinkInit);
    explicitIntegration.Init(backlinkInit);
    generalizedAlpha.Init(backlinkInit);
    newton.Init(backlinkInit);
    realtime.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.realtime.factor
  void PySetRealtimeFactor(const Real& factorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.realtime.factor
  Real PyGetRealtimeFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.realtime.waitMicroseconds
  void PySetRealtimeWaitMicroseconds(const Index& waitMicrosecondsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.realtime.waitMicroseconds
  Index PyGetRealtimeWaitMicroseconds() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use timeIntegration.realtime.active
  void PySetSimulateInRealtime(const bool& activeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use timeIntegration.realtime.active
  bool PyGetSimulateInRealtime() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "TimeIntegrationSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "absoluteTolerance = " << absoluteTolerance << "\n";
    os << indent << "adaptiveStep = " << adaptiveStep << "\n";
    os << indent << "adaptiveStepDecrease = " << adaptiveStepDecrease << "\n";
    os << indent << "adaptiveStepIncrease = " << adaptiveStepIncrease << "\n";
    os << indent << "adaptiveStepRecoveryIterations = " << adaptiveStepRecoveryIterations << "\n";
    os << indent << "adaptiveStepRecoverySteps = " << adaptiveStepRecoverySteps << "\n";
    os << indent << "automaticStepSize = " << automaticStepSize << "\n";
    os << indent << "computeLoadsJacobian = " << computeLoadsJacobian << "\n";
    os << indent << "endTime = " << endTime << "\n";
    os << indent << "errorEstimate = " << errorEstimate << "\n";
    os << indent << "initialStepSize = " << initialStepSize << "\n";
    os << indent << "minimumStepSize = " << minimumStepSize << "\n";
    os << indent << "numberOfSteps = " << numberOfSteps << "\n";
    os << indent << "relativeTolerance = " << relativeTolerance << "\n";
    os << indent << "reuseConstantMassMatrix = " << reuseConstantMassMatrix << "\n";
    os << indent << "solverType = " << solverType << "\n";
    os << indent << "startTime = " << startTime << "\n";
    os << indent << "stepInformation = " << stepInformation << "\n";
    os << indent << "stepSizeMaxIncrease = " << stepSizeMaxIncrease << "\n";
    os << indent << "stepSizeSafety = " << stepSizeSafety << "\n";
    os << indent << "verboseMode = " << verboseMode << "\n";
    os << indent << "verboseModeFile = " << verboseModeFile << "\n";
    os << indent << "discontinuous:\n";
    (discontinuous).PrintMembers(os, indent + "  ");
    os << indent << "explicit:\n";
    (explicitSettings).PrintMembers(os, indent + "  ");
    os << indent << "generalizedAlpha:\n";
    (generalizedAlpha).PrintMembers(os, indent + "  ");
    os << indent << "newton:\n";
    (newton).PrintMembers(os, indent + "  ");
    os << indent << "realtime:\n";
    (realtime).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const TimeIntegrationSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        StaticSolverSettings
* @brief        Settings for static solver linear or nonlinear (Newton).
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class StaticSolverSettings // AUTO: 
{
public: // AUTO: 
  DiscontinuousSettings discontinuous;            //!< AUTO: parameters for treatment of discontinuities
  NewtonSettings newton;                          //!< AUTO: parameters for Newton method (e.g. in static solver or time integration)
  bool adaptiveStep;                              //!< AUTO: True: use step reduction if step fails; False: fixed step size
  Real adaptiveStepDecrease;                      //!< AUTO: must be >= 0; Multiplicative factor (MUST BE: 0 < factor < 1) for step size to decrese due to discontinuousIteration or Newton errors
  Real adaptiveStepIncrease;                      //!< AUTO: must be >= 0; Multiplicative factor (MUST BE > 1) for step size to increase after previous step reduction due to discontinuousIteration or Newton errors
  Index adaptiveStepRecoveryIterations;           //!< AUTO: must be >= 0; Number of max. (Newton iterations + discontinuous iterations) at which a step increase is considered; in order to immediately increase steps after reduction, chose a high value
  Index adaptiveStepRecoverySteps;                //!< AUTO: must be >= 0; Number of steps needed after which steps will be increased after previous step reduction due to discontinuousIteration or Newton errors
  bool computeLoadsJacobian;                      //!< AUTO: True: compute (currently numerical) Jacobian for loads, causing additional computational costs; this is advantageous in cases where loads are related nonlinearly to coordinates; False: jacobian of loads not considered (may lead to slow convergence or Newton failure); note that computeLoadsJacobian has no effect in case of doSystemWideDifferentiation, as this anyway includes all load dependencies
  bool constrainODE1Coordinates;                  //!< AUTO: True: the ODE1 coordinates are held at their initial values; False: the ODE1 coordinates are solved for the steady state of their equations, \f$\dot \mathbf{y} = \mathbf{0}\f$, as the temperatures of the heat equation; this needs ODE1 equations that depend on their coordinates, otherwise the Jacobian is singular
  Real loadStepDuration;                          //!< AUTO: must be > 0; quasi-time for all load steps (added to current time in load steps)
  bool loadStepGeometric;                         //!< AUTO: if loadStepGeometric=false, the load steps are incremental (arithmetic series, e.g. 0.1,0.2,0.3,...); if true, the load steps are increased in a geometric series, e.g. for \f$n=8\f$ numberOfLoadSteps and \f$d = 1000\f$ loadStepGeometricRange, it follows: \f$1000^{1/8}/1000=0.00237\f$, \f$1000^{2/8}/1000=0.00562\f$, \f$1000^{3/8}/1000=0.0133\f$, ..., \f$1000^{7/8}/1000=0.422\f$, \f$1000^{8/8}/1000=1\f$
  Real loadStepGeometricRange;                    //!< AUTO: must be > 0; if loadStepGeometric=true, the load steps are increased in a geometric series, see loadStepGeometric
  Real loadStepStart;                             //!< AUTO: must be >= 0; a quasi time, which can be used for the output (first column) as well as for time-dependent forces; quasi-time is increased in every step i by loadStepDuration/numberOfLoadSteps; loadStepTime = loadStepStart + i*loadStepDuration/numberOfLoadSteps, but loadStepStart untouched ==> increment by user
  Real minimumStepSize;                           //!< AUTO: must be > 0; lower limit of step size, before nonlinear solver stops
  Index numberOfLoadSteps;                        //!< AUTO: must be > 0; number of load steps; if numberOfLoadSteps=1, no load steps are used and full forces are applied at once
  Real stabilizerODE2term;                        //!< AUTO: must be >= 0; add mass-proportional stabilizer term in ABRV:ODE2 part of jacobian for stabilization (scaled ), e.g. of badly conditioned problems; the diagnoal terms are scaled with \f$stabilizer = (1-loadStepFactor^2)\f$, and go to zero at the end of all load steps: \f$loadStepFactor=1\f$ -> \f$stabilizer = 0\f$
  Index stepInformation;                          //!< AUTO: must be >= 0; add up the following binary flags: 0 ... show only step time, 1 ... show time to go, 2 ... show newton iterations (Nit) per step or period, 4 ... show Newton jacobians (jac) per step or period, 8 ... show discontinuous iterations (Dit) per step or period, 16 ... show step size (dt), 32 ... show CPU time spent; 64 ... show adaptive step reduction warnings; 128 ... show step increase information; 1024 ... show every time step; time is usually shown in fractions of seconds (s), hours (h), or days
  bool useLoadFactor;                             //!< AUTO: True: compute a load factor \f$\in [0,1]\f$ from static step time; all loads are scaled by the load factor; False: loads are always scaled with 1 -- use this option if time dependent loads use a userFunction
  Index verboseMode;                              //!< AUTO: must be >= 0; 0 ... no output, 1 ... show errors and load steps, 2 ... show short Newton step information (error), 3 ... show also solution vector, 4 ... show also jacobian, 5 ... show also Jacobian inverse
  Index verboseModeFile;                          //!< AUTO: must be >= 0; same behaviour as verboseMode, but outputs all solver information to file

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  StaticSolverSettings()
  {
    backlink=nullptr;
    adaptiveStep = true;
    adaptiveStepDecrease = 0.25;
    adaptiveStepIncrease = 2;
    adaptiveStepRecoveryIterations = 7;
    adaptiveStepRecoverySteps = 4;
    computeLoadsJacobian = true;
    constrainODE1Coordinates = true;
    loadStepDuration = 1;
    loadStepGeometric = false;
    loadStepGeometricRange = 1000;
    loadStepStart = 0;
    minimumStepSize = 1e-8;
    numberOfLoadSteps = 1;
    stabilizerODE2term = 0;
    stepInformation = 67;
    useLoadFactor = true;
    verboseMode = 1;
    verboseModeFile = 0;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    discontinuous.Init(backlinkInit);
    newton.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use constrainODE1Coordinates
  void PySetConstrainODE1coordinates(const bool& constrainODE1CoordinatesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use constrainODE1Coordinates
  bool PyGetConstrainODE1coordinates() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "StaticSolverSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "adaptiveStep = " << adaptiveStep << "\n";
    os << indent << "adaptiveStepDecrease = " << adaptiveStepDecrease << "\n";
    os << indent << "adaptiveStepIncrease = " << adaptiveStepIncrease << "\n";
    os << indent << "adaptiveStepRecoveryIterations = " << adaptiveStepRecoveryIterations << "\n";
    os << indent << "adaptiveStepRecoverySteps = " << adaptiveStepRecoverySteps << "\n";
    os << indent << "computeLoadsJacobian = " << computeLoadsJacobian << "\n";
    os << indent << "constrainODE1Coordinates = " << constrainODE1Coordinates << "\n";
    os << indent << "loadStepDuration = " << loadStepDuration << "\n";
    os << indent << "loadStepGeometric = " << loadStepGeometric << "\n";
    os << indent << "loadStepGeometricRange = " << loadStepGeometricRange << "\n";
    os << indent << "loadStepStart = " << loadStepStart << "\n";
    os << indent << "minimumStepSize = " << minimumStepSize << "\n";
    os << indent << "numberOfLoadSteps = " << numberOfLoadSteps << "\n";
    os << indent << "stabilizerODE2term = " << stabilizerODE2term << "\n";
    os << indent << "stepInformation = " << stepInformation << "\n";
    os << indent << "useLoadFactor = " << useLoadFactor << "\n";
    os << indent << "verboseMode = " << verboseMode << "\n";
    os << indent << "verboseModeFile = " << verboseModeFile << "\n";
    os << indent << "discontinuous:\n";
    (discontinuous).PrintMembers(os, indent + "  ");
    os << indent << "newton:\n";
    (newton).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const StaticSolverSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        PardisoSettings
* @brief        The settings of Intel MKL PARDISO, linearSolver.solverType = exu.LinearSolverType.PardisoMKL: its fallback to SparseLU and its parameters; whether PARDISO is available: exudyn.special.solver.PardisoInfo().
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class PardisoSettings // AUTO: 
{
public: // AUTO: 
  bool fallback;                                  //!< AUTO: if True, a failed factorization or residual check of PARDISO falls back to SparseLU, for this matrix or, after maximumFallbacks, for the rest of the simulation, with a warning; if False, it raises an error
  Index maximumFallbacks;                         //!< AUTO: must be >= 0; the number of matrices that may fall back to SparseLU in a simulation: a matrix whose check fails is factorized and solved with SparseLU, the next one with PARDISO again; after this number the simulation continues with SparseLU; 0: the first fallback is for the rest of the simulation; the solver statistics count them as pardisoMatrixFallbacks
  IndexMap parameters;                            //!< AUTO: for experts: a dict {index: value} of entries of the parameter array iparm of PARDISO, written after pardisoinit and the defaults of Exudyn (iparm[1] = 0, the minimum degree ordering, and iparm[23] = 0, the one-level factorization, which were reliable on all Jacobians studied; iparm[7], the steps of iterative refinement in every solve, is 2 after a factorization with perturbed pivots and 0 otherwise, as two steps in every solve made a solve 2-4 times slower); assign a whole dict, as a change of a returned dict is lost

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  PardisoSettings()
  {
    backlink=nullptr;
    fallback = true;
    maximumFallbacks = 10;
    parameters = IndexMap();
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "PardisoSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "fallback = " << fallback << "\n";
    os << indent << "maximumFallbacks = " << maximumFallbacks << "\n";
    os << indent << "parameters = " << parameters << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const PardisoSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        EigenSparseSettings
* @brief        The settings of the sparse LU factorization of Eigen, linearSolver.solverType = exu.LinearSolverType.EigenSparse: the solve by rows and the experimental substitutions on the threads.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class EigenSparseSettings // AUTO: 
{
public: // AUTO: 
  bool levelSubstitution;                         //!< AUTO: experimental: if True, EigenSparse solves forward and backward with the rows of the factors of SparseLU (COLAMD) by their levels - the rows of a level depend only on rows of lower levels -, a level with at least levelSubstitutionMinimumWork nonzeros on the threads of parallel.numberOfThreads and the others serially; needs solveByRows; the solver statistics give levelsForward, levelsBackward and levelsParallel of the last factorization
  Real levelSubstitutionMinimumWork;              //!< AUTO: must be >= 0; the nonzeros of the rows of a level from which levelSubstitution solves it on the threads
  bool parallelSubstitution;                      //!< AUTO: experimental: if True, EigenSparse factorizes with a nested-dissection ordering (on the coordinates of the objects and the pattern of the Jacobian) and a diagonal pivot threshold of parallelSubstitutionPivotThreshold, and the forward and backward substitution run by the subtrees of the ordering on the threads of parallel.numberOfThreads; the substitution is 2-4 times faster than that of SparseLU, the factorization slower on several threads, so it pays with modified Newton and many solves per factorization; the solver statistics count the factorizations solved serially as parallelSubstitutionSerial, as a pivot coupled two subtrees or the factorization fell back to SparseLU
  Real parallelSubstitutionPivotThreshold;        //!< AUTO: must be >= 0; the diagonal pivot threshold of the factorization with parallelSubstitution: a diagonal entry is taken as pivot if its magnitude is at least this fraction of the largest in its column, which keeps the subtrees independent; the entries are not scaled, so the fraction depends on the coordinates: the slopes of ANCF elements of length h have diagonals about h times the entries of their positions
  Index parallelSubstitutionTreeDepth;            //!< AUTO: must be >= 0; experimental: the levels of the nested dissection of parallelSubstitution, at most 16; deeper levels give smaller subtrees and less fill for meshes; 0: about two subtrees per thread
  bool solveByRows;                               //!< AUTO: if True, EigenSparse copies the factors of SparseLU into rows after each factorization and solves forward and backward with them, which is about twice as fast as the supernodal solve of Eigen for the small supernodes of multibody systems; False: the solve of Eigen

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  EigenSparseSettings()
  {
    backlink=nullptr;
    levelSubstitution = false;
    levelSubstitutionMinimumWork = 2000;
    parallelSubstitution = false;
    parallelSubstitutionPivotThreshold = 1e-6;
    parallelSubstitutionTreeDepth = 0;
    solveByRows = true;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "EigenSparseSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "levelSubstitution = " << levelSubstitution << "\n";
    os << indent << "levelSubstitutionMinimumWork = " << levelSubstitutionMinimumWork << "\n";
    os << indent << "parallelSubstitution = " << parallelSubstitution << "\n";
    os << indent << "parallelSubstitutionPivotThreshold = " << parallelSubstitutionPivotThreshold << "\n";
    os << indent << "parallelSubstitutionTreeDepth = " << parallelSubstitutionTreeDepth << "\n";
    os << indent << "solveByRows = " << solveByRows << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const EigenSparseSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        LinearSolverSettings
* @brief        Settings for linear solver, both dense and sparse (Eigen).
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class LinearSolverSettings // AUTO: 
{
public: // AUTO: 
  EigenSparseSettings eigenSparse;                //!< AUTO: the settings of the sparse LU factorization of Eigen, solverType = exu.LinearSolverType.EigenSparse
  PardisoSettings pardiso;                        //!< AUTO: the settings of Intel MKL PARDISO, solverType = exu.LinearSolverType.PardisoMKL
  Real dropThreshold;                             //!< AUTO: must be >= 0; [ONLY for the sparse solvers] relative threshold for the entries of the Newton Jacobian: an entry whose magnitude is at most dropThreshold times the smaller of the largest magnitudes in its row and in its column is left out before the factorization; such entries are round-off of rotations and of numerical derivatives and cost fill-in; the solution is not changed, as the residual is computed exactly, only the convergence of the Newton iteration can be; 0: only exact zeros are left out
  bool ignoreSingularJacobian;                    //!< AUTO: [ONLY implemented for dense, Eigen matrix mode] False: standard way, fails if jacobian is singular; True: use Eigen's FullPivLU (thus only works with LinearSolverType.EigenDense) which handles over- and underdetermined systems; can often resolve redundant constraints, but MAY ALSO LEAD TO ERRONEOUS RESULTS!
  Index numberOfThreads;                          //!< AUTO: must be >= 0; [ONLY used by PardisoMKL so far] the threads of the factorization and the solves of the linear solver; 0: parallel.numberOfThreads
  Real pivotThreshold;                            //!< AUTO: must be >= 0; [ONLY available for EXUdense and EigenDense (FullPivot) solver] threshold for dense linear solver, can be used to detect close to singular solutions, setting this to, e.g., 1e-12; solver then reports on equations that are causing close to singularity
  Index refinementSteps;                          //!< AUTO: must be >= 0; [ONLY used by PardisoMKL so far] the steps of iterative refinement on the factorization (a solve with the residual each) when a checked solve is above residualTolerance; they stop when the residual is below the tolerance; a factorization with perturbed pivots typically gains a factor 50 per step; 0: none
  Index residualCheckPeriod;                      //!< AUTO: must be >= 0; [ONLY used by PardisoMKL so far] the residual of a solve is checked after the first factorization of a pattern and after every residualCheckPeriod-th factorization; 0: never; 1: every factorization
  Real residualTolerance;                         //!< AUTO: must be >= 0; [ONLY used by PardisoMKL so far] the relative residual |A x - b| / |b| of a checked solve above which it is refined (refinementSteps); a solve still above it falls back to SparseLU (pardiso.maximumFallbacks)
  bool reuseAnalyzedPattern;                      //!< AUTO: [ONLY for EigenSparse] True: the analysis of the pattern by SparseLU (the column ordering and the elimination tree, up to a third of the time of a factorization) is kept while the pattern of the Jacobian is the same, and computed again when it changes; as the analysis depends on the pattern only, the factors are the same as with a new analysis; False: every factorization analyzes the pattern
  bool scaleConstraints;                          //!< AUTO: True: the implicit solvers (static solver, generalized-alpha, Newmark, trapezoidal rule, implicit Runge-Kutta) scale the algebraic equations and the Lagrange multipliers in the Newton Jacobian by \f$s = 2^{\lfloor \log_2 \max_i |J_{ii}| \rfloor}\f$, the power of 2 of the largest diagonal entry of the ODE2 rows (the stiffness; in the dynamic solvers about \f$\mathbf{M} + \f[ta h^2 \mathbf{K}\f$), on top of the scaling by the step size, as constraint rows of order 1 against a stiffness of \f$10^{10}\f$ are otherwise met only to the round-off of the stiffness rows; the residual and the increment are scaled with it in the solve, exactly, as \f$s\f$ is a power of 2, so the Newton iteration solves the same equations; MainSolver.GetSystemJacobian() returns the scaled Jacobian; not applied with a system Jacobian user function; a Jacobian that is singular with the scaling, as with redundant constraints, is computed again without it for the rest of the run, as the unscaled factorization may still pass on round-off; False: the constraints are scaled by the step size only
  bool showCausingItems;                          //!< AUTO: False: no output, if solver fails; True: if redundant equations appear, they are resolved such that according solution variables are set to zero; in case of redundant constraints, this may help, but it may lead to erroneous behaviour; for static problems, this may suppress static motion or resolve problems in case of instabilities, but should in general be considered with care!
  LinearSolverType solverType;                    //!< AUTO: selection of numerical linear solver: exu.LinearSolverType.EXUdense (dense matrix inverse), exu.LinearSolverType.EigenSparse (sparse matrix LU-factorization), ... (enumeration type)

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  LinearSolverSettings()
  {
    backlink=nullptr;
    dropThreshold = 0;
    ignoreSingularJacobian = false;
    numberOfThreads = 0;
    pivotThreshold = 0;
    refinementSteps = 3;
    residualCheckPeriod = 1;
    residualTolerance = 1e-6;
    reuseAnalyzedPattern = true;
    scaleConstraints = true;
    showCausingItems = true;
    solverType = LinearSolverType::EXUdense;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    eigenSparse.Init(backlinkInit);
    pardiso.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "LinearSolverSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "dropThreshold = " << dropThreshold << "\n";
    os << indent << "ignoreSingularJacobian = " << ignoreSingularJacobian << "\n";
    os << indent << "numberOfThreads = " << numberOfThreads << "\n";
    os << indent << "pivotThreshold = " << pivotThreshold << "\n";
    os << indent << "refinementSteps = " << refinementSteps << "\n";
    os << indent << "residualCheckPeriod = " << residualCheckPeriod << "\n";
    os << indent << "residualTolerance = " << residualTolerance << "\n";
    os << indent << "reuseAnalyzedPattern = " << reuseAnalyzedPattern << "\n";
    os << indent << "scaleConstraints = " << scaleConstraints << "\n";
    os << indent << "showCausingItems = " << showCausingItems << "\n";
    os << indent << "solverType = " << solverType << "\n";
    os << indent << "eigenSparse:\n";
    (eigenSparse).PrintMembers(os, indent + "  ");
    os << indent << "pardiso:\n";
    (pardiso).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const LinearSolverSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        LinearSolverSettingsDeprecated
* @brief        The settings of the linear solver as they were named up to Exudyn 1.11: each forwards to its place in simulationSettings.linearSolver, with a DeprecationWarning.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class LinearSolverSettingsDeprecated // AUTO: 
{
private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  LinearSolverSettingsDeprecated()
  {
    backlink=nullptr;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use linearSolver.ignoreSingularJacobian
  void PySetIgnoreSingularJacobian(const bool& ignoreSingularJacobianInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use linearSolver.ignoreSingularJacobian
  bool PyGetIgnoreSingularJacobian() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use linearSolver.pivotThreshold
  void PySetPivotThreshold(const Real& pivotThresholdInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use linearSolver.pivotThreshold
  Real PyGetPivotThreshold() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use linearSolver.reuseAnalyzedPattern
  void PySetReuseAnalyzedPattern(const bool& reuseAnalyzedPatternInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use linearSolver.reuseAnalyzedPattern
  bool PyGetReuseAnalyzedPattern() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use linearSolver.showCausingItems
  void PySetShowCausingItems(const bool& showCausingItemsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use linearSolver.showCausingItems
  bool PyGetShowCausingItems() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "LinearSolverSettingsDeprecated" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
  }

  friend std::ostream& operator<<(std::ostream& os, const LinearSolverSettingsDeprecated& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        Parallel
* @brief        Settings for multithreaded computation: the number of threads, the limits from which the solver computes in parallel, and what the threads do during a factorization.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class Parallel // AUTO: 
{
public: // AUTO: 
  Index multithreadedLowerLimitJacobians;         //!< AUTO: must be > 0; compute jacobians (ODE2, AE, ...) multi-threaded; this is the limit number of according objects from which on parallelization is used; flag is copied into MainSystem internal flag at InitializeSolverData(...)
  Index multithreadedLowerLimitLoads;             //!< AUTO: must be > 0; compute loads multi-threaded; this is the limit number of loads from which on parallelization is used; flag is copied into MainSystem internal flag at InitializeSolverData(...)
  Index multithreadedLowerLimitMassMatrices;      //!< AUTO: must be > 0; compute bodies mass matrices multi-threaded; this is the limit number of bodies from which on parallelization is used; flag is copied into MainSystem internal flag at InitializeSolverData(...)
  Index multithreadedLowerLimitResiduals;         //!< AUTO: must be > 0; compute RHS vectors, AE, and reaction forces multi-threaded; this is the limit number of objects from which on parallelization is used; with fewer items in every list, the solver runs serially; 10 objects such as 5 rigid bodies with 5 connectors already pay on 4 threads; flag is copied into MainSystem internal flag at InitializeSolverData(...)
  Index numberOfThreads;                          //!< AUTO: must be > 0; number of threads used for parallel computation (1 == scalar processing); do not use more threads than available threads (in most cases it is good to restrict to the number of cores); currently, only one solver can be started with multithreading; if you use several mbs in parallel (co-simulation), you should use serial computing
  bool suspendWorkersDuringFactorization;         //!< AUTO: if True, the worker threads of a multithreaded simulation (numberOfThreads > 1) sleep on a condition variable while a sparse matrix of at least suspendWorkersMinimumSize unknowns is factorized, instead of spinning; this frees the cores for the threads of MKL PARDISO and for other processes, and the first parallel task after the factorization pays the wake-up of the threads
  Index suspendWorkersMinimumSize;                //!< AUTO: must be >= 0; the number of unknowns from which suspendWorkersDuringFactorization lets the workers sleep
  Index taskSplitMinItems;                        //!< AUTO: must be > 0; number of items from which on the tasks are split into subtasks (which slightly increases threading performance; this may be critical for smaller number of objects, should be roughly between 50 and 5000; flag is copied into MainSystem internal flag at InitializeSolverData(...)
  Index taskSplitTasksPerThread;                  //!< AUTO: must be > 0; this is the number of subtasks that every thread receives; minimum is 1, the maximum should not be larger than 100; this factor is 1 as long as the taskSplitMinItems is not reached; flag is copied into MainSystem internal flag at InitializeSolverData(...)
  bool useLoadBalancing;                          //!< AUTO: if True, parallel computation uses load balancing, which may give better performance in case of non-equilibrated loads; (mobile) Intel CPUs may perform better without load balancing

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  Parallel()
  {
    backlink=nullptr;
    multithreadedLowerLimitJacobians = 20;
    multithreadedLowerLimitLoads = 20;
    multithreadedLowerLimitMassMatrices = 20;
    multithreadedLowerLimitResiduals = 10;
    numberOfThreads = 1;
    suspendWorkersDuringFactorization = false;
    suspendWorkersMinimumSize = 1000;
    taskSplitMinItems = 50;
    taskSplitTasksPerThread = 16;
    useLoadBalancing = true;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use multithreadedLowerLimitJacobians
  void PySetMultithreadedLLimitJacobians(const Index& multithreadedLowerLimitJacobiansInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use multithreadedLowerLimitJacobians
  Index PyGetMultithreadedLLimitJacobians() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use multithreadedLowerLimitLoads
  void PySetMultithreadedLLimitLoads(const Index& multithreadedLowerLimitLoadsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use multithreadedLowerLimitLoads
  Index PyGetMultithreadedLLimitLoads() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use multithreadedLowerLimitMassMatrices
  void PySetMultithreadedLLimitMassMatrices(const Index& multithreadedLowerLimitMassMatricesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use multithreadedLowerLimitMassMatrices
  Index PyGetMultithreadedLLimitMassMatrices() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use multithreadedLowerLimitResiduals
  void PySetMultithreadedLLimitResiduals(const Index& multithreadedLowerLimitResidualsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use multithreadedLowerLimitResiduals
  Index PyGetMultithreadedLLimitResiduals() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "Parallel" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "multithreadedLowerLimitJacobians = " << multithreadedLowerLimitJacobians << "\n";
    os << indent << "multithreadedLowerLimitLoads = " << multithreadedLowerLimitLoads << "\n";
    os << indent << "multithreadedLowerLimitMassMatrices = " << multithreadedLowerLimitMassMatrices << "\n";
    os << indent << "multithreadedLowerLimitResiduals = " << multithreadedLowerLimitResiduals << "\n";
    os << indent << "numberOfThreads = " << numberOfThreads << "\n";
    os << indent << "suspendWorkersDuringFactorization = " << suspendWorkersDuringFactorization << "\n";
    os << indent << "suspendWorkersMinimumSize = " << suspendWorkersMinimumSize << "\n";
    os << indent << "taskSplitMinItems = " << taskSplitMinItems << "\n";
    os << indent << "taskSplitTasksPerThread = " << taskSplitTasksPerThread << "\n";
    os << indent << "useLoadBalancing = " << useLoadBalancing << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const Parallel& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        ShowSettings
* @brief        What the solvers show in the console at the end of solving.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class ShowSettings // AUTO: 
{
public: // AUTO: 
  bool computationTime;                           //!< AUTO: display computation time statistics at end of solving
  bool globalTimers;                              //!< AUTO: display global timer statistics at end of solving (e.g., for contact, but also for internal timings during development)
  bool statistics;                                //!< AUTO: display general computation information at end of time step (steps, iterations, function calls, step rejections, ...

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  ShowSettings()
  {
    backlink=nullptr;
    computationTime = false;
    globalTimers = true;
    statistics = false;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "ShowSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "computationTime = " << computationTime << "\n";
    os << indent << "globalTimers = " << globalTimers << "\n";
    os << indent << "statistics = " << statistics << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const ShowSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        KinematicSolverSettings
* @brief        Settings for the kinematic solver (MainSolverKinematic, mbs.SolveKinematic): the motion prescribed by the constraints with time functions at the time points \f$t_i = t_\mathrm{start} + i (t_\mathrm{end} - t_\mathrm{start}) / n\f$, \f$i = 0 \ldots n\f$ - the positions from the static equilibrium of all forces at rest, the velocities and accelerations as the time derivatives of this equilibrium, and the forces of the constraints with the inertia loads; the kinematic solver reads only these settings, linearSolver, parallel, solution and the general members of the simulation settings
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class KinematicSolverSettings // AUTO: 
{
public: // AUTO: 
  DiscontinuousSettings discontinuous;            //!< AUTO: parameters for the treatment of discontinuities, as in the static solver
  NewtonSettings newton;                          //!< AUTO: parameters of the Newton method of the positions; the defaults here are residualMode 1, the increment of the coordinates, as the residual of a model without forces is the violation of the constraints alone, and adaptInitialResidual False, so that the increments converge to absoluteTolerance also after a poor prediction, e.g. beyond a dead point
  bool computeAccelerations;                      //!< AUTO: True: the accelerations, and the Lagrange multipliers with the inertia loads (the inverse dynamics of the drives); False: the velocities only, and the Lagrange multipliers of the static equilibrium
  Real differenceTimeStep;                        //!< AUTO: must be > 0; the step \f$h\f$ (s) of the differences of the residual in time and along the path, of fourth order; a drive of the angular frequency \f$\omega\f$ gives a relative error of the accelerations of about \f$(\omega h)^4/90\f$, the round-off about \f$10^{-16}/h^2\f$ relative to the forces of the model
  Real endTime;                                   //!< AUTO: must be > 0; the last time point (s); larger than startTime
  Index numberOfSteps;                            //!< AUTO: must be > 0; the number \f$n\f$ of steps between startTime and endTime, on a fixed grid without step reduction: a step that has no solution (a dead point, a coordinate held by no constraint and no stiffness) stops the solver
  Real startTime;                                 //!< AUTO: must be >= 0; the first time point (s); the solver solves the state at startTime first, which assembles the initial configuration
  Index stepInformation;                          //!< AUTO: must be >= 0; the binary flags of staticSolver.stepInformation
  Index verboseMode;                              //!< AUTO: must be >= 0; 0 ... no output, 1 ... show errors and steps, 2 ... show short Newton step information (error), 3 ... show also solution vector, 4 ... show also jacobian, 5 ... show also Jacobian inverse
  Index verboseModeFile;                          //!< AUTO: must be >= 0; same behaviour as verboseMode, but outputs all solver information to file

private: // AUTO: 
  SimulationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  KinematicSolverSettings()
  {
    backlink=nullptr;
    computeAccelerations = true;
    differenceTimeStep = 0.001;
    endTime = 1;
    numberOfSteps = 100;
    startTime = 0;
    stepInformation = 67;
    verboseMode = 1;
    verboseModeFile = 0;
    newton.residualMode = 1;
    newton.adaptInitialResidual = false;
  };
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    discontinuous.Init(backlinkInit);
    newton.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "KinematicSolverSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "computeAccelerations = " << computeAccelerations << "\n";
    os << indent << "differenceTimeStep = " << differenceTimeStep << "\n";
    os << indent << "endTime = " << endTime << "\n";
    os << indent << "numberOfSteps = " << numberOfSteps << "\n";
    os << indent << "startTime = " << startTime << "\n";
    os << indent << "stepInformation = " << stepInformation << "\n";
    os << indent << "verboseMode = " << verboseMode << "\n";
    os << indent << "verboseModeFile = " << verboseModeFile << "\n";
    os << indent << "discontinuous:\n";
    (discontinuous).PrintMembers(os, indent + "  ");
    os << indent << "newton:\n";
    (newton).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const KinematicSolverSettings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        SimulationSettings
* @brief        General Settings for simulation; according settings for solution and solvers are given in subitems of this structure
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class SimulationSettings // AUTO: 
{
public: // AUTO: 
  KinematicSolverSettings kinematicSolver;        //!< AUTO: kinematic solver parameters
  LinearSolverSettings linearSolver;              //!< AUTO: linear solver parameters (used for dense and sparse solvers)
  LinearSolverSettingsDeprecated linearSolverSettings;//!< AUTO: DEPRECATED; Instead use deprecated, use linearSolver
  Parallel parallel;                              //!< AUTO: parameters for vectorized and parallelized (multi-threaded) computations
  ShowSettings show;                              //!< AUTO: what the solvers show in the console at the end of solving
  SolutionSettings solution;                      //!< AUTO: settings for solution files
  SolutionSettingsDeprecated solutionSettings;    //!< AUTO: DEPRECATED; Instead use deprecated, use solution
  StaticSolverSettings staticSolver;              //!< AUTO: static solver parameters
  TimeIntegrationSettings timeIntegration;        //!< AUTO: time integration parameters
  bool cleanUpMemory;                             //!< AUTO: True: solvers will free memory at exit (recommended for large systems); False: keep allocated memory for repeated computations to increase performance
  Index consolePrecision;                         //!< AUTO: must be >= 0; precision for floating point numbers written to the console, e.g. the values written by the solver; the precision of the solution and sensor files is solution.precision
  bool convergenceWarnings;                       //!< AUTO: True: at the start, the static solver and the implicit time integrators warn about a combination of the model and the settings that runs but likely converges badly, e.g. a LoadSurfacePressure with pressureMode Follower or BodyFixed or a LoadDistributed with a Centrifugal field while the solver does not compute the Jacobian of the loads (computeLoadsJacobian); the warning says what is wrong and what to set; False: no such warnings; see [](#sec-solver-convergencewarnings)
  bool pauseAfterEachStep;                        //!< AUTO: pause after every time step or static load step(user press SPACE)


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  SimulationSettings()
  {
    cleanUpMemory = false;
    consolePrecision = 6;
    convergenceWarnings = true;
    pauseAfterEachStep = false;
    Init(this);
  };
  //! AUTO: copy constructor: a copy links ITSELF, not the original (#2603)
  SimulationSettings(const SimulationSettings& other)
  {
    kinematicSolver = other.kinematicSolver;
    linearSolver = other.linearSolver;
    linearSolverSettings = other.linearSolverSettings;
    parallel = other.parallel;
    show = other.show;
    solution = other.solution;
    solutionSettings = other.solutionSettings;
    staticSolver = other.staticSolver;
    timeIntegration = other.timeIntegration;
    cleanUpMemory = other.cleanUpMemory;
    consolePrecision = other.consolePrecision;
    convergenceWarnings = other.convergenceWarnings;
    pauseAfterEachStep = other.pauseAfterEachStep;
    Init(this);
  }
  //! AUTO: copy assignment, for the same reason
  SimulationSettings& operator=(const SimulationSettings& other)
  {
    if (this != &other)
    {
      kinematicSolver = other.kinematicSolver;
      linearSolver = other.linearSolver;
      linearSolverSettings = other.linearSolverSettings;
      parallel = other.parallel;
      show = other.show;
      solution = other.solution;
      solutionSettings = other.solutionSettings;
      staticSolver = other.staticSolver;
      timeIntegration = other.timeIntegration;
      cleanUpMemory = other.cleanUpMemory;
      consolePrecision = other.consolePrecision;
      convergenceWarnings = other.convergenceWarnings;
      pauseAfterEachStep = other.pauseAfterEachStep;
      Init(this);
    }
    return *this;
  }
  void Init(SimulationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    kinematicSolver.Init(backlinkInit);
    linearSolver.Init(backlinkInit);
    linearSolverSettings.Init(backlinkInit);
    parallel.Init(backlinkInit);
    show.Init(backlinkInit);
    solution.Init(backlinkInit);
    solutionSettings.Init(backlinkInit);
    staticSolver.Init(backlinkInit);
    timeIntegration.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use show.computationTime
  void PySetDisplayComputationTime(const bool& computationTimeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use show.computationTime
  bool PyGetDisplayComputationTime() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use show.globalTimers
  void PySetDisplayGlobalTimers(const bool& globalTimersInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use show.globalTimers
  bool PyGetDisplayGlobalTimers() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use show.statistics
  void PySetDisplayStatistics(const bool& statisticsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use show.statistics
  bool PyGetDisplayStatistics() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use linearSolver.solverType
  void PySetLinearSolverType(const LinearSolverType& solverTypeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use linearSolver.solverType
  LinearSolverType PyGetLinearSolverType() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use consolePrecision
  void PySetOutputPrecision(const Index& consolePrecisionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use consolePrecision
  Index PyGetOutputPrecision() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "SimulationSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "cleanUpMemory = " << cleanUpMemory << "\n";
    os << indent << "consolePrecision = " << consolePrecision << "\n";
    os << indent << "convergenceWarnings = " << convergenceWarnings << "\n";
    os << indent << "pauseAfterEachStep = " << pauseAfterEachStep << "\n";
    os << indent << "kinematicSolver:\n";
    (kinematicSolver).PrintMembers(os, indent + "  ");
    os << indent << "linearSolver:\n";
    (linearSolver).PrintMembers(os, indent + "  ");
    os << indent << "parallel:\n";
    (parallel).PrintMembers(os, indent + "  ");
    os << indent << "show:\n";
    (show).PrintMembers(os, indent + "  ");
    os << indent << "solution:\n";
    (solution).PrintMembers(os, indent + "  ");
    os << indent << "staticSolver:\n";
    (staticSolver).PrintMembers(os, indent + "  ");
    os << indent << "timeIntegration:\n";
    (timeIntegration).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const SimulationSettings& object)
  {
    object.Print(os);
    return os;
  }

};




//! implementation:

inline void SolutionSettingsDeprecated::PySetAppendToFile(const bool& appendInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.appendToFile", "SimulationSettings parameter solutionSettings.appendToFile is deprecated! use solution.file.append instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.appendToFile is deprecated and forwards to solution.file.append, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.append= (const bool&)appendInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetAppendToFile() const { 
    PyDeprecated("simulationSettings", "solutionSettings.appendToFile", "SimulationSettings parameter solutionSettings.appendToFile is deprecated! use solution.file.append instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.appendToFile is deprecated and forwards to solution.file.append, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.append); 
    }

inline void SolutionSettingsDeprecated::PySetBinarySolutionFile(const bool& binaryInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.binarySolutionFile", "SimulationSettings parameter solutionSettings.binarySolutionFile is deprecated! use solution.file.binary instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.binarySolutionFile is deprecated and forwards to solution.file.binary, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.binary= (const bool&)binaryInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetBinarySolutionFile() const { 
    PyDeprecated("simulationSettings", "solutionSettings.binarySolutionFile", "SimulationSettings parameter solutionSettings.binarySolutionFile is deprecated! use solution.file.binary instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.binarySolutionFile is deprecated and forwards to solution.file.binary, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.binary); 
    }

inline void SolutionSettingsDeprecated::PySetCoordinatesSolutionFileName(const std::string& nameInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.coordinatesSolutionFileName", "SimulationSettings parameter solutionSettings.coordinatesSolutionFileName is deprecated! use solution.file.name instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.coordinatesSolutionFileName is deprecated and forwards to solution.file.name, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.name= (const std::string&)nameInit; 
    }
inline std::string SolutionSettingsDeprecated::PyGetCoordinatesSolutionFileName() const { 
    PyDeprecated("simulationSettings", "solutionSettings.coordinatesSolutionFileName", "SimulationSettings parameter solutionSettings.coordinatesSolutionFileName is deprecated! use solution.file.name instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.coordinatesSolutionFileName is deprecated and forwards to solution.file.name, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::string(backlink->solution.file.name); 
    }

inline void SolutionSettingsDeprecated::PySetExportAccelerations(const bool& accelerationsInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.exportAccelerations", "SimulationSettings parameter solutionSettings.exportAccelerations is deprecated! use solution.file.export.accelerations instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportAccelerations is deprecated and forwards to solution.file.export.accelerations, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.exportSettings.accelerations= (const bool&)accelerationsInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetExportAccelerations() const { 
    PyDeprecated("simulationSettings", "solutionSettings.exportAccelerations", "SimulationSettings parameter solutionSettings.exportAccelerations is deprecated! use solution.file.export.accelerations instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportAccelerations is deprecated and forwards to solution.file.export.accelerations, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.exportSettings.accelerations); 
    }

inline void SolutionSettingsDeprecated::PySetExportAlgebraicCoordinates(const bool& algebraicCoordinatesInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.exportAlgebraicCoordinates", "SimulationSettings parameter solutionSettings.exportAlgebraicCoordinates is deprecated! use solution.file.export.algebraicCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportAlgebraicCoordinates is deprecated and forwards to solution.file.export.algebraicCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.exportSettings.algebraicCoordinates= (const bool&)algebraicCoordinatesInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetExportAlgebraicCoordinates() const { 
    PyDeprecated("simulationSettings", "solutionSettings.exportAlgebraicCoordinates", "SimulationSettings parameter solutionSettings.exportAlgebraicCoordinates is deprecated! use solution.file.export.algebraicCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportAlgebraicCoordinates is deprecated and forwards to solution.file.export.algebraicCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.exportSettings.algebraicCoordinates); 
    }

inline void SolutionSettingsDeprecated::PySetExportDataCoordinates(const bool& dataCoordinatesInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.exportDataCoordinates", "SimulationSettings parameter solutionSettings.exportDataCoordinates is deprecated! use solution.file.export.dataCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportDataCoordinates is deprecated and forwards to solution.file.export.dataCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.exportSettings.dataCoordinates= (const bool&)dataCoordinatesInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetExportDataCoordinates() const { 
    PyDeprecated("simulationSettings", "solutionSettings.exportDataCoordinates", "SimulationSettings parameter solutionSettings.exportDataCoordinates is deprecated! use solution.file.export.dataCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportDataCoordinates is deprecated and forwards to solution.file.export.dataCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.exportSettings.dataCoordinates); 
    }

inline void SolutionSettingsDeprecated::PySetExportODE1Velocities(const bool& ODE1VelocitiesInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.exportODE1Velocities", "SimulationSettings parameter solutionSettings.exportODE1Velocities is deprecated! use solution.file.export.ODE1Velocities instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportODE1Velocities is deprecated and forwards to solution.file.export.ODE1Velocities, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.exportSettings.ODE1Velocities= (const bool&)ODE1VelocitiesInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetExportODE1Velocities() const { 
    PyDeprecated("simulationSettings", "solutionSettings.exportODE1Velocities", "SimulationSettings parameter solutionSettings.exportODE1Velocities is deprecated! use solution.file.export.ODE1Velocities instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportODE1Velocities is deprecated and forwards to solution.file.export.ODE1Velocities, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.exportSettings.ODE1Velocities); 
    }

inline void SolutionSettingsDeprecated::PySetExportVelocities(const bool& velocitiesInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.exportVelocities", "SimulationSettings parameter solutionSettings.exportVelocities is deprecated! use solution.file.export.velocities instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportVelocities is deprecated and forwards to solution.file.export.velocities, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.exportSettings.velocities= (const bool&)velocitiesInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetExportVelocities() const { 
    PyDeprecated("simulationSettings", "solutionSettings.exportVelocities", "SimulationSettings parameter solutionSettings.exportVelocities is deprecated! use solution.file.export.velocities instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.exportVelocities is deprecated and forwards to solution.file.export.velocities, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.exportSettings.velocities); 
    }

inline void SolutionSettingsDeprecated::PySetFlushFilesDOF(const Index& flushAboveCoordinatesInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.flushFilesDOF", "SimulationSettings parameter solutionSettings.flushFilesDOF is deprecated! use solution.file.flushAboveCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.flushFilesDOF is deprecated and forwards to solution.file.flushAboveCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.flushAboveCoordinates= (const Index&)flushAboveCoordinatesInit; 
    }
inline Index SolutionSettingsDeprecated::PyGetFlushFilesDOF() const { 
    PyDeprecated("simulationSettings", "solutionSettings.flushFilesDOF", "SimulationSettings parameter solutionSettings.flushFilesDOF is deprecated! use solution.file.flushAboveCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.flushFilesDOF is deprecated and forwards to solution.file.flushAboveCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->solution.file.flushAboveCoordinates); 
    }

inline void SolutionSettingsDeprecated::PySetFlushFilesImmediately(const bool& flushFilesImmediatelyInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.flushFilesImmediately", "SimulationSettings parameter solutionSettings.flushFilesImmediately is deprecated! use solution.flushFilesImmediately instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.flushFilesImmediately is deprecated and forwards to solution.flushFilesImmediately, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.flushFilesImmediately= (const bool&)flushFilesImmediatelyInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetFlushFilesImmediately() const { 
    PyDeprecated("simulationSettings", "solutionSettings.flushFilesImmediately", "SimulationSettings parameter solutionSettings.flushFilesImmediately is deprecated! use solution.flushFilesImmediately instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.flushFilesImmediately is deprecated and forwards to solution.flushFilesImmediately, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.flushFilesImmediately); 
    }

inline void SolutionSettingsDeprecated::PySetOutputPrecision(const Index& precisionInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.outputPrecision", "SimulationSettings parameter solutionSettings.outputPrecision is deprecated! use solution.precision instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.outputPrecision is deprecated and forwards to solution.precision, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.precision= (const Index&)precisionInit; 
    }
inline Index SolutionSettingsDeprecated::PyGetOutputPrecision() const { 
    PyDeprecated("simulationSettings", "solutionSettings.outputPrecision", "SimulationSettings parameter solutionSettings.outputPrecision is deprecated! use solution.precision instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.outputPrecision is deprecated and forwards to solution.precision, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->solution.precision); 
    }

inline void SolutionSettingsDeprecated::PySetRecordImagesInterval(const Real& recordImagesIntervalInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.recordImagesInterval", "SimulationSettings parameter solutionSettings.recordImagesInterval is deprecated! use solution.recordImagesInterval instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.recordImagesInterval is deprecated and forwards to solution.recordImagesInterval, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.recordImagesInterval= (const Real&)recordImagesIntervalInit; 
    }
inline Real SolutionSettingsDeprecated::PyGetRecordImagesInterval() const { 
    PyDeprecated("simulationSettings", "solutionSettings.recordImagesInterval", "SimulationSettings parameter solutionSettings.recordImagesInterval is deprecated! use solution.recordImagesInterval instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.recordImagesInterval is deprecated and forwards to solution.recordImagesInterval, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->solution.recordImagesInterval); 
    }

inline void SolutionSettingsDeprecated::PySetRestartFileName(const std::string& nameInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.restartFileName", "SimulationSettings parameter solutionSettings.restartFileName is deprecated! use solution.restart.name instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.restartFileName is deprecated and forwards to solution.restart.name, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.restart.name= (const std::string&)nameInit; 
    }
inline std::string SolutionSettingsDeprecated::PyGetRestartFileName() const { 
    PyDeprecated("simulationSettings", "solutionSettings.restartFileName", "SimulationSettings parameter solutionSettings.restartFileName is deprecated! use solution.restart.name instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.restartFileName is deprecated and forwards to solution.restart.name, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::string(backlink->solution.restart.name); 
    }

inline void SolutionSettingsDeprecated::PySetRestartWritePeriod(const Real& writePeriodInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.restartWritePeriod", "SimulationSettings parameter solutionSettings.restartWritePeriod is deprecated! use solution.restart.writePeriod instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.restartWritePeriod is deprecated and forwards to solution.restart.writePeriod, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.restart.writePeriod= (const Real&)writePeriodInit; 
    }
inline Real SolutionSettingsDeprecated::PyGetRestartWritePeriod() const { 
    PyDeprecated("simulationSettings", "solutionSettings.restartWritePeriod", "SimulationSettings parameter solutionSettings.restartWritePeriod is deprecated! use solution.restart.writePeriod instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.restartWritePeriod is deprecated and forwards to solution.restart.writePeriod, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->solution.restart.writePeriod); 
    }

inline void SolutionSettingsDeprecated::PySetSensorsAppendToFile(const bool& appendInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsAppendToFile", "SimulationSettings parameter solutionSettings.sensorsAppendToFile is deprecated! use solution.sensors.append instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsAppendToFile is deprecated and forwards to solution.sensors.append, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.sensors.append= (const bool&)appendInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetSensorsAppendToFile() const { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsAppendToFile", "SimulationSettings parameter solutionSettings.sensorsAppendToFile is deprecated! use solution.sensors.append instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsAppendToFile is deprecated and forwards to solution.sensors.append, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.sensors.append); 
    }

inline void SolutionSettingsDeprecated::PySetSensorsStoreAndWriteFiles(const bool& activeInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsStoreAndWriteFiles", "SimulationSettings parameter solutionSettings.sensorsStoreAndWriteFiles is deprecated! use solution.sensors.active instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsStoreAndWriteFiles is deprecated and forwards to solution.sensors.active, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.sensors.active= (const bool&)activeInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetSensorsStoreAndWriteFiles() const { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsStoreAndWriteFiles", "SimulationSettings parameter solutionSettings.sensorsStoreAndWriteFiles is deprecated! use solution.sensors.active instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsStoreAndWriteFiles is deprecated and forwards to solution.sensors.active, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.sensors.active); 
    }

inline void SolutionSettingsDeprecated::PySetSensorsWriteFileFooter(const bool& writeFooterInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsWriteFileFooter", "SimulationSettings parameter solutionSettings.sensorsWriteFileFooter is deprecated! use solution.sensors.writeFooter instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsWriteFileFooter is deprecated and forwards to solution.sensors.writeFooter, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.sensors.writeFooter= (const bool&)writeFooterInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetSensorsWriteFileFooter() const { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsWriteFileFooter", "SimulationSettings parameter solutionSettings.sensorsWriteFileFooter is deprecated! use solution.sensors.writeFooter instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsWriteFileFooter is deprecated and forwards to solution.sensors.writeFooter, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.sensors.writeFooter); 
    }

inline void SolutionSettingsDeprecated::PySetSensorsWriteFileHeader(const bool& writeHeaderInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsWriteFileHeader", "SimulationSettings parameter solutionSettings.sensorsWriteFileHeader is deprecated! use solution.sensors.writeHeader instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsWriteFileHeader is deprecated and forwards to solution.sensors.writeHeader, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.sensors.writeHeader= (const bool&)writeHeaderInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetSensorsWriteFileHeader() const { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsWriteFileHeader", "SimulationSettings parameter solutionSettings.sensorsWriteFileHeader is deprecated! use solution.sensors.writeHeader instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsWriteFileHeader is deprecated and forwards to solution.sensors.writeHeader, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.sensors.writeHeader); 
    }

inline void SolutionSettingsDeprecated::PySetSensorsWritePeriod(const Real& writePeriodInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsWritePeriod", "SimulationSettings parameter solutionSettings.sensorsWritePeriod is deprecated! use solution.sensors.writePeriod instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsWritePeriod is deprecated and forwards to solution.sensors.writePeriod, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.sensors.writePeriod= (const Real&)writePeriodInit; 
    }
inline Real SolutionSettingsDeprecated::PyGetSensorsWritePeriod() const { 
    PyDeprecated("simulationSettings", "solutionSettings.sensorsWritePeriod", "SimulationSettings parameter solutionSettings.sensorsWritePeriod is deprecated! use solution.sensors.writePeriod instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.sensorsWritePeriod is deprecated and forwards to solution.sensors.writePeriod, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->solution.sensors.writePeriod); 
    }

inline void SolutionSettingsDeprecated::PySetSolutionInformation(const std::string& informationInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.solutionInformation", "SimulationSettings parameter solutionSettings.solutionInformation is deprecated! use solution.file.information instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.solutionInformation is deprecated and forwards to solution.file.information, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.information= (const std::string&)informationInit; 
    }
inline std::string SolutionSettingsDeprecated::PyGetSolutionInformation() const { 
    PyDeprecated("simulationSettings", "solutionSettings.solutionInformation", "SimulationSettings parameter solutionSettings.solutionInformation is deprecated! use solution.file.information instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.solutionInformation is deprecated and forwards to solution.file.information, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::string(backlink->solution.file.information); 
    }

inline void SolutionSettingsDeprecated::PySetSolutionWritePeriod(const Real& writePeriodInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.solutionWritePeriod", "SimulationSettings parameter solutionSettings.solutionWritePeriod is deprecated! use solution.file.writePeriod instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.solutionWritePeriod is deprecated and forwards to solution.file.writePeriod, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.writePeriod= (const Real&)writePeriodInit; 
    }
inline Real SolutionSettingsDeprecated::PyGetSolutionWritePeriod() const { 
    PyDeprecated("simulationSettings", "solutionSettings.solutionWritePeriod", "SimulationSettings parameter solutionSettings.solutionWritePeriod is deprecated! use solution.file.writePeriod instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.solutionWritePeriod is deprecated and forwards to solution.file.writePeriod, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->solution.file.writePeriod); 
    }

inline void SolutionSettingsDeprecated::PySetSolverInformationFileName(const std::string& solverInformationFileNameInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.solverInformationFileName", "SimulationSettings parameter solutionSettings.solverInformationFileName is deprecated! use solution.solverInformationFileName instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.solverInformationFileName is deprecated and forwards to solution.solverInformationFileName, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.solverInformationFileName= (const std::string&)solverInformationFileNameInit; 
    }
inline std::string SolutionSettingsDeprecated::PyGetSolverInformationFileName() const { 
    PyDeprecated("simulationSettings", "solutionSettings.solverInformationFileName", "SimulationSettings parameter solutionSettings.solverInformationFileName is deprecated! use solution.solverInformationFileName instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.solverInformationFileName is deprecated and forwards to solution.solverInformationFileName, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::string(backlink->solution.solverInformationFileName); 
    }

inline void SolutionSettingsDeprecated::PySetWriteFileFooter(const bool& writeFooterInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.writeFileFooter", "SimulationSettings parameter solutionSettings.writeFileFooter is deprecated! use solution.file.writeFooter instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeFileFooter is deprecated and forwards to solution.file.writeFooter, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.writeFooter= (const bool&)writeFooterInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetWriteFileFooter() const { 
    PyDeprecated("simulationSettings", "solutionSettings.writeFileFooter", "SimulationSettings parameter solutionSettings.writeFileFooter is deprecated! use solution.file.writeFooter instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeFileFooter is deprecated and forwards to solution.file.writeFooter, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.writeFooter); 
    }

inline void SolutionSettingsDeprecated::PySetWriteFileHeader(const bool& writeHeaderInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.writeFileHeader", "SimulationSettings parameter solutionSettings.writeFileHeader is deprecated! use solution.file.writeHeader instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeFileHeader is deprecated and forwards to solution.file.writeHeader, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.writeHeader= (const bool&)writeHeaderInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetWriteFileHeader() const { 
    PyDeprecated("simulationSettings", "solutionSettings.writeFileHeader", "SimulationSettings parameter solutionSettings.writeFileHeader is deprecated! use solution.file.writeHeader instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeFileHeader is deprecated and forwards to solution.file.writeHeader, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.writeHeader); 
    }

inline void SolutionSettingsDeprecated::PySetWriteInitialValues(const bool& writeInitialValuesInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.writeInitialValues", "SimulationSettings parameter solutionSettings.writeInitialValues is deprecated! use solution.file.writeInitialValues instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeInitialValues is deprecated and forwards to solution.file.writeInitialValues, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.writeInitialValues= (const bool&)writeInitialValuesInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetWriteInitialValues() const { 
    PyDeprecated("simulationSettings", "solutionSettings.writeInitialValues", "SimulationSettings parameter solutionSettings.writeInitialValues is deprecated! use solution.file.writeInitialValues instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeInitialValues is deprecated and forwards to solution.file.writeInitialValues, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.writeInitialValues); 
    }

inline void SolutionSettingsDeprecated::PySetWriteRestartFile(const bool& writeInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.writeRestartFile", "SimulationSettings parameter solutionSettings.writeRestartFile is deprecated! use solution.restart.write instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeRestartFile is deprecated and forwards to solution.restart.write, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.restart.write= (const bool&)writeInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetWriteRestartFile() const { 
    PyDeprecated("simulationSettings", "solutionSettings.writeRestartFile", "SimulationSettings parameter solutionSettings.writeRestartFile is deprecated! use solution.restart.write instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeRestartFile is deprecated and forwards to solution.restart.write, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.restart.write); 
    }

inline void SolutionSettingsDeprecated::PySetWriteSolutionToFile(const bool& writeInit) { 
    PyDeprecated("simulationSettings", "solutionSettings.writeSolutionToFile", "SimulationSettings parameter solutionSettings.writeSolutionToFile is deprecated! use solution.file.write instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeSolutionToFile is deprecated and forwards to solution.file.write, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->solution.file.write= (const bool&)writeInit; 
    }
inline bool SolutionSettingsDeprecated::PyGetWriteSolutionToFile() const { 
    PyDeprecated("simulationSettings", "solutionSettings.writeSolutionToFile", "SimulationSettings parameter solutionSettings.writeSolutionToFile is deprecated! use solution.file.write instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("solutionSettings.writeSolutionToFile is deprecated and forwards to solution.file.write, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->solution.file.write); 
    }

inline void NumericalDifferentiationSettings::PySetForAE(const bool& dummyBoolInit) { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forAE", "SimulationSettings parameter numericalDifferentiation.forAE is deprecated and has no effect!");
    dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool NumericalDifferentiationSettings::PyGetForAE() const { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forAE", "SimulationSettings parameter numericalDifferentiation.forAE is deprecated and has no effect!");
    return bool(dummyBool); 
    }

inline void NumericalDifferentiationSettings::PySetForODE2(const bool& dummyBoolInit) { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forODE2", "SimulationSettings parameter numericalDifferentiation.forODE2 is deprecated and has no effect!");
    dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool NumericalDifferentiationSettings::PyGetForODE2() const { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forODE2", "SimulationSettings parameter numericalDifferentiation.forODE2 is deprecated and has no effect!");
    return bool(dummyBool); 
    }

inline void NumericalDifferentiationSettings::PySetForODE2Connectors(const bool& dummyBoolInit) { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forODE2Connectors", "SimulationSettings parameter numericalDifferentiation.forODE2Connectors is deprecated and has no effect!");
    dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool NumericalDifferentiationSettings::PyGetForODE2Connectors() const { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forODE2Connectors", "SimulationSettings parameter numericalDifferentiation.forODE2Connectors is deprecated and has no effect!");
    return bool(dummyBool); 
    }

inline void NumericalDifferentiationSettings::PySetForODE2connectors(const bool& dummyBoolInit) { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forODE2connectors", "SimulationSettings parameter numericalDifferentiation.forODE2connectors is deprecated and has no effect!");
    dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool NumericalDifferentiationSettings::PyGetForODE2connectors() const { 
    PyDeprecated("simulationSettings", "numericalDifferentiation.forODE2connectors", "SimulationSettings parameter numericalDifferentiation.forODE2connectors is deprecated and has no effect!");
    return bool(dummyBool); 
    }

inline void NewtonSettings::PySetNewtonResidualMode(const Index& residualModeInit) { 
    PyDeprecated("simulationSettings", "newton.newtonResidualMode", "SimulationSettings parameter newton.newtonResidualMode is deprecated! use newton.residualMode instead!");
    residualMode= (const Index&)residualModeInit; 
    }
inline Index NewtonSettings::PyGetNewtonResidualMode() const { 
    PyDeprecated("simulationSettings", "newton.newtonResidualMode", "SimulationSettings parameter newton.newtonResidualMode is deprecated! use newton.residualMode instead!");
    return Index(residualMode); 
    }

inline void NewtonSettings::PySetUseNewtonSolver(const bool& activeInit) { 
    PyDeprecated("simulationSettings", "newton.useNewtonSolver", "SimulationSettings parameter newton.useNewtonSolver is deprecated! use newton.active instead!");
    active= (const bool&)activeInit; 
    }
inline bool NewtonSettings::PyGetUseNewtonSolver() const { 
    PyDeprecated("simulationSettings", "newton.useNewtonSolver", "SimulationSettings parameter newton.useNewtonSolver is deprecated! use newton.active instead!");
    return bool(active); 
    }

inline void ExplicitIntegrationSettingsDeprecated::PySetComputeEndOfStepAccelerations(const bool& computeEndOfStepAccelerationsInit) { 
    PyDeprecated("simulationSettings", "explicitIntegration.computeEndOfStepAccelerations", "SimulationSettings parameter explicitIntegration.computeEndOfStepAccelerations is deprecated! use timeIntegration.explicit.computeEndOfStepAccelerations instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.computeEndOfStepAccelerations is deprecated and forwards to timeIntegration.explicit.computeEndOfStepAccelerations, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.explicitSettings.computeEndOfStepAccelerations= (const bool&)computeEndOfStepAccelerationsInit; 
    }
inline bool ExplicitIntegrationSettingsDeprecated::PyGetComputeEndOfStepAccelerations() const { 
    PyDeprecated("simulationSettings", "explicitIntegration.computeEndOfStepAccelerations", "SimulationSettings parameter explicitIntegration.computeEndOfStepAccelerations is deprecated! use timeIntegration.explicit.computeEndOfStepAccelerations instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.computeEndOfStepAccelerations is deprecated and forwards to timeIntegration.explicit.computeEndOfStepAccelerations, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->timeIntegration.explicitSettings.computeEndOfStepAccelerations); 
    }

inline void ExplicitIntegrationSettingsDeprecated::PySetComputeMassMatrixInversePerBody(const bool& computeMassMatrixInversePerBodyInit) { 
    PyDeprecated("simulationSettings", "explicitIntegration.computeMassMatrixInversePerBody", "SimulationSettings parameter explicitIntegration.computeMassMatrixInversePerBody is deprecated! use timeIntegration.explicit.computeMassMatrixInversePerBody instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.computeMassMatrixInversePerBody is deprecated and forwards to timeIntegration.explicit.computeMassMatrixInversePerBody, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.explicitSettings.computeMassMatrixInversePerBody= (const bool&)computeMassMatrixInversePerBodyInit; 
    }
inline bool ExplicitIntegrationSettingsDeprecated::PyGetComputeMassMatrixInversePerBody() const { 
    PyDeprecated("simulationSettings", "explicitIntegration.computeMassMatrixInversePerBody", "SimulationSettings parameter explicitIntegration.computeMassMatrixInversePerBody is deprecated! use timeIntegration.explicit.computeMassMatrixInversePerBody instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.computeMassMatrixInversePerBody is deprecated and forwards to timeIntegration.explicit.computeMassMatrixInversePerBody, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->timeIntegration.explicitSettings.computeMassMatrixInversePerBody); 
    }

inline void ExplicitIntegrationSettingsDeprecated::PySetDynamicSolverType(const DynamicSolverType& solverTypeInit) { 
    PyDeprecated("simulationSettings", "explicitIntegration.dynamicSolverType", "SimulationSettings parameter explicitIntegration.dynamicSolverType is deprecated! use timeIntegration.solverType instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.dynamicSolverType is deprecated and forwards to timeIntegration.solverType, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.solverType= (const DynamicSolverType&)solverTypeInit; 
    }
inline DynamicSolverType ExplicitIntegrationSettingsDeprecated::PyGetDynamicSolverType() const { 
    PyDeprecated("simulationSettings", "explicitIntegration.dynamicSolverType", "SimulationSettings parameter explicitIntegration.dynamicSolverType is deprecated! use timeIntegration.solverType instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.dynamicSolverType is deprecated and forwards to timeIntegration.solverType, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return DynamicSolverType(backlink->timeIntegration.solverType); 
    }

inline void ExplicitIntegrationSettingsDeprecated::PySetEliminateConstraints(const bool& eliminateConstraintsInit) { 
    PyDeprecated("simulationSettings", "explicitIntegration.eliminateConstraints", "SimulationSettings parameter explicitIntegration.eliminateConstraints is deprecated! use timeIntegration.explicit.eliminateConstraints instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.eliminateConstraints is deprecated and forwards to timeIntegration.explicit.eliminateConstraints, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.explicitSettings.eliminateConstraints= (const bool&)eliminateConstraintsInit; 
    }
inline bool ExplicitIntegrationSettingsDeprecated::PyGetEliminateConstraints() const { 
    PyDeprecated("simulationSettings", "explicitIntegration.eliminateConstraints", "SimulationSettings parameter explicitIntegration.eliminateConstraints is deprecated! use timeIntegration.explicit.eliminateConstraints instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.eliminateConstraints is deprecated and forwards to timeIntegration.explicit.eliminateConstraints, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->timeIntegration.explicitSettings.eliminateConstraints); 
    }

inline void ExplicitIntegrationSettingsDeprecated::PySetUseLieGroupIntegration(const bool& useLieGroupIntegrationInit) { 
    PyDeprecated("simulationSettings", "explicitIntegration.useLieGroupIntegration", "SimulationSettings parameter explicitIntegration.useLieGroupIntegration is deprecated! use timeIntegration.explicit.useLieGroupIntegration instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.useLieGroupIntegration is deprecated and forwards to timeIntegration.explicit.useLieGroupIntegration, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.explicitSettings.useLieGroupIntegration= (const bool&)useLieGroupIntegrationInit; 
    }
inline bool ExplicitIntegrationSettingsDeprecated::PyGetUseLieGroupIntegration() const { 
    PyDeprecated("simulationSettings", "explicitIntegration.useLieGroupIntegration", "SimulationSettings parameter explicitIntegration.useLieGroupIntegration is deprecated! use timeIntegration.explicit.useLieGroupIntegration instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("explicitIntegration.useLieGroupIntegration is deprecated and forwards to timeIntegration.explicit.useLieGroupIntegration, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->timeIntegration.explicitSettings.useLieGroupIntegration); 
    }

inline void TimeIntegrationSettings::PySetRealtimeFactor(const Real& factorInit) { 
    PyDeprecated("simulationSettings", "timeIntegration.realtimeFactor", "SimulationSettings parameter timeIntegration.realtimeFactor is deprecated! use timeIntegration.realtime.factor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("timeIntegration.realtimeFactor is deprecated and forwards to timeIntegration.realtime.factor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.realtime.factor= (const Real&)factorInit; 
    }
inline Real TimeIntegrationSettings::PyGetRealtimeFactor() const { 
    PyDeprecated("simulationSettings", "timeIntegration.realtimeFactor", "SimulationSettings parameter timeIntegration.realtimeFactor is deprecated! use timeIntegration.realtime.factor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("timeIntegration.realtimeFactor is deprecated and forwards to timeIntegration.realtime.factor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->timeIntegration.realtime.factor); 
    }

inline void TimeIntegrationSettings::PySetRealtimeWaitMicroseconds(const Index& waitMicrosecondsInit) { 
    PyDeprecated("simulationSettings", "timeIntegration.realtimeWaitMicroseconds", "SimulationSettings parameter timeIntegration.realtimeWaitMicroseconds is deprecated! use timeIntegration.realtime.waitMicroseconds instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("timeIntegration.realtimeWaitMicroseconds is deprecated and forwards to timeIntegration.realtime.waitMicroseconds, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.realtime.waitMicroseconds= (const Index&)waitMicrosecondsInit; 
    }
inline Index TimeIntegrationSettings::PyGetRealtimeWaitMicroseconds() const { 
    PyDeprecated("simulationSettings", "timeIntegration.realtimeWaitMicroseconds", "SimulationSettings parameter timeIntegration.realtimeWaitMicroseconds is deprecated! use timeIntegration.realtime.waitMicroseconds instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("timeIntegration.realtimeWaitMicroseconds is deprecated and forwards to timeIntegration.realtime.waitMicroseconds, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->timeIntegration.realtime.waitMicroseconds); 
    }

inline void TimeIntegrationSettings::PySetSimulateInRealtime(const bool& activeInit) { 
    PyDeprecated("simulationSettings", "timeIntegration.simulateInRealtime", "SimulationSettings parameter timeIntegration.simulateInRealtime is deprecated! use timeIntegration.realtime.active instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("timeIntegration.simulateInRealtime is deprecated and forwards to timeIntegration.realtime.active, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->timeIntegration.realtime.active= (const bool&)activeInit; 
    }
inline bool TimeIntegrationSettings::PyGetSimulateInRealtime() const { 
    PyDeprecated("simulationSettings", "timeIntegration.simulateInRealtime", "SimulationSettings parameter timeIntegration.simulateInRealtime is deprecated! use timeIntegration.realtime.active instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("timeIntegration.simulateInRealtime is deprecated and forwards to timeIntegration.realtime.active, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->timeIntegration.realtime.active); 
    }

inline void StaticSolverSettings::PySetConstrainODE1coordinates(const bool& constrainODE1CoordinatesInit) { 
    PyDeprecated("simulationSettings", "staticSolver.constrainODE1coordinates", "SimulationSettings parameter staticSolver.constrainODE1coordinates is deprecated! use staticSolver.constrainODE1Coordinates instead!");
    constrainODE1Coordinates= (const bool&)constrainODE1CoordinatesInit; 
    }
inline bool StaticSolverSettings::PyGetConstrainODE1coordinates() const { 
    PyDeprecated("simulationSettings", "staticSolver.constrainODE1coordinates", "SimulationSettings parameter staticSolver.constrainODE1coordinates is deprecated! use staticSolver.constrainODE1Coordinates instead!");
    return bool(constrainODE1Coordinates); 
    }

inline void LinearSolverSettingsDeprecated::PySetIgnoreSingularJacobian(const bool& ignoreSingularJacobianInit) { 
    PyDeprecated("simulationSettings", "linearSolverSettings.ignoreSingularJacobian", "SimulationSettings parameter linearSolverSettings.ignoreSingularJacobian is deprecated! use linearSolver.ignoreSingularJacobian instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.ignoreSingularJacobian is deprecated and forwards to linearSolver.ignoreSingularJacobian, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->linearSolver.ignoreSingularJacobian= (const bool&)ignoreSingularJacobianInit; 
    }
inline bool LinearSolverSettingsDeprecated::PyGetIgnoreSingularJacobian() const { 
    PyDeprecated("simulationSettings", "linearSolverSettings.ignoreSingularJacobian", "SimulationSettings parameter linearSolverSettings.ignoreSingularJacobian is deprecated! use linearSolver.ignoreSingularJacobian instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.ignoreSingularJacobian is deprecated and forwards to linearSolver.ignoreSingularJacobian, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->linearSolver.ignoreSingularJacobian); 
    }

inline void LinearSolverSettingsDeprecated::PySetPivotThreshold(const Real& pivotThresholdInit) { 
    PyDeprecated("simulationSettings", "linearSolverSettings.pivotThreshold", "SimulationSettings parameter linearSolverSettings.pivotThreshold is deprecated! use linearSolver.pivotThreshold instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.pivotThreshold is deprecated and forwards to linearSolver.pivotThreshold, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->linearSolver.pivotThreshold= (const Real&)pivotThresholdInit; 
    }
inline Real LinearSolverSettingsDeprecated::PyGetPivotThreshold() const { 
    PyDeprecated("simulationSettings", "linearSolverSettings.pivotThreshold", "SimulationSettings parameter linearSolverSettings.pivotThreshold is deprecated! use linearSolver.pivotThreshold instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.pivotThreshold is deprecated and forwards to linearSolver.pivotThreshold, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->linearSolver.pivotThreshold); 
    }

inline void LinearSolverSettingsDeprecated::PySetReuseAnalyzedPattern(const bool& reuseAnalyzedPatternInit) { 
    PyDeprecated("simulationSettings", "linearSolverSettings.reuseAnalyzedPattern", "SimulationSettings parameter linearSolverSettings.reuseAnalyzedPattern is deprecated! use linearSolver.reuseAnalyzedPattern instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.reuseAnalyzedPattern is deprecated and forwards to linearSolver.reuseAnalyzedPattern, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->linearSolver.reuseAnalyzedPattern= (const bool&)reuseAnalyzedPatternInit; 
    }
inline bool LinearSolverSettingsDeprecated::PyGetReuseAnalyzedPattern() const { 
    PyDeprecated("simulationSettings", "linearSolverSettings.reuseAnalyzedPattern", "SimulationSettings parameter linearSolverSettings.reuseAnalyzedPattern is deprecated! use linearSolver.reuseAnalyzedPattern instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.reuseAnalyzedPattern is deprecated and forwards to linearSolver.reuseAnalyzedPattern, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->linearSolver.reuseAnalyzedPattern); 
    }

inline void LinearSolverSettingsDeprecated::PySetShowCausingItems(const bool& showCausingItemsInit) { 
    PyDeprecated("simulationSettings", "linearSolverSettings.showCausingItems", "SimulationSettings parameter linearSolverSettings.showCausingItems is deprecated! use linearSolver.showCausingItems instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.showCausingItems is deprecated and forwards to linearSolver.showCausingItems, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->linearSolver.showCausingItems= (const bool&)showCausingItemsInit; 
    }
inline bool LinearSolverSettingsDeprecated::PyGetShowCausingItems() const { 
    PyDeprecated("simulationSettings", "linearSolverSettings.showCausingItems", "SimulationSettings parameter linearSolverSettings.showCausingItems is deprecated! use linearSolver.showCausingItems instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("linearSolverSettings.showCausingItems is deprecated and forwards to linearSolver.showCausingItems, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->linearSolver.showCausingItems); 
    }

inline void Parallel::PySetMultithreadedLLimitJacobians(const Index& multithreadedLowerLimitJacobiansInit) { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitJacobians", "SimulationSettings parameter parallel.multithreadedLLimitJacobians is deprecated! use parallel.multithreadedLowerLimitJacobians instead!");
    multithreadedLowerLimitJacobians= (const Index&)multithreadedLowerLimitJacobiansInit; 
    }
inline Index Parallel::PyGetMultithreadedLLimitJacobians() const { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitJacobians", "SimulationSettings parameter parallel.multithreadedLLimitJacobians is deprecated! use parallel.multithreadedLowerLimitJacobians instead!");
    return Index(multithreadedLowerLimitJacobians); 
    }

inline void Parallel::PySetMultithreadedLLimitLoads(const Index& multithreadedLowerLimitLoadsInit) { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitLoads", "SimulationSettings parameter parallel.multithreadedLLimitLoads is deprecated! use parallel.multithreadedLowerLimitLoads instead!");
    multithreadedLowerLimitLoads= (const Index&)multithreadedLowerLimitLoadsInit; 
    }
inline Index Parallel::PyGetMultithreadedLLimitLoads() const { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitLoads", "SimulationSettings parameter parallel.multithreadedLLimitLoads is deprecated! use parallel.multithreadedLowerLimitLoads instead!");
    return Index(multithreadedLowerLimitLoads); 
    }

inline void Parallel::PySetMultithreadedLLimitMassMatrices(const Index& multithreadedLowerLimitMassMatricesInit) { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitMassMatrices", "SimulationSettings parameter parallel.multithreadedLLimitMassMatrices is deprecated! use parallel.multithreadedLowerLimitMassMatrices instead!");
    multithreadedLowerLimitMassMatrices= (const Index&)multithreadedLowerLimitMassMatricesInit; 
    }
inline Index Parallel::PyGetMultithreadedLLimitMassMatrices() const { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitMassMatrices", "SimulationSettings parameter parallel.multithreadedLLimitMassMatrices is deprecated! use parallel.multithreadedLowerLimitMassMatrices instead!");
    return Index(multithreadedLowerLimitMassMatrices); 
    }

inline void Parallel::PySetMultithreadedLLimitResiduals(const Index& multithreadedLowerLimitResidualsInit) { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitResiduals", "SimulationSettings parameter parallel.multithreadedLLimitResiduals is deprecated! use parallel.multithreadedLowerLimitResiduals instead!");
    multithreadedLowerLimitResiduals= (const Index&)multithreadedLowerLimitResidualsInit; 
    }
inline Index Parallel::PyGetMultithreadedLLimitResiduals() const { 
    PyDeprecated("simulationSettings", "parallel.multithreadedLLimitResiduals", "SimulationSettings parameter parallel.multithreadedLLimitResiduals is deprecated! use parallel.multithreadedLowerLimitResiduals instead!");
    return Index(multithreadedLowerLimitResiduals); 
    }

inline void SimulationSettings::PySetDisplayComputationTime(const bool& computationTimeInit) { 
    PyDeprecated("simulationSettings", "displayComputationTime", "SimulationSettings parameter displayComputationTime is deprecated! use show.computationTime instead!");
    show.computationTime= (const bool&)computationTimeInit; 
    }
inline bool SimulationSettings::PyGetDisplayComputationTime() const { 
    PyDeprecated("simulationSettings", "displayComputationTime", "SimulationSettings parameter displayComputationTime is deprecated! use show.computationTime instead!");
    return bool(show.computationTime); 
    }

inline void SimulationSettings::PySetDisplayGlobalTimers(const bool& globalTimersInit) { 
    PyDeprecated("simulationSettings", "displayGlobalTimers", "SimulationSettings parameter displayGlobalTimers is deprecated! use show.globalTimers instead!");
    show.globalTimers= (const bool&)globalTimersInit; 
    }
inline bool SimulationSettings::PyGetDisplayGlobalTimers() const { 
    PyDeprecated("simulationSettings", "displayGlobalTimers", "SimulationSettings parameter displayGlobalTimers is deprecated! use show.globalTimers instead!");
    return bool(show.globalTimers); 
    }

inline void SimulationSettings::PySetDisplayStatistics(const bool& statisticsInit) { 
    PyDeprecated("simulationSettings", "displayStatistics", "SimulationSettings parameter displayStatistics is deprecated! use show.statistics instead!");
    show.statistics= (const bool&)statisticsInit; 
    }
inline bool SimulationSettings::PyGetDisplayStatistics() const { 
    PyDeprecated("simulationSettings", "displayStatistics", "SimulationSettings parameter displayStatistics is deprecated! use show.statistics instead!");
    return bool(show.statistics); 
    }

inline void SimulationSettings::PySetLinearSolverType(const LinearSolverType& solverTypeInit) { 
    PyDeprecated("simulationSettings", "linearSolverType", "SimulationSettings parameter linearSolverType is deprecated! use linearSolver.solverType instead!");
    linearSolver.solverType= (const LinearSolverType&)solverTypeInit; 
    }
inline LinearSolverType SimulationSettings::PyGetLinearSolverType() const { 
    PyDeprecated("simulationSettings", "linearSolverType", "SimulationSettings parameter linearSolverType is deprecated! use linearSolver.solverType instead!");
    return LinearSolverType(linearSolver.solverType); 
    }

inline void SimulationSettings::PySetOutputPrecision(const Index& consolePrecisionInit) { 
    PyDeprecated("simulationSettings", "outputPrecision", "SimulationSettings parameter outputPrecision is deprecated! use simulationSettings.consolePrecision instead!");
    consolePrecision= (const Index&)consolePrecisionInit; 
    }
inline Index SimulationSettings::PyGetOutputPrecision() const { 
    PyDeprecated("simulationSettings", "outputPrecision", "SimulationSettings parameter outputPrecision is deprecated! use simulationSettings.consolePrecision instead!");
    return Index(consolePrecision); 
    }

#endif //#ifdef include once...
