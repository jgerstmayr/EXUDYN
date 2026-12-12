/** ***********************************************************************************************
* @class        CSensorKinematicTreeParameters
* @brief        Parameter class for CSensorKinematicTree
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-12  20:57:29 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CSENSORKINEMATICTREEPARAMETERS__H
#define CSENSORKINEMATICTREEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CSensorKinematicTreeParameters
class CSensorKinematicTreeParameters // AUTO:
{
public: // AUTO:
    Index objectNumber;                           //!< AUTO: object number of KinematicTree to which sensor is attached to
    Index linkNumber;                             //!< AUTO: must be >= 0; number of link in KinematicTree to measure quantities
    Vector3D localPosition;                       //!< AUTO: local (link-fixed) position of sensor, defined in link (\f$n_l\f$) coordinate system
    bool writeToFile;                             //!< AUTO: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''
    std::string fileName;                         //!< AUTO: directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist
    OutputVariableType outputVariableType;        //!< AUTO: OutputVariableType for sensor
    bool storeInternal;                           //!< AUTO: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available
    StringList componentNames;                    //!< AUTO: names of the sensor values, one per value, as the legends of the scopes and `PlotSensor` show them, e.g. `['mu','h0','eps']`; empty: the names follow from the output variable, as X, Y, Z or [0], [1], ...; a number of names different from the number of values is an error at the start of a simulation
    bool jointReaction;                           //!< AUTO: for Force, Torque, ForceLocal and TorqueLocal: True: the force and torque the parent link, or the ground, transmits to the link through its joint; False: the external force and torque on the link, of the loads, connectors and constraints on its markers, its linkForces and linkTorques and gravity
    //! AUTO: default constructor with parameter initialization
    CSensorKinematicTreeParameters()
    {
        objectNumber = EXUstd::InvalidIndex;
        linkNumber = EXUstd::InvalidIndex;
        localPosition = Vector3D({0.,0.,0.});
        writeToFile = true;
        fileName = "";
        outputVariableType = OutputVariableType::_None;
        storeInternal = false;
        componentNames = StringList();
        jointReaction = true;
    };
};


/** ***********************************************************************************************
* @class        CSensorKinematicTree
* @brief        A sensor attached to a link \f$n_l\f$ of an ObjectKinematicTree at a local position \f$\pLocB\f$ in the frame of the link, which measures one of the output variables of the kinematic tree at that point.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

//! AUTO: CSensorKinematicTree
class CSensorKinematicTree: public CSensor // AUTO:
{
protected: // AUTO:
    CSensorKinematicTreeParameters parameters; //! AUTO: contains all parameters for CSensorKinematicTree

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CSensorKinematicTreeParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CSensorKinematicTreeParameters& GetParameters() const { return parameters; }

    //! AUTO:  general access to object number
    virtual Index GetObjectNumber() const override
    {
        return parameters.objectNumber;
    }

    //! AUTO:  change objectNumber
    virtual void SetObjectNumber(Index objectNumber) override
    {
        parameters.objectNumber = objectNumber;
    }

    //! AUTO:  return sensor type
    virtual SensorType GetType() const override
    {
        return SensorType::KinematicTree;
    }

    //! AUTO:  get local position
    Vector3D GetBodyLocalPosition() const
    {
        return parameters.localPosition;
    }

    //! AUTO:  general access to link number
    Index GetLinkNumber() const
    {
        return parameters.linkNumber;
    }

    //! AUTO:  get writeToFile flag
    virtual bool GetWriteToFileFlag() const override
    {
        return parameters.writeToFile;
    }

    //! AUTO:  get storeInternal flag
    virtual bool GetStoreInternalFlag() const override
    {
        return parameters.storeInternal;
    }

    //! AUTO:  get the names of the sensor values; empty if not given
    virtual StringList GetComponentNames() const override
    {
        return parameters.componentNames;
    }

    //! AUTO:  get file name
    virtual STDstring GetFileName() const override
    {
        return parameters.fileName;
    }

    //! AUTO:  get OutputVariableType
    virtual OutputVariableType GetOutputVariableType() const override
    {
        return parameters.outputVariableType;
    }

    //! AUTO:  main function to generate sensor output values
    virtual void GetSensorValues(const CSystemData& cSystemData, Vector& values, ConfigurationType configuration = ConfigurationType::Current) const override;

};



#endif //#ifdef include once...
