/** ***********************************************************************************************
* @class        CSensorObjectParameters
* @brief        Parameter class for CSensorObject
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-30  07:28:14 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CSENSOROBJECTPARAMETERS__H
#define CSENSOROBJECTPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CSensorObjectParameters
class CSensorObjectParameters // AUTO:
{
public: // AUTO:
    Index objectNumber;                           //!< AUTO: object (e.g. connector) number to which sensor is attached to
    bool writeToFile;                             //!< AUTO: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''
    std::string fileName;                         //!< AUTO: directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist
    OutputVariableType outputVariableType;        //!< AUTO: OutputVariableType for sensor
    bool storeInternal;                           //!< AUTO: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available
    bool continuousRotation;                      //!< AUTO: true: with outputVariableType Rotation, each component continues the value of the last write of the sensor beyond \f$\pm\pi\f$, shifted by the multiple of \f$2\pi\f$ closest to it; the item must turn less than \f$\pi\f$ between two writes (`solution.sensors.writePeriod`), more than \f$0.9\pi\f$ gives a warning. A simulation starts again from the wrapped value, unless `solution.sensors.append` is set or `mbs.SetSensorContinuousReference` gave the value to continue from
    //! AUTO: default constructor with parameter initialization
    CSensorObjectParameters()
    {
        objectNumber = EXUstd::InvalidIndex;
        writeToFile = true;
        fileName = "";
        outputVariableType = OutputVariableType::_None;
        storeInternal = false;
        continuousRotation = false;
    };
};


/** ***********************************************************************************************
* @class        CSensorObject
* @brief        A sensor attached to an object other than a body - a connector, a constraint, a joint - which measures one of the output variables of the object; a body is measured at a point, with SensorBody.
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

//! AUTO: CSensorObject
class CSensorObject: public CSensor // AUTO:
{
protected: // AUTO:
    CSensorObjectParameters parameters; //! AUTO: contains all parameters for CSensorObject

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CSensorObjectParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CSensorObjectParameters& GetParameters() const { return parameters; }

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
        return SensorType::Object;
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

    //! AUTO:  get continuousRotation flag
    virtual bool GetContinuousRotationFlag() const override
    {
        return parameters.continuousRotation;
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
