/** ***********************************************************************************************
* @class        CSensorBodyParameters
* @brief        Parameter class for CSensorBody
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

#ifndef CSENSORBODYPARAMETERS__H
#define CSENSORBODYPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CSensorBodyParameters
class CSensorBodyParameters // AUTO:
{
public: // AUTO:
    Index bodyNumber;                             //!< AUTO: body (=object) number to which sensor is attached to
    Vector3D localPosition;                       //!< AUTO: local (body-fixed) body position of sensor
    bool writeToFile;                             //!< AUTO: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''
    std::string fileName;                         //!< AUTO: directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist
    OutputVariableType outputVariableType;        //!< AUTO: OutputVariableType for sensor
    bool storeInternal;                           //!< AUTO: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available
    bool continuousRotation;                      //!< AUTO: true: with outputVariableType Rotation, each component continues the value of the last write of the sensor beyond \f$\pm\pi\f$, shifted by the multiple of \f$2\pi\f$ closest to it; the item must turn less than \f$\pi\f$ between two writes (`solution.sensors.writePeriod`), more than \f$0.9\pi\f$ gives a warning. A simulation starts again from the wrapped value, unless `solution.sensors.append` is set or `mbs.SetSensorContinuousReference` gave the value to continue from
    //! AUTO: default constructor with parameter initialization
    CSensorBodyParameters()
    {
        bodyNumber = EXUstd::InvalidIndex;
        localPosition = Vector3D({0.,0.,0.});
        writeToFile = true;
        fileName = "";
        outputVariableType = OutputVariableType::_None;
        storeInternal = false;
        continuousRotation = false;
    };
};


/** ***********************************************************************************************
* @class        CSensorBody
* @brief        A sensor attached to a body at a local position \f$\pLocB\f$, which measures one of the output variables of the body at that point.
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

//! AUTO: CSensorBody
class CSensorBody: public CSensor // AUTO:
{
protected: // AUTO:
    CSensorBodyParameters parameters; //! AUTO: contains all parameters for CSensorBody

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CSensorBodyParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CSensorBodyParameters& GetParameters() const { return parameters; }

    //! AUTO:  general access to object number
    virtual Index GetObjectNumber() const override
    {
        return parameters.bodyNumber;
    }

    //! AUTO:  change bodyNumber
    virtual void SetObjectNumber(Index bodyNumber) override
    {
        parameters.bodyNumber = bodyNumber;
    }

    //! AUTO:  return sensor type
    virtual SensorType GetType() const override
    {
        return SensorType::Body;
    }

    //! AUTO:  get local position
    Vector3D GetBodyLocalPosition() const
    {
        return parameters.localPosition;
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
