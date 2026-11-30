/** ***********************************************************************************************
* @class        CSensorNodeParameters
* @brief        Parameter class for CSensorNode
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

#ifndef CSENSORNODEPARAMETERS__H
#define CSENSORNODEPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"


//! AUTO: Parameters for class CSensorNodeParameters
class CSensorNodeParameters // AUTO:
{
public: // AUTO:
    Index nodeNumber;                             //!< AUTO: node number to which sensor is attached to
    bool writeToFile;                             //!< AUTO: True: write sensor output to file; flag is ignored (interpreted as False), if fileName=''
    std::string fileName;                         //!< AUTO: directory and file name for sensor file output; empty: no file is written; a relative name is placed in `exudyn.config.outputDirectory` if that is set; the directory is created if it does not exist
    OutputVariableType outputVariableType;        //!< AUTO: OutputVariableType for sensor
    bool storeInternal;                           //!< AUTO: true: store sensor data in memory (faster, but may consume large amounts of memory); false: internal storage not available
    bool continuousRotation;                      //!< AUTO: true: with outputVariableType Rotation, each component continues the value of the last write of the sensor beyond \f$\pm\pi\f$, shifted by the multiple of \f$2\pi\f$ closest to it; the item must turn less than \f$\pi\f$ between two writes (`solution.sensors.writePeriod`), more than \f$0.9\pi\f$ gives a warning. A simulation starts again from the wrapped value, unless `solution.sensors.append` is set or `mbs.SetSensorContinuousReference` gave the value to continue from
    //! AUTO: default constructor with parameter initialization
    CSensorNodeParameters()
    {
        nodeNumber = EXUstd::InvalidIndex;
        writeToFile = true;
        fileName = "";
        outputVariableType = OutputVariableType::_None;
        storeInternal = false;
        continuousRotation = false;
    };
};


/** ***********************************************************************************************
* @class        CSensorNode
* @brief        A sensor attached to a node, which measures one of the output variables of the node.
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

//! AUTO: CSensorNode
class CSensorNode: public CSensor // AUTO:
{
protected: // AUTO:
    CSensorNodeParameters parameters; //! AUTO: contains all parameters for CSensorNode

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CSensorNodeParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CSensorNodeParameters& GetParameters() const { return parameters; }

    //! AUTO:  general access to node number
    virtual Index GetNodeNumber() const override
    {
        return parameters.nodeNumber;
    }

    //! AUTO:  change nodeNumber
    virtual void SetNodeNumber(Index nodeNumber) override
    {
        parameters.nodeNumber = nodeNumber;
    }

    //! AUTO:  return sensor type
    virtual SensorType GetType() const override
    {
        return SensorType::Node;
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
