/** ***********************************************************************************************
* @class        CLoadDistributedParameters
* @brief        Parameter class for CLoadDistributed
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-10  23:24:24 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CLOADDISTRIBUTEDPARAMETERS__H
#define CLOADDISTRIBUTEDPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CLoadDistributedParameters
class CLoadDistributedParameters // AUTO:
{
public: // AUTO:
    Index markerNumber;                           //!< AUTO: marker's number to which load is applied: a MarkerBodyMass of a body that integrates the field, or a marker with a position
    DistributedLoadType distributedLoadType;      //!< AUTO: the field, see DistributedLoadType: Acceleration, Centrifugal, UserFunction or FrameMotion; the integers 0 to 3 are accepted as well
    Vector parameters;                            //!< AUTO: the constants of the field: 3 for Acceleration, 6 for Centrifugal, 12 for FrameMotion, any number for UserFunction, passed to loadUserFunction
    Real pointWeight;                             //!< AUTO: must be >= 0; [SI:kg] the weight \f$\rho\f$ of the point of a position marker, usually the mass lumped there; not used on MarkerBodyMass, where the density of the material is used
    bool densityWeighted;                         //!< AUTO: True: loadUserFunction returns an acceleration, which is multiplied by the density (or pointWeight); False: it returns the force per reference volume (or the force at the point)
    PythonUserFunctionBase< std::function<StdVector3D(const MainSystem&,Real,Index,StdVector3D,StdVector3D,StdVector3D,Real,const StdVector&)> > loadUserFunction;//!< AUTO: A Python function which defines the field for distributedLoadType = UserFunction; see description below
    //! AUTO: default constructor with parameter initialization
    CLoadDistributedParameters()
    {
        markerNumber = EXUstd::InvalidIndex;
        distributedLoadType = DistributedLoadType::Acceleration;
        parameters = Vector();
        pointWeight = 1.;
        densityWeighted = false;
        loadUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CLoadDistributed
* @brief        Load of a field of force density that depends on the position, the velocity and the density of a point - a centrifugal field, the inertia forces of a moving frame, a field in space given by a user function -, integrated by a body over its volume (MarkerBodyMass) or applied at the point of a position marker.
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

//! AUTO: CLoadDistributed
class CLoadDistributed: public CLoad // AUTO:
{
protected: // AUTO:
    CLoadDistributedParameters parameters; //! AUTO: contains all parameters for CLoadDistributed

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CLoadDistributedParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CLoadDistributedParameters& GetParameters() const { return parameters; }

    //! AUTO: the user functions of the item, for the parallel computation (#2978)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override
    {
        list.Append(&parameters.loadUserFunction);
    }

    //! AUTO:  get according marker number where load is applied
    virtual Index GetMarkerNumber() const override
    {
        return parameters.markerNumber;
    }

    //! AUTO:  set according marker number where load is applied
    virtual void SetMarkerNumber(Index markerNumberInit) override
    {
        parameters.markerNumber = markerNumberInit;
    }

    //! AUTO:  provide requested markerType for connector
    virtual Marker::Type GetRequestedMarkerType() const override
    {
        return Marker::_None;
    }

    //! AUTO:  return load type
    virtual LoadType GetType() const override
    {
        return LoadType::Distributed;
    }

    //! AUTO:  true = load is of vector type
    virtual bool IsVector() const override
    {
        return true;
    }

    //! AUTO:  tells system if loadFactor is used in static computation or if load is time dependent (assumed for any load user function)
    virtual bool HasUserFunction() const override
    {
        return parameters.loadUserFunction != 0;
    }

    //! AUTO:  read access for load vector; returns user function result in case it is defined
    virtual Vector3D GetLoadVector(const MainSystemBase& mbs, Real t) const override;

    //! AUTO:  the force density b of the field at a point and, if b_x and b_v are not nullptr, its derivatives by the position and the velocity (#3600)
    void EvaluateField(const MainSystemBase& mbs, Real t, Index loadNumber, const Vector3D& x, const Vector3D& x0, const Vector3D& v, Real density, Vector3D& b, Matrix3D* b_x, Matrix3D* b_v) const;

};



#endif //#ifdef include once...
