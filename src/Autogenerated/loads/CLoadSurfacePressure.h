/** ***********************************************************************************************
* @class        CLoadSurfacePressureParameters
* @brief        Parameter class for CLoadSurfacePressure
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-09  08:26:42 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef CLOADSURFACEPRESSUREPARAMETERS__H
#define CLOADSURFACEPRESSUREPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
class MainSystem; //AUTO; for std::function / userFunction; avoid including MainSystem.h

//! AUTO: Parameters for class CLoadSurfacePressureParameters
class CLoadSurfacePressureParameters // AUTO:
{
public: // AUTO:
    Index markerNumber;                           //!< AUTO: marker's number to which load is applied: a surface marker that gives the forces of a pressure, MarkerSuperElementSurface or MarkerNodesSurface
    Real pressure;                                //!< AUTO: the pressure, positive pushing into the body against the outward normals of the faces [SI:Pa]; in case of a user function, this value is passed to it
    PressureMode pressureMode;                    //!< AUTO: the faces on which the pressure acts, see PressureMode: Reference (the faces of the reference configuration), Follower (the current faces) or BodyFixed (the reference faces turning with the floating frame); the integers 0 to 2 are accepted as well
    PythonUserFunctionBase< std::function<Real(const MainSystem&,Real,Index,Real)> > loadUserFunction;//!< AUTO: A Python function which defines the time-dependent pressure and replaces pressure; see description below
    //! AUTO: default constructor with parameter initialization
    CLoadSurfacePressureParameters()
    {
        markerNumber = EXUstd::InvalidIndex;
        pressure = 0.;
        pressureMode = PressureMode::Reference;
        loadUserFunction = 0;
    };
};


/** ***********************************************************************************************
* @class        CLoadSurfacePressure
* @brief        Load of a pressure on the faces of a surface marker, MarkerSuperElementSurface on ObjectSolidFEM or ObjectGenericODE2, or MarkerNodesSurface on point nodes such as those of ObjectSolidTetrahedron and ObjectSolidElement: on the faces of the reference configuration, a constant load, or on the current faces, a follower load with its stiffness.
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

//! AUTO: CLoadSurfacePressure
class CLoadSurfacePressure: public CLoad // AUTO:
{
protected: // AUTO:
    CLoadSurfacePressureParameters parameters; //! AUTO: contains all parameters for CLoadSurfacePressure

public: // AUTO:

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CLoadSurfacePressureParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CLoadSurfacePressureParameters& GetParameters() const { return parameters; }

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
        return Marker::Surface;
    }

    //! AUTO:  return load type
    virtual LoadType GetType() const override
    {
        return LoadType::SurfacePressure;
    }

    //! AUTO:  true = load is of vector type
    virtual bool IsVector() const override
    {
        return false;
    }

    //! AUTO:  tells system if loadFactor is used in static computation or if load is time dependent (assumed for any load user function)
    virtual bool HasUserFunction() const override
    {
        return parameters.loadUserFunction != 0;
    }

    //! AUTO:  read access for load value (IsVector=false)
    virtual Real GetLoadValue(const MainSystemBase& mbs, Real t) const override;

    //! AUTO:  the pressure of the load with the number loadNumber: pressure, or the value of the user function
    Real GetPressure(const MainSystemBase& mbs, Real t, Index loadNumber) const;

};



#endif //#ifdef include once...
