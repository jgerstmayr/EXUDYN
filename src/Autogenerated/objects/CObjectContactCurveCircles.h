/** ***********************************************************************************************
* @class        CObjectContactCurveCirclesParameters
* @brief        Parameter class for CObjectContactCurveCircles
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-11-22  10:11:42 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTCONTACTCURVECIRCLESPARAMETERS__H
#define COBJECTCONTACTCURVECIRCLESPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Pymodules/PyMatrixContainer.h"//for data matrices
constexpr Index CObjectContactCurveCirclesMaxConstSize = 100; //maximum number of markers upon which arrays do not require memory allocation

//! AUTO: Parameters for class CObjectContactCurveCirclesParameters
class CObjectContactCurveCirclesParameters // AUTO:
{
public: // AUTO:
    ArrayIndex markerNumbers;                     //!< AUTO: list of \f$n_c+1\f$ markers; marker \f$m0\f$ represents the marker carrying the curve; all other markers represent centers of \f$n_c\f$ circles, used in connector
    Index nodeNumber;                             //!< AUTO: node number of a NodeGenericData with \f$2 \cdot\f$ maximumContactRegions data coordinates per circle, initialized with -1, for the discontinuous iteration: the contact regions \f$[u_a, u_b]\f$ of each circle in the curve parameter, \f$u_a = -1\f$ for none, from the last post Newton step
    Vector circlesRadii;                          //!< AUTO: Vector containing radii of \f$n_c\f$ circles [SI:m]; number according to size of markerNumbers-1
    PyMatrixContainer segmentsData;               //!< AUTO: matrix containing a set of two planar point coordinates in each row, representing segments attached to marker \f$m0\f$ and undergoing contact with the circles; for segment \f$s0\f$ row 0 reads \f$[p_{0x,s0},\,p_{0y,s0},\,p_{1x,s0},\,p_{1y,s0}]\f$; note that the segments must be ordered such that going from \f$\pv_0\f$ to \f$\pv_1\f$, the exterior lies on the right (positive) side. MatrixContainer has to be provided in dense mode!
    PyMatrixContainer polynomialData;             //!< AUTO: the normal deflection of the segments, one row per segment: \f$n_p = 0\f$, straight segments; \f$n_p = 2\f$, the slopes \f$[\alpha_0, \alpha_1]\f$ at the start and the end of the segment, a cubic deflection; \f$n_p = 4\f$, the slopes and the second derivatives \f$[\alpha_0, \alpha_1, \f[ta_0, \f[ta_1]\f$, a quintic deflection; slopes and second derivatives are along the chord, x from the start point to the end point and the deflection towards the exterior (the right of the chord); MatrixContainer has to be provided in dense mode
    Real dynamicFriction;                         //!< AUTO: must be >= 0; dynamic friction coefficient: the friction force is \f$\mu_d |f_N|\f$, regularized below frictionProportionalZone, see the equation; 0: no friction
    Real frictionProportionalZone;                //!< AUTO: must be >= 0; limit velocity [SI:m/s] up to which the friction force is proportional to the tangential velocity (regularization, against numerical oscillations); 0: no regularization
    Real contactStiffness;                        //!< AUTO: normal contact stiffness: per length of the curve [SI:N/(m*m)] for the integral model, of the point [SI:N/m] for the point model
    Real contactDamping;                          //!< AUTO: linear normal contact damping, per length of the curve [SI:N s/(m*m)] or of the point [SI:N s/m] as contactStiffness; this damping is a simplification of real contact dissipation and should be used with care; it does not pull, see [](#sec-contact-damping)
    Index contactModel;                           //!< AUTO: must be >= 0; the contact model: 1, the integral model, the penetration integrated along the curve, \f$\int (k_c \delta + d_c \dot\delta) \ev\, \mathrm{d}s\f$; 2, the point model, \f$(k_c \delta + d_c \dot\delta) \ev\f$ at the deepest point of each contact region; 0 is deprecated and computed as 1
    Index numberOfIntegrationPoints;              //!< AUTO: must be >= 0; the Gauss points of the integral model per contact region and segment, 1 to 5
    Index maximumContactRegions;                  //!< AUTO: must be >= 0; the contact regions kept per circle in the data coordinates; a roller in a seat has one, a roller touching both flanks of a tooth gap two; if a circle has more, the deepest are kept, with a warning
    bool activeConnector;                         //!< AUTO: flag, which determines, if the connector is active; used to deactivate (temporarily) a connector or constraint
    //! AUTO: default constructor with parameter initialization
    CObjectContactCurveCirclesParameters()
    {
        markerNumbers = ArrayIndex({ EXUstd::InvalidIndex, EXUstd::InvalidIndex });
        nodeNumber = EXUstd::InvalidIndex;
        circlesRadii = Vector();
        segmentsData = PyMatrixContainer();
        polynomialData = PyMatrixContainer();
        dynamicFriction = 0.;
        frictionProportionalZone = 0.001;
        contactStiffness = 0.;
        contactDamping = 0.;
        contactModel = 1;
        numberOfIntegrationPoints = 4;
        maximumContactRegions = 2;
        activeConnector = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectContactCurveCircles
* @brief        A contact between a planar curve of straight or polynomial segments and a set of circles: the penetration, radial to each circle, is integrated along the curve, or taken at the deepest point of each contact region. The curve moves with marker 0 and defines the plane of action of the circles.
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

//! AUTO: CObjectContactCurveCircles
class CObjectContactCurveCircles: public CObjectConnector // AUTO:
{
protected: // AUTO:
    CObjectContactCurveCirclesParameters parameters; //! AUTO: contains all parameters for CObjectContactCurveCircles
    mutable Vector circlesForceLocal;             //!< AUTO: temporary vector: the contact force on each circle in the frame of marker 0
    mutable Vector circlesTorqueLocal;            //!< AUTO: temporary vector: the friction torque on each circle

public: // AUTO:
    static constexpr Index nDataVariablesPerRegion = 2; //!< a contact region in the data node: its start and end in the curve parameter
    mutable bool warnedRegions = false; //!< the warning on more contact regions than maximumContactRegions was shown
    //! AUTO: default constructor with parameter initialization
    CObjectContactCurveCircles()
    {
        circlesForceLocal = Vector();
        circlesTorqueLocal = Vector();
    };

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectContactCurveCirclesParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectContactCurveCirclesParameters& GetParameters() const { return parameters; }

    //! AUTO:  Write (Reference) access to:temporary vector: the contact force on each circle in the frame of marker 0
    void SetCirclesForceLocal(const Vector& value) { circlesForceLocal = value; }
    //! AUTO:  Read (Reference) access to:temporary vector: the contact force on each circle in the frame of marker 0
    const Vector& GetCirclesForceLocal() const { return circlesForceLocal; }
    //! AUTO:  Read (Reference) access to:temporary vector: the contact force on each circle in the frame of marker 0
    Vector& GetCirclesForceLocal() { return circlesForceLocal; }

    //! AUTO:  Write (Reference) access to:temporary vector: the friction torque on each circle
    void SetCirclesTorqueLocal(const Vector& value) { circlesTorqueLocal = value; }
    //! AUTO:  Read (Reference) access to:temporary vector: the friction torque on each circle
    const Vector& GetCirclesTorqueLocal() const { return circlesTorqueLocal; }
    //! AUTO:  Read (Reference) access to:temporary vector: the friction torque on each circle
    Vector& GetCirclesTorqueLocal() { return circlesTorqueLocal; }

    //! AUTO:  default (read) function to return Marker numbers
    virtual const ArrayIndex& GetMarkerNumbers() const override
    {
        return parameters.markerNumbers;
    }

    //! AUTO:  default (write) function to return Marker numbers
    virtual ArrayIndex& GetMarkerNumbers() override
    {
        return parameters.markerNumbers;
    }

    //! AUTO:  number of markers; 0 means no requirements (standard would be 2; would fail in pre-checks!)
    virtual Index RequestedNumberOfMarkers() const override
    {
        return 0;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        CHECKandTHROW(localIndex == 0, __EXUDYN_invalid_local_node);
        return parameters.nodeNumber;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumber=nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return 1;
    }

    //! AUTO:  data variables in total
    virtual Index GetDataVariablesSize() const override
    {
        return nDataVariablesPerRegion*parameters.maximumContactRegions*GetNumberOfCircles();
    }

    //! AUTO:  flag to be set for connectors, which use DiscontinuousIteration
    virtual bool HasDiscontinuousIteration() const override
    {
        return true;
    }

    //! AUTO:  function called after Newton method; returns a residual error (force)
    virtual Real PostNewtonStep(const MarkerDataStructure& markerDataCurrent, PostNewtonFlags::Type& flags, Real& recommendedStepSize) override;

    //! AUTO:  function called after discontinuous iterations have been completed for one step (e.g. to finalize history variables and set initial values for next step)
    virtual void PostDiscontinuousIterationStep() override;

    //! AUTO:  true if the connector uses a penalty formulation; false if the constraint uses Lagrange multipliers
    virtual bool IsPenaltyConnector() const override
    {
        return true;
    }

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs, const MarkerDataStructure& markerData) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  the Jacobian by automatic differentiation of the forces of each circle and the chain rule through the markers; false if a marker lacks the derivative of its Jacobian or of its velocity
    virtual bool ComputeLocalJacobianODE2(const CSystemData& systemData, TemporaryComputationData& temp, const NumericalDifferentiationSettings& numDiff, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableConnector(OutputVariableType variableType, const MarkerDataStructure& markerData, Vector& value) const override;

    //! AUTO:  returns number of circles, needed by other functions
    Index GetNumberOfCircles() const
    {
        return parameters.markerNumbers.NumberOfItems()-1;
    }

    //! AUTO:  number of segments determined by segmentsData
    Index GetNumberOfSegments() const
    {
        return parameters.segmentsData.NumberOfRows();
    }

    //! AUTO:  the contact forces and torques on the circles and on the curve body, on the given contact regions
    void ComputeConnectorProperties(const MarkerDataStructure& markerData, const VectorBase<Real>& regions, Vector2D& forceCurve, Real& torqueCurve, Vector& circlesForceLocal, Vector& circlesTorqueLocal) const;

    //! AUTO:  the contact regions of all circles in the current configuration
    void ComputeContactRegions(const MarkerDataStructure& markerData, Vector& allRegions) const;

    //! AUTO:  the smallest gap of each circle to the curve and its rate
    void ComputeGaps(const MarkerDataStructure& markerData, Vector& gaps, Vector& gaps_t) const;

    //! AUTO:  provide requested markerType for connector
    virtual Marker::Type GetRequestedMarkerType() const override
    {
        return (Marker::Type)((Index)Marker::Position + (Index)Marker::Orientation);
    }

    //! AUTO:  return object type (for node treatment in computation)
    virtual CObjectType GetType() const override
    {
        return CObjectType::Connector;
    }

    //! AUTO:  return if connector is active-->speeds up computation
    virtual bool IsActive() const override
    {
        return parameters.activeConnector;
    }

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::DisplacementLocal +
            (Index64)OutputVariableType::VelocityLocal +
            (Index64)OutputVariableType::ForceLocal +
            (Index64)OutputVariableType::Force +
            (Index64)OutputVariableType::Torque );
    }

};


//! AUTO: the member functions that the declarations of CObjectContactCurveCircles require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectContactCurveCircles::GetOutputVariableConnector), decltype(&CObjectConnector::GetOutputVariableConnector)>::value, "CObjectContactCurveCircles declares output variables and must implement GetOutputVariableConnector; the default of CObjectConnector raises");

#endif //#ifdef include once...
