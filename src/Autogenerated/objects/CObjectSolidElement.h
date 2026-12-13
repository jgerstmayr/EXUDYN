/** ***********************************************************************************************
* @class        CObjectSolidElementParameters
* @brief        Parameter class for CObjectSolidElement
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-13  21:31:23 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTSOLIDELEMENTPARAMETERS__H
#define COBJECTSOLIDELEMENTPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Solids/SolidKernel.h" //the element formulas, shared with ObjectSolidTetrahedron and ObjectSolidFEM

//! AUTO: Parameters for class CObjectSolidElementParameters
class CObjectSolidElementParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: the NodePoint node numbers in the node order of Abaqus; their number gives the element type: 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5)
    Index materialNumber;                         //!< AUTO: the material item, with a solid law and without a history; its density, solid law and damping are used
    Index numberOfIntegrationPoints;              //!< AUTO: must be >= 0; the points of the integration of the forces: 0 the default rule of the type, or its full rule with enforceFullIntegration; or one of the numbers of the type: 8 (\f$2 \times 2 \times 2\f$) or 27 (\f$3 \times 3 \times 3\f$) for the hexahedra and Pyramid5, 2 or 6 for Wedge6, 6, 9 or 18 for Wedge15
    bool enforceFullIntegration;                  //!< AUTO: False: the forces with the default rule of the type, the reduced rule \f$2 \times 2 \times 2\f$ of Hex20 (C3D20R) and the full rule of the other types; True: with the full rule of every type, \f$3 \times 3 \times 3\f$ points of Hex20 (C3D20) - refused together with a numberOfIntegrationPoints other than 0; a single Hex20 element or one row of them needs True, the reduced rule has spurious zero-energy modes there
    bool lumpedMass;                              //!< AUTO: True: a diagonal mass matrix, the diagonal of the consistent one scaled to the mass of the element, for explicit integration; False: the consistent mass matrix
    bool linearKinematics;                        //!< AUTO: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear element
    bool meanDilatation;                          //!< AUTO: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics
    bool numericalJacobian;                       //!< AUTO: True: the Jacobian of the element by central differences of its forces, a check of the analytic one
    Vector temperature;                           //!< AUTO: [SI:K] the prescribed temperatures of the nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain
    Vector initialStress;                         //!< AUTO: [SI:Pa] the initial stress \f$\Sm_0\f$ at the integration points, 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, point after point, added to the stress of the law; empty: none
    bool activeElement;                           //!< AUTO: flag, which determines if the element is active: an inactive element contributes nothing to the equations - no mass, no elastic forces -, while its outputs, markers and drawing work as before; a view of an element of a mesh
    //! AUTO: default constructor with parameter initialization
    CObjectSolidElementParameters()
    {
        nodeNumbers = ArrayIndex();
        materialNumber = EXUstd::InvalidIndex;
        numberOfIntegrationPoints = 0;
        enforceFullIntegration = false;
        lumpedMass = false;
        linearKinematics = false;
        meanDilatation = false;
        numericalJacobian = false;
        temperature = Vector();
        initialStress = Vector();
        activeElement = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectSolidElement
* @brief        A solid finite element of the types beyond the tetrahedra, total Lagrangian, geometrically nonlinear, of a material item, on nodes of type NodePoint in the node order of Abaqus: the hexahedra with 8 and 20 nodes (Hex8, Hex20; C3D8, C3D20), the wedges with 6 and 15 nodes (Wedge6, Wedge15; C3D6, C3D15) and the pyramid with 5 nodes (Pyramid5, C3D5).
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

//! AUTO: CObjectSolidElement
class CObjectSolidElement: public CObjectBody // AUTO:
{
protected: // AUTO:
    static constexpr Index maxNodes = SolidTetrahedron::maxNodes; //!< the most nodes of an element type
    static constexpr Index maxCoordinates = SolidTetrahedron::maxCoordinates; //!< 3 per node
    typedef SolidTetrahedron::ElementVector ElementVector;
    typedef SolidTetrahedron::ElementMatrix ElementMatrix;
    mutable SolidTetrahedron::SingleElementData elementData; //!< the reference data of the element, of PreCompute
    CObjectSolidElementParameters parameters; //! AUTO: contains all parameters for CObjectSolidElement

public: // AUTO:
    //! the reference data of the element: the integration point data and the mass terms, computed by PreCompute
    SolidTetrahedron::SingleElementData& ElementData() const { return elementData; }
    //! the reference data, if not done or the material changed
    void PreCompute() const;
    //! the material of the object
    const CMaterial& GetMaterial() const;
    //! the history of the integration points: none, a material with a history is refused
    const Real* History(ConfigurationType configuration) const { return nullptr; }
    //! true: the forces with the full rule of the type, if numberOfIntegrationPoints is 0
    bool EnforceFullIntegration() const { return parameters.enforceFullIntegration; }
    //! what the stressUserFunction of a MaterialSolidUser gets, with the reference positions of the nodes of the element
    MaterialSolid::UserLawContext UserLawContext(const Real* referencePositions, const Real* history = nullptr) const;
    //! the stressUserFunction of a MaterialSolidUser, for the parallel computation
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override;
    //! true with a MaterialSolidUser: the stresses call its user function, so the object is drawn in the main thread
    virtual bool AccessFunctionsCallUserFunctions() const override;
    //! the nodal temperatures, or nullptr without temperatures
    const Real* NodalTemperatures() const { return parameters.temperature.NumberOfItems() != 0 ? parameters.temperature.GetDataPointer() : nullptr; }
    //! the output variable at the integration points, one row per point
    bool GetOutputVariableIntegrationPoints(OutputVariableType variableType, ConfigurationType configuration, Matrix& value) const override;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectSolidElementParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectSolidElementParameters& GetParameters() const { return parameters; }

    //! AUTO:  return if connector is active-->speeds up computation
    virtual bool IsActive() const override
    {
        return parameters.activeElement;
    }

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function);
    }

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return (AccessFunctionType)((Index)AccessFunctionType::TranslationalVelocity_qt + (Index)AccessFunctionType::DisplacementMassIntegral_q);
    }

    //! AUTO:  the position Jacobian d(v)/d(q_t) at localPosition, 3 x n
    virtual void GetPositionJacobian(const Vector3D& localPosition, Matrix& value) const override;

    //! AUTO:  the mass-weighted position Jacobian int(rho J_pos dV), 3 x n
    virtual void GetMassWeightedPositionJacobian(Matrix& value) const override;

    //! AUTO:  true if the body integrates the field of a LoadDistributed on its MarkerBodyMass (#3600)
    virtual bool HasDistributedLoad() const override
    {
        return true;
    }

    //! AUTO:  the generalized forces Q = int(N^T b dV) of the field b of a LoadDistributed, one per ODE2 coordinate of the body, ADDED to generalizedLoad (#3600)
    virtual void ComputeDistributedLoad(const DistributedLoadField& field, Vector& generalizedLoad) const override;

    //! AUTO:  factorODE2 dQ/dq + factorODE2_t dQ/dq_t of the generalized forces of ComputeDistributedLoad, appended to triplets with the global indices ltg (#3600)
    virtual void ComputeDistributedLoadJacobian(const DistributedLoadField& field, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg, SparseTripletVector& triplets) const override;

    //! AUTO:  provide according output variable in 'value'
    virtual void GetOutputVariableBody(OutputVariableType variableType, const Vector3D& localPosition, ConfigurationType configuration, Vector& value) const override;

    //! AUTO:  return the (global) position of 'localPosition' according to configuration type
    virtual Vector3D GetPosition(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) displacement of 'localPosition' according to configuration type
    virtual Vector3D GetDisplacement(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of 'localPosition' according to configuration type
    virtual Vector3D GetVelocity(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) acceleration of 'localPosition' according to configuration type
    Vector3D GetAcceleration(const Vector3D& localPosition, ConfigurationType configuration = ConfigurationType::Current) const;

    //! AUTO:  the shape functions at a local position, the natural coordinates
    void ShapeFunctions(const Vector3D& localPosition, ConstSizeVector<maxNodes>& shapeFunctions) const;

    //! AUTO:  return the local position of the center of mass, needed for equations of motion and for massProportionalLoad
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return Solids::LocalCentroid(parameters.nodeNumbers.NumberOfItems());
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        return parameters.nodeNumbers[localIndex];
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        parameters.nodeNumbers[localIndex] = nodeNumber;
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  number of ABRV:ODE2 coordinates; needed for object?
    virtual Index GetODE2Size() const override
    {
        return 3*parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::MultiNoded);
    }

    //! AUTO:  return true if object has time and coordinate independent (=constant) mass matrix
    virtual bool HasConstantMassMatrix() const override
    {
        return true;
    }

    //! AUTO:  This flag is reset upon change of parameters; says that mass matrix (future: other pre-computed values) need to be recomputed
    virtual void ParametersHaveChanged() override
    {
        elementData.precomputed = false;
    }

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Acceleration +
            (Index64)OutputVariableType::StrainLocal +
            (Index64)OutputVariableType::Temperature +
            (Index64)OutputVariableType::StressLocal +
            (Index64)OutputVariableType::Strain +
            (Index64)OutputVariableType::Stress +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectSolidElement require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectSolidElement::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectSolidElement declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidElement::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectSolidElement declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidElement::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectSolidElement declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidElement::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectSolidElement declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidElement::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectSolidElement declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");

#endif //#ifdef include once...
