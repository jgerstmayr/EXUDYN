/** ***********************************************************************************************
* @class        CObjectSolidTetrahedronParameters
* @brief        Parameter class for CObjectSolidTetrahedron
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-08  22:42:01 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTSOLIDTETRAHEDRONPARAMETERS__H
#define COBJECTSOLIDTETRAHEDRONPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "Solids/SolidKernel.h" //the element formulas, shared with ObjectSolidFEM (#3531)

//! AUTO: Parameters for class CObjectSolidTetrahedronParameters
class CObjectSolidTetrahedronParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: 4 (TET4) or 10 (TET10) NodePoint node numbers, in the node order of Abaqus C3D4 and C3D10
    Index materialNumber;                         //!< AUTO: the material item, with a solid law; its density, solid law and damping are used
    Index numberOfIntegrationPoints;              //!< AUTO: must be >= 0; the points of the integration of the forces: 0 the default, 1 for TET4 and 4 for TET10; or 1, 4 or 5
    bool lumpedMass;                              //!< AUTO: True: a diagonal mass matrix, for explicit integration; False: the consistent mass matrix
    bool linearKinematics;                        //!< AUTO: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear element
    bool meanDilatation;                          //!< AUTO: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics
    bool numericalJacobian;                       //!< AUTO: True: the Jacobian of the element by central differences of its forces, a check of the analytic one
    Vector temperature;                           //!< AUTO: [SI:K] the prescribed temperatures of the nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain
    Vector initialStress;                         //!< AUTO: [SI:Pa] the initial stress \f$\Sm_0\f$ at the integration points, 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, point after point, added to the stress of the law; empty: none
    bool activeElement;                           //!< AUTO: flag, which determines if the element is active: an inactive element contributes nothing to the equations - no mass, no elastic forces - but its surface pressure, while its outputs, markers and drawing work as before; a view of an element of a mesh
    Index dataNodeNumber;                         //!< AUTO: a NodeGenericData for the history of the material, numberOfIntegrationPoints x 7 data coordinates for LawPlasticityJ2 (the plastic strain and the equivalent plastic strain of each integration point), numberOfIntegrationPoints x 6 per branch for LawViscoelasticMaxwell (the viscous strains); invalid without such a law
    ArrayIndex pressureFaces;                     //!< AUTO: the local faces 0..3 with a surface pressure, in the face numbering of Abaqus C3D4/C3D10: face 0 through the corners 0, 1, 2, face 1 through 0, 1, 3, face 2 through 1, 2, 3, face 3 through 0, 2, 3; empty: no pressure
    Vector pressures;                             //!< AUTO: [SI:Pa] the pressures of pressureFaces, one per face or one for all faces; positive pushing into the body; scaled by the load factor of the static solver
    bool followerPressure;                        //!< AUTO: True: the pressure acts on the current faces, with the follower stiffness in the Jacobian; False: on the reference faces, constant forces
    //! AUTO: default constructor with parameter initialization
    CObjectSolidTetrahedronParameters()
    {
        nodeNumbers = ArrayIndex();
        materialNumber = EXUstd::InvalidIndex;
        numberOfIntegrationPoints = 0;
        lumpedMass = false;
        linearKinematics = false;
        meanDilatation = false;
        numericalJacobian = false;
        temperature = Vector();
        initialStress = Vector();
        activeElement = true;
        dataNodeNumber = EXUstd::InvalidIndex;
        pressureFaces = ArrayIndex();
        pressures = Vector();
        followerPressure = true;
    };
};


/** ***********************************************************************************************
* @class        CObjectSolidTetrahedron
* @brief        A solid tetrahedral finite element with 4 or 10 nodes of type NodePoint (TET4, TET10), total Lagrangian, geometrically nonlinear, of a material item.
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

//! AUTO: CObjectSolidTetrahedron
class CObjectSolidTetrahedron: public CObjectBody // AUTO:
{
protected: // AUTO:
    static constexpr Index maxNodes = 10; //!< TET10
    static constexpr Index maxPoints = 5; //!< the most integration points of the forces of the tetrahedra
    static constexpr Index maxCoordinates = SolidTetrahedron::maxCoordinates; //!< the size of the vectors of the kernel
    mutable bool precomputed = false; //!< the integration point data and the mass terms are computed
    mutable Index precomputedMaterial = -1; //!< the material and its change counter of the mass terms (#3522)
    mutable Index precomputedCounter = -1;
    typedef SolidTetrahedron::ElementVector ElementVector;
    typedef SolidTetrahedron::ElementMatrix ElementMatrix;
    mutable Index numberOfPoints = 0; //!< the integration points of the forces
    mutable ConstSizeVector<maxPoints*maxNodes*3> gradients; //!< per integration point and node the reference gradient of the shape function
    mutable ConstSizeVector<maxPoints> weights; //!< per integration point its weight times det J0
    mutable ConstSizeVector<maxNodes*maxNodes> nodalMass; //!< the constant nodal mass matrix, nodes x nodes, row by row; the mass matrix is nodalMass times the unit matrix
    mutable ConstSizeVector<maxNodes> massIntegrals; //!< int rho N_i dV
    mutable Real volume = 0.; //!< the reference volume
    CObjectSolidTetrahedronParameters parameters; //! AUTO: contains all parameters for CObjectSolidTetrahedron

public: // AUTO:
    //! the element forces (elastic and damping, left-hand side) of the nodal displacements u and velocities v (3 per
    //! node); with computeJacobian the derivatives by the positions (jacobianX) and by v (jacobianV)
    void ComputeElementForces(const ConstSizeVector<maxCoordinates>& u, const ConstSizeVector<maxCoordinates>& v,
        ConstSizeVector<maxCoordinates>& forces, bool computeJacobian, ConstSizeMatrix<maxCoordinates*maxCoordinates>& jacobianX,
        ConstSizeMatrix<maxCoordinates*maxCoordinates>& jacobianV) const;
    //! the reference gradients, the weights, the mass matrix and the mass integrals, if not done or the material changed
    void PreCompute() const;
    //! the material of the object
    const CMaterial& GetMaterial() const;
    //! what the stressUserFunction of a MaterialSolidUser gets, with the reference positions of the nodes of an element (#3688)
    MaterialSolid::UserLawContext UserLawContext(const Real* referencePositions, const Real* history = nullptr) const;
    //! the stressUserFunction of a MaterialSolidUser, for the parallel computation (#3688)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override;
    //! true with a MaterialSolidUser: the stresses call its user function, so the object is drawn in the main thread (#3688)
    virtual bool AccessFunctionsCallUserFunctions() const override;
    //! the nodal positions (3 per node) in a configuration; reference: the reference positions
    void GetNodalPositions(ConstSizeVector<maxCoordinates>& x, ConfigurationType configuration) const;
    //! the nodal temperatures, or nullptr without temperatures (#3533)
    const Real* NodalTemperatures() const { return parameters.temperature.NumberOfItems() != 0 ? parameters.temperature.GetDataPointer() : nullptr; }
    //! the nodal displacements (3 per node), the coordinates of the nodes, in a configuration; zero in the reference one
    void GetNodalDisplacements(ConstSizeVector<maxCoordinates>& u, ConfigurationType configuration) const;
    //! the nodal velocities (3 per node) in a configuration
    void GetNodalVelocities(ConstSizeVector<maxCoordinates>& v, ConfigurationType configuration) const;
    //! the strain energy of the configuration, integrated with the rule of the forces
    Real ComputeStrainEnergy(ConfigurationType configuration) const;
    //! the output variable at the integration points, one row per point (#3597)
    bool GetOutputVariableIntegrationPoints(OutputVariableType variableType, ConfigurationType configuration, Matrix& value) const override;
    //! subtracts the nodal forces of the pressures of pressureFaces, times the load factor, from the left-hand side
    //! forces; with jacobian != nullptr adds factor times the derivative of these terms by the positions (#3559)
    void AddPressureTerms(ConstSizeVector<maxCoordinates>& lhs, ConstSizeMatrix<maxCoordinates*maxCoordinates>* jacobian, Real factor) const;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectSolidTetrahedronParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectSolidTetrahedronParameters& GetParameters() const { return parameters; }

    //! AUTO:  return if connector is active-->speeds up computation
    virtual bool IsActive() const override
    {
        return parameters.activeElement || parameters.pressureFaces.NumberOfItems() != 0;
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
        return Vector3D({0.25,0.25,0.25});
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        return localIndex < parameters.nodeNumbers.NumberOfItems() ? parameters.nodeNumbers[localIndex] : parameters.dataNodeNumber;
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        if (localIndex < parameters.nodeNumbers.NumberOfItems()) { parameters.nodeNumbers[localIndex]=nodeNumber; } else { parameters.dataNodeNumber=nodeNumber; }
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return parameters.nodeNumbers.NumberOfItems() + (parameters.dataNodeNumber != EXUstd::InvalidIndex ? 1 : 0);
    }

    //! AUTO:  number of ABRV:ODE2 coordinates; needed for object?
    virtual Index GetODE2Size() const override
    {
        return 3*parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  true with a data node: the history of the integration points (plasticity, viscoelasticity, the user law) is written after each step
    virtual bool HasPostNewtonStepBody() const override
    {
        return parameters.dataNodeNumber != EXUstd::InvalidIndex;
    }

    //! AUTO:  writes the history of the integration points of the converged step into the data node; returns the error of the postNewtonUserFunction of a MaterialSolidUser, else 0
    virtual Real PostNewtonStepBody(Real& recommendedStepSize) override;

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
        precomputed = false;
    }

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::Acceleration +
            (Index64)OutputVariableType::StrainLocal +
            (Index64)OutputVariableType::StrainPlasticLocal +
            (Index64)OutputVariableType::Temperature +
            (Index64)OutputVariableType::HistoryLocal +
            (Index64)OutputVariableType::StressLocal +
            (Index64)OutputVariableType::Strain +
            (Index64)OutputVariableType::Stress +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectSolidTetrahedron require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectSolidTetrahedron::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectSolidTetrahedron declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidTetrahedron::GetPosition), decltype(&CObjectBody::GetPosition)>::value, "CObjectSolidTetrahedron declares TranslationalVelocity_qt and must implement GetPosition; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidTetrahedron::GetVelocity), decltype(&CObjectBody::GetVelocity)>::value, "CObjectSolidTetrahedron declares TranslationalVelocity_qt and must implement GetVelocity; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidTetrahedron::GetDisplacement), decltype(&CObjectBody::GetDisplacement)>::value, "CObjectSolidTetrahedron declares TranslationalVelocity_qt and must implement GetDisplacement; the default of CObjectBody raises");
static_assert(!std::is_same<decltype(&CObjectSolidTetrahedron::GetLocalCenterOfMass), decltype(&CObjectBody::GetLocalCenterOfMass)>::value, "CObjectSolidTetrahedron declares DisplacementMassIntegral_q and must implement GetLocalCenterOfMass; the default of CObjectBody raises");

#endif //#ifdef include once...
