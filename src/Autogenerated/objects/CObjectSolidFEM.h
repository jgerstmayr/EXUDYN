/** ***********************************************************************************************
* @class        CObjectSolidFEMParameters
* @brief        Parameter class for CObjectSolidFEM
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-05  10:49:23 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef COBJECTSOLIDFEMPARAMETERS__H
#define COBJECTSOLIDFEMPARAMETERS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include "ImplObjects/SolidTetrahedronKernel.h" //the element formulas, shared with ObjectSolidTetrahedron (#3531)

//! AUTO: Parameters for class CObjectSolidFEMParameters
class CObjectSolidFEMParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: the NodePoint nodes of the mesh; mesh node \f$k\f$ is nodeNumbers[k]
    MatrixI elementNodes;                         //!< AUTO: one element per row, its mesh node numbers in the node order of Abaqus C3D4 (4 columns, TET4) or C3D10 (10 columns, TET10)
    Index materialNumber;                         //!< AUTO: the material item, with a solid law; its density, solid law, damping and thermal expansion are used, with temperatureNodeNumber also its thermal conduction and capacity
    Index numberOfIntegrationPoints;              //!< AUTO: must be >= 0; the points of the integration of the forces per element: 0 the default, 1 for TET4 and 4 for TET10; or 1, 4 or 5
    bool lumpedMass;                              //!< AUTO: True: a diagonal mass matrix, for explicit integration; False: the consistent mass matrix
    bool linearKinematics;                        //!< AUTO: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear mesh; for a material without history and user law the element matrices are computed once
    bool meanDilatation;                          //!< AUTO: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics
    bool numericalJacobian;                       //!< AUTO: True: the Jacobian of each element by central differences of its forces, a check of the analytic one; the forces are evaluated at the integration points also with linearKinematics
    Vector temperature;                           //!< AUTO: [SI:K] the prescribed temperatures of the mesh nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain, or the temperatures of temperatureNodeNumber
    Matrix initialStress;                         //!< AUTO: [SI:Pa] the initial stress \f$\Sm_0\f$ at the integration points, one row of 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, the points of element 0 first; empty: none
    MatrixI pressureFaces;                        //!< AUTO: the faces with a surface pressure, one row [element, face] per face: the row of elementNodes and the local face 0..3 in the numbering of Abaqus C3D4/C3D10, as pressureFaces of ObjectSolidTetrahedron; empty: no pressure
    Vector pressures;                             //!< AUTO: [SI:Pa] the pressures of pressureFaces, one per face or one for all faces; positive pushing into the body; scaled by the load factor of the static solver
    bool followerPressure;                        //!< AUTO: True: the pressure acts on the current faces, with the follower stiffness in the Jacobian; False: on the reference faces, constant forces
    Index elementsPerTask;                        //!< AUTO: must be >= 0; the elements of one task of the parallel loops of the system; a mesh of at most this number of elements is one task
    Index temperatureNodeNumber;                  //!< AUTO: a NodeGenericODE1 with one coordinate per mesh node, the temperatures \f$T_k\f$ [SI:K] of the heat equation of the mesh, the reference coordinate of the node plus its coordinate; invalid: no heat equation, the temperatures are those of temperature
    Vector heatSource;                            //!< AUTO: [SI:W/m^3] the heat generated per unit reference volume, one value per mesh node or one for the whole mesh; empty: none; needs temperatureNodeNumber
    MatrixI convectionFaces;                      //!< AUTO: the faces with a heat exchange by convection, one row [element, face] per face as in pressureFaces; empty: none, the surface is insulated; needs temperatureNodeNumber
    Vector convectionCoefficients;                //!< AUTO: [SI:W/(m^2 K)] the heat transfer coefficients \f$h\f$ of convectionFaces, one per face or one for all faces
    Vector ambientTemperatures;                   //!< AUTO: [SI:K] the ambient temperatures \f$T_a\f$ of convectionFaces, one per face or one for all faces
    ArrayIndex dataNodeNumbers;                   //!< AUTO: one NodeGenericData per element, aligned with the rows of elementNodes, each with the data coordinates of dataNodeNumber of ObjectSolidTetrahedron for the history of LawPlasticityJ2 or LawViscoelasticMaxwell of the material; empty without such a law
    //! AUTO: default constructor with parameter initialization
    CObjectSolidFEMParameters()
    {
        nodeNumbers = ArrayIndex();
        elementNodes = MatrixI();
        materialNumber = EXUstd::InvalidIndex;
        numberOfIntegrationPoints = 0;
        lumpedMass = false;
        linearKinematics = false;
        meanDilatation = false;
        numericalJacobian = false;
        temperature = Vector();
        initialStress = Matrix();
        pressureFaces = MatrixI();
        pressures = Vector();
        followerPressure = true;
        elementsPerTask = 64;
        temperatureNodeNumber = EXUstd::InvalidIndex;
        heatSource = Vector();
        convectionFaces = MatrixI();
        convectionCoefficients = Vector();
        ambientTemperatures = Vector();
        dataNodeNumbers = ArrayIndex();
    };
};


/** ***********************************************************************************************
* @class        CObjectSolidFEM
* @brief        A mesh of solid tetrahedral finite elements with 4 or 10 nodes of type NodePoint (TET4, TET10), total Lagrangian, geometrically nonlinear, of a material item; the elements of ObjectSolidTetrahedron in one object, for large meshes.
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

//! AUTO: CObjectSolidFEM
class CObjectSolidFEM: public CObjectSuperElement // AUTO:
{
protected: // AUTO:
    typedef SolidTetrahedron::ElementVector ElementVector;
    typedef SolidTetrahedron::ElementMatrix ElementMatrix;
    static constexpr Index maxNodes = SolidTetrahedron::maxNodes; //!< TET10
    mutable bool precomputed = false; //!< the reference data of the elements is computed
    mutable Index precomputedMaterial = -1; //!< the material and its change counter of the reference data (#3522)
    mutable Index precomputedCounter = -1;
    mutable Index numberOfPoints = 0; //!< the integration points of the forces per element
    mutable std::vector<Real> gradients; //!< per element, integration point and node the reference gradient of the shape function
    mutable std::vector<Real> weights; //!< per element and integration point its weight times det J0
    mutable std::vector<Real> nodalMass; //!< per element its nodal mass matrix, nodes x nodes, row by row
    mutable std::vector<Real> massIntegrals; //!< per mesh node int rho N_i dV over the mesh
    mutable std::vector<Index> nodeElementsStart; //!< the elements of mesh node k are nodeElements[nodeElementsStart[k]] ... nodeElements[nodeElementsStart[k+1]-1]
    mutable std::vector<Index> nodeElements; //!< per mesh node its elements, as element * maxNodes + local node
    mutable std::vector<Index> elementFacesStart; //!< the pressure faces of element e are the rows elementFaces[elementFacesStart[e]] ... of pressureFaces (#3599)
    mutable std::vector<Index> elementFaces; //!< the rows of pressureFaces, ordered by element
    mutable Real volume = 0.; //!< the reference volume of the mesh
    mutable bool constantStiffness = false; //!< linearKinematics with a material linear in the linearized strain: the element forces are f0 + K u + D v (#3857)
    mutable std::vector<Real> elementStiffness; //!< with constantStiffness per element its stiffness matrix K, 3 n x 3 n of its n nodes, row by row
    mutable std::vector<Real> elementDamping; //!< with constantStiffness and a damping per element its damping matrix D, as K; empty otherwise
    mutable std::vector<Real> elementForces0; //!< with constantStiffness per element its forces f0 at u = 0 and v = 0, of the initial stress and the thermal strain
    mutable std::vector<Real> nodalVolumes; //!< per mesh node its lumped reference volume, the share of the heat capacity and of the heat source (#3916)
    CObjectSolidFEMParameters parameters; //! AUTO: contains all parameters for CObjectSolidFEM

public: // AUTO:
    //! the number of elements, the rows of elementNodes
    Index NumberOfElements() const { return parameters.elementNodes.NumberOfRows(); }
    //! the nodes per element, 4 (TET4) or 10 (TET10)
    Index NodesPerElement() const { return parameters.elementNodes.NumberOfColumns(); }
    //! the material of the object
    const CMaterial& GetMaterial() const;
    //! with linearKinematics and a material linear in the linearized strain, the stiffness and damping matrices and the forces f0 of the elements (#3857)
    void PreComputeConstantStiffness() const;
    //! what the stressUserFunction of a MaterialSolidUser gets, with the reference positions of the nodes of an element (#3688)
    MaterialSolid::UserLawContext UserLawContext(const Real* referencePositions, const Real* history = nullptr) const;
    //! the stressUserFunction of a MaterialSolidUser, for the parallel computation (#3688)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override;
    //! true with a MaterialSolidUser: the stresses call its user function, so the object is drawn in the main thread (#3688)
    virtual bool AccessFunctionsCallUserFunctions() const override;
    //! the reference positions X, the displacements u and, if v != nullptr, the velocities of the nodes of an element
    void GetElementCoordinates(Index element, ElementVector& X, ElementVector& u, ElementVector* v, ConfigurationType configuration) const;
    //! the forces of an element and, with computeJacobian, their derivatives by the positions and the velocities
    void ComputeElementForces(Index element, ElementVector& forces, bool computeJacobian, ElementMatrix& jacobianX, ElementMatrix& jacobianV) const;
    //! subtracts the forces of the pressure faces of an element from its forces; with jacobianX, adds the follower stiffness (#3599)
    void AddElementPressures(Index element, const ElementVector& X, const ElementVector& u, ElementVector& forces, ElementMatrix* jacobianX) const;
    //! M_e q_tt of an element added to its forces
    void AddElementMassTimesAcceleration(Index element, const Vector& systemAccelerations, const ArrayIndex& ltg, ElementVector& forces) const;
    //! the Jacobian of an element as triplets in global indices
    void AppendElementJacobian(Index element, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2, SparseTripletVector& triplets) const;
    //! the elements [first, end) of a task of the parallel loops
    void TaskElements(Index task, Index& first, Index& end) const;
    //! the temperatures of the nodes of an element into temperatures, which it returns, or nullptr without temperatures:
    //! the coordinates of the temperature node in the configuration, else the prescribed temperatures (#3916)
    const Real* ElementTemperatures(Index element, Real* temperatures, ConfigurationType configuration = ConfigurationType::Current) const;
    //! true if the temperatures are the coordinates of temperatureNodeNumber, the heat equation (#3916)
    bool HasTemperatureNode() const { return parameters.temperatureNodeNumber != EXUstd::InvalidIndex; }
    //! the temperature of mesh node k in a configuration: the reference value plus the coordinate of the temperature node
    Real NodeTemperature(Index k, ConfigurationType configuration) const;
    //! the right-hand side of the heat equation, T_t = C^-1 (Q - K T - H (T - T_a)), into rhs (one per mesh node) if not
    //! nullptr, and with triplets != nullptr its derivative by the temperatures times factorODE1, appended in the indices
    //! of the system Jacobian (#3916)
    void ComputeHeatEquation(Vector* rhs, Real factorODE1, SparseTripletVector* triplets) const;
    //! the center of mass of the mesh, or its velocity, in a configuration
    Vector3D GetCenterOfMass(ConfigurationType configuration, bool velocity) const;
    //! the strain energy of the mesh in a configuration
    Real ComputeStrainEnergy(ConfigurationType configuration) const;
    //! the output variable at the integration points of the elements, one row per point (#3597)
    bool GetOutputVariableIntegrationPoints(OutputVariableType variableType, ConfigurationType configuration, Matrix& value) const override;
    //! the acceleration of a mesh node
    Vector3D GetMeshNodeLocalAcceleration(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;
    //! the acceleration of a mesh node
    Vector3D GetMeshNodeAcceleration(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    // AUTO: access functions
    //! AUTO: Write (Reference) access to parameters
    virtual CObjectSolidFEMParameters& GetParameters() { return parameters; }
    //! AUTO: Read access to parameters
    virtual const CObjectSolidFEMParameters& GetParameters() const { return parameters; }

    //! AUTO:  the reference data of the elements is computed by PreCompute, before the parallel loops
    virtual bool HasPreCompute() const override
    {
        return true;
    }

    //! AUTO:  the reference data of the elements, the mass integrals of the mesh nodes and the elements of each mesh node; computed again if the material changed (#3522); inside a parallel loop it is only read
    virtual void PreCompute() const override;

    //! AUTO:  one task per elementsPerTask elements, if there are more (#3530)
    virtual Index NumberOfTasks() const override;

    //! AUTO:  the forces of the elements of a task, plus M q_tt, added to sparseVector (#3530)
    virtual void ComputeODE2LHSTask(Index task, const ArrayIndex& ltgODE2, const Vector* systemAccelerations, EXUmath::SparseVector& sparseVector) const override;

    //! AUTO:  the Jacobians of the elements of a task as triplets (#3530)
    virtual void ComputeJacobianODE2Task(Index task, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltgODE2, SparseTripletVector& triplets) const override;

    //! AUTO:  the mass matrices of the elements of a task as triplets (#3530)
    virtual void ComputeMassMatrixTask(Index task, const ArrayIndex& ltg, SparseTripletVector& triplets) const override;

    //! AUTO:  add the mass matrix times the accelerations of the body, taken from systemAccelerations by ltg, to localODE2Lhs, without forming the mass matrix; false: not available, the caller multiplies the mass matrix (#3500)
    virtual bool AddMassTimesAcceleration(const Vector& systemAccelerations, const ArrayIndex& ltg, Vector& localODE2Lhs) const override;

    //! AUTO:  Computational function: compute mass matrix
    virtual void ComputeMassMatrix(EXUmath::MatrixContainer& massMatrixC, const ArrayIndex& ltg, bool computeInverse=false) const override;

    //! AUTO:  Computational function: compute left-hand-side (LHS) of second order ordinary differential equations (ODE) to 'ode2Lhs'
    virtual void ComputeODE2LHS(Vector& ode2Lhs) const override;

    //! AUTO:  the right-hand side of the heat equation, the rates of the temperatures of the mesh nodes (#3916)
    virtual void ComputeODE1RHS(Vector& ode1Rhs) const override;

    //! AUTO:  return the available jacobian dependencies and the jacobians which are available as a function; if jacobian dependencies exist but are not available as a function, it is computed numerically; can be combined with 2^i enum flags
    virtual JacobianType::Type GetAvailableJacobians() const override
    {
        return (JacobianType::Type)(JacobianType::ODE2_ODE2 + JacobianType::ODE2_ODE2_t + JacobianType::ODE2_ODE2_function + JacobianType::ODE2_ODE2_t_function + (HasTemperatureNode() ? JacobianType::ODE1_ODE1 + JacobianType::ODE1_ODE1_function + JacobianType::ODE2_ODE1 + JacobianType::ODE2_ODE1_function : 0));
    }

    //! AUTO:  Computational function: compute jacobian (dense or sparse mode, see parent CObject function)
    virtual void ComputeJacobianODE2_ODE2(EXUmath::MatrixContainer& jacobianODE2, JacobianTemp& temp, Real factorODE2, Real factorODE2_t, const ArrayIndex& ltg) const override;

    //! AUTO:  the derivative of the forces of the elements of a task (-1: all) by the temperatures of the temperature node, as triplets of the system Jacobian (#3916)
    virtual bool AppendJacobianODE2_ODE1(Index task, Real factorODE1, SparseTripletVector& triplets) const override;

    //! AUTO:  the derivative of the heat equation by the temperatures, as triplets of the system Jacobian (#3916)
    virtual bool AppendJacobianODE1RHS(Real factorODE2, Real factorODE2_t, Real factorODE1, SparseTripletVector& triplets) const override;

    //! AUTO:  Flags to determine, which access (forces, moments, connectors, ...) to object are possible
    virtual AccessFunctionType GetAccessFunctionTypes() const override
    {
        return (AccessFunctionType)((Index)AccessFunctionType::TranslationalVelocity_qt + (Index)AccessFunctionType::AngularVelocity_qt + (Index)AccessFunctionType::DisplacementMassIntegral_q + (Index)AccessFunctionType::SuperElement + (Index)AccessFunctionType::OwnMarkersOnly);
    }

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

    //! AUTO:  the local position of the center of mass: the position of the mesh is that of its center of mass
    virtual Vector3D GetLocalCenterOfMass() const override
    {
        return Vector3D({0.,0.,0.});
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual Index GetNodeNumber(Index localIndex) const override
    {
        const Index n = parameters.nodeNumbers.NumberOfItems(), nData = parameters.dataNodeNumbers.NumberOfItems(); return localIndex < n ? parameters.nodeNumbers[localIndex] : (localIndex < n + nData ? parameters.dataNodeNumbers[localIndex - n] : parameters.temperatureNodeNumber);
    }

    //! AUTO:  Get global node number (with local node index); needed for every object ==> does local mapping
    virtual void SetNodeNumber(Index localIndex, Index nodeNumber) override
    {
        const Index n = parameters.nodeNumbers.NumberOfItems(), nData = parameters.dataNodeNumbers.NumberOfItems(); if (localIndex < n) { parameters.nodeNumbers[localIndex]=nodeNumber; } else if (localIndex < n + nData) { parameters.dataNodeNumbers[localIndex - n]=nodeNumber; } else { parameters.temperatureNodeNumber=nodeNumber; }
    }

    //! AUTO:  number of nodes; needed for every object; can depend on the configuration
    virtual Index GetNumberOfNodes() const override
    {
        return parameters.nodeNumbers.NumberOfItems() + parameters.dataNodeNumbers.NumberOfItems() + (HasTemperatureNode() ? 1 : 0);
    }

    //! AUTO:  number of ABRV:ODE2 coordinates; needed for object?
    virtual Index GetODE2Size() const override
    {
        return 3*parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  number of ABRV:ODE1 coordinates; needed for object?
    virtual Index GetODE1Size() const override
    {
        return HasTemperatureNode() ? parameters.nodeNumbers.NumberOfItems() : 0;
    }

    //! AUTO:  true with data nodes: the history of the integration points (plasticity, viscoelasticity, the user law) is written after each step
    virtual bool HasPostNewtonStepBody() const override
    {
        return parameters.dataNodeNumbers.NumberOfItems() != 0;
    }

    //! AUTO:  writes the history of the integration points of the converged step into the data nodes of the elements; returns the error of the postNewtonUserFunction of a MaterialSolidUser, else 0
    virtual Real PostNewtonStepBody(Real& recommendedStepSize) override;

    //! AUTO:  Get type of object, e.g. to categorize and distinguish during assembly and computation
    virtual CObjectType GetType() const override
    {
        return (CObjectType)((Index)CObjectType::Body + (Index)CObjectType::MultiNoded + (Index)CObjectType::SuperElement);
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

    //! AUTO:  return true, if object has reference frame; return according LOCAL node number
    virtual bool HasReferenceFrame(Index& localReferenceFrameNode) const override
    {
        localReferenceFrameNode = 0; return false;
    }

    //! AUTO:  the mesh nodes are the nodes of nodeNumbers, without the data nodes
    virtual Index GetNumberOfMeshNodes() const override
    {
        return parameters.nodeNumbers.NumberOfItems();
    }

    //! AUTO:  return the mesh node pointer; for consistency checks
    virtual CNodeODE2* GetMeshNode(Index meshNodeNumber) const override;

    //! AUTO:  return the (local) position of a mesh node according to configuration type; use Configuration.Reference to access the mesh reference position; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeLocalPosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (local) velocity of a mesh node according to configuration type; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeLocalVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) position of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodePosition(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  return the (global) velocity of a mesh node according to configuration type; this is the node position transformed by the motion of the reference frame; meshNodeNumber is the local node number of the (underlying) mesh
    virtual Vector3D GetMeshNodeVelocity(Index meshNodeNumber, ConfigurationType configuration = ConfigurationType::Current) const override;

    //! AUTO:  the position or rotation Jacobian of a MarkerSuperElementPosition or MarkerSuperElementRigid on the mesh nodes meshNodeNumbers with weightingFactors and the interface computed at Assemble (#3450); for details see the CObjectSuperElement header file
    virtual void GetAccessFunctionSuperElement(AccessFunctionType accessType, const SuperElementMarkerInterface& markerInterface, const ArrayIndex& meshNodeNumbers, const Vector& weightingFactors, const Vector3D& localOffset, const Matrix3D& rotTangentCorrection, Matrix& value) const override;

    //! AUTO:  get extended output variable types for multi-nodal objects with mesh nodes; some objects have meshNode-dependent OutputVariableTypes
    virtual OutputVariableType GetOutputVariableTypesSuperElement(Index meshNodeNumber) const override;

    //! AUTO:  get extended output variables for multi-nodal objects with mesh nodes
    virtual void GetOutputVariableSuperElement(OutputVariableType variableType, Index meshNodeNumber, ConfigurationType configuration, Vector& value) const override;

    virtual OutputVariableType GetOutputVariableTypes() const override
    {
        return (OutputVariableType)(
            (Index64)OutputVariableType::Position +
            (Index64)OutputVariableType::Displacement +
            (Index64)OutputVariableType::Velocity +
            (Index64)OutputVariableType::KineticEnergy +
            (Index64)OutputVariableType::PotentialEnergy );
    }

};


//! AUTO: the member functions that the declarations of CObjectSolidFEM require (#2866)
#include <type_traits>
static_assert(!std::is_same<decltype(&CObjectSolidFEM::GetOutputVariableBody), decltype(&CObjectBody::GetOutputVariableBody)>::value, "CObjectSolidFEM declares output variables and must implement GetOutputVariableBody; the default of CObjectBody raises");

#endif //#ifdef include once...
