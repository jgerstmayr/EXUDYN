/** ***********************************************************************************************
* @class        CObjectSolidFEMParameters
* @brief        Parameter class for CObjectSolidFEM
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-22  11:23:11 (last modified)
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

#include "Solids/SolidKernel.h" //the element formulas, shared with ObjectSolidTetrahedron and ObjectSolidElement (#3531)

//! AUTO: Parameters for class CObjectSolidFEMParameters
class CObjectSolidFEMParameters // AUTO:
{
public: // AUTO:
    ArrayIndex nodeNumbers;                       //!< AUTO: the NodePoint nodes of the mesh; mesh node \f$k\f$ is nodeNumbers[k]
    MatrixI elementNodes;                         //!< AUTO: one element per row, its mesh node numbers in the node order of Abaqus, followed by -1 up to the columns of the matrix in a mesh of several types; the number of its nodes gives the type of an element: 4 (Tet4, C3D4), 10 (Tet10, C3D10), 8 (Hex8, C3D8), 20 (Hex20, C3D20), 6 (Wedge6, C3D6), 15 (Wedge15, C3D15) or 5 (Pyramid5, C3D5)
    ArrayIndex materialNumbers;                   //!< AUTO: the material items, at least one, each with a solid law; of the material of an element its density, solid law, damping and thermal expansion are used, with temperatureNodeNumber also its thermal conduction and capacity
    ArrayIndex elementMaterials;                  //!< AUTO: per element, in the order of the rows of elementNodes, the index of its material in materialNumbers; empty: all elements have materialNumbers[0]
    Index numberOfIntegrationPoints;              //!< AUTO: must be >= 0; the points of the integration of the forces per element: 0 the default rule of the type of each element, or its full rule with enforceFullIntegration; or one of the numbers of the type, which must be one of every type of the mesh: 1, 4 or 5 for the tetrahedra, 8 (\f$2 \times 2 \times 2\f$) or 27 (\f$3 \times 3 \times 3\f$) for the hexahedra and Pyramid5, 2 or 6 for Wedge6, 6, 9 or 18 for Wedge15
    bool enforceFullIntegration;                  //!< AUTO: False: the forces with the default rule of the type, the reduced rule \f$2 \times 2 \times 2\f$ of Hex20 (C3D20R) and the full rule of the other types; True: with the full rule of every type, \f$3 \times 3 \times 3\f$ points of Hex20 (C3D20) - refused together with a numberOfIntegrationPoints other than 0
    bool lumpedMass;                              //!< AUTO: True: a diagonal mass matrix, for explicit integration; False: the consistent mass matrix
    bool linearKinematics;                        //!< AUTO: True: the linearized strain and the linear elasticity of the small-strain limit of the material, a linear mesh; for materials all without history and user law the element matrices are computed once, but not with thermal expansion and temperatureNodeNumber
    bool meanDilatation;                          //!< AUTO: True: the volumetric energy of the material is taken with the mean dilatation of the element, its current volume divided by its reference volume, instead of the determinant of the deformation gradient at each point - for nearly incompressible materials, where the elements lock otherwise; needs MaterialSolidMooneyRivlin, whose energy has an isochoric and a volumetric part, and no nodal temperature; not used with linearKinematics
    bool numericalJacobian;                       //!< AUTO: True: the Jacobian of each element by central differences of its forces, a check of the analytic one; the forces are evaluated at the integration points also with linearKinematics
    Vector temperature;                           //!< AUTO: [SI:K] the prescribed temperatures of the mesh nodes, for the thermal expansion of the material (LawThermalExpansion); empty: no thermal strain, or the temperatures of temperatureNodeNumber
    Matrix initialStress;                         //!< AUTO: [SI:Pa] the initial stress \f$\Sm_0\f$ at the integration points, one row of 6 values (Voigt: xx, yy, zz, yz, xz, xy) per point, the points of element 0 first; empty: none
    Index elementsPerTask;                        //!< AUTO: must be >= 0; the elements of one task of the parallel loops of the system, in a mesh of several types the cost of this number of elements of the mean cost; a mesh of at most this number of elements is one task
    Index temperatureNodeNumber;                  //!< AUTO: a NodeGenericODE1 with one coordinate per mesh node, the temperatures \f$T_k\f$ [SI:K] of the heat equation of the mesh, the reference coordinate of the node plus its coordinate; needs materials with a density and the group thermalCapacity; invalid: no heat equation, the temperatures are those of temperature
    Vector heatSource;                            //!< AUTO: [SI:W/m^3] the heat generated per unit reference volume, one value per mesh node or one for the whole mesh; empty: none; needs temperatureNodeNumber
    MatrixI convectionFaces;                      //!< AUTO: the faces with a heat exchange by convection, one row [element, face] per face: the row of elementNodes and the local face of the type of that element in the numbering of Abaqus (0..3 of C3D4/C3D10, 0..5 of C3D8/C3D20, 0..4 of C3D6/C3D15/C3D5), as FEMmodel.GetSolidElementFaces gives them; empty: none, the surface is insulated; needs temperatureNodeNumber
    Vector convectionCoefficients;                //!< AUTO: [SI:W/(m^2 K)] the heat transfer coefficients \f$h\f$ of convectionFaces, one per face or one for all faces
    Vector ambientTemperatures;                   //!< AUTO: [SI:K] the ambient temperatures \f$T_a\f$ of convectionFaces, one per face or one for all faces
    ArrayIndex dataNodeNumbers;                   //!< AUTO: one NodeGenericData per element, aligned with the rows of elementNodes, each with the history of the material of the element per integration point of the element (as dataNodeNumber of ObjectSolidTetrahedron), no coordinates for an element of a material without history; empty without such a material; a material with a history for the tetrahedra only
    //! AUTO: default constructor with parameter initialization
    CObjectSolidFEMParameters()
    {
        nodeNumbers = ArrayIndex();
        elementNodes = MatrixI();
        materialNumbers = ArrayIndex();
        elementMaterials = ArrayIndex();
        numberOfIntegrationPoints = 0;
        enforceFullIntegration = false;
        lumpedMass = false;
        linearKinematics = false;
        meanDilatation = false;
        numericalJacobian = false;
        temperature = Vector();
        initialStress = Matrix();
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
* @brief        A mesh of solid finite elements on nodes of type NodePoint - tetrahedra with 4 or 10 nodes (Tet4, Tet10), hexahedra with 8 or 20 nodes (Hex8, Hex20), wedges with 6 or 15 nodes (Wedge6, Wedge15) and pyramids with 5 nodes (Pyramid5), of one type or of several -, total Lagrangian, geometrically nonlinear, of material items; the elements of ObjectSolidTetrahedron and ObjectSolidElement in one object, for large meshes.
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
    static constexpr Index maxNodes = SolidTetrahedron::maxNodes; //!< HEX20
    mutable bool precomputed = false; //!< the reference data of the elements is computed
    mutable std::vector<Index> precomputedCounters; //!< the change counters of the materials of the reference data (#3522)
    //! per element its nodes, its integration points of the forces and where its data starts in the arrays below (#4075)
    struct ElementLayout
    {
        Index nodes; //!< the nodes, the entries of its row of elementNodes before the -1 padding, which give its type
        Index points; //!< the integration points of the forces
        size_t point; //!< its first point in weights, initialStress, the outputs at the points
        size_t gradient; //!< its first value in gradients, points x nodes x 3
        size_t mass; //!< its first value in nodalMass, nodes x nodes
        size_t stiffness; //!< its first value in elementStiffness and elementDamping, (3 nodes)^2
        size_t force; //!< its first value in elementForces0, 3 nodes
    };
    mutable std::vector<ElementLayout> elementLayout; //!< per element in a mesh of several types, computed in PreCompute; empty for one type
    mutable ElementLayout uniformLayout = {}; //!< a mesh of one type: its nodes and points, the offsets those of element 1, so that element e starts at e times them; nodes = 0 for several types
    mutable size_t numberOfPointsAll = 0; //!< the integration points of all elements
    mutable std::vector<Index> taskStart; //!< the elements of task t are taskStart[t] ... taskStart[t+1]-1; empty: to be computed
    mutable std::vector<Real> gradients; //!< per element, integration point and node the reference gradient of the shape function
    mutable std::vector<Real> weights; //!< per element and integration point its weight times det J0
    mutable std::vector<Real> nodalMass; //!< per element its nodal mass matrix, nodes x nodes, row by row
    mutable std::vector<Real> massIntegrals; //!< per mesh node int rho N_i dV over the mesh
    mutable std::vector<Index> nodeElementsStart; //!< the elements of mesh node k are nodeElements[nodeElementsStart[k]] ... nodeElements[nodeElementsStart[k+1]-1]
    mutable std::vector<Index> nodeElements; //!< per mesh node its elements, as element * maxNodes + local node
    mutable Real volume = 0.; //!< the reference volume of the mesh
    mutable bool constantStiffness = false; //!< linearKinematics with a material linear in the linearized strain: the element forces are f0 + K u + D v (#3857)
    mutable std::vector<Real> elementStiffness; //!< with constantStiffness per element its stiffness matrix K, 3 n x 3 n of its n nodes, row by row
    mutable std::vector<Real> elementDamping; //!< with constantStiffness and a damping per element its damping matrix D, as K; empty otherwise
    mutable std::vector<Real> elementForces0; //!< with constantStiffness per element its forces f0 at u = 0 and v = 0, of the initial stress and the thermal strain
    mutable std::vector<Real> nodalVolumes; //!< per mesh node its lumped reference volume, the share of the heat source (#3916)
    mutable std::vector<Real> nodalCapacities; //!< per mesh node its lumped heat capacity, of the material of each element (#3916, #4028)
    CObjectSolidFEMParameters parameters; //! AUTO: contains all parameters for CObjectSolidFEM

public: // AUTO:
    //! the number of elements, the rows of elementNodes
    Index NumberOfElements() const { return parameters.elementNodes.NumberOfRows(); }
    //! the nodes of an element, the entries of its row of elementNodes before the -1 padding, which give its type
    Index RowNodeCount(Index element) const
    {
        Index n = parameters.elementNodes.NumberOfColumns();
        while (n > 0 && parameters.elementNodes(element, n - 1) == -1) { n--; }
        return n;
    }
    //! the nodes of an element, after PreCompute
    Index ElementNodes(Index element) const { return uniformLayout.nodes ? uniformLayout.nodes : elementLayout[element].nodes; }
    //! the nodes, the points and the offsets of an element, after PreCompute; a mesh of one type by the strides of one
    //! element, which keeps it fast (#4075)
    ElementLayout Layout(Index element) const
    {
        if (uniformLayout.nodes == 0) { return elementLayout[element]; }
        const size_t e = (size_t)element;
        return ElementLayout{ uniformLayout.nodes, uniformLayout.points, e * uniformLayout.point, e * uniformLayout.gradient,
            e * uniformLayout.mass, e * uniformLayout.stiffness, e * uniformLayout.force };
    }
    //! the integration points of the forces of an element of nNodes nodes, by numberOfIntegrationPoints and enforceFullIntegration
    Index ElementPoints(Index nNodes) const { return SolidTetrahedron::NumberOfPoints(nNodes, parameters.numberOfIntegrationPoints, parameters.enforceFullIntegration); }
    //! the nodes, the points and the offsets of the elements into elementLayout
    void ComputeElementLayout() const;
    //! the task boundaries taskStart: tasks of about elementsPerTask elements of the mean cost, the cost of an element
    //! its points x nodes^2, so that a mesh of one type has tasks of elementsPerTask elements (#4075)
    void ComputeTasks() const;
    //! the material item materialNumbers[i]
    const CMaterial& Material(Index i) const;
    //! the index in materialNumbers of the material of an element (#4028)
    Index ElementMaterialIndex(Index element) const { return parameters.elementMaterials.NumberOfItems() ? parameters.elementMaterials[element] : 0; }
    //! the material of an element
    const CMaterial& GetMaterial(Index element) const { return Material(ElementMaterialIndex(element)); }
    //! the index in materialNumbers of the material of the nodal outputs of mesh node k, the first of the materials of its elements; after PreCompute
    Index NodeMaterialIndex(Index k) const;
    //! with linearKinematics and materials linear in the linearized strain, the stiffness and damping matrices and the forces f0 of the elements (#3857)
    void PreComputeConstantStiffness() const;
    //! what the stressUserFunction of a MaterialSolidUser gets, with the reference positions of the nodes of an element (#3688)
    MaterialSolid::UserLawContext UserLawContext(Index element, const Real* referencePositions, const Real* history = nullptr) const;
    //! the stressUserFunction of a MaterialSolidUser, for the parallel computation (#3688)
    virtual void GetUserFunctions(ResizableArray<const UserFunctionBase*>& list) const override;
    //! true with a MaterialSolidUser: the stresses call its user function, so the object is drawn in the main thread (#3688)
    virtual bool AccessFunctionsCallUserFunctions() const override;
    //! the reference positions X, the displacements u and, if v != nullptr, the velocities of the nodes of an element
    void GetElementCoordinates(Index element, ElementVector& X, ElementVector& u, ElementVector* v, ConfigurationType configuration) const;
    //! the forces of an element and, with computeJacobian, their derivatives by the positions and the velocities
    void ComputeElementForces(Index element, ElementVector& forces, bool computeJacobian, ElementMatrix& jacobianX, ElementMatrix& jacobianV) const;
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

    //! AUTO:  the tasks of the parallel loops, of about elementsPerTask elements of the mean cost each, one if there are not more elements (#3530, #4075)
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
        precomputed = false; taskStart.clear();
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

    //! AUTO:  the frames of the mesh nodes for the modified Newton in the local frame: per node the rotation of the polar decomposition of the deformation gradients integrated over its elements and summed, and the best-fit rotation of the mesh as the body rotation; none with linearKinematics
    virtual Index GetLocalNewtonFrameNodes(ConfigurationType configuration, Matrix3D& bodyRotation, std::vector<Matrix3D>& nodeRotations) const override;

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
