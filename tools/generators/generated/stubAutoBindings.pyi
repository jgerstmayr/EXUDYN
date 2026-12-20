
#stub information for class VisuGeneralContact functions
class VisuGeneralContact:
    """This structure may contains some visualization parameters in future.

    Currently, all visualization settings are controlled via SC.visualizationSettings
    """
    @overload
    def Reset(self) -> None: 
        """Reset visualization parameters to default values."""
        ...

#stub information for class GeneralContact functions
class GeneralContact:
    """Structure to define general and highly efficient contact functionality in multibody systems, allowing millions of particles, using search trees and parallelized contact computations, mainly intended for explicit solvers."""
    @overload
    def GetPythonObject(self) -> dict: 
        """Convert member variables of GeneralContact into dictionary; use this for debug only!."""
        ...
    @overload
    def Reset(self, freeMemory=True) -> None: 
        """Remove all contact objects and reset contact parameters."""
        ...
    isActive:bool
    """default = True (compute contact); if isActive=False, no contact computation is performed for this contact set."""
    verboseMode:int
    """default = 0; verboseMode = 1 or higher outputs useful information on the contact creation and computation."""
    visualization:VisuGeneralContact
    """access visualization data structure  (``returns a reference``)."""
    resetSearchTreeInterval:int
    """(default=10000) number of search tree updates (contact computation steps) after which the search tree cells are re-created; this costs some time, will free memory in cells that are not needed any more."""
    sphereSphereContact:bool
    """activate/deactivate contact between spheres."""
    sphereSphereFrictionRecycle:bool
    """False: compute static friction force based on tangential velocity; True: recycle friction from previous PostNewton step, which greatly improves convergence, but may lead to unphysical artifacts; will be solved in future by step reduction."""
    keepContactWhilePenetrating:bool
    """True: a sphere-sphere, sphere-triangle or ANCFCable2D-circle contact acts while the bodies penetrate (their gap is negative), and the damping may pull at the end of a contact - as ObjectContactSphereSphere and ObjectContactSphereTriangle do, and as the restitution models assume; False: it acts only while its contact force presses (stiffness times gap plus damping times normal velocity is negative), so the damping never pulls - except a sphere-triangle or ANCFCable2D-circle contact with an explicit solver, which acts while the bodies penetrate in both cases."""
    minRelDistanceSpheresTriangles:float
    """(default=1e-10) tolerance (relative to sphere radiues) below which the contact between triangles and spheres is ignored; used for spheres directly attached to triangles."""
    frictionProportionalZone:float
    r"""(default=0.001) velocity :math:`v_{\mu,reg}` upon which the dry friction coefficient is interpolated linearly (regularized friction model); must be greater 0; very small values cause oscillations in friction force."""
    excludeOverlappingTrigSphereContacts:bool
    """(default=True) for consistent, closed meshes, we can exclude overlapping contact triangles (which would cause holes if mesh is overlapping and not consistent!!!)."""
    excludeDuplicatedTrigSphereContactPoints:bool
    """(default=False) run additional checks for double contacts at edges or vertices, being more accurate but can cause additional costs if many contacts."""
    computeExactStaticTriangleBins:bool
    """(default=True) if True, search tree bins are computed exactly for static triangles while if False, it uses the overall (=very inaccurate) AABB of each triangle in the search tree."""
    computeContactForces:bool
    """(default=False) if True, additional system vector is computed which contains all contact force and torque contributions. In order to recover forces on a single rigid body, the respective LTG-vector has to be used and forces need to be extracted from this system vector; may slow down computations."""
    ancfCableUseExactMethod:bool
    """(default=True) if True, uses exact computation of intersection of 3rd order polynomials and contacting circles."""
    ancfCableNumberOfContactSegments:int
    """(default=1) number of segments to be used in case that ancfCableUseExactMethod=False; maximum number of segments=3."""
    ancfCableMeasuringSegments:int
    """(default=20) number of segments used to approximate geometry for ANCFCable2D elements for measuring with ShortestDistanceAlongLine; with 20 segments the relative error due to approximation as compared to 10 segments usually stays below 1e-8."""
    parallelTaskSplit:int
    """(default=12) general number of tasks per thread (min)."""
    parallelTaskSplitBoundingBoxes:int
    """(default=48) number of tasks per thread for bounding box computations."""
    parallelTaskSplitThreshold:int
    """(default=12) general threshold below which only one task per thread is used."""
    parallelTaskSplitBoundingBoxesThreshold:int
    """(default=400) threshold below which only one task per thread is used, for bounding box computations."""
    @overload
    def SetFrictionPairings(self, frictionPairings: ArrayLike) -> None: 
        """Set Coulomb friction coefficients for pairings of materials (e.g., use material 0,1, then the entries (0,1) and (1,0) define the friction coefficients for this pairing); matrix should be symmetric!.
        
        Examples:
            #set 3 surface friction types, all being 0.1:
            gContact.SetFrictionPairings(0.1*np.ones((3,3)));
        """
        ...
    @overload
    def SetFrictionProportionalZone(self, frictionProportionalZone: float) -> None: 
        """Regularization for friction (m/s); used for all contacts."""
        ...
    @overload
    def SetSearchTreeCellSize(self, numberOfCells: [int,int,int]) -> None: 
        """Set number of cells of search tree (boxed search) in x, y and z direction.
        
        Examples:
            gContact.SetSearchTreeInitSize([10,10,10])
        """
        ...
    @overload
    def SetSearchTreeBox(self, pMin: [float,float,float], pMax: [float,float,float]) -> None: 
        """Set geometric dimensions of searchTreeBox (point with minimum coordinates and point with maximum coordinates); if this box becomes smaller than the effective contact objects, contact computations may slow down significantly.
        
        Examples:
            gContact.SetSearchTreeBox(pMin=[-1,-1,-1],
                pMax=[1,1,1])
        """
        ...
    @overload
    def AddSphereWithMarker(self, markerIndex: MarkerIndex, radius: float, contactStiffness: float, contactDamping: float, frictionMaterialIndex: int) -> int: 
        """Add contact object using a marker (Position or Rigid), radius and contact/friction parameters and return localIndex of the contact item in GeneralContact; frictionMaterialIndex refers to frictionPairings in GeneralContact; contact is possible between spheres (circles in 2D) (if intraSphereContact = True), spheres and triangles and between sphere (=circle) and ANCFCable2D; contactStiffness is computed as serial spring between contacting objects, while damping is computed as a parallel damper."""
        ...
    @overload
    def AddANCFCable(self, objectIndex: ObjectIndex, halfHeight: float, contactStiffness: float, contactDamping: float, frictionMaterialIndex: int) -> int: 
        """Add contact object for an ANCF cable element, using the objectIndex of the cable element and the cable's half height as an additional distance to contacting objects (currently not causing additional torque in case of friction), and return localIndex of the contact item in GeneralContact; currently only contact with spheres (circles in 2D) possible; contact computed using exact geometry of elements, finding max 3 intersecting contact regions."""
        ...
    @overload
    def AddTrianglesRigidBodyBased(self, rigidBodyMarkerIndex: MarkerIndex, contactStiffness: float, contactDamping: float, frictionMaterialIndex: int, pointList: List[[float,float,float]], triangleList: List[[int,int,int]], staticTriangles: bool=False) -> int: 
        """Add contact object using a rigidBodyMarker (of a body), contact/friction parameters, a list of points (as 3D numpy arrays or lists; coordinates relative to rigidBodyMarker) and a list of triangles (3 indices as numpy array or list) according to a mesh attached to the rigidBodyMarker; the flag staticTriangles=True can be used to inform the contact solver that these triangles are static (fixed in space); note that static triangles have to be added before dynamic triangles; function returns starting local index of trigsRigidBodyBased at which the triangles are stored; mesh can be produced with GraphicsData2TrigsAndPoints(...); contact is possible between sphere (circle) and Triangle but yet not between triangle and triangle; frictionMaterialIndex refers to frictionPairings in GeneralContact; contactStiffness is computed as serial spring between contacting objects, while damping is computed as a parallel damper (otherwise the smaller damper would always dominate); the triangle normal must point outwards, with the normal of a triangle given with local points (p0,p1,p2) defined as n=(p1-p0) x (p2-p0), see function ComputeTriangleNormal(...)."""
        ...
    @overload
    def GetItemsInBox(self, pMin: [float,float,float], pMax: [float,float,float]) -> Union[dict,bool]: 
        """Get all items in box defined by minimum coordinates given in pMin and maximum coordinates given by pMax, accepting 3D lists or numpy arrays; in case that no objects are found, False is returned; otherwise, a dictionary is returned, containing numpy arrays with indices of obtained MarkerBasedSpheres, TrigsRigidBodyBased, ANCFCable2D, ...; the indices refer to the local index in GeneralContact which can be evaluated e.g., by GetMarkerBasedSphere(localIndex).
        
        Examples:
            gContact.GetItemsInBox(pMin=[0,1,1],
                pMax=[2,3,2])
        """
        ...
    @overload
    def GetSphereMarkerBased(self, localIndex: int, addData: bool=False) -> dict: 
        """Get dictionary with current position, orientation, velocity, angular velocity as computed in last contact iteration; if addData=True, adds stored data of contact element, such as radius, markerIndex and contact parameters; localIndex is the internal index of contact element, as returned e.g., from GetItemsInBox."""
        ...
    @overload
    def SetSphereMarkerBased(self, localIndex: int, contactStiffness: float=-1., contactDamping: float=-1., radius: float=-1., frictionMaterialIndex: int=-1) -> None: 
        """Set data of marker based sphere with localIndex (as internally stored) with given arguments; arguments that are < 0 (default) imply that current values are not overwritten."""
        ...
    @overload
    def GetTriangleRigidBodyBased(self, localIndex: int) -> dict: 
        """Get dictionary with rigid body index, local position of triangle vertices (nodes) and triangle normal; NOTE: the mesh added to contact is different from this structure, as it contains nodes and connectivity lists; the triangle index corresponds to the order as triangles are added to GeneralContact."""
        ...
    @overload
    def SetTriangleRigidBodyBased(self, localIndex: int, points: NDArray[Shape2D[3,3], float], contactRigidBodyIndex: int=-1) -> None: 
        """Set data of marker based sphere with localIndex (triangle index); points are provided as 3x3 numpy array, with point coordinates in rows; contactRigidBodyIndex<0 indicates no change of the current index (and changing this index should be handled with care)."""
        ...
    @overload
    def ShortestDistanceAlongLine(self, pStart: [float,float,float]=[0,0,0], direction: [float,float,float]=[1,0,0], minDistance: float=-1e-7, maxDistance: float=1e7, asDictionary: bool=False, cylinderRadius: float=0, typeIndex: ContactTypeIndex=ContactTypeIndex.IndexEndOfEnumList) -> Union[dict,float]: 
        """Find shortest distance to contact objects in GeneralContact along line with pStart (given as 3D list or numpy array) and direction (as 3D list or numpy array with no need to be normalized); the function returns the distance which is >= minDistance and < maxDistance; in case of beam elements, it measures the distance to the beam centerline; the distance is measured from pStart along given direction and can also be negative; if no item is found along line, the maxDistance is returned; if asDictionary=False, the result is a float, while otherwise details are returned as dictionary (including distance, velocityAlongLine (which is the object velocity in given direction and may be different from the time derivative of the distance; works similar to a laser Doppler vibrometer - LDV), itemIndex and itemType in GeneralContact); the cylinderRadius, if not equal to 0, will be used for spheres to find closest sphere along cylinder with given point and direction; the typeIndex can be set to a specific contact type, e.g., which are searched for (otherwise all objects are considered)."""
        ...
    @overload
    def UpdateContacts(self, mainSystem: "MainSystem") -> None: 
        """Update contact sets, e.g., if no contact is simulated (isActive=False) but user functions need up-to-date contact states for GetItemsInBox(...) or for GetActiveContacts(...).
        
        Examples:
            gContact.UpdateContacts(mbs)
        """
        ...
    @overload
    def GetActiveContacts(self, typeIndex: ContactTypeIndex, itemIndex: int) -> List[int]: 
        """Get list of global item numbers which are in contact with itemIndex of type typeIndex in case that the global itemIndex is smaller than the abs value of the contact pair index; a negative sign indicates that the contacting (spheres) is in Coloumb friction, a positive sign indicates a regularized friction region; in case of itemIndex==-1, it will return the list of numbers of active contacts per item for the contact type; for interpretation of global contact indices, see gContact.GetPythonObject() and documentation; requires either implicit contact computation or UpdateContacts(...) needs to be called prior to this function.
        
        Examples:
            #if explicit solver is used, we first need to update contacts:
            gContact.UpdateContacts(mbs)
            #obtain active contacts of marker based sphere 42:
            gList = gContact.GetActiveContacts(exu.ContactTypeIndex.IndexSpheresMarkerBased, 42)
        """
        ...
    @overload
    def GetSystemODE2RhsContactForces(self, copy: bool=False) -> List[float]: 
        """Get numpy array of system vector containing contribution of contact forces to system ODE2 Rhs vector; if copy=False, it will give direct (reference) access to the internal vector (note: modifications to this vector do not influence simulation!), however, which may cause problems if the system size changes or simulation is restarted; if copy=True, the vector is copied (time consuming); contributions to single objects may be extracted by checking the according LTG-array of according objects (such as rigid bodies); the contact forces vector is computed in each contact iteration;."""
        ...

#stub information for class SystemData functions
class SystemData:
    """A data structure of a MainSystem which mainly allows access to states and details of items (objects, nodes, loads, etc.).

    In particular access is given to system coordinates in all configurations, object and node coordinates, as well as to local-to-global (LTG) coordinate indices
    Here, ODE2 represents second order differential equations (and coordinates), ODE1 for first order ODEs, AE represents algebraic equations, and Data is used for data (=history) variables that represent contact states or plastic deformation which is no classical state
    The SystemData structure allows advanced access to this data, which HAS TO BE USED WITH CARE, as unexpected results and system crash might happen.
    """
    @overload
    def NumberOfLoads(self) -> int: 
        """Return number of loads in system.
        
        Examples:
            print(mbs.systemData.NumberOfLoads())
        """
        ...
    @overload
    def NumberOfMarkers(self) -> int: 
        """Return number of markers in system.
        
        Examples:
            print(mbs.systemData.NumberOfMarkers())
        """
        ...
    @overload
    def NumberOfNodes(self) -> int: 
        """Return number of nodes in system.
        
        Examples:
            print(mbs.systemData.NumberOfNodes())
        """
        ...
    @overload
    def NumberOfObjects(self) -> int: 
        """Return number of objects in system.
        
        Examples:
            print(mbs.systemData.NumberOfObjects())
        """
        ...
    @overload
    def NumberOfMaterials(self) -> int: 
        """Return number of materials in system.
        
        Examples:
            print(mbs.systemData.NumberOfMaterials())
        """
        ...
    @overload
    def NumberOfSensors(self) -> int: 
        """Return number of sensors in system.
        
        Examples:
            print(mbs.systemData.NumberOfSensors())
        """
        ...
    @overload
    def ODE2Size(self, configurationType: ConfigurationType=ConfigurationType.Current) -> int: 
        """Get size of ODE2 coordinate vector for given configuration (only works correctly after mbs.Assemble() ).
        
        Examples:
            print('ODE2 size=',mbs.systemData.ODE2Size())
        """
        ...
    @overload
    def ODE1Size(self, configurationType: ConfigurationType=ConfigurationType.Current) -> int: 
        """Get size of ODE1 coordinate vector for given configuration (only works correctly after mbs.Assemble() ).
        
        Examples:
            print('ODE1 size=',mbs.systemData.ODE1Size())
        """
        ...
    @overload
    def AEsize(self, configurationType: ConfigurationType=ConfigurationType.Current) -> int: 
        """Get size of AE coordinate vector for given configuration (only works correctly after mbs.Assemble() ).
        
        Examples:
            print('AE size=',mbs.systemData.AEsize())
        """
        ...
    @overload
    def DataSize(self, configurationType: ConfigurationType=ConfigurationType.Current) -> int: 
        """Get size of Data coordinate vector for given configuration (only works correctly after mbs.Assemble() ).
        
        Examples:
            print('Data size=',mbs.systemData.DataSize())
        """
        ...
    @overload
    def SystemSize(self, configurationType: ConfigurationType=ConfigurationType.Current) -> int: 
        """Get size of System coordinate vector for given configuration (only works correctly after mbs.Assemble() ).
        
        Examples:
            print('System size=',mbs.systemData.SystemSize())
        """
        ...
    @overload
    def GetTime(self, configurationType: ConfigurationType=ConfigurationType.Current) -> float: 
        """Get configuration dependent time.
        
        Examples:
            mbs.systemData.GetTime(exu.ConfigurationType.Initial)
        """
        ...
    @overload
    def SetTime(self, newTime: float, configurationType: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set configuration dependent time; use this access with care, e.g., in user-defined solvers.
        
        Examples:
            mbs.systemData.SetTime(10., exu.ConfigurationType.Initial)
        """
        ...
    @overload
    def AddODE2LoadDependencies(self, loadNumber: float, globalODE2coordinates: List[int]) -> None: 
        """Advanced function for adding special dependencies of loads onto ODE2 coordinates, taking a list / numpy array of global ODE2 coordinates; this function needs to be called after Assemble() and needs to contain global ODE2 coordinate indices; this list only affects implicit or static solvers if timeIntegration.computeLoadsJacobian or staticSolver.computeLoadsJacobian is set to 1 (ODE2) or 2 (ODE2 and ODE2_t dependencies); if set, it may greatly improve convergence if loads with user functions depend on some system states, such as in a load with feedback control loop; the additional dependencies are not required, if doSystemWideDifferentiation=True, however the latter option being much less efficient.
        
        For more details, consider the file doublePendulum2DControl.py in the examples directory.
        
        Examples:
            mbs.systemData.AddODE2LoadDependencies(0,[0,1,2])
            #add dependency of load 5 onto node 2 coordinates:
            nodeLTG2 = mbs.systemData.GetNodeLTGODE2(2)
            mbs.systemData.AddODE2LoadDependencies(5,nodeLTG2)
        """
        ...
    @overload
    def AddODE1LoadDependencies(self, loadNumber: float, globalODE1coordinates: List[int]) -> None: 
        """Advanced function for adding special dependencies of loads onto ODE1 coordinates, taking a list / numpy array of global ODE1 coordinates, as AddODE2LoadDependencies does for ODE2 coordinates; it needs to be called after Assemble(); only affects implicit or static solvers if timeIntegration.computeLoadsJacobian or staticSolver.computeLoadsJacobian is set to 1 or 2; the Jacobian of a load on ODE1 coordinates includes the ODE1 coordinates of its node without it.
        
        Examples:
            nodeLTG1 = mbs.systemData.GetNodeLTGODE1(2)
            mbs.systemData.AddODE1LoadDependencies(5,nodeLTG1)
        """
        ...
    @overload
    def Info(self) -> None: 
        """Print detailed information on every item; for short information use print(mbs).
        
        Examples:
            mbs.systemData.Info()
        """
        ...
    @overload
    def InfoLTG(self) -> None: 
        """Print LTG information of objects and load dependencies.
        
        Examples:
            mbs.systemData.InfoLTG()
        """
        ...
    @overload
    def GetODE2CoordinatesTotal(self, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get ODE2 system coordinates (displacements/rotation) including reference values for given configuration (default: exu.Configuration.Current); in case of exu.ConfigurationType.Reference, it only includes reference values once and is identical to GetODE2Coordinates; note that faster access to coordinates is possibly with GetODE2Coordinates(copy=False), which is not possible with GetODE2CoordinatesTotal !.
        
        Examples:
            uTotal = mbs.systemData.GetODE2CoordinatesTotal()
            #this is equivalent to:
            uTotal=mbs.systemData.GetODE2Coordinates()+mbs.systemData.GetODE2Coordinates(exu.ConfigurationType.Reference)
        """
        ...
    @overload
    def GetODE2Coordinates(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get ODE2 system coordinates (displacements/rotations) for given configuration (default: exu.Configuration.Current).
        
        Examples:
            uCurrent = mbs.systemData.GetODE2Coordinates()
        """
        ...
    @overload
    def SetODE2Coordinates(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set ODE2 system coordinates (displacements/rotations) for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetODE2Coordinates(uCurrent)
        """
        ...
    @overload
    def GetODE2Coordinates_t(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get ODE2 system coordinates (velocities) for given configuration (default: exu.Configuration.Current).
        
        Examples:
            vCurrent = mbs.systemData.GetODE2Coordinates_t()
        """
        ...
    @overload
    def SetODE2Coordinates_t(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set ODE2 system coordinates (velocities) for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetODE2Coordinates_t(vCurrent)
        """
        ...
    @overload
    def GetODE2Coordinates_tt(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get ODE2 system coordinates (accelerations) for given configuration (default: exu.Configuration.Current).
        
        Examples:
            vCurrent = mbs.systemData.GetODE2Coordinates_tt()
        """
        ...
    @overload
    def SetODE2Coordinates_tt(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set ODE2 system coordinates (accelerations) for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetODE2Coordinates_tt(aCurrent)
        """
        ...
    @overload
    def GetODE1Coordinates(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get ODE1 system coordinates (displacements) for given configuration (default: exu.Configuration.Current).
        
        Examples:
            qCurrent = mbs.systemData.GetODE1Coordinates()
        """
        ...
    @overload
    def SetODE1Coordinates(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set ODE1 system coordinates (velocities) for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetODE1Coordinates_t(qCurrent)
        """
        ...
    @overload
    def GetODE1Coordinates_t(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get ODE1 system coordinates (velocities) for given configuration (default: exu.Configuration.Current).
        
        Examples:
            qCurrent = mbs.systemData.GetODE1Coordinates_t()
        """
        ...
    @overload
    def SetODE1Coordinates_t(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set ODE1 system coordinates (displacements) for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetODE1Coordinates(qCurrent)
        """
        ...
    @overload
    def GetAECoordinates(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get algebraic equations (AE) system coordinates for given configuration (default: exu.Configuration.Current).
        
        Examples:
            lambdaCurrent = mbs.systemData.GetAECoordinates()
        """
        ...
    @overload
    def SetAECoordinates(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set algebraic equations (AE) system coordinates for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetAECoordinates(lambdaCurrent)
        """
        ...
    @overload
    def GetDataCoordinates(self, configuration: ConfigurationType=ConfigurationType.Current, copy: bool=True) -> List[float]: 
        """Get system data coordinates for given configuration (default: exu.Configuration.Current).
        
        Examples:
            dataCurrent = mbs.systemData.GetDataCoordinates()
        """
        ...
    @overload
    def SetDataCoordinates(self, coordinates: List[float], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set system data coordinates for given configuration (default: exu.Configuration.Current); invalid vector size may lead to system crash!.
        
        Examples:
            mbs.systemData.SetDataCoordinates(dataCurrent)
        """
        ...
    @overload
    def GetSystemState(self, configuration: ConfigurationType=ConfigurationType.Current) -> List[List[float]]: 
        """Get system state for given configuration (default: exu.Configuration.Current); state vectors do not include the non-state derivatives ODE1_t and ODE2_tt and the time; function is copying data - not highly efficient; format of pyList: [ODE2Coords, ODE2Coords_t, ODE1Coords, AEcoords, dataCoords].
        
        Examples:
            sysStateList = mbs.systemData.GetSystemState()
        """
        ...
    @overload
    def SetSystemState(self, systemStateList: List[List[float]], configuration: ConfigurationType=ConfigurationType.Current) -> None: 
        """Set system data coordinates for given configuration (default: exu.Configuration.Current); invalid list of vectors / vector size may lead to system crash; write access to state vectors (but not the non-state derivatives ODE1_t and ODE2_tt and the time); function is copying data - not highly efficient; format of pyList: [ODE2Coords, ODE2Coords_t, ODE1Coords, AEcoords, dataCoords].
        
        Examples:
            mbs.systemData.SetSystemState(sysStateList, configuration = exu.ConfigurationType.Initial)
        """
        ...
    @overload
    def GetSystemStateDict(self, configuration: ConfigurationType=ConfigurationType.Current, reference: bool=False) -> Dict[List[float]]: 
        """Get dictionary with copies of (or references to) system states for given configuration (default: exu.Configuration.Current), with at least the following quantities: ODE1Coords, ODE1Coords_t, ODE2Coords, ODE2Coords_t, ODE2Coords_tt, AECoords, dataCoords; we can obtain copies OR references to vectors without copying, meaning that these vectors then have read-write properties and have to be treated carefully! The dictionary's contents are subject to changes in the future; if reference=False, data is copied.
        
        Examples:
            d = mbs.systemData.GetSystemStateDict()
        """
        ...
    @overload
    def GetObjectLTGODE2(self, objectNumber: int) -> List[int]: 
        """Get object local-to-global coordinate mapping (list of global coordinate indices) for ODE2 coordinates; only available after Assemble().
        
        Examples:
            ltgObject4 = mbs.systemData.GetObjectLTGODE2(4)
        """
        ...
    @overload
    def GetObjectLTGODE1(self, objectNumber: int) -> List[int]: 
        """Get object local-to-global coordinate mapping (list of global coordinate indices) for ODE1 coordinates; only available after Assemble().
        
        Examples:
            ltgObject4 = mbs.systemData.GetObjectLTGODE1(4)
        """
        ...
    @overload
    def GetObjectLTGAE(self, objectNumber: int) -> List[int]: 
        """Get object local-to-global coordinate mapping (list of global coordinate indices) for algebraic equations (AE) coordinates; only available after Assemble().
        
        Examples:
            ltgObject4 = mbs.systemData.GetObjectLTGAE(4)
        """
        ...
    @overload
    def GetObjectLTGData(self, objectNumber: int) -> List[int]: 
        """Get object local-to-global coordinate mapping (list of global coordinate indices) for data coordinates; only available after Assemble().
        
        Examples:
            ltgObject4 = mbs.systemData.GetObjectLTGData(4)
        """
        ...
    @overload
    def GetNodeLTGODE2(self, nodeNumber: int) -> List[int]: 
        """Get node local-to-global coordinate mapping (list of global coordinate indices) for ODE2 coordinates; only available after Assemble().
        
        Examples:
            ltgNode4 = mbs.systemData.GetNodeLTGODE2(4)
        """
        ...
    @overload
    def GetNodeLTGODE1(self, nodeNumber: int) -> List[int]: 
        """Get node local-to-global coordinate mapping (list of global coordinate indices) for ODE1 coordinates; only available after Assemble().
        
        Examples:
            ltgNode4 = mbs.systemData.GetNodeLTGODE1(4)
        """
        ...
    @overload
    def GetNodeLTGAE(self, nodeNumber: int) -> List[int]: 
        """Get node local-to-global coordinate mapping (list of global coordinate indices) for AE coordinates; only available after Assemble().
        
        Examples:
            ltgNode4 = mbs.systemData.GetNodeLTGAE(4)
        """
        ...
    @overload
    def GetNodeLTGData(self, nodeNumber: int) -> List[int]: 
        """Get node local-to-global coordinate mapping (list of global coordinate indices) for Data coordinates; only available after Assemble().
        
        Examples:
            ltgNode4 = mbs.systemData.GetNodeLTGData(4)
        """
        ...

#stub information for class MainSystem functions
class MainSystem:
    """MainSystem is the class which defines a (multibody) system and it's instance if usually called ``mbs``.

    Interactions with the system are done via MainSystem, either through, e.g., ``mbs.AddObject(...)`` or with create functions, such as ``mbs.CreateRigidBody(...)``; States are accessible via ``mbs.systemData``
    The MainSystem shall only be created from a SystemContainer ``SC`` using ``SC.AddSystem()``; do not use ``exu.MainSystem()``, as the latter one would not be linked to a SystemContainer
    Having already a valid ``mbs``, you may use ``SC.AppendSystem(mbs)``
    The index that ``mbs.Add...`` returns is a handle of the item, ``oMass.mass = 2``, see {ref}``sec-itemindex``.
    """
    @overload
    def Assemble(self) -> None: 
        """Assemble items (nodes, bodies, markers, loads, ...) of multibody system; Calls CheckSystemIntegrity(...), AssembleCoordinates(), AssembleLTGLists(), AssembleInitializeSystemCoordinates(), and AssembleSystemInitialize()."""
        ...
    @overload
    def AssembleCoordinates(self) -> None: 
        """Assemble coordinates: assign computational coordinates to nodes and constraints (algebraic variables)."""
        ...
    @overload
    def AssembleLTGLists(self) -> None: 
        """Build LTG coordinate lists for objects (used to build global ODE2RHS, MassMatrix, etc. vectors and matrices) and store special object lists (body, connector, constraint, ...)."""
        ...
    @overload
    def AssembleInitializeSystemCoordinates(self) -> None: 
        """Initialize all system-wide coordinates based on initial values given in nodes."""
        ...
    @overload
    def AssembleSystemInitialize(self) -> None: 
        """Initialize some system data, e.g., generalContact objects (searchTree, etc.)."""
        ...
    @overload
    def Reset(self) -> None: 
        """Reset all lists of items (nodes, bodies, markers, loads, ...) and temporary vectors; deallocate memory."""
        ...
    @overload
    def Inspect(self, itemIndex: Any, what: InspectType=None) -> Any: 
        """What an item provides and requests: for the typed index of an object, node, marker, load or sensor and a what of type exu.InspectType, a list of exported enumeration members - the output variables (OutputVariableType; energies only where they can be computed with the current parameters), the object, node or marker type flags (ObjectType, NodeType, MarkerType), the requested node types per node (for a node marker: requirements, each a list of alternatives) or marker types per marker, the access functions of a body (AccessFunctionType); with what=None a dict of all that apply to the item; a what that does not apply raises with the list of those that do.
        
        Examples:
            mbs.Inspect(oMassPoint, exu.InspectType.OutputVariables)
            mbs.Inspect(oSpringDamper) #all that apply
        """
        ...
    @overload
    def ComputeItem(self, itemIndex: Any, what: ComputeItemType=None, localPosition: Vector3D=[0.,0.,0.], vector: Any=None) -> Any: 
        """Compute a function of an item at the current state of the system - for tests and the debugging of items: for the typed index of an object, node or marker and a what of type exu.ComputeItemType, a numpy array (a dict for the kinematics of a marker), in the coordinates of the item; localPosition is the position in a body, vector the force and torque of a Jacobian derivative; with what=None the list of what applies to the item; a what that does not apply raises with that list; the system must be assembled; exudyn.systemUtilities.NumericalJacobian gives the numerical derivative to compare with.
        
        Examples:
            mbs.ComputeItem(oBody, exu.ComputeItemType.PositionJacobian, localPosition=[0.1,0,0])
            mbs.ComputeItem(oBody) #what applies
        """
        ...
    @overload
    def GetSystemContainer(self) -> "SystemContainer": 
        """Return the systemContainer where the mainSystem (mbs) was created."""
        ...
    @overload
    def WaitForUserToContinue(self, printMessage=True, deprecationWarning=True) -> None: 
        """DEPRECATED (since 1.11.0, removed in 2029): interrupt further computation until user input --> 'pause' function; this command runs a loop in the background to have active response of the render window, e.g., to open the visualization dialog or use the right-mouse-button; behaves similar as SC.WaitForRenderEngineStopFlag()."""
        ...
    @overload
    def SendRedrawSignal(self) -> None: 
        """This function is used to send a signal to the renderer that the scene shall be redrawn because the visualization state has been updated."""
        ...
    @overload
    def GetRenderEngineStopFlag(self) -> bool: 
        """Get the current stop simulation flag; True=user wants to stop simulation."""
        ...
    @overload
    def SetRenderEngineStopFlag(self, stopFlag: bool) -> None: 
        """Set the current stop simulation flag; set to False, in order to continue a previously user-interrupted simulation."""
        ...
    @overload
    def ActivateRendering(self, flag: bool=True) -> None: 
        """Activate (flag=True) or deactivate (flag=False) rendering for this system."""
        ...
    @overload
    def SetPreStepUserFunction(self, value: Callable[["MainSystem", float],bool]) -> None: 
        """Sets a user function PreStepUserFunction(mbs, t) executed at beginning of every computation step; in normal case return True; return False to stop simulation after current step; set to 0 (integer) in order to erase user function.
        
        Note that the time t in the args, as mbs.systemData.GetTime(), is already the end of the step, which allows to compute forces consistently with trapezoidal integrators, while the state the function sees (coordinates, velocities, sensors, outputs) is the one at the start of the step, so that a controller measuring the state acts with a delay of one step. A value set here is constant during the step: the multi-stage solvers (Runge-Kutta, explicit and implicit) evaluate the system at stage times and lose their order, and a constraint offset set here may not converge; prescribe values that change with time by time user functions of the items or set them in the PreStageUserFunction, see the section Prescribed values and the stage times of the solver chapter. The PreStepUserFunction is recommended e.g., for prescribing forces or set values of actuators with generalized-alpha and the trapezoidal solvers
        
        Examples:
            def PreStepUserFunction(mbs, t):
                print(mbs.systemData.NumberOfNodes())
                if(t>1):
                    return False
                return True
            mbs.SetPreStepUserFunction(PreStepUserFunction)
        """
        ...
    @overload
    def GetPreStepUserFunction(self, asDict: bool=False) -> Callable[["MainSystem", float],bool]: 
        """Returns the preStepUserFunction."""
        ...
    @overload
    def SetPostStepUserFunction(self, value: Callable[["MainSystem", float],bool]) -> None: 
        """Sets a user function PostStepUserFunction(mbs, t) executed at end of every computation step; in normal case return True; return False to stop simulation after current step; set to 0 (integer) in order to erase user function.
        
        The difference to PreStepUserFunction, the PostStepUserFunction is called after the step has been computed, AFTER the discontinuous iterations, just BEFORE writing solution file, sensors and visualization. This allows to change or evaluate results before they are stored (e.g., do some projection).
        
        Examples:
            def PostStepUserFunction(mbs, t):
                print(mbs.systemData.NumberOfNodes())
                if(t>1):
                    return False
                return True
            mbs.SetPostStepUserFunction(PostStepUserFunction)
        """
        ...
    @overload
    def GetPostStepUserFunction(self, asDict: bool=False) -> Callable[["MainSystem", float],bool]: 
        """Returns the postStepUserFunction."""
        ...
    @overload
    def SetPostNewtonUserFunction(self, value: Callable[["MainSystem", float],[float,float]]) -> None: 
        """Sets a user function PostNewtonUserFunction(mbs, t) executed after successful Newton iteration in implicit or static solvers and after step update of explicit solvers, but BEFORE PostNewton functions are called by the solver; function returns list [discontinuousError, recommendedStepSize], containing a error of the PostNewtonStep, which is compared to [solver].discontinuous.iterationTolerance.
        
        The recommendedStepSize shall be negative, if no recommendation is given, 0 in order to enforce minimum step size or a specific value to which the current step size will be reduced and the step will be repeated; use this function, e.g., to reduce step size after impact or change of data variables; set to 0 (integer) in order to erase user function. Similar described by Flores and Ambrosio, https://doi.org/10.1007/s11044-010-9209-8
        
        Examples:
            def PostNewtonUserFunction(mbs, t):
                if(t>1):
                    return [0, 1e-6]
                return [0,0]
            mbs.SetPostNewtonUserFunction(PostNewtonUserFunction)
        """
        ...
    @overload
    def GetPostNewtonUserFunction(self, asDict: bool=False) -> Callable[["MainSystem", float],bool]: 
        """Returns the postNewtonUserFunction."""
        ...
    @overload
    def SetPreNewtonResidualUserFunction(self, value: Callable[["MainSystem", float, int, int],None]) -> None: 
        """Sets a user function PreNewtonResidualUserFunction(mbs, t, newtonIt, discontinuousIt) executed prior to computation of the Newton residual in implicit or static solvers; in the implicit Runge-Kutta solvers once per residual of all stages, with the time of the end of the step.
        
        This function returns nothing. The arguments newtonIt and discontinuousIt may be used to distinguish if the call is done at the beginning of a discontinuous iteration (newtonIt=0) or during Newton iterations (newtonIt>0). The typical use case would be to modify objects or loads in every iteration. Note that this user function is not called during Jacobian computation. If needed, the jacobian can be modified with the user function set by SetSystemJacobianUserFunction.
        
        Examples:
            def PreNewtonResidualUserFunction(mbs, t, newtonIt, discontinuousIt):
                print("t=",t,", newtonIt=",newtonIt,", discIt=",discontinuousIt)
            mbs.SetPreNewtonResidualUserFunction(PreNewtonResidualUserFunction)
        """
        ...
    @overload
    def GetPreNewtonResidualUserFunction(self, asDict: bool=False) -> Callable[["MainSystem", float, int, int],None]: 
        """Returns the preNewtonResidualUserFunction."""
        ...
    @overload
    def SetPreStageUserFunction(self, value: Callable[["MainSystem", float],None]) -> None: 
        """Sets a user function PreStageUserFunction(mbs, t) executed at the time t of each stage, before the system is evaluated there: at each stage of the explicit and implicit Runge-Kutta solvers, before each residual of generalized-alpha, the trapezoidal and the static solvers, and at the end of each step; it returns nothing; set to 0 (integer) in order to erase the user function.
        
        Values set here (loads, parameters of objects, control targets) follow the stage times, so the multi-stage solvers keep their order; it is called several times per step and per Newton iteration, so it shall be cheap and depend only on t and the system state. A constraint whose offset is set here sees no velocity of the offset; use offsetUserFunction with offsetUserFunction_t for prescribed constraints. See the section Prescribed values and the stage times of the solver chapter.
        
        Examples:
            def PreStageUserFunction(mbs, t):
                mbs.SetLoadParameter(load, 'loadVector', [10*np.sin(2*t),0,0])
            mbs.SetPreStageUserFunction(PreStageUserFunction)
        """
        ...
    @overload
    def GetPreStageUserFunction(self, asDict: bool=False) -> Callable[["MainSystem", float],None]: 
        """Returns the preStageUserFunction."""
        ...
    @overload
    def SetSystemJacobianUserFunction(self, value: Callable[["MainSystem", float, float, float, float],Any]) -> None: 
        """Sets a user function SystemJacobianUserFunction(mbs, t, factorODE2, factorODE2_t, factorODE1) executed after computation of the Newton jacobian of a static solver or an implicit timeintegrator; The function shall return additional terms for the jacobian at RHS, e.g., related to dependencies that are added by the user in the PreNewtonResidualUserFunction; RHS means that for a spring with stiffness K, the jacobian would be -K as it is computed for the RHS, see the RHS-LHS convention.
        
        If you like to completely replace the jacobian, consider using the solver's user function SetUserFunctionComputeNewtonJacobian which can be used to replace the jacobian computation; the factors factorODE2, factorODE2_t, factorODE1 must be multiplied with quantities related to ODE2 coordinates (like stiffness terms), ODE2_t velocity coordinates (like damping terms) and ODE1 quantities. The functions returns a MatrixContainer, for which the sparse format is recommended for efficiency reasons.
        
        Examples:
            def SystemJacobianUserFunction(mbs, t, factorODE2, factorODE2_t, factorODE1):
                return MatrixContainer([[factorODE2*10,0],[0,0]])
            mbs.SetSystemJacobianUserFunction(SystemJacobianUserFunction)
        """
        ...
    @overload
    def GetSystemJacobianUserFunction(self, asDict: bool=False) -> Callable[["MainSystem", float, float, float, float],Any]: 
        """Returns the systemJacobianUserFunction."""
        ...
    @overload
    def AddGeneralContact(self) -> GeneralContact: 
        """Add a new general contact, used to enable efficient contact computation between objects (nodes or markers) (`returns a reference`)."""
        ...
    @overload
    def GetGeneralContact(self, generalContactNumber: int) -> GeneralContact: 
        """Get read/write access to GeneralContact with index generalContactNumber stored in mbs; Examples shows how to access the GeneralContact object added with last AddGeneralContact() command: (`returns a reference`).
        
        Examples:
            gc=mbs.GetGeneralContact(mbs.NumberOfGeneralContacts()-1)
        """
        ...
    @overload
    def DeleteGeneralContact(self, generalContactNumber: int) -> None: 
        """Delete GeneralContact with index generalContactNumber in mbs; other general contacts are resorted (index changes!)."""
        ...
    @overload
    def NumberOfGeneralContacts(self) -> int: 
        """Return number of GeneralContact objects in mbs."""
        ...
    @overload
    def GetAvailableFactoryItems(self) -> dict: 
        """Get all available items to be added (nodes, objects, etc.); this is useful in particular in case of additional user elements to check if they are available; the available items are returned as dictionary, containing lists of strings for Node, Object, etc."""
        ...
    @overload
    def GetDictionary(self) -> dict: 
        """Return the dictionary of the system data, e.g., to copy the system or for pickling: the nodes, objects, markers, loads, sensors and materials, the system user functions, variables, systemVariables and the symbolic variables - not the state of a simulation; a GeneralContact is not copied (warning), and an object with a user function raises a ModelError unless exudyn.special.exceptions.dictionaryNonCopyable is False."""
        ...
    @overload
    def SetDictionary(self, systemDict: dict) -> None: 
        """Set the system data from a dictionary of GetDictionary(), after a Reset() of the system; used for pickling; the state is the initial state of the items, not a state of a simulation."""
        ...
    systemIsConsistent:bool
    """this flag is used by solvers to decide, whether the system is in a solvable state; this flag is set to False as long as Assemble() has not been called; any modification to the system, such as Add...(), Modify...(), etc. will set the flag to False again; this flag can be modified (set to True), if a change of e.g.~an object (change of stiffness) or load (change of force) keeps the system consistent, but would normally lead to systemIsConsistent=False."""
    interactiveMode:bool
    """set this flag to True in order to invoke a Assemble() command in every system modification, e.g., AddNode, AddObject, ModifyNode, ...; this helps that the system can be visualized in interactive mode."""
    variables:dict
    """this dictionary may be used by the user to store model-specific data, in order to avoid global Python variables in complex models; mbs.variables['myvar'] = 42  (``returns a reference``)."""
    @property
    def symbolicVariables(self) -> exudyn.symbolic.VariableSet:
        """the scope of the named symbolic variables of the model, an exudyn.symbolic.VariableSet: esym.Real(name, value, scope=mbs) creates one there, or takes the one of that name and sets its value; the symbolic user functions of the model read only these named variables and their arguments, and SymbolicSystem takes its parameters from them; mbs.Reset() empties it, and it is part of the dictionary and the pickle of the system."""
        ...
    sys:dict
    """this dictionary is used by exudyn Python libraries, e.g., solvers, to avoid global Python variables  (``returns a reference``)."""
    solverSignalJacobianUpdate:bool
    """this flag is used by solvers to decide, whether the jacobian should be updated; at beginning of simulation and after jacobian computation, this flag is set automatically to False; use this flag to indicate system changes, e.g., during time integration."""
    systemData:SystemData
    """Access to SystemData structure; enables access to number of nodes, objects, ... and to (current, initial, reference, ...) state variables (ODE2, AE, Data,...) (``returns a reference``)."""
    @overload
    def AddNode(self, pyObject: Any) -> NodeIndex: 
        """Add a node with nodeDefinition from Python node class or from a dict of its parameters, in which a key that the node type does not have raises a ValueError; returns (global) node index (type NodeIndex) of newly added node; use int(nodeIndex) to convert to int, if needed (but not recommended in order not to mix up index types of nodes, objects, markers, ...).
        
        Examples:
            item = Rigid2D( referenceCoordinates= [1,0.5,0], initialVelocities= [10,0,0])
            mbs.AddNode(item)
            nodeDict = {'nodeType': 'Point',
            'referenceCoordinates': [1.0, 0.0, 0.0],
            'initialCoordinates': [0.0, 2.0, 0.0],
            'name': 'example node'}
            mbs.AddNode(nodeDict)
        """
        ...
    @overload
    def DeleteNode(self, nodeNumber: NodeIndex, suppressWarnings: bool=False) -> None: 
        """Delete the node with nodeNumber in MainSystem; consistently renames nodes according to their new node numbers; adapts node numbers in sensors and in markers; items using deleted nodeNumber obtain invalid nodeNumber.
        
        Examples:
            mbs.DeleteNode(nodeNumber=42)
        """
        ...
    @overload
    def GetNodeNumber(self, nodeName: str) -> NodeIndex: 
        """Get node's number by name (string).
        
        Examples:
            n = mbs.GetNodeNumber('example node')
        """
        ...
    @overload
    def GetNode(self, nodeNumber: NodeIndex) -> dict: 
        """Get node's dictionary by node number (type NodeIndex).
        
        Examples:
            nodeDict = mbs.GetNode(0)
        """
        ...
    @overload
    def ModifyNode(self, nodeNumber: NodeIndex, nodeDict: dict) -> None: 
        """Modify node's dictionary by node number (type NodeIndex); a key that the node type does not have raises a ValueError.
        
        Examples:
            mbs.ModifyNode(nodeNumber, nodeDict)
        """
        ...
    @overload
    def GetNodeDefaults(self, typeName: str) -> dict: 
        """Get node's default values for a certain nodeType as (dictionary).
        
        Examples:
            nodeType = 'Point'
            nodeDict = mbs.GetNodeDefaults(nodeType)
        """
        ...
    @overload
    def GetNodeOutput(self, nodeNumber: NodeIndex, variableType: OutputVariableType, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get the ouput of the node specified with the OutputVariableType; e.g., the displacement vector; an output with one component is returned as float, with more components as numpy array (an HT for HomogeneousTransformation).
        
        Examples:
            mbs.GetNodeOutput(nodeNumber=0, variableType=exu.OutputVariableType.Displacement)
        """
        ...
    @overload
    def GetNodeODE2Index(self, nodeNumber: NodeIndex) -> int: 
        """Get index in the global ODE2 coordinate vector for the first node coordinate of the specified node.
        
        Examples:
            mbs.GetNodeODE2Index(nodeNumber=0)
        """
        ...
    @overload
    def GetNodeODE1Index(self, nodeNumber: NodeIndex) -> int: 
        """Get index in the global ODE1 coordinate vector for the first node coordinate of the specified node.
        
        Examples:
            mbs.GetNodeODE1Index(nodeNumber=0)
        """
        ...
    @overload
    def GetNodeAEIndex(self, nodeNumber: NodeIndex) -> int: 
        """Get index in the global AE coordinate vector for the first node coordinate of the specified node.
        
        Examples:
            mbs.GetNodeAEIndex(nodeNumber=0)
        """
        ...
    @overload
    def GetNodeParameter(self, nodeNumber: NodeIndex, parameterName: Union[str, int]) -> Any: 
        """Get nodes's parameter from node number (type NodeIndex) and parameterName; parameter names can be found for the specific items in the reference manual; for visualization parameters, use a 'V' as a prefix; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. NodePoint.parameterIDs.referenceCoordinates, which is faster; an ID of another item type is refused.
        
        Examples:
            mbs.GetNodeParameter(0, 'referenceCoordinates')
        """
        ...
    @overload
    def SetNodeParameter(self, nodeNumber: NodeIndex, parameterName: Union[str, int], value: Any) -> None: 
        """Set parameter 'parameterName' of node with node number (type NodeIndex) to value; parameter names can be found for the specific items in the reference manual; for visualization parameters, use a 'V' as a prefix; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. NodePoint.parameterIDs.referenceCoordinates, which is faster; an ID of another item type is refused.
        
        Examples:
            mbs.SetNodeParameter(0, 'Vshow', True)
        """
        ...
    @overload
    def AddObject(self, pyObject: Any) -> ObjectIndex: 
        """Add an object with objectDefinition from Python object class or from a dict of its parameters, in which a key that the object type does not have raises a ValueError; returns (global) object number (type ObjectIndex) of newly added object.
        
        Examples:
            item = MassPoint(name='heavy object', nodeNumber=0, mass=100)
            mbs.AddObject(item)
            objectDict = {'objectType': 'MassPoint',
            'mass': 10,
            'nodeNumber': 0,
            'name': 'example object'}
            mbs.AddObject(objectDict)
        """
        ...
    @overload
    def DeleteObject(self, objectNumber: ObjectIndex, deleteDependentItems: bool=True, suppressWarnings: bool=False) -> None: 
        """Delete the object with objectNumber in MainSystem; consistently renames objects according to their new object numbers; adapts object numbers in sensors and in markers; items using deleted objectNumber obtain invalid objectNumber; with the option deleteDependentItems (default=True) the function also delete nodes and markers which are used by the object.
        
        Examples:
            mbs.DeleteObject(objectNumber=42)
        """
        ...
    @overload
    def GetObjectNumber(self, objectName: str) -> ObjectIndex: 
        """Get object's number by name (string).
        
        Examples:
            n = mbs.GetObjectNumber('heavy object')
        """
        ...
    @overload
    def GetObject(self, objectNumber: ObjectIndex, addGraphicsData: bool=False) -> dict: 
        """Get object's dictionary by object number (type ObjectIndex); NOTE: visualization parameters have a prefix 'V'; in order to also get graphicsData written, use addGraphicsData=True (which is by default False, as it would spoil the information); without it, the graphics data is the placeholder [{'graphicsData': '<not requested>'}], which ModifyObject and SetObjectParameter take as 'keep the graphics data', so that mbs.ModifyObject(n, mbs.GetObject(n)) leaves the object as it is.
        
        Examples:
            objectDict = mbs.GetObject(0)
        """
        ...
    @overload
    def ModifyObject(self, objectNumber: ObjectIndex, objectDict: dict) -> None: 
        """Modify object's dictionary by object number (type ObjectIndex); a key that the object type does not have raises a ValueError; NOTE: visualization parameters have a prefix 'V'.
        
        Examples:
            mbs.ModifyObject(objectNumber, objectDict)
        """
        ...
    @overload
    def GetObjectDefaults(self, typeName: str) -> dict: 
        """Get object's default values for a certain objectType as (dictionary).
        
        Examples:
            objectType = 'MassPoint'
            objectDict = mbs.GetObjectDefaults(objectType)
        """
        ...
    @overload
    def GetObjectOutput(self, objectNumber: ObjectIndex, variableType: OutputVariableType, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get object's current output variable from object number (type ObjectIndex) and OutputVariableType; a connector gives its outputs in the Current and the Visualization configuration, the latter from its markers and Lagrange multipliers in the visualization state (as for drawing in a graphicsDataUserFunction), which is the end state after a solve without a running renderer; connectors whose outputs need more than these, such as coordinate markers or the continuous angle of a torsional spring, and ConstraintEquation raise a NotImplementedFeatureError in the Visualization configuration; an output with one component is returned as float, with more components as numpy array (an HT for HomogeneousTransformation)."""
        ...
    @overload
    def GetObjectOutputBody(self, objectNumber: ObjectIndex, variableType: OutputVariableType, localPosition: [float,float,float]=[0,0,0], configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get body's output variable from object number (type ObjectIndex) and OutputVariableType, using the localPosition as defined in the body, and as used in MarkerBody and SensorBody; an output with one component is returned as float, with more components as numpy array (an HT for HomogeneousTransformation).
        
        Examples:
            u = mbs.GetObjectOutputBody(objectNumber = 1, variableType = exu.OutputVariableType.Position, localPosition=[1,0,0], configuration = exu.ConfigurationType.Initial)
        """
        ...
    @overload
    def GetObjectOutputSuperElement(self, objectNumber: ObjectIndex, variableType: OutputVariableType, meshNodeNumber: int, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get output variable from mesh node number of object with type SuperElement (GenericODE2, FFRF, FFRFreduced - CMS) with specific OutputVariableType; the meshNodeNumber is the object's local node number, not the global node number!; an output with one component is returned as float, with more components as numpy array (an HT for HomogeneousTransformation).
        
        Examples:
            u = mbs.GetObjectOutputSuperElement(objectNumber = 1, variableType = exu.OutputVariableType.Position, meshNodeNumber = 12, configuration = exu.ConfigurationType.Initial)
        """
        ...
    @overload
    def GetObjectOutputIntegrationPoints(self, objectNumber: ObjectIndex, variableType: OutputVariableType, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get the output variable at the integration points of a body, as a numpy array of one row per point; for ObjectSolidFEM the points of its elements in their order, the order of its initialStress; available for ObjectSolidTetrahedron and ObjectSolidFEM: Position, Displacement (3 columns), StrainLocal, StressLocal, Strain, Stress, StrainPlasticLocal (6 columns, Voigt); in the reference configuration, the undeformed state, with zero history for a material with a history; call after mbs.Assemble().
        
        Examples:
            S = mbs.GetObjectOutputIntegrationPoints(objectNumber = 1, variableType = exu.OutputVariableType.StressLocal)
        """
        ...
    @overload
    def GetObjectParameter(self, objectNumber: ObjectIndex, parameterName: Union[str, int]) -> Any: 
        """Get objects's parameter from object number (type ObjectIndex) and parameterName; parameter names can be found for the specific items in the reference manual; for visualization parameters, use a 'V' as a prefix, e.g. 'VgraphicsData' for the graphics data of a body, a list of graphics dicts; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. ObjectMassPoint.parameterIDs.mass, which is faster; an ID of another item type is refused.
        
        Examples:
            mbs.GetObjectParameter(objectNumber = 0, parameterName = 'nodeNumber')
        """
        ...
    @overload
    def SetObjectParameter(self, objectNumber: ObjectIndex, parameterName: Union[str, int], value: Any) -> None: 
        """Set parameter 'parameterName' of object with object number (type ObjectIndex) to value; parameter names can be found for the specific items in the reference manual; for visualization parameters, use a 'V' as a prefix, e.g. 'VgraphicsData' for the graphics data of a body, a list of graphics dicts; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. ObjectMassPoint.parameterIDs.mass, which is faster; an ID of another item type is refused.
        
        Examples:
            mbs.SetObjectParameter(objectNumber = 0, parameterName = 'Vshow', value=True)
        """
        ...
    @overload
    def AddMarker(self, pyObject: Any) -> MarkerIndex: 
        """Add a marker with markerDefinition from Python marker class or from a dict of its parameters, in which a key that the marker type does not have raises a ValueError; returns (global) marker number (type MarkerIndex) of newly added marker.
        
        Examples:
            item = MarkerNodePosition(name='my marker',nodeNumber=1)
            mbs.AddMarker(item)
            markerDict = {'markerType': 'NodePosition',
              'nodeNumber': 0,
              'name': 'position0'}
            mbs.AddMarker(markerDict)
        """
        ...
    @overload
    def DeleteMarker(self, markerNumber: MarkerIndex, suppressWarnings: bool=False) -> None: 
        """Delete the marker with markerNumber in MainSystem; consistently renames markers according to their new marker numbers; adapts marker numbers in objects, loads and sensors; items using deleted markerNumber obtain invalid markerNumber.
        
        Examples:
            mbs.DeleteMarker(markerNumber=42)
        """
        ...
    @overload
    def GetMarkerNumber(self, markerName: str) -> MarkerIndex: 
        """Get marker's number by name (string).
        
        Examples:
            n = mbs.GetMarkerNumber('my marker')
        """
        ...
    @overload
    def GetMarker(self, markerNumber: MarkerIndex) -> dict: 
        """Get marker's dictionary by index.
        
        Examples:
            markerDict = mbs.GetMarker(0)
        """
        ...
    @overload
    def ModifyMarker(self, markerNumber: MarkerIndex, markerDict: dict) -> None: 
        """Modify marker's dictionary by index; a key that the marker type does not have raises a ValueError.
        
        Examples:
            mbs.ModifyMarker(markerNumber, markerDict)
        """
        ...
    @overload
    def GetMarkerDefaults(self, typeName: str) -> dict: 
        """Get marker's default values for a certain markerType as (dictionary).
        
        Examples:
            markerType = 'NodePosition'
            markerDict = mbs.GetMarkerDefaults(markerType)
        """
        ...
    @overload
    def GetMarkerParameter(self, markerNumber: MarkerIndex, parameterName: Union[str, int]) -> Any: 
        """Get markers's parameter from markerNumber and parameterName; parameter names can be found for the specific items in the reference manual; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. MarkerBodyRigid.parameterIDs.localPosition, which is faster; an ID of another item type is refused."""
        ...
    @overload
    def SetMarkerParameter(self, markerNumber: MarkerIndex, parameterName: Union[str, int], value: Any) -> None: 
        """Set parameter 'parameterName' of marker with markerNumber to value; parameter names can be found for the specific items in the reference manual; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. MarkerBodyRigid.parameterIDs.localPosition, which is faster; an ID of another item type is refused."""
        ...
    @overload
    def GetMarkerOutput(self, markerNumber: MarkerIndex, variableType: OutputVariableType, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get the ouput of the marker specified with the OutputVariableType; Displacement, Position, Velocity and Acceleration for position based markers, and RotationMatrix, Rotation, AngularVelocity(Local) and AngularAcceleration for markers providing orientation (the accelerations as described for SensorMarker); Coordinates and Coordinates_t available for coordinate markers; an output with one component is returned as float, with more components as numpy array (an HT for HomogeneousTransformation).
        
        Examples:
            mbs.GetMarkerOutput(markerNumber=0, variableType=exu.OutputVariableType.Position)
        """
        ...
    @overload
    def GetMarkerCurveOutput(self, markerNumber: MarkerIndex, s: float, segment: int=-1, configuration: ConfigurationType=ConfigurationType.Current, jacobians: bool=False) -> dict: 
        """The curve of a curve marker (MarkerRigidCurve, MarkerBeamCurve, MarkerSuperElementCurve) at the curve parameter s, evaluated with segment (-1: the segment that contains s; a user of the curve passes its own segment), as a dict: 'segment', 'position' (the 4 x 3 array of the position and its derivatives by s), 'frame' (the rotation matrix of the columns tangent, normal, binormal), 'curvature' and 'curvature_s' (the curvature vector and its derivative by s), 'velocity' and 'angularVelocity' (of the curve point at fixed s), 'frameValid'; with jacobians=True also 'positionJacobian', 'positionJacobian_s' (its derivative by s) and 'rotationJacobian', by the velocity coordinates the curve at the segment depends on, and 'coordinates', the global indices of these ODE2 coordinates, for the current configuration only; all global.
        
        Examples:
            mbs.GetMarkerCurveOutput(markerNumber=1, s=0.5)['position'][0]
        """
        ...
    @overload
    def GetMarkerSurfaceOutput(self, markerNumber: MarkerIndex, patch: int, u: float, v: float, configuration: ConfigurationType=ConfigurationType.Current, jacobians: bool=False) -> dict: 
        """The surface of a surface marker (MarkerRigidSurface) at the parameters (u, v) of a patch, as a dict: 'position', 'r_u' and 'r_v' (its derivatives by u and v), 'r_uu', 'r_uv', 'r_vv' (the second derivatives), 'normal' (the unit normal), 'normal_u' and 'normal_v' (its derivatives), 'velocity' and 'angularVelocity' (of the surface point at fixed (u, v)), 'normalValid', 'neighbours' (the patches across the edges u = 0, u = 1, v = 0, v = 1 of the patch, -1 where there is none); with jacobians=True also 'positionJacobian' and 'rotationJacobian', by the velocity coordinates the surface at the patch depends on, and 'coordinates', the global indices of these ODE2 coordinates, for the current configuration only; all global.
        
        Examples:
            mbs.GetMarkerSurfaceOutput(markerNumber=1, patch=0, u=0.5, v=0.5)['normal']
        """
        ...
    @overload
    def AddLoad(self, pyObject: Any) -> LoadIndex: 
        """Add a load with loadDefinition from Python load class or from a dict of its parameters, in which a key that the load type does not have raises a ValueError; returns (global) load number (type LoadIndex) of newly added load.
        
        Examples:
            item = mbs.AddLoad(LoadForceVector(loadVector=[1,0,0], markerNumber=0, name='heavy load'))
            mbs.AddLoad(item)
            loadDict = {'loadType': 'ForceVector',
              'markerNumber': 0,
              'loadVector': [1.0, 0.0, 0.0],
              'name': 'heavy load'}
            mbs.AddLoad(loadDict)
        """
        ...
    @overload
    def DeleteLoad(self, loadNumber: LoadIndex, deleteDependentMarkers: bool=True, suppressWarnings: bool=False) -> None: 
        """Delete the load with loadNumber in MainSystem; consistently renames loads according to their new load numbers; deleteDependentMarkers (default=True) also deletes the corresponding marker.
        
        Examples:
            mbs.DeleteLoad(loadNumber=42)
        """
        ...
    @overload
    def GetLoadNumber(self, loadName: str) -> LoadIndex: 
        """Get load's number by name (string).
        
        Examples:
            n = mbs.GetLoadNumber('heavy load')
        """
        ...
    @overload
    def GetLoad(self, loadNumber: LoadIndex) -> dict: 
        """Get load's dictionary by index.
        
        Examples:
            loadDict = mbs.GetLoad(0)
        """
        ...
    @overload
    def ModifyLoad(self, loadNumber: LoadIndex, loadDict: dict) -> None: 
        """Modify load's dictionary by index; a key that the load type does not have raises a ValueError.
        
        Examples:
            mbs.ModifyLoad(loadNumber, loadDict)
        """
        ...
    @overload
    def GetLoadDefaults(self, typeName: str) -> dict: 
        """Get load's default values for a certain loadType as (dictionary).
        
        Examples:
            loadType = 'ForceVector'
            loadDict = mbs.GetLoadDefaults(loadType)
        """
        ...
    @overload
    def GetLoadValues(self, loadNumber: LoadIndex) -> List[float]: 
        """Get current load values, specifically if user-defined loads are used; a scalar load (LoadCoordinate) as float, a vector load as numpy array."""
        ...
    @overload
    def GetLoadParameter(self, loadNumber: LoadIndex, parameterName: Union[str, int]) -> Any: 
        """Get loads's parameter from loadNumber and parameterName; parameter names can be found for the specific items in the reference manual; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. LoadForceVector.parameterIDs.loadVector, which is faster; an ID of another item type is refused."""
        ...
    @overload
    def SetLoadParameter(self, loadNumber: LoadIndex, parameterName: Union[str, int], value: Any) -> None: 
        """Set parameter 'parameterName' of load with loadNumber to value; parameter names can be found for the specific items in the reference manual; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. LoadForceVector.parameterIDs.loadVector, which is faster; an ID of another item type is refused."""
        ...
    @overload
    def AddSensor(self, pyObject: Any) -> SensorIndex: 
        """Add a sensor with sensor definition from Python sensor class or from a dict of its parameters, in which a key that the sensor type does not have raises a ValueError; returns (global) sensor number (type SensorIndex) of newly added sensor.
        
        Examples:
            item = mbs.AddSensor(SensorNode(sensorType= exu.SensorType.Node, nodeNumber=0, name='test sensor'))
            mbs.AddSensor(item)
            sensorDict = {'sensorType': 'Node',
              'nodeNumber': 0,
              'fileName': 'sensor.txt',
              'name': 'test sensor'}
            mbs.AddSensor(sensorDict)
        """
        ...
    @overload
    def DeleteSensor(self, sensorNumber: SensorIndex, suppressWarnings: bool=False) -> None: 
        """Delete the marker with sensorNumber in MainSystem; consistently renames sensors according to their new sensor numbers; adapts sensor numbers in sensors; items using deleted sensorNumber obtain invalid sensorNumber.
        
        Examples:
            mbs.DeleteSensor(sensorNumber=42)
        """
        ...
    @overload
    def GetSensorNumber(self, sensorName: str) -> SensorIndex: 
        """Get sensor's number by name (string).
        
        Examples:
            n = mbs.GetSensorNumber('test sensor')
        """
        ...
    @overload
    def GetSensor(self, sensorNumber: SensorIndex) -> dict: 
        """Get sensor's dictionary by index.
        
        Examples:
            sensorDict = mbs.GetSensor(0)
        """
        ...
    @overload
    def ModifySensor(self, sensorNumber: SensorIndex, sensorDict: dict) -> None: 
        """Modify sensor's dictionary by index; a key that the sensor type does not have raises a ValueError.
        
        Examples:
            mbs.ModifySensor(sensorNumber, sensorDict)
        """
        ...
    @overload
    def GetSensorDefaults(self, typeName: str) -> dict: 
        """Get sensor's default values for a certain sensorType as (dictionary).
        
        Examples:
            sensorType = 'Node'
            sensorDict = mbs.GetSensorDefaults(sensorType)
        """
        ...
    @overload
    def GetSensorValues(self, sensorNumber: SensorIndex, configuration: ConfigurationType=ConfigurationType.Current) -> List[float]: 
        """Get sensors's values for configuration; one value is returned as float, more values as numpy array."""
        ...
    @overload
    def GetSensorStoredData(self, sensorNumber: SensorIndex) -> ArrayLike: 
        """Get sensors's internally stored data as matrix (all time points stored); rows are containing time and sensor values as obtained by sensor (e.g., time, and x, y, and z value of position)."""
        ...
    @overload
    def SetSensorStoredData(self, sensorNumber: SensorIndex, index: int, row: ArrayLike) -> None: 
        """Set a row of the internally stored data of a sensor with storeInternal=True, the counterpart of GetSensorStoredData; row is [time, value0, value1, ...] as GetSensorStoredData returns it and has the length of the stored rows; index counts as for a Python list, -1 is the last row, an index at or beyond the end (or -1 without rows) appends the row; for a sensor with RotationVector, the last row is the value it continues from, also at the start of the next simulation, e.g. a joint that starts after two turns.
        
        Examples:
            mbs.SetSensorStoredData(sensorNumber, -1, [0, 0, 0, 4*pi])
        """
        ...
    @overload
    def GetSensorParameter(self, sensorNumber: SensorIndex, parameterName: Union[str, int]) -> Any: 
        """Get sensors's parameter from sensorNumber and parameterName; parameter names can be found for the specific items in the reference manual; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. SensorBody.parameterIDs.localPosition, which is faster; an ID of another item type is refused."""
        ...
    @overload
    def SetSensorParameter(self, sensorNumber: SensorIndex, parameterName: Union[str, int], value: Any) -> None: 
        """Set parameter 'parameterName' of sensor with sensorNumber to value; parameter names can be found for the specific items in the reference manual; the parameter is given by its name or by its ID, an int from parameterIDs of the item class, e.g. SensorBody.parameterIDs.localPosition, which is faster; an ID of another item type is refused."""
        ...
    @overload
    def AddMaterial(self, pyObject: Any) -> MaterialIndex: 
        """Add a material from its dictionary (or a material class of exudyn.itemInterface); returns the material number (type MaterialIndex); the name must be unique, an empty name gives 'material<n>'.
        
        Examples:
            steel = mbs.AddMaterial({'materialType': 'SolidBasic', 'name': 'steel', 'density': 7850,
              'youngsModulus': 2.1e11, 'poissonsRatio': 0.3,
              'damping': {'lawType': 'DampingRayleigh', 'alpha': 0, 'beta': 1e-4}})
        """
        ...
    @overload
    def DeleteMaterial(self, materialNumber: MaterialIndex) -> None: 
        """Delete the material with materialNumber; the materials after it get the numbers one smaller, and their default names and the objects that use them follow; a material that an object uses is not deleted (a ValueError).
        
        Examples:
            mbs.DeleteMaterial(materialNumber=0)
        """
        ...
    @overload
    def GetMaterialNumber(self, materialName: str) -> MaterialIndex: 
        """Get the material's number by its name (string); an invalid index if there is none.
        
        Examples:
            n = mbs.GetMaterialNumber('steel')
        """
        ...
    @overload
    def GetMaterial(self, materialNumber: MaterialIndex) -> dict: 
        """Get the material's dictionary by its number, a copy.
        
        Examples:
            materialDict = mbs.GetMaterial(0)
        """
        ...
    @overload
    def ModifyMaterial(self, materialNumber: MaterialIndex, materialDict: dict) -> None: 
        """Modify the material with the keys of a dictionary; keys not given keep their values; the materialType cannot change.
        
        Examples:
            mbs.ModifyMaterial(materialNumber, {'youngsModulus': 7e10})
        """
        ...
    @overload
    def GetMaterialDefaults(self, typeName: str) -> dict: 
        """Get the default dictionary of a material type: SolidBasic, SolidNeoHooke, SolidMooneyRivlin or SolidUser; every parameter zero.
        
        Examples:
            materialDict = mbs.GetMaterialDefaults('SolidBasic')
        """
        ...
    @overload
    def GetSolutionData(self, source: str="auto") -> dict: 
        """Get the solution of the last simulation as a dictionary as of exudyn.utilities.LoadSolutionFile, with 'data' (the rows [time, coordinates, ...]), 'columnsExported' (the sizes [nODE2, nVel2, nAcc2, nODE1, nVel1, nAlgebraic, nData]), 'nColumns', 'nRows' and 'source' ('internal' or the name of the file); source='internal' gives the rows kept in memory with simulationSettings.solution.storeInternal, source='file' the solution file of the last simulation settings, and source='auto' the rows in memory unless they stopped at solution.internalSizeLimit, then the file, then the rows up to the limit; if the rows in memory have different sizes, 'data' is a list of rows and 'columnsExported' a list of their sizes.
        
        Examples:
            solution = mbs.GetSolutionData()
            print(solution['nRows'], solution['source'])
        """
        ...
    @overload
    def ResetSolutionData(self) -> None: 
        """Remove the rows of the solution kept in memory (simulationSettings.solution.storeInternal) and free their memory."""
        ...
    @overload
    def GetMaterialHistorySize(self, materialNumber: MaterialIndex) -> int: 
        """Get the number of history variables per integration point of a material, which a solid element keeps in its data node: of LawPlasticityJ2, of the branches of LawViscoelasticMaxwell, numberOfHistoryVariables of MaterialSolidUser; 0 without history.
        
        Examples:
            nHistory = mbs.GetMaterialHistorySize(0)
        """
        ...
    @overload
    def GetMaterialParameter(self, materialNumber: MaterialIndex, parameterName: Union[str, int]) -> Any: 
        """Get a parameter of a material by its name, 'youngsModulus', or its path in a group, 'damping.beta'; a group, 'damping', gives its dict; the parameter is given by its name or by its ID, an int from parameterIDs of the material class, e.g. MaterialSolidBasic.parameterIDs.damping.beta, which is faster; an ID of another material type is refused.
        
        Examples:
            E = mbs.GetMaterialParameter(0, 'youngsModulus')
        """
        ...
    @overload
    def SetMaterialParameter(self, materialNumber: MaterialIndex, parameterName: Union[str, int], value: Any) -> None: 
        """Set a parameter of a material by its name, 'youngsModulus', or its path in a group, 'damping.beta'; a group, 'damping', is set from a dict of its parameters; the parameter is given by its name or by its ID, as in GetMaterialParameter; it acts in the next evaluation, also during a simulation.
        
        Examples:
            mbs.SetMaterialParameter(0, 'damping.beta', 2e-4)
        """
        ...

#stub information for class Renderer functions
class Renderer:
    """The Renderer is the substructure of SystemContainer that collects rendering and visualization interaction, in particular starting and stopping the renderer, image retrieval and materials.

    Rendering is done for a single SystemContainer, which may include several MainSystems
    Note that visualizationSettings are directly accessible from the SystemContainer.
    """
    @overload
    def Start(self, verbose=0) -> bool: 
        """Start OpenGL rendering engine (in separate thread) for visualization of rigid or flexible multibody system; use verbose=1 to output information during OpenGL window creation; verbose=2 produces more output and verbose=3 gives a debug level; some of the information will only be seen in windows command (powershell) windows or linux shell, but not inside iPython of e.g., Spyder."""
        ...
    @overload
    def Stop(self) -> None: 
        """Stop OpenGL rendering engine; uses timeout in multithreading."""
        ...
    @overload
    def IsActive(self) -> bool: 
        """Returns True if GLFW renderer is available and running; otherwise False."""
        ...
    @overload
    def Attach(self) -> bool: 
        """Links the SystemContainer to the render engine, such that the changes in the graphics structure drawn upon updates, etc.; done automatically on creation of SystemContainer; return False, if no renderer exists (e.g., compiled without GLFW) or cannot be linked (if other SystemContainer already linked)."""
        ...
    @overload
    def Detach(self) -> bool: 
        """DEPRECATED (since 1.11.0, removed in 2029): Releases the SystemContainer from the render engine; return True if successfully released, False if no GLFW available or detaching failed."""
        ...
    @overload
    def StopSimulation(self, forceQuit: bool=True) -> None: 
        """Stop the simulation as closing the render window does: a running simulation ends after its current step, quietly and without an error, as if the user had stopped it; with forceQuit=True (default) a simulation that starts later ends before its first step as well, until mbs.SetRenderEngineStopFlag(False) resets it - which is what pressing Escape or closing the window does.
        
        Works without an open renderer, e.g. from a user function, another thread or a test
        
        Examples:
            SC.renderer.StopSimulation()
        """
        ...
    @overload
    def DoIdleTasks(self, waitSeconds: float=-1., printPauseMessage: bool=True, pollEvents: bool=True) -> bool: 
        """Interrupt further computation until user input (Space, 'Q', Escape-key), representing a PAUSE function; this command runs a loop in the background to have active response of the render window, e.g., to open the visualization dialog or use the right-mouse-button; replaces former SC.WaitForRenderEngineStopFlag() and mbs.WaitForUserToContinue(); call this function in order to interact with Renderer window; use waitSeconds in order to run this idle tasks while animating a model (e.g., waitSeconds=0.04), use waitSeconds=0 without waiting, or use waitSeconds=-1 (default) to wait until window is closed; pollEvents=False: the renderer draws and runs queued commands, but leaves the window events to the event loop that called it - a tkinter dialog calling this from its after-callback on macOS, where both share one event loop; NOTE: may also first initialize renderState from visualizationSettings (if renderer is inactive).
        
        Examples:
            SC.renderer.DoIdleTasks()
        """
        ...
    @overload
    def EnableView(self, viewID: int, createWindow: bool=True) -> None: 
        """Enables a specified view (1,2 or 3) additionally to the main view (0); a window is created if createWindow=True; otherwise the view has no window and RedrawAndGetImage(viewID=...) draws its images, with the modern renderer offscreen at the size of view*.window.renderWindowSize while the renderer runs, or with useRaytracer=True - e.g. the cameras of a robot, each a marker that camera.trackMarker of the view follows; NOTE: additional views cause slightly more workload for the renderer which is why they are disabled by default; failure to create the view usually results in an exception; to check whether the view exists, check the according RenderState regarding viewEnabled and windowOpen; a view that is enabled starts with the scene size (maxSceneSize, boundingBox) of view 0, which sets its clipping planes until the scene is computed for the view - by the active renderer at its next update, or by ZoomAll."""
        ...
    @overload
    def DisableView(self, viewID: int) -> None: 
        """Disables a specified view (1,2 or 3) and (if created) closes the according window; NOTE: in case of renderer.Stop(), all views are closed; NOTE: if you still aim to use the view without the window, you have to enable the view again EnableView(..., createWindow=False)."""
        ...
    @overload
    def ZoomAll(self, computeMaxScene: bool=True, viewID: int=0) -> None: 
        """Send zoom all signal, which will perform zoom all at next redraw request; if renderer is inactive (renderer.IsActive()=0), it will perform computations for renderState, thus at the next RedrawAndGetImage() having the full view as with the OpenGL renderer; NOTE: in case of OpenGL, call ZoomAll() after renderer.Start(); NOTE: may also first initialize renderState from visualizationSettings (if renderer is inactive)."""
        ...
    @overload
    def ZoomToItem(self, itemIndex: NodeIndex | ObjectIndex | MarkerIndex | LoadIndex | SensorIndex, mbsNumber: int=0, viewID: int=0) -> bool: 
        """Center the view on the graphics of one item and zoom such that it fills the window, as ZoomAll does for the scene; itemIndex is the NodeIndex, ObjectIndex, MarkerIndex, LoadIndex or SensorIndex the Add functions return, mbsNumber the number of its system in the SystemContainer; with an active renderer this happens at its next update and the function returns True, else now, and it returns False if the item draws nothing; in the render window, CTRL+A zooms to the item selected with the left mouse button.
        
        Examples:
            SC.renderer.ZoomToItem(oBody)
        """
        ...
    @overload
    def SetModelView(self, zoom: float=0, rotationVector: [float,float,float]=[0,0,0], centerPoint: [float,float,float]=[0,0,0], viewID: int=0) -> None: 
        """Adjusts the current view in renderState; rotationVector and centerPoint transform the modelView while zoom is half the visible height of the scene, from the center to the top border of the window (in a model-centric perspective view: in the plane of the centerPoint); rotationVector is the axis of rotation times the angle in radiant; centerPoint is in the coordinates of the view: a point p of the model is at the center with centerPoint = R @ p, R the rotation matrix of rotationVector; zoom=0 fits the scene in the rotation given, as ZoomAll: zoom and centerPoint are computed from the scene and the centerPoint given is not used; use this function in particular for raytracing before RedrawAndGetImage() or with regular OpenGL after renderer.Start(); you can also store the renderState and write the full renderState alternatively; NOTE: without an active renderer, the first call initializes renderState from visualizationSettings and computes the scene size of the view; the view set is kept for the following images.
        
        Examples:
            SC.renderer.SetModelView(10,[0,0,pi],[2.5,0,0])
            image=SC.renderer.RedrawAndGetImage()
        """
        ...
    @overload
    def RedrawAndSaveImage(self, viewID: int=0) -> None: 
        """Redraw openGL scene and save image (command waits until process is finished); uses the current rendering engine (OpenGL or raytracer)."""
        ...
    @overload
    def RedrawAndGetImage(self, useRaytracer: bool=False, viewID: int=0) -> NDArray[np.uint8]: 
        """Redraw scene and return image in numpy-format, containing a 3-dimensional array with 3 matrices of RGB channels; the shape is according to (height,width,3) where height and width represent the window pixels defined in visualizationSettings.window.renderWindowSize (Note: in case that raytracer.imageSizeFactor>1 the retrieved image size is smaller by the imageSizeFactor!); command waits until process is finished; if useRaytracer=False, the renderer draws the image: a started renderer (renderer.Start(), with exudyn.special.userInterface.hiddenRenderWindow it stays hidden) returns it after about one frame; without Start(), the modern renderer draws it in the calling thread without a window on Direct3D 11 and Metal (the first image sets up the device, the scene fitted as by Start()), while with OpenGL the renderer must be started; a view enabled without a window is drawn offscreen by the modern renderer; if useRaytracer=True, the software raytracer is used which runs completely without GLFW and OpenGL (e.g., on a supercomputer); it draws the current state, or a state written into the Visualization configuration, e.g. a row of a solution file by SetSolutionState(..., exu.ConfigurationType.Visualization), until the current state is written or a solver runs; NOTE: in case of useRaytracer=True the displayScaling factor is only available if the OpenGL renderer has been opened once; otherwise e.g., SC.renderer.SetState({'displayScaling':1.5}) has to be used to adjust it; NOTE: may also first initialize renderState from visualizationSettings (if renderer is inactive).
        
        Examples:
            import matplotlib.pyplot as plt
            image=SC.renderer.RedrawAndGetImage()
            plt.imshow(image)
            plt.axis('off')
            plt.show()
        """
        ...
    @overload
    def GetGraphicsData(self, flatShapes=False) -> dict: 
        """The drawing elements of the scene as a dictionary of numpy arrays: what the renderer would draw, as data.
        
        It is built without a window, the way `RedrawAndGetImage(True)` builds it, so it works with `EXUDYN_SUPPRESS_UI_WINDOW_OPEN` set and needs no OpenGL; zoom, model view and window size are not part of it. It is the current state, or a state written into the Visualization configuration, as for `RedrawAndGetImage(True)`. The keys `lines`, `spheres`, `circles`, `texts` and `triangles` each hold a dictionary whose `items` is an int array of shape (n,3) - the system number, the `exudyn.ItemType` value and the index of the item that drew the element, or `[-1, 0, code]` for a static element of the scene; the `lines` include the sensor traces of `visualizationSettings.sensors.traces` of the main view, each with the sensor that drew it; then `points` and `colors` (RGBA, per vertex for lines and triangles), and per kind `radius` and `resolution` (spheres), `radius` and `numberOfSegments` (circles), `fontSize`, `offset` and the list `text` (texts), `normals` and `hiddenEdges` (triangles), the int whose bit k is set if the edge k from point k to point k+1 is not drawn as an edge, such as the diagonal of a quadrilateral of a mesh. The curved shapes are kept as they are under `triangles6` (6-node triangles: `points`, `normals` and `colors` of shape (n,6,3) / (n,6,4), nodes as in the key `triangles6` of a TriangleList; the normals given, else those of the geometry; `hiddenEdges` as for `triangles`, the edge k from corner k to corner k+1) and `lines3` (quadratic lines: `points` (n,3,3) and `colors` (n,3,4), the end points and then the mid node); `texturedTriangles` holds the triangles with a texture as `triangles` does, and `textureCoordinates` (n,3,2) and the list `texture` of the names of their textures; with`flatShapes=True` these two are empty and their shapes are among `triangles` and `lines` instead, refined once - 4 triangles on the 6 nodes, their edges inside hidden, 2 lines on the 3 nodes - independently of the tiling settings, which only the renderers apply. `formatVersion` is 1. It is the oracle of the graphics tests: the number of elements per item is exact, coordinates are floats and are compared with a tolerance
        
        Examples:
            data = SC.renderer.GetGraphicsData()
            print(len(data['triangles']['items']), 'triangles')
        """
        ...
    @overload
    def GetDiagnosis(self, viewID: int=0) -> dict: 
        """The renderer diagnosis of a view, which CTRL+F2 shows in the status line of the render window, as a dictionary: `text`, the lines of the status line; `shown`, the setting `window.showRendererDiagnosis` of the view, which CTRL+F2 switches; `drawingMode`, the renderer and its device (`modern renderer, Direct3D 11 ...`, `OpenGL 1.x renderer, <version> / <graphics card>`, `raytracer`, or `no render window`); `framesPerSecond` of the window and `drawTime`, the mean time in seconds the CPU takes to draw the scene of a frame, `graphicsUpdatesPerSecond`, the builds of the graphics data, and `buildTime`, the mean time of a build in the render loop, each measured over 0.5 seconds (0 without a render window); `windowSize` and `displayScaling`; the counts of the scene as the renderer draws it, each primitive once and without the texts and lines of the status line and the coordinate system: `triangles` (all faces, also those of the instances and of the spheres), `instanceTriangles`, `sphereTriangles`, `lines` (lines, the segments of circles, the edges of the faces, the sensor traces, spheres drawn as points), `texts`, `spheres` and `instances` (bodies drawn as an instance of their mesh); the counts follow the switches of the scene of the view (`showFaces`, `showFaceEdges`, `showLines`, ...) and are computed also without a render window.
        
        Examples:
            d = SC.renderer.GetDiagnosis()
            print(d['triangles'], 'triangles,', d['lines'], 'lines')
        """
        ...
    @overload
    def GetState(self, viewID: int=0) -> dict: 
        """Get dictionary with current render state (openGL zoom, modelview, etc.).
        
        Examples:
            SC = exu.SystemContainer()
            renderState = SC.renderer.GetState()
            print(renderState['zoom'])
        """
        ...
    @overload
    def GetDictionary(self) -> dict: 
        """What the renderer holds besides visualizationSettings, as a dictionary: 'materials', the list of the materials as GraphicsMaterialList.GetDict gives them, 'scopeGraphics', the static graphics of the scopes as scopes.GetGraphics gives them, 'controls', the buttons, sliders and labels as GetControls gives them, 'states', the render states of the enabled views by their number, as GetState gives them, and 'textures', the list of the textures as GetTexture gives them.
        
        Examples:
            rendererData = SC.renderer.GetDictionary()
            SC.renderer.SetDictionary(rendererData)
        """
        ...
    @overload
    def SetDictionary(self, values: dict) -> None: 
        """Set the materials, the static graphics of the scopes, the buttons, sliders and labels (with their IDs; the user function stays), the render states of the views and the textures from a dictionary as GetDictionary gives it; a key left out stays as it is, an unknown key raises; materials beyond the existing ones are appended, a state is set as SetState(state, waitForRendererFullStartup=False, viewID) sets it, which needs the view enabled, and a texture is added as AddTexture adds it, replacing the image of its name."""
        ...
    @overload
    def SetState(self, renderState: dict, waitForRendererFullStartup: bool=True, viewID: int=0) -> None: 
        """Set current render state (openGL zoom, modelview, etc.) with given dictionary; usually, this dictionary has been obtained with GetRenderState; waitForRendererFullStartup is used to wait at startup for the first frame to be drawn (and zoom all to be set), but be be set False in case of performance issues; currentWindowSize and currentWindowPosition go into renderWindowSize and renderWindowPosition of the view, and an open window is resized and moved to them at the next update of the renderer; NOTE: before setting available state values, this function may also first initialize renderState from visualizationSettings (if renderer is inactive).
        
        Examples:
            SC = exu.SystemContainer()
            SC.renderer.SetState(renderState)
        """
        ...
    @overload
    def RestoreSavedState(self, viewID: int=0) -> bool: 
        """Restore the render state that exu.sys holds: renderer.Stop() saves the state of every open view there, so this brings back the view of the previous run, with the size and position of its window; returns False if nothing has been saved yet, which is not an error but the ordinary case on the first run of a script; it replaces the two lines that tested for renderState in exu.sys and called SetState with it.
        
        Examples:
            SC = exu.SystemContainer()
            SC.renderer.Start()
            SC.renderer.RestoreSavedState()
        """
        ...
    @overload
    def GetMouseCoordinates(self, useOpenGLcoordinates: bool=False, viewID: int=0) -> [float,float]: 
        """Get current mouse coordinates as list [x, y]; x and y being floats, as returned by GLFW, measured from top left corner of window; use GetCurrentMouseCoordinates(useOpenGLcoordinates=True) to obtain OpenGLcoordinates of projected plane."""
        ...
    @overload
    def GetItemSelection(self, resetSelection: bool=True, viewID: int=0) -> [int,int,int,float]: 
        """Get selected item in render state; option to reset selected item afterwards; item is selected in the render window with the left mouse button (visualizationSettings.interactive.advanced.selectionDoubleClick); returns [mbs number, ItemType, ItemIndex, depth] where depth is the Z-depth in the current view; note that only items of the categories activated in visualizationSettings.interactive.selectionLeftMouseItemTypes are returned; NOTE: if itemType == 0, no item has been selected; GetSelectionPosition gives the point of the item's surface at the selected pixel."""
        ...
    @overload
    def GetSelectionPosition(self, viewID: int=0) -> Union[List[float], None]: 
        """Get the point [x, y, z] in global coordinates on the surface of the item of the last selection in the render window (by the mouse, or exudyn.special.renderer.SelectAt), at the selected pixel, from the depth buffer of the renderer: accurate to the depth resolution, and within about one pixel on a surface seen at a slant with the OpenGL 1.x renderer, whose selection has the minimal depth of an area of 3 pixels; e.g. to find the face of a part under the mouse; returns None if the last selection found no item; the point is kept until the next selection, also if GetItemSelection resets the selection."""
        ...
    @overload
    def ResetState(self) -> None: 
        """Reset renderState in all views to default values using current visualizationSettings; usually this does not have to be called!."""
        ...
    @overload
    def SendRedrawSignal(self) -> None: 
        """This function is used to send a signal to the renderer that all MainSystems (mbs) shall be redrawn."""
        ...
    @overload
    def GetRenderCount(self) -> bool: 
        """Returns the number of rendered OpenGL images; can be used to determine if image has been drawn by comparing to previous counter; also shows that first image has been drawn (needed for zoom all)."""
        ...
    @overload
    def AddTexture(self, name: str, image: ArrayLike, interpretation: TextureInterpretation=TextureInterpretation.RGBA, flags: TextureFlags | int=0) -> None: 
        """Add a texture by its name, or replace the image of a name, for the triangle lists that refer to it with the key 'texture'; the textures are shared by all SystemContainers and are added before the graphics data that uses them; image is a numpy array of shape (height, width) or (height, width, channels) with 1, 3 or 4 channels, of uint8 or of floats in [0, 1]; its first row is the top of the image, at the texture coordinate v=1; interpretation is a TextureInterpretation, which says how the channels are drawn; flags are TextureFlags combined with |, e.g. exu.TextureFlags.Nearest | exu.TextureFlags.Clamp, or 0 for none; names starting with 'exudyn.' are reserved.
        
        Examples:
            import numpy as np
            image = np.zeros((64,64,3), dtype=np.uint8)
            image[:32,:,0] = 255 #upper half red
            SC.renderer.AddTexture('redTop', image, interpretation=exu.TextureInterpretation.RGB, flags=exu.TextureFlags.Nearest)
        """
        ...
    @overload
    def RemoveTexture(self, name: str) -> bool: 
        """Remove a texture by its name; triangles that refer to it are drawn without texture; returns False if no texture has this name."""
        ...
    @overload
    def GetTexture(self, name: str) -> dict: 
        """A texture as a dict: 'name', 'image', the pixels as AddTexture takes them - a numpy array of uint8 of shape (height, width) for TextureInterpretation.Grey and (height, width, channels) otherwise, its first row the top of the image -, 'interpretation', the name of the TextureInterpretation, e.g. 'RGB', and 'flags', the TextureFlags as int; GetDictionary and SC.GetDictionary give all textures this way, so that they can be saved, e.g. with SaveDictToHDF5; raises for an unknown name.
        
        Examples:
            texture = SC.renderer.GetTexture('redTop')
            print(texture['image'].shape, texture['interpretation'])
        """
        ...
    @overload
    def GetTextureNames(self) -> list[str]: 
        """The names of the textures added with AddTexture, in the order they were added."""
        ...
    @overload
    def AddButton(self, text: str, location: list[list[float]] | None=None, toggle: bool=False, state: float=0., fontSize: float | None=None, color: list[float] | None=None, backgroundColor: list[float] | None=None, view: int=0) -> int: 
        """Add a button to the render window; a push button (toggle=False) has the state 0 and sends 1 to the user function when it is released over the button, a toggle button switches its state between 0 and 1 when released and sends the new state; location is [[x0, y0], [x1, y1]], the corners relative to the window from its top left corner, values in [0, 1], so that it scales with the window (None: [[0, 0], [0.1, 0.05]]); the text is centered, a text wider than the element is drawn in full beyond its frame, with a halo in backgroundColor; fontSize is in points as window.globalFontSize, scaled with the display scaling; color is the color of the text, backgroundColor the color of the element, whose alpha value is its transparency; None takes fontSize, textColor and backgroundColor of visualizationSettings.interactive.controls when the element is added; view is the view it is drawn in; returns the ID of the element, which the user function receives; elements added later are drawn over earlier ones and take the mouse first, after the icon bar; they are in saved and raytraced images only if visualizationSettings.interactive.controls.showInImages is True.
        
        Examples:
            bStart = SC.renderer.AddButton('start', location=[[0.02, 0.02], [0.15, 0.08]])
            bLight = SC.renderer.AddButton('light', location=[[0.02, 0.1], [0.15, 0.16]], toggle=True)
        """
        ...
    @overload
    def AddSlider(self, text: str, location: list[list[float]] | None=None, minMax: list[float] | None=None, value: float | None=None, format: str="= {:.3g}", fontSize: float | None=None, color: list[float] | None=None, backgroundColor: list[float] | None=None, view: int=0, log: bool=False) -> int: 
        """Add a slider to the render window, whose value in minMax = [min, max] (None: [0, 1]) is set by dragging it with the left mouse button or by the mouse wheel over it (1/100 of the track per step, with CTRL 1/1000); with log=True the position on the track is the logarithm of the value, each decade equally long, for a range over several decades, which needs 0 < min; it sends each new value to the user function; value is its initial value (None: min); format writes the value after the text and a space, a Python format with {} or {:.Nf}, {:.Ne}, {:.Ng}, e.g. '= {:.2f} rad' (default '= {:.3g}'), or empty for no value; location is [[x0, y0], [x1, y1]], the corners relative to the window from its top left corner, values in [0, 1], so that it scales with the window (None: [[0, 0], [0.1, 0.05]]); the text is centered, a text wider than the element is drawn in full beyond its frame, with a halo in backgroundColor; fontSize is in points as window.globalFontSize, scaled with the display scaling; color is the color of the text, backgroundColor the color of the element, whose alpha value is its transparency; None takes fontSize, textColor and backgroundColor of visualizationSettings.interactive.controls when the element is added; view is the view it is drawn in; returns the ID of the element, which the user function receives; elements added later are drawn over earlier ones and take the mouse first, after the icon bar; they are in saved and raytraced images only if visualizationSettings.interactive.controls.showInImages is True.
        
        Examples:
            sQ1 = SC.renderer.AddSlider('q1', location=[[0.7, 0.9], [0.98, 0.97]], minMax=[-3.14, 3.14], value=0., format='= {:.2f} rad')
        """
        ...
    @overload
    def AddLabel(self, text: str, location: list[list[float]] | None=None, fontSize: float | None=None, color: list[float] | None=None, backgroundColor: list[float] | None=None, view: int=0) -> int: 
        """Add a label to the render window, a text without state that takes no mouse; after a frame that shows it, and before a raytraced image without a window that shows it, the user function is called with its ID and data = [0, 0, 0], so that it can update the text with SetControlText; location is [[x0, y0], [x1, y1]], the corners relative to the window from its top left corner, values in [0, 1], so that it scales with the window (None: [[0, 0], [0.1, 0.05]]); the text is centered, a text wider than the element is drawn in full beyond its frame, with a halo in backgroundColor; fontSize is in points as window.globalFontSize, scaled with the display scaling; color is the color of the text, backgroundColor the color of the element, whose alpha value is its transparency; None takes fontSize, textColor and backgroundColor of visualizationSettings.interactive.controls when the element is added; view is the view it is drawn in; returns the ID of the element; it is in saved and raytraced images only if visualizationSettings.interactive.controls.showInImages is True.
        
        Examples:
            lSpeed = SC.renderer.AddLabel('n = 0 rpm', location=[[0.02, 0.9], [0.2, 0.96]])
        """
        ...
    @overload
    def SetControlText(self, controlID: int, text: str) -> None: 
        """Set the text of a button, slider or label; the window is redrawn if the text changed.
        
        Examples:
            SC.renderer.SetControlText(lSpeed, 'n = 1500 rpm')
        """
        ...
    @overload
    def SetControlUserFunction(self, function: Callable[[int, list[float]], None] | None) -> None: 
        """Set the one user function of the buttons, sliders and labels, f(controlID, data), with the ID of the element and data = [state, 0, 0]: 0 or 1 for a button, the value of a slider, and 0 for a label after a frame that shows it, or before a raytraced image without a window that shows it (RedrawAndGetImage(useRaytracer=True)); the renderer queues the events, and the function is called in the main (Python) thread while a simulation runs or in SC.renderer.DoIdleTasks, as the key press function; a slider that is dragged sends only its last value; None removes it.
        
        Examples:
            def UFcontrols(controlID, data):
                print('element', controlID, 'state', data[0])
            SC.renderer.SetControlUserFunction(UFcontrols)
        """
        ...
    @overload
    def SetControlState(self, controlID: int, data: float | list[float], callUserFunction: bool=False) -> None: 
        """Set the state of a button (0 or 1) or the value of a slider (in its minMax), given as a number or as a list [state, ...] as the user function receives it; the user function is called only with callUserFunction=True, as a click would call it; a label has no state.
        
        Examples:
            SC.renderer.SetControlState(sQ1, 0.5)
        """
        ...
    @overload
    def GetControlState(self, controlID: int) -> list[float]: 
        """The state of a button or slider as [state, 0, 0], as the user function receives it; [0, 0, 0] for a label.
        
        Examples:
            q1 = SC.renderer.GetControlState(sQ1)[0]
        """
        ...
    @overload
    def GetControls(self) -> list[dict]: 
        """The buttons, sliders and labels as a list of dicts with all their keys: 'id', 'type' ('Button', 'Slider' or 'Label'), 'view', 'location', 'text', 'fontSize', 'color', 'backgroundColor', and 'state' and 'toggle' of a button, 'state', 'minMax', 'format' and 'log' of a slider."""
        ...
    @overload
    def DeleteControl(self, controlID: int) -> None: 
        """Remove a button, slider or label by its ID."""
        ...
    @overload
    def ClearControls(self) -> None: 
        """Remove all buttons, sliders and labels; the user function stays."""
        ...
    materials:GraphicsMaterialList
    """GraphicsMaterialList used for raytracer (possibly for OpenGL in future); list can be accessed with [] operator, reset and extended. Note that after Reset() there are at least 10 materials available, which are copied from visualizationSettings.raytracer.materials which are synced continuously (``returns a reference``)."""
    scopes:RendererScopes
    """RendererScopes: lines, texts and points drawn in the scopes of the views, in the coordinates of their graphs (``returns a reference``)."""

#stub information for class RendererScopes functions
class RendererScopes:
    """The static graphics of the scopes, ``SC.renderer.scopes``: lines, texts and points in the coordinates of the graph of a scope - time or the values of the x-sensor, and the y-values -, such as a threshold, an analytic reference or a marked value.

    They are one list of dicts, each with the view and the scope it is drawn in; they are clipped to the plot area, do not change the automatic range of the axes, and are drawn by OpenGL and the raytracer and in saved images, also by the solution viewer
    They are not settings: they are neither stored in ``config.json`` nor in the settings dialog, and stay until cleared or ``SC.Reset()``
    Each dict has the key ``type``, ``'Line'``, ``'Text'`` or ``'Point'``, and the keys of its type; a key not listed is refused
    All types: ``view`` (0), ``scope`` (0), ``color`` (RGBA, [0,0,0,1]), ``front`` (True: drawn over the sensor lines; False for lines and points, True for texts)
    Line: ``points`` (a list of at least two [x, y], a polyline), ``width`` (in pixels, -1: the ``lineWidth`` of the scope), ``name`` (with a name, the line has an entry in the legend, after the sensor lines)
    Text: ``position`` ([x, y], the bottom left corner of the first character), ``text``, ``size`` (relative to the tick labels, 1)
    Point: ``position`` ([x, y], the center), ``radius`` (in pixels, 4), ``width`` (the line width of the circle, -1).
    """
    @overload
    def SetGraphics(self, items: list[dict]) -> None: 
        """Replace the static graphics of all scopes by a list of dicts; all are checked before anything is replaced.
        
        Examples:
            SC.renderer.scopes.SetGraphics([{'type':'Line', 'points':[[0, 0.5], [10, 0.5]], 'color':[1, 0, 0, 1], 'name':'limit'},
                {'type':'Text', 'position':[1, 0.55], 'text':'limit', 'scope':0}])
        """
        ...
    @overload
    def AddGraphics(self, items: dict | list[dict]) -> None: 
        """Append a dict or a list of dicts to the static graphics.
        
        Examples:
            SC.renderer.scopes.AddGraphics({'type':'Point', 'position':[2.5, 0.8], 'radius':5, 'color':[0, 0, 1, 1], 'view':0, 'scope':1})
        """
        ...
    @overload
    def GetGraphics(self) -> list[dict]: 
        """The static graphics as a list of dicts, with all the keys of their types."""
        ...
    @overload
    def ClearGraphics(self, view: int=-1, scope: int=-1) -> None: 
        """Remove the static graphics of a view and a scope; -1 for all views or all scopes, the default: all."""
        ...

#stub information for class SystemContainer functions
class SystemContainer:
    """The SystemContainer is the top level of structures in Exudyn.

    The container holds all (multibody) systems of type ``MainSystem`` and the link to OpenGL renderers and raytracers (every SystemContainer has an independent rendering, while all MainSystems are rendered together).Via the MainSystems it thus contains all computational data
    A SystemContainer is created by ``SC = exu.SystemContainer()``, understanding ``exu.SystemContainer`` as a state machine where MainSystems are added and renderer state machines are processed, similar to the behavior of other Python packages
    Usually, only one container shall be used, while multiple containers are possible -- e.g., for reasons of significantly different behavior (drawing, etc.)
    The SystemContainer contains ``visualizationSettings`` to adjust all kinds of visualization appearance, windows and interactions.
    """
    @overload
    def __init__(self, attachToRenderer: bool=True) -> None: 
        """Create a SystemContainer; with attachToRenderer=False it is not attached to the renderer and leaves the render window with the container it is attached to - for a container used only to compute, such as the one of InverseKinematics; SC.renderer.Attach() attaches it later.
        
        Examples:
            SCcompute = exu.SystemContainer(attachToRenderer=False)
        """
        ...
    @overload
    def Reset(self) -> None: 
        """Delete all multibody systems and reset SystemContainer (including graphics); this also releases SystemContainer from the renderer, which requires SC.renderer.Attach() to be called in order to reconnect to rendering; a safer way is to delete the current SystemContainer and create a new one (SC=SystemContainer() )."""
        ...
    @overload
    def AddSystem(self) -> MainSystem: 
        """Add a new computational system; the returned MainSystem keeps the system container alive (`returns a reference`)."""
        ...
    @overload
    def AppendSystem(self, mainSystem: MainSystem) -> int: 
        """Append an existing MainSystem - a copy, or the system of another container - to the system container; returns its index in the container.
        
        The container keeps the system alive but does not own it: SC.Reset() and the end of the container leave it to its owner, and the system of another container gets that container back (`returns a reference`)
        """
        ...
    @overload
    def NumberOfSystems(self) -> int: 
        """Obtain number of multibody systems available in system container."""
        ...
    @overload
    def GetSystem(self, systemNumber: int) -> MainSystem: 
        """Obtain multibody systems with index from system container; the returned MainSystem keeps the system container alive."""
        ...
    visualizationSettings:VisualizationSettings
    """this structure is read/writeable and contains visualization settings, which are immediately applied to the rendering window. EXAMPLE: ``SC = exu.SystemContainer(); SC.visualizationSettings.autoFitScene=False``."""
    @overload
    def GetDictionary(self) -> dict: 
        """Return the dictionary of the system container data, e.g., to copy the system or for pickling: the GetDictionary() of each system, the render state, the visualizationSettings and the textures."""
        ...
    @overload
    def SetDictionary(self, systemDict: dict) -> None: 
        """Set the system container data from a dictionary of GetDictionary(), after a Reset(); used for pickling."""
        ...
    @overload
    def GetRenderState(self) -> dict: 
        """DEPRECATED (since 1.11.0, removed in 2029): Get dictionary with current render state (openGL zoom, modelview, etc.); will have no effect if GLFW_GRAPHICS is deactivated."""
        ...
    @overload
    def SetRenderState(self, renderState: dict, waitForRendererFullStartup: bool=True) -> None: 
        """DEPRECATED (since 1.11.0, removed in 2029): Set current render state (openGL zoom, modelview, etc.) with given dictionary; usually, this dictionary has been obtained with GetRenderState; waitForRendererFullStartup is used to wait at startup for the first frame to be drawn (and zoom all to be set), but be be set False in case of performance issues; will have no effect if GLFW_GRAPHICS is deactivated."""
        ...
    @overload
    def RedrawAndSaveImage(self) -> None: 
        """DEPRECATED (since 1.11.0, removed in 2029): Redraw openGL scene and save image (command waits until process is finished)."""
        ...
    @overload
    def WaitForRenderEngineStopFlag(self) -> bool: 
        """DEPRECATED (since 1.11.0, removed in 2029): DEPRECTED; Wait for user to stop render engine (Press 'Q' or Escape-key); this command is used to have active response of the render window, e.g., to open the visualization dialog or use the right-mouse-button; behaves similar as mbs.WaitForUserToContinue()."""
        ...
    @overload
    def RenderEngineZoomAll(self) -> None: 
        """DEPRECATED (since 1.11.0, removed in 2029): Send zoom all signal, which will perform zoom all at next redraw request."""
        ...
    @overload
    def AttachToRenderEngine(self) -> bool: 
        """DEPRECATED (since 1.11.0, removed in 2029): Links the SystemContainer to the render engine, such that the changes in the graphics structure drawn upon updates, etc.; done automatically on creation of SystemContainer; return False, if no renderer exists (e.g., compiled without GLFW) or cannot be linked (if other SystemContainer already linked)."""
        ...
    @overload
    def DetachFromRenderEngine(self) -> bool: 
        """DEPRECATED (since 1.11.0, removed in 2029): Releases the SystemContainer from the render engine; return True if successfully released, False if no GLFW available or detaching failed."""
        ...
    @overload
    def SendRedrawSignal(self) -> None: 
        """DEPRECATED (since 1.11.0, removed in 2029): This function is used to send a signal to the renderer that all MainSystems (mbs) shall be redrawn."""
        ...
    @overload
    def GetCurrentMouseCoordinates(self, useOpenGLcoordinates: bool=False) -> [float,float]: 
        """DEPRECATED (since 1.11.0, removed in 2029): Get current mouse coordinates as list [x, y]; x and y being floats, as returned by GLFW, measured from top left corner of window; use GetCurrentMouseCoordinates(useOpenGLcoordinates=True) to obtain OpenGLcoordinates of projected plane."""
        ...
    renderer:Renderer
    """The substructure in SystemContainer responsible for rendering (except visualizationSettings)."""
    visualizationSettings:VisualizationSettings
    """Structure representing the settings for renderer; for details of visualizationSettings see Section Structures and Settings."""

#stub information for exudyn module functions
@overload
def Help() -> None: 
    """Show basic help information."""
    ...
@overload
def StartRenderer(verbose=0, deprecationWarning=True) -> bool: 
    """DEPRECATED (since 1.11.0, removed in 2029): Start OpenGL rendering engine (in separate thread) for visualization of rigid or flexible multibody system; use verbose=1 to output information during OpenGL window creation; verbose=2 produces more output and verbose=3 gives a debug level; some of the information will only be seen in windows command (powershell) windows or linux shell, but not inside iPython of e.g., Spyder."""
    ...
@overload
def StopRenderer(deprecationWarning=True) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): Stop OpenGL rendering engine."""
    ...
@overload
def IsRendererActive(deprecationWarning=True) -> bool: 
    """DEPRECATED (since 1.11.0, removed in 2029): returns True if GLFW renderer is available and running; otherwise False."""
    ...
@overload
def DoRendererIdleTasks(waitSeconds=0, deprecationWarning=True) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): Call this function in order to interact with Renderer window; use waitSeconds in order to run this idle tasks while animating a model (e.g., waitSeconds=0.04), use waitSeconds=0 without waiting, or use waitSeconds=-1 (default) to wait until window is closed."""
    ...
@overload
def SolveStatic(mbs: MainSystem, simulationSettings: SimulationSettings=exudyn.SimulationSettings(), updateInitialValues=False, storeSolver=True) -> bool: 
    """DEPRECATED (since 1.11.0, removed in 2029): Static solver function, mapped from module `solver`, to solve static equations (without inertia terms) of constrained rigid or flexible multibody system; for details on the Python interface see sec-mainsystemextensions-solvestatic; for background on solvers, see sec-solvers."""
    ...
@overload
def SolveDynamic(mbs: MainSystem, simulationSettings: SimulationSettings=exudyn.SimulationSettings(), solverType: DynamicSolverType=exudyn.DynamicSolverType.GeneralizedAlpha, updateInitialValues=False, storeSolver=True) -> bool: 
    """DEPRECATED (since 1.11.0, removed in 2029): Dynamic solver function, mapped from module `solver`, to solve equations of motion of constrained rigid or flexible multibody system; for details on the Python interface see sec-mainsystemextensions-solvedynamic; for background on solvers, see sec-solvers."""
    ...
@overload
def ComputeODE2Eigenvalues(mbs: MainSystem, simulationSettings: SimulationSettings=exudyn.SimulationSettings(), useSparseSolver=False, numberOfEigenvalues=-1, setInitialValues=True, convert2Frequencies=False) -> bool: 
    """DEPRECATED (since 1.11.0, removed in 2029): Simple interface to scipy eigenvalue solver for eigenvalue analysis of the second order differential equations part in mbs, mapped from module `solver`; for details on the Python interface see sec-mainsystemextensions-computeode2eigenvalues."""
    ...
@overload
def RequireVersion(requiredVersionString: str) -> None: 
    """Checks if the installed version is according to the required version.
    
    Major, micro and minor version must agree the required level. This function is defined in the `__init__.py` file
    
    Examples:
        exu.RequireVersion("1.0.31")
    """
    ...
@overload
def SetWriteToFile(filename: str, flagWriteToFile=True, flagAppend=False, flagFlushAlways=False) -> None: 
    """Set flag to write (True) or not write to console; default value of flagWriteToFile = False; flagAppend appends output to file, if set True; in order to finalize the file, write `exu.SetWriteToFile('', False)` to close the output file; in case of flagFlushAlways=True, file will be finalized immediately in every print command, but may be slower; the filename is relative to exudyn.config.outputDirectory, which is prepended when the file is opened; an absolute filename together with a non-empty outputDirectory raises an error;.
    
    Examples:
        exudyn.config.printToConsole = False #no output to console
        exu.SetWriteToFile(filename='testOutput.log', flagWriteToFile=True, flagAppend=False, flagFlushAlways=False)
        exu.Print('print this to file')
        exu.SetWriteToFile('', False) #terminate writing to file which closes the file
    """
    ...
@overload
def Print() -> None: 
    """This allows printing via exudyn with similar syntax as in Python print(args) except for keyword arguments: exu.Print('test=',42,sep=' ',end='',flush=True); allows to redirect all output to file given by SetWriteToFile(...); does not print to console in case that exudyn.config.printToConsole is set to False."""
    ...
@overload
def SetOutputPrecision(numberOfDigits: int) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): use set exudyn.config.precision instead."""
    ...
@overload
def SetLinalgOutputFormatPython(flagPythonFormat: bool) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): True: use Python format for output of vectors and matrices; False: use Matlab format."""
    ...
@overload
def GetVersionString(addDetails=False) -> str: 
    """DEPRECATED (since 1.11.0, removed in 2029): Get Exudyn built version as string (if addDetails=True, adds more information on compilation Python version, platform, etc.; the Python micro version may differ from that you are working with; AVX2 shows that you are running a AVX2 compiled version)."""
    ...
@overload
def SetPrintDelayMilliSeconds(delayMilliSeconds: int) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): add some delay (in milliSeconds) to printing to console, in order to let Spyder process the output; default = 0."""
    ...
@overload
def SuppressWarnings(flag: bool) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): set flag to suppress (=True) or enable (=False) warnings."""
    ...
@overload
def InfoStat(writeOutput=True) -> List[int]: 
    """DEPRECATED (since 1.11.0, removed in 2029): Retrieve list of information on memory allocation and other counts of the calling thread (the render thread counts its own) as list:[array_new_counts, array_delete_counts, vector_new_counts, vector_delete_counts, matrix_new_counts, matrix_delete_counts, linkedDataVectorCast_counts]; May be extended in future; if writeOutput==True, it additionally prints the statistics; counts for new vectors and matrices should not depend on numberOfSteps, except for some objects such as ObjectGenericODE2 and for (sensor) output to files; Not available if code is compiled with __FAST_EXUDYN_LINALG flag."""
    ...
@overload
def SetWriteToConsole(flag: bool) -> None: 
    """DEPRECATED (since 1.11.0, removed in 2029): set flag to write (True) or not write to console; default = True."""
    ...
@overload
def InvalidIndex() -> int: 
    """This function provides the invalid index, which may depend on the kind of 32-bit, 64-bit signed or unsigned integer; e.g., node index or item index in list; currently, the InvalidIndex() gives -1, but it may be changed in future versions, therefore you should use this function."""
    ...
__version__:str
"""contains the current version of the Exudyn package."""
class Config:
    """global config settings, like precision, print behavior, warnings, etc."""
    suppressWarnings:int
    """if True, no warning is printed: the warnings, the events of exudyn.diagnostics and the deprecations; they are still counted and stored (default=False)."""
    outputDirectory:str
    """directory which is prepended to all files written by the solver: the coordinates solution file, the solver information file, sensor files and exported images; default='' (files are written exactly as given). An absolute file name together with a non-empty outputDirectory raises an error when the file is opened. NOTE: this setting is global and stays active as long as the exudyn module is loaded, so running two models one after the other in the same process will put both outputs into the same directory; normally you should specify the output folder directly in the file names and use this setting only for a test runner or a batch script. The rule is: everything WRITTEN as output of a run follows the setting, while a file is READ from there only if its name comes from Exudyn itself. Writing: the coordinates solution file, the solver information file, sensor files, exported images, the exudyn.Print log (SetWriteToFile), the figure saved by PlotSensor and the results file of ParameterVariation/GeneticOptimization. Reading: SolutionViewer (name taken from the simulation settings) and PlotSensor for a sensor given by its number (name taken from the sensor). NOT affected: a file name you pass yourself, e.g. to LoadSolutionFile, LoadBinarySolutionFile, RecoverSolutionFile or PlotSensor as a string, and all model data such as mesh import, FEMmodel/ObjectFFRFreducedOrderInterface SaveToFile/LoadFromFile and SaveDictToHDF5/LoadDictFromHDF5; use exudyn.basicUtilities.OutputFilePath(fileName, callerInfo) in your script if you want those in the output directory as well."""
    outputPrecision:int
    """change precision (number of digits) in C++ and Python output."""
    linalgOutputFormatPython:int
    """True (default): use Python format for output of vectors and matrices; False: use Matlab format."""
    printDelayMilliSeconds:int
    """add some delay (in milliSeconds) to printing to console (exudyn.Print), in order to let console (e.g., Spyder) process the output; default = 0."""
    printFlushAlways:bool
    """flush always buffers when using exudyn.Print(...) to write to file or console; this is needed if you are streaming text or showing counters in parameter variation; default=False."""
    printToConsole:bool
    """enables or disables writing to console with exudyn.Print(...); default=True."""
    @property
    def printToFile(self) -> bool:
        """flag that shows if writing to file with exudyn.Print(...) is enabled; flag is readonly."""
        ...
    @property
    def printFileName(self) -> str:
        """file name for writing to file with exudyn.Print(...), as resolved when the file was opened: it is relative to config.outputDirectory, which is prepended by SetWriteToFile(...); flag is readonly."""
        ...
    @property
    def printToFileAppend(self) -> bool:
        """flag that shows if append mode is used for writing to file with exudyn.Print(...); flag is readonly."""
        ...
    @overload
    def Version(self, addDetails=False) -> str: 
        """Get Exudyn built version as string (if addDetails=True, adds more information on compilation Python version, platform, etc.; the Python micro version may differ from that you are working with; AVX2 shows that you are running a AVX2 compiled version)."""
        ...
    @overload
    def GetDictionary(self) -> dict: 
        """All settings of `exudyn.config` as a dictionary, the way a settings structure gives them; `printToFile`, `printFileName` and `printToFileAppend` are in it but only report what the output is doing."""
        ...
    @overload
    def SetDictionary(self, values) -> None: 
        """Set the settings named in the dictionary and leave the others; a name that `exudyn.config` does not have, and one of the three that only report, is ignored."""
        ...
    @overload
    def GetDefaults(self) -> dict: 
        """The defaults of `exudyn.config`: what Exudyn started with, taken while the module was imported and before a script, an override setting or an environment variable could change one.
        
        This is what tells a setting somebody chose from one nobody touched, which is how `overrideSettings.Store(config=...)` knows what to store. They cannot be constructed - `exudyn.config` reads global state, so a second one reports the current values - so they are taken once
        """
        ...
config:Config
"""global config settings, like precision, print behavior, warnings, etc."""
variables:dict
"""this dictionary may be used by the user to store exudyn-wide data in order to avoid global Python variables; usage: exu.variables['myvar'] = 42; can be used in particular to exchange data between different mbs or between packages by importing exudyn.variables wherever needed."""
sys:dict
"""this dictionary is used and reserved by the system, e.g., for testsuite, graphics or system function to store module-wide data in order to avoid global Python variables; the variable exu.sys['renderState'] contains the last render state after SC.renderer.Stop() and can be used for subsequent simulations."""
class SpecialSolverMultithreading:
    """the threads of the solvers, which outlive a simulation: where they run, how they wait, and the persistent threads; the number of threads of a simulation is simulationSettings.parallel.numberOfThreads"""
    pinThreadsToCores:bool
    """if True (=default), the threads of a multithreaded simulation (parallel.numberOfThreads > 1) run each on a physical core of their own while it computes, the cores sharing the L3 cache of the main thread first; the main thread keeps its core and gets its previous affinity back at the end; a thread on the second logical processor of the main thread's core would slow the main thread by up to half; only on Windows (processor group 0) and Linux, and only if there are at least as many cores as threads; set False if several processes compute with threads at the same time."""
    workersIdleSpinTime:float
    """the time in seconds that a worker thread waits for its next task by spinning, then it sleeps until the next task wakes it; this keeps waiting threads from slowing the main thread and other processes during long serial parts, e.g. a factorization or Python user functions; < 0: the workers never sleep; default=1e-3."""
    @overload
    def StartPersistentThreads(self, numberOfThreads: int) -> None: 
        """Start numberOfThreads (at least 2, the main thread included) worker threads that stay until StopPersistentThreads or the end of Python; while no computation uses them they sleep on a condition variable; a solver whose parallel.numberOfThreads agrees uses them instead of starting and stopping threads of its own, which pays for many runs of small systems; a solver with another parallel.numberOfThreads (also 1) uses its own number for that run, with a warning, and the persistent threads start again after it; the raytracer does not use them, it has threads of its own; not possible while a computation uses threads.
        
        Examples:
            exu.special.solver.multithreading.StartPersistentThreads(8)
            simulationSettings.parallel.numberOfThreads = 8
        """
        ...
    @overload
    def StopPersistentThreads(self) -> None: 
        """Stop the threads of StartPersistentThreads; not possible while a computation uses threads."""
        ...
    @overload
    def PersistentThreads(self) -> int: 
        """The number of threads of StartPersistentThreads, the main thread included; 0: none."""
        ...
class SpecialSolver:
    """special solver attributes and functions; not intended for regular users; for available features, see the C++ code class PySpecialSolver"""
    timeout:float
    """if >= 0, the solver stops after reaching accoring CPU time specified with timeout; makes sense for parameter variation, automatic testing or for long-running simulations; default=-1 (no timeout)."""
    throwErrorWithCtrlC:bool
    """CTRL-C in a console, or the interrupt of an IPython kernel (Spyder), during a simulation: the solver stops after the current step, closes its files and prints SIMULATION STOPPED BY USER (CTRL-C); a running Python user function completes; if False (default), the solve returns normally, if True, it then raises KeyboardInterrupt; a second CTRL-C during the same simulation raises KeyboardInterrupt at once, also inside a user function; this holds in the main thread of Python, elsewhere CTRL-C raises KeyboardInterrupt as Python does."""
    multiThreadingLoadBalancing:bool
    """every solve sets it from simulationSettings.parallel.useLoadBalancing, which is the setting."""
    multithreading:SpecialSolverMultithreading
    """the threads of the solvers, which outlive a simulation: where they run, how they wait, and the persistent threads; the number of threads of a simulation is simulationSettings.parallel.numberOfThreads."""
    @overload
    def PardisoInfo(self) -> dict: 
        """Whether Intel MKL PARDISO, LinearSolverType.PardisoMKL, is available: the MKL runtime library is searched in the environment variable EXUDYN_MKL_LIBRARY (a full path), in the environment of Python (sys.prefix, sys.base_prefix) and in the system search path, and loaded once; returns a dict with available (bool), library (the path or name loaded), version (of MKL) and message (why it is not available); the settings of PARDISO are in simulationSettings.linearSolver."""
        ...
class SpecialExceptions:
    """special flags for exceptions and checks; not intended for regular users; for available features, see the C++ code class PySpecialExceptions"""
    dictionaryVersionMismatch:bool
    """if True (=default), SetDictionary(...) of a settings structure warns if the dictionary comes from another version of Exudyn."""
    dictionaryNonCopyable:bool
    """if True (=default), GetDictionary(...) raises an error if a value cannot be copied into the dictionary."""
    writeErrorsToLogFile:bool
    """if True (=default), the message of a user or system error is also written into the log file of exudyn.SetWriteToFile(...), as a record of an unattended run; set False for a run that provokes and catches many errors, whose exceptions carry the same message."""
    stopRendererFlag:bool
    """True after an error ended a run - an exception that ended a solver, an error in a user function or an Exudyn error that ended the script - which closes the render window; an error raised by a function the script calls and caught by the script leaves it False; set False by SC.renderer.Start(); for tests, which may also reset it."""
    parameterRangeChecks:bool
    """if True (=default), writing an item or settings parameter outside its range (e.g. a negative mass or a non-positive number of steps) raises an error, on every write path (item classes, dictionaries, SetObjectParameter, ...); set False to accept any value, e.g. if a range limit turns out to be wrong."""
class SpecialUserInterface:
    """flags that stop Exudyn from opening windows; meant for automated runs (test runners, CI, AI-assisted development), where a window that waits for a human stops everything; not intended for regular users; for available features, see the C++ code class PySpecialUserInterface"""
    suppressRenderer:bool
    """if True, SC.renderer.Start() returns immediately without opening a window, IsActive() is False - so that a 'while SC.renderer.IsActive()' loop ends at once - and DoIdleTasks() does nothing; default=False."""
    suppressSolutionViewer:bool
    """if True, mbs.SolutionViewer(...) and AnimateModes(...) return immediately instead of opening the viewer; default=False."""
    suppressPlots:bool
    """if True, PlotSensor and the other plotting helpers do not show a plot window; figures are still drawn and a figure given a file name is still saved; setting the environment variable EXUDYN_SUPPRESS_UI_WINDOW_OPEN additionally switches matplotlib to the non-interactive Agg backend, which also silences a plt.show() written in a script; default=False."""
    suppressDialogs:bool
    """if True, InteractiveDialog and the other tkinter dialogs return their defaults instead of opening a window; default=False."""
    hiddenRenderWindow:bool
    """if True, SC.renderer.Start() creates the render windows hidden and never shows them: the OpenGL renderer draws as with a visible window, SC.renderer.RedrawAndGetImage() reads its images, and nothing appears on the screen; the display scaling of the system is not applied, so that the images are the same on every display; it is read at Start(), and a renderer with hidden windows also starts if suppressRenderer is set; for image tests of the OpenGL renderer; default=False."""
    @overload
    def SuppressAll(self, flag: bool=True) -> None: 
        """Set all four suppress flags at once; a run either wants windows or does not."""
        ...
class SpecialRenderer:
    """the counts of the renderer that tests read; not intended for regular users"""
    @property
    def numberOfMeshes(self) -> int:
        """the meshes of body graphics alive in the process; a new graphicsData of an item is a new mesh, the old one lives until the last frame that drew it is gone; for tests."""
        ...
    @property
    def numberOfMeshDisplayLists(self) -> int:
        """the meshes the OpenGL renderer holds display lists of; the lists of a dead mesh are deleted at the next frame; for tests."""
        ...
    @property
    def hasModernRenderer(self) -> bool:
        """True if the module is built with the modern renderer (sokol_gfx), which the default build is; False in a build with exudev build --no-modern-renderer."""
        ...
    useModern:bool
    """True: the modern renderer draws the views, read at renderer.Start(); False: the OpenGL 1.x renderer draws, the fallback, which also draws with a warning where the build has no modern renderer or the context is below OpenGL 4.1; the modern renderer draws what the OpenGL renderer draws, the shadows from shadow maps (openGL.advanced.shadowMapResolution) and the images of exportImages.imageSize offscreen; default: True where the build has the modern renderer, else False."""
    @property
    def numberOfModernMeshes(self) -> int:
        """the meshes the modern renderer holds GPU buffers of; the buffers of a dead mesh are released at the next frame; for tests."""
        ...
    @property
    def modernBackend(self) -> str:
        """the backend the modern renderer of this build draws with: 'd3d11' (Direct3D 11, the default on Windows), 'metal' (Metal, the default on macOS) or 'opengl' (OpenGL 4.1, Linux and a build with exudev build --modern-gl); '' in a build without the modern renderer."""
        ...
    sortOnGpu:bool
    """True: the modern renderer sorts the transparent triangles back to front on the graphics card where its backend has compute shaders (Direct3D 11, Metal), on the CPU with OpenGL; False: on the CPU with every backend; the same order and the same image; read at every frame; default: True."""
    @property
    def numberOfGpuSortedTriangles(self) -> int:
        """the transparent triangles the last frame of the modern renderer sorted on the graphics card; 0 if it sorted them on the CPU or had none; for tests."""
        ...
    @property
    def numberOfSamples(self) -> int:
        """the samples per pixel the renderer drew the views of its last start with, or the images without a window: 1 without multisampling; with OpenGL what the window got, which may be less than openGL.multiSampling asks for (a virtual display such as Xvfb has no multisampling); 0 before the first start; for tests."""
        ...
    useSoftwareDevice:bool
    """True: the modern renderer draws with the software rasterizer of the platform instead of the GPU (WARP of Direct3D 11; no effect on Metal and OpenGL), read at renderer.Start(); for tests on machines without a GPU, the same images several times slower; default: False."""
    @overload
    def ModernRendererSelfTest(self) -> dict: 
        """The self-test of the modern renderer: a hidden window with the device or context of the renderer (Direct3D 11 on Windows, with WARP if useSoftwareDevice is True; Metal on macOS; OpenGL on Linux), sokol_gfx set up, one frame drawn and read back, a second window drawn with the same device or context; returns a dict with the keys context, sgSetup, sequence (ok or what is wrong), depthB, glErrors, sokolLog, secondWindow and cost; raises if the module has no modern renderer or the renderer runs."""
        ...
    @overload
    def SelectAt(self, x: int, y: int, viewID: int=0) -> None: 
        """Select the item drawn at the pixel (x, y) of the window of a view, counted from its top left, at the next frame, as a click of the mouse does: the item is highlighted and named in the window, and renderer.GetState() carries it as mouseSelectionItemType, mouseSelectionItemID, mouseSelectionMbsNumber and mouseSelectionZdepth after the frame (renderer.DoIdleTasks), and renderer.GetSelectionPosition() the point of its surface; raises if the renderer does not run; for tests of the selection."""
        ...
class SpecialDeprecations:
    """how a deprecated name - a setting, an item parameter, a function - is reported: a DeprecationWarning once per session and name, or on every use; every use is counted in exudyn.diagnostics.deprecation; see the C++ code class PySpecialDeprecations"""
    warnOnce:bool
    """if True (=default), each deprecated name warns once per session; if False, every use warns, e.g. to find all places in a script that use it."""
    userFunctionListArguments:bool
    """if True, Python user functions get their vector arguments (q, q_t, ...) as lists, as before version 1.13.104, instead of read-only numpy arrays; False (=default); for the transition of scripts that change their arguments or add lists to them."""
    symbolicStarProduct:bool
    """if True, * of two exudyn.symbolic vectors is their scalar product and * with a symbolic matrix the matrix product, as before version 1.13.115; False (=default): it raises a TypeError, because numpy multiplies the components - dot() or @ give the products and multiply() the product of the components, alike for numpy arrays and symbolic vectors; removed when * becomes the product of the components, as in numpy."""
    @overload
    def Reset(self) -> None: 
        """Forget which names were warned about in this session, so that each one warns once more."""
        ...
    @overload
    def Warn(self, source: str, name: str, message: str, stackLevel: int=2) -> None: 
        """Report the use of a deprecated name from Python, as the C++ side does: a DeprecationWarning, once per session unless warnOnce is False, and a count in exudyn.diagnostics.deprecation; stackLevel=2 attributes the warning to the caller of the function that calls Warn."""
        ...
class SpecialUserTypes:
    """the names of the user types: OutputVariableType, NodeType and MarkerType have the values UserType0 to UserType3 for user items, e.g. a strain of a user element; a name set here is written wherever Exudyn writes the type - the header of a sensor file and so the labels of PlotSensor, messages, str() - and becomes an alias of the value, e.g. exudyn.OutputVariableType.BendingStrain; the name property of the value stays UserType0; see the C++ code class PySpecialUserTypes"""
    @overload
    def SetName(self, userType: OutputVariableType | NodeType | MarkerType, name: str) -> None: 
        """Give userType, UserType0 to UserType3 of OutputVariableType, NodeType or MarkerType, a name, which must be a Python name and not yet a name of the enumeration; a new name replaces the previous one and its alias.
        
        Examples:
            exu.special.userTypes.SetName(exu.OutputVariableType.UserType0, 'BendingStrain')
            exu.OutputVariableType.BendingStrain #the same value as UserType0
        """
        ...
    @overload
    def GetName(self, userType: OutputVariableType | NodeType | MarkerType) -> str: 
        """The name of userType: the name that was set, or UserType0, ..."""
        ...
    @overload
    def Reset(self) -> None: 
        """Remove all names of the user types and their aliases."""
        ...
class DiagnosticsCategory:
    """a category: iterations that an item runs inside its own evaluation - the contact point on the hull of `ObjectContactConvexRoll`, later the closest point on a curve - and that did not converge; the solver continues, the force of the item is wrong in that evaluation; the records carry `iterations` and `residual`; reportLevel 0 by default"""
    @property
    def name(self) -> str:
        """the name of the category; the members below are those of every category."""
        ...
    @property
    def description(self) -> str:
        """what the category counts."""
        ...
    @property
    def counts(self) -> dict:
        """a dict of the event name to the number of its events since the import of exudyn or the last Reset(); always kept."""
        ...
    @property
    def numberOfEvents(self) -> int:
        """the number of all events of the category."""
        ...
    @property
    def droppedRecords(self) -> int:
        """the events that were counted but not stored, as maxReportedRecords was reached."""
        ...
    reportLevel:int
    """0: count only; 1: also store a record per event; 2: also print the first maxPrintedEvents events of each name, one line each, after the step in which they happened."""
    maxReportedRecords:int
    """the records stored at most (default 100000, 1000 for warnings); further events are counted only."""
    maxPrintedEvents:int
    """with reportLevel 2, the events printed per event name (default 10, 1 for itemWarnings and solver)."""
    @overload
    def GetRecords(self) -> List[dict]: 
        """The stored records (reportLevel >= 1) as a list of dicts: event, item (the type of the item, the source of a deprecated name, or the place file:line of a warning), itemNumber (-1 if none), systemNumber and time of the step that was solved (-1 and nan outside a solver and before the first step), the values of the category and the message."""
        ...
    @overload
    def Reset(self) -> None: 
        """Clear the counts and the records of the category; the report settings stay."""
        ...
class Special:
    """special attributes and functions, such as global (solver) flags or helper functions; not intended for regular users; for available features, see the C++ code class PySpecial"""
    @overload
    def InfoStat(self, writeOutput=True) -> List[int]: 
        """Retrieve list of information on memory allocation and other counts of the calling thread (the render thread counts its own) as list:[array_new_counts, array_delete_counts, vector_new_counts, vector_delete_counts, matrix_new_counts, matrix_delete_counts, linkedDataVectorCast_counts]; May be extended in future; if writeOutput==True, it additionally prints the statistics; counts for new vectors and matrices should not depend on numberOfSteps, except for some objects such as ObjectGenericODE2 and for (sensor) output to files; Not available if code is compiled with __FAST_EXUDYN_LINALG flag."""
        ...
    @overload
    def RunLinalgBenchmark(self, minimumTime=0.05, numberOfThreads=1) -> List[dict]: 
        """The linear algebra micro-benchmark of this build: the time per call in ns of the operations of the computation functions of objects, markers and connectors and of the assembly, with Eigen as the reference: vector add, scale and MultAdd over sizes 3 to 500 and across the threading limit (group vector), Matrix3D, 6 x 6 and transformations (small), J^T f and J^T K J of a 3 x n Jacobian (jacobian), matrix times vector and the dense factorization and solve (dense), local Jacobians into the sparse triplets (assembly), AutoDiff<12> (autodiff), and a matrix of compile-time size as prototype; returns a list of dictionaries with group, library, operation, size, threads, nsPerCall and checkSum; each operation runs for at least minimumTime seconds; numberOfThreads > 1 adds the multithreaded vectors above the threading limit; tools/benchmarks/avx2Benchmark.py is the counterpart on the level of the solvers."""
        ...
    @overload
    def GetDictionary(self) -> dict: 
        """The flags of `exudyn.special` that can be set, as a nested dictionary by group: `solver` (with `multithreading`), `exceptions`, `userInterface`, `renderer` and `deprecations`; the read-only values and the functions are not in it."""
        ...
    @overload
    def SetDictionary(self, values) -> None: 
        """Set the flags named in the nested dictionary, as `GetDictionary` gives it, and leave the others; a name that `exudyn.special` does not have is ignored, as by `exudyn.config.SetDictionary`."""
        ...
    @property
    def currentRendererSystemContainer(self) -> Any:
        """the ``SystemContainer`` the renderer is attached to, or ``None``; the render engine can hold one at a time, which is why this is module-wide. It is set when a container attaches to the render engine and cleared when it detaches or is destroyed, and it is what the dialogs of ``exudyn.misc.GUI`` ask for; not intended for regular users."""
        ...
    @property
    def overrideSettings(self) -> dict:
        """the settings that persist between runs, read once by ``import exudyn`` from ``~/.exudyn/config.json``: a dictionary with one key per section, ``config``, ``visualizationSettings``, ``dialogs`` and ``resultsMonitor``; it is empty unless something was stored, and both Python and the C++ side read it. See Section sec-usersettings."""
        ...
    solver:SpecialSolver
    """special solver attributes and functions; not intended for regular users; for available features, see the C++ code class PySpecialSolver."""
    exceptions:SpecialExceptions
    """special flags for exceptions and checks; not intended for regular users; for available features, see the C++ code class PySpecialExceptions."""
    userInterface:SpecialUserInterface
    """flags that stop Exudyn from opening windows; meant for automated runs (test runners, CI, AI-assisted development), where a window that waits for a human stops everything; not intended for regular users; for available features, see the C++ code class PySpecialUserInterface."""
    renderer:SpecialRenderer
    """the counts of the renderer that tests read; not intended for regular users."""
    deprecations:SpecialDeprecations
    """how a deprecated name - a setting, an item parameter, a function - is reported: a DeprecationWarning once per session and name, or on every use; every use is counted in exudyn.diagnostics.deprecation; see the C++ code class PySpecialDeprecations."""
    userTypes:SpecialUserTypes
    """the names of the user types: OutputVariableType, NodeType and MarkerType have the values UserType0 to UserType3 for user items, e.g. a strain of a user element; a name set here is written wherever Exudyn writes the type - the header of a sensor file and so the labels of PlotSensor, messages, str() - and becomes an alias of the value, e.g. exudyn.OutputVariableType.BendingStrain; the name property of the value stays UserType0; see the C++ code class PySpecialUserTypes."""
class Diagnostics:
    """the counts and records of what happened in a run, by category: events that do not stop a simulation but explain its result. Every event is counted by its name, always; `reportLevel` of a category decides whether it is also stored as a record (1) and printed (2). The solver prints the counts at the end of a run with new events, if `verboseMode` >= 1. See [](#sec-solver-diagnostics)"""
    @property
    def localIterations(self) -> DiagnosticsCategory:
        """a category: iterations that an item runs inside its own evaluation - the contact point on the hull of ``ObjectContactConvexRoll``, later the closest point on a curve - and that did not converge; the solver continues, the force of the item is wrong in that evaluation; the records carry ``iterations`` and ``residual``; reportLevel 0 by default."""
        ...
    @property
    def itemWarnings(self) -> DiagnosticsCategory:
        """a category: an item left its valid range - a sliding joint before the start or beyond the end of its chain (``startOfChain``, ``endOfChain``), more contact regions of ``ObjectContactCurveCircles`` than ``maximumContactRegions`` (``tooManyContactRegions``); the records carry ``value``; reportLevel 2 and maxPrintedEvents 1 by default, so that each event is printed once."""
        ...
    @property
    def solver(self) -> DiagnosticsCategory:
        """a category: events of the solvers - ``initialConstraintsViolations``, the time integrations whose initial positions or velocities do not fulfill the constraints (``timeIntegration.generalizedAlpha.checkInitialConstraints``), and ``pardisoFallback``, a matrix that PARDISO failed to solve and SparseLU solved; the test suite reports them per test model; reportLevel 2 and maxPrintedEvents 1 by default, so that each event is printed once."""
        ...
    @property
    def deprecation(self) -> DiagnosticsCategory:
        """a category: the uses of deprecated names, counted by ``source.name``, the source being ``simulationSettings``, ``visualizationSettings``, ``settings``, ``items``, ``functions`` or ``library``, e.g. ``settings.special.solver.multiThreadingLoadBalancing``; counted also when the warning is not shown, so that a test reads it instead of catching warnings; reportLevel 0 by default."""
        ...
    @property
    def warnings(self) -> DiagnosticsCategory:
        """a category: the warnings of the C++ core and of the Python library that have no category of their own, counted by their class ``<area>.<name>``, e.g. ``solver.minimumStepSize``, ``system.deleteNodeUsed``, ``FEM.numpy2``; the records carry the place ``file:line`` in the user's script as item; reportLevel 2, maxPrintedEvents 10 and maxReportedRecords 1000 by default, so that the first 10 warnings of each class are printed; a warning from Python by diagnostics.Warn."""
        ...
    @property
    def solverStatistics(self) -> DiagnosticsCategory:
        """statistics, not events: the counts of the static and dynamic solvers summed over every solve since the import of exudyn or the last Reset() - ``solves``, ``steps`` (accomplished), ``rejectedSteps`` (repeated with a smaller step size), ``newtonIterations``, ``jacobians`` (computed and factorized), ``discontinuousIterations``; the explicit solvers count no Newton iterations and Jacobians. Always counted, without records and without printing; not part of Summary() and HasEvents(), cleared by Reset(); e.g. ``exu.diagnostics.solverStatistics.counts['jacobians']``."""
        ...
    @overload
    def Summary(self, asText: bool=False) -> Union[dict, str]: 
        """The non-zero counts of all categories of events (without solverStatistics): a dict of the category name to its dict of counts, or with asText=True a text with one line per category."""
        ...
    @overload
    def Warn(self, event: str, message: str) -> None: 
        """A warning from Python, e.g. from a function of a library or a script, as the C++ core issues it: counted in diagnostics.warnings under event, its class `<area>.<name>`, stored, and printed as Python WARNING with the file and line of the user's script (the first frame outside the exudyn package) for the first maxPrintedEvents of its class, unless config.suppressWarnings."""
        ...
    @overload
    def HasEvents(self) -> bool: 
        """True if any category of events (not solverStatistics) has counted an event since the import of exudyn or the last Reset()."""
        ...
    @overload
    def Reset(self) -> None: 
        """Clear the counts and the records of all categories, solverStatistics included; the report settings stay."""
        ...
class Experimental:
    """Experimental features, not intended for regular users; for available features, see the C++ code class PyExperimental"""
    eigenFullPivotLUsolverDebugLevel:int
    """debug output of the EigenDense solver with full pivoting: 0 (default) = none, 1 = rank and information, 2 = also the matrices."""
    markerSuperElementRigidTexpSO3:int
    """if nonzero (default), MarkerSuperElementRigid uses the additional tangent operator TexpSO3 of the rotation parameters."""
    @overload
    def EvaluateMathFunction(self, name: str, x: ArrayLike, y: ArrayLike=[], implementation: str='std', repetitions: int=1) -> Tuple[ArrayLike, float]: 
        """Evaluate a function of the math library the way the C++ code of Exudyn calls it, to compare the platforms: name is one of sin, cos, tan, asin, acos, atan, atan2, exp, log, pow, sinh, cosh, tanh, cbrt, fmod, sqrt; y is the second argument of atan2, pow and fmod, of the size of x; implementation is std (the C++ library, one call per value), stdLoop (in a loop the compiler may vectorize), portable (the functions of musl libc compiled into Exudyn, the same bits on every platform), exudyn (EM::Sin, ..., what the C++ code of Exudyn calls: the library, or portable with the switch EXUDYN_PORTABLE_MATH) or, on Windows x64, stdNoFMA3 (the UCRT without its FMA3 code path); the evaluation is repeated repetitions times for a timing.
        
        Returns the values as numpy array and the time per evaluation in seconds. python/testing/mathFunctionsPlatform.py compares the platforms with it
        """
        ...
special:Special
"""special attributes and functions, such as global (solver) flags or helper functions; not intended for regular users; for available features, see the C++ code class PySpecial"""
diagnostics:Diagnostics
"""the counts and records of what happened in a run, by category: events that do not stop a simulation but explain its result. Every event is counted by its name, always; `reportLevel` of a category decides whether it is also stored as a record (1) and printed (2). The solver prints the counts at the end of a run with new events, if `verboseMode` >= 1. See [](#sec-solver-diagnostics)"""
experimental:Experimental
"""Experimental features, not intended for regular users; for available features, see the C++ code class PyExperimental"""
