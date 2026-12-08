#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  Everything that uses NGsolve and netgen, imported inside the functions: KirchhoffMaterial, the index
#           resorting, and the methods of FEMmodel (the mixin _NGsolveMixin).
#
# Author:   Johannes Gerstmayr; Joachim Schöberl (support for Netgen and NGsolve \cite{Schoeberl1997,NGsolve2014,NGsolve2022} import and eigen computations)
# Date:     2020-03-10 (created as FEM.py), 2026-11-25 (the package exudyn.FEM)
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

from exudyn.misc.docmeta import docmeta
import exudyn as exu
import exudyn.itemInterface as eii
from exudyn.advancedUtilities import IsValidURealInt
from exudyn.rigidBodyUtilities import Skew
import numpy as np
from .misc import SparseTripletsToScipySparseCSR, _ScipySparseToTriplets, _InterfaceSharedNodes, _SharedNodesText
from exudyn.materials import _MaterialValues #density, youngsModulus, poissonsRatio of a MaterialSolidBasic or its dict

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'KirchhoffMaterial',
    ]

def _ResortIndicesOfCSRmatrix(mXXYYZZ, numberOfRows):
    """resort indices of given NGsolve CSR matrix in XXXYYYZZZ format to XYZXYZXYZ format; numberOfRows must be equal to columns
    needed for import from NGsolve
    """
    #compute resorting index array [0,1,2, 3,4,5, 6,7,8] ==> [0,3,6, 1,4,7, 2,5,8]
    if numberOfRows%3 != 0:
        raise ValueError("ResortIndicesOfCSRmatrix: numberOfRows must be multiple of 3")
    
    #compute transformation of indices:
    r = np.arange(numberOfRows).reshape((int(numberOfRows/3),3))
    r = r.T.flatten()
    
    mXXYYZZ[:,0] = r[mXXYYZZ[:,0].astype(int)]
    mXXYYZZ[:,1] = r[mXXYYZZ[:,1].astype(int)]

    
def _ResortIndicesOfNGvector(vXXYYZZ):
    """resort indices of given NGsolve vector in XXXYYYZZZ format to XYZXYZXYZ format
    """
    #compute resorting index array [0,1,2, 3,4,5, 6,7,8] ==> [0,3,6, 1,4,7, 2,5,8]
    v = np.array(vXXYYZZ)
    numberOfRows = len(v)
    if numberOfRows%3 != 0:
        raise ValueError("ResortIndicesOfNGvector: length must be multiple of 3")

    vNew = np.zeros(numberOfRows)

    #compute transformation of indices:
    r = np.arange(numberOfRows).reshape((int(numberOfRows/3),3))
    r = r.T.flatten()
    
    # for i in range(numberOfRows): #for loop is slow, but works ok for 100.000 DOF
    #     vNew[r[i]] = v[i]
    vNew[r[:]] = v[:]

    return vNew
    
def _ResortIndicesExudyn2NGvector(vXYZXYZ):
    """resort indices of given Exudyun vector XYZXYZXYZ to NGsolve vector in XXXYYYZZZ format
    """
    #compute resorting index array [0,1,2, 3,4,5, 6,7,8] ==> [0,3,6, 1,4,7, 2,5,8]
    v = np.array(vXYZXYZ)
    numberOfRows = len(v)
    if numberOfRows%3 != 0:
        raise ValueError("ResortIndicesOfNGvector: length must be multiple of 3")

    vNew = np.zeros(numberOfRows)

    #compute transformation of indices:
    r = np.arange(numberOfRows).reshape((int(numberOfRows/3),3))
    r = r.T.flatten()
    
    # for i in range(numberOfRows): #for loop is slow, but works ok for 100.000 DOF
    #     vNew[i] = v[r[i]]
    vNew[:] = v[r[:]]

    return vNew





#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
class KirchhoffMaterial:
    """class for representation of Kirchhoff (linear elastic, 3D and 2D) material

    Note:
        use planeStress=False for plane strain
    """
    def __init__(self, youngsModulus=None, poissonsRatio=None, density = 0, 
                 materials = None, fes = None,
                 planeStress = True):
        """add according nodes, objects and constraints for FFRF object to MainSystem mbs; only implemented for Euler parameters

        Args:
            youngsModulus: Young's modulus for single domain and material; in case of multi-domain, it must be None
            poissonsRatio: Poisson's ratio for single domain and material; in case of multi-domain, it must be None
            density: density for for single domain and material; in case of multi-domain, it must be 0 or None
            materials: dictionary of the materials according to names in NGsolve mesh: MaterialSolidBasic items, their dicts, or dicts containing youngsModulus, poissonsRatio and density per material, see ImportMeshFromNGsolve
            fes: in case of materials dictionary, fes (as returned by ImportMeshFromNGsolve) has to be provided
            planeStress: set True for 2D materials (currently not used)
        """
        self.youngsModulus = youngsModulus
        self.poissonsRatio = poissonsRatio
        self.density = density
        self.planeStress = planeStress

        self.useMaterials = materials is not None            
        if self.useMaterials:
            if (self.density is not None and density!=0) or self.youngsModulus is not None or self.poissonsRatio is not None:
                raise ValueError('KirchhoffMaterial: if arg "materials" is used, then density, youngsModulus and poissonsRatio must be None')
            if fes is None:
                raise ValueError('KirchhoffMaterial: if arg "materials" is used, then fes has to be provided as returned by ImportMeshFromNGsolve')
                
        elif not (IsValidURealInt(self.youngsModulus) 
                  and IsValidURealInt(self.poissonsRatio) 
                  and IsValidURealInt(self.density) ):
            raise ValueError('KirchhoffMaterial: if arg "materials" is None, density, youngsModulus and poissonsRatio must be valid positive float values')

        if self.useMaterials:
            self.materials = materials
            self.fes = fes
            import ngsolve as ngs
            #convert materials into single dicts
            densityDict = {}
            youngsModulusDict = {}
            poissonsRatioDict = {}
            for mat in fes.mesh.GetMaterials():
                if mat not in materials:
                    raise ValueError('KirchhoffMaterial: mesh contains material "'+mat+'" which could not be found in arg materials')
        
            for key, value in materials.items():
                value = _MaterialValues(value, 'KirchhoffMaterial')
                densityDict[key] = value['density']
                youngsModulusDict[key] = value['youngsModulus']
                poissonsRatioDict[key] = value['poissonsRatio']
        
            #at this point, instead of parameters, we have coefficient functions for the mechanical parameters
            #they represent the correct parameter in each material region
            self.density = ngs.CoefficientFunction([densityDict[mat] for mat in fes.mesh.GetMaterials()])
            self.youngsModulus = ngs.CoefficientFunction([youngsModulusDict[mat] for mat in fes.mesh.GetMaterials()])
            self.poissonsRatio = ngs.CoefficientFunction([poissonsRatioDict[mat] for mat in fes.mesh.GetMaterials()])

        Em = self.youngsModulus
        nu = self.poissonsRatio

        if not self.useMaterials: #not available in case of materials!
            lam = nu*Em / ((1 + nu) * (1 - 2*nu))
            mu = Em / (2*(1 + nu))
            self.elasticityTensor = np.array([[lam + 2*mu, lam, lam, 0, 0, 0],
                                  [lam, lam + 2*mu, lam, 0, 0, 0],
                                  [lam, lam, lam + 2*mu, 0, 0, 0],
                                  [0, 0, 0, mu, 0, 0],
                                  [0, 0, 0, 0, mu, 0],
                                  [0, 0, 0, 0, 0, mu]])
    
            if self.planeStress:
                self.elasticityTensor2D = Em/(1-nu**2)*np.array([[1, nu, 0],
                                                                [nu, 1, 0],
                                                                [0, 0, (1-nu)/2]])
            else:
                self.elasticityTensor2D = np.array([[lam + 2*mu, lam, 0],
                                                    [lam, lam + 2*mu, 0],
                                                    [0, 0, mu]])


    def Strain2Stress(self, strain):
        """convert strain tensor into stress tensor using elasticity tensor
        """
        if self.useMaterials:
            raise ValueError('KirchhoffMaterial: Strain2Stress is not callable in case of multi-domain materials')
        E = strain
        strainVector = np.array([  E[0,0],   E[1,1],   E[2,2],
                                 2*E[1,2], 2*E[0,2], 2*E[0,1]])
        SV = self.StrainVector2StressVector(strainVector)
        S = np.array([[SV[0], SV[5], SV[4]],
                      [SV[5], SV[1], SV[3]],
                      [SV[4], SV[3], SV[2]]])
        return S

    def StrainVector2StressVector(self, strainVector):
        """convert strain vector into stress vector
        """
        if self.useMaterials:
            raise ValueError('KirchhoffMaterial: StrainVector2StressVector is not callable in case of multi-domain materials')
        return self.elasticityTensor @ strainVector

    def StrainVector2StressVector2D(self, strainVector2D):
        """compute 2D stress vector from strain vector
        """
        if self.useMaterials:
            raise ValueError('KirchhoffMaterial: StrainVector2StressVector2D is not callable in case of multi-domain materials')
        #E=strain
        #strainVector2D = np.array([E[0,0], E[1,1], 2*E[0,1]])
        SV = self.elasticityTensor2D @ strainVector2D
        #S = np.array([[SV[0], SV[2]], [SV[2], SV[1]]])
        return SV

    def LameParameters(self):
        """compute Lame parameters from internal Young's modulus and Poisson ratio

        Returns:
            return vector [mu, lam] of Lame parameters
        """
        E = self.youngsModulus
        nu = self.poissonsRatio
        mu  = E / 2 / (1+nu) #Lame parameters
        lam = E * nu / ((1+nu)*(1-2*nu))
        return [mu, lam]


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
def _IsOneMaterial(material):
    """the one material of an item, its dict, or a dict of density, youngsModulus and poissonsRatio: True; a dict
    {region: material}: False"""
    return not isinstance(material, dict) or 'materialType' in material or 'youngsModulus' in material

def _KirchhoffMaterialOf(material, functionName, fes=None):
    """the KirchhoffMaterial of a KirchhoffMaterial, of one material (_MaterialValues), or of {region: material} with
    the NGsolve space fes"""
    if isinstance(material, KirchhoffMaterial):
        return material
    if _IsOneMaterial(material):
        values = _MaterialValues(material, functionName)
        return KirchhoffMaterial(values['youngsModulus'], values['poissonsRatio'], values['density'])
    if fes is None:
        raise ValueError(functionName + ': a material per region, {region: material}, needs the NGsolve space fes')
    return KirchhoffMaterial(materials=material, fes=fes)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _NGsolveMixin:
    """the import of meshes and matrices from NGsolve, and the computations with NGsolve; a part of FEMmodel, which holds the data"""

    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    def GetNodesOfNGsolveBoundary(self, mesh, boundaryName):
        """internal function to get ngsolve mesh nodes of boundary with name boundaryName
        """
        ngMesh = mesh.ngmesh
        bcList = mesh.GetBoundaries()
        #node2BC = np.zeros(mesh.nv, dtype=np.int32) #0 is default
        boundaryNodes = set()  #use a set to avoid duplicates
        for i, el in enumerate(ngMesh.Elements2D()):
            if bcList[el.index - 1] == boundaryName:
                for node in el.points:
                    #node2BC[node] = ...
                    boundaryNodes.add(node.nr - 1)  #convert netgen point ID (1-based) to int;
        return list(boundaryNodes)  #convert to list before returning

    def CreateNGsolveBoundaryNodeSets(self, mesh, boundaryNamesList=None, warnNodeSets=True):
        """create node sets for given (or all) boundaries in NGsolve; node sets are added to existing node sets

        Args:
            mesh: a previously created `ngs.mesh` (NGsolve mesh, see examples)
            boundaryNamesList: a List of boundary names used to define mesh boundaries or None; if given, node sets are only created for the given boundary names

        Returns:
            list of nodeSets according to FEMmodel nodeSets structure, a dictionary with 'Name', 'NodeNumbers' and 'NodeWeights'
        """
        nodeSets = []
        try:
            ngMesh = mesh.ngmesh
            bcList = mesh.GetBoundaries()
            if boundaryNamesList is None:
                boundaryNamesList = []
                for name in bcList:
                    if name not in boundaryNamesList:
                        boundaryNamesList.append(name)
            
            boundaryNodesDict = {}
            for name in boundaryNamesList:
                boundaryNodesDict[name] = set()
    
            for i, el in enumerate(ngMesh.Elements2D()):
                if (el.index > 0 
                    and (len(bcList) > (el.index-1) )
                    and bcList[el.index - 1] in boundaryNamesList):
                    for node in el.points:
                        boundaryNodesDict[bcList[el.index - 1]].add(node.nr - 1)  #convert netgen point ID (1-based) to int;
        
            for name in boundaryNamesList:
                nodeList = np.array(list(boundaryNodesDict[name]))
                nNodesBC = len(nodeList)
                try:
                    weights = self.GetNodeWeightsFromSurfaceAreas(nodeList)
                except Exception as _: #e
                    if warnNodeSets: 
                        exu.diagnostics.Warn('FEM.boundaryNodeSets', 'CreateNGsolveBoundaryNodeSets: could not compute correct node weights for boundary "'+name+'"')
                    weights = 1/nNodesBC*np.ones(nNodesBC)
                    
                bcDict = {'Name':name, 'NodeNumbers':nodeList, 'NodeWeights':weights, 'type':'boundary'}
                nodeSets.append(bcDict)
        except Exception as _: #e
            if warnNodeSets: 
                exu.diagnostics.Warn('FEM.boundaryNodeSets', 'CreateNGsolveBoundaryNodeSets: could not compute node sets for boundaries')

        return nodeSets

    @docmeta(author='Johannes Gerstmayr, Joachim Schöberl')
    def ImportMeshFromNGsolve(self, mesh, density=None, youngsModulus=None, poissonsRatio=None, 
                              materials = None, createBoundaryNodeSets = True, boundaryNamesList=None,
                              verbose = False, meshOrder = 1, material = None, **kwargs):
        """import mesh from NETGEN/NGsolve and setup mechanical problem

        Args:
            mesh: a previously created `ngs.mesh` (NGsolve mesh, see examples)
            youngsModulus: In case of single material: Young's modulus used for mechanical model
            poissonsRatio: In case of single material: Poisson's ratio used for mechanical model
            density: In case of single material: density used for mechanical model
            materials: dictionary of material dictionaries according to names in NGsolve mesh, containing youngsModulus, poissonsRatio and density per material, see example
            material: instead of density, youngsModulus and poissonsRatio or materials: one material, a MaterialSolidBasic item or its dict, or a dict {name: material} with the names of the materials of the NGsolve mesh; the same material items then go to the other functions of FEMmodel and to the items of the model
            createBoundaryNodeSets: if True, during import named boundaries conditions of the mesh are transformed into node sets for further use during mode creation, etc.
            boundaryNamesList: given as list of boundary names to be used for boundary node sets or None (creating node sets for all boundaries)
            meshOrder: use 1 for linear elements and 2 for second order elements (recommended to use 2 for much higher accuracy!); with 2, the surface also gets the 6-node triangles ('Trigs6'), which the FFRF objects draw curved
            verbose: set True to print out some status information

        Returns:
            creates according nodes, elements, in FEM and returns [bfM, bfK, fes] which are the (mass matrix M, stiffness matrix K) bilinear forms and the finite element space fes;
            the elements are 'Tet4' (meshOrder=1) or 'Tet10' (meshOrder=2) in the node order of Abaqus C3D4 and C3D10 - the corners positively oriented,
            then the mid nodes of the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 -, and elementSets has one set per material of the mesh, named as the material (#3528)

        Note:
            The interface to NETGEN/NGsolve has been created together with Joachim Schöberl, main developer
            of NETGEN/NGsolve [Schoeberl1997,NGsolve2014]; Thank's a lot!
            download NGsolve at: https://ngsolve.org/
            NGsolve needs Python 3.7 (64bit) ==> use according EXUDYN version!
            note that node/element indices in the NGsolve mesh are 1-based and need to be converted to 0-base!
            setting ngsolve.SetNumThreads(nt) you can select the number of treads that are used for assemble or other functionality with NGsolve functionality

        Example:
            ... #assume you have a FEMmodel fem and a NGsolve mesh
            #we have to define specific materials and (if still in the mesh), the default material
            materials = {'default':{'youngsModulus':2.1e11, 'poissonsRatio':0.3, 'density':7800},
                         'steel':{'youngsModulus':2.1e11, 'poissonsRatio':0.3, 'density':7800},
                         'aluminum':{'youngsModulus':7e10, 'poissonsRatio':0.35, 'density':2700},
                         }
            fem.ImportMeshFromNGsolve(self, mesh, materials)
            #==> fem has now nodes, elements, node sets, etc. set according to mesh
        """
        import ngsolve as ngs

        if meshOrder < 1 or meshOrder > 2:
            raise ValueError('mesh order > 1 or mesh order < 2 not supported!')
            
        if meshOrder == 2:
            mesh.ngmesh.SecondOrder()

        if verbose: exu.Print("NGsolve create mechanics FE space ...")
        if meshOrder == 1:
            fes = ngs.VectorH1(mesh, order=meshOrder) #add interleaved = True to get xyzxyz sorting
        else:
            fes = ngs.NodalFESpace(mesh, order=meshOrder)**3
        
        if material is not None:
            if materials is not None or density is not None or youngsModulus is not None or poissonsRatio is not None:
                raise ValueError('ImportMeshFromNGsolve: give either material, or materials, or density, youngsModulus and poissonsRatio')
            if _IsOneMaterial(material):
                values = _MaterialValues(material, 'ImportMeshFromNGsolve')
                (density, youngsModulus, poissonsRatio) = (values['density'], values['youngsModulus'], values['poissonsRatio'])
            else:
                materials = material
        useMaterials = materials is not None
        if useMaterials:
            if density is not None or youngsModulus is not None or poissonsRatio is not None:
                raise ValueError('ImportMeshFromNGsolve: if arg "materials" is defined, then density, youngsModulus and poissonsRatio must be None')
        
        if useMaterials:
            #convert into single dicts
            densityDict = {}
            youngsModulusDict = {}
            poissonsRatioDict = {}
            for mat in mesh.GetMaterials():
                if mat not in materials:
                    raise ValueError('ImportMeshFromNGsolve: mesh contains material "'+mat+'" which could not be found in arg materials')
        
            for key, value in materials.items():
                value = _MaterialValues(value, 'ImportMeshFromNGsolve')
                densityDict[key] = value['density']
                youngsModulusDict[key] = value['youngsModulus']
                poissonsRatioDict[key] = value['poissonsRatio']
        
            #at this point, instead of parameters, we have coefficient functions for the mechanical parameters
            #they represent the correct parameter in each material region
            density = ngs.CoefficientFunction([densityDict[mat] for mat in mesh.GetMaterials()])
            youngsModulus = ngs.CoefficientFunction([youngsModulusDict[mat] for mat in mesh.GetMaterials()])
            poissonsRatio = ngs.CoefficientFunction([poissonsRatioDict[mat] for mat in mesh.GetMaterials()])
        
        #create finite element spaces for mass matrix and stiffness matrix    
        u = fes.TrialFunction()
        v = fes.TestFunction()
        bfK = ngs.BilinearForm(fes)
        bfM = ngs.BilinearForm(fes)

        def StressFromStrain(eps, mu, lam):
            return 2*mu*eps + lam*ngs.Trace(eps) * ngs.Id(eps.dims[0])

        mu  = youngsModulus / 2 / (1+poissonsRatio) #Lame parameters
        lam = youngsModulus * poissonsRatio / ((1+poissonsRatio)*(1-2*poissonsRatio))

        #setup (linear) mechanical FE-space
        bfK += ngs.InnerProduct(StressFromStrain(ngs.Sym(ngs.Grad(u)),mu,lam), ngs.Sym(ngs.Grad(v)))*ngs.dx
        bfM += density*u*v * ngs.dx

        with ngs.TaskManager():
            if verbose: print ("NGsolve assemble M and K")
            bfK.Assemble()
            bfM.Assemble()

        #+++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #export to scipy sparse matrices:
        from scipy.sparse import csr_matrix
        if verbose: print ("NGsolve convert system matrices to scipy csr_matrix format")
        K = csr_matrix( bfK.mat.CSR(), copy=True )
        M = csr_matrix( bfM.mat.CSR(), copy=True )
        if verbose: exu.Print("K.shape=",K.shape)

        #convert csr_matrix in NGsolve to exudyn sparse CSR np.array:
        M1 = _ScipySparseToTriplets(M)
        K1 = _ScipySparseToTriplets(K)

        nMK = M.shape[0] #get size of mass matrix; assume square matrix!
        #NGsolve sorts indices as x0x1x2...y0y1y2...z0z1z2...., but is needed as x0y0z0x1y1z1...
        _ResortIndicesOfCSRmatrix(M1, nMK)
        _ResortIndicesOfCSRmatrix(K1, nMK)


        #+++++++++++++++++++++++++++++++++++++++++++++++++++++++
        #get node, element and surface list:
        nodeList=[]
        tetList=[]
        surfaceTriangleList=[] #for drawing
        surfaceTriangle6List=[] #order 2: the 6-node triangles, drawn curved
        NE = mesh.ne
        if verbose: exu.Print("number of tets=", NE)

        if meshOrder == 1:
            NP = len(mesh.vertices)
            if verbose: exu.Print("number of points=", NP)
            for n in mesh.vertices: 
                nodeList+=[list(n.point)]
        else:
            NP = len(mesh.ngmesh.Points())
            if verbose: exu.Print("number of points=", NP)
    
            for n in mesh.ngmesh.Points(): 
                nodeList+=[list(n)]

    
        #extract 3D elements from mesh; NETGEN orients a tet negatively and puts the mid nodes on the edges
        #0-1, 0-2, 0-3, 1-2, 1-3, 2-3: corners 1 and 2 swapped give the positive orientation and the order of Abaqus
        #C3D4 and C3D10, the mid nodes on 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 (#3528)
        tetOrder = [0, 2, 1, 3] if meshOrder == 1 else [0, 2, 1, 3, 5, 7, 4, 6, 9, 8]
        materialNames = list(mesh.GetMaterials())
        materialElements = [[] for name in materialNames] #the element numbers per material, as element sets
        tets = mesh.ngmesh.Elements3D()
        cnt=0
        for el in tets:
            points = el.vertices if meshOrder == 1 else el.points
            if len(el.vertices) == 4 and len(points) == len(tetOrder): #check if element is a tet
                tetIndices = [int(points[i].nr)-1 for i in tetOrder] #convert to 0-base
                tetList += [tetIndices]
                materialElements[el.index-1] += [len(tetList)-1]
            else:
                raise ValueError('ImportMeshFromNGsolve: invalid element in ngmesh, elementNr=' + str(cnt) + '; tet elements required')
            cnt+=1

        #the surface elements of NETGEN point outward, as the surface of VolumeToSurfaceElements does (#2321)
        surface = mesh.ngmesh.Elements2D() #surface mesh
        if meshOrder == 1:
            for st in surface: 
                vertices = []
                for v in st.vertices: #st.points gives all nodes (for order>1), vertices only vertex points (always 4 per tet)
                    vertices += [v.nr-1] #convert to 0-based indices
                if len(vertices) != 3:
                    raise ValueError('ImportMeshFromNGsolve: expected linear 3-node surface elements')

                surfaceTriangleList += [vertices]
        else: #order 2
            for st in surface: 
                w = []
                for v in st.points: #st.points gives all nodes (for order>1), vertices only vertex points (always 4 per tet)
                    w += [v.nr-1] #convert to 0-based indices
                if len(w) != 6:
                    raise ValueError('ImportMeshFromNGsolve: expected second order 6-node surface elements')

                surfaceTriangle6List += [[w[0],w[1],w[2],w[5],w[3],w[4]]] #corners, then the mid nodes of 0-1, 1-2, 2-0
                surfaceTriangleList += [[w[0],w[5],w[4]]]
                surfaceTriangleList += [[w[5],w[1],w[3]]]
                surfaceTriangleList += [[w[5],w[3],w[4]]]
                surfaceTriangleList += [[w[4],w[3],w[2]]]

        nodes = np.array(nodeList)
        elements=np.array(tetList)
        trigList = surfaceTriangleList

        self.nodes = {'Position':nodes}
        self.elements = [{'Name':'NGsolve', ('Tet4' if meshOrder == 1 else 'Tet10'):elements}]
        self.elementSets = [{'Name':name, 'ElementNumbers':np.array(numbers, dtype=int)}
                            for (name, numbers) in zip(materialNames, materialElements)]
        self.massMatrix = SparseTripletsToScipySparseCSR(M1)
        self.stiffnessMatrix = SparseTripletsToScipySparseCSR(K1)
        self.surface = [{'Name':'meshSurface','Trigs':trigList}]
        if meshOrder == 2: #the 6-node triangles beside their flat split, for drawing (#2709)
            self.surface[0]['Trigs6'] = surfaceTriangle6List
        self._ConvertSurfaceLists2Numpy() #avoid lists of lists

        if createBoundaryNodeSets:
            self.nodeSets = self.CreateNGsolveBoundaryNodeSets(mesh, boundaryNamesList=boundaryNamesList)
            
        self.metaData['source'] = 'NGsolve'

        return [bfM, bfK, fes]



    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    @docmeta(author='Johannes Gerstmayr, Joachim Schöberl')
    def ComputeEigenmodesNGsolve(self, bfM, bfK,
                                 nEigenModes,
                                 maxEigensolveIterations=40,
                                 excludeRigidBodyModes=0,
                                 verbose=False):
        """compute nEigenModes smallest eigenvalues and eigenmodes from mass and stiffnessMatrix; store mode vectors in modeBasis, but exclude a number of 'excludeRigidBodyModes' rigid body modes from modeBasis; uses scipy for solution of generalized eigenvalue problem

        Args:
            nEigenModes: prescribe the number of modes to be computed; total computed modes are  (nEigenModes+excludeRigidBodyModes), but only nEigenModes with smallest absolute eigenvalues are considered and stored
            excludeRigidBodyModes: if rigid body modes are expected (in case of free-free modes), then this number specifies the number of eigenmodes to be excluded in the stored basis (usually 6 modes in 3D)
            maxEigensolveIterations: maximum number of iterations for iterative eigensolver; default=40
            verbose: if True, output some relevant information during solving

        Returns:
            eigenmodes are stored internally in FEMmodel as 'modeBasis' and eigenvalues as 'eigenValues'
        """
        if self.ties:
            raise ValueError('FEMmodel.ComputeEigenmodesNGsolve: the ties of TieSurfaces need ComputeEigenmodes')
        import ngsolve as ngs

        maxIt = maxEigensolveIterations

        from ngsolve.eigenvalues import PINVIT

        with ngs.TaskManager():
            KM = bfK.mat.CreateMatrix()
            KM.AsVector().data = bfK.mat.AsVector() + 1e6* bfM.mat.AsVector()
        
            inv = KM.Inverse(inverse='sparsecholesky')
            res = PINVIT(bfK.mat, bfM.mat, inv, num=nEigenModes+excludeRigidBodyModes, maxit=maxIt, \
                            printrates=verbose, GramSchmidt=True)

        #nDOF = K.shape[0]
        nDOF = bfK.space.ndof
        eigVecs = np.zeros((nDOF, nEigenModes))
        for i in range(nEigenModes):
            #eigVecs[:,i] = np.array(res[1][excludeRigidBodyModes+i])
            eigVecs[:,i] = _ResortIndicesOfNGvector(np.array(res[1][excludeRigidBodyModes+i]))
        
        self.modeBasis = {'matrix':eigVecs, 'type':'NormalModes'}
        self.eigenValues = np.abs(res[0][excludeRigidBodyModes:excludeRigidBodyModes + nEigenModes])
                         
        if verbose: print ("eigenfrequencies (Hz) =",(0.5/np.pi)*np.sqrt(np.abs(res[0][excludeRigidBodyModes:excludeRigidBodyModes + nEigenModes])))

    #%%+++++++++++++++++++++++++++++++++++++++++++++++++++++
    @docmeta(author='Johannes Gerstmayr, Joachim Schöberl')
    def ComputeHurtyCraigBamptonModesNGsolve(self,
                                      bfM, bfK,
                                      interfaces,
                                      nEigenModes,
                                      maxEigensolveIterations=40,
                                      verbose=False):
        """compute static  and eigen modes based on Hurty-Craig-Bampton, for details see theory part [Section](#sec:theory:CMS). This function uses internal computational functionality of NGsolve and is often much faster than the scipy variant

        Args:
            bfM: bilinearform for mass matrix as retured in ImportMeshFromNGsolve(...)
            bfK: bilinearform for stiffness matrix as retured in ImportMeshFromNGsolve(...)
            interfaces: [interface0, interface1, ...] the interfaces, each a set of 'Position' nodes for which a rigid body interface (displacement/rotation and force/torque) is created: a list of node numbers, or a dict with 'nodes', e.g. of GetInterface; the interfaces are rigid (RBE2) and may not share nodes (a ValueError names the interfaces and nodes)
            nEigenModes: number of eigen modes in addition to static modes (may be zero for RBE2 computationMode); eigen modes are computed for the case where all rigid body motions at boundaries are fixed; only smallest nEigenModes absolute eigenvalues are considered
            maxEigensolveIterations: maximum number of iterations for iterative eigensolver; default=40
            verbose: if True, output some relevant information during solving

        Returns:
            stores computed modes in self.modeBasis and abs(eigenvalues) in self.eigenValues
        """
        if self.ties:
            raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModesNGsolve: the ties of TieSurfaces need ComputeHurtyCraigBamptonModes')

        import ngsolve as ngs
        import time
        start_time = time.time()
        #from scipy.linalg import solve, eigh, eig #eigh for symmetric matrices, positive definite
        
        boundaryNodesList = [list(interface['nodes']) if isinstance(interface, dict) else interface for interface in interfaces]
        sharedNodes = _InterfaceSharedNodes(boundaryNodesList, 'FEMmodel.ComputeHurtyCraigBamptonModesNGsolve')
        if sharedNodes: #a shared node would follow two rigid motions
            raise ValueError('FEMmodel.ComputeHurtyCraigBamptonModesNGsolve: ' + _SharedNodesText(sharedNodes) + '; the rigid '
                             'interfaces may not share nodes; use ComputeHurtyCraigBamptonModes with RBE3, or interfaces '
                             'without common nodes')
        nNodeLists = len(boundaryNodesList)
        #sizes of internal and boundary nodes:
        #M = bfM.mat
        K = bfK.mat
        n = K.height
        nNodes = int(n/3)
        nodesPos = self.GetNodePositionsAsArray()

        bndDOFsAll = ngs.BitArray(n) #fill in all boundaries later
        bndDOFsAll[:] = False        
        
        #+++++++++++++++++++++++++++
        #compute static rigid body modes:
        addRotationModes = 1
        rbSize = 3 + 3*addRotationModes #size of rigid body coordinates (3 for translation, 6 for translation+rotation)
        nbRBE2 = (nNodeLists-1)*rbSize #number of chosen static modes, 6 DOF per rigid body interface; exclude first rigid body boundary in order to suppress rigid body motion of static modes
        #DOFeig = np.arange(nbRBE2,nbRBE2+nEigenModes) #for final mapping of eigenmode coordinates

        modeBasis = np.zeros((n, nbRBE2+nEigenModes))

        #all rigid body modes
        mvAll = ngs.MultiVector(K.CreateColVector(),0)
        
        #1 rigid body modes
        mvRB = ngs.MultiVector(K.CreateColVector(),6)
        for v in mvRB: v[:]=0 #initialize!

        #rigid body displacements
        for i in range(3):
            mvRB[i][nNodes*i:nNodes*(i+1)] = 1
                        
        #create list of mappings between average rigid body motion and boundary DOF matrix
        #rigidBodyMappings = [[]]*nNodeLists #list of mappings
        cntBoundary = 0 #counter for boundaryNodeLists / number of interfaces
        for cntBoundary, boundaryNodes in enumerate(boundaryNodesList):
            nbn = len(boundaryNodes)
            
            bndDOFs = ngs.BitArray(n)
            bndDOFs[:] = False
    
            DOFb = np.zeros(nbn*3, dtype=int)
            for i in range(len(boundaryNodes)):
                node = boundaryNodes[i]
                #DOFb[i*3:i*3+3] = [node*3,node*3+1,node*3+2] #interleaved xyzxyz
                DOFb[i*3:i*3+3] = [node,node+nNodes,node+2*nNodes] #xxxx yyyy zzzz
                
            for i, d in enumerate(DOFb):
                bndDOFs[d] = True

            bndDOFsAll |= bndDOFs
            
            #compute midpoints of boundary nodes:
            p0 = np.zeros(3)
            for node in boundaryNodes:
                p0 += nodesPos[node]
            
            p0 = p0*(1./len(boundaryNodes))

            #compute rigid body modes for this boundary:
            for i in range(3): #iterate about 3 rotation axes
                rot = np.zeros(3) #rotation vector, unit rotation
                rot[i] = 1
                rotTilde = Skew(rot)
                for bj in boundaryNodes:
                    p = nodesPos[bj]-p0
                    qRot = rotTilde@p

                    for k in range(3):
                        mvRB[i+3][bj+k*nNodes] = qRot[k]
            
            proj = ngs.Projector(bndDOFs, True)
            for v in mvRB:
                hv = v.CreateVector()
                hv.data = proj * v
                mvAll.Append(hv)
        
        if verbose: exu.Print('solve...')
        KiiInv = K.Inverse(~bndDOFsAll,inverse='sparsecholesky')
        if verbose: exu.Print('...ready')

        #compute static modes for all rigid body boundaries
        mvAll.data = mvAll - KiiInv @ K * mvAll
            
        for i in range(len(mvAll)-1*rbSize):
            modeBasis[:,i] = _ResortIndicesOfNGvector(mvAll[i+1*rbSize])
   
        #++++++++++++++++++++++++++++++++++++++
        #compute modes for free inner nodes:    
        from ngsolve.eigenvalues import PINVIT

        if nEigenModes != 0:
            if verbose: exu.Print('compute eigenvectors of inner nodes...')
            maxIt = maxEigensolveIterations
            with ngs.TaskManager():#pajetrace=10**8):
                #with shift strategy, but not necessary for inner nodes (no rigid-body-modes)
                # KM = bfK.mat.CreateMatrix()
                # KM.AsVector().data = bfK.mat.AsVector() + 1e6* bfM.mat.AsVector()
                # KMinv = KM.Inverse(~bndDOFsAll,inverse='sparsecholesky')
                KMinv = KiiInv
                res = PINVIT(bfK.mat, bfM.mat, KMinv, 
                             num=nEigenModes, maxit=maxIt, \
                             printrates=verbose, GramSchmidt=True)
    
            if verbose: exu.Print('...ready')
    
            for i in range(nEigenModes):
                modeBasis[:,i+nbRBE2] = _ResortIndicesOfNGvector(np.array(res[1][i]))

            self.eigenValues = np.abs(res[0][0:nEigenModes])
        else:
            self.eigenValues = np.array([])

        self.modeBasis = {'matrix':modeBasis, 'type':'HCBmodes'}
                         
        if verbose: 
            print ("eigenfrequencies (Hz) =",(0.5/np.pi)*np.sqrt(np.abs(self.eigenValues)))
            exu.Print("HCB NGsolve modes needed %.3f seconds" % (time.time() - start_time))



    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    @docmeta(author='Johannes Gerstmayr, Joachim Schöberl')
    def ComputePostProcessingModesNGsolve(self, fes, material = 0, 
                                          outputVariableType = 'OutputVariableType.StressLocal', 
                                          verbose = False):
        """compute special stress or strain modes in order to enable visualization of stresses and strains in ObjectFFRFreducedOrder; takes a NGsolve fes as input and uses internal NGsolve methods to efficiently compute stresses or strains

        Args:
            fes: finite element space as retured in ImportMeshFromNGsolve(...)
            material: the material for the stresses: a MaterialSolidBasic item or its dict, a dict {name: material} with the names of the materials of the NGsolve mesh, or a KirchhoffMaterial; not needed for strains (material = 0)
            outputVariableType: specify either exudyn.OutputVariableType.StressLocal or exudyn.OutputVariableType.StrainLocal as the desired output variables

        Returns:
            post processing modes are stored in FEMmodel in local variable postProcessingModes as a dictionary, where 'matrix' represents the modes and 'outputVariableType' stores the type of mode as a OutputVariableType

        Note:
            This function is implemented in Python and rather slow for larger meshes; for NGsolve / Netgen meshes, see the according ComputePostProcessingModesNGsolve function, which is usually much faster
        """

        import ngsolve as ngs
        #++++++++++++++++++++++++++++++++++++
        #special ngsolve functions which are put into expression trees:
        def Strain2Stress(eps, mu, lam):
            return 2*mu*eps + lam*ngs.Trace(eps) * ngs.Id(eps.dims[0])
    
        def Strain2Strain(eps, mu, lam):
            return eps
        #++++++++++++++++++++++++++++++++++++
        #exu.Print("t=",outputVariableType)
        if str(outputVariableType) == 'OutputVariableType.StressLocal':
            computeStrains = False
            StressFunction = Strain2Stress
        elif str(outputVariableType) == 'OutputVariableType.StrainLocal':
            computeStrains = True
            StressFunction = Strain2Strain
        else:
            raise ValueError('ComputePostProcessingModes invoked with invalid outputVariableType')

        if material == 0:
            material=KirchhoffMaterial(1, 0, 1)
            if not computeStrains:
                raise ValueError('ComputePostProcessingModes: if material=0, outputVariableType must be StrainLocal')
        material = _KirchhoffMaterialOf(material, 'ComputePostProcessingModesNGsolve', fes)

        nNodes = int(fes.ndof/3)
        modeBasis = self.modeBasis['matrix']
        [mu, lam] = material.LameParameters()
                
        nModeVectors = modeBasis.shape[1]
        stressModesMatrix = np.zeros((nNodes,6*nModeVectors))
    
        meshOrder = fes.components[0].globalorder
        if verbose: exu.Print('ORDER of fes=',meshOrder)
        # meshOrder = 2
        if meshOrder == 1:
            fesStress = ngs.MatrixValued(ngs.H1(fes.mesh, order=meshOrder), symmetric=True)
        else:
            fesStress = ngs.MatrixValued(ngs.NodalFESpace(fes.mesh, order=meshOrder), symmetric=True)

        #order of stresses (per node) = xx,xy,xz,yy,yz,zz (in order xx xx xx xy xy xy...)
        gfStress = ngs.GridFunction(fesStress)
        gfu = ngs.GridFunction(fes)
    
        #map ngsolve stress components xx,xy,yy,xz,yz,zz to Exudyn xx,yy,zz,yz,xz,xy
        ngsStressMap = [0,2,5,4,3,1] #stressModeExu[i] = stressModeNGS[ngsStressMap[i]]
    
        with ngs.TaskManager():
            for i in range(nModeVectors):
                if verbose: exu.Print('compute stress mode ', i, 'of', nModeVectors)
                v = modeBasis[:,i]
                gfu.vec.FV()[:] = _ResortIndicesExudyn2NGvector(v)
                #gfStress.Interpolate(StressFunction(ngs.Sym(ngs.Grad(gfu)), mu, lam).Compile())
                gfStress.Set(StressFunction(ngs.Sym(ngs.Grad(gfu)), mu, lam))
                
                sv = gfStress.vec.FV()
                for j in range(6):
                    stressModesMatrix[:,i*6+j] = sv[ngsStressMap[j]*nNodes:(ngsStressMap[j]+1)*nNodes]
        
        self.postProcessingModes = {'matrix': stressModesMatrix, 
                                    'outputVariableType': outputVariableType}


    #%%++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    @docmeta(author='Johannes Gerstmayr, Joachim Schöberl')
    def CreateNonlinearFEMObjectGenericODE2NGsolve(self, mbs, mesh, 
                                                   density=None, youngsModulus=None, poissonsRatio=None,
                                                   meshOrder=1, color=(0.9,0.4,0.4,1.), material=None):
        """create GenericODE2 object fully nonlinear FEM model using NGsolve; uses always the sparse matrix mode, independent of the solver settings; this model can be directly used inside the multibody system as a static or dynamic nonlinear FEM subsystem undergoing large deformations; computation is several magnitudes slower than ObjectFFRFreducedOrder

        Args:
            mbs: multibody system to which the GenericODE2 is added
            mesh: a previously created `ngs.mesh` (NGsolve mesh, see examples)
            density: density used for mechanical model
            youngsModulus: Young's modulus used for mechanical model
            poissonsRatio: Poisson's ratio used for mechanical model
            meshOrder: use 1 for linear elements and 2 for second order elements (recommended to use 2 for much higher accuracy!)
            color: the color of the drawn surface
            material: instead of density, youngsModulus and poissonsRatio: a MaterialSolidBasic item, its dict, or its number in mbs

        Returns:
            return list [oGenericODE2, nodeList] containing object number of GenericODE2 as well as the list of mbs node numbers of all NodePoint nodes

        Note:
            The interface to NETGEN/NGsolve has been created together with Joachim Schöberl, main developer
            of NETGEN/NGsolve [Schoeberl1997,NGsolve2014]; Thank's a lot!
            download NGsolve at: https://ngsolve.org/
            NGsolve needs Python 3.7 (64bit) ==> use according EXUDYN version!
            note that node/element indices in the NGsolve mesh are 1-based and need to be converted to 0-base!
        """
        import ngsolve as ngs
        from scipy.sparse import csr_matrix
        
        if meshOrder < 1 or meshOrder > 2:
            raise ValueError('mesh order > 1 or mesh order < 2 not supported!')
            
        if meshOrder == 2:
            mesh.ngmesh.SecondOrder()

        if material is not None:
            if density is not None or youngsModulus is not None or poissonsRatio is not None:
                raise ValueError('CreateNonlinearFEMObjectGenericODE2NGsolve: give either material, or density, youngsModulus and poissonsRatio')
            if isinstance(material, (int, exu.MaterialIndex)):
                material = mbs.GetMaterial(material)
            values = _MaterialValues(material, 'CreateNonlinearFEMObjectGenericODE2NGsolve')
            (density, youngsModulus, poissonsRatio) = (values['density'], values['youngsModulus'], values['poissonsRatio'])
        elif density is None or youngsModulus is None or poissonsRatio is None:
            raise ValueError('CreateNonlinearFEMObjectGenericODE2NGsolve: give material, or density, youngsModulus and poissonsRatio')

        nu = poissonsRatio
        mu  = youngsModulus / 2 / (1+nu)
        lam = youngsModulus * nu / ((1+nu)*(1-2*nu))
        
        #compute Green-Lagrange (nonlinear) strain tensor from displacement field
        def GLstrain(u):
            #F = ngs.Id(3) + ngs.Grad(u)
            #return 0.5*(F.trans * F - ngs.Id(3))
            return ngs.Sym(ngs.Grad(u)) + 0.5*(ngs.Grad(u).trans * ngs.Grad(u))
        
        #compute 2nd PK-stress from strain
        def Strain2Stress(eps, mu, lam):
            return 2*mu*eps + lam*ngs.Trace(eps) * ngs.Id(eps.dims[0])
        
        #deformation energy acc. to St. Venant-Kirchhoff material
        def DeformationEnergy (GLstrain, mu, lam):
            #return 0.5*lam*(ngs.Trace(GLstrain))**2 + mu * ngs.Trace(GLstrain*GLstrain) #2*mu/lam*Det(C)**(-lam/2/mu)-1)
            return 0.5*ngs.Trace(Strain2Stress(GLstrain,mu,lam).trans*GLstrain)
        
        #do not add boundary conditions here, otherwise stiffness matrix cannot be exported!
        fes = ngs.NodalFESpace(mesh, order=meshOrder)**3
        uu = fes.TrialFunction()
        #v = fes.TestFunction()
    
        a = ngs.BilinearForm(fes)
        a += ngs.Variation(DeformationEnergy(GLstrain(uu), mu, lam).Compile()*ngs.dx)
        #linear:
        #a += ngs.InnerProduct(Strain2Stress(ngs.Sym(ngs.Grad(uu)),mu,lam), ngs.Sym(ngs.Grad(v)))*ngs.dx
        
        #define grid function to work with in nonlinear solver:
        u = ngs.GridFunction(fes)
        u.vec[:] = 0
            
        from .FEMcore import FEMmodel #FEMcore imports this file
        fem = FEMmodel()
        #this is mainly needed for triangleMesh, but also creates the linearized matrices, but ok:
        fem.ImportMeshFromNGsolve(mesh, density=density, 
                                  youngsModulus=youngsModulus, poissonsRatio=poissonsRatio, 
                                  meshOrder=meshOrder)

        #create nodes:
        femNodes = fem.GetNodePositionsAsArray()
        
        #add nodes:
        allNodeList = [] #create node list
        for node in femNodes:
            allNodeList += [mbs.AddNode(eii.NodePoint(referenceCoordinates=node))]
        
        #nRows = fem.NumberOfCoordinates()
        Mcsr = exu.MatrixContainer()
        Mcsr.SetWithSparseMatrix(fem.GetMassMatrix())
        # Kcsr = exu.MatrixContainer()
        # Kcsr.SetWithDenseMatrix(fem.GetStiffnessMatrix())
        
        res = u.vec.CreateVector() #temporary vector
        
        #compute RHS of FEM object
        def UFforce(mbs, t, itemIndex, q, q_t):
            u.vec[:] = _ResortIndicesExudyn2NGvector(np.array(q))
            a.Apply(u.vec, res)
            resNonlin = _ResortIndicesOfNGvector(-res.FV().NumPy())
            return resNonlin

        #jacobian function for FEM object:
        #put some of the following functions into PyMatrixContainer for higher efficiency
        def UFjacobian(mbs, t, itemNumber, q, q_t, fODE2, fODE2_t):
            u.vec[:] = _ResortIndicesExudyn2NGvector(np.array(q))
            a.AssembleLinearization(u.vec)
            Knonlinear = fODE2*csr_matrix( a.mat.CSR())#, copy=True )
            Kexu = _ScipySparseToTriplets(Knonlinear)
            nMK = Knonlinear.shape[0] #get size of mass matrix; assume square matrix!
            _ResortIndicesOfCSRmatrix(Kexu, nMK)
            MCK = exu.MatrixContainer()
            MCK.SetWithSparseMatrix(Kexu, nMK, nMK)
            return MCK
        
        #now add generic body built from FEM model with mass and stiffness matrix (optional damping could be added):
        oGenericODE2 = mbs.AddObject(eii.ObjectGenericODE2(nodeNumbers = allNodeList, 
                                                        massMatrix=Mcsr, 
                                                        forceUserFunction=UFforce,
                                                        jacobianUserFunction=UFjacobian,
                                                        visualization=eii.VObjectGenericODE2(triangleMesh = fem.GetSurfaceTriangles(), color=color)
                                                        ))

        return [oGenericODE2, allNodeList]
