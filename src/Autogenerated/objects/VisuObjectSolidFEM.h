/** ***********************************************************************************************
* @class        VisualizationObjectSolidFEM
* @brief        A mesh of solid finite elements on nodes of type NodePoint - tetrahedra with 4 or 10 nodes (Tet4, Tet10), hexahedra with 8 or 20 nodes (Hex8, Hex20), wedges with 6 or 15 nodes (Wedge6, Wedge15) and pyramids with 5 nodes (Pyramid5), of one type or of several -, total Lagrangian, geometrically nonlinear, of material items; the elements of ObjectSolidTetrahedron and ObjectSolidElement in one object, for large meshes.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-11  22:20:20 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTSOLIDFEM__H
#define VISUALIZATIONOBJECTSOLIDFEM__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectSolidFEM: public VisualizationObjectSuperElement // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used
    MatrixI triangleMesh;                         //!< AUTO: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row of 3, 4, 6 or 8 nodes, as for ObjectGenericODE2; FEMmodel.GetSurfaceFaceNodes gives it
    Matrix faceColors;                            //!< AUTO: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    bool showNodes;                               //!< AUTO: set true, the mesh nodes are drawn, even if the visualization of the node is show=False; node numbers are shown with indicator 'NF'

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectSolidFEM()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
        triangleMesh = MatrixI();
        faceColors = Matrix();
        showNodes = false;
    };

    // AUTO: access functions
    //! AUTO:  Write (Reference) access to:RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used
    void SetColor(const Float4& value) { color = value; }
    //! AUTO:  Read (Reference) access to:RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used
    const Float4& GetColor() const override { return color; }
    //! AUTO:  Read (Reference) access to:RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used
    Float4& GetColor() { return color; }

    //! AUTO:  Write (Reference) access to:the surface of the mesh to draw: a matrix of mesh node numbers, one face per row of 3, 4, 6 or 8 nodes, as for ObjectGenericODE2; FEMmodel.GetSurfaceFaceNodes gives it
    void SetTriangleMesh(const MatrixI& value) { triangleMesh = value; }
    //! AUTO:  Read (Reference) access to:the surface of the mesh to draw: a matrix of mesh node numbers, one face per row of 3, 4, 6 or 8 nodes, as for ObjectGenericODE2; FEMmodel.GetSurfaceFaceNodes gives it
    const MatrixI& GetTriangleMesh() const override { return triangleMesh; }
    //! AUTO:  Read (Reference) access to:the surface of the mesh to draw: a matrix of mesh node numbers, one face per row of 3, 4, 6 or 8 nodes, as for ObjectGenericODE2; FEMmodel.GetSurfaceFaceNodes gives it
    MatrixI& GetTriangleMesh() { return triangleMesh; }

    //! AUTO:  Write (Reference) access to:the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    void SetFaceColors(const Matrix& value) { faceColors = value; }
    //! AUTO:  Read (Reference) access to:the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    const Matrix& GetFaceColors() const override { return faceColors; }
    //! AUTO:  Read (Reference) access to:the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    Matrix& GetFaceColors() { return faceColors; }

    //! AUTO:  Write (Reference) access to:set true, the mesh nodes are drawn, even if the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    void SetShowNodes(const bool& value) { showNodes = value; }
    //! AUTO:  Read (Reference) access to:set true, the mesh nodes are drawn, even if the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    const bool& GetShowNodes() const override { return showNodes; }
    //! AUTO:  Read (Reference) access to:set true, the mesh nodes are drawn, even if the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    bool& GetShowNodes() { return showNodes; }

};



#endif //#ifdef include once...
