/** ***********************************************************************************************
* @class        VisualizationObjectFFRFreducedOrder
* @brief        This object is used to represent modally reduced flexible bodies using the ABRV:FFRF and the ABRV:CMS. It can be used to model real-life mechanical systems imported from finite element codes or Python tools such as NETGEN/NGsolve, see the `FEMmodel` in [](#sec-fem-femmodel---init--). It contains a RigidBodyNode (always node 0) and a NodeGenericODE2 representing the modal coordinates. The object computes the mass matrix and the quadratic velocity vector of the ABRV:FFRF in C++ (`computeFFRFterms = True`); it is created with its nodes and markers by `mbs.CreateFFRFReducedOrderObject`, [](#sec-mainsystemextensions-createffrfreducedorderobject), or by `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder`, [](#sec-fem-objectffrfreducedorderinterface-addobjectffrfreducedorder). The user functions `UFmassFFRFreducedOrder` and `UFforceFFRFreducedOrder` of the FEM module compute the same terms in Python, about ten times slower, [](#sec-fem-objectffrfreducedorderinterface-addobjectffrfreducedorderwithuserfunctions).
*
* @author       Gerstmayr Johannes, Zwölfer Andreas
* @date         2019-07-01 (generated)
* @date         2026-12-10  17:38:36 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTFFRFREDUCEDORDER__H
#define VISUALIZATIONOBJECTFFRFREDUCEDORDER__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

class VisualizationObjectFFRFreducedOrder: public VisualizationObjectSuperElement // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used
    MatrixI triangleMesh;                         //!< AUTO: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame
    Matrix faceColors;                            //!< AUTO: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    bool showNodes;                               //!< AUTO: set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectFFRFreducedOrder()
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

    //! AUTO:  Write (Reference) access to:the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame
    void SetTriangleMesh(const MatrixI& value) { triangleMesh = value; }
    //! AUTO:  Read (Reference) access to:the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame
    const MatrixI& GetTriangleMesh() const override { return triangleMesh; }
    //! AUTO:  Read (Reference) access to:the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame
    MatrixI& GetTriangleMesh() { return triangleMesh; }

    //! AUTO:  Write (Reference) access to:the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    void SetFaceColors(const Matrix& value) { faceColors = value; }
    //! AUTO:  Read (Reference) access to:the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    const Matrix& GetFaceColors() const override { return faceColors; }
    //! AUTO:  Read (Reference) access to:the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    Matrix& GetFaceColors() { return faceColors; }

    //! AUTO:  Write (Reference) access to:set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    void SetShowNodes(const bool& value) { showNodes = value; }
    //! AUTO:  Read (Reference) access to:set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    const bool& GetShowNodes() const override { return showNodes; }
    //! AUTO:  Read (Reference) access to:set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    bool& GetShowNodes() { return showNodes; }

};



#endif //#ifdef include once...
