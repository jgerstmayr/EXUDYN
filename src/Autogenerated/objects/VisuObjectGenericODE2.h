/** ***********************************************************************************************
* @class        VisualizationObjectGenericODE2
* @brief        A system of \f$n\f$ second order ordinary differential equations (ABRV:ODE2), having a mass matrix, damping/gyroscopic matrix, stiffness matrix and generalized forces. It can combine generic nodes, or node points. User functions can be used to compute mass matrix and generalized forces depending on given coordinates. NOTE: all matrices, vectors, etc. must have the same dimensions \f$n\f$ or \f$(n \times n)\f$, or they must be empty \f$(0 \times 0)\f$, except for the mass matrix which always needs to have dimensions \f$(n \times n)\f$.
*
* @author       Gerstmayr Johannes
* @date         2019-07-01 (generated)
* @date         2026-12-10  17:38:36 (last modified)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#ifndef VISUALIZATIONOBJECTGENERICODE2__H
#define VISUALIZATIONOBJECTGENERICODE2__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "System/ItemIndices.h"

#include <functional> //! AUTO: needed for std::function
#include "Pymodules/PythonUserFunctions.h" //! AUTO: needed for user functions, without pybind11
namespace py = pybind11;            //! AUTO: "py" used throughout in code
class VisualizationObjectGenericODE2: public VisualizationObjectSuperElement // AUTO:
{
protected: // AUTO:
    Float4 color;                                 //!< AUTO: RGBA color for object; 4th value is alpha-transparency; R=-1.f means, that default color is used
    MatrixI triangleMesh;                         //!< AUTO: the surface of the mesh to draw: a matrix of mesh node numbers, one face per row - the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, ... -, 3 for a flat triangle, 4 for a quadrilateral, 6 for a 6-node triangle and 8 for an 8-node quadrilateral, both drawn curved; a row of fewer nodes than the matrix has columns ends with -1, e.g. the faces of a mesh of tetrahedra and hexahedra in 8 columns; a quadrilateral is drawn as two triangles whose common edge is not drawn as an edge; FEMmodel.GetSurfaceFaceNodes gives it for a mesh; contour plot colors are computed in the local frame
    Matrix faceColors;                            //!< AUTO: the colors of the faces of triangleMesh, one RGBA row per row of triangleMesh, e.g. a color per material of the mesh (FEMmodel.GetSurfaceFaceColors); empty: all faces in color; a contour plot replaces them
    bool showNodes;                               //!< AUTO: set true, nodes are drawn uniquely via the mesh, eventually using the floating reference frame, even in the visualization of the node is show=False; node numbers are shown with indicator 'NF'
    PythonUserFunctionBase< std::function<py::object(const MainSystem&,Index)> > graphicsDataUserFunction;//!< AUTO: A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics data is draw in global coordinates; it can be used to implement user element visualization, e.g., beam elements or simple mechanical systems; note that this user function may significantly slow down visualization

public: // AUTO:
    //! AUTO: default constructor with parameter initialization
    VisualizationObjectGenericODE2()
    {
        show = true;
        color = Float4({-1.f,-1.f,-1.f,-1.f});
        triangleMesh = MatrixI();
        faceColors = Matrix();
        showNodes = false;
        graphicsDataUserFunction = 0;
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

    //! AUTO:  user function which is called to update specific object graphics computed in Python functions; this is rather slow, but useful for user elements
    virtual void CallUserFunction(const VisualizationSettings& visualizationSettings, VisualizationSystem* vSystem, const MainSystem& mainSystem, Index itemNumber) override;

    //! AUTO:  return true, if object has a user function to be called during redraw
    virtual bool HasUserFunction() const override
    {
        return graphicsDataUserFunction!=0;
    }

    //! AUTO:  Write (Reference) access to:A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics data is draw in global coordinates; it can be used to implement user element visualization, e.g., beam elements or simple mechanical systems; note that this user function may significantly slow down visualization
    void SetGraphicsDataUserFunction(const PythonUserFunctionBase< std::function<py::object(const MainSystem&,Index)> >& value) { graphicsDataUserFunction = value; }
    //! AUTO:  Read (Reference) access to:A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics data is draw in global coordinates; it can be used to implement user element visualization, e.g., beam elements or simple mechanical systems; note that this user function may significantly slow down visualization
    const PythonUserFunctionBase< std::function<py::object(const MainSystem&,Index)> >& GetGraphicsDataUserFunction() const { return graphicsDataUserFunction; }
    //! AUTO:  Read (Reference) access to:A Python function which returns a bodyGraphicsData object, which is a list of graphics data in a dictionary computed by the user function; the graphics data is draw in global coordinates; it can be used to implement user element visualization, e.g., beam elements or simple mechanical systems; note that this user function may significantly slow down visualization
    PythonUserFunctionBase< std::function<py::object(const MainSystem&,Index)> >& GetGraphicsDataUserFunction() { return graphicsDataUserFunction; }

};



#endif //#ifdef include once...
