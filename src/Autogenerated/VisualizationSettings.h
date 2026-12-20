/** ***********************************************************************************************
* @class        VSettingsIconBar
* @brief        The icon bar at the right border of the render window, for all views; whether a view shows it is window.showIconBar of the view, view0.window.showIconBar to view3.window.showIconBar.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/

#ifndef VISUALIZATIONSETTINGS__H
#define VISUALIZATIONSETTINGS__H

#include <ostream>

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Main/OutputVariable.h"
#include "Linalg/BasicLinalg.h"

class VisualizationSettings; //! AUTO: forward declaration for backlink

class VSettingsIconBar // AUTO: 
{
public: // AUTO: 
  float foldDistance;                             //!< AUTO: must be >= 0; distance from the right border of the render window in pixels, at the display scaling, at which the icon bar folds in
  float scaling;                                  //!< AUTO: must be > 0; size of the icons relative to 54 pixels at the display scaling (monitor scaling times general.displayScaleFactor); the icons are made smaller where the window is not high enough for all of them
  bool showInImages;                              //!< AUTO: True: the icon bar, as far as it is shown, is in the saved images of the window and in the images of RedrawAndGetImage() with the window; False: it is only on the screen
  Index startTime;                                //!< AUTO: must be >= 0; time in milliseconds the icon bar is shown when the render window opens, so that it is seen where it is; 0: it folds in only at the mouse
  Index timeout;                                  //!< AUTO: must be >= 0; time in milliseconds the icon bar stays after the mouse left it, before it folds out

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsIconBar()
  {
    backlink=nullptr;
    foldDistance = 20.f;
    scaling = 0.7f;
    showInImages = false;
    startTime = 5000;
    timeout = 300;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsIconBar" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "foldDistance = " << foldDistance << "\n";
    os << indent << "scaling = " << scaling << "\n";
    os << indent << "showInImages = " << showInImages << "\n";
    os << indent << "startTime = " << startTime << "\n";
    os << indent << "timeout = " << timeout << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsIconBar& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsGeneral
* @brief        General settings for visualization that influence all windows, default values, autofit, multithreading, etc.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsGeneral // AUTO: 
{
public: // AUTO: 
  VSettingsIconBar iconBar;                       //!< AUTO: settings of the icon bar of the render window
  bool autoFitScene;                              //!< AUTO: automatically fit scene within startup after SC.renderer.Start()
  Index axesTiling;                               //!< AUTO: must be > 0; global number of segments for drawing cylinders for axes and cones for arrows (reduce this number, e.g. to 4, if many axes are drawn)
  Float4 backgroundColor;                         //!< AUTO: red, green, blue and alpha values for background color of render window (white=[1,1,1,1]; black = [0,0,0,1])
  Float4 backgroundColorBottom;                   //!< AUTO: red, green, blue and alpha values for bottom background color in case that useGradientBackground = True
  float boundingBoxZoomAllFactor;                 //!< AUTO: must be > 0; factor on boundingBox for zoom all (without minimum offset)
  float boundingBoxZoomAllOffset;                 //!< AUTO: must be >= 0; minimum offset to bounding box of scene in window - width or height, whatever is smaller, a length; usually boundingBoxZoomAllFactor decides; adjust for very small scenes, see [](#sec-renderer-modelsize); may be negative
  Index circleTiling;                             //!< AUTO: must be > 0; global number of segments for circles; if smaller than 2, 2 segments are used (flat); the circles of the 2D cable contacts (ObjectContactCircleCable2D, ObjectContactFrictionCircleCable2D), large compared to the cable, take 4 times as many
  float coordinateSystemSize;                     //!< AUTO: must be > 0; size of coordinate system relative to font size
  Index cylinderTiling;                           //!< AUTO: must be > 0; global number of segments for cylinders; if smaller than 2, 2 segments are used (flat); also around the rope of a reeving system and the wire of a spring drawn as a tube; the disc of ObjectJointRollingDisc and ObjectConnectorRollingDiscPenalty, large compared to the joint, takes 4 times as many; space curves use connectors.curveTiling
  float displayScaleFactor;                       //!< AUTO: must be > 0; factor on the texts of the render window, multiplied with the display scaling of the system (monitor scaling, e.g. 150 percent on Windows, fractional scaling on Linux), which GLFW reads (glfwGetWindowContentScale; on Linux from GLFW 3.3.6 on) and follows when it changes; acts while the renderer runs; the dialogs are scaled with dialogs.fontScaling
  float graphicsUpdateInterval;                   //!< AUTO: must be >= 0; interval of graphics update during simulation in seconds; 0.1 = 10 frames per second; low numbers might slow down computation speed
  bool limitWindowToScreenSize;                   //!< AUTO: True: size for render window of respective view is limited to screen size; False: larger window sizes (e.g. for rendering) allowed according to renderWindowSize
  float minSceneSize;                             //!< AUTO: must be > 0; minimum scene size for initial scene size and for autoFitScene: a scene of points (drawn in pixels) and texts has no size; reduce it for models smaller than it, see [](#sec-renderer-modelsize); SET GREATER THAN ZERO
  float pointSize;                                //!< AUTO: must be > 0; global point size (absolute)
  Real reallyQuitTimeLimit;                       //!< AUTO: must be >= 0; number of seconds after the start of the renderer from which Q, ESCAPE or the close button of the window ask a security question before stopping a running simulation (not when no simulation runs); set to 0 in order to always get asked; set to 1e10 to (nearly) never get asked
  Index rendererPrecision;                        //!< AUTO: must be > 0; precision of general floating point numbers shown in render window: total number of digits used  (max. 16)
  Index rendererStartupTimeout;                   //!< AUTO: must be > 0; OpenGL render windows startup timeout in ms (change might be necessary if CPU is very slow)
  std::string renderWindowString;                 //!< AUTO: string shown in render window (use this, e.g., for debugging, etc.; written below EXUDYN, similar to information in simulationSettings.solution.file)
  Index showHelpOnStartup;                        //!< AUTO: must be >= 0; seconds to show help message on startup (0=deactivate)
  bool showSolutionInformation;                   //!< AUTO: true = show solution information (from simulationSettings.solution)
  bool showSolverInformation;                     //!< AUTO: true = solver name and further information shown in render window
  bool showSolverTime;                            //!< AUTO: true = solver current time shown in render window
  Index sphereTiling;                             //!< AUTO: must be > 0; global number of segments of a half circle for the spheres of connectors and joints and for graphics.Sphere and graphics.Spheres with nTiles=-1 (the default); used as power of 2 (rounded down), as the spheres are drawn from display lists; if smaller than 2, 2 segments are used
  bool textAlwaysInFront;                         //!< AUTO: if true, text for item numbers and other item-related text is drawn in front; this may be unwanted in case that you only with to see numbers of objects in front; currently does not work with perspective
  Float4 textColor;                               //!< AUTO: general text color (default); used for system texts in render window
  bool textHasBackground;                         //!< AUTO: if true, text for item numbers and other item-related text have a background (depending on text color), allowing for better visibility if many numbers are shown; the text itself is black; therefore, dark background colors are ignored and shown as white
  float textOffsetFactor;                         //!< AUTO: must be >= 0; This is an additional out of plane offset for item texts (node number, etc.); the factor is relative to the maximum scene size and is only used, if textAlwaysInFront=False; this factor allows to draw text, e.g., in front of nodes
  bool threadSafeGraphicsUpdate;                  //!< AUTO: true = updating of visualization is threadsafe, but slower for complicated models; deactivate this to speed up computation, but activate for generation of animations; may be improved in future by adding a safe visualizationUpdate state
  bool useGradientBackground;                     //!< AUTO: true = use vertical gradient for background; 
  bool useMultiThreadedRendering;                 //!< AUTO: true = rendering is done in separate thread; false = no separate thread, which may be more stable but has lagging interaction for large models (do not interact with models during simulation); you MUST set this parameter BEFORE call to SC.renderer.Start(); MAC OS: uses always false, because MAC OS does not support multi threaded GLFW
  bool zoomAllUseBoundingBox;                     //!< AUTO: if true, use exact scene bounding box (but not including texts) for zoom; in a model-centric perspective view the zoom and the center fit every point of the scene with its depth, the parts nearer to the eye appearing larger

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsGeneral()
  {
    backlink=nullptr;
    autoFitScene = true;
    axesTiling = 12;
    backgroundColor = Float4({1.0f,1.0f,1.0f,1.0f});
    backgroundColorBottom = Float4({0.8f,0.8f,1.0f,1.0f});
    boundingBoxZoomAllFactor = 1.2f;
    boundingBoxZoomAllOffset = 0.001f;
    circleTiling = 16;
    coordinateSystemSize = 5.f;
    cylinderTiling = 16;
    displayScaleFactor = 1.f;
    graphicsUpdateInterval = 0.1f;
    limitWindowToScreenSize = true;
    minSceneSize = 0.01f;
    pointSize = 0.01f;
    reallyQuitTimeLimit = 900;
    rendererPrecision = 4;
    rendererStartupTimeout = 2500;
    showHelpOnStartup = 5;
    showSolutionInformation = true;
    showSolverInformation = true;
    showSolverTime = true;
    sphereTiling = 16;
    textAlwaysInFront = true;
    textColor = Float4({0.f,0.f,0.f,1.0f});
    textHasBackground = false;
    textOffsetFactor = 0.005f;
    threadSafeGraphicsUpdate = true;
    useGradientBackground = false;
    useMultiThreadedRendering = true;
    zoomAllUseBoundingBox = true;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    iconBar.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.drawCoordinateSystem
  void PySetDrawCoordinateSystem(const Index& drawCoordinateSystemInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.drawCoordinateSystem
  Index PyGetDrawCoordinateSystem() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.drawWorldBasis
  void PySetDrawWorldBasis(const bool& drawWorldBasisInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.drawWorldBasis
  bool PyGetDrawWorldBasis() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.iconBar.showInImages
  void PySetIconBarAndControlsInImages(const bool& showInImagesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.iconBar.showInImages
  bool PyGetIconBarAndControlsInImages() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.iconBar.foldDistance
  void PySetIconBarFoldDistance(const float& foldDistanceInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.iconBar.foldDistance
  float PyGetIconBarFoldDistance() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.iconBar.scaling
  void PySetIconBarScaling(const float& scalingInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.iconBar.scaling
  float PyGetIconBarScaling() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.iconBar.startTime
  void PySetIconBarStartTime(const Index& startTimeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.iconBar.startTime
  Index PyGetIconBarStartTime() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.iconBar.timeout
  void PySetIconBarTimeout(const Index& timeoutInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.iconBar.timeout
  Index PyGetIconBarTimeout() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use displayScaleFactor
  void PySetLinuxDisplayScaleFactor(const float& displayScaleFactorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use displayScaleFactor
  float PyGetLinuxDisplayScaleFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.showComputationInfo
  void PySetShowComputationInfo(const bool& showComputationInfoInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.showComputationInfo
  bool PyGetShowComputationInfo() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.globalFontSize
  void PySetTextSize(const float& globalFontSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.globalFontSize
  float PyGetTextSize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummyBool
  void PySetUseBitmapText(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummyBool
  bool PyGetUseBitmapText() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummyBool
  void PySetUseWindowsDisplayScaleFactor(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummyBool
  bool PyGetUseWindowsDisplayScaleFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.worldBasisSize
  void PySetWorldBasisSize(const float& worldBasisSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.worldBasisSize
  float PyGetWorldBasisSize() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsGeneral" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "autoFitScene = " << autoFitScene << "\n";
    os << indent << "axesTiling = " << axesTiling << "\n";
    os << indent << "backgroundColor = " << backgroundColor << "\n";
    os << indent << "backgroundColorBottom = " << backgroundColorBottom << "\n";
    os << indent << "boundingBoxZoomAllFactor = " << boundingBoxZoomAllFactor << "\n";
    os << indent << "boundingBoxZoomAllOffset = " << boundingBoxZoomAllOffset << "\n";
    os << indent << "circleTiling = " << circleTiling << "\n";
    os << indent << "coordinateSystemSize = " << coordinateSystemSize << "\n";
    os << indent << "cylinderTiling = " << cylinderTiling << "\n";
    os << indent << "displayScaleFactor = " << displayScaleFactor << "\n";
    os << indent << "graphicsUpdateInterval = " << graphicsUpdateInterval << "\n";
    os << indent << "limitWindowToScreenSize = " << limitWindowToScreenSize << "\n";
    os << indent << "minSceneSize = " << minSceneSize << "\n";
    os << indent << "pointSize = " << pointSize << "\n";
    os << indent << "reallyQuitTimeLimit = " << reallyQuitTimeLimit << "\n";
    os << indent << "rendererPrecision = " << rendererPrecision << "\n";
    os << indent << "rendererStartupTimeout = " << rendererStartupTimeout << "\n";
    os << indent << "renderWindowString = " << renderWindowString << "\n";
    os << indent << "showHelpOnStartup = " << showHelpOnStartup << "\n";
    os << indent << "showSolutionInformation = " << showSolutionInformation << "\n";
    os << indent << "showSolverInformation = " << showSolverInformation << "\n";
    os << indent << "showSolverTime = " << showSolverTime << "\n";
    os << indent << "sphereTiling = " << sphereTiling << "\n";
    os << indent << "textAlwaysInFront = " << textAlwaysInFront << "\n";
    os << indent << "textColor = " << textColor << "\n";
    os << indent << "textHasBackground = " << textHasBackground << "\n";
    os << indent << "textOffsetFactor = " << textOffsetFactor << "\n";
    os << indent << "threadSafeGraphicsUpdate = " << threadSafeGraphicsUpdate << "\n";
    os << indent << "useGradientBackground = " << useGradientBackground << "\n";
    os << indent << "useMultiThreadedRendering = " << useMultiThreadedRendering << "\n";
    os << indent << "zoomAllUseBoundingBox = " << zoomAllUseBoundingBox << "\n";
    os << indent << "iconBar:\n";
    (iconBar).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsGeneral& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsContourAdvanced
* @brief        Advanced settings for contour plots.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsContourAdvanced // AUTO: 
{
public: // AUTO: 
  Index colorBarPrecision;                        //!< AUTO: must be > 0; precision of floating point values shown in color bar; total number of digits used (max. 16)
  Index colorBarTiling;                           //!< AUTO: must be > 0; number of tiles (segements) shown in the colorbar for the contour plot
  Float4 contourColor0;                           //!< AUTO: RGBA color for relative value 0 used for contour plot; alpha is ignored
  Float4 contourColor1;                           //!< AUTO: RGBA color for relative value 0.25 used for contour plot; alpha is ignored
  Float4 contourColor2;                           //!< AUTO: RGBA color for relative value 0.5 used for contour plot; alpha is ignored
  Float4 contourColor3;                           //!< AUTO: RGBA color for relative value 0.75 used for contour plot; alpha is ignored
  Float4 contourColor4;                           //!< AUTO: RGBA color for relative value 1 used for contour plot; alpha is ignored
  Float4 contourColorMax;                         //!< AUTO: RGBA color if relative value in contour plot is larger than 1 (if automaticRange=False); alpha is ignored
  Float4 contourColorMin;                         //!< AUTO: RGBA color if relative value in contour plot is smaller than 0 (if automaticRange=False); alpha is ignored
  float minimumRelativeRange;                     //!< AUTO: must be >= 0; with automaticRange, a range (max-min) smaller than minimumRelativeRange times the larger of |min| and |max| is widened symmetrically to that size, which avoids color artifacts of a nearly constant field; not applied if that magnitude is below minimumRelativeRange squared; 0 switches it off
  bool showColorBar;                              //!< AUTO: show the colour bar with minimum and maximum values for the contour plot

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsContourAdvanced()
  {
    backlink=nullptr;
    colorBarPrecision = 4;
    colorBarTiling = 12;
    contourColor0 = Float4({0.1f,0.1f,0.9f,1.f});
    contourColor1 = Float4({0.1f,0.9f,0.9f,1.f});
    contourColor2 = Float4({0.1f,0.9f,0.1f,1.f});
    contourColor3 = Float4({0.9f,0.9f,0.1f,1.f});
    contourColor4 = Float4({0.9f,0.1f,0.1f,1.f});
    contourColorMax = Float4({0.9f,0.9f,0.9f,1.f});
    contourColorMin = Float4({0.1f,0.1f,0.1f,1.f});
    minimumRelativeRange = 0.0001f;
    showColorBar = true;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsContourAdvanced" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "colorBarPrecision = " << colorBarPrecision << "\n";
    os << indent << "colorBarTiling = " << colorBarTiling << "\n";
    os << indent << "contourColor0 = " << contourColor0 << "\n";
    os << indent << "contourColor1 = " << contourColor1 << "\n";
    os << indent << "contourColor2 = " << contourColor2 << "\n";
    os << indent << "contourColor3 = " << contourColor3 << "\n";
    os << indent << "contourColor4 = " << contourColor4 << "\n";
    os << indent << "contourColorMax = " << contourColorMax << "\n";
    os << indent << "contourColorMin = " << contourColorMin << "\n";
    os << indent << "minimumRelativeRange = " << minimumRelativeRange << "\n";
    os << indent << "showColorBar = " << showColorBar << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsContourAdvanced& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsContour
* @brief        Settings for contour plots; use these options to visualize field data, such as displacements, stresses, strains, etc. for bodies, nodes and finite elements. The value is computed at the vertices of the drawn triangles and lines and normalized to the range; between the vertices the raytracer interpolates the value and takes its color from the color bar (contourColor0 to contourColor4), while OpenGL interpolates the colors of the vertices, which differs from the color bar where the value of a triangle spans more than a quarter of the range.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsContour // AUTO: 
{
public: // AUTO: 
  VSettingsContourAdvanced advanced;              //!< AUTO: advanced settings for contour
  float alphaTransparency;                        //!< AUTO: default value for contour alpha transparency (RGB color computed from contour value)
  bool automaticRange;                            //!< AUTO: if true, the contour plot value range is chosen automatically to the maximum range
  float maxValue;                                 //!< AUTO: maximum value for contour plot; set manually, if automaticRange == False
  float minValue;                                 //!< AUTO: minimum value for contour plot; set manually, if automaticRange == False
  bool nodesColored;                              //!< AUTO: if true, the contour color is also applied to nodes (except mesh nodes), otherwise node drawing is not influenced by contour settings
  OutputVariableType outputVariable;              //!< AUTO: selected contour plot output variable type; select OutputVariableType._None to deactivate contour plotting.
  Index outputVariableComponent;                  //!< AUTO: select the component of the chosen output variable; e.g., for displacements, 3 components are available: 0 == x, 1 == y, 2 == z component; for stresses, 6 components are available, see OutputVariableType description; to draw the norm of a outputVariable, set component to -1; if a certain component is not available by certain objects or nodes, no value is drawn (using default color)
  bool reduceRange;                               //!< AUTO: if true, the contour plot value range is also reduced; better for static computation; in dynamic computation set this option to false, it can reduce visualization artifacts; you should also set minVal to max(float) and maxVal to min(float)
  bool rigidBodiesColored;                        //!< AUTO: if true, the contour color is also applied to triangular faces of rigid bodies and mass points, otherwise the rigid body drawing are not influenced by contour settings; for general rigid bodies (except for ObjectGround), Position, Displacement, DisplacementLocal(=0), Velocity, VelocityLocal, AngularVelocity, and AngularVelocityLocal are available; may slow down visualization!

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsContour()
  {
    backlink=nullptr;
    alphaTransparency = 1;
    automaticRange = true;
    maxValue = 1;
    minValue = 0;
    nodesColored = true;
    outputVariable = OutputVariableType::_None;
    outputVariableComponent = 0;
    reduceRange = true;
    rigidBodiesColored = true;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    advanced.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contour.advanced.colorBarPrecision
  void PySetColorBarPrecision(const Index& colorBarPrecisionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contour.advanced.colorBarPrecision
  Index PyGetColorBarPrecision() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contour.advanced.colorBarTiling
  void PySetColorBarTiling(const Index& colorBarTilingInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contour.advanced.colorBarTiling
  Index PyGetColorBarTiling() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contour.advanced.showColorBar
  void PySetShowColorBar(const bool& showColorBarInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contour.advanced.showColorBar
  bool PyGetShowColorBar() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsContour" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "alphaTransparency = " << alphaTransparency << "\n";
    os << indent << "automaticRange = " << automaticRange << "\n";
    os << indent << "maxValue = " << maxValue << "\n";
    os << indent << "minValue = " << minValue << "\n";
    os << indent << "nodesColored = " << nodesColored << "\n";
    os << indent << "outputVariable = " << GetOutputVariableTypeString(outputVariable) << "\n";
    os << indent << "outputVariableComponent = " << outputVariableComponent << "\n";
    os << indent << "reduceRange = " << reduceRange << "\n";
    os << indent << "rigidBodiesColored = " << rigidBodiesColored << "\n";
    os << indent << "advanced:\n";
    (advanced).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsContour& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsNodes
* @brief        Visualization settings for nodes.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsNodes // AUTO: 
{
public: // AUTO: 
  float basisSize;                                //!< AUTO: size of basis for nodes
  Float4 defaultColor;                            //!< AUTO: default RGBA color for nodes; 4th value is alpha-transparency
  float defaultSize;                              //!< AUTO: global node size; if -1.f, node size is relative to openGL.initialMaxSceneSize
  bool drawSimplified;                            //!< AUTO: simplified/faster drawing of nodes, as drawSimplified of connectors, markers, loads and sensors; uses general.pointSize as drawing size; the basis of a node is drawn with lines
  bool show;                                      //!< AUTO: flag to decide, whether the nodes are shown
  bool showBasis;                                 //!< AUTO: show the frame (three axes) of the nodes with an orientation: rigid body nodes, and the nodes with slopes that span a frame
  bool showNodalSlopes;                           //!< AUTO: draw the slope vectors of the nodes with slopes (ANCF elements), in the colors of their axes, of length basisSize times their length; as lines with drawSimplified
  bool showNumbers;                               //!< AUTO: flag to decide, whether the node number is shown
  Index tiling;                                   //!< AUTO: must be > 0; tiling for node if drawn as sphere; used to lower the amount of triangles to draw each node; if drawn as circle, this value is multiplied with 4

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsNodes()
  {
    backlink=nullptr;
    basisSize = 0.2f;
    defaultColor = Float4({0.2f,0.2f,1.f,1.f});
    defaultSize = -1.f;
    drawSimplified = true;
    show = true;
    showBasis = false;
    showNodalSlopes = false;
    showNumbers = false;
    tiling = 4;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use drawSimplified
  void PySetDrawNodesAsPoint(const bool& drawSimplifiedInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use drawSimplified
  bool PyGetDrawNodesAsPoint() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsNodes" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "basisSize = " << basisSize << "\n";
    os << indent << "defaultColor = " << defaultColor << "\n";
    os << indent << "defaultSize = " << defaultSize << "\n";
    os << indent << "drawSimplified = " << drawSimplified << "\n";
    os << indent << "show = " << show << "\n";
    os << indent << "showBasis = " << showBasis << "\n";
    os << indent << "showNodalSlopes = " << showNodalSlopes << "\n";
    os << indent << "showNumbers = " << showNumbers << "\n";
    os << indent << "tiling = " << tiling << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsNodes& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsBeams
* @brief        Visualization settings for beam finite elements.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsBeams // AUTO: 
{
public: // AUTO: 
  Index axialTiling;                              //!< AUTO: must be > 0; number of segments to discretise the beams axis
  bool crossSectionFilled;                        //!< AUTO: if implemented for element, cross section is drawn as solid (filled) instead of wire-frame; NOTE: some quantities may not be interpolated correctly over cross section in visualization; equivalent to drawSolid of shells
  Index crossSectionTiling;                       //!< AUTO: must be > 0; number of quads drawn over height of beam, if drawn as flat objects; leads to higher accuracy of components drawn over beam height or with, but also to larger CPU costs for drawing
  bool drawVertical;                              //!< AUTO: draw contour plot outputVariables 'vertical' along beam height; contour.outputVariable must be set accordingly
  Float4 drawVerticalColor;                       //!< AUTO: color for outputVariable to be drawn along cross section (vertically)
  float drawVerticalFactor;                       //!< AUTO: must be >= 0; factor for outputVariable to be drawn along cross section (vertically)
  bool drawVerticalLines;                         //!< AUTO: draw additional vertical lines for better visibility
  float drawVerticalOffset;                       //!< AUTO: offset for vertical drawn lines; offset is added before multiplication with drawVerticalFactor
  bool drawVerticalValues;                        //!< AUTO: show values at vertical lines; note that these numbers are interpolated values and may be different from values evaluated directly at this point!
  bool reducedAxialInterploation;                 //!< AUTO: if True, the interpolation along the beam axis may be lower than the beam element order; this may, however, show more consistent values than a full interpolation, e.g. for strains or forces

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsBeams()
  {
    backlink=nullptr;
    axialTiling = 8;
    crossSectionFilled = true;
    crossSectionTiling = 4;
    drawVertical = false;
    drawVerticalColor = Float4({0.2f,0.2f,0.2f,1.f});
    drawVerticalFactor = 1.f;
    drawVerticalLines = true;
    drawVerticalOffset = 0.f;
    drawVerticalValues = false;
    reducedAxialInterploation = true;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsBeams" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "axialTiling = " << axialTiling << "\n";
    os << indent << "crossSectionFilled = " << crossSectionFilled << "\n";
    os << indent << "crossSectionTiling = " << crossSectionTiling << "\n";
    os << indent << "drawVertical = " << drawVertical << "\n";
    os << indent << "drawVerticalColor = " << drawVerticalColor << "\n";
    os << indent << "drawVerticalFactor = " << drawVerticalFactor << "\n";
    os << indent << "drawVerticalLines = " << drawVerticalLines << "\n";
    os << indent << "drawVerticalOffset = " << drawVerticalOffset << "\n";
    os << indent << "drawVerticalValues = " << drawVerticalValues << "\n";
    os << indent << "reducedAxialInterploation = " << reducedAxialInterploation << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsBeams& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsShells
* @brief        Visualization settings for plate/shell finite elements.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsShells // AUTO: 
{
public: // AUTO: 
  float contourZeta;                              //!< AUTO: thickness coordinate in [-1,1] at which the contour is evaluated: the top surface (and the mid surface without drawSolid) at +|contourZeta|, the bottom surface at -|contourZeta|; 0 is the mid surface, 1 the outer fibre
  bool drawNormal;                                //!< AUTO: if True, the contour value is drawn along the normal of the mid surface, n = r_x x r_y normalized, as lines: an envelope through the points p + drawNormalFactor * value * n, positive values on the side of the normal; contour.outputVariable must be set
  Float4 drawNormalColor;                         //!< AUTO: color of the lines drawn with drawNormal
  float drawNormalFactor;                         //!< AUTO: must be >= 0; factor of the contour value drawn along the normal with drawNormal
  bool drawNormalLines;                           //!< AUTO: with drawNormal, also draw the lines from the mid surface to the envelope
  bool drawSolid;                                 //!< AUTO: if true: to draw plates/shells as 3D objects; false: only the element surface is drawn; equivalent to crossSectionFilled in beams
  Index inPlaneTiling;                            //!< AUTO: must be > 0; number of segments along each local direction of an element, which is drawn as inPlaneTiling x inPlaneTiling quads (at least 2), for its shape and for the points at which the contour is evaluated
  bool reducedInterpolation;                      //!< AUTO: if True, the contour of the strain-type outputs StrainLocal, StressLocal, CurvatureLocal, ForceLocal and TorqueLocal is interpolated bilinearly from the values at the four corners of each element, as beams.reducedAxialInterploation does along a beam; if False, it is evaluated at each point of the drawing
  float thicknessFactor;                          //!< AUTO: must be > 0; a factor multiplied with the thickness of shells/plates only for visualization (e.g. to make some effects more visible)

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsShells()
  {
    backlink=nullptr;
    contourZeta = 1.f;
    drawNormal = false;
    drawNormalColor = Float4({0.2f,0.2f,0.2f,1.f});
    drawNormalFactor = 1.f;
    drawNormalLines = true;
    drawSolid = true;
    inPlaneTiling = 4;
    reducedInterpolation = true;
    thicknessFactor = 1.f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsShells" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "contourZeta = " << contourZeta << "\n";
    os << indent << "drawNormal = " << drawNormal << "\n";
    os << indent << "drawNormalColor = " << drawNormalColor << "\n";
    os << indent << "drawNormalFactor = " << drawNormalFactor << "\n";
    os << indent << "drawNormalLines = " << drawNormalLines << "\n";
    os << indent << "drawSolid = " << drawSolid << "\n";
    os << indent << "inPlaneTiling = " << inPlaneTiling << "\n";
    os << indent << "reducedInterpolation = " << reducedInterpolation << "\n";
    os << indent << "thicknessFactor = " << thicknessFactor << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsShells& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsKinematicTree
* @brief        Visualization settings for kinematic trees.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsKinematicTree // AUTO: 
{
public: // AUTO: 
  float frameSize;                                //!< AUTO: size of COM and joint frames
  bool showCOMframes;                             //!< AUTO: if True, a frame is attached to every center of mass
  bool showFramesNumbers;                         //!< AUTO: if True, numbers are drawn for joint frames (O[i]J[j]) and COM frames (O[i]COM[j]) for object [i] and local joint [j]
  bool showJointFrames;                           //!< AUTO: if True, a frame is attached to the origin of every joint frame

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsKinematicTree()
  {
    backlink=nullptr;
    frameSize = 0.2f;
    showCOMframes = false;
    showFramesNumbers = false;
    showJointFrames = true;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsKinematicTree" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "frameSize = " << frameSize << "\n";
    os << indent << "showCOMframes = " << showCOMframes << "\n";
    os << indent << "showFramesNumbers = " << showFramesNumbers << "\n";
    os << indent << "showJointFrames = " << showJointFrames << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsKinematicTree& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsBodies
* @brief        Visualization settings for bodies.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsBodies // AUTO: 
{
public: // AUTO: 
  VSettingsBeams beams;                           //!< AUTO: visualization settings for beams (e.g. ANCFCable or other beam elements)
  VSettingsKinematicTree kinematicTree;           //!< AUTO: visualization settings for kinematic tree
  VSettingsShells shells;                         //!< AUTO: visualization settings for plates and shells
  Float4 defaultColor;                            //!< AUTO: default RGBA color for bodies; 4th value is alpha-transparency
  Float3 defaultSize;                             //!< AUTO: global body size of xyz-cube
  float deformationScaleFactor;                   //!< AUTO: global deformation scale factor for the drawing of superelements (FFRF, FFRFreducedOrder, GenericODE2 with a mesh, SolidFEM): their mesh nodes and the markers on them are drawn with the local deformation scaled by it; and of the beams (the ANCF cables, ObjectANCFBeam, the geometrically exact beams): their axis is drawn at the reference position plus the scaled displacement, the cross sections with their current rotation; and of ObjectANCFThinPlate: the mid surface and the slopes of the scaled displacements, the thickness along the normal of these slopes; and of the single solid elements (ObjectSolidTetrahedron, ObjectSolidElement): their faces through the nodes at the scaled displacements; contour colors show the unscaled values - for structures that do not move as a whole; markers, connectors and bodies attached to a beam are drawn at their true positions
  bool show;                                      //!< AUTO: flag to decide, whether the bodies are shown
  bool showNumbers;                               //!< AUTO: flag to decide, whether the body(=object) number is shown

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsBodies()
  {
    backlink=nullptr;
    defaultColor = Float4({0.3f,0.3f,1.f,1.f});
    defaultSize = Float3({1.f,1.f,1.f});
    deformationScaleFactor = 1;
    show = true;
    showNumbers = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    beams.Init(backlinkInit);
    kinematicTree.Init(backlinkInit);
    shells.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsBodies" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "defaultColor = " << defaultColor << "\n";
    os << indent << "defaultSize = " << defaultSize << "\n";
    os << indent << "deformationScaleFactor = " << deformationScaleFactor << "\n";
    os << indent << "show = " << show << "\n";
    os << indent << "showNumbers = " << showNumbers << "\n";
    os << indent << "beams:\n";
    (beams).PrintMembers(os, indent + "  ");
    os << indent << "kinematicTree:\n";
    (kinematicTree).PrintMembers(os, indent + "  ");
    os << indent << "shells:\n";
    (shells).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsBodies& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsJournalBearings
* @brief        Visualization settings for journal bearings (ObjectJournalBearing), drawn with the bearing in the frame of the bearing from the state of the visualization: the clearance magnified, the oil film and the pressure. The pressure is colored by the color bar of contour (its colors) in the range of contour: with contour.automaticRange from the smallest pressure (at most 0) to the largest, per frame and bearing (contour.reduceRange is not used), else from contour.minValue to contour.maxValue, which makes the colors of several bearings comparable; the color bar shows this range if contour.outputVariable is _None, for several bearings the range of all.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsJournalBearings // AUTO: 
{
public: // AUTO: 
  float alphaTransparency;                        //!< AUTO: must be >= 0; the opacity (alpha) of the film, its cavitated white region included, and of the pressure hill, from 0 (invisible) to 1 (opaque); it replaces contour.alphaTransparency for the bearings
  float basisSize;                                //!< AUTO: the length of the axes of showBasisJournal and showBasisBearing, drawn as the bases of the nodes: lines with nodes.drawSimplified, else arrows
  float gapMagnification;                         //!< AUTO: must be > 0; the factor \f$k\f$ by which the clearance \f$c\f$ and the eccentricity are drawn: the journal at the center of the bearing plus \f$k\f$ times the eccentricity, with the radius \f$R_B - k c\f$; \f$k\f$ is at least 1 and limited so that this radius is at least \f$0.3 R_B\f$; the body graphics of the journal stay where they are, the user switches them off
  float pressureScale;                            //!< AUTO: must be >= 0; the height \f$s\f$ of the pressure hill per pressure; 0: automatic, the largest pressure drawn as \f$0.5 R_B\f$ [SI:m/Pa]
  Index2 pressureTiling;                          //!< AUTO: the number of facets of the film and the pressure hill over the circumference and over the length
  bool showBasisBearing;                          //!< AUTO: draw the basis of the bearing, the three axes of the orientation of marker 1, at the center of the bearing
  bool showBasisJournal;                          //!< AUTO: draw the basis of the journal, the three axes of the orientation of marker 0, at the center of the drawn journal: the center of the journal plus \f$(k-1)\f$ times the eccentricity with the gapMagnification \f$k\f$; the basis of its node (nodes.showBasis) stays at the real position
  bool showFilm;                                  //!< AUTO: draw the oil film as a ring between the drawn journal and the bore, colored by the pressure in the midplane over the circumference, white in the cavitated region
  bool showPressure;                              //!< AUTO: draw the pressure as a hill outside the drawn bearing, over the region of the film and the length at the radius \f$(1.2+g) R_B + s\,p(\theta, z)\f$ with the surfaceGap \f$g\f$, colored by the pressure: parabolic over the length for JournalBearingModel.Short, constant for Long
  float surfaceGap;                               //!< AUTO: must be >= 0; the gap \f$g\f$ between the film and the pressure hill and the surfaces of the drawn bearing tube, relative to the bearing radius \f$R_B\f$: with showFilm the bore of the tube is drawn at \f$(1+g) R_B\f$ (the film keeps the bore \f$R_B\f$), and the hill starts at \f$(1.2+g) R_B\f$; coinciding surfaces would flicker in OpenGL and in the raytracer (depth fighting); 0 draws them coinciding

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsJournalBearings()
  {
    backlink=nullptr;
    alphaTransparency = 1;
    basisSize = 0.2f;
    gapMagnification = 1;
    pressureScale = 0;
    pressureTiling = Index2({72,8});
    showBasisBearing = false;
    showBasisJournal = false;
    showFilm = false;
    showPressure = false;
    surfaceGap = 0.002f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsJournalBearings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "alphaTransparency = " << alphaTransparency << "\n";
    os << indent << "basisSize = " << basisSize << "\n";
    os << indent << "gapMagnification = " << gapMagnification << "\n";
    os << indent << "pressureScale = " << pressureScale << "\n";
    os << indent << "pressureTiling = " << pressureTiling << "\n";
    os << indent << "showBasisBearing = " << showBasisBearing << "\n";
    os << indent << "showBasisJournal = " << showBasisJournal << "\n";
    os << indent << "showFilm = " << showFilm << "\n";
    os << indent << "showPressure = " << showPressure << "\n";
    os << indent << "surfaceGap = " << surfaceGap << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsJournalBearings& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsConnectors
* @brief        Visualization settings for connectors.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsConnectors // AUTO: 
{
public: // AUTO: 
  VSettingsJournalBearings journalBearings;       //!< AUTO: visualization settings for journal bearings (ObjectJournalBearing)
  Index curveTiling;                              //!< AUTO: must be > 0; number of segments of a full turn of a space curve drawn by a connector: a winding of a spring, the arc of a rope on a sheave (ObjectConnectorReevingSystemSprings); an arc gets the share of its angle, at least one segment; circles and cylinders take the tilings of general
  Float4 defaultColor;                            //!< AUTO: default RGBA color for connectors; 4th value is alpha-transparency
  float defaultSize;                              //!< AUTO: global connector size; if -1.f, connector size is relative to maxSceneSize
  bool drawSimplified;                            //!< AUTO: draw connectors with lines: the windings of springs, ObjectConnectorDistance; False draws the windings as a tube with a tenth of the spring radius and the distance connector as a rod of its drawSize
  float jointAxesLength;                          //!< AUTO: global joint axes length
  float jointAxesRadius;                          //!< AUTO: global joint axes radius
  bool show;                                      //!< AUTO: flag to decide, whether the connectors are shown
  bool showJointAxes;                             //!< AUTO: flag to decide, whether contact joint axes of 3D joints are shown
  bool showNumbers;                               //!< AUTO: flag to decide, whether the connector(=object) number is shown
  Index springNumberOfWindings;                   //!< AUTO: must be > 0; number of windings for springs drawn as helical spring

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsConnectors()
  {
    backlink=nullptr;
    curveTiling = 32;
    defaultColor = Float4({0.2f,0.2f,1.f,1.f});
    defaultSize = 0.1f;
    drawSimplified = true;
    jointAxesLength = 0.2f;
    jointAxesRadius = 0.02f;
    show = true;
    showJointAxes = false;
    showNumbers = false;
    springNumberOfWindings = 8;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    journalBearings.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.pointsSize
  void PySetContactPointsDefaultSize(const float& pointsSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.pointsSize
  float PyGetContactPointsDefaultSize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.curves
  void PySetShowContact(const bool& curvesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.curves
  bool PyGetShowContact() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsConnectors" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "curveTiling = " << curveTiling << "\n";
    os << indent << "defaultColor = " << defaultColor << "\n";
    os << indent << "defaultSize = " << defaultSize << "\n";
    os << indent << "drawSimplified = " << drawSimplified << "\n";
    os << indent << "jointAxesLength = " << jointAxesLength << "\n";
    os << indent << "jointAxesRadius = " << jointAxesRadius << "\n";
    os << indent << "show = " << show << "\n";
    os << indent << "showJointAxes = " << showJointAxes << "\n";
    os << indent << "showNumbers = " << showNumbers << "\n";
    os << indent << "springNumberOfWindings = " << springNumberOfWindings << "\n";
    os << indent << "journalBearings:\n";
    (journalBearings).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsConnectors& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsMarkers
* @brief        Visualization settings for markers.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsMarkers // AUTO: 
{
public: // AUTO: 
  float basisSize;                                //!< AUTO: size of the frame of the markers
  Float4 defaultColor;                            //!< AUTO: default RGBA color for markers; 4th value is alpha-transparency
  float defaultSize;                              //!< AUTO: global marker size; if -1.f, marker size is relative to maxSceneSize
  bool drawSimplified;                            //!< AUTO: draw markers with simplified symbols
  bool show;                                      //!< AUTO: flag to decide, whether the markers are shown
  bool showBasis;                                 //!< AUTO: show the frame (three axes) of the markers with position and orientation; with drawSimplified as three lines in red, green and blue, else as three arrows, whose heads are half as long as those of a node basis
  bool showNumbers;                               //!< AUTO: flag to decide, whether the marker numbers are shown

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsMarkers()
  {
    backlink=nullptr;
    basisSize = 0.2f;
    defaultColor = Float4({0.1f,0.5f,0.1f,1.f});
    defaultSize = -1.f;
    drawSimplified = true;
    show = true;
    showBasis = false;
    showNumbers = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsMarkers" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "basisSize = " << basisSize << "\n";
    os << indent << "defaultColor = " << defaultColor << "\n";
    os << indent << "defaultSize = " << defaultSize << "\n";
    os << indent << "drawSimplified = " << drawSimplified << "\n";
    os << indent << "show = " << show << "\n";
    os << indent << "showBasis = " << showBasis << "\n";
    os << indent << "showNumbers = " << showNumbers << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsMarkers& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsLoads
* @brief        Visualization settings for loads.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsLoads // AUTO: 
{
public: // AUTO: 
  Float4 defaultColor;                            //!< AUTO: default RGBA color for loads; 4th value is alpha-transparency
  float defaultRadius;                            //!< AUTO: global radius of load axis if drawn in 3D
  float defaultSize;                              //!< AUTO: global load size; if -1.f, load size is relative to maxSceneSize
  bool drawSimplified;                            //!< AUTO: draw loads with simplified symbols
  bool drawWithUserFunction;                      //!< AUTO: draw loads with the value of their user function, time dependent; make sure that fixedLoadSize=false, while otherwise only the direction will change; a load with a user function is drawn in the main thread for it, as the render thread cannot call Python
  bool fixedLoadSize;                             //!< AUTO: if true, the load is drawn with a fixed vector length in direction of the load vector, independently of the load size
  float loadSizeFactor;                           //!< AUTO: if fixedLoadSize=false, then this scaling factor is used to draw the load vector
  bool show;                                      //!< AUTO: flag to decide, whether the loads are shown
  bool showNumbers;                               //!< AUTO: flag to decide, whether the load numbers are shown

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsLoads()
  {
    backlink=nullptr;
    defaultColor = Float4({0.7f,0.1f,0.1f,1.f});
    defaultRadius = 0.005f;
    defaultSize = 0.2f;
    drawSimplified = true;
    drawWithUserFunction = true;
    fixedLoadSize = true;
    loadSizeFactor = 0.1f;
    show = true;
    showNumbers = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsLoads" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "defaultColor = " << defaultColor << "\n";
    os << indent << "defaultRadius = " << defaultRadius << "\n";
    os << indent << "defaultSize = " << defaultSize << "\n";
    os << indent << "drawSimplified = " << drawSimplified << "\n";
    os << indent << "drawWithUserFunction = " << drawWithUserFunction << "\n";
    os << indent << "fixedLoadSize = " << fixedLoadSize << "\n";
    os << indent << "loadSizeFactor = " << loadSizeFactor << "\n";
    os << indent << "show = " << show << "\n";
    os << indent << "showNumbers = " << showNumbers << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsLoads& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsTraces
* @brief        Visualization settings for traces of sensors. Note that a large number of time points (influenced by simulationSettings.solution.sensors.writePeriod) may lead to slow graphics.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsTraces // AUTO: 
{
public: // AUTO: 
  float lineWidth;                                //!< AUTO: must be >= 0; line width for traces
  ArrayIndex listOfPositionSensors;               //!< AUTO: list of sensors shown as position trace inside the render window; a listed sensor of any type is drawn if it stores 3 values per row (storeInternal=True), e.g. a SensorUserFunction returning a magnified position; if this list is empty and showPositionTrace=True, all sensors of OutputVariableType Position are shown
  ArrayIndex listOfTriadSensors;                  //!< AUTO: list of sensors of with OutputVariableType RotationMatrix; this non-empty list needs to coincide in length with the listOfPositionSensors to be shown if showTriads=True; the triad is drawn at the related position
  ArrayIndex listOfVectorSensors;                 //!< AUTO: list of sensors with 3D vector quantities; this non-empty list needs to coincide in length with the listOfPositionSensors to be shown if showVectors=True; the vector quantity is drawn relative to the related position
  Index positionsShowEvery;                       //!< AUTO: must be > 0; integer value i; out of available sensor data, show every i-th position
  Index sensorsMbsNumber;                         //!< AUTO: number of main system which is used to for sensor lists; if only 1 mbs is in the SystemContainer, use 0; if there are several mbs, it needs to specify the number
  bool showCurrent;                               //!< AUTO: show current trace position (and especially vector quantity) related to current visualization state; this only works in solution viewer if sensor values are stored at time grid points of the solution file (up to a precision of 1e-10) and may therefore be temporarily unavailable
  bool showFuture;                                //!< AUTO: show trace future to current visualization state if already computed (e.g. in SolutionViewer)
  bool showPast;                                  //!< AUTO: show trace previous to current visualization state
  bool showPositionTrace;                         //!< AUTO: show position trace of all sensors of OutputVariableType Position if listOfPositionSensors=[], or of the listed sensors with 3 values; sensors need to activate storeInternal=True
  bool showTriads;                                //!< AUTO: if True, show basis vectors from rotation matrices provided by sensors
  bool showVectors;                               //!< AUTO: if True, show vector quantities according to description in showPositionTrace
  Real timeSpan;                                  //!< AUTO: must be >= 0; maximum trace time span of past or future trace; given in seconds of simulation time; if zero, it is unused
  ArrayFloat traceColors;                         //!< AUTO: RGBA float values for traces in one array; using 6x4 values gives different colors for 6 traces; in case of triads, the 0/1/2-axes are drawn in red, green, and blue
  float triadSize;                                //!< AUTO: length of triad axes if shown
  Index triadsShowEvery;                          //!< AUTO: must be > 0; integer value i; out of available sensor data, show every i-th triad
  float vectorScaling;                            //!< AUTO: scaling of vector quantities; if, e.g., loads, this factor has to be adjusted significantly
  Index vectorsShowEvery;                         //!< AUTO: must be > 0; integer value i; out of available sensor data, show every i-th vector

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsTraces()
  {
    backlink=nullptr;
    lineWidth = 2.f;
    listOfPositionSensors = ArrayIndex();
    listOfTriadSensors = ArrayIndex();
    listOfVectorSensors = ArrayIndex();
    positionsShowEvery = 1;
    sensorsMbsNumber = 0;
    showCurrent = true;
    showFuture = false;
    showPast = true;
    showPositionTrace = false;
    showTriads = false;
    showVectors = false;
    timeSpan = 0;
    traceColors = ArrayFloat({0.2f,0.2f,0.2f,1.f, 0.8f,0.2f,0.2f,1.f, 0.2f,0.8f,0.2f,1.f, 0.2f,0.2f,0.8f,1.f, 0.2f,0.8f,0.8f,1.f, 0.8f,0.2f,0.8f,1.f, 0.8f,0.4f,0.1f,1.f});
    triadSize = 0.1f ;
    triadsShowEvery = 1;
    vectorScaling = 0.01f;
    vectorsShowEvery = 1;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: RGBA float values for traces in one array; using 6x4 values gives different colors for 6 traces; in case of triads, the 0/1/2-axes are drawn in red, green, and blue
  void PySetTraceColors(const std::vector<float>& traceColorsInit) { traceColors = traceColorsInit; }
  //! AUTO: Read (Copy) access to: RGBA float values for traces in one array; using 6x4 values gives different colors for 6 traces; in case of triads, the 0/1/2-axes are drawn in red, green, and blue
  std::vector<float> PyGetTraceColors() const { return std::vector<float>(traceColors); }

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsTraces" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "lineWidth = " << lineWidth << "\n";
    os << indent << "listOfPositionSensors = " << listOfPositionSensors << "\n";
    os << indent << "listOfTriadSensors = " << listOfTriadSensors << "\n";
    os << indent << "listOfVectorSensors = " << listOfVectorSensors << "\n";
    os << indent << "positionsShowEvery = " << positionsShowEvery << "\n";
    os << indent << "sensorsMbsNumber = " << sensorsMbsNumber << "\n";
    os << indent << "showCurrent = " << showCurrent << "\n";
    os << indent << "showFuture = " << showFuture << "\n";
    os << indent << "showPast = " << showPast << "\n";
    os << indent << "showPositionTrace = " << showPositionTrace << "\n";
    os << indent << "showTriads = " << showTriads << "\n";
    os << indent << "showVectors = " << showVectors << "\n";
    os << indent << "timeSpan = " << timeSpan << "\n";
    os << indent << "traceColors = " << traceColors << "\n";
    os << indent << "triadSize = " << triadSize << "\n";
    os << indent << "triadsShowEvery = " << triadsShowEvery << "\n";
    os << indent << "vectorScaling = " << vectorScaling << "\n";
    os << indent << "vectorsShowEvery = " << vectorsShowEvery << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsTraces& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsScopes
* @brief        The look of all scopes of all views, see VSettingsScope: their colors, line width and font size.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsScopes // AUTO: 
{
public: // AUTO: 
  Float4 axesColor;                               //!< AUTO: RGBA color of the axes, ticks, grid, labels and legend
  Float4 backgroundColor;                         //!< AUTO: RGBA color of the area of a scope
  float fontSizeFactor;                           //!< AUTO: must be > 0; the font size of the scopes relative to `window.globalFontSize` of the view, which the display scaling multiplies as all texts
  Float4 frameColor;                              //!< AUTO: RGBA color of the frame around a scope
  float lineWidth;                                //!< AUTO: must be > 0; width in pixels of the plotted lines, the axes and the ticks; the sub-ticks and the grid have half of it

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsScopes()
  {
    backlink=nullptr;
    axesColor = Float4({0.1f,0.1f,0.1f,1.f});
    backgroundColor = Float4({0.95f,0.95f,1.f,0.9f});
    fontSizeFactor = 0.75f;
    frameColor = Float4({0.7f,0.7f,0.7f,0.9f});
    lineWidth = 2.f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsScopes" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "axesColor = " << axesColor << "\n";
    os << indent << "backgroundColor = " << backgroundColor << "\n";
    os << indent << "fontSizeFactor = " << fontSizeFactor << "\n";
    os << indent << "frameColor = " << frameColor << "\n";
    os << indent << "lineWidth = " << lineWidth << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsScopes& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsSensors
* @brief        Visualization settings for sensors.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsSensors // AUTO: 
{
public: // AUTO: 
  VSettingsScopes scopes;                         //!< AUTO: the look of all scopes: colors, line width and font size; what each scope plots and where is in `view0.window.scope0`, ...
  VSettingsTraces traces;                         //!< AUTO: settings for showing (position/triad) sensor traces and vector plots in the render window
  Float4 defaultColor;                            //!< AUTO: default RGBA color for sensors; 4th value is alpha-transparency
  float defaultSize;                              //!< AUTO: global sensor size; if -1.f, sensor size is relative to maxSceneSize
  bool drawSimplified;                            //!< AUTO: draw sensors with simplified symbols
  bool show;                                      //!< AUTO: flag to decide, whether the sensors are shown
  bool showNumbers;                               //!< AUTO: flag to decide, whether the sensor numbers are shown

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsSensors()
  {
    backlink=nullptr;
    defaultColor = Float4({0.6f,0.6f,0.1f,1.f});
    defaultSize = -1.f;
    drawSimplified = true;
    show = true;
    showNumbers = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    scopes.Init(backlinkInit);
    traces.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsSensors" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "defaultColor = " << defaultColor << "\n";
    os << indent << "defaultSize = " << defaultSize << "\n";
    os << indent << "drawSimplified = " << drawSimplified << "\n";
    os << indent << "show = " << show << "\n";
    os << indent << "showNumbers = " << showNumbers << "\n";
    os << indent << "scopes:\n";
    (scopes).PrintMembers(os, indent + "  ");
    os << indent << "traces:\n";
    (traces).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsSensors& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsContactShow
* @brief        Which shapes of the contacts are drawn: of GeneralContact and of the contact items whose visualization has show=True
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsContactShow // AUTO: 
{
public: // AUTO: 
  bool boundingBoxes;                             //!< AUTO: show the bounding boxes of the contact objects of every GeneralContact, in color.boundingBoxes; avoid it for a large number of contact objects
  bool circles;                                   //!< AUTO: show the circles of ObjectContactCurveCircles, ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D whose visualization has show=True
  bool cones;                                     //!< AUTO: show the truncated cones of the contact items (ObjectContactConeCone, ObjectContactConeTriangle) whose visualization has show=True
  bool curves;                                    //!< AUTO: show the curves of the contact items whose visualization has show=True, in color.curves: the segments of ObjectContactCurveCircles and ObjectContactCircleCable2D (red: in contact), the segments of ObjectContactFrictionCircleCable2D (in contact red: stick, orange and yellow: slip; cyan: undefined), and as lines the curves of the curve markers of ObjectContactSphereCurve, ObjectContactCircleCurve, ObjectContactCurveCurve, ObjectContactCurveSurface and ObjectContactCurveTriangle
  bool cylinders;                                 //!< AUTO: show the cylinders of the contact items (ObjectContactSphereCylinder, ObjectContactCylinderCylinder, ObjectJournalBearing, ...) whose visualization has show=True
  bool forces;                                    //!< AUTO: show the contact forces: the contact items between spheres, cylinders, cones, triangles, polytopes, curves and surfaces and ObjectJournalBearing whose visualization has show=True draw at each contact point the force on marker 0 as a red arrow and the force on marker 1 as a green one, their heads meeting at the contact point, except with a user function of the force; ObjectContactFrictionCircleCable2D draws the force of the segments in contact as lines; the length per force is contact.forcesFactor
  bool forceValues;                               //!< AUTO: with show.forces, the values of the contact forces as text, of ObjectContactFrictionCircleCable2D
  bool points;                                    //!< AUTO: show the points of the contact items whose visualization has show=True, of the size contact.pointsSize: the two points of ObjectContactCoordinate (red: in contact), the points along the cable of ObjectContactCircleCable2D and ObjectContactFrictionCircleCable2D, the ends of the segments of ObjectContactCurveCircles
  bool searchTree;                                //!< AUTO: show the outer box of the search tree of every GeneralContact, in color.searchTree
  bool searchTreeCells;                           //!< AUTO: show all cells of the search tree of every GeneralContact: the empty ones in color.searchTree, those with contact objects redder; avoid it for a large number of cells
  bool spheres;                                   //!< AUTO: show contact spheres (SpheresWithMarker, ...) and the spheres of the contact items (ObjectContactSphereSphere, ...) whose visualization has show=True
  bool surfaceNormals;                            //!< AUTO: show the normal of each patch of the surfaces of show.surfaces at its middle as a blue arrow of the length contact.surfaceNormalsLength, on the side a contact acts on - of a two-sided surface from both faces of its layer; a wrong order of the points or of the corners of a patch shows as a normal into the body
  bool surfaces;                                  //!< AUTO: show the patches of the surface markers (MarkerRigidSurface, MarkerShellSurface, MarkerSuperElementSurface) of the contact items ObjectContactSphereSurface, ObjectContactCurveSurface and ObjectContactSurfaceSurface whose visualization has show=True, in color.surfaces; each patch subdivided by its curvature as the curved triangles (openGL.advanced.curvedTriangleTilingAngle, at most curvedTriangleMaxTiling times), at least contact.surfaceMinTiling times
  bool tori;                                      //!< AUTO: show the torus of each ObjectContactSphereTorus whose visualization has show=True
  bool triangles;                                 //!< AUTO: show contact triangles (TrianglesRigidBodyBased, ...) and the triangles of the contact items (ObjectContactSphereTriangle, ObjectContactConvexConvex, ...) whose visualization has show=True

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsContactShow()
  {
    backlink=nullptr;
    boundingBoxes = false;
    circles = false;
    cones = false;
    curves = false;
    cylinders = false;
    forces = false;
    forceValues = false;
    points = false;
    searchTree = false;
    searchTreeCells = false;
    spheres = false;
    surfaceNormals = false;
    surfaces = false;
    tori = false;
    triangles = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsContactShow" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "boundingBoxes = " << boundingBoxes << "\n";
    os << indent << "circles = " << circles << "\n";
    os << indent << "cones = " << cones << "\n";
    os << indent << "curves = " << curves << "\n";
    os << indent << "cylinders = " << cylinders << "\n";
    os << indent << "forces = " << forces << "\n";
    os << indent << "forceValues = " << forceValues << "\n";
    os << indent << "points = " << points << "\n";
    os << indent << "searchTree = " << searchTree << "\n";
    os << indent << "searchTreeCells = " << searchTreeCells << "\n";
    os << indent << "spheres = " << spheres << "\n";
    os << indent << "surfaceNormals = " << surfaceNormals << "\n";
    os << indent << "surfaces = " << surfaces << "\n";
    os << indent << "tori = " << tori << "\n";
    os << indent << "triangles = " << triangles << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsContactShow& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsContactColor
* @brief        The colors of the shapes of the contacts, of GeneralContact and of the contact items, unless an item has its own color; the default alpha value of 0.8 keeps the contact forces drawn inside the shapes visible
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsContactColor // AUTO: 
{
public: // AUTO: 
  Float4 boundingBoxes;                           //!< AUTO: RGBA color of the bounding boxes, see show.boundingBoxes
  Float4 cones;                                   //!< AUTO: RGBA color of the contact cones, see show.cones
  Float4 curves;                                  //!< AUTO: RGBA color of the curves of the contact items, see show.curves; the segments in contact are drawn in the colors of the contact state
  Float4 cylinders;                               //!< AUTO: RGBA color of the contact cylinders, see show.cylinders
  Float4 searchTree;                              //!< AUTO: RGBA color of the search tree, see show.searchTree
  Float4 spheres;                                 //!< AUTO: RGBA color of the contact spheres, see show.spheres
  Float4 surfaces;                                //!< AUTO: RGBA color of the surfaces of the contact items, see show.surfaces
  Float4 tori;                                    //!< AUTO: RGBA color of the contact tori, see show.tori
  Float4 triangles;                               //!< AUTO: RGBA color of the contact triangles, see show.triangles

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsContactColor()
  {
    backlink=nullptr;
    boundingBoxes = Float4({0.9f,0.1f,0.1f,1.f});
    cones = Float4({0.6f,0.5f,0.7f,0.8f});
    curves = Float4({0.2f,0.2f,1.f,1.f});
    cylinders = Float4({0.5f,0.6f,0.7f,0.8f});
    searchTree = Float4({0.1f,0.1f,0.9f,1.f});
    spheres = Float4({0.8f,0.5f,0.2f,0.8f});
    surfaces = Float4({0.4f,0.6f,0.8f,0.8f});
    tori = Float4({0.8f,0.2f,0.8f,0.8f});
    triangles = Float4({0.5f,0.5f,0.5f,0.8f});
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsContactColor" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "boundingBoxes = " << boundingBoxes << "\n";
    os << indent << "cones = " << cones << "\n";
    os << indent << "curves = " << curves << "\n";
    os << indent << "cylinders = " << cylinders << "\n";
    os << indent << "searchTree = " << searchTree << "\n";
    os << indent << "spheres = " << spheres << "\n";
    os << indent << "surfaces = " << surfaces << "\n";
    os << indent << "tori = " << tori << "\n";
    os << indent << "triangles = " << triangles << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsContactColor& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsContact
* @brief        Global visualization settings for GeneralContact. This allows to easily switch on/off during visualization; also used for contact objects, such as ObjectContactSphereSphere or ObjectContactSphereTriangle
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsContact // AUTO: 
{
public: // AUTO: 
  VSettingsContactColor color;                    //!< AUTO: the colors of the shapes and surfaces of the contacts, the search tree and the bounding boxes
  VSettingsContactShow show;                      //!< AUTO: what of the contacts is drawn: the shapes, the curves, circles, points and surfaces of the contact items, the forces, the search tree and the bounding boxes of GeneralContact
  float forcesFactor;                             //!< AUTO: length of the arrows of show.forces per force [SI:m/N]
  float forcesRadius;                             //!< AUTO: must be >= 0; radius of the shaft of the arrows of show.forces [SI:m]; at most a tenth of the length of an arrow
  float pointsSize;                               //!< AUTO: must be >= 0; diameter of the points of show.points [SI:m]; the drawSize of an item, if not -1, takes precedence
  Index surfaceMinTiling;                         //!< AUTO: must be > 0; minimum number of segments along each edge of a patch drawn with show.surfaces; a curved patch is subdivided further by openGL.advanced.curvedTriangleTilingAngle, at most openGL.advanced.curvedTriangleMaxTiling times
  float surfaceNormalsLength;                     //!< AUTO: must be >= 0; length of the arrows of show.surfaceNormals [SI:m]; 0: a quarter of the size of the patch
  Index tilingCurves;                             //!< AUTO: must be > 0; tiling for nonlinear/polynomial curves; higher values give smoother curves
  Index tilingSpheres;                            //!< AUTO: must be > 0; tiling for spheres; higher values give smoother spheres, but may lead to lower frame rates

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsContact()
  {
    backlink=nullptr;
    forcesFactor = 0.001f;
    forcesRadius = 0.002f;
    pointsSize = 0.001f;
    surfaceMinTiling = 2;
    surfaceNormalsLength = 0.1f;
    tilingCurves = 8;
    tilingSpheres = 4;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    color.Init(backlinkInit);
    show.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.color.boundingBoxes
  void PySetColorBoundingBoxes(const std::array<float,4>& boundingBoxesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.color.boundingBoxes
  std::array<float,4> PyGetColorBoundingBoxes() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.color.searchTree
  void PySetColorSearchTree(const std::array<float,4>& searchTreeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.color.searchTree
  std::array<float,4> PyGetColorSearchTree() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.color.spheres
  void PySetColorSpheres(const std::array<float,4>& spheresInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.color.spheres
  std::array<float,4> PyGetColorSpheres() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.color.tori
  void PySetColorTori(const std::array<float,4>& toriInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.color.tori
  std::array<float,4> PyGetColorTori() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.color.triangles
  void PySetColorTriangles(const std::array<float,4>& trianglesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.color.triangles
  std::array<float,4> PyGetColorTriangles() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.forcesFactor
  void PySetContactForcesFactor(const float& forcesFactorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.forcesFactor
  float PyGetContactForcesFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.forcesRadius
  void PySetContactForcesRadius(const float& forcesRadiusInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.forcesRadius
  float PyGetContactForcesRadius() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.pointsSize
  void PySetContactPointsDefaultSize(const float& pointsSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.pointsSize
  float PyGetContactPointsDefaultSize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.boundingBoxes
  void PySetShowBoundingBoxes(const bool& boundingBoxesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.boundingBoxes
  bool PyGetShowBoundingBoxes() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.forces
  void PySetShowContactForces(const bool& forcesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.forces
  bool PyGetShowContactForces() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.forceValues
  void PySetShowContactForcesValues(const bool& forceValuesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.forceValues
  bool PyGetShowContactForcesValues() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.searchTree
  void PySetShowSearchTree(const bool& searchTreeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.searchTree
  bool PyGetShowSearchTree() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.searchTreeCells
  void PySetShowSearchTreeCells(const bool& searchTreeCellsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.searchTreeCells
  bool PyGetShowSearchTreeCells() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.spheres
  void PySetShowSpheres(const bool& spheresInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.spheres
  bool PyGetShowSpheres() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.surfaceNormals
  void PySetShowSurfaceNormals(const bool& surfaceNormalsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.surfaceNormals
  bool PyGetShowSurfaceNormals() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.tori
  void PySetShowTori(const bool& toriInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.tori
  bool PyGetShowTori() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use contact.show.triangles
  void PySetShowTriangles(const bool& trianglesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use contact.show.triangles
  bool PyGetShowTriangles() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsContact" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "forcesFactor = " << forcesFactor << "\n";
    os << indent << "forcesRadius = " << forcesRadius << "\n";
    os << indent << "pointsSize = " << pointsSize << "\n";
    os << indent << "surfaceMinTiling = " << surfaceMinTiling << "\n";
    os << indent << "surfaceNormalsLength = " << surfaceNormalsLength << "\n";
    os << indent << "tilingCurves = " << tilingCurves << "\n";
    os << indent << "tilingSpheres = " << tilingSpheres << "\n";
    os << indent << "color:\n";
    (color).PrintMembers(os, indent + "  ");
    os << indent << "show:\n";
    (show).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsContact& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsCamera
* @brief        Settings for camera like perspective, marker tracking, clipping plane, etc. Note that some options may also be found in openGL settings.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsCamera // AUTO: 
{
public: // AUTO: 
  Float3 cameraPosition;                          //!< AUTO: if modelCentricView=False: the position of the camera in the model (and, if used, relative to a tracked marker); camera rotation follows modelRotation in renderState; ZoomAll sets it in a perspective view, such that the camera looks at the center of the scene from the distance at which it shows the scene
  float clippingPlaneDistance;                    //!< AUTO: distance of clipping plane on normal vector; see also clippingPlaneNormal and openGL.advanced.clippingPlaneColor
  Float3 clippingPlaneNormal;                     //!< AUTO: normal vector of clipping plane, e.g. [0,0,1] to set a xy-clipping plane; the clipped half-space is in direction of the normal; use [0,0,0] to deactivate clipping plane; Note that clipping is mainly made for triangles in order to visualize hidden objects and currently it only fully clips triangles, but does not exactly cut them; see also clippingPlaneDistance and openGL.advanced.clippingPlaneColor
  bool modelCentricView;                          //!< AUTO: True: rotations and translations are applied to model, while camera stays far enough away from the model and always captures the whole model (everything is in front of camera plane); False: camera moves and rotates while model stays in physical space; only geometry in front of camera is visible; note that the behavior of trackMarker changes with modelCentricView and some features are not available in case of modelCentricView=False; see [](#sec-renderer-modelcameracentric).
  Float3 nearFarPlaneOffset;                      //!< AUTO: the three values are [nearPlaneOffset, farPlaneOffset, flag]; if flag=0, the offsets are ignored and computed automatically, using x = 2 * maxSceneSize * zMaxSceneFactor, setting near plane to -x and far plane to +x in case of modelCentricView=True and setting near plane to the minimal offset to the eye point, 0.1 or 0.001 maxSceneSize if smaller, and far plane to +x if modelCentricView=False; with perspective and modelCentricView=True, the near plane is not nearer to the eye than this minimal offset; if flag=1, the near and far plane values are just overwritten; note that positive values for near plane make objects in front of the camera invisible while negative values make objects behind the camera plane visible; in case of camera-centric view, the eyepoint can be shifted backwards using cameraPosition accordingly.
  float perspective;                              //!< AUTO: must be >= 0; parameter prescribes amount of perspective (0=no perspective=orthographic projection; positive values increase perspective; feasible values are 0.001 (little perspective) ... 1 (extreme: 5), where larger values are possible but should be used with care; NOTE that the relation to the common field of view (FOV) angle alpha, with alpha=90°, is given by perspective = tan(alpha/2) = 1; mouse coordinates (F3) can not be shown with perspective>0
  Index trackMarker;                              //!< AUTO: if valid marker index is provided and marker provides position (and orientation), the centerpoint of the scene follows the marker (and orientation); depends on trackMarkerPosition and trackMarkerOrientation; by default, only position is tracked; with modelCentricView=False, the camera sits at the marker and graphics around it hide the view - also the box of the inertia that mbs.CreateRigidBody draws for a body without graphicsDataList; a near plane beyond them, set by nearFarPlaneOffset, leaves them out
  Index trackMarkerMbsNumber;                     //!< AUTO: number of main system which is used to track marker; if only 1 mbs is in the SystemContainer, use 0; if there are several mbs, it needs to specify the number
  Float3 trackMarkerOrientation;                  //!< AUTO: choose which orientation axes (x,y,z) are tracked; currently can only be all zero or all one
  Float3 trackMarkerPosition;                     //!< AUTO: choose which coordinates or marker are tracked (x,y,z)
  bool useRaytracer;                              //!< AUTO: True: use (software) raytracer for this view; False: use standard OpenGL renderer

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsCamera()
  {
    backlink=nullptr;
    cameraPosition = Float3({0.f,0.f,0.f});
    clippingPlaneDistance = 0.f;
    clippingPlaneNormal = Float3({0.f,0.f,0.f});
    modelCentricView = true;
    nearFarPlaneOffset = Float3({0.f,0.f,0.f});
    perspective = 0.f;
    trackMarker = -1;
    trackMarkerMbsNumber = 0;
    trackMarkerOrientation = Float3({0.f,0.f,0.f});
    trackMarkerPosition = Float3({1.f,1.f,1.f});
    useRaytracer = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsCamera" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "cameraPosition = " << cameraPosition << "\n";
    os << indent << "clippingPlaneDistance = " << clippingPlaneDistance << "\n";
    os << indent << "clippingPlaneNormal = " << clippingPlaneNormal << "\n";
    os << indent << "modelCentricView = " << modelCentricView << "\n";
    os << indent << "nearFarPlaneOffset = " << nearFarPlaneOffset << "\n";
    os << indent << "perspective = " << perspective << "\n";
    os << indent << "trackMarker = " << trackMarker << "\n";
    os << indent << "trackMarkerMbsNumber = " << trackMarkerMbsNumber << "\n";
    os << indent << "trackMarkerOrientation = " << trackMarkerOrientation << "\n";
    os << indent << "trackMarkerPosition = " << trackMarkerPosition << "\n";
    os << indent << "useRaytracer = " << useRaytracer << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsCamera& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsScene
* @brief        Settings change scene representation (show edges, show faces, global transparency), adding world basis, etc., in particular settings that are individual to each view. Note that some scene settings that are global to all views may be found in general and in openGL settings
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsScene // AUTO: 
{
public: // AUTO: 
  Index drawCoordinateSystem;                     //!< AUTO: must be >= 0; 0 = no coordinate system shown, 1 = draw lines with text, 2 = draw arrows, 3 = draw arrows with text
  bool drawWorldBasis;                            //!< AUTO: true = draw world basis coordinate system at (0,0,0)
  bool facesTransparent;                          //!< AUTO: True: show faces transparent independent of transparency (A)-value in color of objects; allow to show otherwise hidden node/marker/object numbers
  ArrayIndex hideMbs;                             //!< AUTO: the numbers of the systems (as in SC.GetSystem(i), in the order of SC.AddSystem) whose graphics this view does not show: their faces, edges, lines, texts and shadows, the sensor traces of traces.sensorsMbsNumber, the zoom of this view and the raytracer image of this view leave them out; numbers without a system are ignored; e.g. [1] to show only mbs 0 in a view
  bool showFaceEdges;                             //!< AUTO: True: show edges of triangles; using the options showFaces=false and showFaceEdges=true gives are wire frame representation
  bool showFaces;                                 //!< AUTO: True: show faces of triangles, etc.; using the options showFaces=false and showFaceEdges=true gives are wireframe representation
  bool showLines;                                 //!< AUTO: True: show lines (other lines than face and mesh edges)
  bool showMeshEdges;                             //!< AUTO: True: show edges of finite elements; independent of showFaceEdges
  bool showMeshFaces;                             //!< AUTO: True: show faces of finite elements; independent of showFaces
  float worldBasisSize;                           //!< AUTO: must be > 0; size of world basis coordinate system

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsScene()
  {
    backlink=nullptr;
    drawCoordinateSystem = 2;
    drawWorldBasis = false;
    facesTransparent = false;
    hideMbs = ArrayIndex();
    showFaceEdges = false;
    showFaces = true;
    showLines = true;
    showMeshEdges = true;
    showMeshFaces = true;
    worldBasisSize = 1.f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsScene" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "drawCoordinateSystem = " << drawCoordinateSystem << "\n";
    os << indent << "drawWorldBasis = " << drawWorldBasis << "\n";
    os << indent << "facesTransparent = " << facesTransparent << "\n";
    os << indent << "hideMbs = " << hideMbs << "\n";
    os << indent << "showFaceEdges = " << showFaceEdges << "\n";
    os << indent << "showFaces = " << showFaces << "\n";
    os << indent << "showLines = " << showLines << "\n";
    os << indent << "showMeshEdges = " << showMeshEdges << "\n";
    os << indent << "showMeshFaces = " << showMeshFaces << "\n";
    os << indent << "worldBasisSize = " << worldBasisSize << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsScene& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsScope
* @brief        A scope: stored sensor values plotted over time, or over another sensor, in a region of the render window, drawn by OpenGL and the raytracer and part of saved images; each view has three, shown with `window.showScopes`. The values are those up to the visualization time, as the sensor traces show them, so that the solution viewer plots them in its animations; only sensors with `storeInternal=True` have them. Colors, line width and font size are common to all scopes, in `sensors.scopes`.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsScope // AUTO: 
{
public: // AUTO: 
  StdArray22F location;                           //!< AUTO: where the scope is in the window, `[[xmin, ymin], [xmax, ymax]]`, its top left and its bottom right corner relative to the width and the height of the window, measured from its top left corner; e.g. `[[0.5, 0.], [1., 0.5]]` is the top right quarter
  bool logX;                                      //!< AUTO: True: a logarithmic horizontal axis, with ticks at the decades, labeled as the linear axis writes numbers (0.001, 100, 1e+05), and at 2 to 9 times them where they fit, labeled if fewer than two decades are in the range; values <= 0 are left out, so that a line breaks there; `minMaxX` is the range in values, e.g. `[0.01, 100]`; a range with a value <= 0 is fitted, to the positive values; the margin of a fitted range, the zoom and the drag with the mouse act on the logarithm
  bool logY;                                      //!< AUTO: True: a logarithmic vertical axis, as `logX` for the horizontal one, with the range `minMaxY`
  Float2 minMaxX;                                 //!< AUTO: `[xmin, xmax]` of the horizontal axis; both 0: fitted to the values, or the last `timeHistory` seconds
  Float2 minMaxY;                                 //!< AUTO: `[ymin, ymax]` of the vertical axis; both 0: fitted to the values
  MatrixI sensors;                                //!< AUTO: the lines of the scope, a list of rows of integers, one row per line, all rows of 2 or all of 5 integers: `[sensorY, componentY]` plots component `componentY` of sensor `sensorY` of mbs 0 over time, e.g. `[[0,1],[2,3]]` plots component 1 of sensor 0 and component 3 of sensor 2; `[sensorY, componentY, sensorX, componentX, mbsNumber]` plots it over component `componentX` of sensor `sensorX`, e.g. `[[1,1,1,0,0]]` the y-component of sensor 1 over its x-component, and `sensorX=-1` over time; `componentY=-1` plots all components of the sensor. The components count from 0, without the time; only sensors with `storeInternal=True` can be plotted. If the lists of all three scopes of the view are empty, the scopes show the first three sensors of mbs 0 that store their values, one per scope
  bool showLegend;                                //!< AUTO: True: the name of the sensor of each line, with `-` and the component for a sensor of more than one component, `m0.Pos-X`, and `m0.Pos-Y over m0.Pos-X` for a line over another sensor, in the top right corner of the plot; so the name of a sensor should say what it measures; named lines of `SC.renderer.scopes` follow
  float timeHistory;                              //!< AUTO: -1: all values up to the visualization time; otherwise only those of the last `timeHistory` seconds, e.g. 2 shows the last 2 seconds, and a plot over time scrolls
  Index useGrid;                                  //!< AUTO: 0: no grid; 1: a grid at the ticks; 2: a grid at the ticks and the sub-ticks
  std::string xLabel;                             //!< AUTO: label of the horizontal axis
  float xResolution;                              //!< AUTO: must be > 0; over time: how many values are drawn per pixel of the width of the plot; more values are reduced to the minimum and the maximum of each pixel column, so that peaks stay; 0.25 is a very low resolution. Over another sensor: every stored value, and below 1 every (1/xResolution)-th value, e.g. 0.2 draws every 5th value
  std::string yLabel;                             //!< AUTO: label of the vertical axis, drawn upwards left of the tick labels; if empty, the output variable of the lines if they all show the same one (with the component if they show the same one, e.g. Position Y); none for different variables, loads and user function sensors

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsScope()
  {
    backlink=nullptr;
    location = StdArray22F({{ {{0.6666667f,0.f}}, {{1.f,0.3333333f}} }});
    logX = false;
    logY = false;
    minMaxX = Float2({0.f,0.f});
    minMaxY = Float2({0.f,0.f});
    sensors = MatrixI();
    showLegend = true;
    timeHistory = -1.f;
    useGrid = 1;
    xLabel = "time (s)";
    xResolution = 1.f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsScope" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "location = [[" << location[0][0] << ", " << location[0][1] << "], [" << location[1][0] << ", " << location[1][1] << "]]\n";
    os << indent << "logX = " << logX << "\n";
    os << indent << "logY = " << logY << "\n";
    os << indent << "minMaxX = " << minMaxX << "\n";
    os << indent << "minMaxY = " << minMaxY << "\n";
    os << indent << "sensors = " << sensors << "\n";
    os << indent << "showLegend = " << showLegend << "\n";
    os << indent << "timeHistory = " << timeHistory << "\n";
    os << indent << "useGrid = " << useGrid << "\n";
    os << indent << "xLabel = " << xLabel << "\n";
    os << indent << "xResolution = " << xResolution << "\n";
    os << indent << "yLabel = " << yLabel << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsScope& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsWindow
* @brief        Settings for window that are individual to each view; in particular initial size, and behavior. Note that some of the settings are only used during creation of the window
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsWindow // AUTO: 
{
public: // AUTO: 
  VSettingsScope scope0;                          //!< AUTO: the first scope of this view, at the top right corner
  VSettingsScope scope1;                          //!< AUTO: the second scope of this view, below the first one
  VSettingsScope scope2;                          //!< AUTO: the third scope of this view, below the second one
  bool alwaysOnTop;                               //!< AUTO: True: render window of respective view will be always on top of all other windows
  float globalFontSize;                           //!< AUTO: must be > 0; general text font size (roughly measured in pixels); if useWindowsDisplayScaleFactor=True, the the textSize is multplied with the windows display scaling (monitor scaling; content scaling) factor for larger texts on on high resolution displays; for bitmap fonts, the maximum size of any font (standard/large/huge) is limited to 256 (which is not recommended, especially if you do not have a powerful graphics card)
  bool lockModelView;                             //!< AUTO: True: all movements (with mouse/keys), rotations, zoom are disabled; the view is either based on initial values (or on the current state) ==> initial zoom, rotation and center point need to be adjusted, approx. 0.4*maxSceneSize is a good value
  bool maximize;                                  //!< AUTO: True: render window of respective view will be maximized at startup
  Index2 renderWindowPosition;                    //!< AUTO: position of the top left corner of the render window of this view, in pixels; a NEGATIVE coordinate - which is the default - means that the window manager places the window, as it did before this setting existed. Set both to place the window, or store them in `~/.exudyn/config.json` to have every run start there, see Section [](#sec-usersettings). NOTE: this is the position of the OpenGL area, not of the title bar, so a small value hides part of the title bar and 0 hides it completely - which still leaves the escape key, and is a way to have a view without one. The position is only used while the window is created, and one that lies outside the screens you have now puts the window where you cannot reach it
  Index2 renderWindowSize;                        //!< AUTO: initial size of the render window of this view, in pixels
  bool showComputationInfo;                       //!< AUTO: true = show (hide) all computation information including Exudyn and version
  bool showIconBar;                               //!< AUTO: True: the icon bar folds in when the mouse comes near the right border of the render window, without a button pressed; its icons do what keys do; a setting of each view, while the look and the timing of the bar are those of visualizationSettings.general.iconBar for all views
  bool showMouseCoordinates;                      //!< AUTO: True: show OpenGL coordinates and distance to last left mouse button pressed position in renderer status message; switched on/off with key 'F3'; only works for axis-aligned ortho-projections
  bool showRendererDiagnosis;                     //!< AUTO: True: show the renderer diagnosis in the status message of this view: the renderer and its graphics device, the frames and graphics updates per second with their times, the triangles, lines, texts and instances drawn; switched on/off with 'CTRL-F2' or the icon of the mouse coordinates with CTRL, which macOS reaches; `SC.renderer.GetDiagnosis()` gives the values as a dictionary, also without a window
  bool showRenderStateInfo;                       //!< AUTO: True: show renderer.state infos regarding zoom, offset and rotation in renderer status message; switched on/off with 'CTRL-F3'
  bool showRuler;                                 //!< AUTO: True: show a ruler along the bottom and the left border of the window, with ticks at 1, 2 or 5 times a power of 10 in model units; in an axis-aligned view the labels are the coordinates of the view, as the mouse coordinates show them, else the distance from the left or bottom end; only shown with perspective=0; switched on/off with key 'F5'
  bool showScopes;                                //!< AUTO: True: show the scopes `scope0`, `scope1` and `scope2` of this view, see VSettingsScope; switched on/off with the scope icon of the icon bar
  bool showWindow;                                //!< AUTO: True: render window of respective view is shown when created; False: window will be iconified when created (e.g. if you are starting multiple computations automatically)
  bool storeRenderWindowGeometry;                 //!< AUTO: True: when the render window of this view closes, where it was is written into `renderWindowSize` and `renderWindowPosition` - so that storing the settings keeps the window where you left it, see Section [](#sec-usersettings). False (default): the settings are only ever what you set, which is why *diff to default* does not report a window position after every run

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsWindow()
  {
    backlink=nullptr;
    alwaysOnTop = false;
    globalFontSize = 12.f;
    lockModelView = false;
    maximize = false;
    renderWindowPosition = Index2({-1,-1});
    renderWindowSize = Index2({1024,768});
    showComputationInfo = true;
    showIconBar = true;
    showMouseCoordinates = false;
    showRendererDiagnosis = false;
    showRenderStateInfo = false;
    showRuler = false;
    showScopes = false;
    showWindow = true;
    storeRenderWindowGeometry = false;
    scope1.location = StdArray22F({{ {{0.6666667f,0.3333333f}}, {{1.f,0.6666667f}} }});
    scope2.location = StdArray22F({{ {{0.6666667f,0.6666667f}}, {{1.f,1.f}} }});
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    scope0.Init(backlinkInit);
    scope1.Init(backlinkInit);
    scope2.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsWindow" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "alwaysOnTop = " << alwaysOnTop << "\n";
    os << indent << "globalFontSize = " << globalFontSize << "\n";
    os << indent << "lockModelView = " << lockModelView << "\n";
    os << indent << "maximize = " << maximize << "\n";
    os << indent << "renderWindowPosition = " << renderWindowPosition << "\n";
    os << indent << "renderWindowSize = " << renderWindowSize << "\n";
    os << indent << "showComputationInfo = " << showComputationInfo << "\n";
    os << indent << "showIconBar = " << showIconBar << "\n";
    os << indent << "showMouseCoordinates = " << showMouseCoordinates << "\n";
    os << indent << "showRendererDiagnosis = " << showRendererDiagnosis << "\n";
    os << indent << "showRenderStateInfo = " << showRenderStateInfo << "\n";
    os << indent << "showRuler = " << showRuler << "\n";
    os << indent << "showScopes = " << showScopes << "\n";
    os << indent << "showWindow = " << showWindow << "\n";
    os << indent << "storeRenderWindowGeometry = " << storeRenderWindowGeometry << "\n";
    os << indent << "scope0:\n";
    (scope0).PrintMembers(os, indent + "  ");
    os << indent << "scope1:\n";
    (scope1).PrintMembers(os, indent + "  ");
    os << indent << "scope2:\n";
    (scope2).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsWindow& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsView
* @brief        Settings for view including camera, scene, window, and advanced options to setup a view or view window.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsView // AUTO: 
{
public: // AUTO: 
  VSettingsCamera camera;                         //!< AUTO: settings for camera like perspective, marker tracking or clipping plane
  VSettingsScene scene;                           //!< AUTO: settings which change scene representation, showing edges, faces or world basis
  VSettingsWindow window;                         //!< AUTO: visualization settings for window that are individual to each view

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsView()
  {
    backlink=nullptr;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    camera.Init(backlinkInit);
    scene.Init(backlinkInit);
    window.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsView" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "camera:\n";
    (camera).PrintMembers(os, indent + "  ");
    os << indent << "scene:\n";
    (scene).PrintMembers(os, indent + "  ");
    os << indent << "window:\n";
    (window).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsView& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsWindowDeprecated
* @brief        OpenGL Window and interaction settings for visualization; handle changes with care, as they might lead to unexpected results or crashes.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsWindowDeprecated // AUTO: 
{
private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsWindowDeprecated()
  {
    backlink=nullptr;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.alwaysOnTop
  void PySetAlwaysOnTop(const bool& alwaysOnTopInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.alwaysOnTop
  bool PyGetAlwaysOnTop() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.ignoreKeys
  void PySetIgnoreKeys(const bool& ignoreKeysInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.ignoreKeys
  bool PyGetIgnoreKeys() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.keyPressUserFunction
  void PySetKeyPressUserFunction(const std::function<bool(int, int, int)>& keyPressUserFunctionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.keyPressUserFunction
  std::function<bool(int, int, int)> PyGetKeyPressUserFunction() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.limitWindowToScreenSize
  void PySetLimitWindowToScreenSize(const bool& limitWindowToScreenSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.limitWindowToScreenSize
  bool PyGetLimitWindowToScreenSize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.maximize
  void PySetMaximize(const bool& maximizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.maximize
  bool PyGetMaximize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.reallyQuitTimeLimit
  void PySetReallyQuitTimeLimit(const Real& reallyQuitTimeLimitInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.reallyQuitTimeLimit
  Real PyGetReallyQuitTimeLimit() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.renderWindowSize
  void PySetRenderWindowSize(const std::array<Index,2>& renderWindowSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.renderWindowSize
  std::array<Index,2> PyGetRenderWindowSize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.showMouseCoordinates
  void PySetShowMouseCoordinates(const bool& showMouseCoordinatesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.showMouseCoordinates
  bool PyGetShowMouseCoordinates() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.showRenderStateInfo
  void PySetShowRenderStateInfo(const bool& showRenderStateInfoInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.showRenderStateInfo
  bool PyGetShowRenderStateInfo() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.showWindow
  void PySetShowWindow(const bool& showWindowInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.showWindow
  bool PyGetShowWindow() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use general.rendererStartupTimeout
  void PySetStartupTimeout(const Index& rendererStartupTimeoutInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use general.rendererStartupTimeout
  Index PyGetStartupTimeout() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsWindowDeprecated" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsWindowDeprecated& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsDialogs
* @brief        Settings related to dialogs (e.g., visualization settings dialog).
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsDialogs // AUTO: 
{
public: // AUTO: 
  float alphaTransparency;                        //!< AUTO: must be >= 0; alpha-transparency of dialogs; recommended range 0.7 (very transparent) - 1 (not transparent at all)
  bool alwaysTopmost;                             //!< AUTO: True: dialogs are always topmost (otherwise, they are sometimes hidden)
  float columnWidthName;                          //!< AUTO: must be >= 0; width of the name column of a settings dialog, as a fraction of the width of the dialog; the description column takes what the three columns leave
  float columnWidthType;                          //!< AUTO: must be >= 0; width of the type column of a settings dialog, as a fraction of the width of the dialog
  float columnWidthValue;                         //!< AUTO: must be >= 0; width of the value column of a settings dialog, as a fraction of the width of the dialog
  float fontScaling;                              //!< AUTO: must be >= 0; factor on the font of the dialogs, relative to the display scaling of the system (monitor scaling on Windows, fractional scaling on Linux), which the dialogs follow anyway; 0 = 1 (on MacOS a fixed factor for the settings tree); every widget of the dialogs takes it - text, buttons, edit fields and the settings tree
  bool multiThreadedDialogs;                      //!< AUTO: True: During dialogs, the OpenGL render windows will still get updates of changes in dialogs, etc., which may cause problems on some platforms or for some (complicated) models; False: changes of dialogs will take effect when dialogs are closed
  bool openTreeView;                              //!< AUTO: True: all sub-trees of the visusalization dialog are opened when opening the dialog; False: only some sub-trees are opened
  bool storeDialogPositions;                      //!< AUTO: True: a dialog stores its size and position in `~/.exudyn/config.json` when it closes, so that the next dialog of the same kind starts with them. A geometry that IS stored - by this flag, by the store button of the settings dialog, or by a script - is used whenever such a dialog opens, whatever this flag says: the size always, the position only if the window would still be reachable on the current screen. See Section [](#sec-usersettings)

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsDialogs()
  {
    backlink=nullptr;
    alphaTransparency = 0.94f;
    alwaysTopmost = true;
    columnWidthName = 0.31f;
    columnWidthType = 0.11f;
    columnWidthValue = 0.18f;
    fontScaling = 0.f;
    multiThreadedDialogs = true;
    openTreeView = false;
    storeDialogPositions = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use dialogs.fontScaling
  void PySetFontScalingMacOS(const float& fontScalingInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use dialogs.fontScaling
  float PyGetFontScalingMacOS() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsDialogs" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "alphaTransparency = " << alphaTransparency << "\n";
    os << indent << "alwaysTopmost = " << alwaysTopmost << "\n";
    os << indent << "columnWidthName = " << columnWidthName << "\n";
    os << indent << "columnWidthType = " << columnWidthType << "\n";
    os << indent << "columnWidthValue = " << columnWidthValue << "\n";
    os << indent << "fontScaling = " << fontScaling << "\n";
    os << indent << "multiThreadedDialogs = " << multiThreadedDialogs << "\n";
    os << indent << "openTreeView = " << openTreeView << "\n";
    os << indent << "storeDialogPositions = " << storeDialogPositions << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsDialogs& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsMaterial
* @brief        A material of the raytracer: the colors of a face, its highlights (Phong), reflection, transparency with refraction and emission; the modern renderer uses them without the mirror image of the scene, roughness and refraction, the OpenGL 1.x renderer does not use them. A face selects a material by the fourth value of its color, 1000 + the index of the material; how, and what each property does, is described in [](#sec-raytracer-materials). The ten predefined materials are raytracer.material0 to material9, whose values are listed in [](#sec-vsettingsraytracer); `SC.renderer.materials` holds them and further ones, see [](#sec-graphicsmateriallist).
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsMaterial // AUTO: 
{
public: // AUTO: 
  float alpha;                                    //!< AUTO: must be >= 0; opacity of the material, which replaces the alpha value of the color: 1 opaque, 0 fully transparent; a ray through a transparent face is traced further, up to raytracer.maxTransparencyDepth faces, and a shadow lets light through in proportion to 1 - alpha; costs one more ray per transparent face
  Float3 baseColor;                               //!< AUTO: RGB color of the faces of this material whose color has the red value -1, e.g. `graphics.material.steel`; changing it changes the color of all these faces; the OpenGL 1.x renderer draws such faces black
  Float3 emission;                                //!< AUTO: RGB color that the faces of this material add by themselves, independent of the lights, e.g. for a lamp; it does not light other faces
  float ior;                                      //!< AUTO: must be >= 0; index of refraction of a transparent material (alpha < 1): 1 lets the rays pass straight, 1.5 is glass; a ray enters at a face whose normal points against it and leaves at a face whose normal points along it, so a closed body needs outward normals
  std::string name;                               //!< AUTO: the name of the material, by which `SC.renderer.materials.Get(name)` and `Set(name, material)` find it
  float reflectivity;                             //!< AUTO: must be >= 0; share of the reflected color in the color of a face, in [0,1]: 0 no reflection (rubber), 1 a perfect mirror; a reflected ray is traced up to raytracer.maxReflectionDepth times, and a ray that hits nothing takes raytracer.advanced.backgroundColorReflections; costs one more ray per reflecting pixel
  float roughness;                                //!< AUTO: must be >= 0; the blur of the reflections of a reflective material, as the angular radius in radians of the cone over which the reflected rays spread, e.g. 0.02 for polished and 0.1 for brushed metal; 0 gives sharp, mirror-like reflections; for the faces seen directly, the raytracer traces raytracer.reflectionSamples rays per pixel, which multiplies the cost of their reflections
  float shininess;                                //!< AUTO: must be >= 0; exponent of the highlights (Phong), at least 1: below 5 broad and dull, above 50 small and sharp highlights
  Float3 specular;                                //!< AUTO: RGB color of the highlights (Phong), multiplied by the specular value of each light

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsMaterial()
  {
    backlink=nullptr;
    alpha = 1.f;
    baseColor = Float3({0.5f,0.5f,0.5f});
    emission = Float3({0.f,0.f,0.f});
    ior = 1.f;
    name = "undefined";
    reflectivity = 0.f;
    roughness = 0.f;
    shininess = 32.f;
    specular = Float3({0.5f,0.5f,0.5f});
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsMaterial" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "alpha = " << alpha << "\n";
    os << indent << "baseColor = " << baseColor << "\n";
    os << indent << "emission = " << emission << "\n";
    os << indent << "ior = " << ior << "\n";
    os << indent << "name = " << name << "\n";
    os << indent << "reflectivity = " << reflectivity << "\n";
    os << indent << "roughness = " << roughness << "\n";
    os << indent << "shininess = " << shininess << "\n";
    os << indent << "specular = " << specular << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsMaterial& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsRaytracerAdvanced
* @brief        Advanced settings of the raytracer: the shadow map of soft shadows, savings of shadow rays, the distribution of the work over the threads, and colors for special cases; see [](#sec-raytracer-quality).
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsRaytracerAdvanced // AUTO: 
{
public: // AUTO: 
  Index adaptiveShadowSamples;                    //!< AUTO: must be >= 0; if lightRadiusVariations is larger, this number of the samples of a light is traced first for each hit, the innermost and the outermost ones of its disk; if they agree (fully lit or fully in shadow), the other samples take their value without being traced, which saves most of the cost of soft shadows away from their edges; 0 traces all samples; details of a shadow smaller than the spacing of these samples may be missed; range=0..256
  Float4 backFaceColor;                           //!< AUTO: if the alpha (fourth) value is > 0: faces seen from their back - whose normals point away from the camera, e.g. the inward normals of a closed body - are drawn in this RGB color, without light, by the raytracer and the modern renderer, to check the orientation of the normals of imported meshes, as the one-sided lighting of OpenGL (openGL.advanced.lightModelTwoSide = False) shows them dark; 0: drawn as the front
  Float4 backgroundColorReflections;              //!< AUTO: RGBA color of the background seen in reflections and through the last transparent face, also when maxReflectionDepth is reached; the background of the image (general.backgroundColor) is often black or white, which would make reflective objects black or very light, as the scenes are usually not inside a closed room
  float minimumShadowWeight;                      //!< AUTO: must be >= 0; a hit of a reflected or refracted ray casts its shadow rays only if the weight of the ray, its share in the color of the pixel (the product of the reflectivities, 1 - alpha of the transparent faces, divided by the number of rays of a blurred reflection), is at least this value; otherwise it is lit; e.g. 0.2 saves the shadow rays of weak reflections, such as of a floor of reflectivity 0.12, at the cost of their missing shadows; 0 casts all shadow rays; the visible surfaces always cast theirs
  Index searchTreeFactor;                         //!< AUTO: must be > 0; multiplies the number of the cells of the search tree, the grid over the scene by which a ray finds the faces it may hit; a larger factor can be faster for scenes with many small faces in a part of a large scene; range=1..128
  Index shadowScalingFactor;                      //!< AUTO: must be >= 0; if a light casts soft shadows (lightRadius > 0, raytracer.lightRadiusVariations > 1), its shadows are computed on a shadow map of the resolution of the window divided by this factor, smoothed (shadowSmoothingSteps) and interpolated to the pixels; the map is used only if shadowScalingFactor x raytracer.multiSampling > 1: with 0, or with 1 and multiSampling = 1, every pixel takes its own samples, without smoothing, which gives grainy soft shadows at about twice the time of the default 3; 2 gives sharper edges of shadows than 3 at about 20 \% more time; larger values blur small shadows; range=0..16
  Index shadowSmoothingSteps;                     //!< AUTO: must be >= 0; number of smoothing passes over the shadow map of soft shadows (see shadowScalingFactor): each averages the neighbours of similar depth, so that a shadow does not spread across the silhouette of an object, and the pixels interpolate the values of similar depth; 2 to 3 remove the grain of 13 samples (lightRadiusVariations), more passes gain nothing; no effect without a shadow map; range=0..32
  bool showText;                                  //!< AUTO: True: the raytracer draws the texts of the scene (status text, node and object numbers, ..., as the other settings ask for them); False: no text at all in raytraced images
  Index tilesPerThread;                           //!< AUTO: must be > 0; the image is split into numberOfThreads x tilesPerThread tiles, which the threads take one after the other, so that the expensive parts of an image are shared by all threads
  float zBiasLines;                               //!< AUTO: lines and edges are drawn by this distance in front of the faces, relative to the size of the scene, so that they are not hidden by the faces they lie on

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsRaytracerAdvanced()
  {
    backlink=nullptr;
    adaptiveShadowSamples = 6;
    backFaceColor = Float4({0.f,0.f,0.f,0.f});
    backgroundColorReflections = Float4({0.4f,0.4f,0.4f,1.f});
    minimumShadowWeight = 0.f;
    searchTreeFactor = 1;
    shadowScalingFactor = 3;
    shadowSmoothingSteps = 3;
    showText = true;
    tilesPerThread = 12;
    zBiasLines = 0.001f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsRaytracerAdvanced" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "adaptiveShadowSamples = " << adaptiveShadowSamples << "\n";
    os << indent << "backFaceColor = " << backFaceColor << "\n";
    os << indent << "backgroundColorReflections = " << backgroundColorReflections << "\n";
    os << indent << "minimumShadowWeight = " << minimumShadowWeight << "\n";
    os << indent << "searchTreeFactor = " << searchTreeFactor << "\n";
    os << indent << "shadowScalingFactor = " << shadowScalingFactor << "\n";
    os << indent << "shadowSmoothingSteps = " << shadowSmoothingSteps << "\n";
    os << indent << "showText = " << showText << "\n";
    os << indent << "tilesPerThread = " << tilesPerThread << "\n";
    os << indent << "zBiasLines = " << zBiasLines << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsRaytracerAdvanced& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsRaytracer
* @brief        Settings of the raytracer, the renderer on the CPU that draws a view with shadows, soft shadows, sharp and blurred reflections, transparency with refraction, emission and fog, through the materials of the faces. It is switched on per view by view0.camera.useRaytracer, and `SC.renderer.RedrawAndGetImage(useRaytracer=True)` gives an image without any window. The lights and their shadows, the ambient light, the background, the line width and the clipping plane are taken from the OpenGL, general and view settings. An image takes from a fraction of a second to seconds: start with a small window. See [](#sec-overview-basics-raytracing), and [](#sec-raytracer-quality) for the cost of each setting.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsRaytracer // AUTO: 
{
public: // AUTO: 
  VSettingsRaytracerAdvanced advanced;            //!< AUTO: advanced settings of the raytracer: the shadow map, savings of shadow rays, threads, and colors for special cases
  VSettingsMaterial material0;                    //!< AUTO: material 0, selected by the color `graphics.material.default` or the index `graphics.material.indexDefault`
  VSettingsMaterial material1;                    //!< AUTO: material 1, selected by the color `graphics.material.matt` or the index `graphics.material.indexMatt`
  VSettingsMaterial material2;                    //!< AUTO: material 2, selected by the color `graphics.material.steel` or the index `graphics.material.indexSteel`
  VSettingsMaterial material3;                    //!< AUTO: material 3, selected by the color `graphics.material.plastic` or the index `graphics.material.indexPlastic`
  VSettingsMaterial material4;                    //!< AUTO: material 4, selected by the color `graphics.material.chrome` or the index `graphics.material.indexChrome`
  VSettingsMaterial material5;                    //!< AUTO: material 5, selected by the color `graphics.material.shiny` or the index `graphics.material.indexShiny`
  VSettingsMaterial material6;                    //!< AUTO: material 6, selected by the color `graphics.material.transparent` or the index `graphics.material.indexTransparent`
  VSettingsMaterial material7;                    //!< AUTO: material 7, selected by the color `graphics.material.glass` or the index `graphics.material.indexGlass`
  VSettingsMaterial material8;                    //!< AUTO: material 8, selected by the color `graphics.material.mirror` or the index `graphics.material.indexMirror`
  VSettingsMaterial material9;                    //!< AUTO: material 9, selected by the color `graphics.material.emission` or the index `graphics.material.indexEmission`
  Float4 globalFogColor;                          //!< AUTO: RGBA color of the fog, see globalFogDensity
  float globalFogDensity;                         //!< AUTO: must be >= 0; density of an exponential fog, relative to the size of the scene: a face at the distance d is mixed with globalFogColor by the factor exp(-globalFogDensity d / D), D the diameter of the scene; 0 switches the fog off; it becomes visible from about 1; the modern renderer draws the same fog
  Index imageSizeFactor;                          //!< AUTO: must be > 0; renders the image smaller by this factor in each direction, which is faster (2: 4 times fewer rays), e.g. while adjusting a scene; `SC.renderer.RedrawAndGetImage` then returns the smaller image; range=1..16
  bool keepWindowActive;                          //!< AUTO: special flag, handle with care; True: the raytracer lets the render window process its events during long images (> 2 seconds), as otherwise the window may time out before the image is finished
  Index lightRadiusVariations;                    //!< AUTO: must be > 0; the number of samples of each light with a lightRadius > 0 (openGL.light0.lightRadius, ...), which gives soft shadows on the faces seen directly; 1 gives hard shadows; the samples lie on a spiral over the disk of the light, rotated from hit to hit, so few samples give grain, which the shadow map smooths (advanced.shadowScalingFactor, advanced.shadowSmoothingSteps); the default 12 gives blurred shadows with the default smoothing, 31 for a little more detail at about 10 \% more time; the samples are traced at the edges of shadows only (advanced.adaptiveShadowSamples); the modern renderer draws soft shadows if this value is > 1, with its own samples; range=1..256
  Index maxReflectionDepth;                       //!< AUTO: must be >= 0; maximum number of reflections traced for one ray, range=0..32; each transparent face passed counts as well; 2 to 4 suffice usually, more cost time where mirrors face each other
  Index maxTransparencyDepth;                     //!< AUTO: must be >= 0; maximum number of transparent faces a ray passes, range=0..32; a ray through a closed body passes two faces, so 2 shows the background through one body; each reflection counts as well; beyond it, the face is drawn opaque
  Index multiSampling;                            //!< AUTO: must be > 0; anti-aliasing: each pixel is the mean of multiSampling x multiSampling rays, which smooths edges, lines and text, and the grain of soft shadows and blurred reflections; the cost grows with its square (3: 9 times); range=1..4; this is the setting of the raytracer, not openGL.multiSampling
  Index numberOfThreads;                          //!< AUTO: must be >= 0; Number of CPU-threads (max: 256) used by the raytracer; 0: the number of logical processors of the computer, which is the fastest choice in general; the threads belong to the raytracer alone, so it renders in parallel also while a solver runs and from the renderer thread
  Index reflectionSamples;                        //!< AUTO: must be > 0; the number of reflected rays per pixel on a surface whose material has a roughness > 0, spread over its cone for blurred reflections (only for the faces seen directly; a reflection in a reflection is sharp); 1 turns the blur off and gives sharp reflections at the cost of one ray; fewer rays are faster in proportion but grainy: 2 to 3 suffice for a roughness up to about 0.02, or with multiSampling = 2; range=1..256
  Index verbose;                                  //!< AUTO: 1: print the times and counters of each image; 2 and higher: further debug information

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsRaytracer()
  {
    backlink=nullptr;
    globalFogColor = Float4({0.5f,0.5f,0.5f,1.f});
    globalFogDensity = 0.;
    imageSizeFactor = 1;
    keepWindowActive = false;
    lightRadiusVariations = 12;
    maxReflectionDepth = 2;
    maxTransparencyDepth = 2;
    multiSampling = 1;
    numberOfThreads = 0;
    reflectionSamples = 8;
    verbose = 0;
    material0.name = "default";
    material0.baseColor = Float3({0.4f,0.4f,0.9f});
    material0.specular = Float3({0.6f,0.6f,0.6f});
    material1.name = "matt";
    material1.baseColor = Float3({0.f,1.f,0.f});
    material1.specular = Float3({0.3f,0.3f,0.3f});
    material1.shininess = 5.f;
    material2.name = "steel";
    material2.baseColor = Float3({0.6f,0.6f,0.6f});
    material2.specular = Float3({0.3f,0.33f,0.4f});
    material2.shininess = 25.f;
    material2.reflectivity = 0.1f;
    material3.name = "plastic";
    material3.baseColor = Float3({1.f,0.f,0.f});
    material3.specular = Float3({0.4f,0.45f,0.45f});
    material3.shininess = 20.f;
    material3.reflectivity = 0.1f;
    material4.name = "chrome";
    material4.baseColor = Float3({0.75f,0.75f,0.75f});
    material4.specular = Float3({0.6f,0.62f,0.67f});
    material4.shininess = 60.f;
    material4.reflectivity = 0.25f;
    material5.name = "shiny";
    material5.baseColor = Float3({1.f,0.5f,0.f});
    material5.specular = Float3({0.7f,0.65f,0.7f});
    material5.shininess = 100.f;
    material5.reflectivity = 0.5f;
    material6.name = "transparent";
    material6.baseColor = Float3({0.75f,0.75f,0.75f});
    material6.specular = Float3({0.4f,0.4f,0.45f});
    material6.shininess = 20.f;
    material6.ior = 1.05f;
    material6.alpha = 0.3f;
    material7.name = "glass";
    material7.baseColor = Float3({0.8f,0.8f,0.8f});
    material7.specular = Float3({0.6f,0.68f,0.63f});
    material7.shininess = 50.f;
    material7.reflectivity = 0.6f;
    material7.ior = 1.5f;
    material7.alpha = 0.15f;
    material8.name = "mirror";
    material8.baseColor = Float3({0.8f,0.8f,0.8f});
    material8.specular = Float3({0.4f,0.4f,0.4f});
    material8.shininess = 50.f;
    material8.reflectivity = 0.8f;
    material9.name = "emission";
    material9.baseColor = Float3({0.85f,0.85f,0.7f});
    material9.specular = Float3({0.6f,0.6f,0.6f});
    material9.shininess = 20.f;
    material9.emission = Float3({0.8f,0.8f,0.7f});
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    advanced.Init(backlinkInit);
    material0.Init(backlinkInit);
    material1.Init(backlinkInit);
    material2.Init(backlinkInit);
    material3.Init(backlinkInit);
    material4.Init(backlinkInit);
    material5.Init(backlinkInit);
    material6.Init(backlinkInit);
    material7.Init(backlinkInit);
    material8.Init(backlinkInit);
    material9.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.lightModelAmbient
  void PySetAmbientLightColor(const std::array<float,4>& lightModelAmbientInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.lightModelAmbient
  std::array<float,4> PyGetAmbientLightColor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.backgroundColorReflections
  void PySetBackgroundColorReflections(const std::array<float,4>& backgroundColorReflectionsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.backgroundColorReflections
  std::array<float,4> PyGetBackgroundColorReflections() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.useRaytracer
  void PySetEnable(const bool& useRaytracerInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.useRaytracer
  bool PyGetEnable() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.lightRadius
  void PySetLightRadius(const float& lightRadiusInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.lightRadius
  float PyGetLightRadius() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.searchTreeFactor
  void PySetSearchTreeFactor(const Index& searchTreeFactorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.searchTreeFactor
  Index PyGetSearchTreeFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.shadowScalingFactor
  void PySetShadowScalingFactor(const Index& shadowScalingFactorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.shadowScalingFactor
  Index PyGetShadowScalingFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.shadowSmoothingSteps
  void PySetShadowSmoothingSteps(const Index& shadowSmoothingStepsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.shadowSmoothingSteps
  Index PyGetShadowSmoothingSteps() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.showText
  void PySetShowText(const bool& showTextInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.showText
  bool PyGetShowText() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.tilesPerThread
  void PySetTilesPerThread(const Index& tilesPerThreadInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.tilesPerThread
  Index PyGetTilesPerThread() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use raytracer.advanced.zBiasLines
  void PySetZBiasLines(const float& zBiasLinesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use raytracer.advanced.zBiasLines
  float PyGetZBiasLines() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummy
  void PySetZOffsetCamera(const float& dummyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummy
  float PyGetZOffsetCamera() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsRaytracer" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "globalFogColor = " << globalFogColor << "\n";
    os << indent << "globalFogDensity = " << globalFogDensity << "\n";
    os << indent << "imageSizeFactor = " << imageSizeFactor << "\n";
    os << indent << "keepWindowActive = " << keepWindowActive << "\n";
    os << indent << "lightRadiusVariations = " << lightRadiusVariations << "\n";
    os << indent << "maxReflectionDepth = " << maxReflectionDepth << "\n";
    os << indent << "maxTransparencyDepth = " << maxTransparencyDepth << "\n";
    os << indent << "multiSampling = " << multiSampling << "\n";
    os << indent << "numberOfThreads = " << numberOfThreads << "\n";
    os << indent << "reflectionSamples = " << reflectionSamples << "\n";
    os << indent << "verbose = " << verbose << "\n";
    os << indent << "advanced:\n";
    (advanced).PrintMembers(os, indent + "  ");
    os << indent << "material0:\n";
    (material0).PrintMembers(os, indent + "  ");
    os << indent << "material1:\n";
    (material1).PrintMembers(os, indent + "  ");
    os << indent << "material2:\n";
    (material2).PrintMembers(os, indent + "  ");
    os << indent << "material3:\n";
    (material3).PrintMembers(os, indent + "  ");
    os << indent << "material4:\n";
    (material4).PrintMembers(os, indent + "  ");
    os << indent << "material5:\n";
    (material5).PrintMembers(os, indent + "  ");
    os << indent << "material6:\n";
    (material6).PrintMembers(os, indent + "  ");
    os << indent << "material7:\n";
    (material7).PrintMembers(os, indent + "  ");
    os << indent << "material8:\n";
    (material8).PrintMembers(os, indent + "  ");
    os << indent << "material9:\n";
    (material9).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsRaytracer& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsOpenGLAdvanced
* @brief        Advanced settings for openGL.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsOpenGLAdvanced // AUTO: 
{
public: // AUTO: 
  Float4 clippingPlaneColor;                      //!< AUTO: RGBA color for clipping plane; if alpha-channel is 0, the cutting plane is not drawn; if alpha-channel is 1, the clippingPlaneColor is used; if alpha-channel is 2, the color of the object interior is used as clipping plane color (which may look strange in case of object-in-object); see also view.camera for clipping plane options
  Index curvedTriangleContourMinTiling;           //!< AUTO: must be >= 0; minimum number of subdivisions per edge of a 6-node (curved) triangle or quadratic line with a contour color, at most curvedTriangleMaxTiling, so that the value of a flat quadratic element is not drawn as one flat triangle; 1 subdivides them by their curvature only, as the others; see curvedTriangleTilingAngle
  Index curvedTriangleMaxTiling;                  //!< AUTO: must be >= 0; maximum number of subdivisions per edge of a 6-node (curved) triangle or quadratic line; see curvedTriangleTilingAngle
  float curvedTriangleTilingAngle;                //!< AUTO: must be >= 0; 6-node (curved) triangles of a TriangleList (key triangles6) are drawn as flat triangles, split when they are drawn: each edge is subdivided until the angle between its end tangents, and between the given normals of its nodes, falls below this angle (in degrees), at most curvedTriangleMaxTiling times, and the inside follows its three edges - 15 degrees give 24 segments around a full cylinder, and a surface curved in one direction is not subdivided along the other; 0 draws each as 1 flat triangle; used by the raytracer as well
  bool depthSorting;                              //!< AUTO: OpenGL renderer: True (slower) sorts the triangles by their depth to remove the artifacts of transparency, which works if the triangles do not intersect or come close (refine the triangle meshes); False: no sorting (faster); the modern renderer always sorts the transparent faces and ignores this flag
  bool enableLighting;                            //!< AUTO: generally enable lighting (otherwise, colors of objects are used); OpenGL: glEnable(GL_LIGHTING)
  Float4 faceNormalsColor;                        //!< AUTO: global RGBA color for face normals
  Float3 initialCenterPoint;                      //!< AUTO: the point at the center of the view at renderer startup, in the coordinates of the view, which initialModelRotation turns: a point p of the model is at the center with initialCenterPoint = R.T @ p, R = initialModelRotation; overwritten if autoFitScene = True; only used in case that modelCentricView=True
  float initialMaxSceneSize;                      //!< AUTO: must be > 0; initial maximum scene size (auto: diagonal of cube with maximum scene coordinates); used for 'zoom all' functionality and for visibility of objects; overwritten if autoFitScene = True
  StdArray33F initialModelRotation;               //!< AUTO: initial model rotation matrix for OpenGl; in python use e.g.: initialModelRotation=[[1,0,0],[0,1,0],[0,0,1]]; the transpose of the rotation matrix of the rotationVector of renderer.SetModelView; only used in case that modelCentricView=True
  float initialZoom;                              //!< AUTO: must be >= 0; initial zoom of scene, half the visible height of the view; overwritten/ignored if autoFitScene = True
  bool lightModelLocalViewer;                     //!< AUTO: True: the camera origin is used to compute shininess effects (more realistic); maps to OpenGL glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER,...)
  bool lightModelTwoSide;                         //!< AUTO: enlighten also backside of object; may cause problems on some graphics cards and lead to slower performance; maps to OpenGL glLightModeli(GL_LIGHT_MODEL_TWO_SIDE,...)
  bool lineSmooth;                                //!< AUTO: draw the lines smooth: the modern renderer fades out their edges over one pixel, the OpenGL renderer uses GL_LINE_SMOOTH
  float polygonOffset;                            //!< AUTO: general polygon offset for polygons, except for shadows; use this parameter to draw polygons behind lines to reduce artifacts for very large or small models
  bool shadeModelSmooth;                          //!< AUTO: True: turn on smoothing for shaders, which uses vertex normals to smooth surfaces
  Index shadowMapResolution;                      //!< AUTO: must be > 0; the modern renderer (exudyn.special.renderer.useModern) draws the shadow of a light with light*.shadow > 0 from a shadow map of up to 3 cascades of this many pixels in each direction (at most 4096), which cover the part of the scene the view sees, split along the depth of the view, so that zooming in sharpens the shadows and the near shadows are as sharp as the far ones; a larger map gives sharper shadow edges and costs 12 bytes per pixel and light on the graphics card; the value is rounded to the nearest multiple of 256 in 256..4096, the sizes on which the soft shadows of light*.lightRadius work; the OpenGL renderer draws shadow volumes and ignores this setting
  float shadowPolygonOffset;                      //!< AUTO: must be > 0; the offset of the shadow volumes of the OpenGL 1.x renderer, in 10 times the depth resolution, the same at every size of the scene; increase it against shadows of a face on itself, reduce it if a shadow starts detached from a thin body; handle with care
  bool showBoundingBox;                           //!< AUTO: show scene bounding box (red), as available in renderState.boundingBox; NOTE that the bounding box is only updated with ZoomAll or at startup; this is a debug flag and it may show reasongs for strange ZoomAll behavior, as ZoomAll should zoom to the bounding box; does only work for perspective=0
  Float4 vertexNormalsColor;                      //!< AUTO: global RGBA color for vertex normals

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsOpenGLAdvanced()
  {
    backlink=nullptr;
    clippingPlaneColor = Float4({0.7f,0.5f,0.5f,0.f});
    curvedTriangleContourMinTiling = 4;
    curvedTriangleMaxTiling = 8;
    curvedTriangleTilingAngle = 15.f;
    depthSorting = false;
    enableLighting = true;
    faceNormalsColor = Float4({0.8f,0.2f,0.2f,1.f});
    initialCenterPoint = Float3({0.f,0.f,0.f});
    initialMaxSceneSize = 1.f;
    initialModelRotation = EXUmath::Matrix3DFToStdArray33(Matrix3DF(3,3,{1.f,0.f,0.f, 0.f,1.f,0.f, 0.f,0.f,1.f}));
    initialZoom = 1.f;
    lightModelLocalViewer = false;
    lightModelTwoSide = false;
    lineSmooth = true;
    polygonOffset = 0.05f;
    shadeModelSmooth = true;
    shadowMapResolution = 2048;
    shadowPolygonOffset = 0.1f;
    showBoundingBox = false;
    vertexNormalsColor = Float4({0.8f,0.2f,0.2f,1.f});
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummyBool
  void PySetTextLineSmooth(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummyBool
  bool PyGetTextLineSmooth() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummy
  void PySetTextLineWidth(const float& dummyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummy
  float PyGetTextLineWidth() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsOpenGLAdvanced" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "clippingPlaneColor = " << clippingPlaneColor << "\n";
    os << indent << "curvedTriangleContourMinTiling = " << curvedTriangleContourMinTiling << "\n";
    os << indent << "curvedTriangleMaxTiling = " << curvedTriangleMaxTiling << "\n";
    os << indent << "curvedTriangleTilingAngle = " << curvedTriangleTilingAngle << "\n";
    os << indent << "depthSorting = " << depthSorting << "\n";
    os << indent << "enableLighting = " << enableLighting << "\n";
    os << indent << "faceNormalsColor = " << faceNormalsColor << "\n";
    os << indent << "initialCenterPoint = " << initialCenterPoint << "\n";
    os << indent << "initialMaxSceneSize = " << initialMaxSceneSize << "\n";
#ifndef __APPLE__
    os << indent << "initialModelRotation = " << Matrix3DF(initialModelRotation) << "\n";
#endif
    os << indent << "initialZoom = " << initialZoom << "\n";
    os << indent << "lightModelLocalViewer = " << lightModelLocalViewer << "\n";
    os << indent << "lightModelTwoSide = " << lightModelTwoSide << "\n";
    os << indent << "lineSmooth = " << lineSmooth << "\n";
    os << indent << "polygonOffset = " << polygonOffset << "\n";
    os << indent << "shadeModelSmooth = " << shadeModelSmooth << "\n";
    os << indent << "shadowMapResolution = " << shadowMapResolution << "\n";
    os << indent << "shadowPolygonOffset = " << shadowPolygonOffset << "\n";
    os << indent << "showBoundingBox = " << showBoundingBox << "\n";
    os << indent << "vertexNormalsColor = " << vertexNormalsColor << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsOpenGLAdvanced& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsLight
* @brief        Settings for lights.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsLight // AUTO: 
{
public: // AUTO: 
  float constantAttenuation;                      //!< AUTO: constant attenuation coefficient of this light, this is a constant factor that attenuates the light source; attenuation factor = 1/(kc +kl*d + kq*d*d); (kc,kl,kq)=(1,0,0) means no attenuation; only used for lights, where last component of light position is 1
  float diffuse;                                  //!< AUTO: diffuse value of this light
  bool enable;                                    //!< AUTO: turn this light on or off; the four lights light0 to light3 of visualizationSettings.openGL are OpenGL GL_LIGHT0 to GL_LIGHT3, and each of them can cast a shadow - see shadow below
  float lightRadius;                              //!< AUTO: radius of the light for soft shadows, used by the raytracer and the modern renderer: if raytracer.lightRadiusVariations>1, this value defines the radius of the light, converting point lights into distributed lights (slower); for a directional light (4th component of position 0), it is the angular radius in radians, e.g. 0.0047 for the sun; the modern renderer draws the penumbra of this size from the shadow map (shadow > 0), the OpenGL 1.x renderer draws hard shadows
  float linearAttenuation;                        //!< AUTO: linear attenuation coefficient of this light, this is a linear factor for attenuation of the light source with distance
  Float4 position;                                //!< AUTO: 4D position vector of this light; the 4th value should be 0 for directional lights that are (almost) infinitely far away, like the sun, but 1 for position-based lights (and for the attenuation factor to be computed); if this light casts a shadow, its position decides where the shadow falls, so it has to be at a reasonable place for the scene; see opengl manuals
  float quadraticAttenuation;                     //!< AUTO: quadratic attenuation coefficient of this light, this is a quadratic factor for attenuation of the light source with distance
  float shadow;                                   //!< AUTO: must be >= 0; in OpenGL renderer, the shadow parameter \f$\in [0 ... 1]\f$ prescribes the amount of shadow of this light that is added to the scene, using its position (or only its direction); every light can cast a shadow and the effects accumulate; if this parameter is different from 0, rendering of triangles becomes approx. 5 times more expensive, so take care in case of complex scenes; for complex object, such as spheres with fine resolution or for particle systems, the present approach has limitations and leads to artifacts and unrealistic shadows; for raytracer, shadow is included by a physics-based model for each light if shadow>0, accumulating effects of each light source; the openGL renderer computes shadows with shadow volumes and approximates a directional light by enlarging its direction to a multiple of maxSceneSize, while the raytracer uses the direction itself
  float specular;                                 //!< AUTO: specular value of this light
  bool useCameraFrame;                            //!< AUTO: set False to set light positions and directions relative to model frame; True: lights are in camera frame, not following the visual transformations; this was True up to Exudyn 1.9.174

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsLight()
  {
    backlink=nullptr;
    constantAttenuation = 1.f;
    diffuse = 0.5f;
    enable = true;
    lightRadius = 0.1f;
    linearAttenuation = 0.f;
    position = Float4({2.f,2.f,10.f,0.f});
    quadraticAttenuation = 0.f;
    shadow = 0.f;
    specular = 0.5f;
    useCameraFrame = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsLight" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "constantAttenuation = " << constantAttenuation << "\n";
    os << indent << "diffuse = " << diffuse << "\n";
    os << indent << "enable = " << enable << "\n";
    os << indent << "lightRadius = " << lightRadius << "\n";
    os << indent << "linearAttenuation = " << linearAttenuation << "\n";
    os << indent << "position = " << position << "\n";
    os << indent << "quadraticAttenuation = " << quadraticAttenuation << "\n";
    os << indent << "shadow = " << shadow << "\n";
    os << indent << "specular = " << specular << "\n";
    os << indent << "useCameraFrame = " << useCameraFrame << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsLight& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsOpenGL
* @brief        OpenGL settings for 2D and 3D rendering - with many settings also used for raytracer. For further details and backgrounds also see OpenGL 1.3 functionality on the web.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsOpenGL // AUTO: 
{
public: // AUTO: 
  VSettingsOpenGLAdvanced advanced;               //!< AUTO: advanced settings for openGL
  VSettingsLight light0;                          //!< AUTO: settings for light0 and shadow
  VSettingsLight light1;                          //!< AUTO: settings for light1 and shadow
  VSettingsLight light2;                          //!< AUTO: settings for light2 and shadow
  VSettingsLight light3;                          //!< AUTO: settings for light3 and shadow
  bool drawFaceNormals;                           //!< AUTO: draws triangle normals, e.g. at center of triangles; used for debugging of faces
  float drawNormalsLength;                        //!< AUTO: must be > 0; length of normals; used for debugging
  bool drawVertexNormals;                         //!< AUTO: draws vertex normals; used for debugging
  Float4 faceEdgesColor;                          //!< AUTO: global RGBA color for face edges
  float faceTransparencyGlobal;                   //!< AUTO: must be >= 0; in case that facesTransparent=True this represents the max alpha-transparency
  Float4 lightModelAmbient;                       //!< AUTO: global ambient light (needed for faces that are close to orthogonal to light or faces in shadow region); maps to OpenGL glLightModeli(GL_LIGHT_MODEL_AMBIENT,[r,g,b,a]); also used by raytracer
  float lineWidth;                                //!< AUTO: must be >= 0; width in pixels of the lines, circles, points and edges of the scene
  float materialShininess;                        //!< AUTO: shininess of material
  Float4 materialSpecular;                        //!< AUTO: RGBA specular color of material
  Index multiSampling;                            //!< AUTO: must be > 0; NOTE: this parameter must be set before starting renderer; later changes are not affecting visualization; multi sampling turned off (<=1) or turned on to given values (2, 3, 4, 8 or 16); increases the graphics buffers and might crash due to graphics card memory limitations; only works if supported by hardware; if it does not work, try to change 3D graphics hardware settings!
  bool showTextures;                              //!< AUTO: True: the triangles of a TriangleList with a texture are drawn with it, by OpenGL and by the raytracer; False: with the colors of their points
  float zMaxSceneFactor;                          //!< AUTO: must be > 0; factor multiplied with maxSceneSize to avoid clipping of modelview; larger values reduce clipping of near or far objects, but may lead to artifacts (so-called Z-fighting)
  float dummy;                                    //!< AUTO: unused dummy variable, used to redirect deprecated values
  bool dummyBool;                                 //!< AUTO: unused dummy variable, used to redirect deprecated bool values

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsOpenGL()
  {
    backlink=nullptr;
    drawFaceNormals = false;
    drawNormalsLength = 0.1f;
    drawVertexNormals = false;
    dummy = 0.f;
    dummyBool = false;
    faceEdgesColor = Float4({0.2f,0.2f,0.2f,1.f});
    faceTransparencyGlobal = 0.4f;
    lightModelAmbient = Float4({0.4f,0.4f,0.4f,1.f});
    lineWidth = 1.f;
    materialShininess = 32.f;
    materialSpecular = Float4({0.6f,0.6f,0.6f,1.f});
    multiSampling = 1;
    showTextures = true;
    zMaxSceneFactor = 2.f;
    light1.diffuse = 0.25f;
    light1.specular = 0.25f;
    light1.position = Float4({2.f,2.f,-10.f,0.f});
    light2.diffuse = 0.2f;
    light2.specular = 0.2f;
    light2.enable = false;
    light3.diffuse = 0.2f;
    light3.specular = 0.2f;
    light3.enable = false;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    advanced.Init(backlinkInit);
    light0.Init(backlinkInit);
    light1.Init(backlinkInit);
    light2.Init(backlinkInit);
    light3.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.clippingPlaneColor
  void PySetClippingPlaneColor(const std::array<float,4>& clippingPlaneColorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.clippingPlaneColor
  std::array<float,4> PyGetClippingPlaneColor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.clippingPlaneDistance
  void PySetClippingPlaneDistance(const float& clippingPlaneDistanceInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.clippingPlaneDistance
  float PyGetClippingPlaneDistance() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.clippingPlaneNormal
  void PySetClippingPlaneNormal(const std::array<float,3>& clippingPlaneNormalInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.clippingPlaneNormal
  std::array<float,3> PyGetClippingPlaneNormal() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.depthSorting
  void PySetDepthSorting(const bool& depthSortingInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.depthSorting
  bool PyGetDepthSorting() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.enable
  void PySetEnableLight0(const bool& enableInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.enable
  bool PyGetEnableLight0() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.enable
  void PySetEnableLight1(const bool& enableInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.enable
  bool PyGetEnableLight1() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.enableLighting
  void PySetEnableLighting(const bool& enableLightingInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.enableLighting
  bool PyGetEnableLighting() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.facesTransparent
  void PySetFacesTransparent(const bool& facesTransparentInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.facesTransparent
  bool PyGetFacesTransparent() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.initialCenterPoint
  void PySetInitialCenterPoint(const std::array<float,3>& initialCenterPointInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.initialCenterPoint
  std::array<float,3> PyGetInitialCenterPoint() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.initialMaxSceneSize
  void PySetInitialMaxSceneSize(const float& initialMaxSceneSizeInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.initialMaxSceneSize
  float PyGetInitialMaxSceneSize() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.initialModelRotation
  void PySetInitialModelRotation(const StdArray33F& initialModelRotationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.initialModelRotation
  StdArray33F PyGetInitialModelRotation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.initialZoom
  void PySetInitialZoom(const float& initialZoomInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.initialZoom
  float PyGetInitialZoom() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummy
  void PySetLight0ambient(const float& dummyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummy
  float PyGetLight0ambient() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.constantAttenuation
  void PySetLight0constantAttenuation(const float& constantAttenuationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.constantAttenuation
  float PyGetLight0constantAttenuation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.diffuse
  void PySetLight0diffuse(const float& diffuseInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.diffuse
  float PyGetLight0diffuse() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.linearAttenuation
  void PySetLight0linearAttenuation(const float& linearAttenuationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.linearAttenuation
  float PyGetLight0linearAttenuation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.position
  void PySetLight0position(const std::array<float,4>& positionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.position
  std::array<float,4> PyGetLight0position() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.quadraticAttenuation
  void PySetLight0quadraticAttenuation(const float& quadraticAttenuationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.quadraticAttenuation
  float PyGetLight0quadraticAttenuation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.specular
  void PySetLight0specular(const float& specularInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.specular
  float PyGetLight0specular() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummy
  void PySetLight1ambient(const float& dummyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummy
  float PyGetLight1ambient() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.constantAttenuation
  void PySetLight1constantAttenuation(const float& constantAttenuationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.constantAttenuation
  float PyGetLight1constantAttenuation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.diffuse
  void PySetLight1diffuse(const float& diffuseInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.diffuse
  float PyGetLight1diffuse() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.linearAttenuation
  void PySetLight1linearAttenuation(const float& linearAttenuationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.linearAttenuation
  float PyGetLight1linearAttenuation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.position
  void PySetLight1position(const std::array<float,4>& positionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.position
  std::array<float,4> PyGetLight1position() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.quadraticAttenuation
  void PySetLight1quadraticAttenuation(const float& quadraticAttenuationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.quadraticAttenuation
  float PyGetLight1quadraticAttenuation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light1.specular
  void PySetLight1specular(const float& specularInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light1.specular
  float PyGetLight1specular() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.lightModelLocalViewer
  void PySetLightModelLocalViewer(const bool& lightModelLocalViewerInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.lightModelLocalViewer
  bool PyGetLightModelLocalViewer() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.lightModelTwoSide
  void PySetLightModelTwoSide(const bool& lightModelTwoSideInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.lightModelTwoSide
  bool PyGetLightModelTwoSide() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.useCameraFrame
  void PySetLightPositionsInCameraFrame(const bool& useCameraFrameInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.useCameraFrame
  bool PyGetLightPositionsInCameraFrame() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.lineSmooth
  void PySetLineSmooth(const bool& lineSmoothInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.lineSmooth
  bool PyGetLineSmooth() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.materialSpecular
  void PySetMaterialAmbientAndDiffuse(const std::array<float,4>& materialSpecularInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.materialSpecular
  std::array<float,4> PyGetMaterialAmbientAndDiffuse() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.perspective
  void PySetPerspective(const float& perspectiveInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.perspective
  float PyGetPerspective() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.polygonOffset
  void PySetPolygonOffset(const float& polygonOffsetInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.polygonOffset
  float PyGetPolygonOffset() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.shadeModelSmooth
  void PySetShadeModelSmooth(const bool& shadeModelSmoothInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.shadeModelSmooth
  bool PyGetShadeModelSmooth() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.light0.shadow
  void PySetShadow(const float& shadowInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.light0.shadow
  float PyGetShadow() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.advanced.shadowPolygonOffset
  void PySetShadowPolygonOffset(const float& shadowPolygonOffsetInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.advanced.shadowPolygonOffset
  float PyGetShadowPolygonOffset() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.showFaceEdges
  void PySetShowFaceEdges(const bool& showFaceEdgesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.showFaceEdges
  bool PyGetShowFaceEdges() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.showFaces
  void PySetShowFaces(const bool& showFacesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.showFaces
  bool PyGetShowFaces() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.showLines
  void PySetShowLines(const bool& showLinesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.showLines
  bool PyGetShowLines() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.showMeshEdges
  void PySetShowMeshEdges(const bool& showMeshEdgesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.showMeshEdges
  bool PyGetShowMeshEdges() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.scene.showMeshFaces
  void PySetShowMeshFaces(const bool& showMeshFacesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.scene.showMeshFaces
  bool PyGetShowMeshFaces() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummyBool
  void PySetTextLineSmooth(const bool& dummyBoolInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummyBool
  bool PyGetTextLineSmooth() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use openGL.dummy
  void PySetTextLineWidth(const float& dummyInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use openGL.dummy
  float PyGetTextLineWidth() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsOpenGL" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "drawFaceNormals = " << drawFaceNormals << "\n";
    os << indent << "drawNormalsLength = " << drawNormalsLength << "\n";
    os << indent << "drawVertexNormals = " << drawVertexNormals << "\n";
    os << indent << "dummy = " << dummy << "\n";
    os << indent << "dummyBool = " << dummyBool << "\n";
    os << indent << "faceEdgesColor = " << faceEdgesColor << "\n";
    os << indent << "faceTransparencyGlobal = " << faceTransparencyGlobal << "\n";
    os << indent << "lightModelAmbient = " << lightModelAmbient << "\n";
    os << indent << "lineWidth = " << lineWidth << "\n";
    os << indent << "materialShininess = " << materialShininess << "\n";
    os << indent << "materialSpecular = " << materialSpecular << "\n";
    os << indent << "multiSampling = " << multiSampling << "\n";
    os << indent << "showTextures = " << showTextures << "\n";
    os << indent << "zMaxSceneFactor = " << zMaxSceneFactor << "\n";
    os << indent << "advanced:\n";
    (advanced).PrintMembers(os, indent + "  ");
    os << indent << "light0:\n";
    (light0).PrintMembers(os, indent + "  ");
    os << indent << "light1:\n";
    (light1).PrintMembers(os, indent + "  ");
    os << indent << "light2:\n";
    (light2).PrintMembers(os, indent + "  ");
    os << indent << "light3:\n";
    (light3).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsOpenGL& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsExportImages
* @brief        Functionality to export images of view0 to files (PNG or TGA format) which can be used to create animations; in order to activate image recording during the solution process, set SolutionSettings.recordImagesInterval accordingly.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsExportImages // AUTO: 
{
public: // AUTO: 
  Index heightAlignment;                          //!< AUTO: must be > 0; alignment of exported image height; using a value of 2 helps to reduce problems with video conversion (additional horizontal lines are lost)
  Index2 imageSize;                               //!< AUTO: the width and height in pixels of an exported image and of SC.renderer.RedrawAndGetImage() with the modern renderer (exudyn.special.renderer.useModern), which draws the image into an offscreen target of this size independent of the window, so that a hidden window or a small screen does not limit the image; [0, 0]: the size of the window; the OpenGL renderer reads its window and ignores this setting
  Index saveImageFileCounter;                     //!< AUTO: must be >= 0; current value of the counter which is used to consecutively save frames (images) with consecutive numbers
  std::string saveImageFileName;                  //!< AUTO: filename (without extension!) and (relative) path for image file(s) with consecutive numbering (e.g., frame0000.png, frame0001.png,...); ; directory will be created if it does not exist
  std::string saveImageFormat;                    //!< AUTO: format of an exported image, `PNG` or `TGA`; `TGA` has the highest compatibility with all platforms. The drawing elements of a scene as data - lines, triangles, texts, each with the item that drew it - are `SC.renderer.GetGraphicsData()`
  bool saveImageSingleFile;                       //!< AUTO: True: only save single files with given filename, not adding numbering; False: add numbering to files, see saveImageFileName
  Index saveImageTimeOut;                         //!< AUTO: must be > 0; timeout in milliseconds for saving a frame as image to disk; this is the amount of time waited for redrawing, which also covers slow renderings such as the raytracer, while a renderer that does not respond does not block forever; increase for very complex scenes
  Index widthAlignment;                           //!< AUTO: must be > 0; alignment of exported image width; using a value of 4 helps to reduce problems with video conversion (additional vertical lines are lost)

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsExportImages()
  {
    backlink=nullptr;
    heightAlignment = 2;
    imageSize = Index2({0,0});
    saveImageFileCounter = 0;
    saveImageFileName = "images/frame";
    saveImageFormat = "PNG";
    saveImageSingleFile = false;
    saveImageTimeOut = 30000;
    widthAlignment = 4;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsExportImages" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "heightAlignment = " << heightAlignment << "\n";
    os << indent << "imageSize = " << imageSize << "\n";
    os << indent << "saveImageFileCounter = " << saveImageFileCounter << "\n";
    os << indent << "saveImageFileName = " << saveImageFileName << "\n";
    os << indent << "saveImageFormat = " << saveImageFormat << "\n";
    os << indent << "saveImageSingleFile = " << saveImageSingleFile << "\n";
    os << indent << "saveImageTimeOut = " << saveImageTimeOut << "\n";
    os << indent << "widthAlignment = " << widthAlignment << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsExportImages& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsControls
* @brief        The buttons, sliders and labels of the render window, which SC.renderer.AddButton, AddSlider and AddLabel and exudyn.interactive.WindowControls add: whether they and the scopes are in the images, the shift of all of them, the look of an element added without it, and the column in which WindowControls places the elements without location.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsControls // AUTO: 
{
public: // AUTO: 
  Float4 backgroundColor;                         //!< AUTO: color of an element added without backgroundColor; its alpha value is the transparency; NOTE: only for elements added afterwards, changing it does not change existing elements
  Real columnWidth;                               //!< AUTO: must be > 0; width of the elements in the column of WindowControls, relative to the window width; NOTE: only for elements added afterwards
  float fontSize;                                 //!< AUTO: must be > 0; size of the text in points, as view0.window.globalFontSize, scaled with the display scaling, of an element added without fontSize; NOTE: only for elements added afterwards, changing it does not change existing elements
  Real left;                                      //!< AUTO: must be >= 0; left edge of the column of WindowControls, relative to the window width; NOTE: only for elements added afterwards, changing it does not move existing elements, offset moves them
  Float2 offset;                                  //!< AUTO: shift [dx, dy] of all buttons, sliders and labels, relative to the window width and height, dy downwards; added to their locations at every frame, for drawing and for the mouse, while GetControls() gives the locations unchanged; a script or the settings dialog moves the elements with it, and dragging an element with CTRL and the left mouse button sets it
  Real rowGap;                                    //!< AUTO: must be >= 0; vertical space between two elements in the column of WindowControls, relative to the window height; NOTE: only for elements added afterwards
  Real rowHeight;                                 //!< AUTO: must be > 0; height of each element in the column of WindowControls, relative to the window height; NOTE: only for elements added afterwards
  bool showInImages;                              //!< AUTO: True: the buttons, sliders and labels and the scopes are in the images: OpenGL draws them into the saved images of the window and RedrawAndGetImage(), the raytracer into the images it makes without the window, RedrawAndGetImage(useRaytracer=True); False: they are only on the screen; a window with the raytracer has the scopes in its frames anyway
  Float4 textColor;                               //!< AUTO: color of the text of an element added without color; NOTE: only for elements added afterwards, changing it does not change existing elements
  Real top;                                       //!< AUTO: must be >= 0; upper edge of the column of WindowControls, relative to the window height from its top; below the texts which the renderer writes at the top left corner; with the color bar of a contour plot shown, about 0.5, so that the column does not overlap it - the value depends on the aspect ratio of the window and the font sizes; NOTE: only for elements added afterwards, changing it does not move existing elements, offset moves them

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsControls()
  {
    backlink=nullptr;
    backgroundColor = Float4({0.85f,0.87f,0.9f,0.8f});
    columnWidth = 0.3;
    fontSize = 12.f;
    left = 0.01;
    offset = Float2({0.f,0.f});
    rowGap = 0.005;
    rowHeight = 0.07;
    showInImages = true;
    textColor = Float4({0.f,0.f,0.f,1.f});
    top = 0.25;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsControls" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "backgroundColor = " << backgroundColor << "\n";
    os << indent << "columnWidth = " << columnWidth << "\n";
    os << indent << "fontSize = " << fontSize << "\n";
    os << indent << "left = " << left << "\n";
    os << indent << "offset = " << offset << "\n";
    os << indent << "rowGap = " << rowGap << "\n";
    os << indent << "rowHeight = " << rowHeight << "\n";
    os << indent << "showInImages = " << showInImages << "\n";
    os << indent << "textColor = " << textColor << "\n";
    os << indent << "top = " << top << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsControls& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsInteractiveAdvanced
* @brief        Advanced settings for interactive.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsInteractiveAdvanced // AUTO: 
{
public: // AUTO: 
  Float4 highlightColor;                          //!< AUTO: RGBA color for highlighted item; 4th value is alpha-transparency
  Float4 highlightOtherColor;                     //!< AUTO: RGBA color for other items (which are not highlighted); 4th value is alpha-transparency
  float joystickScaleRotation;                    //!< AUTO: rotation scaling factor for joystick input
  float joystickScaleTranslation;                 //!< AUTO: translation scaling factor for joystick input
  float keypressRotationStep;                     //!< AUTO: rotation increment per keypress in degree (full rotation = 360 degree)
  float keypressTranslationStep;                  //!< AUTO: translation increment per keypress relative to window size
  float mouseMoveRotationFactor;                  //!< AUTO: rotation increment per 1 pixel mouse movement in degree
  bool pauseWithSpacebar;                         //!< AUTO: True: during simulation, space bar can be pressed to pause simulation
  bool selectionDoubleClick;                      //!< AUTO: True: a double click with the left mouse button selects an item, and a single click only activates the window, e.g. when coming back from the solution viewer; False: a single click selects, which is quicker for checking many items one after the other
  bool selectionHighlights;                       //!< AUTO: True: the item selected with the left mouse button is highlighted (default: red)
  bool selectionLeftMouse;                        //!< AUTO: True: a click with the left mouse button on an item selects it and shows its basic information; a double click or a single click, see selectionDoubleClick
  Index selectionLeftMouseItemTypes;              //!< AUTO: binary flags (1,2,4,8,16) for (Node,Object,Marker,Load,Sensor) that are selected with the left mouse button
  bool selectionRightMouse;                       //!< AUTO: True: enable right mouse click on items to show dictionary (read only!)
  bool selectionRightMouseGraphicsData;           //!< AUTO: True: right mouse click on items also shows GraphicsData information for inspectation (may sometimes be very large and may not fit into dialog for large graphics objects!)
  float zoomStepFactor;                           //!< AUTO: change of zoom per keypress (keypad +/-) or mouse wheel increment

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsInteractiveAdvanced()
  {
    backlink=nullptr;
    highlightColor = Float4({0.8f,0.05f,0.05f,0.75f});
    highlightOtherColor = Float4({0.5f,0.5f,0.5f,0.4f});
    joystickScaleRotation = 200.f;
    joystickScaleTranslation = 6.f;
    keypressRotationStep = 5.f;
    keypressTranslationStep = 0.1f;
    mouseMoveRotationFactor = 1.f;
    pauseWithSpacebar = true;
    selectionDoubleClick = true;
    selectionHighlights = true;
    selectionLeftMouse = true;
    selectionLeftMouseItemTypes = 31;
    selectionRightMouse = true;
    selectionRightMouseGraphicsData = false;
    zoomStepFactor = 1.15f;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsInteractiveAdvanced" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "highlightColor = " << highlightColor << "\n";
    os << indent << "highlightOtherColor = " << highlightOtherColor << "\n";
    os << indent << "joystickScaleRotation = " << joystickScaleRotation << "\n";
    os << indent << "joystickScaleTranslation = " << joystickScaleTranslation << "\n";
    os << indent << "keypressRotationStep = " << keypressRotationStep << "\n";
    os << indent << "keypressTranslationStep = " << keypressTranslationStep << "\n";
    os << indent << "mouseMoveRotationFactor = " << mouseMoveRotationFactor << "\n";
    os << indent << "pauseWithSpacebar = " << pauseWithSpacebar << "\n";
    os << indent << "selectionDoubleClick = " << selectionDoubleClick << "\n";
    os << indent << "selectionHighlights = " << selectionHighlights << "\n";
    os << indent << "selectionLeftMouse = " << selectionLeftMouse << "\n";
    os << indent << "selectionLeftMouseItemTypes = " << selectionLeftMouseItemTypes << "\n";
    os << indent << "selectionRightMouse = " << selectionRightMouse << "\n";
    os << indent << "selectionRightMouseGraphicsData = " << selectionRightMouseGraphicsData << "\n";
    os << indent << "zoomStepFactor = " << zoomStepFactor << "\n";
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsInteractiveAdvanced& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VSettingsInteractive
* @brief        Functionality to interact with render window; includes special rotation and zoom factors, item-highlighting, marker tracking, item selection and keyPressUserFunction.
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VSettingsInteractive // AUTO: 
{
public: // AUTO: 
  VSettingsInteractiveAdvanced advanced;          //!< AUTO: advanced interactive visualization settings
  VSettingsControls controls;                     //!< AUTO: settings of the buttons, sliders and labels of the render window
  bool autoRotateModelView;                       //!< AUTO: True: rotate model view with autorotation
  Float3 autoRotationVelocity;                    //!< AUTO: Angular velocity vector for auto-rotation of scene (only visualization view is rotated, not the model itself!)
  Index highlightItemIndex;                       //!< AUTO: index of item that shall be highlighted (e.g., to find item which cauess problems); if set -1, no item is highlighted
  ItemType highlightItemType;                     //!< AUTO: item type (Node, Object, ...) that shall be highlighted (e.g., to find item which cauess problems)
  Index highlightMbsNumber;                       //!< AUTO: must be >= 0; index of main system (mbs) for which the item shall be highlighted; number is related to the ID in SystemContainer (first mbs = 0, second = 1, ...)
  bool ignoreKeys;                                //!< AUTO: True: ignore keyboard input except escape and 'F2' keys; used for interactive mode, e.g., to perform kinematic analysis; This flag can be switched with key 'F2'; if ignoreKeys=True, then keyPressUserFunction can be used!
  std::function<bool(int, int, int)> keyPressUserFunction;//!< AUTO: add a Python function f(key, action, mods) here, which is called every time a key is pressed; set this parameter to 0 (int) in order to deactivate it; the user function is only called if interactive.ignoreKeys=True; function shall return true, if key has been processed; Example: `def f(key, action, mods): print('key=',key)`; use chr(key) to convert key codes [32 ...96] to ascii; special key codes (>256) are provided in the exudyn.KeyCode enumeration type; key action needs to be checked (0=released, 1=pressed, 2=repeated); mods provide information (binary) for SHIFT (1), CTRL (2), ALT (4), Super keys (8), CAPSLOCK (16)
  bool logMouseCoordinates;                       //!< AUTO: True: if showMouseCoordinates=True, also log mouse coordinates (transformed to model coordinates); only works for axis-aligned ortho-projections and shows the coordinates of the current plane
  bool useJoystickInput;                          //!< AUTO: True: read joystick input (use 6-axis joystick with lowest ID found when starting renderer window) and interpret as (x,y,z) position and (rotx, roty, rotz) rotation: as available from 3Dconnexion space mouse and maybe others as well; set to False, if external joystick makes problems ...

private: // AUTO: 
  VisualizationSettings* backlink; //!< AUTO: backlink for global access of structure


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VSettingsInteractive()
  {
    backlink=nullptr;
    autoRotateModelView = false;
    autoRotationVelocity = Float3({0.f,0.f,1.047198f});
    highlightItemIndex = -1;
    highlightItemType = ItemType::_None;
    highlightMbsNumber = 0;
    ignoreKeys = false;
    keyPressUserFunction = 0;
    logMouseCoordinates = true;
    useJoystickInput = true;
  };
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    backlink = backlinkInit;
    advanced.Init(backlinkInit);
    controls.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.highlightColor
  void PySetHighlightColor(const std::array<float,4>& highlightColorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.highlightColor
  std::array<float,4> PyGetHighlightColor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.highlightOtherColor
  void PySetHighlightOtherColor(const std::array<float,4>& highlightOtherColorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.highlightOtherColor
  std::array<float,4> PyGetHighlightOtherColor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.joystickScaleRotation
  void PySetJoystickScaleRotation(const float& joystickScaleRotationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.joystickScaleRotation
  float PyGetJoystickScaleRotation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.joystickScaleTranslation
  void PySetJoystickScaleTranslation(const float& joystickScaleTranslationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.joystickScaleTranslation
  float PyGetJoystickScaleTranslation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.keypressRotationStep
  void PySetKeypressRotationStep(const float& keypressRotationStepInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.keypressRotationStep
  float PyGetKeypressRotationStep() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.keypressTranslationStep
  void PySetKeypressTranslationStep(const float& keypressTranslationStepInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.keypressTranslationStep
  float PyGetKeypressTranslationStep() const ;

  //! AUTO: Set function (needed in pybind) for: add a Python function f(key, action, mods) here, which is called every time a key is pressed; set this parameter to 0 (int) in order to deactivate it; the user function is only called if interactive.ignoreKeys=True; function shall return true, if key has been processed; Example: `def f(key, action, mods): print('key=',key)`; use chr(key) to convert key codes [32 ...96] to ascii; special key codes (>256) are provided in the exudyn.KeyCode enumeration type; key action needs to be checked (0=released, 1=pressed, 2=repeated); mods provide information (binary) for SHIFT (1), CTRL (2), ALT (4), Super keys (8), CAPSLOCK (16)
  void PySetKeyPressUserFunction(const std::function<bool(int, int, int)>& keyPressUserFunctionInit) { keyPressUserFunction= (const std::function<bool(int, int, int)>&)keyPressUserFunctionInit; }
  //! AUTO: Read (Copy) access to: add a Python function f(key, action, mods) here, which is called every time a key is pressed; set this parameter to 0 (int) in order to deactivate it; the user function is only called if interactive.ignoreKeys=True; function shall return true, if key has been processed; Example: `def f(key, action, mods): print('key=',key)`; use chr(key) to convert key codes [32 ...96] to ascii; special key codes (>256) are provided in the exudyn.KeyCode enumeration type; key action needs to be checked (0=released, 1=pressed, 2=repeated); mods provide information (binary) for SHIFT (1), CTRL (2), ALT (4), Super keys (8), CAPSLOCK (16)
  std::function<bool(int, int, int)> PyGetKeyPressUserFunction() const { return std::function<bool(int, int, int)>(keyPressUserFunction); }

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.window.lockModelView
  void PySetLockModelView(const bool& lockModelViewInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.window.lockModelView
  bool PyGetLockModelView() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.mouseMoveRotationFactor
  void PySetMouseMoveRotationFactor(const float& mouseMoveRotationFactorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.mouseMoveRotationFactor
  float PyGetMouseMoveRotationFactor() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.pauseWithSpacebar
  void PySetPauseWithSpacebar(const bool& pauseWithSpacebarInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.pauseWithSpacebar
  bool PyGetPauseWithSpacebar() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.selectionHighlights
  void PySetSelectionHighlights(const bool& selectionHighlightsInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.selectionHighlights
  bool PyGetSelectionHighlights() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.selectionLeftMouse
  void PySetSelectionLeftMouse(const bool& selectionLeftMouseInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.selectionLeftMouse
  bool PyGetSelectionLeftMouse() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.selectionLeftMouseItemTypes
  void PySetSelectionLeftMouseItemTypes(const Index& selectionLeftMouseItemTypesInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.selectionLeftMouseItemTypes
  Index PyGetSelectionLeftMouseItemTypes() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.selectionRightMouse
  void PySetSelectionRightMouse(const bool& selectionRightMouseInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.selectionRightMouse
  bool PyGetSelectionRightMouse() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.selectionRightMouseGraphicsData
  void PySetSelectionRightMouseGraphicsData(const bool& selectionRightMouseGraphicsDataInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.selectionRightMouseGraphicsData
  bool PyGetSelectionRightMouseGraphicsData() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.trackMarker
  void PySetTrackMarker(const Index& trackMarkerInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.trackMarker
  Index PyGetTrackMarker() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.trackMarkerMbsNumber
  void PySetTrackMarkerMbsNumber(const Index& trackMarkerMbsNumberInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.trackMarkerMbsNumber
  Index PyGetTrackMarkerMbsNumber() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.trackMarkerOrientation
  void PySetTrackMarkerOrientation(const std::array<float,3>& trackMarkerOrientationInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.trackMarkerOrientation
  std::array<float,3> PyGetTrackMarkerOrientation() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use view0.camera.trackMarkerPosition
  void PySetTrackMarkerPosition(const std::array<float,3>& trackMarkerPositionInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use view0.camera.trackMarkerPosition
  std::array<float,3> PyGetTrackMarkerPosition() const ;

  //! AUTO: Set function (needed in pybind) for: DEPRECATED; Instead use interactive.advanced.zoomStepFactor
  void PySetZoomStepFactor(const float& zoomStepFactorInit) ;
  //! AUTO: Read (Copy) access to: DEPRECATED; Instead use interactive.advanced.zoomStepFactor
  float PyGetZoomStepFactor() const ;

  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VSettingsInteractive" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "autoRotateModelView = " << autoRotateModelView << "\n";
    os << indent << "autoRotationVelocity = " << autoRotationVelocity << "\n";
    os << indent << "highlightItemIndex = " << highlightItemIndex << "\n";
    os << indent << "highlightItemType = " << highlightItemType << "\n";
    os << indent << "highlightMbsNumber = " << highlightMbsNumber << "\n";
    os << indent << "ignoreKeys = " << ignoreKeys << "\n";
    os << indent << "logMouseCoordinates = " << logMouseCoordinates << "\n";
    os << indent << "useJoystickInput = " << useJoystickInput << "\n";
    os << indent << "advanced:\n";
    (advanced).PrintMembers(os, indent + "  ");
    os << indent << "controls:\n";
    (controls).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VSettingsInteractive& object)
  {
    object.Print(os);
    return os;
  }

};


/** ***********************************************************************************************
* @class        VisualizationSettings
* @brief        Top structure for all visualization settings in Exudyn
*
* @author       AUTO: Gerstmayr Johannes
* @date         AUTO: 2019-07-01 (generated)
* @date         AUTO: 2026-12-20 (last modfied)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: missing
                
************************************************************************************************ **/
class VisualizationSettings // AUTO: 
{
public: // AUTO: 
  VSettingsBodies bodies;                         //!< AUTO: body visualization settings
  VSettingsConnectors connectors;                 //!< AUTO: connector visualization settings
  VSettingsContact contact;                       //!< AUTO: contact visualization settings
  VSettingsContour contour;                       //!< AUTO: contour plot visualization settings
  VSettingsDialogs dialogs;                       //!< AUTO: dialogs settings
  VSettingsExportImages exportImages;             //!< AUTO: settings for exporting (saving) images to files in order to create animations
  VSettingsGeneral general;                       //!< AUTO: general visualization settings
  VSettingsInteractive interactive;               //!< AUTO: Settings for interaction with renderer
  VSettingsLoads loads;                           //!< AUTO: load visualization settings
  VSettingsMarkers markers;                       //!< AUTO: marker visualization settings
  VSettingsNodes nodes;                           //!< AUTO: node visualization settings
  VSettingsOpenGL openGL;                         //!< AUTO: OpenGL rendering settings
  VSettingsRaytracer raytracer;                   //!< AUTO: Raytracer settings (builds on OpenGL rendering settings)
  VSettingsSensors sensors;                       //!< AUTO: sensor visualization settings
  VSettingsView view0;                            //!< AUTO: Settings for main view 0
  VSettingsView view1;                            //!< AUTO: Settings for sub-view 1
  VSettingsView view2;                            //!< AUTO: Settings for sub-view 2
  VSettingsView view3;                            //!< AUTO: Settings for sub-view 3
  VSettingsWindowDeprecated window;               //!< AUTO: DEPRECATED; Instead use Deprecated visualization settings for window; DO NOT USE


public: // AUTO: 
  //! AUTO: default constructor with parameter initialization
  VisualizationSettings()
  {
    Init(this);
  };
  //! AUTO: copy constructor: a copy links ITSELF, not the original (#2603)
  VisualizationSettings(const VisualizationSettings& other)
  {
    bodies = other.bodies;
    connectors = other.connectors;
    contact = other.contact;
    contour = other.contour;
    dialogs = other.dialogs;
    exportImages = other.exportImages;
    general = other.general;
    interactive = other.interactive;
    loads = other.loads;
    markers = other.markers;
    nodes = other.nodes;
    openGL = other.openGL;
    raytracer = other.raytracer;
    sensors = other.sensors;
    view0 = other.view0;
    view1 = other.view1;
    view2 = other.view2;
    view3 = other.view3;
    window = other.window;
    Init(this);
  }
  //! AUTO: copy assignment, for the same reason
  VisualizationSettings& operator=(const VisualizationSettings& other)
  {
    if (this != &other)
    {
      bodies = other.bodies;
      connectors = other.connectors;
      contact = other.contact;
      contour = other.contour;
      dialogs = other.dialogs;
      exportImages = other.exportImages;
      general = other.general;
      interactive = other.interactive;
      loads = other.loads;
      markers = other.markers;
      nodes = other.nodes;
      openGL = other.openGL;
      raytracer = other.raytracer;
      sensors = other.sensors;
      view0 = other.view0;
      view1 = other.view1;
      view2 = other.view2;
      view3 = other.view3;
      window = other.window;
      Init(this);
    }
    return *this;
  }
  void Init(VisualizationSettings* backlinkInit) //!< AUTO: called from parent structure
  {
    bodies.Init(backlinkInit);
    connectors.Init(backlinkInit);
    contact.Init(backlinkInit);
    contour.Init(backlinkInit);
    dialogs.Init(backlinkInit);
    exportImages.Init(backlinkInit);
    general.Init(backlinkInit);
    interactive.Init(backlinkInit);
    loads.Init(backlinkInit);
    markers.Init(backlinkInit);
    nodes.Init(backlinkInit);
    openGL.Init(backlinkInit);
    raytracer.Init(backlinkInit);
    sensors.Init(backlinkInit);
    view0.Init(backlinkInit);
    view1.Init(backlinkInit);
    view2.Init(backlinkInit);
    view3.Init(backlinkInit);
    window.Init(backlinkInit);
  }

  // AUTO: access functions
  //! AUTO: print function used in ostream operator (print is virtual and can thus be overloaded)
  virtual void Print(std::ostream& os) const
  {
    os << "VisualizationSettings" << ":\n";
    PrintMembers(os, "  ");
  }

  //! AUTO: print the members with the indentation indent, then each substructure with its members indented below its name
  void PrintMembers(std::ostream& os, const STDstring& indent) const
  {
    os << indent << "bodies:\n";
    (bodies).PrintMembers(os, indent + "  ");
    os << indent << "connectors:\n";
    (connectors).PrintMembers(os, indent + "  ");
    os << indent << "contact:\n";
    (contact).PrintMembers(os, indent + "  ");
    os << indent << "contour:\n";
    (contour).PrintMembers(os, indent + "  ");
    os << indent << "dialogs:\n";
    (dialogs).PrintMembers(os, indent + "  ");
    os << indent << "exportImages:\n";
    (exportImages).PrintMembers(os, indent + "  ");
    os << indent << "general:\n";
    (general).PrintMembers(os, indent + "  ");
    os << indent << "interactive:\n";
    (interactive).PrintMembers(os, indent + "  ");
    os << indent << "loads:\n";
    (loads).PrintMembers(os, indent + "  ");
    os << indent << "markers:\n";
    (markers).PrintMembers(os, indent + "  ");
    os << indent << "nodes:\n";
    (nodes).PrintMembers(os, indent + "  ");
    os << indent << "openGL:\n";
    (openGL).PrintMembers(os, indent + "  ");
    os << indent << "raytracer:\n";
    (raytracer).PrintMembers(os, indent + "  ");
    os << indent << "sensors:\n";
    (sensors).PrintMembers(os, indent + "  ");
    os << indent << "view0:\n";
    (view0).PrintMembers(os, indent + "  ");
    os << indent << "view1:\n";
    (view1).PrintMembers(os, indent + "  ");
    os << indent << "view2:\n";
    (view2).PrintMembers(os, indent + "  ");
    os << indent << "view3:\n";
    (view3).PrintMembers(os, indent + "  ");
  }

  friend std::ostream& operator<<(std::ostream& os, const VisualizationSettings& object)
  {
    object.Print(os);
    return os;
  }

};




//! implementation:

inline void VSettingsGeneral::PySetDrawCoordinateSystem(const Index& drawCoordinateSystemInit) { 
    PyDeprecated("visualizationSettings", "general.drawCoordinateSystem", "VisualizationSettings parameter general.drawCoordinateSystem is deprecated! use view0.scene.drawCoordinateSystem instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.drawCoordinateSystem is deprecated and forwards to view0.scene.drawCoordinateSystem, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.drawCoordinateSystem= (const Index&)drawCoordinateSystemInit; 
    }
inline Index VSettingsGeneral::PyGetDrawCoordinateSystem() const { 
    PyDeprecated("visualizationSettings", "general.drawCoordinateSystem", "VisualizationSettings parameter general.drawCoordinateSystem is deprecated! use view0.scene.drawCoordinateSystem instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.drawCoordinateSystem is deprecated and forwards to view0.scene.drawCoordinateSystem, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->view0.scene.drawCoordinateSystem); 
    }

inline void VSettingsGeneral::PySetDrawWorldBasis(const bool& drawWorldBasisInit) { 
    PyDeprecated("visualizationSettings", "general.drawWorldBasis", "VisualizationSettings parameter general.drawWorldBasis is deprecated! use view0.scene.drawWorldBasis instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.drawWorldBasis is deprecated and forwards to view0.scene.drawWorldBasis, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.drawWorldBasis= (const bool&)drawWorldBasisInit; 
    }
inline bool VSettingsGeneral::PyGetDrawWorldBasis() const { 
    PyDeprecated("visualizationSettings", "general.drawWorldBasis", "VisualizationSettings parameter general.drawWorldBasis is deprecated! use view0.scene.drawWorldBasis instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.drawWorldBasis is deprecated and forwards to view0.scene.drawWorldBasis, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.drawWorldBasis); 
    }

inline void VSettingsGeneral::PySetIconBarAndControlsInImages(const bool& showInImagesInit) { 
    PyDeprecated("visualizationSettings", "general.iconBarAndControlsInImages", "VisualizationSettings parameter general.iconBarAndControlsInImages is deprecated! use general.iconBar.showInImages instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarAndControlsInImages is deprecated and forwards to general.iconBar.showInImages, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.iconBar.showInImages= (const bool&)showInImagesInit; 
    }
inline bool VSettingsGeneral::PyGetIconBarAndControlsInImages() const { 
    PyDeprecated("visualizationSettings", "general.iconBarAndControlsInImages", "VisualizationSettings parameter general.iconBarAndControlsInImages is deprecated! use general.iconBar.showInImages instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarAndControlsInImages is deprecated and forwards to general.iconBar.showInImages, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->general.iconBar.showInImages); 
    }

inline void VSettingsGeneral::PySetIconBarFoldDistance(const float& foldDistanceInit) { 
    PyDeprecated("visualizationSettings", "general.iconBarFoldDistance", "VisualizationSettings parameter general.iconBarFoldDistance is deprecated! use general.iconBar.foldDistance instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarFoldDistance is deprecated and forwards to general.iconBar.foldDistance, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.iconBar.foldDistance= (const float&)foldDistanceInit; 
    }
inline float VSettingsGeneral::PyGetIconBarFoldDistance() const { 
    PyDeprecated("visualizationSettings", "general.iconBarFoldDistance", "VisualizationSettings parameter general.iconBarFoldDistance is deprecated! use general.iconBar.foldDistance instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarFoldDistance is deprecated and forwards to general.iconBar.foldDistance, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->general.iconBar.foldDistance); 
    }

inline void VSettingsGeneral::PySetIconBarScaling(const float& scalingInit) { 
    PyDeprecated("visualizationSettings", "general.iconBarScaling", "VisualizationSettings parameter general.iconBarScaling is deprecated! use general.iconBar.scaling instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarScaling is deprecated and forwards to general.iconBar.scaling, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.iconBar.scaling= (const float&)scalingInit; 
    }
inline float VSettingsGeneral::PyGetIconBarScaling() const { 
    PyDeprecated("visualizationSettings", "general.iconBarScaling", "VisualizationSettings parameter general.iconBarScaling is deprecated! use general.iconBar.scaling instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarScaling is deprecated and forwards to general.iconBar.scaling, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->general.iconBar.scaling); 
    }

inline void VSettingsGeneral::PySetIconBarStartTime(const Index& startTimeInit) { 
    PyDeprecated("visualizationSettings", "general.iconBarStartTime", "VisualizationSettings parameter general.iconBarStartTime is deprecated! use general.iconBar.startTime instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarStartTime is deprecated and forwards to general.iconBar.startTime, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.iconBar.startTime= (const Index&)startTimeInit; 
    }
inline Index VSettingsGeneral::PyGetIconBarStartTime() const { 
    PyDeprecated("visualizationSettings", "general.iconBarStartTime", "VisualizationSettings parameter general.iconBarStartTime is deprecated! use general.iconBar.startTime instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarStartTime is deprecated and forwards to general.iconBar.startTime, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->general.iconBar.startTime); 
    }

inline void VSettingsGeneral::PySetIconBarTimeout(const Index& timeoutInit) { 
    PyDeprecated("visualizationSettings", "general.iconBarTimeout", "VisualizationSettings parameter general.iconBarTimeout is deprecated! use general.iconBar.timeout instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarTimeout is deprecated and forwards to general.iconBar.timeout, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.iconBar.timeout= (const Index&)timeoutInit; 
    }
inline Index VSettingsGeneral::PyGetIconBarTimeout() const { 
    PyDeprecated("visualizationSettings", "general.iconBarTimeout", "VisualizationSettings parameter general.iconBarTimeout is deprecated! use general.iconBar.timeout instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.iconBarTimeout is deprecated and forwards to general.iconBar.timeout, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->general.iconBar.timeout); 
    }

inline void VSettingsGeneral::PySetLinuxDisplayScaleFactor(const float& displayScaleFactorInit) { 
    PyDeprecated("visualizationSettings", "general.linuxDisplayScaleFactor", "VisualizationSettings parameter general.linuxDisplayScaleFactor is deprecated! use general.displayScaleFactor instead!");
    displayScaleFactor= (const float&)displayScaleFactorInit; 
    }
inline float VSettingsGeneral::PyGetLinuxDisplayScaleFactor() const { 
    PyDeprecated("visualizationSettings", "general.linuxDisplayScaleFactor", "VisualizationSettings parameter general.linuxDisplayScaleFactor is deprecated! use general.displayScaleFactor instead!");
    return float(displayScaleFactor); 
    }

inline void VSettingsGeneral::PySetShowComputationInfo(const bool& showComputationInfoInit) { 
    PyDeprecated("visualizationSettings", "general.showComputationInfo", "VisualizationSettings parameter general.showComputationInfo is deprecated! use view0.window.showComputationInfo instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.showComputationInfo is deprecated and forwards to view0.window.showComputationInfo, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.showComputationInfo= (const bool&)showComputationInfoInit; 
    }
inline bool VSettingsGeneral::PyGetShowComputationInfo() const { 
    PyDeprecated("visualizationSettings", "general.showComputationInfo", "VisualizationSettings parameter general.showComputationInfo is deprecated! use view0.window.showComputationInfo instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.showComputationInfo is deprecated and forwards to view0.window.showComputationInfo, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.showComputationInfo); 
    }

inline void VSettingsGeneral::PySetTextSize(const float& globalFontSizeInit) { 
    PyDeprecated("visualizationSettings", "general.textSize", "VisualizationSettings parameter general.textSize is deprecated! use view0.window.globalFontSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.textSize is deprecated and forwards to view0.window.globalFontSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.globalFontSize= (const float&)globalFontSizeInit; 
    }
inline float VSettingsGeneral::PyGetTextSize() const { 
    PyDeprecated("visualizationSettings", "general.textSize", "VisualizationSettings parameter general.textSize is deprecated! use view0.window.globalFontSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.textSize is deprecated and forwards to view0.window.globalFontSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->view0.window.globalFontSize); 
    }

inline void VSettingsGeneral::PySetUseBitmapText(const bool& dummyBoolInit) { 
    PyDeprecated("visualizationSettings", "general.useBitmapText", "VisualizationSettings parameter general.useBitmapText is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.useBitmapText is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool VSettingsGeneral::PyGetUseBitmapText() const { 
    PyDeprecated("visualizationSettings", "general.useBitmapText", "VisualizationSettings parameter general.useBitmapText is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.useBitmapText is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.dummyBool); 
    }

inline void VSettingsGeneral::PySetUseWindowsDisplayScaleFactor(const bool& dummyBoolInit) { 
    PyDeprecated("visualizationSettings", "general.useWindowsDisplayScaleFactor", "VisualizationSettings parameter general.useWindowsDisplayScaleFactor is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.useWindowsDisplayScaleFactor is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool VSettingsGeneral::PyGetUseWindowsDisplayScaleFactor() const { 
    PyDeprecated("visualizationSettings", "general.useWindowsDisplayScaleFactor", "VisualizationSettings parameter general.useWindowsDisplayScaleFactor is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.useWindowsDisplayScaleFactor is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.dummyBool); 
    }

inline void VSettingsGeneral::PySetWorldBasisSize(const float& worldBasisSizeInit) { 
    PyDeprecated("visualizationSettings", "general.worldBasisSize", "VisualizationSettings parameter general.worldBasisSize is deprecated! use view0.scene.worldBasisSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.worldBasisSize is deprecated and forwards to view0.scene.worldBasisSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.worldBasisSize= (const float&)worldBasisSizeInit; 
    }
inline float VSettingsGeneral::PyGetWorldBasisSize() const { 
    PyDeprecated("visualizationSettings", "general.worldBasisSize", "VisualizationSettings parameter general.worldBasisSize is deprecated! use view0.scene.worldBasisSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("general.worldBasisSize is deprecated and forwards to view0.scene.worldBasisSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->view0.scene.worldBasisSize); 
    }

inline void VSettingsContour::PySetColorBarPrecision(const Index& colorBarPrecisionInit) { 
    PyDeprecated("visualizationSettings", "contour.colorBarPrecision", "VisualizationSettings parameter contour.colorBarPrecision is deprecated! use contour.advanced.colorBarPrecision instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contour.colorBarPrecision is deprecated and forwards to contour.advanced.colorBarPrecision, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contour.advanced.colorBarPrecision= (const Index&)colorBarPrecisionInit; 
    }
inline Index VSettingsContour::PyGetColorBarPrecision() const { 
    PyDeprecated("visualizationSettings", "contour.colorBarPrecision", "VisualizationSettings parameter contour.colorBarPrecision is deprecated! use contour.advanced.colorBarPrecision instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contour.colorBarPrecision is deprecated and forwards to contour.advanced.colorBarPrecision, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->contour.advanced.colorBarPrecision); 
    }

inline void VSettingsContour::PySetColorBarTiling(const Index& colorBarTilingInit) { 
    PyDeprecated("visualizationSettings", "contour.colorBarTiling", "VisualizationSettings parameter contour.colorBarTiling is deprecated! use contour.advanced.colorBarTiling instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contour.colorBarTiling is deprecated and forwards to contour.advanced.colorBarTiling, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contour.advanced.colorBarTiling= (const Index&)colorBarTilingInit; 
    }
inline Index VSettingsContour::PyGetColorBarTiling() const { 
    PyDeprecated("visualizationSettings", "contour.colorBarTiling", "VisualizationSettings parameter contour.colorBarTiling is deprecated! use contour.advanced.colorBarTiling instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contour.colorBarTiling is deprecated and forwards to contour.advanced.colorBarTiling, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->contour.advanced.colorBarTiling); 
    }

inline void VSettingsContour::PySetShowColorBar(const bool& showColorBarInit) { 
    PyDeprecated("visualizationSettings", "contour.showColorBar", "VisualizationSettings parameter contour.showColorBar is deprecated! use contour.advanced.showColorBar instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contour.showColorBar is deprecated and forwards to contour.advanced.showColorBar, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contour.advanced.showColorBar= (const bool&)showColorBarInit; 
    }
inline bool VSettingsContour::PyGetShowColorBar() const { 
    PyDeprecated("visualizationSettings", "contour.showColorBar", "VisualizationSettings parameter contour.showColorBar is deprecated! use contour.advanced.showColorBar instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contour.showColorBar is deprecated and forwards to contour.advanced.showColorBar, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contour.advanced.showColorBar); 
    }

inline void VSettingsNodes::PySetDrawNodesAsPoint(const bool& drawSimplifiedInit) { 
    PyDeprecated("visualizationSettings", "nodes.drawNodesAsPoint", "VisualizationSettings parameter nodes.drawNodesAsPoint is deprecated! use nodes.drawSimplified instead!");
    drawSimplified= (const bool&)drawSimplifiedInit; 
    }
inline bool VSettingsNodes::PyGetDrawNodesAsPoint() const { 
    PyDeprecated("visualizationSettings", "nodes.drawNodesAsPoint", "VisualizationSettings parameter nodes.drawNodesAsPoint is deprecated! use nodes.drawSimplified instead!");
    return bool(drawSimplified); 
    }

inline void VSettingsConnectors::PySetContactPointsDefaultSize(const float& pointsSizeInit) { 
    PyDeprecated("visualizationSettings", "connectors.contactPointsDefaultSize", "VisualizationSettings parameter connectors.contactPointsDefaultSize is deprecated! use contact.pointsSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("connectors.contactPointsDefaultSize is deprecated and forwards to contact.pointsSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.pointsSize= (const float&)pointsSizeInit; 
    }
inline float VSettingsConnectors::PyGetContactPointsDefaultSize() const { 
    PyDeprecated("visualizationSettings", "connectors.contactPointsDefaultSize", "VisualizationSettings parameter connectors.contactPointsDefaultSize is deprecated! use contact.pointsSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("connectors.contactPointsDefaultSize is deprecated and forwards to contact.pointsSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->contact.pointsSize); 
    }

inline void VSettingsConnectors::PySetShowContact(const bool& curvesInit) { 
    PyDeprecated("visualizationSettings", "connectors.showContact", "VisualizationSettings parameter connectors.showContact is deprecated! use contact.show.curves instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("connectors.showContact is deprecated and forwards to contact.show.curves, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.curves= (const bool&)curvesInit; 
    }
inline bool VSettingsConnectors::PyGetShowContact() const { 
    PyDeprecated("visualizationSettings", "connectors.showContact", "VisualizationSettings parameter connectors.showContact is deprecated! use contact.show.curves instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("connectors.showContact is deprecated and forwards to contact.show.curves, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.curves); 
    }

inline void VSettingsContact::PySetColorBoundingBoxes(const std::array<float,4>& boundingBoxesInit) { 
    PyDeprecated("visualizationSettings", "contact.colorBoundingBoxes", "VisualizationSettings parameter contact.colorBoundingBoxes is deprecated! use contact.color.boundingBoxes instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorBoundingBoxes is deprecated and forwards to contact.color.boundingBoxes, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.color.boundingBoxes= (const Float4&)boundingBoxesInit; 
    }
inline std::array<float,4> VSettingsContact::PyGetColorBoundingBoxes() const { 
    PyDeprecated("visualizationSettings", "contact.colorBoundingBoxes", "VisualizationSettings parameter contact.colorBoundingBoxes is deprecated! use contact.color.boundingBoxes instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorBoundingBoxes is deprecated and forwards to contact.color.boundingBoxes, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->contact.color.boundingBoxes); 
    }

inline void VSettingsContact::PySetColorSearchTree(const std::array<float,4>& searchTreeInit) { 
    PyDeprecated("visualizationSettings", "contact.colorSearchTree", "VisualizationSettings parameter contact.colorSearchTree is deprecated! use contact.color.searchTree instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorSearchTree is deprecated and forwards to contact.color.searchTree, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.color.searchTree= (const Float4&)searchTreeInit; 
    }
inline std::array<float,4> VSettingsContact::PyGetColorSearchTree() const { 
    PyDeprecated("visualizationSettings", "contact.colorSearchTree", "VisualizationSettings parameter contact.colorSearchTree is deprecated! use contact.color.searchTree instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorSearchTree is deprecated and forwards to contact.color.searchTree, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->contact.color.searchTree); 
    }

inline void VSettingsContact::PySetColorSpheres(const std::array<float,4>& spheresInit) { 
    PyDeprecated("visualizationSettings", "contact.colorSpheres", "VisualizationSettings parameter contact.colorSpheres is deprecated! use contact.color.spheres instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorSpheres is deprecated and forwards to contact.color.spheres, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.color.spheres= (const Float4&)spheresInit; 
    }
inline std::array<float,4> VSettingsContact::PyGetColorSpheres() const { 
    PyDeprecated("visualizationSettings", "contact.colorSpheres", "VisualizationSettings parameter contact.colorSpheres is deprecated! use contact.color.spheres instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorSpheres is deprecated and forwards to contact.color.spheres, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->contact.color.spheres); 
    }

inline void VSettingsContact::PySetColorTori(const std::array<float,4>& toriInit) { 
    PyDeprecated("visualizationSettings", "contact.colorTori", "VisualizationSettings parameter contact.colorTori is deprecated! use contact.color.tori instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorTori is deprecated and forwards to contact.color.tori, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.color.tori= (const Float4&)toriInit; 
    }
inline std::array<float,4> VSettingsContact::PyGetColorTori() const { 
    PyDeprecated("visualizationSettings", "contact.colorTori", "VisualizationSettings parameter contact.colorTori is deprecated! use contact.color.tori instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorTori is deprecated and forwards to contact.color.tori, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->contact.color.tori); 
    }

inline void VSettingsContact::PySetColorTriangles(const std::array<float,4>& trianglesInit) { 
    PyDeprecated("visualizationSettings", "contact.colorTriangles", "VisualizationSettings parameter contact.colorTriangles is deprecated! use contact.color.triangles instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorTriangles is deprecated and forwards to contact.color.triangles, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.color.triangles= (const Float4&)trianglesInit; 
    }
inline std::array<float,4> VSettingsContact::PyGetColorTriangles() const { 
    PyDeprecated("visualizationSettings", "contact.colorTriangles", "VisualizationSettings parameter contact.colorTriangles is deprecated! use contact.color.triangles instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.colorTriangles is deprecated and forwards to contact.color.triangles, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->contact.color.triangles); 
    }

inline void VSettingsContact::PySetContactForcesFactor(const float& forcesFactorInit) { 
    PyDeprecated("visualizationSettings", "contact.contactForcesFactor", "VisualizationSettings parameter contact.contactForcesFactor is deprecated! use contact.forcesFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.contactForcesFactor is deprecated and forwards to contact.forcesFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.forcesFactor= (const float&)forcesFactorInit; 
    }
inline float VSettingsContact::PyGetContactForcesFactor() const { 
    PyDeprecated("visualizationSettings", "contact.contactForcesFactor", "VisualizationSettings parameter contact.contactForcesFactor is deprecated! use contact.forcesFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.contactForcesFactor is deprecated and forwards to contact.forcesFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->contact.forcesFactor); 
    }

inline void VSettingsContact::PySetContactForcesRadius(const float& forcesRadiusInit) { 
    PyDeprecated("visualizationSettings", "contact.contactForcesRadius", "VisualizationSettings parameter contact.contactForcesRadius is deprecated! use contact.forcesRadius instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.contactForcesRadius is deprecated and forwards to contact.forcesRadius, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.forcesRadius= (const float&)forcesRadiusInit; 
    }
inline float VSettingsContact::PyGetContactForcesRadius() const { 
    PyDeprecated("visualizationSettings", "contact.contactForcesRadius", "VisualizationSettings parameter contact.contactForcesRadius is deprecated! use contact.forcesRadius instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.contactForcesRadius is deprecated and forwards to contact.forcesRadius, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->contact.forcesRadius); 
    }

inline void VSettingsContact::PySetContactPointsDefaultSize(const float& pointsSizeInit) { 
    PyDeprecated("visualizationSettings", "contact.contactPointsDefaultSize", "VisualizationSettings parameter contact.contactPointsDefaultSize is deprecated! use contact.pointsSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.contactPointsDefaultSize is deprecated and forwards to contact.pointsSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.pointsSize= (const float&)pointsSizeInit; 
    }
inline float VSettingsContact::PyGetContactPointsDefaultSize() const { 
    PyDeprecated("visualizationSettings", "contact.contactPointsDefaultSize", "VisualizationSettings parameter contact.contactPointsDefaultSize is deprecated! use contact.pointsSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.contactPointsDefaultSize is deprecated and forwards to contact.pointsSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->contact.pointsSize); 
    }

inline void VSettingsContact::PySetShowBoundingBoxes(const bool& boundingBoxesInit) { 
    PyDeprecated("visualizationSettings", "contact.showBoundingBoxes", "VisualizationSettings parameter contact.showBoundingBoxes is deprecated! use contact.show.boundingBoxes instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showBoundingBoxes is deprecated and forwards to contact.show.boundingBoxes, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.boundingBoxes= (const bool&)boundingBoxesInit; 
    }
inline bool VSettingsContact::PyGetShowBoundingBoxes() const { 
    PyDeprecated("visualizationSettings", "contact.showBoundingBoxes", "VisualizationSettings parameter contact.showBoundingBoxes is deprecated! use contact.show.boundingBoxes instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showBoundingBoxes is deprecated and forwards to contact.show.boundingBoxes, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.boundingBoxes); 
    }

inline void VSettingsContact::PySetShowContactForces(const bool& forcesInit) { 
    PyDeprecated("visualizationSettings", "contact.showContactForces", "VisualizationSettings parameter contact.showContactForces is deprecated! use contact.show.forces instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showContactForces is deprecated and forwards to contact.show.forces, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.forces= (const bool&)forcesInit; 
    }
inline bool VSettingsContact::PyGetShowContactForces() const { 
    PyDeprecated("visualizationSettings", "contact.showContactForces", "VisualizationSettings parameter contact.showContactForces is deprecated! use contact.show.forces instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showContactForces is deprecated and forwards to contact.show.forces, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.forces); 
    }

inline void VSettingsContact::PySetShowContactForcesValues(const bool& forceValuesInit) { 
    PyDeprecated("visualizationSettings", "contact.showContactForcesValues", "VisualizationSettings parameter contact.showContactForcesValues is deprecated! use contact.show.forceValues instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showContactForcesValues is deprecated and forwards to contact.show.forceValues, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.forceValues= (const bool&)forceValuesInit; 
    }
inline bool VSettingsContact::PyGetShowContactForcesValues() const { 
    PyDeprecated("visualizationSettings", "contact.showContactForcesValues", "VisualizationSettings parameter contact.showContactForcesValues is deprecated! use contact.show.forceValues instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showContactForcesValues is deprecated and forwards to contact.show.forceValues, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.forceValues); 
    }

inline void VSettingsContact::PySetShowSearchTree(const bool& searchTreeInit) { 
    PyDeprecated("visualizationSettings", "contact.showSearchTree", "VisualizationSettings parameter contact.showSearchTree is deprecated! use contact.show.searchTree instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSearchTree is deprecated and forwards to contact.show.searchTree, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.searchTree= (const bool&)searchTreeInit; 
    }
inline bool VSettingsContact::PyGetShowSearchTree() const { 
    PyDeprecated("visualizationSettings", "contact.showSearchTree", "VisualizationSettings parameter contact.showSearchTree is deprecated! use contact.show.searchTree instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSearchTree is deprecated and forwards to contact.show.searchTree, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.searchTree); 
    }

inline void VSettingsContact::PySetShowSearchTreeCells(const bool& searchTreeCellsInit) { 
    PyDeprecated("visualizationSettings", "contact.showSearchTreeCells", "VisualizationSettings parameter contact.showSearchTreeCells is deprecated! use contact.show.searchTreeCells instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSearchTreeCells is deprecated and forwards to contact.show.searchTreeCells, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.searchTreeCells= (const bool&)searchTreeCellsInit; 
    }
inline bool VSettingsContact::PyGetShowSearchTreeCells() const { 
    PyDeprecated("visualizationSettings", "contact.showSearchTreeCells", "VisualizationSettings parameter contact.showSearchTreeCells is deprecated! use contact.show.searchTreeCells instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSearchTreeCells is deprecated and forwards to contact.show.searchTreeCells, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.searchTreeCells); 
    }

inline void VSettingsContact::PySetShowSpheres(const bool& spheresInit) { 
    PyDeprecated("visualizationSettings", "contact.showSpheres", "VisualizationSettings parameter contact.showSpheres is deprecated! use contact.show.spheres instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSpheres is deprecated and forwards to contact.show.spheres, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.spheres= (const bool&)spheresInit; 
    }
inline bool VSettingsContact::PyGetShowSpheres() const { 
    PyDeprecated("visualizationSettings", "contact.showSpheres", "VisualizationSettings parameter contact.showSpheres is deprecated! use contact.show.spheres instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSpheres is deprecated and forwards to contact.show.spheres, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.spheres); 
    }

inline void VSettingsContact::PySetShowSurfaceNormals(const bool& surfaceNormalsInit) { 
    PyDeprecated("visualizationSettings", "contact.showSurfaceNormals", "VisualizationSettings parameter contact.showSurfaceNormals is deprecated! use contact.show.surfaceNormals instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSurfaceNormals is deprecated and forwards to contact.show.surfaceNormals, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.surfaceNormals= (const bool&)surfaceNormalsInit; 
    }
inline bool VSettingsContact::PyGetShowSurfaceNormals() const { 
    PyDeprecated("visualizationSettings", "contact.showSurfaceNormals", "VisualizationSettings parameter contact.showSurfaceNormals is deprecated! use contact.show.surfaceNormals instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showSurfaceNormals is deprecated and forwards to contact.show.surfaceNormals, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.surfaceNormals); 
    }

inline void VSettingsContact::PySetShowTori(const bool& toriInit) { 
    PyDeprecated("visualizationSettings", "contact.showTori", "VisualizationSettings parameter contact.showTori is deprecated! use contact.show.tori instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showTori is deprecated and forwards to contact.show.tori, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.tori= (const bool&)toriInit; 
    }
inline bool VSettingsContact::PyGetShowTori() const { 
    PyDeprecated("visualizationSettings", "contact.showTori", "VisualizationSettings parameter contact.showTori is deprecated! use contact.show.tori instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showTori is deprecated and forwards to contact.show.tori, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.tori); 
    }

inline void VSettingsContact::PySetShowTriangles(const bool& trianglesInit) { 
    PyDeprecated("visualizationSettings", "contact.showTriangles", "VisualizationSettings parameter contact.showTriangles is deprecated! use contact.show.triangles instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showTriangles is deprecated and forwards to contact.show.triangles, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->contact.show.triangles= (const bool&)trianglesInit; 
    }
inline bool VSettingsContact::PyGetShowTriangles() const { 
    PyDeprecated("visualizationSettings", "contact.showTriangles", "VisualizationSettings parameter contact.showTriangles is deprecated! use contact.show.triangles instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("contact.showTriangles is deprecated and forwards to contact.show.triangles, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->contact.show.triangles); 
    }

inline void VSettingsWindowDeprecated::PySetAlwaysOnTop(const bool& alwaysOnTopInit) { 
    PyDeprecated("visualizationSettings", "window.alwaysOnTop", "VisualizationSettings parameter window.alwaysOnTop is deprecated! use view0.window.alwaysOnTop instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.alwaysOnTop is deprecated and forwards to view0.window.alwaysOnTop, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.alwaysOnTop= (const bool&)alwaysOnTopInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetAlwaysOnTop() const { 
    PyDeprecated("visualizationSettings", "window.alwaysOnTop", "VisualizationSettings parameter window.alwaysOnTop is deprecated! use view0.window.alwaysOnTop instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.alwaysOnTop is deprecated and forwards to view0.window.alwaysOnTop, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.alwaysOnTop); 
    }

inline void VSettingsWindowDeprecated::PySetIgnoreKeys(const bool& ignoreKeysInit) { 
    PyDeprecated("visualizationSettings", "window.ignoreKeys", "VisualizationSettings parameter window.ignoreKeys is deprecated! use interactive.ignoreKeys instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.ignoreKeys is deprecated and forwards to interactive.ignoreKeys, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.ignoreKeys= (const bool&)ignoreKeysInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetIgnoreKeys() const { 
    PyDeprecated("visualizationSettings", "window.ignoreKeys", "VisualizationSettings parameter window.ignoreKeys is deprecated! use interactive.ignoreKeys instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.ignoreKeys is deprecated and forwards to interactive.ignoreKeys, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->interactive.ignoreKeys); 
    }

inline void VSettingsWindowDeprecated::PySetKeyPressUserFunction(const std::function<bool(int, int, int)>& keyPressUserFunctionInit) { 
    PyDeprecated("visualizationSettings", "window.keyPressUserFunction", "VisualizationSettings parameter window.keyPressUserFunction is deprecated! use interactive.keyPressUserFunction instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.keyPressUserFunction is deprecated and forwards to interactive.keyPressUserFunction, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.keyPressUserFunction= (const std::function<bool(int, int, int)>&)keyPressUserFunctionInit; 
    }
inline std::function<bool(int, int, int)> VSettingsWindowDeprecated::PyGetKeyPressUserFunction() const { 
    PyDeprecated("visualizationSettings", "window.keyPressUserFunction", "VisualizationSettings parameter window.keyPressUserFunction is deprecated! use interactive.keyPressUserFunction instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.keyPressUserFunction is deprecated and forwards to interactive.keyPressUserFunction, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::function<bool(int, int, int)>(backlink->interactive.keyPressUserFunction); 
    }

inline void VSettingsWindowDeprecated::PySetLimitWindowToScreenSize(const bool& limitWindowToScreenSizeInit) { 
    PyDeprecated("visualizationSettings", "window.limitWindowToScreenSize", "VisualizationSettings parameter window.limitWindowToScreenSize is deprecated! use general.limitWindowToScreenSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.limitWindowToScreenSize is deprecated and forwards to general.limitWindowToScreenSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.limitWindowToScreenSize= (const bool&)limitWindowToScreenSizeInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetLimitWindowToScreenSize() const { 
    PyDeprecated("visualizationSettings", "window.limitWindowToScreenSize", "VisualizationSettings parameter window.limitWindowToScreenSize is deprecated! use general.limitWindowToScreenSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.limitWindowToScreenSize is deprecated and forwards to general.limitWindowToScreenSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->general.limitWindowToScreenSize); 
    }

inline void VSettingsWindowDeprecated::PySetMaximize(const bool& maximizeInit) { 
    PyDeprecated("visualizationSettings", "window.maximize", "VisualizationSettings parameter window.maximize is deprecated! use view0.window.maximize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.maximize is deprecated and forwards to view0.window.maximize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.maximize= (const bool&)maximizeInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetMaximize() const { 
    PyDeprecated("visualizationSettings", "window.maximize", "VisualizationSettings parameter window.maximize is deprecated! use view0.window.maximize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.maximize is deprecated and forwards to view0.window.maximize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.maximize); 
    }

inline void VSettingsWindowDeprecated::PySetReallyQuitTimeLimit(const Real& reallyQuitTimeLimitInit) { 
    PyDeprecated("visualizationSettings", "window.reallyQuitTimeLimit", "VisualizationSettings parameter window.reallyQuitTimeLimit is deprecated! use general.reallyQuitTimeLimit instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.reallyQuitTimeLimit is deprecated and forwards to general.reallyQuitTimeLimit, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.reallyQuitTimeLimit= (const Real&)reallyQuitTimeLimitInit; 
    }
inline Real VSettingsWindowDeprecated::PyGetReallyQuitTimeLimit() const { 
    PyDeprecated("visualizationSettings", "window.reallyQuitTimeLimit", "VisualizationSettings parameter window.reallyQuitTimeLimit is deprecated! use general.reallyQuitTimeLimit instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.reallyQuitTimeLimit is deprecated and forwards to general.reallyQuitTimeLimit, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Real(backlink->general.reallyQuitTimeLimit); 
    }

inline void VSettingsWindowDeprecated::PySetRenderWindowSize(const std::array<Index,2>& renderWindowSizeInit) { 
    PyDeprecated("visualizationSettings", "window.renderWindowSize", "VisualizationSettings parameter window.renderWindowSize is deprecated! use view0.window.renderWindowSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.renderWindowSize is deprecated and forwards to view0.window.renderWindowSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.renderWindowSize= (const Index2&)renderWindowSizeInit; 
    }
inline std::array<Index,2> VSettingsWindowDeprecated::PyGetRenderWindowSize() const { 
    PyDeprecated("visualizationSettings", "window.renderWindowSize", "VisualizationSettings parameter window.renderWindowSize is deprecated! use view0.window.renderWindowSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.renderWindowSize is deprecated and forwards to view0.window.renderWindowSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<Index,2>(backlink->view0.window.renderWindowSize); 
    }

inline void VSettingsWindowDeprecated::PySetShowMouseCoordinates(const bool& showMouseCoordinatesInit) { 
    PyDeprecated("visualizationSettings", "window.showMouseCoordinates", "VisualizationSettings parameter window.showMouseCoordinates is deprecated! use view0.window.showMouseCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.showMouseCoordinates is deprecated and forwards to view0.window.showMouseCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.showMouseCoordinates= (const bool&)showMouseCoordinatesInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetShowMouseCoordinates() const { 
    PyDeprecated("visualizationSettings", "window.showMouseCoordinates", "VisualizationSettings parameter window.showMouseCoordinates is deprecated! use view0.window.showMouseCoordinates instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.showMouseCoordinates is deprecated and forwards to view0.window.showMouseCoordinates, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.showMouseCoordinates); 
    }

inline void VSettingsWindowDeprecated::PySetShowRenderStateInfo(const bool& showRenderStateInfoInit) { 
    PyDeprecated("visualizationSettings", "window.showRenderStateInfo", "VisualizationSettings parameter window.showRenderStateInfo is deprecated! use view0.window.showRenderStateInfo instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.showRenderStateInfo is deprecated and forwards to view0.window.showRenderStateInfo, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.showRenderStateInfo= (const bool&)showRenderStateInfoInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetShowRenderStateInfo() const { 
    PyDeprecated("visualizationSettings", "window.showRenderStateInfo", "VisualizationSettings parameter window.showRenderStateInfo is deprecated! use view0.window.showRenderStateInfo instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.showRenderStateInfo is deprecated and forwards to view0.window.showRenderStateInfo, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.showRenderStateInfo); 
    }

inline void VSettingsWindowDeprecated::PySetShowWindow(const bool& showWindowInit) { 
    PyDeprecated("visualizationSettings", "window.showWindow", "VisualizationSettings parameter window.showWindow is deprecated! use view0.window.showWindow instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.showWindow is deprecated and forwards to view0.window.showWindow, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.showWindow= (const bool&)showWindowInit; 
    }
inline bool VSettingsWindowDeprecated::PyGetShowWindow() const { 
    PyDeprecated("visualizationSettings", "window.showWindow", "VisualizationSettings parameter window.showWindow is deprecated! use view0.window.showWindow instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.showWindow is deprecated and forwards to view0.window.showWindow, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.showWindow); 
    }

inline void VSettingsWindowDeprecated::PySetStartupTimeout(const Index& rendererStartupTimeoutInit) { 
    PyDeprecated("visualizationSettings", "window.startupTimeout", "VisualizationSettings parameter window.startupTimeout is deprecated! use general.rendererStartupTimeout instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.startupTimeout is deprecated and forwards to general.rendererStartupTimeout, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->general.rendererStartupTimeout= (const Index&)rendererStartupTimeoutInit; 
    }
inline Index VSettingsWindowDeprecated::PyGetStartupTimeout() const { 
    PyDeprecated("visualizationSettings", "window.startupTimeout", "VisualizationSettings parameter window.startupTimeout is deprecated! use general.rendererStartupTimeout instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("window.startupTimeout is deprecated and forwards to general.rendererStartupTimeout, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->general.rendererStartupTimeout); 
    }

inline void VSettingsDialogs::PySetFontScalingMacOS(const float& fontScalingInit) { 
    PyDeprecated("visualizationSettings", "dialogs.fontScalingMacOS", "VisualizationSettings parameter dialogs.fontScalingMacOS is deprecated! use dialogs.fontScaling instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("dialogs.fontScalingMacOS is deprecated and forwards to dialogs.fontScaling, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->dialogs.fontScaling= (const float&)fontScalingInit; 
    }
inline float VSettingsDialogs::PyGetFontScalingMacOS() const { 
    PyDeprecated("visualizationSettings", "dialogs.fontScalingMacOS", "VisualizationSettings parameter dialogs.fontScalingMacOS is deprecated! use dialogs.fontScaling instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("dialogs.fontScalingMacOS is deprecated and forwards to dialogs.fontScaling, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->dialogs.fontScaling); 
    }

inline void VSettingsRaytracer::PySetAmbientLightColor(const std::array<float,4>& lightModelAmbientInit) { 
    PyDeprecated("visualizationSettings", "raytracer.ambientLightColor", "VisualizationSettings parameter raytracer.ambientLightColor is deprecated! use openGL.lightModelAmbient instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.ambientLightColor is deprecated and forwards to openGL.lightModelAmbient, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.lightModelAmbient= (const Float4&)lightModelAmbientInit; 
    }
inline std::array<float,4> VSettingsRaytracer::PyGetAmbientLightColor() const { 
    PyDeprecated("visualizationSettings", "raytracer.ambientLightColor", "VisualizationSettings parameter raytracer.ambientLightColor is deprecated! use openGL.lightModelAmbient instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.ambientLightColor is deprecated and forwards to openGL.lightModelAmbient, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->openGL.lightModelAmbient); 
    }

inline void VSettingsRaytracer::PySetBackgroundColorReflections(const std::array<float,4>& backgroundColorReflectionsInit) { 
    PyDeprecated("visualizationSettings", "raytracer.backgroundColorReflections", "VisualizationSettings parameter raytracer.backgroundColorReflections is deprecated! use raytracer.advanced.backgroundColorReflections instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.backgroundColorReflections is deprecated and forwards to raytracer.advanced.backgroundColorReflections, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.backgroundColorReflections= (const Float4&)backgroundColorReflectionsInit; 
    }
inline std::array<float,4> VSettingsRaytracer::PyGetBackgroundColorReflections() const { 
    PyDeprecated("visualizationSettings", "raytracer.backgroundColorReflections", "VisualizationSettings parameter raytracer.backgroundColorReflections is deprecated! use raytracer.advanced.backgroundColorReflections instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.backgroundColorReflections is deprecated and forwards to raytracer.advanced.backgroundColorReflections, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->raytracer.advanced.backgroundColorReflections); 
    }

inline void VSettingsRaytracer::PySetEnable(const bool& useRaytracerInit) { 
    PyDeprecated("visualizationSettings", "raytracer.enable", "VisualizationSettings parameter raytracer.enable is deprecated! use view0.camera.useRaytracer instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.enable is deprecated and forwards to view0.camera.useRaytracer, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.useRaytracer= (const bool&)useRaytracerInit; 
    }
inline bool VSettingsRaytracer::PyGetEnable() const { 
    PyDeprecated("visualizationSettings", "raytracer.enable", "VisualizationSettings parameter raytracer.enable is deprecated! use view0.camera.useRaytracer instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.enable is deprecated and forwards to view0.camera.useRaytracer, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.camera.useRaytracer); 
    }

inline void VSettingsRaytracer::PySetLightRadius(const float& lightRadiusInit) { 
    PyDeprecated("visualizationSettings", "raytracer.lightRadius", "VisualizationSettings parameter raytracer.lightRadius is deprecated! use openGL.light0.lightRadius instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.lightRadius is deprecated and forwards to openGL.light0.lightRadius, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.lightRadius= (const float&)lightRadiusInit; 
    }
inline float VSettingsRaytracer::PyGetLightRadius() const { 
    PyDeprecated("visualizationSettings", "raytracer.lightRadius", "VisualizationSettings parameter raytracer.lightRadius is deprecated! use openGL.light0.lightRadius instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.lightRadius is deprecated and forwards to openGL.light0.lightRadius, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.lightRadius); 
    }

inline void VSettingsRaytracer::PySetSearchTreeFactor(const Index& searchTreeFactorInit) { 
    PyDeprecated("visualizationSettings", "raytracer.searchTreeFactor", "VisualizationSettings parameter raytracer.searchTreeFactor is deprecated! use raytracer.advanced.searchTreeFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.searchTreeFactor is deprecated and forwards to raytracer.advanced.searchTreeFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.searchTreeFactor= (const Index&)searchTreeFactorInit; 
    }
inline Index VSettingsRaytracer::PyGetSearchTreeFactor() const { 
    PyDeprecated("visualizationSettings", "raytracer.searchTreeFactor", "VisualizationSettings parameter raytracer.searchTreeFactor is deprecated! use raytracer.advanced.searchTreeFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.searchTreeFactor is deprecated and forwards to raytracer.advanced.searchTreeFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->raytracer.advanced.searchTreeFactor); 
    }

inline void VSettingsRaytracer::PySetShadowScalingFactor(const Index& shadowScalingFactorInit) { 
    PyDeprecated("visualizationSettings", "raytracer.shadowScalingFactor", "VisualizationSettings parameter raytracer.shadowScalingFactor is deprecated! use raytracer.advanced.shadowScalingFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.shadowScalingFactor is deprecated and forwards to raytracer.advanced.shadowScalingFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.shadowScalingFactor= (const Index&)shadowScalingFactorInit; 
    }
inline Index VSettingsRaytracer::PyGetShadowScalingFactor() const { 
    PyDeprecated("visualizationSettings", "raytracer.shadowScalingFactor", "VisualizationSettings parameter raytracer.shadowScalingFactor is deprecated! use raytracer.advanced.shadowScalingFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.shadowScalingFactor is deprecated and forwards to raytracer.advanced.shadowScalingFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->raytracer.advanced.shadowScalingFactor); 
    }

inline void VSettingsRaytracer::PySetShadowSmoothingSteps(const Index& shadowSmoothingStepsInit) { 
    PyDeprecated("visualizationSettings", "raytracer.shadowSmoothingSteps", "VisualizationSettings parameter raytracer.shadowSmoothingSteps is deprecated! use raytracer.advanced.shadowSmoothingSteps instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.shadowSmoothingSteps is deprecated and forwards to raytracer.advanced.shadowSmoothingSteps, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.shadowSmoothingSteps= (const Index&)shadowSmoothingStepsInit; 
    }
inline Index VSettingsRaytracer::PyGetShadowSmoothingSteps() const { 
    PyDeprecated("visualizationSettings", "raytracer.shadowSmoothingSteps", "VisualizationSettings parameter raytracer.shadowSmoothingSteps is deprecated! use raytracer.advanced.shadowSmoothingSteps instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.shadowSmoothingSteps is deprecated and forwards to raytracer.advanced.shadowSmoothingSteps, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->raytracer.advanced.shadowSmoothingSteps); 
    }

inline void VSettingsRaytracer::PySetShowText(const bool& showTextInit) { 
    PyDeprecated("visualizationSettings", "raytracer.showText", "VisualizationSettings parameter raytracer.showText is deprecated! use raytracer.advanced.showText instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.showText is deprecated and forwards to raytracer.advanced.showText, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.showText= (const bool&)showTextInit; 
    }
inline bool VSettingsRaytracer::PyGetShowText() const { 
    PyDeprecated("visualizationSettings", "raytracer.showText", "VisualizationSettings parameter raytracer.showText is deprecated! use raytracer.advanced.showText instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.showText is deprecated and forwards to raytracer.advanced.showText, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->raytracer.advanced.showText); 
    }

inline void VSettingsRaytracer::PySetTilesPerThread(const Index& tilesPerThreadInit) { 
    PyDeprecated("visualizationSettings", "raytracer.tilesPerThread", "VisualizationSettings parameter raytracer.tilesPerThread is deprecated! use raytracer.advanced.tilesPerThread instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.tilesPerThread is deprecated and forwards to raytracer.advanced.tilesPerThread, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.tilesPerThread= (const Index&)tilesPerThreadInit; 
    }
inline Index VSettingsRaytracer::PyGetTilesPerThread() const { 
    PyDeprecated("visualizationSettings", "raytracer.tilesPerThread", "VisualizationSettings parameter raytracer.tilesPerThread is deprecated! use raytracer.advanced.tilesPerThread instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.tilesPerThread is deprecated and forwards to raytracer.advanced.tilesPerThread, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->raytracer.advanced.tilesPerThread); 
    }

inline void VSettingsRaytracer::PySetZBiasLines(const float& zBiasLinesInit) { 
    PyDeprecated("visualizationSettings", "raytracer.zBiasLines", "VisualizationSettings parameter raytracer.zBiasLines is deprecated! use raytracer.advanced.zBiasLines instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.zBiasLines is deprecated and forwards to raytracer.advanced.zBiasLines, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->raytracer.advanced.zBiasLines= (const float&)zBiasLinesInit; 
    }
inline float VSettingsRaytracer::PyGetZBiasLines() const { 
    PyDeprecated("visualizationSettings", "raytracer.zBiasLines", "VisualizationSettings parameter raytracer.zBiasLines is deprecated! use raytracer.advanced.zBiasLines instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.zBiasLines is deprecated and forwards to raytracer.advanced.zBiasLines, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->raytracer.advanced.zBiasLines); 
    }

inline void VSettingsRaytracer::PySetZOffsetCamera(const float& dummyInit) { 
    PyDeprecated("visualizationSettings", "raytracer.zOffsetCamera", "VisualizationSettings parameter raytracer.zOffsetCamera is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.zOffsetCamera is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummy= (const float&)dummyInit; 
    }
inline float VSettingsRaytracer::PyGetZOffsetCamera() const { 
    PyDeprecated("visualizationSettings", "raytracer.zOffsetCamera", "VisualizationSettings parameter raytracer.zOffsetCamera is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("raytracer.zOffsetCamera is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.dummy); 
    }

inline void VSettingsOpenGLAdvanced::PySetTextLineSmooth(const bool& dummyBoolInit) { 
    PyDeprecated("visualizationSettings", "advanced.textLineSmooth", "VisualizationSettings parameter advanced.textLineSmooth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("advanced.textLineSmooth is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool VSettingsOpenGLAdvanced::PyGetTextLineSmooth() const { 
    PyDeprecated("visualizationSettings", "advanced.textLineSmooth", "VisualizationSettings parameter advanced.textLineSmooth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("advanced.textLineSmooth is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.dummyBool); 
    }

inline void VSettingsOpenGLAdvanced::PySetTextLineWidth(const float& dummyInit) { 
    PyDeprecated("visualizationSettings", "advanced.textLineWidth", "VisualizationSettings parameter advanced.textLineWidth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("advanced.textLineWidth is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummy= (const float&)dummyInit; 
    }
inline float VSettingsOpenGLAdvanced::PyGetTextLineWidth() const { 
    PyDeprecated("visualizationSettings", "advanced.textLineWidth", "VisualizationSettings parameter advanced.textLineWidth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("advanced.textLineWidth is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.dummy); 
    }

inline void VSettingsOpenGL::PySetClippingPlaneColor(const std::array<float,4>& clippingPlaneColorInit) { 
    PyDeprecated("visualizationSettings", "openGL.clippingPlaneColor", "VisualizationSettings parameter openGL.clippingPlaneColor is deprecated! use openGL.advanced.clippingPlaneColor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.clippingPlaneColor is deprecated and forwards to openGL.advanced.clippingPlaneColor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.clippingPlaneColor= (const Float4&)clippingPlaneColorInit; 
    }
inline std::array<float,4> VSettingsOpenGL::PyGetClippingPlaneColor() const { 
    PyDeprecated("visualizationSettings", "openGL.clippingPlaneColor", "VisualizationSettings parameter openGL.clippingPlaneColor is deprecated! use openGL.advanced.clippingPlaneColor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.clippingPlaneColor is deprecated and forwards to openGL.advanced.clippingPlaneColor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->openGL.advanced.clippingPlaneColor); 
    }

inline void VSettingsOpenGL::PySetClippingPlaneDistance(const float& clippingPlaneDistanceInit) { 
    PyDeprecated("visualizationSettings", "openGL.clippingPlaneDistance", "VisualizationSettings parameter openGL.clippingPlaneDistance is deprecated! use view0.camera.clippingPlaneDistance instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.clippingPlaneDistance is deprecated and forwards to view0.camera.clippingPlaneDistance, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.clippingPlaneDistance= (const float&)clippingPlaneDistanceInit; 
    }
inline float VSettingsOpenGL::PyGetClippingPlaneDistance() const { 
    PyDeprecated("visualizationSettings", "openGL.clippingPlaneDistance", "VisualizationSettings parameter openGL.clippingPlaneDistance is deprecated! use view0.camera.clippingPlaneDistance instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.clippingPlaneDistance is deprecated and forwards to view0.camera.clippingPlaneDistance, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->view0.camera.clippingPlaneDistance); 
    }

inline void VSettingsOpenGL::PySetClippingPlaneNormal(const std::array<float,3>& clippingPlaneNormalInit) { 
    PyDeprecated("visualizationSettings", "openGL.clippingPlaneNormal", "VisualizationSettings parameter openGL.clippingPlaneNormal is deprecated! use view0.camera.clippingPlaneNormal instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.clippingPlaneNormal is deprecated and forwards to view0.camera.clippingPlaneNormal, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.clippingPlaneNormal= (const Float3&)clippingPlaneNormalInit; 
    }
inline std::array<float,3> VSettingsOpenGL::PyGetClippingPlaneNormal() const { 
    PyDeprecated("visualizationSettings", "openGL.clippingPlaneNormal", "VisualizationSettings parameter openGL.clippingPlaneNormal is deprecated! use view0.camera.clippingPlaneNormal instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.clippingPlaneNormal is deprecated and forwards to view0.camera.clippingPlaneNormal, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,3>(backlink->view0.camera.clippingPlaneNormal); 
    }

inline void VSettingsOpenGL::PySetDepthSorting(const bool& depthSortingInit) { 
    PyDeprecated("visualizationSettings", "openGL.depthSorting", "VisualizationSettings parameter openGL.depthSorting is deprecated! use openGL.advanced.depthSorting instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.depthSorting is deprecated and forwards to openGL.advanced.depthSorting, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.depthSorting= (const bool&)depthSortingInit; 
    }
inline bool VSettingsOpenGL::PyGetDepthSorting() const { 
    PyDeprecated("visualizationSettings", "openGL.depthSorting", "VisualizationSettings parameter openGL.depthSorting is deprecated! use openGL.advanced.depthSorting instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.depthSorting is deprecated and forwards to openGL.advanced.depthSorting, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.advanced.depthSorting); 
    }

inline void VSettingsOpenGL::PySetEnableLight0(const bool& enableInit) { 
    PyDeprecated("visualizationSettings", "openGL.enableLight0", "VisualizationSettings parameter openGL.enableLight0 is deprecated! use openGL.light0.enable instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.enableLight0 is deprecated and forwards to openGL.light0.enable, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.enable= (const bool&)enableInit; 
    }
inline bool VSettingsOpenGL::PyGetEnableLight0() const { 
    PyDeprecated("visualizationSettings", "openGL.enableLight0", "VisualizationSettings parameter openGL.enableLight0 is deprecated! use openGL.light0.enable instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.enableLight0 is deprecated and forwards to openGL.light0.enable, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.light0.enable); 
    }

inline void VSettingsOpenGL::PySetEnableLight1(const bool& enableInit) { 
    PyDeprecated("visualizationSettings", "openGL.enableLight1", "VisualizationSettings parameter openGL.enableLight1 is deprecated! use openGL.light1.enable instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.enableLight1 is deprecated and forwards to openGL.light1.enable, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.enable= (const bool&)enableInit; 
    }
inline bool VSettingsOpenGL::PyGetEnableLight1() const { 
    PyDeprecated("visualizationSettings", "openGL.enableLight1", "VisualizationSettings parameter openGL.enableLight1 is deprecated! use openGL.light1.enable instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.enableLight1 is deprecated and forwards to openGL.light1.enable, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.light1.enable); 
    }

inline void VSettingsOpenGL::PySetEnableLighting(const bool& enableLightingInit) { 
    PyDeprecated("visualizationSettings", "openGL.enableLighting", "VisualizationSettings parameter openGL.enableLighting is deprecated! use openGL.advanced.enableLighting instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.enableLighting is deprecated and forwards to openGL.advanced.enableLighting, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.enableLighting= (const bool&)enableLightingInit; 
    }
inline bool VSettingsOpenGL::PyGetEnableLighting() const { 
    PyDeprecated("visualizationSettings", "openGL.enableLighting", "VisualizationSettings parameter openGL.enableLighting is deprecated! use openGL.advanced.enableLighting instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.enableLighting is deprecated and forwards to openGL.advanced.enableLighting, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.advanced.enableLighting); 
    }

inline void VSettingsOpenGL::PySetFacesTransparent(const bool& facesTransparentInit) { 
    PyDeprecated("visualizationSettings", "openGL.facesTransparent", "VisualizationSettings parameter openGL.facesTransparent is deprecated! use view0.scene.facesTransparent instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.facesTransparent is deprecated and forwards to view0.scene.facesTransparent, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.facesTransparent= (const bool&)facesTransparentInit; 
    }
inline bool VSettingsOpenGL::PyGetFacesTransparent() const { 
    PyDeprecated("visualizationSettings", "openGL.facesTransparent", "VisualizationSettings parameter openGL.facesTransparent is deprecated! use view0.scene.facesTransparent instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.facesTransparent is deprecated and forwards to view0.scene.facesTransparent, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.facesTransparent); 
    }

inline void VSettingsOpenGL::PySetInitialCenterPoint(const std::array<float,3>& initialCenterPointInit) { 
    PyDeprecated("visualizationSettings", "openGL.initialCenterPoint", "VisualizationSettings parameter openGL.initialCenterPoint is deprecated! use openGL.advanced.initialCenterPoint instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialCenterPoint is deprecated and forwards to openGL.advanced.initialCenterPoint, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.initialCenterPoint= (const Float3&)initialCenterPointInit; 
    }
inline std::array<float,3> VSettingsOpenGL::PyGetInitialCenterPoint() const { 
    PyDeprecated("visualizationSettings", "openGL.initialCenterPoint", "VisualizationSettings parameter openGL.initialCenterPoint is deprecated! use openGL.advanced.initialCenterPoint instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialCenterPoint is deprecated and forwards to openGL.advanced.initialCenterPoint, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,3>(backlink->openGL.advanced.initialCenterPoint); 
    }

inline void VSettingsOpenGL::PySetInitialMaxSceneSize(const float& initialMaxSceneSizeInit) { 
    PyDeprecated("visualizationSettings", "openGL.initialMaxSceneSize", "VisualizationSettings parameter openGL.initialMaxSceneSize is deprecated! use openGL.advanced.initialMaxSceneSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialMaxSceneSize is deprecated and forwards to openGL.advanced.initialMaxSceneSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.initialMaxSceneSize= (const float&)initialMaxSceneSizeInit; 
    }
inline float VSettingsOpenGL::PyGetInitialMaxSceneSize() const { 
    PyDeprecated("visualizationSettings", "openGL.initialMaxSceneSize", "VisualizationSettings parameter openGL.initialMaxSceneSize is deprecated! use openGL.advanced.initialMaxSceneSize instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialMaxSceneSize is deprecated and forwards to openGL.advanced.initialMaxSceneSize, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.advanced.initialMaxSceneSize); 
    }

inline void VSettingsOpenGL::PySetInitialModelRotation(const StdArray33F& initialModelRotationInit) { 
    PyDeprecated("visualizationSettings", "openGL.initialModelRotation", "VisualizationSettings parameter openGL.initialModelRotation is deprecated! use openGL.advanced.initialModelRotation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialModelRotation is deprecated and forwards to openGL.advanced.initialModelRotation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.initialModelRotation= (const StdArray33F&)initialModelRotationInit; 
    }
inline StdArray33F VSettingsOpenGL::PyGetInitialModelRotation() const { 
    PyDeprecated("visualizationSettings", "openGL.initialModelRotation", "VisualizationSettings parameter openGL.initialModelRotation is deprecated! use openGL.advanced.initialModelRotation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialModelRotation is deprecated and forwards to openGL.advanced.initialModelRotation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return StdArray33F(backlink->openGL.advanced.initialModelRotation); 
    }

inline void VSettingsOpenGL::PySetInitialZoom(const float& initialZoomInit) { 
    PyDeprecated("visualizationSettings", "openGL.initialZoom", "VisualizationSettings parameter openGL.initialZoom is deprecated! use openGL.advanced.initialZoom instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialZoom is deprecated and forwards to openGL.advanced.initialZoom, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.initialZoom= (const float&)initialZoomInit; 
    }
inline float VSettingsOpenGL::PyGetInitialZoom() const { 
    PyDeprecated("visualizationSettings", "openGL.initialZoom", "VisualizationSettings parameter openGL.initialZoom is deprecated! use openGL.advanced.initialZoom instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.initialZoom is deprecated and forwards to openGL.advanced.initialZoom, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.advanced.initialZoom); 
    }

inline void VSettingsOpenGL::PySetLight0ambient(const float& dummyInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0ambient", "VisualizationSettings parameter openGL.light0ambient is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0ambient is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummy= (const float&)dummyInit; 
    }
inline float VSettingsOpenGL::PyGetLight0ambient() const { 
    PyDeprecated("visualizationSettings", "openGL.light0ambient", "VisualizationSettings parameter openGL.light0ambient is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0ambient is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.dummy); 
    }

inline void VSettingsOpenGL::PySetLight0constantAttenuation(const float& constantAttenuationInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0constantAttenuation", "VisualizationSettings parameter openGL.light0constantAttenuation is deprecated! use openGL.light0.constantAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0constantAttenuation is deprecated and forwards to openGL.light0.constantAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.constantAttenuation= (const float&)constantAttenuationInit; 
    }
inline float VSettingsOpenGL::PyGetLight0constantAttenuation() const { 
    PyDeprecated("visualizationSettings", "openGL.light0constantAttenuation", "VisualizationSettings parameter openGL.light0constantAttenuation is deprecated! use openGL.light0.constantAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0constantAttenuation is deprecated and forwards to openGL.light0.constantAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.constantAttenuation); 
    }

inline void VSettingsOpenGL::PySetLight0diffuse(const float& diffuseInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0diffuse", "VisualizationSettings parameter openGL.light0diffuse is deprecated! use openGL.light0.diffuse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0diffuse is deprecated and forwards to openGL.light0.diffuse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.diffuse= (const float&)diffuseInit; 
    }
inline float VSettingsOpenGL::PyGetLight0diffuse() const { 
    PyDeprecated("visualizationSettings", "openGL.light0diffuse", "VisualizationSettings parameter openGL.light0diffuse is deprecated! use openGL.light0.diffuse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0diffuse is deprecated and forwards to openGL.light0.diffuse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.diffuse); 
    }

inline void VSettingsOpenGL::PySetLight0linearAttenuation(const float& linearAttenuationInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0linearAttenuation", "VisualizationSettings parameter openGL.light0linearAttenuation is deprecated! use openGL.light0.linearAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0linearAttenuation is deprecated and forwards to openGL.light0.linearAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.linearAttenuation= (const float&)linearAttenuationInit; 
    }
inline float VSettingsOpenGL::PyGetLight0linearAttenuation() const { 
    PyDeprecated("visualizationSettings", "openGL.light0linearAttenuation", "VisualizationSettings parameter openGL.light0linearAttenuation is deprecated! use openGL.light0.linearAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0linearAttenuation is deprecated and forwards to openGL.light0.linearAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.linearAttenuation); 
    }

inline void VSettingsOpenGL::PySetLight0position(const std::array<float,4>& positionInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0position", "VisualizationSettings parameter openGL.light0position is deprecated! use openGL.light0.position instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0position is deprecated and forwards to openGL.light0.position, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.position= (const Float4&)positionInit; 
    }
inline std::array<float,4> VSettingsOpenGL::PyGetLight0position() const { 
    PyDeprecated("visualizationSettings", "openGL.light0position", "VisualizationSettings parameter openGL.light0position is deprecated! use openGL.light0.position instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0position is deprecated and forwards to openGL.light0.position, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->openGL.light0.position); 
    }

inline void VSettingsOpenGL::PySetLight0quadraticAttenuation(const float& quadraticAttenuationInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0quadraticAttenuation", "VisualizationSettings parameter openGL.light0quadraticAttenuation is deprecated! use openGL.light0.quadraticAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0quadraticAttenuation is deprecated and forwards to openGL.light0.quadraticAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.quadraticAttenuation= (const float&)quadraticAttenuationInit; 
    }
inline float VSettingsOpenGL::PyGetLight0quadraticAttenuation() const { 
    PyDeprecated("visualizationSettings", "openGL.light0quadraticAttenuation", "VisualizationSettings parameter openGL.light0quadraticAttenuation is deprecated! use openGL.light0.quadraticAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0quadraticAttenuation is deprecated and forwards to openGL.light0.quadraticAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.quadraticAttenuation); 
    }

inline void VSettingsOpenGL::PySetLight0specular(const float& specularInit) { 
    PyDeprecated("visualizationSettings", "openGL.light0specular", "VisualizationSettings parameter openGL.light0specular is deprecated! use openGL.light0.specular instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0specular is deprecated and forwards to openGL.light0.specular, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.specular= (const float&)specularInit; 
    }
inline float VSettingsOpenGL::PyGetLight0specular() const { 
    PyDeprecated("visualizationSettings", "openGL.light0specular", "VisualizationSettings parameter openGL.light0specular is deprecated! use openGL.light0.specular instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light0specular is deprecated and forwards to openGL.light0.specular, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.specular); 
    }

inline void VSettingsOpenGL::PySetLight1ambient(const float& dummyInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1ambient", "VisualizationSettings parameter openGL.light1ambient is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1ambient is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummy= (const float&)dummyInit; 
    }
inline float VSettingsOpenGL::PyGetLight1ambient() const { 
    PyDeprecated("visualizationSettings", "openGL.light1ambient", "VisualizationSettings parameter openGL.light1ambient is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1ambient is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.dummy); 
    }

inline void VSettingsOpenGL::PySetLight1constantAttenuation(const float& constantAttenuationInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1constantAttenuation", "VisualizationSettings parameter openGL.light1constantAttenuation is deprecated! use openGL.light1.constantAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1constantAttenuation is deprecated and forwards to openGL.light1.constantAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.constantAttenuation= (const float&)constantAttenuationInit; 
    }
inline float VSettingsOpenGL::PyGetLight1constantAttenuation() const { 
    PyDeprecated("visualizationSettings", "openGL.light1constantAttenuation", "VisualizationSettings parameter openGL.light1constantAttenuation is deprecated! use openGL.light1.constantAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1constantAttenuation is deprecated and forwards to openGL.light1.constantAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light1.constantAttenuation); 
    }

inline void VSettingsOpenGL::PySetLight1diffuse(const float& diffuseInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1diffuse", "VisualizationSettings parameter openGL.light1diffuse is deprecated! use openGL.light1.diffuse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1diffuse is deprecated and forwards to openGL.light1.diffuse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.diffuse= (const float&)diffuseInit; 
    }
inline float VSettingsOpenGL::PyGetLight1diffuse() const { 
    PyDeprecated("visualizationSettings", "openGL.light1diffuse", "VisualizationSettings parameter openGL.light1diffuse is deprecated! use openGL.light1.diffuse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1diffuse is deprecated and forwards to openGL.light1.diffuse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light1.diffuse); 
    }

inline void VSettingsOpenGL::PySetLight1linearAttenuation(const float& linearAttenuationInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1linearAttenuation", "VisualizationSettings parameter openGL.light1linearAttenuation is deprecated! use openGL.light1.linearAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1linearAttenuation is deprecated and forwards to openGL.light1.linearAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.linearAttenuation= (const float&)linearAttenuationInit; 
    }
inline float VSettingsOpenGL::PyGetLight1linearAttenuation() const { 
    PyDeprecated("visualizationSettings", "openGL.light1linearAttenuation", "VisualizationSettings parameter openGL.light1linearAttenuation is deprecated! use openGL.light1.linearAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1linearAttenuation is deprecated and forwards to openGL.light1.linearAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light1.linearAttenuation); 
    }

inline void VSettingsOpenGL::PySetLight1position(const std::array<float,4>& positionInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1position", "VisualizationSettings parameter openGL.light1position is deprecated! use openGL.light1.position instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1position is deprecated and forwards to openGL.light1.position, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.position= (const Float4&)positionInit; 
    }
inline std::array<float,4> VSettingsOpenGL::PyGetLight1position() const { 
    PyDeprecated("visualizationSettings", "openGL.light1position", "VisualizationSettings parameter openGL.light1position is deprecated! use openGL.light1.position instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1position is deprecated and forwards to openGL.light1.position, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->openGL.light1.position); 
    }

inline void VSettingsOpenGL::PySetLight1quadraticAttenuation(const float& quadraticAttenuationInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1quadraticAttenuation", "VisualizationSettings parameter openGL.light1quadraticAttenuation is deprecated! use openGL.light1.quadraticAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1quadraticAttenuation is deprecated and forwards to openGL.light1.quadraticAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.quadraticAttenuation= (const float&)quadraticAttenuationInit; 
    }
inline float VSettingsOpenGL::PyGetLight1quadraticAttenuation() const { 
    PyDeprecated("visualizationSettings", "openGL.light1quadraticAttenuation", "VisualizationSettings parameter openGL.light1quadraticAttenuation is deprecated! use openGL.light1.quadraticAttenuation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1quadraticAttenuation is deprecated and forwards to openGL.light1.quadraticAttenuation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light1.quadraticAttenuation); 
    }

inline void VSettingsOpenGL::PySetLight1specular(const float& specularInit) { 
    PyDeprecated("visualizationSettings", "openGL.light1specular", "VisualizationSettings parameter openGL.light1specular is deprecated! use openGL.light1.specular instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1specular is deprecated and forwards to openGL.light1.specular, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light1.specular= (const float&)specularInit; 
    }
inline float VSettingsOpenGL::PyGetLight1specular() const { 
    PyDeprecated("visualizationSettings", "openGL.light1specular", "VisualizationSettings parameter openGL.light1specular is deprecated! use openGL.light1.specular instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.light1specular is deprecated and forwards to openGL.light1.specular, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light1.specular); 
    }

inline void VSettingsOpenGL::PySetLightModelLocalViewer(const bool& lightModelLocalViewerInit) { 
    PyDeprecated("visualizationSettings", "openGL.lightModelLocalViewer", "VisualizationSettings parameter openGL.lightModelLocalViewer is deprecated! use openGL.advanced.lightModelLocalViewer instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lightModelLocalViewer is deprecated and forwards to openGL.advanced.lightModelLocalViewer, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.lightModelLocalViewer= (const bool&)lightModelLocalViewerInit; 
    }
inline bool VSettingsOpenGL::PyGetLightModelLocalViewer() const { 
    PyDeprecated("visualizationSettings", "openGL.lightModelLocalViewer", "VisualizationSettings parameter openGL.lightModelLocalViewer is deprecated! use openGL.advanced.lightModelLocalViewer instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lightModelLocalViewer is deprecated and forwards to openGL.advanced.lightModelLocalViewer, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.advanced.lightModelLocalViewer); 
    }

inline void VSettingsOpenGL::PySetLightModelTwoSide(const bool& lightModelTwoSideInit) { 
    PyDeprecated("visualizationSettings", "openGL.lightModelTwoSide", "VisualizationSettings parameter openGL.lightModelTwoSide is deprecated! use openGL.advanced.lightModelTwoSide instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lightModelTwoSide is deprecated and forwards to openGL.advanced.lightModelTwoSide, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.lightModelTwoSide= (const bool&)lightModelTwoSideInit; 
    }
inline bool VSettingsOpenGL::PyGetLightModelTwoSide() const { 
    PyDeprecated("visualizationSettings", "openGL.lightModelTwoSide", "VisualizationSettings parameter openGL.lightModelTwoSide is deprecated! use openGL.advanced.lightModelTwoSide instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lightModelTwoSide is deprecated and forwards to openGL.advanced.lightModelTwoSide, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.advanced.lightModelTwoSide); 
    }

inline void VSettingsOpenGL::PySetLightPositionsInCameraFrame(const bool& useCameraFrameInit) { 
    PyDeprecated("visualizationSettings", "openGL.lightPositionsInCameraFrame", "VisualizationSettings parameter openGL.lightPositionsInCameraFrame is deprecated! use openGL.light0.useCameraFrame instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lightPositionsInCameraFrame is deprecated and forwards to openGL.light0.useCameraFrame, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.useCameraFrame= (const bool&)useCameraFrameInit; 
    }
inline bool VSettingsOpenGL::PyGetLightPositionsInCameraFrame() const { 
    PyDeprecated("visualizationSettings", "openGL.lightPositionsInCameraFrame", "VisualizationSettings parameter openGL.lightPositionsInCameraFrame is deprecated! use openGL.light0.useCameraFrame instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lightPositionsInCameraFrame is deprecated and forwards to openGL.light0.useCameraFrame, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.light0.useCameraFrame); 
    }

inline void VSettingsOpenGL::PySetLineSmooth(const bool& lineSmoothInit) { 
    PyDeprecated("visualizationSettings", "openGL.lineSmooth", "VisualizationSettings parameter openGL.lineSmooth is deprecated! use openGL.advanced.lineSmooth instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lineSmooth is deprecated and forwards to openGL.advanced.lineSmooth, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.lineSmooth= (const bool&)lineSmoothInit; 
    }
inline bool VSettingsOpenGL::PyGetLineSmooth() const { 
    PyDeprecated("visualizationSettings", "openGL.lineSmooth", "VisualizationSettings parameter openGL.lineSmooth is deprecated! use openGL.advanced.lineSmooth instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.lineSmooth is deprecated and forwards to openGL.advanced.lineSmooth, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.advanced.lineSmooth); 
    }

inline void VSettingsOpenGL::PySetMaterialAmbientAndDiffuse(const std::array<float,4>& materialSpecularInit) { 
    PyDeprecated("visualizationSettings", "openGL.materialAmbientAndDiffuse", "VisualizationSettings parameter openGL.materialAmbientAndDiffuse is deprecated! use openGL.materialSpecular instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.materialAmbientAndDiffuse is deprecated and forwards to openGL.materialSpecular, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.materialSpecular= (const Float4&)materialSpecularInit; 
    }
inline std::array<float,4> VSettingsOpenGL::PyGetMaterialAmbientAndDiffuse() const { 
    PyDeprecated("visualizationSettings", "openGL.materialAmbientAndDiffuse", "VisualizationSettings parameter openGL.materialAmbientAndDiffuse is deprecated! use openGL.materialSpecular instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.materialAmbientAndDiffuse is deprecated and forwards to openGL.materialSpecular, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->openGL.materialSpecular); 
    }

inline void VSettingsOpenGL::PySetPerspective(const float& perspectiveInit) { 
    PyDeprecated("visualizationSettings", "openGL.perspective", "VisualizationSettings parameter openGL.perspective is deprecated! use view0.camera.perspective instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.perspective is deprecated and forwards to view0.camera.perspective, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.perspective= (const float&)perspectiveInit; 
    }
inline float VSettingsOpenGL::PyGetPerspective() const { 
    PyDeprecated("visualizationSettings", "openGL.perspective", "VisualizationSettings parameter openGL.perspective is deprecated! use view0.camera.perspective instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.perspective is deprecated and forwards to view0.camera.perspective, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->view0.camera.perspective); 
    }

inline void VSettingsOpenGL::PySetPolygonOffset(const float& polygonOffsetInit) { 
    PyDeprecated("visualizationSettings", "openGL.polygonOffset", "VisualizationSettings parameter openGL.polygonOffset is deprecated! use openGL.advanced.polygonOffset instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.polygonOffset is deprecated and forwards to openGL.advanced.polygonOffset, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.polygonOffset= (const float&)polygonOffsetInit; 
    }
inline float VSettingsOpenGL::PyGetPolygonOffset() const { 
    PyDeprecated("visualizationSettings", "openGL.polygonOffset", "VisualizationSettings parameter openGL.polygonOffset is deprecated! use openGL.advanced.polygonOffset instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.polygonOffset is deprecated and forwards to openGL.advanced.polygonOffset, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.advanced.polygonOffset); 
    }

inline void VSettingsOpenGL::PySetShadeModelSmooth(const bool& shadeModelSmoothInit) { 
    PyDeprecated("visualizationSettings", "openGL.shadeModelSmooth", "VisualizationSettings parameter openGL.shadeModelSmooth is deprecated! use openGL.advanced.shadeModelSmooth instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.shadeModelSmooth is deprecated and forwards to openGL.advanced.shadeModelSmooth, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.shadeModelSmooth= (const bool&)shadeModelSmoothInit; 
    }
inline bool VSettingsOpenGL::PyGetShadeModelSmooth() const { 
    PyDeprecated("visualizationSettings", "openGL.shadeModelSmooth", "VisualizationSettings parameter openGL.shadeModelSmooth is deprecated! use openGL.advanced.shadeModelSmooth instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.shadeModelSmooth is deprecated and forwards to openGL.advanced.shadeModelSmooth, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.advanced.shadeModelSmooth); 
    }

inline void VSettingsOpenGL::PySetShadow(const float& shadowInit) { 
    PyDeprecated("visualizationSettings", "openGL.shadow", "VisualizationSettings parameter openGL.shadow is deprecated! use openGL.light0.shadow instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.shadow is deprecated and forwards to openGL.light0.shadow, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.light0.shadow= (const float&)shadowInit; 
    }
inline float VSettingsOpenGL::PyGetShadow() const { 
    PyDeprecated("visualizationSettings", "openGL.shadow", "VisualizationSettings parameter openGL.shadow is deprecated! use openGL.light0.shadow instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.shadow is deprecated and forwards to openGL.light0.shadow, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.light0.shadow); 
    }

inline void VSettingsOpenGL::PySetShadowPolygonOffset(const float& shadowPolygonOffsetInit) { 
    PyDeprecated("visualizationSettings", "openGL.shadowPolygonOffset", "VisualizationSettings parameter openGL.shadowPolygonOffset is deprecated! use openGL.advanced.shadowPolygonOffset instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.shadowPolygonOffset is deprecated and forwards to openGL.advanced.shadowPolygonOffset, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.advanced.shadowPolygonOffset= (const float&)shadowPolygonOffsetInit; 
    }
inline float VSettingsOpenGL::PyGetShadowPolygonOffset() const { 
    PyDeprecated("visualizationSettings", "openGL.shadowPolygonOffset", "VisualizationSettings parameter openGL.shadowPolygonOffset is deprecated! use openGL.advanced.shadowPolygonOffset instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.shadowPolygonOffset is deprecated and forwards to openGL.advanced.shadowPolygonOffset, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.advanced.shadowPolygonOffset); 
    }

inline void VSettingsOpenGL::PySetShowFaceEdges(const bool& showFaceEdgesInit) { 
    PyDeprecated("visualizationSettings", "openGL.showFaceEdges", "VisualizationSettings parameter openGL.showFaceEdges is deprecated! use view0.scene.showFaceEdges instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showFaceEdges is deprecated and forwards to view0.scene.showFaceEdges, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.showFaceEdges= (const bool&)showFaceEdgesInit; 
    }
inline bool VSettingsOpenGL::PyGetShowFaceEdges() const { 
    PyDeprecated("visualizationSettings", "openGL.showFaceEdges", "VisualizationSettings parameter openGL.showFaceEdges is deprecated! use view0.scene.showFaceEdges instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showFaceEdges is deprecated and forwards to view0.scene.showFaceEdges, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.showFaceEdges); 
    }

inline void VSettingsOpenGL::PySetShowFaces(const bool& showFacesInit) { 
    PyDeprecated("visualizationSettings", "openGL.showFaces", "VisualizationSettings parameter openGL.showFaces is deprecated! use view0.scene.showFaces instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showFaces is deprecated and forwards to view0.scene.showFaces, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.showFaces= (const bool&)showFacesInit; 
    }
inline bool VSettingsOpenGL::PyGetShowFaces() const { 
    PyDeprecated("visualizationSettings", "openGL.showFaces", "VisualizationSettings parameter openGL.showFaces is deprecated! use view0.scene.showFaces instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showFaces is deprecated and forwards to view0.scene.showFaces, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.showFaces); 
    }

inline void VSettingsOpenGL::PySetShowLines(const bool& showLinesInit) { 
    PyDeprecated("visualizationSettings", "openGL.showLines", "VisualizationSettings parameter openGL.showLines is deprecated! use view0.scene.showLines instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showLines is deprecated and forwards to view0.scene.showLines, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.showLines= (const bool&)showLinesInit; 
    }
inline bool VSettingsOpenGL::PyGetShowLines() const { 
    PyDeprecated("visualizationSettings", "openGL.showLines", "VisualizationSettings parameter openGL.showLines is deprecated! use view0.scene.showLines instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showLines is deprecated and forwards to view0.scene.showLines, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.showLines); 
    }

inline void VSettingsOpenGL::PySetShowMeshEdges(const bool& showMeshEdgesInit) { 
    PyDeprecated("visualizationSettings", "openGL.showMeshEdges", "VisualizationSettings parameter openGL.showMeshEdges is deprecated! use view0.scene.showMeshEdges instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showMeshEdges is deprecated and forwards to view0.scene.showMeshEdges, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.showMeshEdges= (const bool&)showMeshEdgesInit; 
    }
inline bool VSettingsOpenGL::PyGetShowMeshEdges() const { 
    PyDeprecated("visualizationSettings", "openGL.showMeshEdges", "VisualizationSettings parameter openGL.showMeshEdges is deprecated! use view0.scene.showMeshEdges instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showMeshEdges is deprecated and forwards to view0.scene.showMeshEdges, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.showMeshEdges); 
    }

inline void VSettingsOpenGL::PySetShowMeshFaces(const bool& showMeshFacesInit) { 
    PyDeprecated("visualizationSettings", "openGL.showMeshFaces", "VisualizationSettings parameter openGL.showMeshFaces is deprecated! use view0.scene.showMeshFaces instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showMeshFaces is deprecated and forwards to view0.scene.showMeshFaces, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.scene.showMeshFaces= (const bool&)showMeshFacesInit; 
    }
inline bool VSettingsOpenGL::PyGetShowMeshFaces() const { 
    PyDeprecated("visualizationSettings", "openGL.showMeshFaces", "VisualizationSettings parameter openGL.showMeshFaces is deprecated! use view0.scene.showMeshFaces instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.showMeshFaces is deprecated and forwards to view0.scene.showMeshFaces, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.scene.showMeshFaces); 
    }

inline void VSettingsOpenGL::PySetTextLineSmooth(const bool& dummyBoolInit) { 
    PyDeprecated("visualizationSettings", "openGL.textLineSmooth", "VisualizationSettings parameter openGL.textLineSmooth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.textLineSmooth is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummyBool= (const bool&)dummyBoolInit; 
    }
inline bool VSettingsOpenGL::PyGetTextLineSmooth() const { 
    PyDeprecated("visualizationSettings", "openGL.textLineSmooth", "VisualizationSettings parameter openGL.textLineSmooth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.textLineSmooth is deprecated and forwards to openGL.dummyBool, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->openGL.dummyBool); 
    }

inline void VSettingsOpenGL::PySetTextLineWidth(const float& dummyInit) { 
    PyDeprecated("visualizationSettings", "openGL.textLineWidth", "VisualizationSettings parameter openGL.textLineWidth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.textLineWidth is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->openGL.dummy= (const float&)dummyInit; 
    }
inline float VSettingsOpenGL::PyGetTextLineWidth() const { 
    PyDeprecated("visualizationSettings", "openGL.textLineWidth", "VisualizationSettings parameter openGL.textLineWidth is deprecated and has no effect!");
    if (backlink == nullptr) { CHECKandTHROWstring("openGL.textLineWidth is deprecated and forwards to openGL.dummy, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->openGL.dummy); 
    }

inline void VSettingsInteractive::PySetHighlightColor(const std::array<float,4>& highlightColorInit) { 
    PyDeprecated("visualizationSettings", "interactive.highlightColor", "VisualizationSettings parameter interactive.highlightColor is deprecated! use interactive.advanced.highlightColor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.highlightColor is deprecated and forwards to interactive.advanced.highlightColor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.highlightColor= (const Float4&)highlightColorInit; 
    }
inline std::array<float,4> VSettingsInteractive::PyGetHighlightColor() const { 
    PyDeprecated("visualizationSettings", "interactive.highlightColor", "VisualizationSettings parameter interactive.highlightColor is deprecated! use interactive.advanced.highlightColor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.highlightColor is deprecated and forwards to interactive.advanced.highlightColor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->interactive.advanced.highlightColor); 
    }

inline void VSettingsInteractive::PySetHighlightOtherColor(const std::array<float,4>& highlightOtherColorInit) { 
    PyDeprecated("visualizationSettings", "interactive.highlightOtherColor", "VisualizationSettings parameter interactive.highlightOtherColor is deprecated! use interactive.advanced.highlightOtherColor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.highlightOtherColor is deprecated and forwards to interactive.advanced.highlightOtherColor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.highlightOtherColor= (const Float4&)highlightOtherColorInit; 
    }
inline std::array<float,4> VSettingsInteractive::PyGetHighlightOtherColor() const { 
    PyDeprecated("visualizationSettings", "interactive.highlightOtherColor", "VisualizationSettings parameter interactive.highlightOtherColor is deprecated! use interactive.advanced.highlightOtherColor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.highlightOtherColor is deprecated and forwards to interactive.advanced.highlightOtherColor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,4>(backlink->interactive.advanced.highlightOtherColor); 
    }

inline void VSettingsInteractive::PySetJoystickScaleRotation(const float& joystickScaleRotationInit) { 
    PyDeprecated("visualizationSettings", "interactive.joystickScaleRotation", "VisualizationSettings parameter interactive.joystickScaleRotation is deprecated! use interactive.advanced.joystickScaleRotation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.joystickScaleRotation is deprecated and forwards to interactive.advanced.joystickScaleRotation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.joystickScaleRotation= (const float&)joystickScaleRotationInit; 
    }
inline float VSettingsInteractive::PyGetJoystickScaleRotation() const { 
    PyDeprecated("visualizationSettings", "interactive.joystickScaleRotation", "VisualizationSettings parameter interactive.joystickScaleRotation is deprecated! use interactive.advanced.joystickScaleRotation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.joystickScaleRotation is deprecated and forwards to interactive.advanced.joystickScaleRotation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->interactive.advanced.joystickScaleRotation); 
    }

inline void VSettingsInteractive::PySetJoystickScaleTranslation(const float& joystickScaleTranslationInit) { 
    PyDeprecated("visualizationSettings", "interactive.joystickScaleTranslation", "VisualizationSettings parameter interactive.joystickScaleTranslation is deprecated! use interactive.advanced.joystickScaleTranslation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.joystickScaleTranslation is deprecated and forwards to interactive.advanced.joystickScaleTranslation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.joystickScaleTranslation= (const float&)joystickScaleTranslationInit; 
    }
inline float VSettingsInteractive::PyGetJoystickScaleTranslation() const { 
    PyDeprecated("visualizationSettings", "interactive.joystickScaleTranslation", "VisualizationSettings parameter interactive.joystickScaleTranslation is deprecated! use interactive.advanced.joystickScaleTranslation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.joystickScaleTranslation is deprecated and forwards to interactive.advanced.joystickScaleTranslation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->interactive.advanced.joystickScaleTranslation); 
    }

inline void VSettingsInteractive::PySetKeypressRotationStep(const float& keypressRotationStepInit) { 
    PyDeprecated("visualizationSettings", "interactive.keypressRotationStep", "VisualizationSettings parameter interactive.keypressRotationStep is deprecated! use interactive.advanced.keypressRotationStep instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.keypressRotationStep is deprecated and forwards to interactive.advanced.keypressRotationStep, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.keypressRotationStep= (const float&)keypressRotationStepInit; 
    }
inline float VSettingsInteractive::PyGetKeypressRotationStep() const { 
    PyDeprecated("visualizationSettings", "interactive.keypressRotationStep", "VisualizationSettings parameter interactive.keypressRotationStep is deprecated! use interactive.advanced.keypressRotationStep instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.keypressRotationStep is deprecated and forwards to interactive.advanced.keypressRotationStep, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->interactive.advanced.keypressRotationStep); 
    }

inline void VSettingsInteractive::PySetKeypressTranslationStep(const float& keypressTranslationStepInit) { 
    PyDeprecated("visualizationSettings", "interactive.keypressTranslationStep", "VisualizationSettings parameter interactive.keypressTranslationStep is deprecated! use interactive.advanced.keypressTranslationStep instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.keypressTranslationStep is deprecated and forwards to interactive.advanced.keypressTranslationStep, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.keypressTranslationStep= (const float&)keypressTranslationStepInit; 
    }
inline float VSettingsInteractive::PyGetKeypressTranslationStep() const { 
    PyDeprecated("visualizationSettings", "interactive.keypressTranslationStep", "VisualizationSettings parameter interactive.keypressTranslationStep is deprecated! use interactive.advanced.keypressTranslationStep instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.keypressTranslationStep is deprecated and forwards to interactive.advanced.keypressTranslationStep, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->interactive.advanced.keypressTranslationStep); 
    }

inline void VSettingsInteractive::PySetLockModelView(const bool& lockModelViewInit) { 
    PyDeprecated("visualizationSettings", "interactive.lockModelView", "VisualizationSettings parameter interactive.lockModelView is deprecated! use view0.window.lockModelView instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.lockModelView is deprecated and forwards to view0.window.lockModelView, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.window.lockModelView= (const bool&)lockModelViewInit; 
    }
inline bool VSettingsInteractive::PyGetLockModelView() const { 
    PyDeprecated("visualizationSettings", "interactive.lockModelView", "VisualizationSettings parameter interactive.lockModelView is deprecated! use view0.window.lockModelView instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.lockModelView is deprecated and forwards to view0.window.lockModelView, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->view0.window.lockModelView); 
    }

inline void VSettingsInteractive::PySetMouseMoveRotationFactor(const float& mouseMoveRotationFactorInit) { 
    PyDeprecated("visualizationSettings", "interactive.mouseMoveRotationFactor", "VisualizationSettings parameter interactive.mouseMoveRotationFactor is deprecated! use interactive.advanced.mouseMoveRotationFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.mouseMoveRotationFactor is deprecated and forwards to interactive.advanced.mouseMoveRotationFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.mouseMoveRotationFactor= (const float&)mouseMoveRotationFactorInit; 
    }
inline float VSettingsInteractive::PyGetMouseMoveRotationFactor() const { 
    PyDeprecated("visualizationSettings", "interactive.mouseMoveRotationFactor", "VisualizationSettings parameter interactive.mouseMoveRotationFactor is deprecated! use interactive.advanced.mouseMoveRotationFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.mouseMoveRotationFactor is deprecated and forwards to interactive.advanced.mouseMoveRotationFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->interactive.advanced.mouseMoveRotationFactor); 
    }

inline void VSettingsInteractive::PySetPauseWithSpacebar(const bool& pauseWithSpacebarInit) { 
    PyDeprecated("visualizationSettings", "interactive.pauseWithSpacebar", "VisualizationSettings parameter interactive.pauseWithSpacebar is deprecated! use interactive.advanced.pauseWithSpacebar instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.pauseWithSpacebar is deprecated and forwards to interactive.advanced.pauseWithSpacebar, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.pauseWithSpacebar= (const bool&)pauseWithSpacebarInit; 
    }
inline bool VSettingsInteractive::PyGetPauseWithSpacebar() const { 
    PyDeprecated("visualizationSettings", "interactive.pauseWithSpacebar", "VisualizationSettings parameter interactive.pauseWithSpacebar is deprecated! use interactive.advanced.pauseWithSpacebar instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.pauseWithSpacebar is deprecated and forwards to interactive.advanced.pauseWithSpacebar, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->interactive.advanced.pauseWithSpacebar); 
    }

inline void VSettingsInteractive::PySetSelectionHighlights(const bool& selectionHighlightsInit) { 
    PyDeprecated("visualizationSettings", "interactive.selectionHighlights", "VisualizationSettings parameter interactive.selectionHighlights is deprecated! use interactive.advanced.selectionHighlights instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionHighlights is deprecated and forwards to interactive.advanced.selectionHighlights, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.selectionHighlights= (const bool&)selectionHighlightsInit; 
    }
inline bool VSettingsInteractive::PyGetSelectionHighlights() const { 
    PyDeprecated("visualizationSettings", "interactive.selectionHighlights", "VisualizationSettings parameter interactive.selectionHighlights is deprecated! use interactive.advanced.selectionHighlights instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionHighlights is deprecated and forwards to interactive.advanced.selectionHighlights, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->interactive.advanced.selectionHighlights); 
    }

inline void VSettingsInteractive::PySetSelectionLeftMouse(const bool& selectionLeftMouseInit) { 
    PyDeprecated("visualizationSettings", "interactive.selectionLeftMouse", "VisualizationSettings parameter interactive.selectionLeftMouse is deprecated! use interactive.advanced.selectionLeftMouse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionLeftMouse is deprecated and forwards to interactive.advanced.selectionLeftMouse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.selectionLeftMouse= (const bool&)selectionLeftMouseInit; 
    }
inline bool VSettingsInteractive::PyGetSelectionLeftMouse() const { 
    PyDeprecated("visualizationSettings", "interactive.selectionLeftMouse", "VisualizationSettings parameter interactive.selectionLeftMouse is deprecated! use interactive.advanced.selectionLeftMouse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionLeftMouse is deprecated and forwards to interactive.advanced.selectionLeftMouse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->interactive.advanced.selectionLeftMouse); 
    }

inline void VSettingsInteractive::PySetSelectionLeftMouseItemTypes(const Index& selectionLeftMouseItemTypesInit) { 
    PyDeprecated("visualizationSettings", "interactive.selectionLeftMouseItemTypes", "VisualizationSettings parameter interactive.selectionLeftMouseItemTypes is deprecated! use interactive.advanced.selectionLeftMouseItemTypes instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionLeftMouseItemTypes is deprecated and forwards to interactive.advanced.selectionLeftMouseItemTypes, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.selectionLeftMouseItemTypes= (const Index&)selectionLeftMouseItemTypesInit; 
    }
inline Index VSettingsInteractive::PyGetSelectionLeftMouseItemTypes() const { 
    PyDeprecated("visualizationSettings", "interactive.selectionLeftMouseItemTypes", "VisualizationSettings parameter interactive.selectionLeftMouseItemTypes is deprecated! use interactive.advanced.selectionLeftMouseItemTypes instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionLeftMouseItemTypes is deprecated and forwards to interactive.advanced.selectionLeftMouseItemTypes, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->interactive.advanced.selectionLeftMouseItemTypes); 
    }

inline void VSettingsInteractive::PySetSelectionRightMouse(const bool& selectionRightMouseInit) { 
    PyDeprecated("visualizationSettings", "interactive.selectionRightMouse", "VisualizationSettings parameter interactive.selectionRightMouse is deprecated! use interactive.advanced.selectionRightMouse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionRightMouse is deprecated and forwards to interactive.advanced.selectionRightMouse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.selectionRightMouse= (const bool&)selectionRightMouseInit; 
    }
inline bool VSettingsInteractive::PyGetSelectionRightMouse() const { 
    PyDeprecated("visualizationSettings", "interactive.selectionRightMouse", "VisualizationSettings parameter interactive.selectionRightMouse is deprecated! use interactive.advanced.selectionRightMouse instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionRightMouse is deprecated and forwards to interactive.advanced.selectionRightMouse, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->interactive.advanced.selectionRightMouse); 
    }

inline void VSettingsInteractive::PySetSelectionRightMouseGraphicsData(const bool& selectionRightMouseGraphicsDataInit) { 
    PyDeprecated("visualizationSettings", "interactive.selectionRightMouseGraphicsData", "VisualizationSettings parameter interactive.selectionRightMouseGraphicsData is deprecated! use interactive.advanced.selectionRightMouseGraphicsData instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionRightMouseGraphicsData is deprecated and forwards to interactive.advanced.selectionRightMouseGraphicsData, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.selectionRightMouseGraphicsData= (const bool&)selectionRightMouseGraphicsDataInit; 
    }
inline bool VSettingsInteractive::PyGetSelectionRightMouseGraphicsData() const { 
    PyDeprecated("visualizationSettings", "interactive.selectionRightMouseGraphicsData", "VisualizationSettings parameter interactive.selectionRightMouseGraphicsData is deprecated! use interactive.advanced.selectionRightMouseGraphicsData instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.selectionRightMouseGraphicsData is deprecated and forwards to interactive.advanced.selectionRightMouseGraphicsData, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return bool(backlink->interactive.advanced.selectionRightMouseGraphicsData); 
    }

inline void VSettingsInteractive::PySetTrackMarker(const Index& trackMarkerInit) { 
    PyDeprecated("visualizationSettings", "interactive.trackMarker", "VisualizationSettings parameter interactive.trackMarker is deprecated! use view0.camera.trackMarker instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarker is deprecated and forwards to view0.camera.trackMarker, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.trackMarker= (const Index&)trackMarkerInit; 
    }
inline Index VSettingsInteractive::PyGetTrackMarker() const { 
    PyDeprecated("visualizationSettings", "interactive.trackMarker", "VisualizationSettings parameter interactive.trackMarker is deprecated! use view0.camera.trackMarker instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarker is deprecated and forwards to view0.camera.trackMarker, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->view0.camera.trackMarker); 
    }

inline void VSettingsInteractive::PySetTrackMarkerMbsNumber(const Index& trackMarkerMbsNumberInit) { 
    PyDeprecated("visualizationSettings", "interactive.trackMarkerMbsNumber", "VisualizationSettings parameter interactive.trackMarkerMbsNumber is deprecated! use view0.camera.trackMarkerMbsNumber instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarkerMbsNumber is deprecated and forwards to view0.camera.trackMarkerMbsNumber, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.trackMarkerMbsNumber= (const Index&)trackMarkerMbsNumberInit; 
    }
inline Index VSettingsInteractive::PyGetTrackMarkerMbsNumber() const { 
    PyDeprecated("visualizationSettings", "interactive.trackMarkerMbsNumber", "VisualizationSettings parameter interactive.trackMarkerMbsNumber is deprecated! use view0.camera.trackMarkerMbsNumber instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarkerMbsNumber is deprecated and forwards to view0.camera.trackMarkerMbsNumber, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return Index(backlink->view0.camera.trackMarkerMbsNumber); 
    }

inline void VSettingsInteractive::PySetTrackMarkerOrientation(const std::array<float,3>& trackMarkerOrientationInit) { 
    PyDeprecated("visualizationSettings", "interactive.trackMarkerOrientation", "VisualizationSettings parameter interactive.trackMarkerOrientation is deprecated! use view0.camera.trackMarkerOrientation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarkerOrientation is deprecated and forwards to view0.camera.trackMarkerOrientation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.trackMarkerOrientation= (const Float3&)trackMarkerOrientationInit; 
    }
inline std::array<float,3> VSettingsInteractive::PyGetTrackMarkerOrientation() const { 
    PyDeprecated("visualizationSettings", "interactive.trackMarkerOrientation", "VisualizationSettings parameter interactive.trackMarkerOrientation is deprecated! use view0.camera.trackMarkerOrientation instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarkerOrientation is deprecated and forwards to view0.camera.trackMarkerOrientation, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,3>(backlink->view0.camera.trackMarkerOrientation); 
    }

inline void VSettingsInteractive::PySetTrackMarkerPosition(const std::array<float,3>& trackMarkerPositionInit) { 
    PyDeprecated("visualizationSettings", "interactive.trackMarkerPosition", "VisualizationSettings parameter interactive.trackMarkerPosition is deprecated! use view0.camera.trackMarkerPosition instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarkerPosition is deprecated and forwards to view0.camera.trackMarkerPosition, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->view0.camera.trackMarkerPosition= (const Float3&)trackMarkerPositionInit; 
    }
inline std::array<float,3> VSettingsInteractive::PyGetTrackMarkerPosition() const { 
    PyDeprecated("visualizationSettings", "interactive.trackMarkerPosition", "VisualizationSettings parameter interactive.trackMarkerPosition is deprecated! use view0.camera.trackMarkerPosition instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.trackMarkerPosition is deprecated and forwards to view0.camera.trackMarkerPosition, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return std::array<float,3>(backlink->view0.camera.trackMarkerPosition); 
    }

inline void VSettingsInteractive::PySetZoomStepFactor(const float& zoomStepFactorInit) { 
    PyDeprecated("visualizationSettings", "interactive.zoomStepFactor", "VisualizationSettings parameter interactive.zoomStepFactor is deprecated! use interactive.advanced.zoomStepFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.zoomStepFactor is deprecated and forwards to interactive.advanced.zoomStepFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    backlink->interactive.advanced.zoomStepFactor= (const float&)zoomStepFactorInit; 
    }
inline float VSettingsInteractive::PyGetZoomStepFactor() const { 
    PyDeprecated("visualizationSettings", "interactive.zoomStepFactor", "VisualizationSettings parameter interactive.zoomStepFactor is deprecated! use interactive.advanced.zoomStepFactor instead!");
    if (backlink == nullptr) { CHECKandTHROWstring("interactive.zoomStepFactor is deprecated and forwards to interactive.advanced.zoomStepFactor, which needs the settings structure it belongs to; this one was constructed on its own and is not linked"); }
    return float(backlink->interactive.advanced.zoomStepFactor); 
    }

#endif //#ifdef include once...
