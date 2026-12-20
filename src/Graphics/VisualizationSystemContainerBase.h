/** ***********************************************************************************************
* @class        VisualizationSystemBase
* @brief		A base class for visualization system for common interface to different graphics renderers
* @details		Details:
 				- a visualization system, containing data and functions for visualization
*
* @author		Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use		Modified by Anthropic Claude Code
* @date			2019-05-24 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
* @note			Bug reports, support and further information:
* 				- email: johannes.gerstmayr@uibk.ac.at
* 				- weblink: https://github.com/jgerstmayr/EXUDYN
* 				
*
* *** Example code ***
*
************************************************************************************************ */
#ifndef VISUALIZATIONSYSTEMBASE__H
#define VISUALIZATIONSYSTEMBASE__H

#include <mutex> //the lock of a RenderState (#4184)

class MainSystem;
namespace ScopePlot { class StaticGraphics; }
namespace RendererControls { class ControlList; }

//MOVE to python generated class!!!

//! for a given viewID, get respective settings structure
inline const VSettingsView& GetSettingsView(Index viewID, const VisualizationSettings& visualizationSettings)
{
	CHECKandTHROW(MAX_VIEWS_GLFW == 4, "GetSettingsView: global number of views must be 4");

	switch (viewID)
	{
	case 0: return visualizationSettings.view0;
	case 1: return visualizationSettings.view1;
	case 2: return visualizationSettings.view2;
	case 3: return visualizationSettings.view3;
	default: {
		CHECKandTHROWstring("GetSettingsView: Invalid viewID");
	}
	}
	return visualizationSettings.view0;
}

//! true if view viewID hides the graphics of system systemIndex, by view[viewID].scene.hideMbs; viewID < 0: no view,
//! nothing hidden (#3442)
inline bool SystemHiddenInView(Index viewID, Index systemIndex, const VisualizationSettings& visualizationSettings)
{
	if (viewID < 0) { return false; }
	for (Index hidden : GetSettingsView(viewID, visualizationSettings).scene.hideMbs)
	{
		if (hidden == systemIndex) { return true; }
	}
	return false;
}

//! for a given viewID, get respective settings structure
inline const VSettingsLight& GetSettingsLight(Index lightID, const VisualizationSettings& visualizationSettings)
{
	CHECKandTHROW(MAX_LIGHTS_GLFW == 4, "GetSettingsLight: global number of lights must be 4");

	switch (lightID)
	{
	case 0: return visualizationSettings.openGL.light0;
	case 2: return visualizationSettings.openGL.light2;
	case 3: return visualizationSettings.openGL.light3;
	case 1: return visualizationSettings.openGL.light1;
	default: {
		CHECKandTHROWstring("GetSettingsLight: Invalid lightID");
	}
	}
	return visualizationSettings.openGL.light0;
}

//! for a given viewID, get respective settings structure
inline VSettingsView& GetSettingsView(Index viewID, VisualizationSettings& visualizationSettings)
{
	CHECKandTHROW(MAX_VIEWS_GLFW == 4, "GetSettingsView: global number of views must be 4");

	switch (viewID)
	{
	case 0: return visualizationSettings.view0;
	case 1: return visualizationSettings.view1;
	case 2: return visualizationSettings.view2;
	case 3: return visualizationSettings.view3;
	default: {
		CHECKandTHROWstring("GetSettingsView: Invalid viewID");
	}
	}
	return visualizationSettings.view0;
}

class VisualizationSystemContainerBase;

//! rendering state to be controlled via pybind
class RenderState
{
public:
	bool validInitialization;       //!< RenderState is initialized provisionally with default visualizationSettings at creation of SystemContainer; for raytracer, it is initialized with current SC.visualizationSettings at first call to renderer function
	bool viewEnabled;				//!< view enabled, not necessarily open window; user can activate view without window open
	bool windowOpen;				//!< view enabled and GLFW window running;

	//GLfloat modelview[16];		//!< current model view matrix
	Float3 centerPoint;				//!< offset of scene in x and y direction (z omitted!); initialized by user, then by InitializeRenderState and hereafter changed in OpenGL renderer by ZoomAll (z not used, because it would bring objects out of near/far plane)
	Float3 rotationCenterPoint;	    //!< additional offset for point around which the model view is rotated; standard=[0,0,0]

	Box3DF boundingBox;				//!< bounding box for scene in screen coordinates
	float perspectiveExtremes[4] = { 0.f, 0.f, 0.f, 0.f }; //!< the extremes of the scene for ZoomAll of a model-centric perspective view, see PerspectiveExtremes
	float perspectiveExtremesRatio = 0.f;		//!< the ratio of the window of perspectiveExtremes
	float perspectiveExtremesPerspective = 0.f;	//!< the perspective of perspectiveExtremes, 0 if they were not computed
	float maxSceneSize;				//!< size given e.g. by initial state of system
	float zoom;						//!< this is a factor for zoom
	float displayScaling;			//!< value as retrieved from GLFW glfwGetWindowContentScale

	Index2 currentWindowSize;		//!< current window size in pixel; used to transform mouse movements to OpenGL coordinates; x=width, y=height
	Index2 currentWindowPosition;	//!< current position of the top left corner of the window in pixel, as GLFW reports it - the OpenGL area, not the title bar
	Matrix4DF modelRotation;			//!< rotation used for incremental rotation with mouse / right mouse button
	//DELETE Float16 openGLModelViewMatrix;	//!< modelview matrix as used in openGL
	Matrix4DF projectionMatrix;		//!< projection matrix as used in openGL
	Index projectionInfo;			//!< some additional information on how to apply projection; may be erased in future, just for trial

	Vector2D mouseCoordinates;		//!< current mouse coordinates as obtained from GLFW
	Vector2D openGLcoordinates;		//!< current mouse coordinates projected in current model view plane (x/y)
	bool mouseLeftPressed;			//!< current left mouse button as obtained from GLFW
	bool mouseRightPressed;			//!< current right mouse button as obtained from GLFW
	bool mouseMiddlePressed;		//!< current middle mouse button as obtained from GLFW

	//for item selection:
	Index mouseSelectionMbsNumber;  //!< mbs number of last selected item
	ItemType mouseSelectionItemType;//!< item type of last selected item (None if no selection)
	Index mouseSelectionItemID;		//!< item ID of last selected item
	float mouseSelectionZdepth;		//!< Z-depth of last selected item
	Vector3D mouseSelectionPosition;	//!< the point of the surface of the last selected item at the selected pixel, in global coordinates; kept until the next selection, also when GetItemSelection resets the selection
	bool mouseSelectionHasPosition = false;	//!< mouseSelectionPosition holds the point of the last selection; false if it selected nothing; not part of GetState

	//for space mouse (3D position + 3D rotation):
	Vector3D joystickPosition;		//!< stored position of joystick, if available
	Vector3D joystickRotation;		//!< stored rotation of joystick, if available
	Index joystickAvailable;		//!< -1 if no joystick available, otherwise the index of the available joystick

	//! a scope zoomed or moved with the mouse while the simulation is idle (#3401): the override of its ranges, and
	//! the ranges and the plot area of its last drawing, to which the mouse is mapped; not part of GetState
	class ScopeView
	{
	public:
		bool active = false;							//!< the ranges are overridden
		std::array<Real, 4> range = { 0., 1., 0., 1. };	//!< the override [xMin, xMax, yMin, yMax], in the coordinates of the axes (the decimal logarithm on a logarithmic axis)
		std::array<float, 10> settings = {};				//!< location, minMaxX, minMaxY, logX and logY of the scope when it began; a change resets it
		bool drawn = false;								//!< drawnRange and box are those of the last frame
		std::array<Real, 4> drawnRange = { 0., 1., 0., 1. };	//!< [xMin, xMax, yMin, yMax] of the last drawing, as range
		std::array<float, 4> box = {};					//!< its plot area [left, bottom, right, top] in pixels from the bottom left corner
	};
	std::array<ScopeView, 3> scopeViews;	//!< per scope of the view, ScopePlot::numberOfScopes
	STDstring rendererDiagnosis;			//!< the lines of the renderer diagnosis (CTRL+F2) for the status line, set by the renderer for each frame; empty if it is off; not part of GetState


	//! minimal distance of the near plane from the eye in a camera-centric perspective view (the model-centric one: see
	//! ComputePerspectiveFrustum): 0.1, and 0.001 of the scene for scenes
	//! smaller than 100 - with a fixed 0.1, a model of a few centimeters disappeared when zoomed in, as the eye came
	//! nearer than 0.1 (#2204); the ratio of far to near plane stays about 1000 for the depth buffer
	float GetProjectionNearMin() const { return EXUstd::Minimum(0.1f, 1e-3f * maxSceneSize); }

	//! the frustum of a perspective view (perspective > 0), the same for OpenGL and the raytracer (#3000): the eye at eyeZ
	//! on the view axis - zoom/perspective in front of the focal plane for the model-centric view, at the origin of the
	//! view (the camera) for the camera-centric one -, the near and far plane as distances from the eye, and the tangent of
	//! half the vertical angle of view; translationMV as GetRotationTranslationFWithMarker gives it
	void ComputePerspectiveFrustum(const VSettingsView& settingsView, float zMaxSceneFactor, const Float3& translationMV,
		float zoomView, float& eyeZ, float& zNear, float& zFar, float& tanHalfAngle) const
	{
		const Float3& nearFar = settingsView.camera.nearFarPlaneOffset;
		const float perspective = settingsView.camera.perspective;
		float zNearMin = GetProjectionNearMin();
		if (settingsView.camera.modelCentricView)
		{
			const float distance = EXUstd::Maximum(1e-6f, zoomView / perspective);
			//relative to the scene without the absolute 0.1, so that a scaled scene gives the same image (the depth
			//precision of a large scene was that of a smaller one, #4232); at most half the distance of the eye, so that
			//the focal point stays in view when zoomed in closely
			zNearMin = EXUstd::Minimum(1e-3f * maxSceneSize, 0.5f * distance);
			eyeZ = distance;
			zNear = distance - zMaxSceneFactor * maxSceneSize;
			zFar = distance + zMaxSceneFactor * maxSceneSize;
			if (nearFar[2] == 1.f) { zNear = nearFar[0] + distance; zFar = nearFar[1] + distance; }
			tanHalfAngle = zoomView / distance; //= perspective
		}
		else
		{
			//the angle of view does not depend on the size of the model: the zoom relative to the scene is the zoom of a
			//lens; tan(angle/2) = perspective at a zoom of half the scene size
			eyeZ = 0.f;
			tanHalfAngle = perspective * zoomView / EXUstd::Maximum(1e-12f, 0.5f * maxSceneSize);
			zNear = zNearMin;
			zFar = translationMV.GetL2Norm() + zMaxSceneFactor * maxSceneSize; //behind the scene, wherever the eye is
			if (nearFar[2] == 1.f) { zNear = nearFar[0]; zFar = nearFar[1]; }
		}
		if (zNear < zNearMin) { zNear = zNearMin; }
	}

	//! increment centerPoint to compensate motion due to rotation with rotationCenterPoint != 0
	void CenterPointUpdateFromRotationChange(const Matrix3DF& previousRotation, const Matrix3DF& newRotation,
		bool useColumnMajor = true)
	{
		if (rotationCenterPoint.GetL2NormSquared() != 0)
		{
			//update centerPoint accordingly (looks like rotation around rotationCenterPoint):
			if (useColumnMajor)
			{
				centerPoint += previousRotation.GetTransposed() * (-rotationCenterPoint) +
					newRotation.GetTransposed() * rotationCenterPoint;
			}
			else
			{
				centerPoint += previousRotation * (-rotationCenterPoint) + newRotation * rotationCenterPoint;
			}
			centerPoint[2] = 0;
		}
	}

	Vector3D GetRotationVector(VisualizationSystemContainerBase* VSC, const VSettingsView& settingsView,
		bool includeTrackMarker = true)
	{
		Matrix3DF rotationMV;
		Float3 translationMV;
		if (includeTrackMarker) { GetRotationTranslationFWithMarker(rotationMV, translationMV, VSC, settingsView); }
		else { GetRotationTranslationF(rotationMV, translationMV); }

		//compute angle and rotation vector:
		//use transposed due to transposed meaning in OpenGL
		Matrix3D R;
		R.CopyFrom(rotationMV);
		Real ep0;
		Vector3D n;
		RigidBodyMath::RotationMatrix2EP(R.GetTransposed(), ep0, n[0], n[1], n[2]);
		Real norm = n.GetL2Norm();

		Real phi = 2. * atan2(norm, ep0);
		if (norm != 0.) { n = (1. / norm) * n; }
		//==> rotationVector = phi * n;
		return phi * n;

		//this computes the rotation part back again:
		//Matrix3D modelRotation = EXUlie::ExpSO3(-rotationVector); //transposed!

	}

	//! what a tracked marker (camera.trackMarker) adds to the view, as GetRotationTranslationFWithMarker applies it:
	//! its orientation multiplied onto rotationMV (column-major), and the translation of its position in the view
	//! (markerTranslationMV); without trackMarker, rotationMV is unchanged and markerTranslationMV zero (#2309)
	void GetTrackedMarkerTransformation(VisualizationSystemContainerBase* VSC, const VSettingsView& settingsView,
		Matrix3DF& rotationMV, Float3& markerTranslationMV);

	//! compute model rotation and translation for camera-frame; uses either column-major (OpenGL) or row-major format (standard HT)
	void GetRotationTranslationFWithMarker(Matrix3DF& rotationMV, Float3& translationMV,
		VisualizationSystemContainerBase* VSC, const VSettingsView& settingsView,
		bool useColumnMajor = true);

	//! compute rotation and translation as used in ModelView for rendering
	//! uses modelRotation (column-major, transposed HomogeneousTransformation)
	void GetRotationTranslationF(Matrix3DF& rotationMV, Float3& translationMV, bool useColumnMajor = true)
	{ 
		rotationMV = EXUmath::Matrix4DtoMatrix3D(modelRotation);
		if (!useColumnMajor)
		{
			rotationMV.TransposeYourself();
		}
		translationMV = centerPoint;
		translationMV[2] = 0.f; //we do not want z-coordinate due to rotationCenterPoint
	}

	//! compute translation as used in ModelView for rendering
	Float3 GetTranslationF()
	{
		Float3 translationMV;
		translationMV = centerPoint;
		translationMV[2] = 0.f; //we do not want z-coordinate due to rotationCenterPoint
		return translationMV;
	}

	//! compute rotation matrix as used in ModelView for rendering
	//! uses modelRotation (column-major, transposed HomogeneousTransformation)
	Matrix3DF GetRotation3DF(bool useColumnMajor = true)
	{
		if (useColumnMajor)
		{
			return EXUmath::Matrix4DtoMatrix3D(modelRotation);
		}
		else
		{
			return EXUmath::Matrix4DtoMatrix3D(modelRotation.GetTransposed());
		}
	}

	// ++++++++++++++++++++++++++++++++++++++++++
	//! the scene in the rotation of the view, including the orientation of a tracked marker if VSC is given (#2309)
	void ComputeMaxSceneSize(const VisualizationSettings& visSettings, ResizableArray<GraphicsData*>* graphicsDataList,
		VisualizationSystemContainerBase* VSC = nullptr, Index viewID = 0)
	{
		float minSceneSize = visSettings.general.minSceneSize;

		Matrix3DF rotationMV = GetRotation3DF();
		if (VSC != nullptr)
		{
			Float3 markerTranslationMV;
			GetTrackedMarkerTransformation(VSC, GetSettingsView(viewID, visSettings), rotationMV, markerTranslationMV);
		}
		Float3 translationMV(0.f); //don't add translation, as the center point is computed from scene dimensions!

		Box3DF box = GraphicsData::ComputeMaxScene(graphicsDataList, rotationMV, translationMV, minSceneSize, 1.f,
			&GetSettingsView(viewID, visSettings).scene.hideMbs); //without the systems hidden in this view (#3442)

		//add basis dimensions to box!
		for (Index viewID = 0; viewID < MAX_VIEWS_GLFW; viewID++)
		{
			const VSettingsView& view = GetSettingsView(viewID, visSettings);
			if (view.scene.drawWorldBasis)
			{
				float a = view.scene.worldBasisSize * 0.0375f;  //additional size for longer arrow
				float b = view.scene.worldBasisSize + a;
				box.Add(-translationMV); //shift due to translation of model;
				box.Add(rotationMV.GetTransposed() * Float3({ b,-a,-a }) - translationMV);
				box.Add(rotationMV.GetTransposed() * Float3({ -a,b,-a }) - translationMV);
				box.Add(rotationMV.GetTransposed() * Float3({ -a,-a,b }) - translationMV);
			}
		}


		maxSceneSize = 2.f * box.Radius();
		perspectiveExtremesPerspective = 0.f;
		const float perspective = ModelCentricPerspective(GetSettingsView(viewID, visSettings));
		if (perspective > 0.f && PerspectiveExtremes(graphicsDataList, rotationMV, WindowRatio(), perspective, visSettings, viewID,
			itemIDinvalidValue, perspectiveExtremes))
		{
			perspectiveExtremesRatio = WindowRatio();
			perspectiveExtremesPerspective = perspective;
		}
		if (false) //=> moved to RendererService::ZoomAll; removed as it translates scene just with computation of max scene
		{
			centerPoint = box.Center(); //why done?
			centerPoint[2] = 0; //do not shift Z-coordinate, as this causes many problems and it is not needed for ZoomAll() !
		}
		boundingBox = box;
	}


	//! width / height of the window
	float WindowRatio() const
	{
		Index width = this->currentWindowSize[0];
		Index height = this->currentWindowSize[1];
		return height != 0 ? width / (float)height : (float)width;
	}

	//! the perspective of a model-centric perspective view, 0 for any other view
	static float ModelCentricPerspective(const VSettingsView& settingsView)
	{
		return settingsView.camera.modelCentricView ? EXUstd::Maximum(settingsView.camera.perspective, 0.f) : 0.f;
	}

	//! the extremes for the fit of a model-centric perspective view (#4240), over the points of the scene or of the item
	//! onlyItemID, in the rotation of the view (z towards the eye): min(x - ratio*p*z), max(x + ratio*p*z),
	//! min(y - p*z), max(y + p*z). The half height of the view at the depth z is zoom - p*z (the focal plane at z = 0),
	//! so the center and the zoom of FitToExtremes show every point; false for a scene below the minimum size
	bool PerspectiveExtremes(ResizableArray<GraphicsData*>* graphicsDataList, const Matrix3DF& rotationMV, float ratio,
		float perspective, const VisualizationSettings& visSettings, Index viewID, Index onlyItemID, float* extremes) const
	{
		if (graphicsDataList == nullptr) { return false; }
		const float px = ratio * perspective;
		const Matrix3DF toView = rotationMV.GetTransposed();
		const Matrix3DF plus = Matrix3DF(3, 3, { 1.f, 0.f, px, 0.f, 1.f, perspective, 0.f, 0.f, 1.f }) * toView;
		const Matrix3DF minus = Matrix3DF(3, 3, { 1.f, 0.f, -px, 0.f, 1.f, -perspective, 0.f, 0.f, 1.f }) * toView;
		Box3DF boxPlus, boxMinus;
		for (Index system = 0; system < graphicsDataList->NumberOfItems(); system++)
		{
			if (SystemHiddenInView(viewID, system, visSettings)) { continue; }
			boxPlus.Add((*graphicsDataList)[system]->ComputeMaxScene(plus, Float3(0.f), true, onlyItemID));
			boxMinus.Add((*graphicsDataList)[system]->ComputeMaxScene(minus, Float3(0.f), true, onlyItemID));
		}
		//an empty scene or one below the minimum size of the scene: the fit of the box
		if (boxPlus.Empty() || boxMinus.Empty() || 2.f * boxPlus.Radius() < visSettings.general.minSceneSize) { return false; }
		extremes[0] = boxMinus.PMinX(); extremes[1] = boxPlus.PMaxX();
		extremes[2] = boxMinus.PMinY(); extremes[3] = boxPlus.PMaxY();
		return true;
	}

	//! the center (x, y) and the zoom of a model-centric perspective view from PerspectiveExtremes and the box of the same
	//! points in the view: the zoom fits the extremes; in a direction with room to spare, the points reach a fraction a
	//! of the half size of the view on both sides, which needs the extremes of y -+ a*p*z, interpolated between those of
	//! the box (a = 0) and the extremes (a = 1)
	void FitToExtremes(const float* extremes, const Box3DF& box, float bbFactor, float bbOffset, Float3& center, float& zoomFit) const
	{
		zoomFit = ZoomForSize(extremes[1] - extremes[0], extremes[3] - extremes[2], bbFactor, bbOffset);
		center = Float3(0.f);
		for (Index i = 0; i < 2; i++)
		{
			const float halfView = zoomFit * (i == 0 ? WindowRatio() : 1.f);
			const float sizeBox = i == 0 ? box.SizeX() : box.SizeY();
			const float sizeExtremes = extremes[2 * i + 1] - extremes[2 * i];
			const float denominator = 2.f * halfView - sizeExtremes + sizeBox;
			const float a = denominator > 0.f ? EXUstd::Clamp(sizeBox / denominator, 0.f, 1.f) : 1.f;
			const float low = (1.f - a) * box.PMinC()[i] + a * extremes[2 * i];
			const float high = (1.f - a) * box.PMaxC()[i] + a * extremes[2 * i + 1];
			center[i] = 0.5f * (low + high);
		}
	}

	//! the zoom with which a box in the rotation of the view fills the window, with the factor and the offset of ZoomAll
	float ZoomForBox(const Box3DF& box, float bbFactor, float bbOffset) const
	{
		return ZoomForSize(box.SizeX(), box.SizeY(), bbFactor, bbOffset);
	}

	//! the zoom with which a width sizeX and a height sizeY fill the window, with the factor and the offset of ZoomAll
	float ZoomForSize(float sizeX, float sizeY, float bbFactor, float bbOffset) const
	{
		float ratio = WindowRatio();

		float factorX = bbFactor * sizeX;
		if (sizeX + bbOffset > factorX)
		{
			factorX = sizeX + bbOffset;
		}

		float factorY = bbFactor * sizeY;
		if (sizeY + bbOffset > factorY)
		{
			factorY = sizeY + bbOffset;
		}

		if (factorY * ratio > factorX)
		{   //Y-size is the relevant quantity:
			return 0.5f * factorY;
		}
		//X-size is the relevant quantity:
		return 0.5f * factorX / ratio;
	}

	//! zoom to one item (#3027): its graphics data, itemID as Index2ItemID gives it, centered and filling the window as
	//! ZoomAll does for the scene; the size of the scene (clipping planes) stays; false if the item draws nothing
	//! cameraPosition: see ComputeZoomAll
	bool ComputeZoomToItem(const VisualizationSettings& visSettings, ResizableArray<GraphicsData*>* graphicsDataList,
		VisualizationSystemContainerBase* VSC, Index viewID, Index itemID, Float3* cameraPosition = nullptr)
	{
		if (graphicsDataList == nullptr || itemID == itemIDinvalidValue) { return false; }
		Matrix3DF rotationMV = GetRotation3DF();
		Float3 markerTranslationMV(0.f);
		if (VSC != nullptr)
		{
			GetTrackedMarkerTransformation(VSC, GetSettingsView(viewID, visSettings), rotationMV, markerTranslationMV);
		}
		Box3DF box;
		for (Index system = 0; system < graphicsDataList->NumberOfItems(); system++)
		{
			if (SystemHiddenInView(viewID, system, visSettings)) { continue; } //(#3442)
			box.Add((*graphicsDataList)[system]->ComputeMaxScene(rotationMV.GetTransposed(), Float3(0.f), true, itemID)); //as ComputeMaxSceneSize
		}
		if (box.Empty()) { return false; }

		centerPoint = Float3({ box.Center()[0] - markerTranslationMV[0], box.Center()[1] - markerTranslationMV[1], 0.f });
		zoom = ZoomForBox(box, visSettings.general.boundingBoxZoomAllFactor, visSettings.general.boundingBoxZoomAllOffset);
		float extremes[4];
		const float perspective = ModelCentricPerspective(GetSettingsView(viewID, visSettings));
		if (perspective > 0.f && PerspectiveExtremes(graphicsDataList, rotationMV, WindowRatio(), perspective, visSettings, viewID,
			itemID, extremes))
		{
			Float3 center;
			FitToExtremes(extremes, box, visSettings.general.boundingBoxZoomAllFactor, visSettings.general.boundingBoxZoomAllOffset, center, zoom);
			centerPoint = Float3({ center[0] - markerTranslationMV[0], center[1] - markerTranslationMV[1], 0.f });
		}

		const VSettingsView& settingsView = GetSettingsView(viewID, visSettings);
		if (cameraPosition != nullptr && !settingsView.camera.modelCentricView && settingsView.camera.perspective > 0.f) //as ZoomAll (#3000)
		{
			float distance = box.Radius() / settingsView.camera.perspective;
			Matrix3DF A = GetRotation3DF().GetTransposed();
			*cameraPosition = A * Float3({ 0.f, 0.f, box.Center()[2] + distance }); //x, y by centerPoint, as ZoomAll
		}
		return true;
	}

	//! ZoomAll compute actions: optionally update graphics;with VSC, a tracked marker's translation is
	//! subtracted, so that the scene is centered with the tracking applied, and it stays so while the marker moves (#2309)
	//! cameraPosition: a camera-centric perspective view moves its camera with the zoom (#3000); the caller gives the
	//! current camera position of the view and writes the result into the settings, which this function only reads (#4184)
	void ComputeZoomAll(const VisualizationSettings& visSettings, VisualizationSystemContainerBase* VSC = nullptr, Index viewID = 0, Float3* cameraPosition = nullptr)
	{
		float bbFactor = visSettings.general.boundingBoxZoomAllFactor;
		float bbOffset = visSettings.general.boundingBoxZoomAllOffset;

		//center point shifts scene in x/y plane
		centerPoint = Float3({ boundingBox.Center()[0], boundingBox.Center()[1], 0.f }); //do not use Z-coordinate!
		if (VSC != nullptr)
		{
			Matrix3DF rotationMV = GetRotation3DF();
			Float3 markerTranslationMV;
			GetTrackedMarkerTransformation(VSC, GetSettingsView(viewID, visSettings), rotationMV, markerTranslationMV);
			centerPoint[0] -= markerTranslationMV[0];
			centerPoint[1] -= markerTranslationMV[1];
		}

		if (!visSettings.general.zoomAllUseBoundingBox)
		{
			//this->zoom = 0.5f * 0.4f * this->maxSceneSize; //original until 2026-01-06 (1.10.52)
			float factor = bbFactor * this->maxSceneSize;
			if (this->maxSceneSize + bbOffset > factor)
			{
				factor = this->maxSceneSize + bbOffset;
			}
			this->zoom = 0.5f * factor / 1.41421f; //this is slightly larger zoom-value than original
		}
		else if (perspectiveExtremesPerspective > 0.f && perspectiveExtremesPerspective == ModelCentricPerspective(GetSettingsView(viewID, visSettings))
			&& fabsf(perspectiveExtremesRatio - WindowRatio()) <= 1e-6f * WindowRatio())
		{
			//a model-centric perspective view: the part of the scene towards the eye appears larger (#4240)
			Float3 center;
			FitToExtremes(perspectiveExtremes, boundingBox, bbFactor, bbOffset, center, this->zoom);
			centerPoint[0] += center[0] - boundingBox.Center()[0];
			centerPoint[1] += center[1] - boundingBox.Center()[1];
		}
		else
		{
			this->zoom = ZoomForBox(this->boundingBox, bbFactor, bbOffset);
		}

		//a camera-centric perspective view looks from the camera position: ZoomAll puts it in front of the center of the
		//scene, at the distance from which the zoom just shows the scene - before, the eye stayed where cameraPosition
		//was, by default in the scene (#3000)
		const VSettingsView& settingsView = GetSettingsView(viewID, visSettings);
		if (cameraPosition != nullptr && !settingsView.camera.modelCentricView && settingsView.camera.perspective > 0.f)
		{
			float distance = 0.5f * this->maxSceneSize / settingsView.camera.perspective;
			Matrix3DF A = GetRotation3DF().GetTransposed(); //rotation of the view, as the bounding box is computed
			*cameraPosition = A * Float3({ 0.f, 0.f, this->boundingBox.Center()[2] + distance });
		}
	}

};

//! A generic visualization class, which is used by Renderer class GLFW and Visualization
//! Used to send signals from Renderer class GLFW, e.g. for update of graphics data
class VisualizationSystemContainerBase
{
public:
	//! OpenGL renderer sends message that graphics shall be updated
	virtual void UpdateGraphicsData(const VisualizationSettings& settings) = 0;		//!< renderer reports to simulation to update the graphics data; settings: what the build reads, the snapshot of the render thread (#4184)
	virtual void InitializeRenderState(bool validInitialization, bool initializeOnlyIfInvalid = false) = 0;	//!< Initialize RenderState (when renderer is started, etc.) using current visualizationSettings; validInitialization shall be false at instantiation where VisualizationSettings contains default values; initializeOnlyIfInvalid: only initialize if no valid previous initialization was done

	virtual void StopSimulation(bool flag = true) = 0;			//!< renderer reports to simulation that simulation shall be interrupted
	virtual void ForceQuitSimulation(bool flag = true) = 0;		//!< renderer reports that render window is closed and simulation shall be shut down
    virtual void ContinueSimulation() = 0;		//!< renderer reports to simulation that simulation can be continued
    virtual void SwitchPauseSimulation() = 0;		//!< renderer reports to simulation that paused shall be switched
    virtual void UpdateGraphicsDataNow() = 0;	//! renderer signals to update the graphics data, e.g. if settings have changed
	//virtual void SetVisualizationIsRunning(bool flag = true) = 0;	//! renderer signals that visualizationIsRunning flag should be set to "flag"
	virtual void SaveImageFinished(Index viewID) = 0;		//! renderer signals that frame has been grabed and saved
	virtual bool SaveImageRequest(Index viewID) = 0;		//! signal renderer that a frame shall be recorded
	virtual bool SaveImageAsData(Index viewID) = 0;			//! signal renderer that a frame shall be stored in data
	virtual ResizableArray<uint8_t>* ImageData(Index viewID) = 0; //! storage for image data if frame is retrieved as data
	virtual SlimVectorBase<Index, 2>* GetImageDataSize(Index viewID) = 0; //! width and height of image in ImageData()
	virtual bool GetAndResetZoomAllRequest(Index viewID) = 0;//! get zoom all request and reset to false
	virtual void SetZoomAllRequest(Index viewID, bool flag) = 0; //!< request ZoomAll
	virtual Index GetAndResetZoomToItemRequest(Index viewID) = 0; //!< the item to zoom to, or itemIDinvalidValue (#3027)
	virtual void SetSelectRequest(Index viewID, Index x, Index y) = 0; //!< the pixel of the window (from the top left) at which the next frame selects the item, as a click does; for tests
	virtual bool GetAndResetSelectRequest(Index viewID, Index& x, Index& y) = 0; //!< true with the pixel of SetSelectRequest, once
	virtual bool GetAndResetWindowGeometryRequest(Index viewID) = 0; //!< true: the open window shall take the size and position of the settings of its view (#3774)
	virtual void SetComputeMaxSceneRequest(bool flag) = 0;
	virtual bool GetComputeMaxSceneRequest() = 0;

    //get marker position and orientation
	virtual void GetMarkerPositionOrientation(Index markerNumber, Index mbsNumber, Vector3D& position, Matrix3D& orientation, bool& hasPosition, bool& hasOrientation) = 0;
    //get sensor data list (if available); return true if further sensors available
    virtual bool GetSensorsPositionsVectorsLists(Index mbsNumber, Index positionSensorIndex, Index vectorSensorIndex, Index triadSensorIndex,
        Vector3DList& sensorTracePositions, Vector3DList& sensorTraceVectors, Matrix3DList& sensorTraceTriads, Vector sensorTraceValues, 
        const VSettingsTraces& traces) = 0;

	virtual std::vector<VSettingsMaterial>* GetGraphicsMaterialList() = 0;
	virtual ScopePlot::StaticGraphics& GetScopeStaticGraphics() = 0; //!< the static items of the scopes (#3237)
	virtual RendererControls::ControlList& GetRendererControls() = 0; //!< the buttons, sliders and labels of the render window (#3400)
	virtual uint64_t StateUpdateCounter() = 0; //!< the sum of the update counters of the states of the systems: it changes with every new state (#3401)
	virtual uint64_t GraphicsDataBuildCounter() = 0; //!< the sum of the builds of the graphics data of the systems, for the renderer diagnosis (CTRL+F2)
	virtual bool SimulationIsPaused() = 0; //!< a system is paused (SPACE) (#3401)
	virtual bool SimulationIsRunning() = 0; //!< a solver runs for a system (#3779)
	virtual void CopyMaterialsFromVisualizationSettings() = 0;

	//! added to directly access this data from GlfwClient
	virtual ResizableArray<GraphicsData*>& GetGraphicsDataList() = 0;
	virtual VisualizationSettings& GetVisualizationSettings() = 0;
	virtual RenderState& GetRenderState(Index viewID) = 0;
	virtual std::recursive_mutex& GetRenderStateMutex(Index viewID) = 0; //!< the lock of the RenderState of a view (#4184): held by the render thread for a frame, a zoom or an input action, by the Python thread while it reads or sets the state


	virtual std::string GetComputationMessage(bool solverInformation = true,
		bool solutionInformation = true, bool solverTime = true) = 0; //! any multi-line text message from computation to be shown in renderer (e.g. time, solver, ...)
	virtual MainSystem* GetMainSystemBacklink(Index iSystem) = 0; //! REMOVE: get backlink of ith main system (0 if not existing), temporary for selection
	virtual Index NumberOFMainSystemsBacklink() const = 0; //! REMOVE: get backlink to number of main systems, temporary for selection
	virtual bool DoSingleIdleOperation() = 0; //!< this function does any idle operations (execute some python commands) and returns false if stop flag in the render engine, otherwise true;

	virtual ~VisualizationSystemContainerBase() {} //added for correct deletion of derived classes

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//HELPER FUNCTIONS

	//! compute RGBA-color for given value within a min/max range
	virtual Float4 ColorBarColor(float minVal, float maxVal, float value, float alpha = 1.f) = 0;

	//!transform pixel coordinates (from bottom/left, [0..width-1, 0..height-1]) into GL_MODELVIEW vertex coordinates
	//!works with 	glMatrixMode(GL_MODELVIEW);glLoadIdentity();
	Float2 PixelsToModelViewCoordinates2D(float x, float y, Index widthPixels, Index heightPixels, float zoom)
	{
		if (widthPixels == 0 || heightPixels == 0) { return Float2({ 0, 0 }); }
		float ratio = widthPixels / (float)heightPixels + 2e-7f; // for round off errors

		//x,y in pixels; origin is bottom/left
		float vx = zoom * ratio * (-1.f + 2.f * x / widthPixels);
		float vy = zoom * (-1.f + 2.f * y / heightPixels);
		return Float2({ vx, vy });
	}
	//!transform pixel coordinates (from bottom/left, [0..width-1, 0..height-1]) into GL_MODELVIEW vertex coordinates
	//!works with 	glMatrixMode(GL_MODELVIEW);glLoadIdentity();
	Float3 PixelsToModelViewCoordinates(float x, float y, Index widthPixels, Index heightPixels, float zoom, float offsetZ = 0)
	{
		Float2 p = PixelsToModelViewCoordinates2D(x, y, widthPixels, heightPixels, zoom);
		return Float3({ p[0], p[1], offsetZ });
	}
	//!transform GL_MODELVIEW vertex coordinates into pixel coordinates (from bottom/left, [0..width-1, 0..height-1]) 
	//!works with 	glMatrixMode(GL_MODELVIEW);glLoadIdentity();
	Float2 ModelViewCoordinatesToPixels(const Float2& pos2D, Index widthPixels, Index heightPixels, float zoom)
	{
		if (widthPixels == 0 || heightPixels == 0 || zoom == 0) { return Float2({ 0, 0 }); }
		float ratio = widthPixels / (float)heightPixels + 2e-7f; // for round off errors

		float vx = pos2D[0];
		float vy = pos2D[1];

		//x,y in pixels; origin is bottom/left
		float x = widthPixels * (vx / (zoom * ratio) + 1.f) / 2.f;
		float y = heightPixels * (vy / zoom + 1.f) / 2.f;
		return Float2({ x, y });
	}

	//!transform pixel coordinates (x, y) (from bottom/left, [0..width-1, 0..height-1]) into OpenGL (3D) coordinates
	//!in a certain ortho-projection (x-y plane, x-z plane, etc.)
	Vector2D PixelsToOpenGLCoordinates2D(double x, double y, const RenderState& state)
	{
		double height = (double)state.currentWindowSize[1];
		if (height == 0.) { height = 1.; }//for safety
		double factor = 2. * state.zoom / height;

		return factor * Vector2D({ x - 0.5 * state.currentWindowSize[0],-(y - 0.5 * state.currentWindowSize[1]) }) 
			   + Vector2D({ (double)state.centerPoint[0], (double)state.centerPoint[1] });
	}

	//! check if view is axis-aligned, e.g., x-y, x-z, z-y, etc.
	bool IsAxisAlignedView(const RenderState& state)
	{
		const Matrix4DF& A = state.modelRotation;
		for (int i = 0; i < 3; ++i) {
			//sum the absolute values of the components of the basis vector
			float rowSum = fabs(A(0, i)) + fabs(A(1, i)) + fabs(A(2, i));

			if (fabs(rowSum - 1.0f) > 1e-5) { return false; }
		}
		return true;
	}
};

inline void RenderState::GetRotationTranslationFWithMarker(Matrix3DF& rotationMV, Float3& translationMV,
	VisualizationSystemContainerBase* VSC, const VSettingsView& settingsView,
	bool useColumnMajor)
{
	GetRotationTranslationF(rotationMV, translationMV); //? include useColumnMajor ?

	if (!settingsView.camera.modelCentricView)
	{
		translationMV += rotationMV * settingsView.camera.cameraPosition; //in marker-frame; without camera-rotation...
	}

	Float3 markerTranslationMV;
	GetTrackedMarkerTransformation(VSC, settingsView, rotationMV, markerTranslationMV);
	translationMV += markerTranslationMV;

	if (!useColumnMajor)
	{
		rotationMV.TransposeYourself();
	}
}

inline void RenderState::GetTrackedMarkerTransformation(VisualizationSystemContainerBase* VSC, const VSettingsView& settingsView,
	Matrix3DF& rotationMV, Float3& markerTranslationMV)
{
	markerTranslationMV = Float3(0.f);
	//update center point if tracked by marker
	if (settingsView.camera.trackMarker != -1)
	{
		Vector3D markerPosition;
		Matrix3D markerOrientation;
		bool hasPosition;
		bool hasOrientation;
		VSC->GetMarkerPositionOrientation(settingsView.camera.trackMarker,
			settingsView.camera.trackMarkerMbsNumber, markerPosition, markerOrientation, hasPosition, hasOrientation);

		if (hasOrientation && settingsView.camera.trackMarkerOrientation.SumAbs() == 3.f)
		{ //track orientation as well!
			Matrix3DF markerOrientation3DF;
			markerOrientation3DF.CopyFrom(markerOrientation);
			//superimposed initial rotation, same for model and camera-centric:
			rotationMV = markerOrientation3DF * rotationMV;
		}

		if (hasPosition)
		{  //track only selected position coordinates:
			markerPosition[0] *= (Real)settingsView.camera.trackMarkerPosition[0];
			markerPosition[1] *= (Real)settingsView.camera.trackMarkerPosition[1];
			markerPosition[2] *= (Real)settingsView.camera.trackMarkerPosition[2];

			Float3 markerPosition3DF;
			markerPosition3DF.CopyFrom(markerPosition);
			//convert model-centric marker to camera-frame:
			markerTranslationMV = markerPosition3DF * rotationMV;
		}
	}
}


#endif
