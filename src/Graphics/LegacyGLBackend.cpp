/** ***********************************************************************************************
* @brief        The legacy OpenGL renderer behind the RenderBackend interface (#4183): the drawing code of the
*               former GlfwRenderer, moved and not rewritten; declared in GlfwClient.h
*
* @author       Gerstmayr Johannes (Maintainer / Prompting)
* @AI-use       Implemented by Anthropic Claude Code
* @date         2026-12-14 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN

************************************************************************************************ */

#include "Graphics/GlfwClient.h"
#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/IconBar.h"
#include "Graphics/TextureStore.h"
#include "Graphics/ScopePlot.h"
#include "Graphics/characterBitmap.h"
#include "Graphics/VisualizationPrimitives.h"
#include "Linalg/Geometry.h"

#ifdef USE_GLFW_GRAPHICS

LegacyGLBackend::LegacyGLBackend(RendererService& serviceInit) : service(serviceInit), renderViews(serviceInit.renderViews),
	visSettings(serviceInit.visSettings), basicVisualizationSystemContainer(serviceInit.basicVisualizationSystemContainer),
	graphicsDataList(serviceInit.graphicsDataList), selection(serviceInit.selection)
{
}

void LegacyGLBackend::Initialize(Index viewID)
{
	guint fontSize = (guint)(GetSettingsView(viewID, *visSettings).window.globalFontSize * service.GetFontScaling(viewID)); //use this size for fonts throughout
	InitFontBitmap(fontSize); //fontSize only used in old bitmap mode!
	InitGLlists();
}

void LegacyGLBackend::Shutdown()
{
	DeleteFonts();
	DeleteGLlists();
	DeleteSceneTextures();
}

//! the scene in the projection of the view, then the static overlay
void LegacyGLBackend::RenderView(Index viewID, int width, int height)
{
	RenderState* state = renderViews.State(viewID);
	float ratio = width / (float)height;
	float zoom = state->zoom;
	Render3Dobjects(viewID, width, height, ratio, zoom);
	RenderStaticOverlay(viewID, width, height);
}

void LegacyGLBackend::RenderStaticOverlay(Index viewID, int width, int height)
{
	RenderState* state = renderViews.State(viewID);
	float ratio = width / (float)height;
	float zoom = state->zoom;

	//do this always, e.g. if the projection is modified:
	//for texts, axes, etc.: draw without perspective
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();
	glOrtho(-ratio * zoom, ratio * zoom, -zoom, zoom, 
		-visSettings->openGL.zMaxSceneFactor * 2.f * state->maxSceneSize, 
		visSettings->openGL.zMaxSceneFactor * 2.f * state->maxSceneSize); //https: //www.khronos.org/opengl/wiki/Viewing_and_Transformations#How_do_I_implement_a_zoom_operation.3F

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	if (GetSettingsView(viewID, *visSettings).window.showComputationInfo ||
		GetSettingsView(viewID, *visSettings).window.showMouseCoordinates ||
		GetSettingsView(viewID, *visSettings).window.showRenderStateInfo ||
		state->rendererDiagnosis.size() != 0 ||
		(visSettings->contour.advanced.showColorBar && (visSettings->contour.outputVariable != OutputVariableType::_None ||
			OverlayBuilder::ItemColorBarData(basicVisualizationSystemContainer, *visSettings))) ||
		GetSettingsView(viewID, *visSettings).scene.drawCoordinateSystem)
	{
		glMatrixMode(GL_MODELVIEW);
		glLoadIdentity();
		SetGLdepthMask(GL_FALSE); //draw system information and coordinate system always in front

		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//new approach 2025-12 with static objects that are pre-computed
		OverlayBuilder::GetGraphicsDataStatic(viewID, basicVisualizationSystemContainer, *visSettings, graphicsDataStatic, renderViews.View(viewID).input, selection, true);

		float offsetZ = 0.95f * visSettings->openGL.zMaxSceneFactor * 2.f * state->maxSceneSize; //absolute offset for lines and triangles
		bool transparentText = true;
		float offsetZrelative = 0.95f * visSettings->openGL.zMaxSceneFactor * 2.f; //NEW: offset relative to maxSceneSize (mult. inside DrawString)
		for (const GLText& text : graphicsDataStatic.glTexts)
		{
			float textFontSizeScaled = text.fontSize ? text.fontSize * state->displayScaling : GetSettingsView(viewID, *visSettings).window.globalFontSize * state->displayScaling;
			DrawString(viewID, graphicsDataStatic.TextOf(text), textFontSizeScaled, text.point,
				Float3({ text.offsetX, text.offsetY, offsetZrelative }),
				text.color,
				transparentText);
		}

		glLineWidth(visSettings->openGL.lineWidth);
		if (visSettings->openGL.advanced.lineSmooth) { glEnable(GL_LINE_SMOOTH); }
		SetGLdepthMask(GL_TRUE);
		for (const GLLine& item : graphicsDataStatic.glLines)
		{
			glBegin(GL_LINES);
			glColor4f(item.color1[0], item.color1[1], item.color1[2], item.color1[3]);
			glVertex3f(item.point1[0], item.point1[1], item.point1[2] + offsetZ);
			glColor4f(item.color2[0], item.color2[1], item.color2[2], item.color2[3]);
			glVertex3f(item.point2[0], item.point2[1], item.point2[2] + offsetZ);
			glEnd();
		}

		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//light settings for 3D object overlay (coordinate system, etc.)
		//triangles: static unshaded and static shaded
		glShadeModel(GL_SMOOTH);

		float a1 = 0.f; //turned off because now using global ambient light: GL_LIGHT_MODEL_AMBIENT
		float d1 = 0.9f;
		float s1 = 0.5f;
		float ambientLight0[] = { a1, a1, a1, 1.0f };
		float diffuseLight0[] = { d1, d1, d1, 1.0f };
		float specularLight0[] = { s1, s1, s1, 1.0f };
		float light0position[] = { 0.f,0.f,-10.f, 0.0f };
		float materialSpecularAmbient[] = { 0.7f,0.7f,0.7f,1.f };

		// Assign created components to GL_LIGHT0
		//only glLightfv works properly, not glLightf ...:
		glLightfv(GL_LIGHT0, GL_AMBIENT, ambientLight0);
		glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuseLight0);
		glLightfv(GL_LIGHT0, GL_SPECULAR, specularLight0);
		glLightfv(GL_LIGHT0, GL_POSITION, light0position);

		glLightf(GL_LIGHT0, GL_CONSTANT_ATTENUATION, 1.f);
		glLightf(GL_LIGHT0, GL_LINEAR_ATTENUATION, 0);
		glLightf(GL_LIGHT0, GL_QUADRATIC_ATTENUATION, 0);
		glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, true);
		glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, true);

		//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//MATERIAL and Light model:
		glEnable(GL_COLOR_MATERIAL); //otherwise colors are grey
		glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, 32.f);
		glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, materialSpecularAmbient);
		glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, materialSpecularAmbient);

		glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);


		glEnable(GL_LIGHT0);
		glDisable(GL_LIGHT1);
		glDisable(GL_LIGHT2);
		glDisable(GL_LIGHT3);


		//arrows would require light in camera frame, position-independent (0,0,1,0) ?
		//add second static flag to enable lighting for such objects!
		bool lightsOn = false;
		if (visSettings->openGL.advanced.enableLighting) { glDisable(GL_LIGHTING); }
		for (const GLTriangle& item : graphicsDataStatic.glTriangles)
		{
			bool isShaded = item.itemID <= itemIDstaticObjectShaded;
			float localOffset = (item.itemID == itemIDstaticObjectWithoutZoff) ? 0.f : offsetZ; //these objects are not on top!
			if (visSettings->openGL.advanced.enableLighting)
			{
				if (isShaded && !lightsOn) { glEnable(GL_LIGHTING); lightsOn = true; }
				else if (!isShaded && lightsOn) { glDisable(GL_LIGHTING); lightsOn = false; }
			}

			glBegin(GL_TRIANGLES);
			glColor4f(item.colors[0][0], item.colors[0][1], item.colors[0][2], item.colors[0][3]);
			if (isShaded) { glNormal3fv(item.normals[0].GetDataPointer()); }
			glVertex3f(item.points[0][0], item.points[0][1], item.points[0][2] + localOffset);

			glColor4f(item.colors[1][0], item.colors[1][1], item.colors[1][2], item.colors[2][3]);
			if (isShaded) { glNormal3fv(item.normals[1].GetDataPointer()); }
			glVertex3f(item.points[1][0], item.points[1][1], item.points[1][2] + localOffset);

			glColor4f(item.colors[2][0], item.colors[2][1], item.colors[2][2], item.colors[2][3]);
			if (isShaded) { glNormal3fv(item.normals[2].GetDataPointer()); }
			glVertex3f(item.points[2][0], item.points[2][1], item.points[2][2] + localOffset);
			glEnd();
		}
		if (visSettings->openGL.advanced.enableLighting) { glDisable(GL_LIGHTING); }
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	}
	if (graphicsDataList)
	{
		if (graphicsDataList->NumberOfItems() > 1 &&
			visSettings->contour.advanced.showColorBar && visSettings->contour.outputVariable != OutputVariableType::_None)
		{
			service.ShowMessage("WARNING: contour plot color bar only works for one single MainSystem (mbs)");
		}
	}
}

//! zoom in to mouse position (x,y), used to render that area lateron (replacement for gluPickMatrix(...)
void LegacyGLBackend::SetViewOnMouseCursor(GLdouble x, GLdouble y, GLdouble delX, GLdouble delY, GLint viewport[4])
{
	if (delX <= 0 || delY <= 0) 
	{ 
		service.ShowMessage("SetViewOnMouseCursor: not allowed with delX<=0 or delY<=0", 5);
		//a message, not an exception, in the renderer thread
		return; 
	}

	/* Translate and scale the picked region to the entire window */
	glTranslated((viewport[2] - 2 * (x - viewport[0])) / delX,
		(viewport[3] - 2 * (y - viewport[1])) / delY, 0);
	glScaled(viewport[2] / delX, viewport[3] / delY, 1.0);
}

//! function to evaluate selection of items
void LegacyGLBackend::MouseSelectOpenGL(Index viewID, Index mouseX, Index mouseY, Index& itemID, float& zDepth, std::array<double, 3>& position, bool& hasPosition)
{
	hasPosition = false;
	RenderState* state = renderViews.State(viewID);
	GLFWwindow* window = renderViews.GetWindow(viewID);

	//++++++++++++++++++++++++++++++++++++++++
	//put into separate function, for Render(...)
	int width, height;

	glfwGetFramebufferSize(window, &width, &height);

	state->currentWindowSize[0] = width;
	state->currentWindowSize[1] = height;

	service.SetRenderStateScreenSize(viewID, width, height);
	float ratio = height != 0 ? width / (float)height : (float)width;
	float zoom = state->zoom;

	//++++++++++++++++++++++++++++++++++++++++

	const Index selectBufferSize = 1000; //size for number of objects picked at same time
	GLuint selectBuffer[selectBufferSize];
	glSelectBuffer(selectBufferSize, selectBuffer);

	glRenderMode(GL_SELECT);

	GLint viewport[4];
	glGetIntegerv(GL_VIEWPORT, viewport);

	float backgroundColor = 0.f;
	glClearColor(backgroundColor, backgroundColor, backgroundColor, 1.0f);
	glStencilMask(~0); //make sure that all stencil bits are cleared
	glClearStencil(0);
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

	//++++++++++++++++++++++++++++++++++++++++
	//from Render(...) 
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();

	GLdouble selectArea = 3; //3 seems to work properly; size of the select area (could be larger than 1 pixel to average)
	SetViewOnMouseCursor(mouseX, viewport[3] - mouseY, selectArea*ratio, selectArea, viewport); //add ratio to make area non-distorted?q

	//++++++++++++++++++++++++++++++++++++++++
	SetProjection(viewID, width, height, ratio, zoom); //set zoom, perspective, ...; may not work for larger perspective

	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();

	SetModelRotationTranslation(viewID);

	//++++++++++++++++++++++++++++++++++++++++

	//add one name in hierarchie and then draw scene with names
	glInitNames();
	glPushName(1);

	const bool selectionMode = true;
	RenderGraphicsData(viewID, selectionMode); //render scene with names

	glPopName();
	//++++++++++++++++++++++++++++++++++++++++
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();

	glMatrixMode(GL_MODELVIEW);
	glPopMatrix();

	Index numberOfItemsFound = glRenderMode(GL_RENDER);

	//++++++++++++++++++++++++++++++++++++++++
	//evaluate items:

	Index  itemIDnearest = 0;
	GLuint minimalDepth = 0; //clip other items that are closer
	Index tempItemIndex;
	Index tempItemMbsNumber;
	ItemType tempItemType;
	Index itemTypeIndex;
	for (Index i = 0; i < numberOfItemsFound; i++)
	{
		GLuint currentItemID = selectBuffer[4 * i + 3];
		GLuint curdepth = selectBuffer[4 * i + 1];
		
		ItemID2IndexType(currentItemID, tempItemIndex, tempItemType, tempItemMbsNumber);
		itemTypeIndex = (Index)tempItemType;
		itemTypeIndex = itemTypeIndex == 0 ? 0 : 1 << (itemTypeIndex-1); //convert into binary flags

		if (currentItemID != 0
			&& (curdepth < minimalDepth || !itemIDnearest)
			&& EXUstd::IsOfTypeAndNotNone(visSettings->interactive.advanced.selectionLeftMouseItemTypes, itemTypeIndex)
			)
		{
			minimalDepth = curdepth;
			itemIDnearest = currentItemID;
		}
	}

	itemID = itemIDnearest;
	zDepth = (float)minimalDepth/(float)(4294967295); //2^32-1

	//the point of the surface at the mouse: the mouse pixel, the center of the select area, with the minimal depth
	//of the item in that area, through the matrices of the view without the select area
	if (itemID != 0 && viewport[2] > 0 && viewport[3] > 0)
	{
		GLdouble projection[16], modelView[16];
		glMatrixMode(GL_PROJECTION);
		glPushMatrix();
		glLoadIdentity();
		SetProjection(viewID, width, height, ratio, zoom);
		glGetDoublev(GL_PROJECTION_MATRIX, projection);
		glPopMatrix();
		glMatrixMode(GL_MODELVIEW);
		glPushMatrix();
		glLoadIdentity();
		SetModelRotationTranslation(viewID);
		glGetDoublev(GL_MODELVIEW_MATRIX, modelView);
		glPopMatrix();
		const double windowX = (double)mouseX - viewport[0];
		const double windowY = (double)(viewport[3] - mouseY) - viewport[1];
		hasPosition = UnprojectPoint(projection, modelView, 2. * windowX / viewport[2] - 1., 2. * windowY / viewport[3] - 1.,
			(double)minimalDepth / 4294967295., false, position);
	}
}

//load GL_PROJECTION and set according to zoom, perspective, etc.
void LegacyGLBackend::SetProjection(Index viewID, int width, int height, float ratio, float zoom)
{
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	const Matrix4DF& P = state->projectionMatrix;
	float maxSize = state->maxSceneSize;
	float perspective = settingsView.camera.perspective;
	float zFactor = visSettings->openGL.zMaxSceneFactor;

	if (P(0, 0) == 1.f && P(1, 1) == 1.f && P(2, 2) == 1.f && P(3, 3) == 1.f) //in this case, no projection has been provided
	{
		Float3 nearFar = settingsView.camera.nearFarPlaneOffset;
		float zNear = -zFactor * 2.f * maxSize;
		float zFar = zFactor * 2.f * maxSize;
		if (perspective <= 0)
		{
			if (nearFar[2] == 1.f) { zNear = nearFar[0]; zFar = nearFar[1]; }
			//https: //www.khronos.org/opengl/wiki/Viewing_and_Transformations#How_do_I_implement_a_zoom_operation.3F
			glOrtho(- ratio * zoom, ratio * zoom, -zoom, zoom, zNear, zFar);
		}
		else
		{
			//perspective: the frustum of the render state, which the raytracer uses as well (#3000)
			Matrix3DF rotationMV;
			Float3 translationMV;
			state->GetRotationTranslationFWithMarker(rotationMV, translationMV, basicVisualizationSystemContainer, settingsView);
			float eyeZ, tanHalfAngle;
			state->ComputePerspectiveFrustum(settingsView, zFactor, translationMV, zoom, eyeZ, zNear, zFar, tanHalfAngle);

			float top = tanHalfAngle * zNear;
			glFrustum(-ratio * top, ratio * top, -top, top, zNear, zFar);

			//the model-centric view: the eye in front of the focal plane
			if (eyeZ != 0.f) { glTranslatef(0.f, 0.f, -eyeZ); }
		}
	}
	else //a projection matrix was given from outside, through SetState (renderState)
	{
		if (state->projectionInfo == 0) //for companion window
		{
			glOrtho(-ratio * zoom, ratio*zoom, -zoom, zoom, -zFactor * 2.*maxSize, zFactor * 2.*maxSize); //https: //www.khronos.org/opengl/wiki/Viewing_and_Transformations#How_do_I_implement_a_zoom_operation.3F
			glMultMatrixf(state->projectionMatrix.GetDataPointer());
		}
		else if (state->projectionInfo == 1) //load matrix
		{
			glLoadMatrixf(state->projectionMatrix.GetDataPointer());
		}
		else if (state->projectionInfo == 2) //apply matrix after glOrtho
		{
			//additional projection has been provided and is added after glOrtho
			glOrtho(-ratio * zoom, ratio*zoom, -zoom, zoom, -zFactor * 2.*maxSize, zFactor * 2.*maxSize); //https: //www.khronos.org/opengl/wiki/Viewing_and_Transformations#How_do_I_implement_a_zoom_operation.3F
			glMultMatrixf(state->projectionMatrix.GetDataPointer());
		}

	}
}

//! set model view rotation and translation, unified for Render and mouse select
void LegacyGLBackend::SetModelRotationTranslation(Index viewID)
{
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	//++++++++++++++++++++++++++++++++++++++++++++++++++++
	//model rotation and translation, include rotation center point
	Matrix4DF A;
	Matrix3DF rotationMV;
	Float3 translationMV;

	state->GetRotationTranslationFWithMarker(rotationMV, translationMV, 
		basicVisualizationSystemContainer, settingsView);

	A = state->modelRotation; //copy; only modify in case of trackMarker
	//map rotation matrix to part of 16 components in A
	A.SetSubmatrix(rotationMV, 0, 0);

	//we update the current transformation, but we do not update state->modelRotation / centerPoint 
	// (only done with view transformations using mouse/keys)
	glTranslatef(-translationMV[0], -translationMV[1], -translationMV[2]);
	glMultMatrixf(A.GetDataPointer());
}

void LegacyGLBackend::Render3Dobjects(Index viewID, int screenWidth, int screenHeight, float screenRatio, float zoom)
{
	RenderState* state = renderViews.State(viewID);

	state->currentWindowSize[0] = screenWidth;
	state->currentWindowSize[1] = screenHeight;

	glViewport(0, 0, screenWidth, screenHeight);

	Float4 bg = visSettings->general.backgroundColor;
	glClearColor(bg[0], bg[1], bg[2], bg[3]); //(float red, float green, float blue, float alpha);
	SetGLdepthMask(GL_TRUE); //glClear does not clear the depth buffer while its mask is off, as the text of the last frame may leave it (#3543)
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
	glStencilMask(~0); //make sure that all stencil bits are cleared
	glClearStencil(0);

	//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//main render process
	glMatrixMode(GL_PROJECTION);
	glLoadIdentity();

	SetProjection(viewID, screenWidth, screenHeight, screenRatio, zoom); //set zoom, perspective, ...

	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();

	glEnable(GL_DEPTH_TEST); //should be always enabled for correct depth
	glEnable(GL_BLEND);

	AddGradientBackground(zoom, screenRatio); //draw first, as it is drawn without depth test at the very background
	SetGLLights(viewID);

	SetModelRotationTranslation(viewID);

    RenderSensorTraces(viewID);
    RenderGraphicsData(viewID);
}

void LegacyGLBackend::AddGradientBackground(float zoom , float ratio)
{
	//create special gradient background
	if (visSettings->general.useGradientBackground)
	{
		Float4 bg = visSettings->general.backgroundColor;
		Float4 bg2 = visSettings->general.backgroundColorBottom;
		glDisable(GL_DEPTH_TEST);
		glBegin(GL_QUADS);
		//red color
		glColor3f(bg2[0], bg2[1], bg2[2]);
		float ax = zoom * ratio;
		float ay = zoom;
		glVertex2f(-ax, -ay);
		glVertex2f(ax, -ay);
		//blue color
		glColor3f(bg[0], bg[1], bg[2]);
		glVertex2f(ax, ay);
		glVertex2f(-ax, ay);
		glEnd();
		glEnable(GL_DEPTH_TEST);
	}

}




//! Render particulary the text of multibody system; selectionMode==true adds names
void LegacyGLBackend::RenderGraphicsDataText(Index viewID, GraphicsData* data, Index lastItemID, 
	bool highlight, Index highlightID, Float4 highlightColor2, Float4 otherColor2, bool selectionMode)
{
	RenderState* state = renderViews.State(viewID);
	
	if (visSettings->openGL.advanced.lineSmooth) { glDisable(GL_LINE_SMOOTH); }

    float textheight = GetSettingsView(viewID, *visSettings).window.globalFontSize;

	Matrix4DF modelviewRotation = state->modelRotation;
	Matrix4DF modelviewRotationTp = modelviewRotation.GetTransposed();

	float textFontSize;
    float offsetZ = 0.f; //positive values make it more visible than other objects!
	if (visSettings->general.textAlwaysInFront && GetSettingsView(viewID, *visSettings).camera.perspective == 0) //large offset does not work for perspective
	{
		offsetZ = visSettings->openGL.zMaxSceneFactor * 1.f; //relative to maxSceneSize; factor 1.f is used to stay far away from limit (for large scenes!)
	}
    else
    {
        offsetZ = visSettings->general.textOffsetFactor;
    }
    bool transparent = !visSettings->general.textHasBackground;

	glPushMatrix(); //store current matrix -> before rotation
	glMultMatrixf(modelviewRotationTp.GetDataPointer()); //rotate back -> rotation not applied to text! translation is done by OpenGL MODELVIEW

    for (const GLText& text : data->glTexts)
    {
        if (selectionMode) { if (text.itemID != lastItemID) { glLoadName(text.itemID); lastItemID = text.itemID; } }
        textFontSize = text.fontSize ? text.fontSize * service.GetFontScaling(viewID) : textheight * service.GetFontScaling(viewID);

		Float3 pos;
		TransformVertex(text.point, modelviewRotation, pos); //add rotation to position of text, but do not rotate text

        if (!highlight)
        {
            DrawString(viewID, data->TextOf(text), textFontSize, pos, Float3({ text.offsetX, text.offsetY, offsetZ }), text.color, transparent);
        }
        else
        {
            Float4 color = otherColor2;
            if (text.itemID == highlightID) { color = highlightColor2; }

            DrawString(viewID, data->TextOf(text), textFontSize, pos, Float3({ text.offsetX, text.offsetY, offsetZ }), color, transparent);
        }
    }
	glPopMatrix(); //restore matrix

}

//draw sensor traces
//NOTE: this function could be moved to VisualizationSystem to create this data only once (but what happens for animations?)?
void LegacyGLBackend::RenderSensorTraces(Index viewID)
{
	RenderState* state = renderViews.State(viewID);
	
	if (visSettings->sensors.traces.showPositionTrace ||
        visSettings->sensors.traces.showVectors || 
        visSettings->sensors.traces.showTriads)
    {
        float factOffset = 1.f*state->maxSceneSize;
        if (state->zoom != 0.f) { factOffset *= 1.f / state->zoom; }

        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        glPolygonOffset(visSettings->openGL.advanced.polygonOffset*factOffset, visSettings->openGL.advanced.polygonOffset*factOffset); //
        glEnable(GL_POLYGON_OFFSET_FILL);
        glDisable(GL_POLYGON_OFFSET_LINE);

        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        if (visSettings->openGL.advanced.lineSmooth) { glEnable(GL_LINE_SMOOTH); }

        glLineWidth(visSettings->sensors.traces.lineWidth);

        //the lines are built where the raytracer builds them too (#2877)
        OverlayBuilder::SensorTraceLines(basicVisualizationSystemContainer, *visSettings, traceLines, viewID);
        glBegin(GL_LINES);
        for (const GLLine& line : traceLines)
        {
            glColor4f(line.color1[0], line.color1[1], line.color1[2], line.color1[3]);
            glVertex3f(line.point1[0], line.point1[1], line.point1[2]);
            glVertex3f(line.point2[0], line.point2[1], line.point2[2]);
        }
        glEnd(); //GL_LINES
        if (visSettings->openGL.advanced.lineSmooth) { glDisable(GL_LINE_SMOOTH); }

    }
}




void LegacyGLBackend::RenderGraphicsData(Index viewID, bool selectionMode)
{
	RenderState* state = renderViews.State(viewID);
	GLFWwindow* window = renderViews.GetWindow(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	if (graphicsDataList)
	{
		GraphicsDataListReadGuard readGuard(graphicsDataList); //also for the selection, outside a frame
		PurgeMeshDisplayLists(); //(#4179)
		bool useClipping = !(GetSettingsView(viewID, *visSettings).camera.clippingPlaneNormal == 0);
		if (useClipping && fabs(GetSettingsView(viewID, *visSettings).camera.clippingPlaneNormal.GetL2Norm() - 1.f) > 1e-5)
		{   //add some warning to show user that this normal vector does not work
			service.ShowMessage("Warning: clipping plane normal length != 1; normalizing clippingPlaneNormal", 5);
			service.ChangeViewSettings(viewID, [](VSettingsView& v) { v.camera.clippingPlaneNormal.NormalizeSafe(); });
		}
		//use this to draw coplanar lines in front polygons
		float factOffset = 1.f*state->maxSceneSize;
		if (state->zoom != 0.f) { factOffset *=  1.f / state->zoom; }

		glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
		glPolygonOffset(visSettings->openGL.advanced.polygonOffset*factOffset, visSettings->openGL.advanced.polygonOffset*factOffset); //
		glEnable(GL_POLYGON_OFFSET_FILL);
		glDisable(GL_POLYGON_OFFSET_LINE);

		Index lastItemID = itemIDinvalidValue;
		if (selectionMode)
		{
			glLoadName(EXUstd::InvalidIndex); //to have some name in it
		}
		//check if item shall be highlighted:
		bool highlight = false;
		Float4 highlightColor = visSettings->interactive.advanced.highlightColor;
		Float4 otherColor = visSettings->interactive.advanced.highlightOtherColor;
		Float4 highlightColor2 = visSettings->interactive.advanced.highlightColor; //for text and lines
		Float4 otherColor2 = visSettings->interactive.advanced.highlightOtherColor; //for text and lines

		Index highlightIndex = visSettings->interactive.highlightItemIndex;
		ItemType highlightType = visSettings->interactive.highlightItemType;
		Index highlightMbsNumber = visSettings->interactive.highlightMbsNumber;
		if (visSettings->interactive.advanced.selectionHighlights && selection.highlightIndex != EXUstd::InvalidIndex)
		{
			//if selected with mouse, temporarily use this:
			if (selection.highlightTimeout != 0. && selection.highlightTimeout < EXUstd::GetTimeInSeconds())
			{
				selection.highlightIndex = EXUstd::InvalidIndex; //from now on, no further highlighting
			}
			else
			{
				highlightIndex = selection.highlightIndex;
				highlightType = selection.highlightType;
				highlightMbsNumber = selection.highlightMbsNumber;
			}
		}

		Index highlightID = Index2ItemID(highlightIndex, highlightType, highlightMbsNumber);
		if (highlightIndex >= 0 && highlightType != ItemType::_None)
		{
			highlight = true;
			highlightColor2 = Float4({ EXUstd::Minimum(1.f,highlightColor[0] * 1.2f),
				EXUstd::Minimum(1.f,highlightColor[1] * 1.2f),
				EXUstd::Minimum(1.f,highlightColor[2] * 1.2f),
				highlightColor[3] });
			otherColor2 = Float4({ otherColor[0] * 0.5f, otherColor[1] * 0.5f, otherColor[2] * 0.5f,
				EXUstd::Minimum(0.8f,otherColor[3] * 1.5f) });
		}

		for (Index system = 0; system < graphicsDataList->NumberOfItems(); system++)
		{
			if (SystemHiddenInView(viewID, system, *visSettings)) { continue; } //view[viewID].scene.hideMbs (#3442)
			GraphicsData* data = (*graphicsDataList)[system];
			//the 6-node triangles and quadratic lines are drawn as their split, made with the build or again if the settings changed (#2709)
			EXUvis::SplitCurvedIfChanged(*data, *visSettings, settingsView.scene.showFaceEdges, settingsView.scene.showMeshEdges);
			//the bodies drawn as instances of their meshes (#4179): from display lists where the drawing is plain - no
			//selection, highlight, clipping, transparency, depth sorting, normals or shadow, which all need the
			//triangles - else as their triangles moved to the bodies, as before
			static const ResizableArray<GLTriangle> noTriangles;
			const bool instancesDirect = !data->glInstances.empty() && !selectionMode && !highlight && !useClipping
				&& !settingsView.scene.facesTransparent && !visSettings->openGL.advanced.depthSorting
				&& !visSettings->openGL.drawFaceNormals && !visSettings->openGL.drawVertexNormals && !AnyLightHasShadow();
			const ResizableArray<GLTriangle>* instanceTriangles = &noTriangles;
			if (!instancesDirect && !data->glInstances.empty())
			{
				EXUvis::FlattenInstancesIfNeeded(*data);
				instanceTriangles = &data->instanceTriangles;
			}

            //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
            //DRAW TEXT (before triangles, in order to make texts visible in case of transparency
            if (settingsView.scene.facesTransparent)
            {
                RenderGraphicsDataText(viewID, data, lastItemID, highlight, highlightID, highlightColor2, otherColor2, selectionMode);
            }
            //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

			//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
			//DRAW POINTS before triangles (nodes shown in transparent scenes)

			glLineWidth(visSettings->openGL.lineWidth);
			if (visSettings->openGL.advanced.lineSmooth) { glEnable(GL_LINE_SMOOTH); }

			if (settingsView.scene.showFaces)
			{
				if (visSettings->openGL.advanced.enableLighting) { glEnable(GL_LIGHTING); } //only enabled when drawing triangle faces
				glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
			}

			for (const GLSphere& item : data->glSpheres)
			{
				if (selectionMode) { if (item.itemID != lastItemID) { glLoadName(item.itemID); lastItemID = item.itemID; } }

				if (useClipping) { if (IsClipped(viewID, item.point)) { continue; } }

				DrawSphere(item, highlight, highlightID, otherColor2, highlightColor2, settingsView.scene.showFaces);
			}
			if (settingsView.scene.showFaces) //now turn off lighting for lines and texts
			{
				if (visSettings->openGL.advanced.enableLighting) { glDisable(GL_LIGHTING); } //only enabled when drawing triangle faces
			}

			//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
			//DRAW TRIANGLES
			if (settingsView.scene.showFaces || settingsView.scene.showMeshFaces)
			{
				if (visSettings->openGL.advanced.enableLighting) { glEnable(GL_LIGHTING); }
				glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

				if (highlight) {
					DrawTriangles<true, false, false>(data->glTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<true, false, false>(*instanceTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<true, false, false>(data->triangles6Split,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<true, false, false>(data->glTexturedTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
				}
				else if (!settingsView.scene.facesTransparent)
				{
					DrawTriangles<false, false, false>(data->glTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<false, false, false>(*instanceTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					if (instancesDirect && settingsView.scene.showFaces) { DrawInstances(data, false); }
					DrawTriangles<false, false, false>(data->triangles6Split,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<false, false, false>(data->glTexturedTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					if (!selectionMode)// DrawTrianglesWithShadow will do nothing if lights have no shadow; //&& visSettings->openGL.shadow != 0)
					{
						DrawTrianglesWithShadow(viewID, data, *instanceTriangles);
					}
				}
				else {
					DrawTriangles<false, true, false>(data->glTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<false, true, false>(*instanceTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<false, true, false>(data->triangles6Split,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<false, true, false>(data->glTexturedTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
				}

				if (visSettings->openGL.advanced.enableLighting) { glDisable(GL_LIGHTING); }
			}


			//++++++++++++++++++++++++++++++++++++++++++++++
			//draw lines at end of rendering: lines shown nicely on top of faces with polygon offset
			//++++++++++++++++++++++++++++++++++++++++++++++

			//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
			//DRAW CIRCLES
			//draw a circle in xy-plane
			for (const GLCircleXY& item : data->glCirclesXY)
			{
				if (useClipping)
				{
					if (IsClipped(viewID, item.point)) { continue; }
				}
				if (selectionMode) { if (item.itemID != lastItemID) { glLoadName(item.itemID); lastItemID = item.itemID; } }

				glBegin(GL_LINE_STRIP); //list of single points to define lines
				if (!highlight)
				{
					SetGLColor(item.color);
				}
				else
				{
					if (item.itemID != highlightID) { glColor4fv(otherColor2.GetDataPointer()); }
					else { glColor4fv(highlightColor2.GetDataPointer()); }
				}

				const Float3& p = item.point;
				GLfloat r = item.radius;
				float nSeg = (float)item.numberOfSegments;
				if (nSeg == 0.f) { nSeg = (float)visSettings->general.circleTiling; }

				for (float i = 0; i <= 2.f*EXUstd::pi_f + 1e-5; i += 2.f*EXUstd::pi_f / nSeg)
				{
					glVertex3f(p[0] + r * sin(i), p[1] + r * cos(i), p[2]);
				}

				glEnd(); //GL_LINE_STRIP
			}


			//draw normals
			if (visSettings->openGL.drawFaceNormals)
			{
				float len = visSettings->openGL.drawNormalsLength;
				Float4 edgeColor = visSettings->openGL.advanced.faceNormalsColor;
				glColor4f(edgeColor[0] + 0.5f, edgeColor[1], edgeColor[2], edgeColor[3]);
				const ResizableArray<GLTriangle>* triangleLists[] = { &data->glTriangles, instanceTriangles, &data->triangles6Split };
				for (const ResizableArray<GLTriangle>* triangleList : triangleLists)
				for (const GLTriangle& trig : *triangleList)
				{
					if (useClipping)
					{
						if (IsClipped(viewID, trig.points[0]) && IsClipped(viewID, trig.points[1]) && IsClipped(viewID, trig.points[2])) { continue; }
					}
					if (selectionMode) { if (trig.itemID != lastItemID) { glLoadName(trig.itemID); lastItemID = trig.itemID; } }
					Float3 midPoint = { 0,0,0 };
					for (Index i = 0; i < 3; i++)
					{
						midPoint += trig.points[i];
					}
					midPoint *= 1.f / 3.f;
					glBegin(GL_LINES);
					const Float3& p = midPoint;
					glVertex3f(p[0], p[1], p[2]);
					Float3 p1 = midPoint + len * EGeometry::ComputeTriangleNormalTemplate<float, std::array<Float3, 3>>(trig.points); //OLD: trig.normals[0];
					glVertex3f(p1[0], p1[1], p1[2]);
					glEnd();
				}
			}

			if (visSettings->openGL.drawVertexNormals)
			{
				float len = visSettings->openGL.drawNormalsLength;
				Float4 edgeColor = visSettings->openGL.advanced.vertexNormalsColor;
				glColor4f(edgeColor[0], edgeColor[1], edgeColor[2]+0.5f, edgeColor[3]);
				const ResizableArray<GLTriangle>* triangleLists[] = { &data->glTriangles, instanceTriangles, &data->triangles6Split };
				for (const ResizableArray<GLTriangle>* triangleList : triangleLists)
				for (const GLTriangle& trig : *triangleList)
				{
					if (selectionMode) { if (trig.itemID != lastItemID) { glLoadName(trig.itemID); lastItemID = trig.itemID; } }
					for (Index i = 0; i < 3; i++)
					{
						glBegin(GL_LINES);
						const Float3& p = trig.points[i];
						glVertex3f(p[0], p[1], p[2]);

						Float3 p1 = trig.points[i] + len * trig.normals[i];
						glVertex3f(p1[0], p1[1], p1[2]);
						glEnd();
					}
				}
			}

			//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
			//DRAW LINES
			if (settingsView.scene.showLines)
			{
				if (!highlight)
				{
					for (const ResizableArray<GLLine>* lineList : { &data->glLines, &data->lines3Split }) //with the split quadratic lines (#2709)
					for (const GLLine& item : *lineList)
					{
						if (useClipping)
						{
							if (IsClipped(viewID, item.point1) && IsClipped(viewID, item.point2)) { continue; }
						}
						if (selectionMode) { if (item.itemID != lastItemID) { glLoadName(item.itemID); lastItemID = item.itemID; } }
						glBegin(GL_LINES);
						SetGLColor(item.color1);
						glVertex3f(item.point1[0], item.point1[1], item.point1[2]);
						SetGLColor(item.color2);
						glVertex3f(item.point2[0], item.point2[1], item.point2[2]);
						glEnd();
					}
				}
				else
				{
					for (const ResizableArray<GLLine>* lineList : { &data->glLines, &data->lines3Split })
					for (const GLLine& item : *lineList)
					{
						if (useClipping)
						{
							if (IsClipped(viewID, item.point1) || IsClipped(viewID, item.point2)) { continue; }
						}
						if (selectionMode) { if (item.itemID != lastItemID) { glLoadName(item.itemID); lastItemID = item.itemID; } }
						glBegin(GL_LINES);
						if (item.itemID != highlightID) { glColor4fv(otherColor2.GetDataPointer()); }
						else { glColor4fv(highlightColor2.GetDataPointer()); }
						glVertex3f(item.point1[0], item.point1[1], item.point1[2]);

						if (item.itemID != highlightID) { glColor4fv(otherColor2.GetDataPointer()); }
						else { glColor4fv(highlightColor2.GetDataPointer()); }
						glVertex3f(item.point2[0], item.point2[1], item.point2[2]);
						glEnd();
					}
				}
			}

			
			//DRAW TRIANGLES MESH
			if (settingsView.scene.showFaceEdges || settingsView.scene.showMeshEdges)
			{
				if (highlight)
				{
					DrawTriangles<true, false, true>(data->glTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<true, false, true>(*instanceTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<true, false, true>(data->glTexturedTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
				}
				else
				{
					DrawTriangles<false, false, true>(data->glTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					DrawTriangles<false, false, true>(*instanceTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
					if (instancesDirect && settingsView.scene.showFaceEdges) { DrawInstances(data, true); }
					DrawTriangles<false, false, true>(data->glTexturedTriangles,
						highlightColor, otherColor, selectionMode, lastItemID, highlightID, useClipping, viewID);
				}
				//the 6-node triangles: their curved edges, not the edges of their split (#2709)
				glBegin(GL_LINES);
				for (const ResizableArray<GLLine>* edgeList : { settingsView.scene.showFaceEdges ? &data->triangles6FaceEdges : nullptr,
					settingsView.scene.showMeshEdges ? &data->triangles6MeshEdges : nullptr })
				{
					if (edgeList == nullptr) { continue; }
					for (const GLLine& line : *edgeList)
					{
						Float4 edgeColor = (highlight && line.itemID == highlightID) ? highlightColor : visSettings->openGL.faceEdgesColor;
						glColor4fv(edgeColor.GetDataPointer());
						glVertex3fv(line.point1.GetDataPointer());
						glVertex3fv(line.point2.GetDataPointer());
					}
				}
				glEnd();
			}

            //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
            //DRAW TEXT finally to be in front of everything if no transparency is activated
            if (!settingsView.scene.facesTransparent)
            {
                if (visSettings->general.textAlwaysInFront)
                {
                    glDepthMask(GL_FALSE); //draw system information and coordinate system always in front
                }

                
                RenderGraphicsDataText(viewID, data, lastItemID, highlight, highlightID, highlightColor2, otherColor2, selectionMode);
                if (GetGLdepthMask())
                {
                    glDepthMask(GL_TRUE); //switch back to original state
                }
            }
            //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


		} //for (system ...)
		if (selectionMode)
		{
			glLoadName(EXUstd::InvalidIndex); //to have some name in
		}



	} //if graphicsDataList
}



void LegacyGLBackend::DrawSphere(const GLSphere& item, bool highlight, Index highlightID, const Float4& otherColor2, const Float4& highlightColor2, bool showFaces)
{
	Index resolution = EXUvis::SphereResolution(item, *visSettings);
	if (!showFaces || resolution < 1 || item.radius <= 0.f)
	{
		GLfloat d = visSettings->general.pointSize; //point drawing parameter --> put into settings!
		glBegin(GL_LINES);
		if (!highlight)
		{
			SetGLColor(item.color);
		}
		else
		{
			if (item.itemID != highlightID) { glColor4fv(otherColor2.GetDataPointer()); }
			else { glColor4fv(highlightColor2.GetDataPointer()); }
		}
		//plot point as 3D cross
		glVertex3f(item.point[0] + d, item.point[1], item.point[2]);
		glVertex3f(item.point[0] - d, item.point[1], item.point[2]);
		glVertex3f(item.point[0], item.point[1] + d, item.point[2]);
		glVertex3f(item.point[0], item.point[1] - d, item.point[2]);
		glVertex3f(item.point[0], item.point[1], item.point[2] + d);
		glVertex3f(item.point[0], item.point[1], item.point[2] - d);

		glEnd();
	}
	else
	{
		//use GLlists based spheres
		if (!highlight)
		{
			SetGLColor(item.color);
		}
		else
		{
			if (item.itemID != highlightID) { glColor4fv(otherColor2.GetDataPointer()); }
			else { glColor4fv(highlightColor2.GetDataPointer()); }
		}

		glPushMatrix();
		glTranslatef(item.point[0], item.point[1], item.point[2]);
		glScalef(item.radius, item.radius, item.radius);

		glCallList(spheresListBase + EXUstd::Minimum(resolution, maxSpheresLists - 1));
		glPopMatrix();
	}
}






//following concepts of https://github.com/joshb/shadowvolumes
//draw stenciled shadow volume; lightPos is the unit direction towards a directional light, whose volumes are extruded
//along it as the raytracer and the modern renderer cast its shadows (#4242)
void RenderTriangleShadowVolume(const GLTriangle& trig, const Float3& lightPos, bool directional, float maxDist, float shadow)
{
	const bool computeNormals = false;

	//check if triangle normal is looking in direction of light (otherwise no shadow is produced
	if (EXUmath::ComputeTriangleNormal(trig.points[0], trig.points[1], trig.points[2]) * (directional ? lightPos : lightPos - trig.points[0]) > 0)
	{
		if (computeNormals) { glNormal3fv(EXUmath::ComputeTriangleNormal(trig.points[0], trig.points[1], trig.points[2]).GetDataPointer()); }
		glBegin(GL_TRIANGLES);
		for (Index i = 0; i < 3; i++)
		{
			glVertex3fv(trig.points[i].GetDataPointer());
		}
		std::array< Float3, 3> farPoints;

		if (computeNormals) { glNormal3fv(EXUmath::ComputeTriangleNormal(trig.points[2], trig.points[1], trig.points[0]).GetDataPointer()); }
		for (Index i = 2; i >= 0; i--)
		{
			Float3 vecDist = directional ? -maxDist * lightPos : trig.points[i] - lightPos;
			float dist = vecDist.GetL2Norm(); //SumAbs()*0.577 would be cheaper and also on safe side
			if (dist != 0 && !directional)
			{
				vecDist *= maxDist / dist; //scale up to maximum distance in scene, will cover all objects
			}

			farPoints[i] = trig.points[i] + vecDist;
			glVertex3fv(farPoints[i].GetDataPointer());
		}
		glEnd();

		glBegin(GL_QUADS);
		for (Index i = 0; i < 3; i++)
		{
			Index iNext = (i + 1) % 3;
			if (computeNormals) { glNormal3fv(EXUmath::ComputeTriangleNormal(trig.points[i], farPoints[i], farPoints[iNext]).GetDataPointer()); }
			glVertex3fv(trig.points[i].GetDataPointer());
			glVertex3fv(farPoints[i].GetDataPointer());
			glVertex3fv(farPoints[iNext].GetDataPointer());
			glVertex3fv(trig.points[iNext].GetDataPointer());
		}
		glEnd();
	}

}

//draw full plane over screen, containing shadow mask
void DrawShadowPlane(float shadow)
{
	glPushMatrix();
	glLoadIdentity();
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glOrtho(0, 1, 1, 0, 0, 1);
	glDisable(GL_DEPTH_TEST);

	glColor4f(0.0f, 0.0f, 0.0f, shadow);
	glBegin(GL_QUADS);
	glVertex2i(0, 0);
	glVertex2i(0, 1);
	glVertex2i(1, 1);
	glVertex2i(1, 0);
	glEnd();

	glEnable(GL_DEPTH_TEST);
	glPopMatrix();
	glMatrixMode(GL_MODELVIEW);
	glPopMatrix();
}


#ifndef GL_DEPTH_CLAMP
#define GL_DEPTH_CLAMP 0x864F //OpenGL 3.2 / ARB_depth_clamp; not in every gl.h
#endif

//! the shadow geometry of the GLSpheres (#2879): per sphere a disc through its center, normal to the direction to the
//! light, with its radius - the volume it casts is a cylinder, the shadow of the sphere up to a small artefact at its
//! own back side; a few triangles instead of the many of a sphere
void SphereShadowTriangles(const ResizableArray<GLSphere>& spheres, const Float3& lightPos, bool directional,
	const VisualizationSettings& settings, ResizableArray<GLTriangle>& triangles)
{
	const Index nSegments = 16;
	triangles.SetNumberOfItems(0);
	GLTriangle trig;
	trig.itemID = -1;
	trig.isFiniteElement = false;
	for (const GLSphere& sphere : spheres)
	{
		if (sphere.radius <= 0.f || EXUvis::SphereResolution(sphere, settings) < 1) { continue; } //a point casts no shadow
		Float3 toLight = directional ? lightPos : lightPos - sphere.point;
		float distance = toLight.GetL2Norm();
		if (distance == 0.f) { continue; }
		toLight *= 1.f / distance;
		//two unit vectors normal to the light direction
		Float3 a = fabs(toLight[0]) < 0.9f ? Float3({ 1.f, 0.f, 0.f }) : Float3({ 0.f, 1.f, 0.f });
		Float3 u = a.CrossProduct(toLight);
		u *= 1.f / u.GetL2Norm();
		Float3 v = toLight.CrossProduct(u); //u, v, toLight right-handed: the triangles below face the light
		for (Index i = 0; i < nSegments; i++)
		{
			float phi0 = 2.f * EXUstd::pi_f * (float)i / (float)nSegments;
			float phi1 = 2.f * EXUstd::pi_f * (float)(i + 1) / (float)nSegments;
			trig.points[0] = sphere.point;
			trig.points[1] = sphere.point + sphere.radius * (cosf(phi0) * u + sinf(phi0) * v);
			trig.points[2] = sphere.point + sphere.radius * (cosf(phi1) * u + sinf(phi1) * v);
			triangles.Append(trig);
		}
	}
}

//! the shadows are stencil shadow volumes, counted with the z-fail method: correct only if no volume is clipped
//! by the near or far plane, which the camera-centric view (camera inside the scene, far plane close) does;
//! depth clamping keeps the clipped parts at the plane instead (#2308)
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F //OpenGL 1.2; not in every gl.h
#endif

Float4 LegacyGLBackend::DecodedColor(const Float4& color)
{
	return EXUvis::DecodeContourColor(color, *visSettings);
}

void LegacyGLBackend::SetGLColor(const Float4& color)
{
	if (!EXUvis::IsContourColor(color)) { glColor4fv(color.GetDataPointer()); return; }
	Float4 decoded = EXUvis::DecodeContourColor(color, *visSettings);
	glColor4fv(decoded.GetDataPointer());
}

void LegacyGLBackend::UpdateSceneTextures()
{
	textureStore.LockData();
	Index n = textureStore.NumberOfEntries();
	if ((Index)sceneTextures.size() < n) { sceneTextures.resize(n); }
	for (Index id = 0; id < n; id++)
	{
		const Texture& texture = textureStore.GetTexture(id);
		SceneTexture& sceneTexture = sceneTextures[id];
		if (sceneTexture.version == texture.version) { continue; }
		sceneTexture.version = texture.version;
		if (!texture.valid)
		{
			if (sceneTexture.name != 0) { glDeleteTextures(1, &sceneTexture.name); }
			sceneTexture.name = 0;
			continue;
		}
		if (sceneTexture.name == 0) { glGenTextures(1, &sceneTexture.name); }
		glBindTexture(GL_TEXTURE_2D, sceneTexture.name);
		GLint filter = texture.HasFlag(TextureFlags::Nearest) ? GL_NEAREST : GL_LINEAR;
		GLint wrap = texture.HasFlag(TextureFlags::Clamp) ? GL_CLAMP_TO_EDGE : GL_REPEAT;
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap);
		GLenum format = texture.channels == 1 ? GL_LUMINANCE : (texture.channels == 3 ? GL_RGB : GL_RGBA);
		glPixelStorei(GL_UNPACK_ALIGNMENT, 1); //rows of any width
		glTexImage2D(GL_TEXTURE_2D, 0, format, (GLsizei)texture.width, (GLsizei)texture.height, 0, format, GL_UNSIGNED_BYTE, texture.data.data());
		glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
		sceneTexture.replace = texture.HasFlag(TextureFlags::Replace);
		sceneTexture.mask = texture.interpretation == TextureInterpretation::RGBAMask;
	}
	textureStore.ClearLock();
	glBindTexture(GL_TEXTURE_2D, 0);
}

void LegacyGLBackend::DeleteSceneTextures()
{
	for (SceneTexture& sceneTexture : sceneTextures)
	{
		if (sceneTexture.name != 0) { glDeleteTextures(1, &sceneTexture.name); }
	}
	sceneTextures.clear(); //uploaded again by the next renderer
}

void LegacyGLBackend::BindSceneTexture(Index textureID, Index& boundTexture)
{
	if (textureID == boundTexture) { return; }
	bool exists = textureID >= 0 && textureID < (Index)sceneTextures.size() && sceneTextures[textureID].name != 0;
	if (!exists) //removed: the colors of the points
	{
		if (boundTexture >= 0) { UnbindSceneTexture(boundTexture); }
		boundTexture = -2; //no texture for this number
		return;
	}
	const SceneTexture& sceneTexture = sceneTextures[textureID];
	glEnable(GL_TEXTURE_2D);
	glBindTexture(GL_TEXTURE_2D, sceneTexture.name);
	glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, sceneTexture.replace ? GL_REPLACE : GL_MODULATE);
	if (sceneTexture.mask)
	{
		glEnable(GL_ALPHA_TEST);
		glAlphaFunc(GL_GREATER, 0.5f);
	}
	else { glDisable(GL_ALPHA_TEST); }
	boundTexture = textureID;
}

void LegacyGLBackend::UnbindSceneTexture(Index& boundTexture)
{
	if (boundTexture >= 0)
	{
		glBindTexture(GL_TEXTURE_2D, 0);
		glDisable(GL_TEXTURE_2D);
		glDisable(GL_ALPHA_TEST);
		glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
	}
	boundTexture = -1;
}

void LegacyGLBackend::DrawTrianglesWithShadow(Index viewID, GraphicsData* data, const ResizableArray<GLTriangle>& instanceTriangles)
{
	RenderState* state = renderViews.State(viewID);
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);

	float maxDist = state->maxSceneSize * 1.5f;

	float factOffset = 1.f * state->maxSceneSize;
	if (state->zoom != 0.f) { factOffset *= 1.f / state->zoom; }

	bool hasShadow = false;
	// =========== LOOP OVER LIGHTS ===========
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++)
	{
		const VSettingsLight& settingsLight = GetSettingsLight(lightID, *visSettings);

		float shadow = EXUstd::Clamp(settingsLight.shadow, 0.f, 1.f);
		if (!settingsLight.enable || shadow == 0) { continue; }
		hasShadow = true;

		glClear(GL_STENCIL_BUFFER_BIT);

		//render triangle shadow using stencils
		const Float4& lp = settingsLight.position;
		Float3 lightPos({ lp[0], lp[1], lp[2] });
		bool useLightDir = lp[3] == 0.f;
		if (useLightDir)
		{
			float lightPosNorm = lightPos.GetL2Norm();
			if (lightPosNorm == 0.f) { continue; } //a directional light without a direction casts no shadow
			lightPos *= 1.f / lightPosNorm; //the unit direction towards the light
		}
		if (settingsLight.useCameraFrame)
		{
			//because lights are added in modelView-coordinates, 
			// camera-fixed lights have to be transformed!
			Matrix3DF rotationMV;
			Float3 translationMV;
			state->GetRotationTranslationFWithMarker(rotationMV, translationMV,
				basicVisualizationSystemContainer, settingsView, false);
			lightPos = lightPos * rotationMV + (1.f-(float)useLightDir) * (translationMV * rotationMV); //light is rotated/translated back to camera view
		}

		//create shadow volumes:
		glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
		SetGLdepthMask(GL_FALSE);

		glEnable(GL_CULL_FACE);
		glEnable(GL_STENCIL_TEST);
		glEnable(GL_POLYGON_OFFSET_FILL);
		glEnable(GL_DEPTH_CLAMP); //(#2308)

		//the offset of the faces and the shadow offset, in units of the depth resolution, which is relative to the scene:
		//the same at every size of the scene (#4242)
		glPolygonOffset(visSettings->openGL.advanced.polygonOffset * factOffset,
			visSettings->openGL.advanced.polygonOffset * factOffset + 
			10.f * visSettings->openGL.advanced.shadowPolygonOffset);

		if (settingsView.scene.showFaces) { SphereShadowTriangles(data->glSpheres, lightPos, useLightDir, *visSettings, sphereShadowTriangles); }
		else { sphereShadowTriangles.SetNumberOfItems(0); }

		glCullFace(GL_FRONT);
		glStencilFunc(GL_ALWAYS, 0x0, 0xff);
		glStencilOp(GL_KEEP, GL_INCR_WRAP, GL_KEEP); //INCR_WRAP/DECR_WRAP works for > 255 triangles

		for (const GLTriangle& trig : sphereShadowTriangles) { RenderTriangleShadowVolume(trig, lightPos, useLightDir, maxDist, shadow); }
		if (settingsView.scene.showFaces) { for (const GLTriangle& trig : data->glTexturedTriangles) { RenderTriangleShadowVolume(trig, lightPos, useLightDir, maxDist, shadow); } }
		const ResizableArray<GLTriangle>* triangleLists[] = { &data->glTriangles, &instanceTriangles, &data->triangles6Split }; //with the split 6-node triangles (#2709) and the instances (#4179)
		for (const ResizableArray<GLTriangle>* triangleList : triangleLists)
		for (const GLTriangle& trig : *triangleList)
		{ //draw faces
			if ((settingsView.scene.showFaces && !trig.isFiniteElement)
				|| (settingsView.scene.showMeshFaces && trig.isFiniteElement))
			{
				RenderTriangleShadowVolume(trig, lightPos, useLightDir, maxDist, shadow);
			}
		}
		glCullFace(GL_BACK);
		glStencilFunc(GL_ALWAYS, 0x0, 0xff);
		glStencilOp(GL_KEEP, GL_DECR_WRAP, GL_KEEP);
		for (const GLTriangle& trig : sphereShadowTriangles) { RenderTriangleShadowVolume(trig, lightPos, useLightDir, maxDist, shadow); }
		if (settingsView.scene.showFaces) { for (const GLTriangle& trig : data->glTexturedTriangles) { RenderTriangleShadowVolume(trig, lightPos, useLightDir, maxDist, shadow); } }
		//the same lists as above
		for (const ResizableArray<GLTriangle>* triangleList : triangleLists)
		for (const GLTriangle& trig : *triangleList)
		{ //draw faces
			if ((settingsView.scene.showFaces && !trig.isFiniteElement)
				|| (settingsView.scene.showMeshFaces && trig.isFiniteElement))
			{
				RenderTriangleShadowVolume(trig, lightPos, useLightDir, maxDist, shadow);
			}
		}

		glDisable(GL_DEPTH_CLAMP);
		glDisable(GL_POLYGON_OFFSET_FILL);
		glDisable(GL_CULL_FACE);
		glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

		glStencilFunc(GL_NOTEQUAL, 0x0, 0xff);
		glStencilOp(GL_REPLACE, GL_REPLACE, GL_REPLACE);

		DrawShadowPlane(shadow);

		glDisable(GL_STENCIL_TEST);
	}

	if (hasShadow)
	{
		//set back values ...
		SetGLdepthMask(GL_TRUE);
		glPolygonOffset(visSettings->openGL.advanced.polygonOffset * factOffset,
			visSettings->openGL.advanced.polygonOffset * factOffset); //
		glEnable(GL_POLYGON_OFFSET_FILL);

		glEnable(GL_BLEND); //needed fo texts
	}
}

void LegacyGLBackend::SetGLLights(Index viewID)
{
	if (visSettings->openGL.advanced.shadeModelSmooth) { glShadeModel(GL_SMOOTH); }
	else { glShadeModel(GL_FLAT); }

	//+++++++++++++++++++++++++++++++++++
	//light; see https://www.glprogramming.com/red/chapter05.html#name4

	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();

	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++)
	{
		glLoadIdentity();
		int GL_LIGHT_used = 0;
		switch (lightID)
		{
		case 0: GL_LIGHT_used = GL_LIGHT0; break;
		case 1: GL_LIGHT_used = GL_LIGHT1; break;
		case 2: GL_LIGHT_used = GL_LIGHT2; break;
		case 3: GL_LIGHT_used = GL_LIGHT3; break;
		default: CHECKandTHROWstring("LegacyGLBackend::SetGLLights: illegal lightID");
		}
		const VSettingsLight& settingsLight = GetSettingsLight(lightID, *visSettings);

		//apply inverse model rotation to allow global lights
		if (!settingsLight.useCameraFrame) { SetModelRotationTranslation(viewID); } //needs to be applied to have light co-moving with modelview


		glEnable(GL_LIGHTING);

		//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//light sources:
		float ambientLightDeactivated[] = { 0.f, 0.f, 0.f, 1.0f }; //do not use 

		float d0 = settingsLight.diffuse;
		float s0 = settingsLight.specular;
		float diffuseLight0[] = { d0, d0, d0, 1.0f };
		float specularLight0[] = { s0, s0, s0, 1.0f };

		// Assign created components to GL_LIGHT_used
		glLightfv(GL_LIGHT_used, GL_AMBIENT, ambientLightDeactivated);
		glLightfv(GL_LIGHT_used, GL_DIFFUSE, diffuseLight0);
		glLightfv(GL_LIGHT_used, GL_SPECULAR, specularLight0);
		//transform light to camera frame:

		Float4 lightPos4F = settingsLight.position; //in cameraFrame, just do nothing!

		glLightfv(GL_LIGHT_used, GL_POSITION, lightPos4F.GetDataPointer());
		//attenuation = 1/(kc + kl*d + kq*(d*d))
		glLightf(GL_LIGHT_used, GL_CONSTANT_ATTENUATION, settingsLight.constantAttenuation);
		glLightf(GL_LIGHT_used, GL_LINEAR_ATTENUATION, settingsLight.linearAttenuation);
		glLightf(GL_LIGHT_used, GL_QUADRATIC_ATTENUATION, settingsLight.quadraticAttenuation);

		if (settingsLight.enable) { glEnable(GL_LIGHT_used); }
		else { glDisable(GL_LIGHT_used); }
	}
	glPopMatrix();

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//MATERIAL and Light model:
	glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, visSettings->openGL.materialShininess);
	glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, visSettings->openGL.materialSpecular.GetDataPointer());

	GLfloat ambient_diffuseMaterial[4] = { 0.6f, 0.6f, 0.6f, 1.0f };
	glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, ambient_diffuseMaterial); //just for safety for cases without glColor
	//openGL.materialAmbientAndDiffuse is not applied: each glColor overrides the ambient and diffuse material

	glEnable(GL_COLOR_MATERIAL); //otherwise colors only use GL_AMBIENT_AND_DIFFUSE material (=grey)

	glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, visSettings->openGL.advanced.lightModelTwoSide);
	glLightModelfv(GL_LIGHT_MODEL_AMBIENT, visSettings->openGL.lightModelAmbient.GetDataPointer());
	glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, visSettings->openGL.advanced.lightModelLocalViewer);

	//+++++++++++++++++++++++++++++++++++

	glDisable(GL_LIGHTING); //only enabled when drawing triangle faces

}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! initialize some GLlists, e.g., for spheres

void LegacyGLBackend::InitGLlists()
{
	spheresListBase = glGenLists(maxSpheresLists);
	float radius = 1.f;
	Index itemID = 0;
	GraphicsData graphicsData; //temporary
	for (guint loop = 0; loop < maxSpheresLists; loop++)
	{
		Index nTiles = Index(pow(2, loop));
		graphicsData.FlushData();
		EXUvis::DrawSphereTriangles(Vector3D(0.), radius, EXUvis::grey2, graphicsData, itemID, nTiles, true);

		glNewList(spheresListBase + loop, GL_COMPILE);

		for (const GLTriangle& trig : graphicsData.glTriangles)
		{ //draw faces
			glBegin(GL_TRIANGLES);
			for (Index i = 0; i < 3; i++)
			{
				glNormal3fv(trig.normals[i].GetDataPointer());
				glVertex3fv(trig.points[i].GetDataPointer());
			}
			glEnd();
		}

		glEndList();
	}

}

void LegacyGLBackend::DeleteGLlists()
{
	glDeleteLists(spheresListBase, maxSpheresLists);
	spheresListBase = 0;
	for (auto& entry : meshDisplayLists) { glDeleteLists(entry.second.faces, 2); }
	meshDisplayLists.clear();
}

const LegacyGLBackend::MeshDisplayLists& LegacyGLBackend::MeshListsOf(const GLInstance& instance)
{
	auto found = meshDisplayLists.find(instance.mesh->meshID);
	if (found != meshDisplayLists.end()) { return found->second; }

	//compiled as DrawTriangles draws the faces and the edges of plain triangles, in body coordinates
	MeshDisplayLists lists;
	lists.mesh = instance.mesh;
	lists.faces = glGenLists(2);
	lists.edges = lists.faces + 1;
	glNewList(lists.faces, GL_COMPILE);
	glBegin(GL_TRIANGLES);
	for (const GLTriangle& trig : instance.mesh->glTriangles)
	{
		for (Index i = 0; i < 3; i++)
		{
			if (!instance.mesh->uniformColor) { SetGLColor(trig.colors[i]); } //a unit mesh: the color of the instance, set by DrawInstances
			glNormal3fv(trig.normals[i].GetDataPointer());
			glVertex3fv(trig.points[i].GetDataPointer());
		}
	}
	glEnd();
	glEndList();
	glNewList(lists.edges, GL_COMPILE); //the color is set by the caller
	glBegin(GL_TRIANGLES);
	for (const GLTriangle& trig : instance.mesh->glTriangles)
	{
		for (Index i = 0; i < 3; i++)
		{
			glEdgeFlag((trig.hiddenEdges & (1 << i)) ? GL_FALSE : GL_TRUE); //the edge from point i
			glVertex3fv(trig.points[i].GetDataPointer());
		}
	}
	glEnd();
	glEndList();
	return meshDisplayLists[instance.mesh->meshID] = lists;
}

void LegacyGLBackend::PurgeMeshDisplayLists()
{
	for (auto it = meshDisplayLists.begin(); it != meshDisplayLists.end(); )
	{
		if (it->second.mesh.expired()) { glDeleteLists(it->second.faces, 2); it = meshDisplayLists.erase(it); }
		else { ++it; }
	}
}

bool LegacyGLBackend::AnyLightHasShadow()
{
	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++)
	{
		const VSettingsLight& settingsLight = GetSettingsLight(lightID, *visSettings);
		if (settingsLight.enable && settingsLight.shadow > 0.f) { return true; }
	}
	return false;
}

void LegacyGLBackend::DrawInstances(const GraphicsData* data, bool edges)
{
	if (edges)
	{
		glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
		glColor4fv(visSettings->openGL.faceEdgesColor.GetDataPointer());
	}
	for (const GLInstance& instance : data->glInstances)
	{
		const MeshDisplayLists& lists = MeshListsOf(instance);
		glPushMatrix();
		if (instance.applyRotation)
		{
			const Matrix3DF& R = instance.rotation;
			const Float3& p = instance.position;
			GLfloat m[16] = { R(0,0), R(1,0), R(2,0), 0.f,  R(0,1), R(1,1), R(2,1), 0.f,  R(0,2), R(1,2), R(2,2), 0.f,  p[0], p[1], p[2], 1.f }; //column-major
			glMultMatrixf(m);
		}
		else
		{
			glTranslatef(instance.position[0], instance.position[1], instance.position[2]);
		}
		if (instance.applyScale) { glScalef(instance.scale[0], instance.scale[1], instance.scale[2]); } //GL_NORMALIZE is on: the normals follow
		if (instance.applyColor && !edges) { SetGLColor(instance.color); }
		glCallList(edges ? lists.edges : lists.faces);
		glPopMatrix();
	}
	if (edges)
	{
		glEdgeFlag(GL_TRUE);
		glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
	}
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++                         FONTS                              +++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! initialize bitmap for bitmap font (loaded from characterBitmap.h; switch between pure bitmap or textured based (faster!) fonts
void LegacyGLBackend::InitFontBitmap(guint fontSize)
{
	//create textures for fonts
	CreateFontTextures();

	CreateTexturedQuadsLists(bitmapFontListBase, &textureNumberRGBbitmap[0],
		bitmapFont.nCharacters, bitmapFont.characterByteWidth * 8,
		bitmapFont.characterWidth, bitmapFont.characterHeight);

}

//! draw a 0-terminated text string with fontSize, including monitor scaling factor, from the bitmap font
void LegacyGLBackend::DrawString(Index viewID, const char* text, float fontSizeScaled, const Float3& p, const Float3& offset, 
	Float4 color, bool transparent)
{
	RenderState* state = renderViews.State(viewID);

	float scale = 2.f*fontSizeScaled*state->zoom / ((float)state->currentWindowSize[1] * (float)bitmapFont.fontSize);
	//offset is given relative to character width, height and scene max size
	Float3 offsetScaled({ scale * bitmapFont.characterWidth * offset[0], 
		scale * bitmapFont.characterHeight * offset[1],
		state->maxSceneSize * offset[2] });

	if (!transparent)
	{
		float avColor = (3.f)*(color[0] + color[1] + color[2]);
		if (avColor < 0.5) //very dark colors are not visible
		{
			color[0] = EXUstd::Minimum(1.f, color[0] + 1.f - avColor);
			color[1] = EXUstd::Minimum(1.f, color[1] + 1.f - avColor);
			color[2] = EXUstd::Minimum(1.f, color[2] + 1.f - avColor);
		}
	}
	DrawStringWithTextures(text, scale, p + offsetScaled, color, bitmapFont,
		charBuffer, bitmapFontListBase, transparent);
}

//! now draw a string with internal (close to) unicode string, with length stringLen
void LegacyGLBackend::DrawStringWithGLlistTextures(const Float3& p, float fontSizeScaled, GLuint listBase,
	GLubyte *string, guint stringLen, GLuint listOffset)
{
	glPushMatrix();
	glTranslatef(p[0], p[1], p[2]);
	glScalef(fontSizeScaled, fontSizeScaled, fontSizeScaled);

	glListBase(listBase - listOffset); //assign base of string list, 32 MUST be smallest value
	glCallLists(stringLen, GL_UNSIGNED_BYTE, string);
	glPopMatrix();
}


void LegacyGLBackend::DrawStringWithTextures(const char* text, float fontSizeScaled, const Float3& p, const Float4& color,
	BitmapFont& font, ResizableArray<GLubyte>& charBuffer, GLuint listBase, bool transparent)
{
	GLsizei h = font.characterHeight;
	float vOff = 0; //offset for multiple lines

	//Draws the bitmap specified by bitmap, which is a pointer to the bitmap image.
	//The origin of the bitmap is placed at the current raster position.If the current raster position is invalid, nothing is drawn, and the raster position remains invalid.
	//The width and height arguments indicate the width and height, in pixels, of the bitmap.
	//The width need not be a multiple of 8, although the data is stored in unsigned characters of 8 bits each. 
	//(In the F example, it wouldn't matter if there were garbage bits in the data beyond the tenth bit; since glBitmap() was called with a width of 10, only 10 bits of the row are rendered.) 
	//Use xorig and yorig to define the origin of the bitmap (positive values move the origin up and to the right of the raster position; 
	//negative values move it down and to the left); 

	guint columnNumber = 0;

	guint updatedIndex = 0;
	gchar cUnicode = font.GetUnicodeCharacterFromUTF8(text, updatedIndex);
	charBuffer.SetNumberOfItems(0);

	glEnable(GL_TEXTURE_2D); //must be disabled if no textures drawn!
	glColor4f(color[0], color[1], color[2], color[3]); //on texture, this color will influence the appearance (similar to lighting)
	
    if (!transparent && NUMBER_OF_TEXTUREFONT_LISTS == 2)
    {
        listBase += font.nCharacters; //switch to second list
    }

	while (cUnicode != 0)
	{
		//use UTF-8 encoding: https://de.wikipedia.org/wiki/UTF-8
		//accept unicode characters: https://www.utf8-chartable.de/unicode-utf8-table.pl?unicodeinhtml=dec&htmlent=1
		if (cUnicode != (guint)'\n')
		{
			if (cUnicode >= font.characterOffset && cUnicode < font.nCharacters + font.characterOffset) //do not print control characters ...
			{
				charBuffer[columnNumber] = cUnicode;
			}
			else
			{
                charBuffer[columnNumber] = font.characterOffset; // 32; //should not happen!
			}
			columnNumber++;
		}
		else
		{
			DrawStringWithGLlistTextures(p + Float3({0,vOff,0}), fontSizeScaled, listBase, charBuffer.GetDataPointer(), 
                charBuffer.NumberOfItems(), font.characterOffset);
			charBuffer.SetNumberOfItems(0);
			vOff -= (float)h*fontSizeScaled;
			columnNumber = 0;
		}
		cUnicode = font.GetUnicodeCharacterFromUTF8(text, updatedIndex);
	}
	if (charBuffer.NumberOfItems())
	{
		DrawStringWithGLlistTextures(p + Float3({ 0,vOff,0 }), fontSizeScaled, listBase, charBuffer.GetDataPointer(), 
            charBuffer.NumberOfItems(), font.characterOffset);
	}
	glDisable(GL_TEXTURE_2D); //must be disabled if no textures drawn!

}

//! create glLists for texture with textureNumber
void LegacyGLBackend::CreateTexturedQuadsLists(GLuint& listBase, GLuint* textureNumber,
	guint nCharacters, guint wCharacter8, guint wCharacter, guint hCharacter, bool itemTags)
{
	listBase = glGenLists(nCharacters*NUMBER_OF_TEXTUREFONT_LISTS);

	GLfloat wFact = (float)wCharacter / (float)wCharacter8 - 0.001f; //0.001 needed to remove artifacts (interpolation?)

	for (guint loop = 0; loop < nCharacters*NUMBER_OF_TEXTUREFONT_LISTS; loop++)
	{
		glNewList(listBase + loop, GL_COMPILE);
		glBindTexture(GL_TEXTURE_2D, textureNumber[loop]);
        //no color here: it is added when the text is drawn, allowing for colored texts
        glBegin(GL_QUADS);
        glTexCoord2f(0.001f, 0); //0.001 needed to remove artifacts (interpolation?)
		glVertex2i(0, 0);
		glTexCoord2f(wFact, 0);
		glVertex2i(wCharacter, 0);
		glTexCoord2f(wFact, 1);
		glVertex2i(wCharacter, hCharacter);
		glTexCoord2f(0.001f, 1); //0.001 needed to remove artifacts (interpolation?)
		glVertex2i(0, hCharacter);
		glEnd();
		glTranslated(wCharacter, 0, 0); //this causes that every additional character is drawn to the right of the last when drawing a list of characters one!
		glBindTexture(GL_TEXTURE_2D, 0);
		glEndList();
	}
}

//! create glTexImage2D objects for font characters, stored in textureNumberRGBbitmap
void LegacyGLBackend::InitializeWithoutContext()
{
	bitmapFont = BitmapFont(charBitmap64::fontSize, charBitmap64::nCharacters, charBitmap64::characterOffset,
		charBitmap64::characterWidth, charBitmap64::characterHeight,
		charBitmap64::characterByteWidth, charBitmap64::characterBytes,
		charBitmap64::OpenGLtextBitmap);

	IconBar::AddIconTextures(); //the icons of the icon bar, uploaded with the other textures (#3026)
}

void LegacyGLBackend::PresentImage(Index viewID, const ResizableArray<unsigned char>& pixelsRGBA, Index imageWidth, Index imageHeight, int windowWidth, int windowHeight)
{
	renderViews.View(viewID).PresentImage(pixelsRGBA, imageWidth, imageHeight, windowWidth, windowHeight);
}

void LegacyGLBackend::CreateFontTextures()
{
	InitializeWithoutContext();

	//create texture bitmapFont (could also be loaded from file)
	glGenTextures(bitmapFont.nCharacters*NUMBER_OF_TEXTUREFONT_LISTS, &textureNumberRGBbitmap[0]);   //create one texture

    for (Index j = 0; j < NUMBER_OF_TEXTUREFONT_LISTS; j++)
    {
        for (GLuint iChar = 0; iChar < bitmapFont.nCharacters; iChar++)
        {
            GLubyte* textureRGB = bitmapFont.GetRGBAFontCharacter(iChar, (bool)(1-j));

            glBindTexture(GL_TEXTURE_2D, textureNumberRGBbitmap[iChar+ bitmapFont.nCharacters*j]);
            /* actually generate the texture */
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); //linear filter give nicer results than GL_NEAREST
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexImage2D(GL_TEXTURE_2D, 0, 4, bitmapFont.characterByteWidth * 8, //bitmapFont.characterWidth,
                bitmapFont.characterHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, textureRGB);
            delete[] textureRGB; //not needed lateron
        }
    }
}




void LegacyGLBackend::DrawOverlay(int width, int height, const OverlayGraphics& overlay, bool smoothLines)
{
	if (overlay.items.empty() || width <= 0 || height <= 0) { return; }
	glPushAttrib(GL_ENABLE_BIT | GL_TEXTURE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_LINE_BIT);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_LIGHTING);
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glOrtho(0.0, width, 0.0, height, -1.0, 1.0); //y up, as the primitives; the font draws upward from its point
	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();
	glDisable(GL_TEXTURE_2D);
	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
	if (smoothLines) { glEnable(GL_LINE_SMOOTH); }

	bool inLines = false; //consecutive lines of one width in one glBegin
	float currentWidth = -1.f;
	for (const OverlayItem& item : overlay.items)
	{
		const Float4& c = item.color;
		if (item.type == OverlayItemType::Line)
		{
			if (!inLines || item.width != currentWidth)
			{
				if (inLines) { glEnd(); }
				currentWidth = item.width;
				glLineWidth(currentWidth);
				glBegin(GL_LINES);
				inLines = true;
			}
			glColor4f(c[0], c[1], c[2], c[3]);
			glVertex2f(item.p0[0], item.p0[1]); glVertex2f(item.p1[0], item.p1[1]);
			continue;
		}
		if (inLines) { glEnd(); inLines = false; }
		if (item.type == OverlayItemType::Rectangle)
		{
			glColor4f(c[0], c[1], c[2], c[3]);
			glBegin(GL_QUADS);
			glVertex2f(item.p0[0], item.p0[1]); glVertex2f(item.p1[0], item.p0[1]); glVertex2f(item.p1[0], item.p1[1]); glVertex2f(item.p0[0], item.p1[1]);
			glEnd();
		}
		else if (item.type == OverlayItemType::Image) //of the TextureStore, with its bottom row at p0
		{
			Index id = item.textureID;
			if (id < 0 || id >= (Index)sceneTextures.size() || sceneTextures[id].name == 0) { continue; }
			glEnable(GL_TEXTURE_2D);
			glBindTexture(GL_TEXTURE_2D, sceneTextures[id].name);
			glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
			glColor4f(c[0], c[1], c[2], c[3]);
			glBegin(GL_QUADS);
			glTexCoord2f(0.f, 0.f); glVertex2f(item.p0[0], item.p0[1]);
			glTexCoord2f(1.f, 0.f); glVertex2f(item.p1[0], item.p0[1]);
			glTexCoord2f(1.f, 1.f); glVertex2f(item.p1[0], item.p1[1]);
			glTexCoord2f(0.f, 1.f); glVertex2f(item.p0[0], item.p1[1]);
			glEnd();
			glBindTexture(GL_TEXTURE_2D, 0);
			glDisable(GL_TEXTURE_2D);
		}
		else //a text from the bottom left of its first character, the font draws upward from its point
		{
			glPushMatrix();
			glTranslatef(item.p0[0], item.p0[1], 0.f);
			if (item.vertical) { glRotatef(90.f, 0.f, 0.f, 1.f); }
			DrawStringWithTextures(item.text.c_str(), item.width / (float)bitmapFont.fontSize, Float3({ 0.f, 0.f, 0.f }), c, bitmapFont, charBuffer, bitmapFontListBase, true);
			glPopMatrix();
		}
	}
	if (inLines) { glEnd(); }

	glMatrixMode(GL_MODELVIEW);
	glPopMatrix();
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();
	glPopAttrib();
}


void LegacyGLBackend::DeleteFonts()
{
	glDeleteTextures(bitmapFont.nCharacters*NUMBER_OF_TEXTUREFONT_LISTS, &textureNumberRGBbitmap[0]);
	glDeleteLists(bitmapFontListBase, bitmapFont.nCharacters*NUMBER_OF_TEXTUREFONT_LISTS);
}

#endif //USE_GLFW_GRAPHICS
