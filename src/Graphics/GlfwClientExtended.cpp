/** ***********************************************************************************************
* @brief        Implementation of extended functions for GlfwClient (bitmap, texture, ...)
*
* @author       Gerstmayr Johannes
* @date         2020-12-29 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"
#include "Utilities/AdvancedStuff.h"

#include "Utilities/SlimArray.h"
//#include <string>
#include "Utilities/SlimArray.h"

//the following is used for Sphere generation, could be replaced!
#include "Linalg/RigidBodyMath.h"
#include "Graphics/VisualizationSystemContainer.h"
#include "Graphics/VisualizationPrimitives.h"

#ifdef USE_GLFW_GRAPHICS

#include <ostream>
//#include <stdlib.h> //only works in MSVC for initialization with std::vector
#include <array>
#include <vector>
 
//different gllists for nodes/etc
//clean up texture extensions

////#define GLFW_INCLUDE_ES3 //open gl ES version
//#define GLFW_INCLUDE_GLEXT
//#include <GLFW/glfw3.h>

////#define MULTISAMPLING_TEXTURE //not needed, as this is done already with linear filter; however, RGB-sub-pixel rasterization would improve, but not available for lower OpenGL versions;
//#ifdef MULTISAMPLING_TEXTURE
////for multisampling: (only supported in OpenGL 3.2 onwards, which does not work in Windows out of the box ...)
//#define myGlTexImage2D glTexImage2DMultisample 
//#define MY_GL_TEXTURE_2D GL_TEXTURE_2D_MULTISAMPLE
//#else
////without multisampling:
//#define myGlTexImage2D glTexImage2D
//#define MY_GL_TEXTURE_2D GL_TEXTURE_2D
//#endif

#define MY_GL_TEXTURE_2D GL_TEXTURE_2D
#include "Graphics/GlfwClient.h"
#include "Graphics/characterBitmap.h"
#include "Graphics/IconBar.h"
#include "Graphics/ScopePlot.h"
#include "Graphics/TextureStore.h"


//for GetItemInformation, MainSystem*
#include "Main/MainSystemData.h"
#include "Main/MainSystem.h"
//#include "Pymodules/PybindUtilities.h"
#include <pybind11/stl.h>
#include <pybind11/stl_bind.h>
#include <pybind11/operators.h>
#include <pybind11/numpy.h>       //interface to numpy
#include <pybind11/buffer_info.h> //passing reference to matrix to numpy
#include <pybind11/embed.h>       //scoped interpreter
//does not work globally: #include <pybind11/iostream.h> //used to redirect cout:  py::scoped_ostream_redirect output;
#include <pybind11/cast.h> //for arguments

//extern py::dict PyGetInternalSelectionDict();
//extern void PySetInternalSelectionDict(py::dict dict);
extern void PyWriteToSysDictionary(const STDstring& key, py::object item);


//! write dictionary for selected item; return true if success; MAY ONLY BE CALLED FROM PYTHON THREAD!!!
bool GlfwRenderer::PySetRendererSelectionDict(Index itemID)
{
	Index itemIndex;
	ItemType itemType;
	Index mbsNumber;
	ItemID2IndexType(itemID, itemIndex, itemType, mbsNumber);
	if (mbsNumber >= basicVisualizationSystemContainer->NumberOFMainSystemsBacklink()) { return false; }
	MainSystem* mainSystem = basicVisualizationSystemContainer->GetMainSystemBacklink(mbsNumber);
	py::dict itemDict;
	switch (itemType)
	{
	case ItemType::_None:
		return false; break;
	case ItemType::Node:
		if (itemIndex < mainSystem->mainSystemData.GetMainNodes().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainNodes().GetItem(itemIndex)->GetDictionary();
			//itemTypeName = "Node" + py::cast<STDstring>(itemDict["nodeType"]);
			//itemName = py::cast<STDstring>(itemDict["name"]);
		}
		else { return false; }
		break;
	case ItemType::Object:
		if (itemIndex < mainSystem->mainSystemData.GetMainObjects().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainObjects().GetItem(itemIndex)->GetDictionary(visSettings->interactive.advanced.selectionRightMouseGraphicsData);
			//itemTypeName = "Object" + py::cast<STDstring>(itemDict["objectType"]);
			//itemName = py::cast<STDstring>(itemDict["name"]);
		}
		else { return false; }
		break;
	case ItemType::Marker:
		if (itemIndex < mainSystem->mainSystemData.GetMainMarkers().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainMarkers().GetItem(itemIndex)->GetDictionary();
			//itemTypeName = "Marker" + py::cast<STDstring>(itemDict["markerType"]);
			//itemName = py::cast<STDstring>(itemDict["name"]);
		}
		else { return false; }
		break;
	case ItemType::Load:
		if (itemIndex < mainSystem->mainSystemData.GetMainLoads().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainLoads().GetItem(itemIndex)->GetDictionary();
			//itemTypeName = "Load" + py::cast<STDstring>(itemDict["loadType"]);
			//itemName = py::cast<STDstring>(itemDict["name"]);
		}
		else { return false; }
		break;
	case ItemType::Sensor:
		if (itemIndex < mainSystem->mainSystemData.GetMainSensors().NumberOfItems()) {
			itemDict = mainSystem->mainSystemData.GetMainSensors().GetItem(itemIndex)->GetDictionary();
			//itemTypeName = "Sensor" + py::cast<STDstring>(itemDict["sensorType"]);
			//itemName = py::cast<STDstring>(itemDict["name"]);
		}
		else { return false; }
		break;
	default:
		return false;
		break;
	}
	PyWriteToSysDictionary("currentRendererSelectionDict", itemDict);
	return true;
}

//! retrieve basic item information from MainSystemBacklink; return true if success; thread safe (no Python calls)
bool GlfwRenderer::GetItemInformation(Index itemID, STDstring& itemTypeName, STDstring& itemName)//, STDstring& itemInfo)
{
	Index itemIndex;
	ItemType itemType;
	Index mbsNumber;
	ItemID2IndexType(itemID, itemIndex, itemType, mbsNumber);
	if (mbsNumber >= basicVisualizationSystemContainer->NumberOFMainSystemsBacklink()) { return false; }
	MainSystem* mainSystem = basicVisualizationSystemContainer->GetMainSystemBacklink(mbsNumber);
	switch (itemType)
	{
	case ItemType::_None:
		return false; break;
	case ItemType::Node:
		if (itemIndex < mainSystem->mainSystemData.GetMainNodes().NumberOfItems()) {
			itemTypeName = STDstring("Node") + mainSystem->mainSystemData.GetMainNodes().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainNodes().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Object:
		if (itemIndex < mainSystem->mainSystemData.GetMainObjects().NumberOfItems()) {
			itemTypeName = STDstring("Object") + mainSystem->mainSystemData.GetMainObjects().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainObjects().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Marker:
		if (itemIndex < mainSystem->mainSystemData.GetMainMarkers().NumberOfItems()) {
			itemTypeName = STDstring("Marker") + mainSystem->mainSystemData.GetMainMarkers().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainMarkers().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Load:
		if (itemIndex < mainSystem->mainSystemData.GetMainLoads().NumberOfItems()) {
			itemTypeName = STDstring("Load") + mainSystem->mainSystemData.GetMainLoads().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainLoads().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	case ItemType::Sensor:
		if (itemIndex < mainSystem->mainSystemData.GetMainSensors().NumberOfItems()) {
			itemTypeName = STDstring("Sensor") + mainSystem->mainSystemData.GetMainSensors().GetItem(itemIndex)->GetTypeName();
			itemName = mainSystem->mainSystemData.GetMainSensors().GetItem(itemIndex)->GetName();
			return true;
		}
		break;
	default:
		break;
	}
	return false; //nothing found, succuess=false
}

void GlfwRenderer::SetGLLights(Index viewID)
{
	if (visSettings->openGL.advanced.shadeModelSmooth) { glShadeModel(GL_SMOOTH); }
	else { glShadeModel(GL_FLAT); }

	//+++++++++++++++++++++++++++++++++++
	//light; see https://www.glprogramming.com/red/chapter05.html#name4

	//glDisable(GL_LIGHTING); //changed 2020-12-05
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	//glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_DST_COLOR); //GL_ONE_MINUS_DST_COLOR, GL_SRC_COLOR, GL_ONE_MINUS_SRC_COLOR, GL_SRC_ALPHA

	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();

	for (Index lightID = 0; lightID < MAX_LIGHTS_GLFW; lightID++)
	{
		glLoadIdentity();
		//changed 2020-12-05; not needed any more, because SetGLLights moved to different place
		int GL_LIGHT_used = 0;
		switch (lightID)
		{
		case 0: GL_LIGHT_used = GL_LIGHT0; break;
		case 1: GL_LIGHT_used = GL_LIGHT1; break;
		case 2: GL_LIGHT_used = GL_LIGHT2; break;
		case 3: GL_LIGHT_used = GL_LIGHT3; break;
		default: CHECKandTHROWstring("GlfwRenderer::SetGLLights: illegal lightID");
		}
		const VSettingsLight& settingsLight = GetSettingsLight(lightID, *visSettings);

		//apply inverse model rotation to allow global lights
		if (!settingsLight.useCameraFrame) { SetModelRotationTranslation(viewID); } //needs to be applied to have light co-moving with modelview


		glEnable(GL_LIGHTING);

		//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
		//light sources:
		float ambientLightDeactivated[] = { 0.f, 0.f, 0.f, 1.0f }; //do not use 

		//float a0 = visSettings->openGL.light0ambient; //disabled; use global ambient light for all lights: openGL.lightModelAmbient
		float d0 = settingsLight.diffuse;
		float s0 = settingsLight.specular;
		//float ambientLight0[] = { a0, a0, a0, 1.0f };
		float diffuseLight0[] = { d0, d0, d0, 1.0f };
		float specularLight0[] = { s0, s0, s0, 1.0f };

		// Assign created components to GL_LIGHT_used
		//glLightfv(GL_LIGHT_used, GL_AMBIENT, ambientLight0);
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

		////float a1 = visSettings->openGL.light1ambient; //disabled; use global ambient light: openGL.lightModelAmbient
		////float ambientLight1[] = { a1, a1, a1, 1.0f };
		//float d1 = visSettings->openGL.light1diffuse;
		//float s1 = visSettings->openGL.light1specular;
		//float diffuseLight1[] = { d1, d1, d1, 1.0f };
		//float specularLight1[] = { s1, s1, s1, 1.0f };

		//// Assign created components to GL_LIGHT1
		//glLightfv(GL_LIGHT1, GL_AMBIENT, ambientLightDeactivated);
		//glLightfv(GL_LIGHT1, GL_DIFFUSE, diffuseLight1);
		//glLightfv(GL_LIGHT1, GL_SPECULAR, specularLight1);
		//glLightfv(GL_LIGHT1, GL_POSITION, visSettings->openGL.light1position.GetDataPointer());

		//glLightf(GL_LIGHT1, GL_CONSTANT_ATTENUATION, visSettings->openGL.light1constantAttenuation);
		//glLightf(GL_LIGHT1, GL_LINEAR_ATTENUATION, visSettings->openGL.light1linearAttenuation);
		//glLightf(GL_LIGHT1, GL_QUADRATIC_ATTENUATION, visSettings->openGL.light1quadraticAttenuation);

		//if (visSettings->openGL.enableLight1) { glEnable(GL_LIGHT1); }
		//else { glDisable(GL_LIGHT1); }

	}
	glPopMatrix();

	//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
	//MATERIAL and Light model:
	glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, visSettings->openGL.materialShininess);
	glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, visSettings->openGL.materialSpecular.GetDataPointer());

	GLfloat ambient_diffuseMaterial[4] = { 0.6f, 0.6f, 0.6f, 1.0f };
	glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, ambient_diffuseMaterial); //just for safety for cases without glColor
	//not needed: each glColor command overrides the ambientAndDiffuse value; glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, visSettings->openGL.materialAmbientAndDiffuse.GetDataPointer());

	glEnable(GL_COLOR_MATERIAL); //otherwise colors only use GL_AMBIENT_AND_DIFFUSE material (=grey)

	glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, visSettings->openGL.advanced.lightModelTwoSide);
	//glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, true);
	glLightModelfv(GL_LIGHT_MODEL_AMBIENT, visSettings->openGL.lightModelAmbient.GetDataPointer());
	glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, visSettings->openGL.advanced.lightModelLocalViewer);

	//obtain max. number of lights in your OpenGL version:
	//int v[10];
	//glGetIntegerv(GL_MAX_LIGHTS, v);
	//std::cout << "GL_MAX_LIGHTS=" << v[0] << "\n"; //==> gives 8 on OpenGL 1.1
	//+++++++++++++++++++++++++++++++++++
	//glPopMatrix();

	glDisable(GL_LIGHTING); //only enabled when drawing triangle faces

}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! initialize some GLlists, e.g., for spheres

void GlfwRenderer::InitGLlists()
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

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++                         FONTS                              +++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//! initialize bitmap for bitmap font (loaded from characterBitmap.h; switch between pure bitmap or textured based (faster!) fonts
void GlfwRenderer::InitFontBitmap(guint fontSize)
//, guint fontSizeSmall,	guint fontSizeLarge, guint fontSizeHuge)
{
	//create textures for fonts
	CreateFontTextures();

	CreateTexturedQuadsLists(bitmapFontListBase, &textureNumberRGBbitmap[0],
		bitmapFont.nCharacters, bitmapFont.characterByteWidth * 8,
		bitmapFont.characterWidth, bitmapFont.characterHeight);

}

//! draw a 0-terminated text string with fontSize, including monitor scaling factor; (for line-characters: size=1: height=1; width=0.5 for one character; distance = 0.25)
void GlfwRenderer::DrawString(Index viewID, const char* text, float fontSizeScaled, const Float3& p, const Float3& offset, 
	Float4 color, bool transparent)
{
	RenderState* state = renderViews.State(viewID);

	if (visSettings->general.useBitmapText)
	{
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
	else //old mode with lines used for text
	{
		float scale = 2.f*fontSizeScaled*state->zoom / ((float)state->currentWindowSize[1]);
		Float3 offsetScaled({ 0.7f * scale * offset[0], 1.4f * scale * offset[1], state->maxSceneSize * offset[2] });

		glLineWidth(visSettings->openGL.advanced.textLineWidth);
		if (visSettings->openGL.advanced.textLineSmooth) { glEnable(GL_LINE_SMOOTH); }
		OpenGLText::DrawString(text, scale, p + offsetScaled, color);
		if (visSettings->openGL.advanced.textLineSmooth) { glDisable(GL_LINE_SMOOTH); }
	}
}

//! now draw a string with internal (close to) unicode string, with length stringLen
void GlfwRenderer::DrawStringWithGLlistTextures(const Float3& p, float fontSizeScaled, GLuint listBase,
	GLubyte *string, guint stringLen, GLuint listOffset)
{
	glPushMatrix();
	glTranslatef(p[0], p[1], p[2]);
	glScalef(fontSizeScaled, fontSizeScaled, fontSizeScaled);

	glListBase(listBase - listOffset); //assign base of string list, 32 MUST be smallest value
	glCallLists(stringLen, GL_UNSIGNED_BYTE, string);
	glPopMatrix();
}


void GlfwRenderer::DrawStringWithTextures(const char* text, float fontSizeScaled, const Float3& p, const Float4& color,
	BitmapFont& font, ResizableArray<GLubyte>& charBuffer, GLuint listBase, bool transparent)
{
	//GLsizei w = font.characterWidth;
	GLsizei h = font.characterHeight;
	float vOff = 0; //offset for multiple lines

	//Draws the bitmap specified by bitmap, which is a pointer to the bitmap image.
	//The origin of the bitmap is placed at the current raster position.If the current raster position is invalid, nothing is drawn, and the raster position remains invalid.
	//The width and height arguments indicate the width and height, in pixels, of the bitmap.
	//The width need not be a multiple of 8, although the data is stored in unsigned characters of 8 bits each. 
	//(In the F example, it wouldn't matter if there were garbage bits in the data beyond the tenth bit; since glBitmap() was called with a width of 10, only 10 bits of the row are rendered.) 
	//Use xorig and yorig to define the origin of the bitmap (positive values move the origin up and to the right of the raster position; 
	//negative values move it down and to the left); 

	//guint i = 0;
	//guint lineNumber = 0; //for several lines of text
	guint columnNumber = 0;

	guint updatedIndex = 0;
	gchar cUnicode = font.GetUnicodeCharacterFromUTF8(text, updatedIndex);
	charBuffer.SetNumberOfItems(0);

	//SetglDepthMask(GL_FALSE); //done outside, can distinguish between always on top text (status information) and node numbers, etc.
	//glDisable(GL_LIGHTING);
	//glColor4f(0.f, 0.f, 0.f, 1.f); //on texture, this color will influence the appearance (similar to lighting)
	glEnable(MY_GL_TEXTURE_2D); //must be disabled if no textures drawn!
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
			//std::cout << c << ":" << ci << "\n";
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
			//lineNumber++; 
			columnNumber = 0;
		}
		cUnicode = font.GetUnicodeCharacterFromUTF8(text, updatedIndex);
	}
	if (charBuffer.NumberOfItems())
	{
		DrawStringWithGLlistTextures(p + Float3({ 0,vOff,0 }), fontSizeScaled, listBase, charBuffer.GetDataPointer(), 
            charBuffer.NumberOfItems(), font.characterOffset);
	}
	glDisable(MY_GL_TEXTURE_2D); //must be disabled if no textures drawn!

}

//! create glLists for texture with textureNumber
void GlfwRenderer::CreateTexturedQuadsLists(GLuint& listBase, GLuint* textureNumber,
	guint nCharacters, guint wCharacter8, guint wCharacter, guint hCharacter, bool itemTags)
{
	//GLfloat cx, cy;         /* the character coordinates in our texture */
	listBase = glGenLists(nCharacters*NUMBER_OF_TEXTUREFONT_LISTS);

	GLfloat wFact = (float)wCharacter / (float)wCharacter8 - 0.001f; //0.001 needed to remove artifacts (interpolation?)

	for (guint loop = 0; loop < nCharacters*NUMBER_OF_TEXTUREFONT_LISTS; loop++)
	{
		glNewList(listBase + loop, GL_COMPILE);
		glBindTexture(MY_GL_TEXTURE_2D, textureNumber[loop]);
        //glColor4f(0.f, 0.f, 0.f, 0.f); //do not add color here; color is added to drawing of texts, allowing for colored texts!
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
		glBindTexture(MY_GL_TEXTURE_2D, 0);
		glEndList();
	}
}

//! create glTexImage2D objects for font characters, stored in textureNumberRGBbitmap
void GlfwRenderer::CreateFontTextures()
{
	bitmapFont = BitmapFont(charBitmap64::fontSize, charBitmap64::nCharacters, charBitmap64::characterOffset,
		charBitmap64::characterWidth, charBitmap64::characterHeight,
		charBitmap64::characterByteWidth, charBitmap64::characterBytes,
		charBitmap64::OpenGLtextBitmap);

	IconBar::AddIconTextures(); //the icons of the icon bar, uploaded with the other textures (#3026)

	//create texture bitmapFont (could also be loaded from file)
	glGenTextures(bitmapFont.nCharacters*NUMBER_OF_TEXTUREFONT_LISTS, &textureNumberRGBbitmap[0]);   //create one texture

    for (Index j = 0; j < NUMBER_OF_TEXTUREFONT_LISTS; j++)
    {
        for (GLuint iChar = 0; iChar < bitmapFont.nCharacters; iChar++)
        {
            GLubyte* textureRGB = bitmapFont.GetRGBAFontCharacter(iChar, (bool)(1-j));

            glBindTexture(MY_GL_TEXTURE_2D, textureNumberRGBbitmap[iChar+ bitmapFont.nCharacters*j]);
            /* actually generate the texture */
            glTexParameteri(MY_GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); //linear filter give nicer results than GL_NEAREST
            glTexParameteri(MY_GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexImage2D(MY_GL_TEXTURE_2D, 0, 4, bitmapFont.characterByteWidth * 8, //bitmapFont.characterWidth,
                bitmapFont.characterHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, textureRGB);
            delete[] textureRGB; //not needed lateron
        }
    }
}




//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//+++++++++++++++++++++++++++++++++                        ICON BAR                            +++++++++++++++++++++++++++++++++
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the icon bar (#3026): folds in from the right border when the mouse comes near it without a button pressed; each icon
//does what a key does - the key is sent to key_callback, so that a key and its icon do the same - or switches a setting
//of the scene; drawn after the frame is saved, so not part of saved images

GlfwRenderer::IconBarState GlfwRenderer::iconBarStates[MAX_VIEWS_GLFW];
float GlfwRenderer::iconBarStandardUpdateInterval = -1.f;

//! icon size, gap and the width of the bar, in pixels of the frame buffer
void GlfwRenderer::IconBarGeometry(Index viewID, int height, float& iconSize, float& gap, float& barWidth)
{
	RenderState* state = renderViews.State(viewID);
	float scaling = EXUstd::Maximum(0.1f, visSettings->general.iconBarScaling)*(state->displayScaling > 0.f ? state->displayScaling : 1.f);
	Index n = IconBar::NumberOfIcons();
	gap = 4.f*scaling;
	iconSize = 54.f*scaling;
	if (n*(iconSize + gap) + gap > (float)height) //shrunk to the height of the window
	{
		iconSize = EXUstd::Maximum(8.f, ((float)height - gap*(n + 1))/(float)n);
	}
	barWidth = iconSize + 2.f*gap;
}

//! the icon at a mouse position in pixels of the frame buffer from the top left, or -1
Index GlfwRenderer::IconBarIconAt(Index viewID, int width, int height, double x, double y)
{
	const IconBarState& bar = iconBarStates[viewID];
	if (bar.visible <= 0.f) { return -1; }
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	float x0 = (float)width - barWidth*bar.visible;
	if (x < x0 + gap || x > x0 + gap + iconSize) { return -1; }
	Index icon = (Index)std::floor((y - gap)/(iconSize + gap));
	if (icon < 0 || icon >= IconBar::NumberOfIcons() || y - gap - icon*(iconSize + gap) > iconSize) { return -1; }
	return icon;
}

//! the mouse position in pixels of the frame buffer, which is larger than the window on a retina display
void GlfwRenderer::IconBarMouse(GLFWwindow* window, int width, int height, double& x, double& y)
{
	int windowWidth = 1, windowHeight = 1;
	glfwGetWindowSize(window, &windowWidth, &windowHeight);
	glfwGetCursorPos(window, &x, &y);
	x *= (double)width/(double)EXUstd::Maximum(1, windowWidth);
	y *= (double)height/(double)EXUstd::Maximum(1, windowHeight);
}

//! the scopes as one list of primitives in pixels, drawn in modelview coordinates of the overlay without depth test;
//! the raytracer draws the same list into its image (#3237)
void GlfwRenderer::RenderScopes(Index viewID, int width, int height)
{
	const VSettingsView& settingsView = GetSettingsView(viewID, *visSettings);
	if (!settingsView.window.showScopes) { return; }
	RenderState* state = renderViews.State(viewID);
	static ScopePlot::Graphics scopeGraphics;
	float fontSize = settingsView.window.globalFontSize * state->displayScaling; //scaled by sensors.scopes.fontSizeFactor
	ScopePlot::BuildScopes(*basicVisualizationSystemContainer, viewID, width, height, fontSize, scopeGraphics);
	if (ScopePlot::MessageIsNew(scopeGraphics.message))
	{
		ShowMessage(scopeGraphics.message, 30.);
		PrintDelayed(scopeGraphics.message);
	}
	if (scopeGraphics.items.empty()) { return; }

	glMatrixMode(GL_MODELVIEW);
	glLoadIdentity();
	glDisable(GL_DEPTH_TEST);
	SetGLdepthMask(GL_FALSE);
	glDisable(GL_LIGHTING);
	glDisable(MY_GL_TEXTURE_2D);
	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
	if (visSettings->openGL.advanced.lineSmooth) { glEnable(GL_LINE_SMOOTH); }
	auto P = [&](const Float2& p) { return basicVisualizationSystemContainer->PixelsToModelViewCoordinates2D(p[0], p[1], width, height, state->zoom); };
	bool inLines = false;
	float currentWidth = -1.f;
	for (const ScopePlot::Item& item : scopeGraphics.items)
	{
		const Float4& c = item.color;
		if (item.type == ScopePlot::ItemType::Line)
		{
			if (!inLines || item.width != currentWidth) //consecutive lines of one width in one glBegin
			{
				if (inLines) { glEnd(); }
				currentWidth = item.width;
				glLineWidth(currentWidth);
				glBegin(GL_LINES);
				inLines = true;
			}
			Float2 p0 = P(item.p0), p1 = P(item.p1);
			glColor4f(c[0], c[1], c[2], c[3]);
			glVertex3f(p0[0], p0[1], 0.f);
			glVertex3f(p1[0], p1[1], 0.f);
			continue;
		}
		if (inLines) { glEnd(); inLines = false; }
		if (item.type == ScopePlot::ItemType::Rectangle)
		{
			Float2 p0 = P(item.p0), p1 = P(item.p1);
			glColor4f(c[0], c[1], c[2], c[3]);
			glBegin(GL_QUADS);
			glVertex3f(p0[0], p0[1], 0.f);
			glVertex3f(p1[0], p0[1], 0.f);
			glVertex3f(p1[0], p1[1], 0.f);
			glVertex3f(p0[0], p1[1], 0.f);
			glEnd();
		}
		else
		{
			Float2 p = P(item.p0);
			if (item.vertical) //turned by 90 degrees about its start (#3682)
			{
				glPushMatrix();
				glTranslatef(p[0], p[1], 0.f);
				glRotatef(90.f, 0.f, 0.f, 1.f);
				DrawString(viewID, item.text.c_str(), item.width, Float3({ 0.f, 0.f, 0.f }), Float3({ 0.f, 0.f, 0.f }), c, true);
				glPopMatrix();
			}
			else { DrawString(viewID, item.text.c_str(), item.width, Float3({ p[0], p[1], 0.f }), Float3({ 0.f, 0.f, 0.f }), c, true); }
		}
	}
	if (inLines) { glEnd(); }
	glLineWidth(visSettings->openGL.lineWidth);
	if (visSettings->openGL.advanced.lineSmooth) { glDisable(GL_LINE_SMOOTH); }
	SetGLdepthMask(GL_TRUE);
	glEnable(GL_DEPTH_TEST);
}

//! true, if an icon is pressed (shown as pressed in the bar)
bool GlfwRenderer::IconBarIconIsOn(Index viewID, Index icon)
{
	const VSettingsView& view = GetSettingsView(viewID, *visSettings);
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::Ruler: return view.window.showRuler;
	case IconBar::Icon::MouseCoordinates: return view.window.showMouseCoordinates;
	case IconBar::Icon::Contour: return visSettings->contour.outputVariable != OutputVariableType::_None;
	case IconBar::Icon::Nodes: return visSettings->nodes.show;
	case IconBar::Icon::Bodies: return visSettings->bodies.show;
	case IconBar::Icon::Connectors: return visSettings->connectors.show;
	case IconBar::Icon::Markers: return visSettings->markers.show;
	case IconBar::Icon::Loads: return visSettings->loads.show;
	case IconBar::Icon::Sensors: return visSettings->sensors.show;
	case IconBar::Icon::Scope: return view.window.showScopes;
	default: return false;
	}
}

//! true if a light that is on casts a shadow
bool GlfwRenderer::IconBarShadowIsOn()
{
	const VSettingsOpenGL& gl = visSettings->openGL;
	return (gl.light0.enable && gl.light0.shadow > 0.f) || (gl.light1.enable && gl.light1.shadow > 0.f) ||
		(gl.light2.enable && gl.light2.shadow > 0.f) || (gl.light3.enable && gl.light3.shadow > 0.f);
}

//! the graphics update intervals the icon cycles through: those of the keys 1 to 5 and, sorted in, the interval the
//! model set when the bar was first drawn
std::vector<float> GlfwRenderer::IconBarUpdateIntervals()
{
	std::vector<float> intervals = { 0.02f, 0.1f, 0.5f, 2.f, 100.f };
	float standard = iconBarStandardUpdateInterval;
	if (standard >= 0.f && std::find_if(intervals.begin(), intervals.end(),
		[standard](float value) { return std::fabs(standard - value) <= 1e-6f*value; }) == intervals.end())
	{
		intervals.insert(std::upper_bound(intervals.begin(), intervals.end(), standard), standard);
	}
	return intervals;
}

//! the index in IconBarUpdateIntervals() of the graphics update interval that is set; -1 for another value
Index GlfwRenderer::IconBarUpdateInterval()
{
	std::vector<float> intervals = IconBarUpdateIntervals();
	for (Index k = 0; k < (Index)intervals.size(); k++)
	{
		if (std::fabs(visSettings->general.graphicsUpdateInterval - intervals[k]) <= 1e-6f*intervals[k]) { return k; }
	}
	return -1;
}

//! the tooltip of an icon; the one of the update interval lists the intervals
STDstring GlfwRenderer::IconBarTooltip(Index icon)
{
	STDstring text = IconBar::Tooltip(icon);
	if ((IconBar::Icon)icon == IconBar::Icon::UpdateSpeed)
	{
		STDstring values;
		for (float value : IconBarUpdateIntervals()) { values += (values.size() ? ", " : "") + EXUstd::Num2String(value, 4); }
		text = "graphics update interval: " + values + " s (keys 1 to 5)";
	}
	return text;
}

//! the text written over an icon: the number of the update interval, # for shown item numbers; the contour icons
//! write their choice in DrawIconBar
STDstring GlfwRenderer::IconBarIconText(Index viewID, Index icon, bool control)
{
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::UpdateSpeed: return IconBarUpdateInterval() >= 0 ? EXUstd::ToString(IconBarUpdateInterval() + 1) : "";
	case IconBar::Icon::Nodes: return visSettings->nodes.showNumbers ? "#" : "";
	case IconBar::Icon::Bodies: return visSettings->bodies.showNumbers ? "#" : "";
	case IconBar::Icon::Connectors: return visSettings->connectors.showNumbers ? "#" : "";
	case IconBar::Icon::Markers: return visSettings->markers.showNumbers ? "#" : "";
	case IconBar::Icon::Loads: return visSettings->loads.showNumbers ? "#" : "";
	case IconBar::Icon::Sensors: return visSettings->sensors.showNumbers ? "#" : "";
	case IconBar::Icon::Config0: case IconBar::Icon::Config1: case IconBar::Icon::Config2: case IconBar::Icon::Config3:
		return "CFG" + EXUstd::ToString(icon - (Index)IconBar::Icon::Config0);
	default: return "";
	}
}

//! open the dialog of the visualization settings in the Python thread; groups: -1 all, 0 the contour group, 1 + viewID
//! the camera, scene and window of that view, the others closed
void GlfwRenderer::OpenVisualizationSettingsDialog(GLFWwindow* window, Index groups)
{
	if (PyGetRendererPythonCommandLock())
	{
		ShowMessage("edit VisualizationSettings not possible; other dialog already running", 5);
		return;
	}
	ShowMessage("edit VisualizationSettings (see other window)", 2);
	UpdateGraphicsDataNow();
	Render(window);
	//queue process and execute as soon as possible in Python (main) thread
	PySetRendererMultiThreadedDialogs(visSettings->dialogs.multiThreadedDialogs);
	PyQueuePythonProcess(ProcessID::ShowVisualizationSettingsDialog, groups);
	UpdateGraphicsDataNow();
}

//! the action of an icon; SHIFT and CTRL as described in its tooltip
void GlfwRenderer::IconBarExecute(GLFWwindow* window, Index viewID, Index icon, int mods)
{
	VSettingsView& view = GetSettingsView(viewID, *visSettings);
	bool shift = (mods & GLFW_MOD_SHIFT) != 0;
	bool control = (mods & GLFW_MOD_CONTROL) != 0;
	auto Key = [&](int key, int keyMods) { key_callback(window, key, 0, GLFW_PRESS, keyMods); };
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::Quit: Key(GLFW_KEY_ESCAPE, 0); break;
	case IconBar::Icon::Settings: Key(GLFW_KEY_V, 0); break;
	case IconBar::Icon::ZoomAll: Key(GLFW_KEY_A, 0); break;
	case IconBar::Icon::ZoomRegion: //the next two clicks are the corners of the region
		iconBarStates[viewID].regionStep = (iconBarStates[viewID].regionStep == 0) ? 1 : 0;
		ShowMessage(iconBarStates[viewID].regionStep ? "zoom to a region: click two of its corners (right mouse button: cancel; or SHIFT+drag)" : "", 5);
		break;
	case IconBar::Icon::View: break; //its choices are in the second layer
	case IconBar::Icon::Display: OpenVisualizationSettingsDialog(window, 1 + viewID); break; //the settings behind its choices
	case IconBar::Icon::Contour: OpenVisualizationSettingsDialog(window, 0); break;
	case IconBar::Icon::ContourComponent: //the next component
	{
		std::vector<IconBarChoice> choices = IconBarChoices(icon);
		if (choices.size() == 0) { ShowMessage("contour plot: choose an output variable first", 3); break; }
		size_t next = 0;
		for (size_t k = 0; k < choices.size(); k++) { if (choices[k].value == visSettings->contour.outputVariableComponent) { next = (k + 1) % choices.size(); } }
		IconBarExecuteChoice(window, viewID, icon, choices[next], mods);
		break;
	}
	case IconBar::Icon::Ruler: Key(GLFW_KEY_F5, 0); break;
	case IconBar::Icon::MouseCoordinates: Key(GLFW_KEY_F3, 0); break;
	case IconBar::Icon::UpdateSpeed: { //the next interval; the keys 1 to 5 do not reach the interval of the model
		std::vector<float> intervals = IconBarUpdateIntervals();
		float interval = intervals[(size_t)((IconBarUpdateInterval() + 1) % (Index)intervals.size())];
		visSettings->general.graphicsUpdateInterval = interval;
		ShowMessage("Visualization update: " + EXUstd::Num2String(interval, 4) + "s", 2);
		break;
	}
	case IconBar::Icon::Nodes: Key(GLFW_KEY_N, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Bodies: Key(GLFW_KEY_B, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Connectors: Key(GLFW_KEY_C, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Markers: Key(GLFW_KEY_M, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Loads: Key(GLFW_KEY_L, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Sensors: Key(GLFW_KEY_S, shift ? GLFW_MOD_CONTROL : 0); break;
	case IconBar::Icon::Scope: view.window.showScopes = !view.window.showScopes; break;
	case IconBar::Icon::Config0: case IconBar::Icon::Config1: case IconBar::Icon::Config2: case IconBar::Icon::Config3:
	{
		//in the Python thread, as the dialogs: the configurations are in config.json, which Python reads and writes (#3043)
		STDstring number = EXUstd::ToString(icon - (Index)IconBar::Icon::Config0);
		STDstring call = control ? "StoreVisualizationSettings(CFG=" + number + ", storeSettings=True, storeModelView=True)" :
			"ApplyStoredVisualizationSettings(CFG=" + number + ")";
		PyQueueExecutableString("__import__('exudyn.misc.GUI', fromlist=['GUI'])." + call + "\n");
		ShowMessage(control ? "store the visualization settings and the model view as configuration CFG" + number :
			"switch to configuration CFG" + number, 3);
		break;
	}
	default: break;
	}
	SetCallBackRefreshSignal();
}

namespace
{
	struct IconBarContourVariable { OutputVariableType type; const char* text; const char* superscript; };
	//! the output variables the icon Contour offers, with their symbols; b: in the body frame (#3593)
	const IconBarContourVariable iconBarContourVariables[] = {
		{ OutputVariableType::_None, "none", "" }, { OutputVariableType::Position, "p", "" },
		{ OutputVariableType::Displacement, "u", "" }, { OutputVariableType::DisplacementLocal, "u", "b" },
		{ OutputVariableType::Velocity, "v", "" }, { OutputVariableType::Acceleration, "a", "" },
		{ OutputVariableType::CurvatureLocal, "\xCE\xBA", "b" },	//kappa
		{ OutputVariableType::ForceLocal, "f", "b" }, { OutputVariableType::TorqueLocal, "\xCF\x84", "b" },	//tau
		{ OutputVariableType::StressLocal, "\xCF\x83", "b" }, { OutputVariableType::StrainLocal, "\xCE\xB5", "b" } };	//sigma, epsilon
	const Index iconBarNumberOfContourVariables = (Index)(sizeof(iconBarContourVariables)/sizeof(iconBarContourVariables[0]));

	//! the components of a contour plot of an output variable: -1 for the norm, the Mises stress or the equivalent strain
	//! (ComputeContourColor), then 0, 1, ... named by the kind of the variable; none for _None
	void IconBarContourComponents(OutputVariableType type, std::vector<std::pair<Index, STDstring>>& components, STDstring& normName)
	{
		using O = OutputVariableType;
		components.clear();
		if (type == O::_None) { return; }
		std::vector<STDstring> names;
		bool stress = type == O::Stress || type == O::StressLocal;
		bool strain = type == O::Strain || type == O::StrainLocal || type == O::StrainPlasticLocal;
		bool vector3D = type == O::Position || type == O::Displacement || type == O::DisplacementLocal || type == O::Velocity ||
			type == O::VelocityLocal || type == O::Acceleration || type == O::AccelerationLocal || type == O::Rotation ||
			type == O::AngularVelocity || type == O::AngularVelocityLocal || type == O::AngularAcceleration ||
			type == O::AngularAccelerationLocal || type == O::Force || type == O::ForceLocal || type == O::Torque ||
			type == O::TorqueLocal || type == O::CurvatureLocal || type == O::Director1 || type == O::Director2 || type == O::Director3;
		bool coordinates = type == O::Coordinates || type == O::Coordinates_t || type == O::Coordinates_tt || type == O::CoordinatesTotal;
		if (stress || strain) { names = { "xx", "yy", "zz", "yz", "xz", "xy" }; } //the Voigt order
		else if (vector3D) { names = { "x", "y", "z" }; }
		else if (coordinates) { names = { "0", "1", "2", "3", "4", "5" }; }
		else { names = { "0 / x", "1 / y", "2 / z", "3", "4", "5" }; } //the kind is not clear
		normName = stress ? "Mises" : (strain ? "eq" : "norm");
		components.push_back({ -1, normName });
		for (Index k = 0; k < (Index)names.size(); k++) { components.push_back({ k, names[k] }); }
	}
}

//! the choices of the second layer of an icon; none for an icon without one
std::vector<GlfwRenderer::IconBarChoice> GlfwRenderer::IconBarChoices(Index icon)
{
	using IconBar::Icon;
	std::vector<IconBarChoice> choices;
	switch ((Icon)icon)
	{
	case Icon::View: //the keys CTRL+1 to CTRL+7
	{
		const char* planes[6] = { "XY", "YX", "YZ", "ZY", "XZ", "ZX" };
		const char* keys[6] = { "1", "4", "3", "6", "2", "5" };
		for (Index k = 0; k < 6; k++)
		{
			choices.push_back({ (Index)Icon::ViewPlane, k, planes[k], "", STDstring("view in the plane ") + planes[k] + " (CTRL+" + keys[k] + "; SHIFT: from behind)" });
		}
		choices.push_back({ (Index)Icon::ViewIsometric, 6, "", "", "3D view (CTRL+7)" });
		break;
	}
	case Icon::Display:
		choices.push_back({ (Index)Icon::Lines, 0, "", "", "show lines" });
		choices.push_back({ (Index)Icon::Edges, 1, "", "", "show edges of faces and meshes" });
		choices.push_back({ (Index)Icon::Faces, 2, "", "", "show faces" });
		choices.push_back({ (Index)Icon::Transparency, 3, "", "", "transparent faces" });
		choices.push_back({ (Index)Icon::Shadow, 4, "", "", "shadow: 0.25 for light0, or none for all lights" });
		break;
	case Icon::Contour:
		for (Index k = 0; k < iconBarNumberOfContourVariables; k++)
		{
			const IconBarContourVariable& variable = iconBarContourVariables[k];
			choices.push_back({ (Index)Icon::Label, k, variable.text, variable.superscript, k == 0 ? STDstring("no contour plot") :
				STDstring("contour plot of ") + GetOutputVariableTypeString(variable.type) });
		}
		break;
	case Icon::ContourComponent:
	{
		std::vector<std::pair<Index, STDstring>> components;
		STDstring normName;
		IconBarContourComponents(visSettings->contour.outputVariable, components, normName);
		for (const auto& component : components)
		{
			STDstring tooltip = "component " + EXUstd::ToString(component.first) + ": " + (component.first >= 0 ? component.second :
				(normName == "Mises" ? STDstring("the Mises stress") : (normName == "eq" ? STDstring("the equivalent strain") : STDstring("the norm"))));
			choices.push_back({ (Index)Icon::Label, component.first, component.second, "", tooltip });
		}
		break;
	}
	default: break;
	}
	return choices;
}

//! true, if a choice is set: a switch of Display that is on, the output variable or the component of the contour plot
bool GlfwRenderer::IconBarChoiceIsOn(Index viewID, Index icon, const IconBarChoice& choice)
{
	const VSettingsView& view = GetSettingsView(viewID, *visSettings);
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::Display:
		switch (choice.value)
		{
		case 0: return view.scene.showLines;
		case 1: return view.scene.showFaceEdges;
		case 2: return view.scene.showFaces;
		case 3: return view.scene.facesTransparent;
		case 4: return IconBarShadowIsOn();
		default: return false;
		}
	case IconBar::Icon::Contour: return choice.value > 0 && iconBarContourVariables[choice.value].type == visSettings->contour.outputVariable;
	case IconBar::Icon::ContourComponent: return choice.value == visSettings->contour.outputVariableComponent;
	default: return false;
	}
}

//! the action of a choice of the second layer of an icon; SHIFT for a view from behind
void GlfwRenderer::IconBarExecuteChoice(GLFWwindow* window, Index viewID, Index icon, const IconBarChoice& choice, int mods)
{
	VSettingsView& view = GetSettingsView(viewID, *visSettings);
	bool shift = (mods & GLFW_MOD_SHIFT) != 0;
	auto Key = [&](int key, int keyMods) { key_callback(window, key, 0, GLFW_PRESS, keyMods); };
	//a new output variable or component: the range of the contour plot starts anew, also without contour.reduceRange
	auto ResetContourRange = [&]()
	{
		if (graphicsDataList == nullptr) { return; }
		for (GraphicsData* data : *graphicsDataList)
		{
			data->GetContourCurrentMinValue() = EXUstd::_MAXFLOAT;
			data->GetContourCurrentMaxValue() = EXUstd::_MINFLOAT;
		}
	};
	switch ((IconBar::Icon)icon)
	{
	case IconBar::Icon::View:
	{
		const int keys[7] = { GLFW_KEY_1, GLFW_KEY_4, GLFW_KEY_3, GLFW_KEY_6, GLFW_KEY_2, GLFW_KEY_5, GLFW_KEY_7 };
		Key(keys[choice.value], GLFW_MOD_CONTROL + (shift && choice.value < 6 ? GLFW_MOD_SHIFT : 0));
		break;
	}
	case IconBar::Icon::Display:
		switch (choice.value)
		{
		case 0: view.scene.showLines = !view.scene.showLines; break;
		case 1:
			view.scene.showFaceEdges = !view.scene.showFaceEdges;
			view.scene.showMeshEdges = view.scene.showFaceEdges;
			break;
		case 2:
			view.scene.showFaces = !view.scene.showFaces;
			view.scene.showMeshFaces = view.scene.showFaces;
			break;
		case 3: view.scene.facesTransparent = !view.scene.facesTransparent; break;
		case 4: //light0 casts 0.25, or no light casts one (#3044)
		{
			bool on = !IconBarShadowIsOn();
			visSettings->openGL.light0.shadow = on ? 0.25f : 0.f;
			if (!on) { visSettings->openGL.light1.shadow = visSettings->openGL.light2.shadow = visSettings->openGL.light3.shadow = 0.f; }
			if (on) { visSettings->openGL.light0.enable = true; }
			break;
		}
		default: break;
		}
		UpdateGraphicsDataNow();
		break;
	case IconBar::Icon::Contour:
	{
		OutputVariableType type = iconBarContourVariables[choice.value].type;
		visSettings->contour.outputVariable = type;
		std::vector<std::pair<Index, STDstring>> components;
		STDstring normName;
		IconBarContourComponents(type, components, normName);
		bool available = false; //a component the variable does not have becomes -1
		for (const auto& component : components) { if (component.first == visSettings->contour.outputVariableComponent) { available = true; } }
		if (!available && components.size()) { visSettings->contour.outputVariableComponent = -1; }
		ResetContourRange();
		UpdateGraphicsDataNow();
		break;
	}
	case IconBar::Icon::ContourComponent:
		visSettings->contour.outputVariableComponent = choice.value;
		ResetContourRange();
		UpdateGraphicsDataNow();
		break;
	default: break;
	}
	SetCallBackRefreshSignal();
}

//! the second layer of an icon: a row left of the bar at the height of the icon, in pixels of the frame buffer from
//! the top left; false if it has no choices or the window is too narrow for it
bool GlfwRenderer::IconBarRow(Index viewID, int width, int height, Index icon, Index numberOfChoices, float& x0, float& y0, float& x1, float& y1)
{
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	x1 = (float)width - barWidth*iconBarStates[viewID].visible;
	x0 = x1 - (float)numberOfChoices*(iconSize + gap) - gap;
	y0 = (float)icon*(iconSize + gap) + 0.5f*gap;
	y1 = y0 + iconSize + gap;
	return numberOfChoices > 0 && x0 >= 0.f;
}

//! the choice of the open second layer at a mouse position in pixels of the frame buffer from the top left, or -1
Index GlfwRenderer::IconBarChoiceAt(Index viewID, int width, int height, double x, double y)
{
	const IconBarState& bar = iconBarStates[viewID];
	if (bar.openGroup < 0 || bar.visible < 1.f) { return -1; }
	Index n = (Index)IconBarChoices(bar.openGroup).size();
	float x0, y0, x1, y1, iconSize, gap, barWidth;
	if (!IconBarRow(viewID, width, height, bar.openGroup, n, x0, y0, x1, y1)) { return -1; }
	if (x < x0 || x >= x1 || y < y0 || y >= y1) { return -1; }
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	return EXUstd::Minimum(n - 1, EXUstd::Maximum((Index)0, (Index)std::floor((x - x0 - 0.5f*gap)/(iconSize + gap))));
}

//! a click on the bar: the action of the icon on press; the press and its release do not reach the selection and the
//! rotation of the model; the corners of the region of the icon zoomRegion, or SHIFT+drag with the left button for
//! the same zoom, also with the bar off; true if the bar took the event
bool GlfwRenderer::IconBarMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods)
{
	IconBarState& bar = iconBarStates[viewID];
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	if (action == GLFW_RELEASE && bar.pressed)
	{
		bar.pressed = false;
		if (bar.regionStep == 3) //the end of SHIFT+drag; a click without drag does nothing
		{
			bar.regionStep = 0;
			if (std::fabs(x - bar.regionX) >= 3. || std::fabs(y - bar.regionY) >= 3.) { IconBarZoomToRegion(viewID, bar.regionX, bar.regionY, x, y); }
		}
		return true;
	}
	if (action != GLFW_PRESS) { return false; }
	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	bool showBar = GetSettingsView(viewID, *visSettings).window.showIconBar;
	bool onBar = showBar && bar.visible >= 0.5f && x >= (double)width - barWidth*bar.visible;
	Index choice = showBar ? IconBarChoiceAt(viewID, width, height, x, y) : -1; //on the open second layer (#3592)
	if (choice >= 0)
	{
		bar.pressed = true;
		if (button == GLFW_MOUSE_BUTTON_LEFT) { IconBarExecuteChoice(window, viewID, bar.openGroup, IconBarChoices(bar.openGroup)[(size_t)choice], mods); }
		return true;
	}
	if (bar.regionStep == 0 && !onBar && button == GLFW_MOUSE_BUTTON_LEFT && mods == GLFW_MOD_SHIFT) //SHIFT+drag
	{
		bar.pressed = true;
		bar.regionX = x;
		bar.regionY = y;
		bar.regionStep = 3;
		return true;
	}
	if (bar.regionStep != 0 && !onBar) //the corners of the region to zoom to
	{
		bar.pressed = true;
		if (button != GLFW_MOUSE_BUTTON_LEFT) { bar.regionStep = 0; ShowMessage("", 0); return true; } //cancelled
		if (bar.regionStep == 1)
		{
			bar.regionX = x;
			bar.regionY = y;
			bar.regionStep = 2;
		}
		else
		{
			bar.regionStep = 0;
			ShowMessage("", 0);
			IconBarZoomToRegion(viewID, bar.regionX, bar.regionY, x, y);
		}
		return true;
	}
	if (!onBar) { return false; }
	bar.pressed = true;
	Index icon = IconBarIconAt(viewID, width, height, x, y);
	if (icon >= 0 && button == GLFW_MOUSE_BUTTON_LEFT) { IconBarExecute(window, viewID, icon, mods); }
	return true;
}

//! the region between two corners, in pixels of the frame buffer, fills the window: its center becomes the center of
//! the view, the zoom shrinks by the larger of its relative width and height
void GlfwRenderer::IconBarZoomToRegion(Index viewID, double x0, double y0, double x1, double y1)
{
	RenderState* state = renderViews.State(viewID);
	double width = (double)EXUstd::Maximum((Index)1, state->currentWindowSize[0]);
	double height = (double)EXUstd::Maximum((Index)1, state->currentWindowSize[1]);
	double factor = EXUstd::Maximum(std::fabs(x1 - x0)/width, std::fabs(y1 - y0)/height);
	if (factor*height < 3.) { ShowMessage("zoom to a region: the region is too small", 3); return; }
	Vector2D center = basicVisualizationSystemContainer->PixelsToOpenGLCoordinates2D(0.5*(x0 + x1), 0.5*(y0 + y1), *state);
	state->centerPoint[0] = (float)center[0];
	state->centerPoint[1] = (float)center[1];
	state->zoom *= (float)factor;
	stateMachine.hasLastMousePressed = 0;
	SetCallBackRefreshSignal();
}

//! draw the bar in pixels of the frame buffer; it slides in and out over iconBarFoldTime seconds
void GlfwRenderer::DrawIconBar(GLFWwindow* window, Index viewID, int width, int height)
{
	IconBarState& bar = iconBarStates[viewID];
	if (iconBarStandardUpdateInterval < 0.f) { iconBarStandardUpdateInterval = visSettings->general.graphicsUpdateInterval; }
	bool showBar = GetSettingsView(viewID, *visSettings).window.showIconBar;
	if (!showBar) { bar.visible = 0.f; bar.openGroup = -1; }
	if ((!showBar && bar.regionStep < 2) || height <= 0) { return; }
	if (bar.textureIDs.size() == 0) //the images of the icons are in the TextureStore (CreateFontTextures)
	{
		for (Index icon = 0; icon < IconBar::NumberOfImages(); icon++) { bar.textureIDs.push_back(textureStore.GetID(STDstring("exudyn.icon.") + IconBar::Name(icon))); }
	}

	float iconSize, gap, barWidth;
	IconBarGeometry(viewID, height, iconSize, gap, barWidth);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	bool hovered = false;
	{
		KeepXErrorHandler keepXErrorHandler; //GLFW 3.3 resets the X error handler in it (#3778)
		hovered = glfwGetWindowAttrib(window, GLFW_HOVERED) != 0;
	}
	bool buttonPressed = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS || glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
	float foldDistance = visSettings->general.iconBarFoldDistance*(renderViews.State(viewID)->displayScaling > 0.f ? renderViews.State(viewID)->displayScaling : 1.f);
	Index choiceAt = hovered ? IconBarChoiceAt(viewID, width, height, x, y) : -1; //the mouse on the open second layer keeps the bar
	bool show = showBar && hovered && bar.regionStep != 3 && (choiceAt >= 0 || (!buttonPressed && x >= (double)width - foldDistance) ||
		(bar.visible > 0.f && x >= (double)width - barWidth - 2.f*gap));

	//slide in or out; after the mouse left, the bar stays general.iconBarTimeout
	double now = EXUstd::GetTimeInSeconds();
	if (bar.startShownUntil < 0.) { bar.startShownUntil = now + 0.001*(double)visSettings->general.iconBarStartTime; }
	if (show) { bar.lastShownTime = now; }
	else if (showBar && bar.visible > 0.f && now - bar.lastShownTime < 0.001*(double)visSettings->general.iconBarTimeout)
	{
		show = true;
		SetCallBackRefreshSignal(); //the next frame checks again
	}
	else if (showBar && now < bar.startShownUntil) //shown when the window opens, so that it is seen where it is (#3396)
	{
		show = true;
		SetCallBackRefreshSignal();
	}
	float step = (float)((now - bar.lastTime)/iconBarFoldTime);
	bar.lastTime = now;
	float target = show ? 1.f : 0.f;
	if (GetSettingsView(viewID, *visSettings).camera.useRaytracer) { bar.visible = target; } //a raytraced frame is slow: no animation (#3050)
	if (bar.visible != target)
	{
		step = EXUstd::Minimum(EXUstd::Maximum(step, 0.f), 0.25f);
		bar.visible = show ? EXUstd::Minimum(1.f, bar.visible + step) : EXUstd::Maximum(0.f, bar.visible - step);
		SetCallBackRefreshSignal(); //the next frame continues the animation
	}

	//the second layer (#3592): it opens when the mouse stays iconBarOpenDelay on its icon, closes at once when the mouse
	//goes to another icon of the bar, and iconBarCloseDelay after it left the icon and the layer elsewhere
	Index hover = (bar.visible >= 1.f && hovered) ? IconBarIconAt(viewID, width, height, x, y) : -1;
	auto HasChoices = [](Index icon) { return icon == (Index)IconBar::Icon::View || icon == (Index)IconBar::Icon::Display ||
		icon == (Index)IconBar::Icon::Contour || icon == (Index)IconBar::Icon::ContourComponent; };
	if (bar.visible < 1.f || bar.regionStep != 0) { bar.openGroup = -1; bar.hoverIcon = -1; }
	else if (hover >= 0)
	{
		if (hover != bar.hoverIcon) { bar.hoverIcon = hover; bar.hoverStart = now; }
		if (hover != bar.openGroup)
		{
			bar.openGroup = -1;
			if (HasChoices(hover))
			{
				if (now - bar.hoverStart >= iconBarOpenDelay) { bar.openGroup = hover; }
				else { SetCallBackRefreshSignal(); } //the next frame checks the delay again
			}
		}
		bar.groupLastInside = now;
	}
	else
	{
		bar.hoverIcon = -1;
		if (bar.openGroup >= 0)
		{
			if (choiceAt >= 0) { bar.groupLastInside = now; }
			else if (now - bar.groupLastInside > iconBarCloseDelay) { bar.openGroup = -1; }
			else { SetCallBackRefreshSignal(); }
		}
	}
	choiceAt = hovered ? IconBarChoiceAt(viewID, width, height, x, y) : -1;

	bool drawRegion = (bar.regionStep >= 2);
	if (bar.visible <= 0.f && !drawRegion) { return; }

	glPushAttrib(GL_ENABLE_BIT | GL_TEXTURE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_LINE_BIT);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_LIGHTING);
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glOrtho(0.0, width, height, 0.0, -1.0, 1.0); //y down, as the mouse
	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();

	auto Quad = [](float x0, float y0, float x1, float y1)
	{
		glBegin(GL_QUADS);
		glVertex2f(x0, y0); glVertex2f(x1, y0); glVertex2f(x1, y1); glVertex2f(x0, y1);
		glEnd();
	};
	//the width of a text of the bitmap font in pixels, by its characters, not its UTF-8 bytes
	auto TextWidth = [&](const STDstring& text, float pixels)
	{
		Index n = 0;
		for (unsigned char c : text) { if ((c & 0xC0) != 0x80) { n++; } }
		return pixels/(float)bitmapFont.fontSize*(float)bitmapFont.characterWidth*(float)n;
	};
	//a text from its left end at its baseline; the font draws upward from its point, so the y axis is turned for it
	auto Text = [&](const STDstring& text, float textX, float textY, float pixels, const Float4& color)
	{
		glPushMatrix();
		glTranslatef(textX, textY, 0.f);
		glScalef(1.f, -1.f, 1.f);
		DrawStringWithTextures(text.c_str(), pixels/(float)bitmapFont.fontSize, Float3({ 0.f, 0.f, 0.f }), color, bitmapFont,
			charBuffer, bitmapFontListBase, true);
		glPopMatrix();
	};
	//a symbol with a superscript at its top left, e.g. b for a local quantity, centered at (cx, cy) and made smaller to fit maxWidth
	auto Label = [&](const STDstring& superscript, const STDstring& text, float cx, float cy, float pixels, float maxWidth, const Float4& color)
	{
		float superPixels = 0.6f*pixels;
		float textWidth = TextWidth(text, pixels) + TextWidth(superscript, superPixels);
		if (textWidth > maxWidth && textWidth > 0.f)
		{
			pixels *= maxWidth/textWidth;
			superPixels *= maxWidth/textWidth;
			textWidth = maxWidth;
		}
		float textX = cx - 0.5f*textWidth;
		float baseline = cy + 0.45f*pixels;
		if (superscript.size())
		{
			Text(superscript, textX, baseline - 0.5f*pixels, superPixels, color);
			textX += TextWidth(superscript, superPixels);
		}
		Text(text, textX, baseline, pixels, color);
	};
	//an image of the TextureStore in a square of iconSize at (ix, iy)
	auto Image = [&](Index image, float ix, float iy)
	{
		Index id = (image >= 0 && image < (Index)bar.textureIDs.size()) ? bar.textureIDs[image] : -1;
		if (id < 0 || id >= (Index)sceneTextures.size() || sceneTextures[id].name == 0) { return; }
		glEnable(GL_TEXTURE_2D);
		glBindTexture(GL_TEXTURE_2D, sceneTextures[id].name);
		glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
		glColor4f(1.f, 1.f, 1.f, 1.f);
		glBegin(GL_QUADS); //the image has its bottom row first: v=0 at the bottom of the icon, y grows down
		glTexCoord2f(0.f, 1.f); glVertex2f(ix, iy);
		glTexCoord2f(1.f, 1.f); glVertex2f(ix + iconSize, iy);
		glTexCoord2f(1.f, 0.f); glVertex2f(ix + iconSize, iy + iconSize);
		glTexCoord2f(0.f, 0.f); glVertex2f(ix, iy + iconSize);
		glEnd();
		glBindTexture(GL_TEXTURE_2D, 0);
		glDisable(GL_TEXTURE_2D);
	};
	//the background of an icon that is on, or under the mouse
	auto Highlight = [&](bool on, bool mouse, float ix, float iy)
	{
		if (!on && !mouse) { return; }
		if (on) { glColor4f(0.68f, 0.8f, 0.97f, 1.f); }
		else { glColor4f(0.84f, 0.86f, 0.9f, 1.f); }
		Quad(ix - 0.5f*gap, iy - 0.5f*gap, ix + iconSize + 0.5f*gap, iy + iconSize + 0.5f*gap);
	};
	//a tooltip in the font size of the version string, at the display scaling, ending at tx1 and centered at ty
	auto Tooltip = [&](const STDstring& text, float tx1, float ty)
	{
		float tipFont = GetSettingsView(viewID, *visSettings).window.globalFontSize*fontSmallFactor*GetFontScaling(viewID);
		float textWidth = TextWidth(text, tipFont);
		float margin = 0.4f*tipFont;
		float tx0 = EXUstd::Maximum(0.f, tx1 - textWidth - 2.f*margin);
		tx1 = tx0 + textWidth + 2.f*margin;
		glColor4f(1.f, 1.f, 0.88f, 0.95f);
		Quad(tx0, ty - 1.12f*tipFont, tx1, ty + 0.64f*tipFont);
		Text(text, tx0 + margin, ty + 0.45f*tipFont, tipFont, Float4({ 0.1f, 0.1f, 0.1f, 1.f }));
	};
	const Float4 textColor({ 0.7f, 0.1f, 0.1f, 1.f });
	const Float4 labelColor({ 0.1f, 0.15f, 0.3f, 1.f });

	if (drawRegion) //the region to zoom to, from its first corner to the mouse (#3026)
	{
		float rx0 = (float)bar.regionX, ry0 = (float)bar.regionY, rx1 = (float)x, ry1 = (float)y;
		glColor4f(0.15f, 0.42f, 0.8f, 0.15f);
		Quad(rx0, ry0, rx1, ry1);
		glColor4f(0.15f, 0.42f, 0.8f, 1.f);
		glLineWidth(1.5f);
		glBegin(GL_LINE_LOOP); glVertex2f(rx0, ry0); glVertex2f(rx1, ry0); glVertex2f(rx1, ry1); glVertex2f(rx0, ry1); glEnd();
	}
	if (bar.visible > 0.f)
	{
		float x0 = (float)width - barWidth*bar.visible;
		glColor4f(0.93f, 0.94f, 0.96f, 0.92f);
		Quad(x0, 0.f, x0 + barWidth, (float)height);
		glColor4f(0.6f, 0.62f, 0.66f, 1.f);
		glLineWidth(1.f);
		glBegin(GL_LINES); glVertex2f(x0 + 0.5f, 0.f); glVertex2f(x0 + 0.5f, (float)height); glEnd();

		bool control = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
		float fontPixels = 0.3f*iconSize;
		for (Index icon = 0; icon < IconBar::NumberOfIcons(); icon++)
		{
			float ix = x0 + gap;
			float iy = gap + icon*(iconSize + gap);
			Highlight(IconBarIconIsOn(viewID, icon), icon == hover || icon == bar.openGroup, ix, iy);
			Image(icon, ix, iy);
			if (icon == (Index)IconBar::Icon::Contour) //the symbol of the output variable at the top right
			{
				for (const IconBarChoice& choice : IconBarChoices(icon))
				{
					if (IconBarChoiceIsOn(viewID, icon, choice))
					{
						float w = TextWidth(choice.text, fontPixels) + TextWidth(choice.superscript, 0.6f*fontPixels);
						Label(choice.superscript, choice.text, ix + iconSize - 0.5f*w - 0.5f*gap, iy + 0.6f*fontPixels, fontPixels, iconSize, textColor);
					}
				}
			}
			else if (icon == (Index)IconBar::Icon::ContourComponent) //the component right of the color bar
			{
				for (const IconBarChoice& choice : IconBarChoices(icon))
				{
					if (IconBarChoiceIsOn(viewID, icon, choice)) { Label("", choice.text, ix + 0.68f*iconSize, iy + 0.5f*iconSize, 0.4f*iconSize, 0.58f*iconSize, textColor); }
				}
			}
			STDstring text = IconBarIconText(viewID, icon, control);
			if (text.size())
			{
				bool config = icon >= (Index)IconBar::Icon::Config0;
				float textWidth = TextWidth(text, fontPixels);
				float textX = config ? ix + 0.5f*(iconSize - textWidth) : ix + iconSize - textWidth - 0.5f*gap; //CFG0 ... centered on the button
				float textY = config ? iy + 0.42f*iconSize : iy + 1.1f*fontPixels; //CFG0 ... inside the button
				Text(text, textX, textY, fontPixels, config ? Float4({ 0.1f, 0.15f, 0.3f, 1.f }) : textColor);
			}
		}

		//the open second layer: a row left of the bar at the height of its icon
		std::vector<IconBarChoice> choices;
		float rx0 = 0.f, ry0 = 0.f, rx1 = 0.f, ry1 = 0.f;
		bool rowShown = false;
		if (bar.openGroup >= 0)
		{
			choices = IconBarChoices(bar.openGroup);
			rowShown = IconBarRow(viewID, width, height, bar.openGroup, (Index)choices.size(), rx0, ry0, rx1, ry1);
		}
		if (rowShown)
		{
			glColor4f(0.93f, 0.94f, 0.96f, 0.95f);
			Quad(rx0, ry0, rx1, ry1);
			glColor4f(0.6f, 0.62f, 0.66f, 1.f);
			glLineWidth(1.f);
			glBegin(GL_LINE_STRIP); glVertex2f(rx1, ry0 + 0.5f); glVertex2f(rx0 + 0.5f, ry0 + 0.5f); glVertex2f(rx0 + 0.5f, ry1 - 0.5f); glVertex2f(rx1, ry1 - 0.5f); glEnd();
			for (Index k = 0; k < (Index)choices.size(); k++)
			{
				const IconBarChoice& choice = choices[k];
				float ix = rx0 + gap + k*(iconSize + gap);
				float iy = ry0 + 0.5f*gap;
				Highlight(IconBarChoiceIsOn(viewID, bar.openGroup, choice), k == choiceAt, ix, iy);
				Image(choice.image, ix, iy);
				if (choice.image == (Index)IconBar::Icon::Label) //the symbol or component, as large as it fits
				{
					Label(choice.superscript, choice.text, ix + 0.5f*iconSize, iy + 0.5f*iconSize, 0.5f*iconSize, 0.84f*iconSize, labelColor);
				}
				else if (choice.text.size()) //the axes of a view at the top right
				{
					Text(choice.text, ix + iconSize - TextWidth(choice.text, fontPixels) - 0.5f*gap, iy + 1.1f*fontPixels, fontPixels, textColor);
				}
			}
		}

		//the tooltip: below the choice under the mouse, or left of the icon of the bar
		if (rowShown && choiceAt >= 0 && choiceAt < (Index)choices.size())
		{
			float tipFont = GetSettingsView(viewID, *visSettings).window.globalFontSize*fontSmallFactor*GetFontScaling(viewID);
			float ty = ry1 + 0.5f*gap + 1.12f*tipFont;
			if (ty + 0.64f*tipFont > (float)height) { ty = ry0 - 0.5f*gap - 0.64f*tipFont; } //above the row at the bottom of the window
			Tooltip(choices[(size_t)choiceAt].tooltip, rx0 + gap + (float)(choiceAt + 1)*(iconSize + gap) - gap, ty);
		}
		else if (rowShown && hover == bar.openGroup) //the mouse on the icon of the open row: its tooltip above the row
		{
			float tipFont = GetSettingsView(viewID, *visSettings).window.globalFontSize*fontSmallFactor*GetFontScaling(viewID);
			float ty = ry0 - 0.5f*gap - 0.64f*tipFont;
			if (ty - 1.12f*tipFont < 0.f) { ty = ry1 + 0.5f*gap + 1.12f*tipFont; } //below the row at the top of the window
			Tooltip(IconBarTooltip(hover), rx1, ty);
		}
		else if (hover >= 0 && !(rowShown && hover == bar.openGroup))
		{
			STDstring text = IconBarTooltip(hover);
			if (hover == bar.openGroup) //the layer is not shown
			{
				text += choices.size() ? " - the window is too narrow for the choices" : " - choose an output variable first";
			}
			Tooltip(text, x0 - gap, gap + hover*(iconSize + gap) + 0.5f*iconSize);
		}
	}

	glMatrixMode(GL_MODELVIEW);
	glPopMatrix();
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();
	glPopAttrib();
}


//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the buttons and sliders of the render window (#3400): drawn as the icon bar in pixels of the frame buffer, the mouse
//after the icon bar and before the scopes and the view; a change of a state goes to PyQueueRendererControl, which the
//main thread passes to the user function

namespace
{
	//! the pixel rectangle of an element, x0 < x1, y0 < y1 from the top left
	void ControlRectangle(const RendererControls::Control& control, int width, int height, float& x0, float& y0, float& x1, float& y1)
	{
		x0 = (float)control.location[0][0] * (float)width;
		x1 = (float)control.location[1][0] * (float)width;
		y0 = (float)control.location[0][1] * (float)height;
		y1 = (float)control.location[1][1] * (float)height;
		if (x1 < x0) { std::swap(x0, x1); }
		if (y1 < y0) { std::swap(y0, y1); }
	}

	//! the track of a slider in pixels: from xa to xb at the height yTrack, and the half width of its knob
	void SliderTrack(float x0, float y0, float x1, float y1, float& xa, float& xb, float& yTrack, float& knob)
	{
		float h = y1 - y0;
		knob = EXUstd::Maximum(3.f, EXUstd::Minimum(0.12f * h, 0.05f * (x1 - x0)));
		xa = x0 + knob + 0.02f * h;
		xb = x1 - knob - 0.02f * h;
		if (xb < xa) { xb = xa; }
		yTrack = y0 + 0.75f * h;
	}

	//! the value of a slider at the mouse position x
	Real SliderValueAt(const RendererControls::Control& control, int width, int height, double x)
	{
		float x0, y0, x1, y1, xa, xb, yTrack, knob;
		ControlRectangle(control, width, height, x0, y0, x1, y1);
		SliderTrack(x0, y0, x1, y1, xa, xb, yTrack, knob);
		return control.SliderValue(xb > xa ? ((Real)x - xa) / (Real)(xb - xa) : 0.);
	}
}

//! the index of the element at a mouse position in pixels of the frame buffer, the last added on top; -1 for none; the
//! caller holds the lock of the list
Index GlfwRenderer::ControlIndexAt(const RendererControls::ControlList& controls, Index viewID, int width, int height, double x, double y)
{
	for (Index i = (Index)controls.items.size() - 1; i >= 0; i--)
	{
		const RendererControls::Control& control = controls.items[i];
		if (control.view != viewID) { continue; }
		float x0, y0, x1, y1;
		ControlRectangle(control, width, height, x0, y0, x1, y1);
		if (x >= x0 && x <= x1 && y >= y0 && y <= y1) { return i; }
	}
	return -1;
}

//! a press on an element starts it, the release ends it: a button sends its state when released over it, a slider its
//! value while it is dragged; true if the mouse acted on an element
bool GlfwRenderer::ControlsMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	bool used = false;
	Index queueID = -1;
	Real queueState = 0.;
	EXUstd::WaitAndLockSemaphore(controls.lock);
	if (action == GLFW_RELEASE)
	{
		Index i = controls.Find(controls.activeID);
		if (i >= 0)
		{
			RendererControls::Control& control = controls.items[i];
			control.pressed = false;
			if (control.type == RendererControls::ControlType::Button && ControlIndexAt(controls, viewID, width, height, x, y) == i)
			{
				if (control.toggle) { control.state = (control.state == 0.) ? 1. : 0.; queueState = control.state; }
				else { queueState = 1.; } //a push button sends 1 and stays 0
				queueID = control.id;
			}
			used = true;
		}
		controls.activeID = -1;
	}
	else if (action == GLFW_PRESS)
	{
		Index i = ControlIndexAt(controls, viewID, width, height, x, y);
		if (i >= 0)
		{
			used = true; //no button of the mouse acts on the view through an element
			RendererControls::Control& control = controls.items[i];
			if (button == GLFW_MOUSE_BUTTON_LEFT)
			{
				control.pressed = true;
				controls.activeID = control.id;
				if (control.type == RendererControls::ControlType::Slider)
				{
					Real value = SliderValueAt(control, width, height, x);
					if (value != control.state) { control.state = value; queueID = control.id; queueState = value; }
				}
			}
		}
	}
	EXUstd::ReleaseSemaphore(controls.lock);
	if (queueID >= 0) { PyQueueRendererControl(queueID, queueState); }
	if (used) { SetCallBackRefreshSignal(); }
	return used;
}

//! a slider follows the mouse while it is dragged; true while an element is active, so that the view does not move
bool GlfwRenderer::ControlsCursor(GLFWwindow* window, Index viewID)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	if (controls.activeID < 0) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	Index queueID = -1;
	Real queueState = 0.;
	EXUstd::WaitAndLockSemaphore(controls.lock);
	Index i = controls.Find(controls.activeID);
	if (i >= 0 && controls.items[i].type == RendererControls::ControlType::Slider)
	{
		RendererControls::Control& control = controls.items[i];
		Real value = SliderValueAt(control, width, height, x);
		if (value != control.state) { control.state = value; queueID = control.id; queueState = value; }
	}
	bool active = (i >= 0);
	EXUstd::ReleaseSemaphore(controls.lock);
	if (queueID >= 0) { PyQueueRendererControl(queueID, queueState); }
	return active;
}

//! the mouse wheel over a slider changes its value by 1/100 of its range per step, with CTRL by 1/1000; true if it did
bool GlfwRenderer::ControlsScroll(GLFWwindow* window, Index viewID, double yoffset)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	bool ctrl = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
	Index queueID = -1;
	Real queueState = 0.;
	EXUstd::WaitAndLockSemaphore(controls.lock);
	Index i = ControlIndexAt(controls, viewID, width, height, x, y);
	bool used = (i >= 0 && controls.items[i].type == RendererControls::ControlType::Slider);
	if (used)
	{
		RendererControls::Control& control = controls.items[i];
		Real step = (control.minMax[1] - control.minMax[0]) * (ctrl ? 0.001 : 0.01);
		Real value = control.SliderValue(control.SliderPosition() + (step == 0. ? 0. : yoffset * step / (control.minMax[1] - control.minMax[0])));
		if (value != control.state) { control.state = value; queueID = control.id; queueState = value; }
	}
	EXUstd::ReleaseSemaphore(controls.lock);
	if (queueID >= 0) { PyQueueRendererControl(queueID, queueState); }
	if (used) { SetCallBackRefreshSignal(); }
	return used;
}

//! draw the elements of the view in pixels of the frame buffer, the label centered, the background with its alpha value
void GlfwRenderer::DrawControls(GLFWwindow* window, Index viewID, int width, int height)
{
	if (basicVisualizationSystemContainer == nullptr || width <= 0 || height <= 0) { return; }
	RendererControls::ControlList& controls = basicVisualizationSystemContainer->GetRendererControls();
	EXUstd::WaitAndLockSemaphore(controls.lock);
	std::vector<RendererControls::Control> items;
	for (const RendererControls::Control& control : controls.items) { if (control.view == viewID) { items.push_back(control); } }
	EXUstd::ReleaseSemaphore(controls.lock);
	if (items.empty()) { return; }

	glPushAttrib(GL_ENABLE_BIT | GL_TEXTURE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_LINE_BIT);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_LIGHTING);
	glDisable(GL_CULL_FACE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	glOrtho(0.0, width, height, 0.0, -1.0, 1.0); //y down, as the mouse
	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();

	auto Quad = [](float x0, float y0, float x1, float y1)
	{
		glBegin(GL_QUADS);
		glVertex2f(x0, y0); glVertex2f(x1, y0); glVertex2f(x1, y1); glVertex2f(x0, y1);
		glEnd();
	};
	auto Frame = [](float x0, float y0, float x1, float y1)
	{
		glBegin(GL_LINE_LOOP); glVertex2f(x0, y0); glVertex2f(x1, y0); glVertex2f(x1, y1); glVertex2f(x0, y1); glEnd();
	};
	float fontScaling = GetFontScaling(viewID);
	for (const RendererControls::Control& control : items)
	{
		float x0, y0, x1, y1;
		ControlRectangle(control, width, height, x0, y0, x1, y1);
		Float4 back = control.backgroundColor;
		bool isButton = control.type == RendererControls::ControlType::Button;
		float shade = (control.pressed || (isButton && control.toggle && control.state != 0.)) ? 0.75f : 1.f; //pressed or switched on
		glColor4f(shade * back[0], shade * back[1], shade * back[2], back[3]);
		Quad(x0, y0, x1, y1);
		glLineWidth(1.f);
		glColor4f(0.45f * back[0], 0.45f * back[1], 0.45f * back[2], EXUstd::Minimum(1.f, back[3] + 0.2f));
		Frame(x0 + 0.5f, y0 + 0.5f, x1 - 0.5f, y1 - 0.5f);

		float textCenterY = 0.5f * (y0 + y1);
		if (!isButton) //the track and the knob
		{
			float xa, xb, yTrack, knob;
			SliderTrack(x0, y0, x1, y1, xa, xb, yTrack, knob);
			const Float4& c = control.color;
			glColor4f(c[0], c[1], c[2], 0.5f * c[3]);
			glLineWidth(EXUstd::Maximum(1.f, 0.04f * (y1 - y0)));
			glBegin(GL_LINES); glVertex2f(xa, yTrack); glVertex2f(xb, yTrack); glEnd();
			float xk = xa + (float)control.SliderPosition() * (xb - xa);
			float hk = 0.15f * (y1 - y0);
			glColor4f(c[0], c[1], c[2], c[3]);
			Quad(xk - knob, yTrack - hk, xk + knob, yTrack + hk);
			textCenterY = y0 + 0.36f * (y1 - y0);
		}

		STDstring text = RendererControls::Label(control);
		if (text.size())
		{
			float fontPixels = control.fontSize * fontScaling;
			float scale = fontPixels / (float)bitmapFont.fontSize;
			float textWidth = scale * (float)bitmapFont.characterWidth * (float)text.size();
			glPushMatrix(); //the font draws upward from its point, so the y axis is turned for it
			glTranslatef(0.5f * (x0 + x1 - textWidth), textCenterY + 0.35f * fontPixels, 0.f);
			glScalef(1.f, -1.f, 1.f);
			DrawStringWithTextures(text.c_str(), scale, Float3({ 0.f, 0.f, 0.f }), control.color, bitmapFont, charBuffer, bitmapFontListBase, true);
			glPopMatrix();
		}
	}

	glMatrixMode(GL_MODELVIEW);
	glPopMatrix();
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();
	glPopAttrib();
}


//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//the zoom and drag of the scopes while the simulation is idle (#3401): the mouse over the plot area of a scope changes
//the override of its ranges in the render state (RenderState::scopeViews), which BuildScopes draws; after the buttons
//and sliders and before the view

GlfwRenderer::ScopeMouseState GlfwRenderer::scopeMouseStates[MAX_VIEWS_GLFW];

//! the simulation is idle: paused, or no new state for scopeIdleTime seconds; a new state resets the zoom of the scopes
bool GlfwRenderer::ScopesIdle(Index viewID)
{
	if (basicVisualizationSystemContainer == nullptr) { return false; }
	ScopeMouseState& mouse = scopeMouseStates[viewID];
	uint64_t counter = basicVisualizationSystemContainer->StateUpdateCounter();
	double now = EXUstd::GetTimeInSeconds();
	if (counter != mouse.lastCounter) //the simulation continues
	{
		mouse.lastCounter = counter;
		mouse.lastCounterChange = now;
		mouse.dragScope = -1;
		RenderState* state = renderViews.State(viewID);
		for (RenderState::ScopeView& view : state->scopeViews) { view.active = false; }
	}
	return basicVisualizationSystemContainer->SimulationIsPaused() || now - mouse.lastCounterChange > scopeIdleTime;
}

//! the scope whose plot area contains the mouse at (x, y), in pixels of the frame buffer from the top left, or -1
Index GlfwRenderer::ScopeAt(Index viewID, int height, double x, double y)
{
	if (!GetSettingsView(viewID, *visSettings).window.showScopes) { return -1; }
	RenderState* state = renderViews.State(viewID);
	double yb = (double)height - y; //the plot area is from the bottom left
	for (Index j = 0; j < (Index)state->scopeViews.size(); j++)
	{
		const RenderState::ScopeView& view = state->scopeViews[j];
		if (view.drawn && x >= view.box[0] && x <= view.box[2] && yb >= view.box[1] && yb <= view.box[3]) { return j; }
	}
	return -1;
}

//! the settings of scope j of a view
static const VSettingsScope& ScopeSettings(const VSettingsWindow& window, Index j)
{
	return j == 0 ? window.scope0 : (j == 1 ? window.scope1 : window.scope2);
}

//! a left click on a scope while idle starts to drag its lines, a double click resets its ranges; true if it acted
bool GlfwRenderer::ScopesMouseButton(GLFWwindow* window, Index viewID, int button, int action, int mods)
{
	ScopeMouseState& mouse = scopeMouseStates[viewID];
	if (action == GLFW_RELEASE)
	{
		bool dragging = mouse.dragScope >= 0;
		mouse.dragScope = -1;
		return dragging;
	}
	if (action != GLFW_PRESS || button != GLFW_MOUSE_BUTTON_LEFT || !ScopesIdle(viewID)) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	Index j = ScopeAt(viewID, height, x, y);
	if (j < 0) { return false; }
	RenderState::ScopeView& view = renderViews.State(viewID)->scopeViews[j];
	double now = EXUstd::GetTimeInSeconds();
	if (mouse.lastClickScope == j && now - mouse.lastClickTime < 0.4 && std::fabs(x - mouse.lastClickX) < 5. && std::fabs(y - mouse.lastClickY) < 5.)
	{
		view.active = false; //a double click: the ranges of the settings again
		mouse.lastClickScope = -1;
		mouse.dragScope = -1;
		SetCallBackRefreshSignal();
		return true;
	}
	mouse.lastClickScope = j;
	mouse.lastClickTime = now;
	mouse.lastClickX = x;
	mouse.lastClickY = y;
	mouse.dragScope = j;
	mouse.dragRange = view.active ? view.range : view.drawnRange;
	mouse.dragBox = view.box;
	return true;
}

//! the lines of the dragged scope follow the mouse; true while a scope is dragged
bool GlfwRenderer::ScopesCursor(GLFWwindow* window, Index viewID)
{
	ScopeMouseState& mouse = scopeMouseStates[viewID];
	if (mouse.dragScope < 0) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	RenderState::ScopeView& view = renderViews.State(viewID)->scopeViews[mouse.dragScope];
	const std::array<float, 4>& box = mouse.dragBox;
	if (!(box[2] > box[0] && box[3] > box[1])) { return true; }
	if (!view.active && std::fabs(x - mouse.lastClickX) < 2. && std::fabs(y - mouse.lastClickY) < 2.) { return true; } //a click is not a drag
	const std::array<Real, 4>& r = mouse.dragRange;
	Real dx = (x - mouse.lastClickX) / (Real)(box[2] - box[0]) * (r[1] - r[0]);
	Real dy = -(y - mouse.lastClickY) / (Real)(box[3] - box[1]) * (r[3] - r[2]);
	view.range = { r[0] - dx, r[1] - dx, r[2] - dy, r[3] - dy };
	view.settings = ScopePlot::ScopeViewSettings(ScopeSettings(GetSettingsView(viewID, *visSettings).window, mouse.dragScope));
	view.active = true;
	SetCallBackRefreshSignal();
	return true;
}

//! the wheel over a scope while idle zooms about the mouse, with SHIFT only the horizontal axis, with CTRL only the
//! vertical one; true if it acted
bool GlfwRenderer::ScopesScroll(GLFWwindow* window, Index viewID, double yoffset)
{
	if (!ScopesIdle(viewID)) { return false; }
	int width, height;
	GetWindowSize(window, width, height);
	double x, y;
	IconBarMouse(window, width, height, x, y);
	Index j = ScopeAt(viewID, height, x, y);
	if (j < 0) { return false; }
	RenderState::ScopeView& view = renderViews.State(viewID)->scopeViews[j];
	const std::array<float, 4>& box = view.box;
	std::array<Real, 4> r = view.active ? view.range : view.drawnRange;
	bool shift = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
	bool ctrl = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
	Real factor = std::pow(0.85, yoffset); //a step of the wheel up zooms in
	Real xc = r[0] + (x - box[0]) / (Real)(box[2] - box[0]) * (r[1] - r[0]); //the values at the mouse stay where they are
	Real yc = r[2] + ((Real)height - y - box[1]) / (Real)(box[3] - box[1]) * (r[3] - r[2]);
	if (!ctrl) { r[0] = xc + (r[0] - xc) * factor; r[1] = xc + (r[1] - xc) * factor; }
	if (!shift) { r[2] = yc + (r[2] - yc) * factor; r[3] = yc + (r[3] - yc) * factor; }
	if (!(r[1] - r[0] > 1e-12 * (std::fabs(r[0]) + std::fabs(r[1]) + 1e-300) && r[3] - r[2] > 1e-12 * (std::fabs(r[2]) + std::fabs(r[3]) + 1e-300))) { return true; } //at the resolution of the numbers
	view.range = r;
	view.settings = ScopePlot::ScopeViewSettings(ScopeSettings(GetSettingsView(viewID, *visSettings).window, j));
	view.active = true;
	SetCallBackRefreshSignal();
	return true;
}


void GlfwRenderer::DeleteFonts()
{
	glDeleteTextures(bitmapFont.nCharacters*NUMBER_OF_TEXTUREFONT_LISTS, &textureNumberRGBbitmap[0]);
	glDeleteLists(bitmapFontListBase, bitmapFont.nCharacters*NUMBER_OF_TEXTUREFONT_LISTS);
}








#endif //USE_GLFW_GRAPHICS
