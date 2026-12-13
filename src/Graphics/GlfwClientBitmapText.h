/** ***********************************************************************************************
* @class        GlfwClientText
* @brief        Link to 2D Text drawing library
*
* @author       Gerstmayr Johannes (Original implementation / Maintainer / Prompting)
* @AI-use       Modified by Anthropic Claude Code
* @date         2019-05-24 (generated)
*
* @copyright    This file is part of Exudyn. Exudyn is free software: you can redistribute it and/or modify it under the terms of the Exudyn license. See "LICENSE.txt" for more details.
* @note         Bug reports, support and further information:
                - email: johannes.gerstmayr@uibk.ac.at
                - weblink: https://github.com/jgerstmayr/EXUDYN
                
************************************************************************************************ */
#ifndef GLFWCLIENTBITMAPTEXT__H
#define GLFWCLIENTBITMAPTEXT__H

#include "Utilities/ReleaseAssert.h"
#include "Utilities/BasicDefinitions.h"


typedef unsigned int guint; //unsigned int used for graphics module
typedef unsigned char gchar; //unsigned char used for graphics module

//this class is used to set up scaled fonts; this avoids including lots of font libraries
class BitmapFont
{
public:
	bool toBeDeleted;					//!< set this flag such that delete operator deletes bitmap
	guint nCharacters;			//!< number of characters in bitmap
	guint characterOffset;		//!< offset for first character (e.g., index 0 == char(32) ) 
	guint fontSize;				//!< underlying font size
	guint characterWidth;		//!< width of one character in pixel
	guint characterHeight;		//!< height of one character in pixel
	guint characterBytes;		//!< number of bytes per character
	guint characterByteWidth;	//!< width in bytes
	gchar* openGLBitmap;		//!< black/white bitmap stored for all characters; size=characterBytes*nCharacters; every byte stores 8 pixels

public:
	BitmapFont() : toBeDeleted(false), nCharacters(0), characterOffset(0), fontSize(1), characterWidth(1), characterHeight(1), characterBytes(0), characterByteWidth(1), openGLBitmap(NULL) { ; }
	BitmapFont(guint fontSizeInit, guint nCharactersInit, guint characterOffsetInit,
		guint characterWidthInit, guint characterHeightInit,
		guint characterByteWidthInit, guint characterBytesInit, gchar* bitmap)
	{
		fontSize = fontSizeInit;
		nCharacters = nCharactersInit;
		characterOffset = characterOffsetInit;
		characterWidth = characterWidthInit;
		characterHeight = characterHeightInit;
		characterByteWidth = characterByteWidthInit;
		characterBytes = characterBytesInit;
		openGLBitmap = bitmap;
		toBeDeleted = false;
	}

	//! erase bitmaps which are created with new
	~BitmapFont()
	{
		DeleteBitmap();
	}

	void DeleteBitmap() 
	{
		if (toBeDeleted)
		{
			delete[] openGLBitmap;
		}
	}

	gchar* GetCharacterBitmap(guint iChar) 
	{
		return &openGLBitmap[iChar * characterBytes];
	}

	//! get a new BitmapFont instance with a newly created bitmap set
	//! alternatives using glDrawPixels are slow or complicated and unsure to work on different platforms
	BitmapFont GetScaledFont(guint newFontSize)
	{
		if (newFontSize > 256)
		{
			newFontSize = 256; //this leads already to 15Mpixels to store for 1 font
		}
		float fact = (float)newFontSize / (float)fontSize;
		guint hNew = (guint)(fact*characterHeight);
		guint wNew = (guint)(fact*characterWidth);

		//guint hNew = newFontSize;
		//float fact = (float)hNew / (float)characterHeight;
		//guint wNew = (guint)(fact*characterWidth);

		BitmapFont newFont;
		newFont.fontSize = newFontSize;
		newFont.nCharacters = nCharacters;
		newFont.characterOffset = characterOffset;

		newFont.characterWidth = wNew;
		newFont.characterHeight = hNew;
		newFont.characterByteWidth = wNew/8;
		if (wNew % 8 != 0) { newFont.characterByteWidth++; } //add another byte for last bits if they exist

		newFont.characterBytes = newFont.characterByteWidth * hNew;
		gchar* bitmap = new gchar[newFont.characterBytes * nCharacters];
		newFont.openGLBitmap = bitmap;
		newFont.toBeDeleted = false; //set this to true in the returned font object!

		//now copy scaled pixels:
		for (guint iChar = 0; iChar < newFont.nCharacters; iChar++)
		{
			for (guint yNew = 0; yNew < newFont.characterHeight; yNew++)
			{
				for (guint xNew = 0; xNew < newFont.characterWidth; xNew++)
				{
					guint x = (guint)(xNew/fact);
					guint y = (guint)(yNew/fact);
					if (x >= characterWidth) { x = characterWidth - 1; }
					if (y >= characterHeight) { y = characterHeight - 1; }
					if (fact > 1 && x < characterWidth-1 && y < characterHeight-1)
					{
						guint pix = 0;
						if ((GetPixel(iChar, x, y) + 
							GetPixel(iChar, (guint)((xNew+1) / fact), y) +
							GetPixel(iChar, x, (guint)((yNew+1) / fact)) +
							GetPixel(iChar, (guint)((xNew + 1) / fact), (guint)((yNew + 1) / fact))) > 1)
						{
							pix = 1;
						}
						newFont.SetPixel(iChar, xNew, yNew, pix);
					}
					else
					{
						newFont.SetPixel(iChar, xNew, yNew, GetPixel(iChar, x, y));
					}
				}
			}
		}
		return newFont;
	}

	guint GetGrayPixel(guint iChar, guint x, guint y)
	{
		const Index subpixels = 3;
		const Index offset = subpixels / 2+1;
		Index w = characterWidth; 
		Index h = characterHeight;
		Index color = 0;
		const Index kernel[3][3] = {
				{ 1, 2, 1 },
				{ 2, 4, 2 },
				{ 1, 2, 1 }
		};
		const Index kernelSum = 16;

		for (Index subx = 0; subx < subpixels; subx++)
		{
			if (EXUstd::IndexIsInRange((Index)x + subx - offset, 0, w))
			{
				for (Index suby = 0; suby < subpixels; suby++)
				{
					if (EXUstd::IndexIsInRange((Index)y + suby - offset, 0, h))
					{
						color += kernel[subx][suby] * GetPixel(iChar, 
							(guint)((Index)x + subx - offset), 
							(guint)((Index)y + suby - offset) ) * 255;
					}
				}
			}
		}
		return color / (kernelSum);
	}

	//! get new RGB image for opengl texture2D for given character (needs to be deleted hereafter)
    //! transparent flag gives only transparent background, transparent=false always gives background
	gchar* GetRGBAFontCharacter(guint iChar, bool transparent=true)
	{
		const int colorSize = 4; //RGBA
		gchar* font;
		guint w = characterByteWidth * 8; //make multiple of 8 (problems with overlapping area?)
		//guint w = characterWidth; 
		guint h = characterHeight;
		font = new gchar[w*h * colorSize]; //RGB bytes

		for (guint y = 0; y < h; y++)
		{
			for (guint x = 0; x < w; x++)
			{
                //gchar b = GetPixel(iChar, x, y) * 255;
				gchar b = GetGrayPixel(iChar, x, y); //subpixel-smoothing; includes 255
                gchar binv = (255 - b);

                if (transparent)
                {
                    font[y*w * colorSize + x * colorSize + 0] = 255; //all color white ==> text color will be added; 
                    font[y*w * colorSize + x * colorSize + 1] = 255;
                    font[y*w * colorSize + x * colorSize + 2] = 255;
                    font[y*w * colorSize + x * colorSize + 3] = 255 - binv; //transparent only for background; character is all (white*textColor)/256
                }
                else
                {
                    //this works, but then the text color may not be black (color of texture is multiplied with glColor!)
                    font[y*w * colorSize + x * colorSize + 0] = 255 - b; //all color white ==> text color will be added; 
                    font[y*w * colorSize + x * colorSize + 1] = 255 - b;
                    font[y*w * colorSize + x * colorSize + 2] = 255 - b;
                    font[y*w * colorSize + x * colorSize + 3] = 255; //not transparent for character and background!
                }
            }
		}
		return font;
	}

	//! get pixel of current bitmap for char iChar at position x/y
	guint GetPixel(guint iChar, guint x, guint y) const
	{
		guint rv = 0;
		guint bitIndex = x % 8;
		guint bitNumber = 1 << bitIndex;

		guint byteIndex = x / 8;
		guint offset = iChar * characterBytes + y * characterByteWidth + byteIndex;

		if ((x < characterWidth) && ((openGLBitmap[offset] & bitNumber) != 0)) { rv = 1; }
		//if (openGLBitmap[offset] & bitNumber) { rv = 1; }
		return rv;
	}

	//! set pixel of current bitmap for char iChar at position x/y, value = 0/1
	void SetPixel(guint iChar, guint x, guint y, guint value)
	{
		guint bitIndex = x % 8;
		guint bitNumber = 1 << bitIndex;

		guint byteIndex = x / 8;
		guint offset = iChar * characterBytes + y * characterByteWidth + byteIndex;

		if (value)
		{
			openGLBitmap[offset] |= bitNumber;
		}
		else
		{
			openGLBitmap[offset] &= 255-bitNumber;
		}
	}

	//! the rows of the glyph of character iChar, counted from the bottom of its cell: the lowest row with a pixel and
	//! the row above the highest one; [0, 0] for an empty character
	void GlyphRows(guint iChar, guint& rowBottom, guint& rowTop) const
	{
		rowBottom = 0; rowTop = 0;
		bool found = false;
		for (guint y = 0; y < characterHeight; y++)
		{
			for (guint x = 0; x < characterWidth; x++)
			{
				if (GetPixel(iChar, x, y))
				{
					if (!found) { rowBottom = y; found = true; }
					rowTop = y + 1;
					break;
				}
			}
		}
	}

	//! return a unicode char converted from UTF8 character encoding
	//! updatedIndex jumps to next UTF8 char position after readout
	//! returns 0xBF (inverted '?') if character cannot be converted to unicode
	//! returns 0xA1 (inverted '!') if error occurs
	//! take care: char is signed and conversion to unsigned int yields something like 0xFFFFFFxx for chars >= 0x80
	gchar GetUnicodeCharacterFromUTF8(const char* text, guint& updatedIndex)
	{
		gchar ci0 = (gchar)(text[updatedIndex]); //first character

		//use UTF-8 encoding: https://de.wikipedia.org/wiki/UTF-8
		//accept unicode characters: https://www.utf8-chartable.de/unicode-utf8-table.pl?unicodeinhtml=dec&htmlent=1
		if (ci0 < 0x80)
		{
			updatedIndex++;
			return ci0;
		}
		else
		{
			gchar ci; //unicode character which is returned
			guint sequenceLen = 0;

			if ((ci0 & (0x80 + 0x40 + 0x20 + 0x10 + 0x08)) == 0xF0) //start of 4-byte sequence: 11110xxx ...
			{
				sequenceLen = 4;
			}
			else if ((ci0 & (0x80 + 0x40 + 0x20 + 0x10)) == 0xE0) //start of 3-byte sequence: 1110xxxx ...
			{
				sequenceLen = 3;
				//std::cout << "start of 3-byte-UTF8\n";
			}
			else if ((ci0 & (0x80 + 0x40 + 0x20)) == 0xC0) //start of 2-byte sequence: 110xxxxx ...
			{
				sequenceLen = 2;
				//std::cout << "start of 2-byte-UTF8\n";
			}
			else //probably a unicode character encoding; simply do not show this!
			{ 
				updatedIndex++; 
				//std::cout << "not expected:" << (guint)ci0 << "\n";
				return ' '; //space; dont show
			} //not expected; return inverted ! and increment

			bool ok = true; //check if zero occurs (which is wrong, but could happen in some weird encodings)
			for (guint i = 1; i < sequenceLen; i++)
			{
				if (text[updatedIndex + i] == 0) { ok = false; }
			}

			if (!ok) { return 0; } //if zero occurs, string ends
			else
			{
				gchar ci1 = (gchar)(text[updatedIndex+1]); //second character (must exist at this point)

				ci = 127; //return inverted ? if character cannot be converted to internal UTF-8 representation
				if (sequenceLen == 2)
				{
					if (ci0 == 0xCE && ci1 == 0x93) { ci = 128; } //upper case Greek Gamma
					else if (ci0 == 0xCE && ci1 == 0x94) { ci = 129; } //
					else if (ci0 == 0xCE && ci1 == 0x98) { ci = 130; } //
					else if (ci0 == 0xCE && ci1 == 0x9B) { ci = 131; } //
					else if (ci0 == 0xCE && ci1 == 0x9E) { ci = 132; } //
					else if (ci0 == 0xCE && ci1 == 0xA0) { ci = 133; } //
					else if (ci0 == 0xCE && ci1 == 0xA3) { ci = 134; } //
					else if (ci0 == 0xCE && ci1 == 0xA6) { ci = 135; } //
					else if (ci0 == 0xCE && ci1 == 0xA8) { ci = 136; } //
					else if (ci0 == 0xCE && ci1 == 0xA9) { ci = 137; } //
					else if (ci0 == 0xCE && ci1 == 0xB1) { ci = 138; } //lower case Greek alpha
					else if (ci0 == 0xCE && ci1 == 0xB2) { ci = 139; } //
					else if (ci0 == 0xCE && ci1 == 0xB3) { ci = 140; } //
					else if (ci0 == 0xCE && ci1 == 0xB4) { ci = 141; } //
					else if (ci0 == 0xCE && ci1 == 0xB5) { ci = 142; } //
					else if (ci0 == 0xCE && ci1 == 0xB6) { ci = 143; } //
					else if (ci0 == 0xCE && ci1 == 0xB7) { ci = 144; } //
					else if (ci0 == 0xCE && ci1 == 0xB8) { ci = 145; } //
					else if (ci0 == 0xCE && ci1 == 0xB9) { ci = 146; } //
					else if (ci0 == 0xCE && ci1 == 0xBA) { ci = 147; } //
					else if (ci0 == 0xCE && ci1 == 0xBB) { ci = 148; } //
					else if (ci0 == 0xCE && ci1 == 0xBC) { ci = 149; } //
					else if (ci0 == 0xCE && ci1 == 0xBD) { ci = 150; } //
					else if (ci0 == 0xCE && ci1 == 0xBE) { ci = 151; } //
					else if (ci0 == 0xCE && ci1 == 0xBF) { ci = 152; } //
					else if (ci0 == 0xCF && ci1 == 0x80) { ci = 153; } //
					else if (ci0 == 0xCF && ci1 == 0x81) { ci = 154; } //
					else if (ci0 == 0xCF && ci1 == 0x83) { ci = 155; } //
					else if (ci0 == 0xCF && ci1 == 0x84) { ci = 156; } //
					else if (ci0 == 0xCF && ci1 == 0x85) { ci = 157; } //
					else if (ci0 == 0xCF && ci1 == 0x86) { ci = 158; } //
					else if (ci0 == 0xCF && ci1 == 0x87) { ci = 159; } //
					else if (ci0 == 0xCF && ci1 == 0x88) { ci = 160; } //
					else if (ci0 == 0xCF && ci1 == 0x89) { ci = 161; } //
					else if (ci0 == 0xCF && ci1 == 0x95) { ci = 162; } //
					else if (ci0 == 0xCF && ci1 == 0xB5) { ci = 163; } //end lower case greek
					else if (ci0 == 0xC2 && ci1 == 0xB9) { ci = 175; } //^1
					else if (ci0 == 0xC2 && ci1 == 0xB2) { ci = 176; } //^2
					else if (ci0 == 0xC2 && ci1 == 0xB3) { ci = 177; } //^3
					else if (ci0 == 0xC2 && ci1 == 0xB5) { ci = 149; } //µ (alternative, directly from keyboard)
					else if (ci0 == 0xC2 && ci1 == 0xB0) { ci = 174; } //° (use ^0 as ° is not any more available since 1.10.11!)
					else if (ci0 == 0xC2 && ci1 == 0xB7) { ci = 215; } //mult (x or .); currently only x available!
					else if (ci0 == 0xC2 && ci1 == 0x97) { ci = 215; } //mult (x or .); currently only x available!
					else if (ci0 == 0xC2 && ci1 == 0xBF) { ci = 127; } //inverted/framed ?

					//these characters are now used by indices and greek letters and not available any more!
					//else if (ci0 == 0xC2 && ci1 >= 0xA0 && ci1 <= 0xBF)
					//{
					//	ci = ci1; //second char directly maps to unicode character
					//}
					else if (ci0 == 0xC3 && ci1 >= 0x80 && ci1 <= 0xBF)
					{
						ci = ci1 + 0x40; //second char maps to unicode character + 0x40: 0x80 -> 0xC0
					}
				}
				else if (sequenceLen == 3)
				{
					gchar ci2 = (gchar)(text[updatedIndex + 2]); //third character (must exist at this point)

					if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x80) { ci = 164; } //_0
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x81) { ci = 165; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x82) { ci = 166; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x83) { ci = 167; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x84) { ci = 168; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x85) { ci = 169; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x86) { ci = 170; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x87) { ci = 171; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x88) { ci = 172; } //
					else if (ci0 == 0xE2 && ci1 == 0x82 && ci2 == 0x89) { ci = 173; } //_9
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB0) { ci = 174; } //^0
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB4) { ci = 178; } //^4
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB5) { ci = 179; } //
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB6) { ci = 180; } //
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB7) { ci = 181; } //
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB8) { ci = 182; } //
					else if (ci0 == 0xE2 && ci1 == 0x81 && ci2 == 0xB9) { ci = 183; } //^9
					else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0x82) { ci = 184; } //partial
					else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0xAB) { ci = 185; } //int
					else if (ci0 == 0xE2 && ci1 == 0x99 && ci2 == 0xA5) { ci = 186; } //heart
					else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0x9A) { ci = 187; } //sqrt
					else if (ci0 == 0xE2 && ci1 == 0x89 && ci2 == 0x88) { ci = 188; } //approx
					else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0x9E) { ci = 189; } //infinity

					else if (ci0 == 0xC2 && ci1 == 0x98 && ci2 == 0xBA) { ci = 190; } //smiley
					else if (ci0 == 0xC2 && ci1 == 0x98 && ci2 == 0xB9) { ci = 191; } //frowney #not verified
					else if (ci0 == 0xE2 && ci1 == 0x98 && ci2 == 0xB9) { ci = 191; } //frowney 

					//if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0x82) { ci = 128; } //partial
					//else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0xAB) { ci = 129; } //int
					//else if (ci0 == 0xE2 && ci1 == 0x99 && ci2 == 0xA5) { ci = 137; } //like
					//else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0x9A) { ci = 139; } //sqrt
					//else if (ci0 == 0xE2 && ci1 == 0x89 && ci2 == 0x88) { ci = 140; } //approx
					//else if (ci0 == 0xE2 && ci1 == 0x88 && ci2 == 0x9E) { ci = 143; } //infinity
				}
				else if (sequenceLen == 4)
				{
					gchar ci2 = (gchar)(text[updatedIndex + 2]); //third character (must exist at this point)
					gchar ci3 = (gchar)(text[updatedIndex + 3]); //fourth character (must exist at this point)
					if      (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x99 && ci3 == 0x82) { ci = 190; } //smiley
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x98 && ci3 == 0x80) { ci = 190; } //smiley
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x98 && ci3 == 0x86) { ci = 190; } //smiley
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x98 && ci3 == 0x8A) { ci = 190; } //smiley
					
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x98 && ci3 == 0x92) { ci = 191; } //frowney
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x99 && ci3 == 0x81) { ci = 191; } //frowney
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x98 && ci3 == 0x9E) { ci = 191; } //frowney
					else if (ci0 == 0xF0 && ci1 == 0x9F && ci2 == 0x98 && ci3 == 0x9F) { ci = 191; } //frowney
					}
				//if (ci == 0xBF) {std::cout << "unknown:" << (guint)ci0 << "\n";}
			}
			updatedIndex += sequenceLen;
			return ci;
		}
	}

	//! function draws string as bitmap text, using the internal bitmap font
	void DrawString(const char* text, const Float3& p, const Float4& color)
	{
#ifdef USE_GLFW_GRAPHICS
		glColor4f(color[0], color[1], color[2], color[3]);  /* white */
		glRasterPos3f(p[0], p[1], p[2]);

		glPixelStorei(GL_UNPACK_LSB_FIRST, GL_TRUE);
		glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

		//GLsizei w = characterWidth;
		//GLsizei h = characterHeight;

		//Draws the bitmap specified by bitmap, which is a pointer to the bitmap image.
		//The origin of the bitmap is placed at the current raster position.If the current raster position is invalid, nothing is drawn, and the raster position remains invalid.
		//The width and height arguments indicate the width and height, in pixels, of the bitmap.
		//The width need not be a multiple of 8, although the data is stored in unsigned characters of 8 bits each. 
		//(In the F example, it wouldn't matter if there were garbage bits in the data beyond the tenth bit; since glBitmap() was called with a width of 10, only 10 bits of the row are rendered.) 
		//Use xorig and yorig to define the origin of the bitmap (positive values move the origin up and to the right of the raster position; 
		//negative values move it down and to the left); 
		//xbi and ybi indicate the x and y increments that are added to the raster position after the bitmap is rasterized (see Figure 8-2).
		
		//guint i = 0;
		guint lineNumber = 0; //for several lines of text
		guint columnNumber = 0;
		//std::string ss(text);
		//std::cout << ss << "\n";
		
		guint updatedIndex = 0;
		guint cUnicode = (guint)GetUnicodeCharacterFromUTF8(text, updatedIndex);
		while (cUnicode != 0)
		{
			//use UTF-8 encoding: https://de.wikipedia.org/wiki/UTF-8
			//accept unicode characters: https://www.utf8-chartable.de/unicode-utf8-table.pl?unicodeinhtml=dec&htmlent=1
			//unsigned char c = text[i];
			//guint ci = (guint)c;
			if (cUnicode != '\n')
			{
				//std::cout << c << ":" << ci << "\n";
				if (cUnicode >= characterOffset && cUnicode < nCharacters + characterOffset) //do not print control characters ...
				{
					glBitmap(characterWidth, characterHeight, 
						-(GLfloat)(columnNumber*characterWidth), (GLfloat)(lineNumber*characterHeight),
						(GLfloat)(characterWidth)*0, 0, GetCharacterBitmap(cUnicode - characterOffset)); // &bitmapFont.openGLBitmap[ii*bitmapFont.characterBytes]);
				}
				columnNumber++;
			}
			else 
			{ 
				lineNumber++; columnNumber = 0; 
			}
			//i++;
			cUnicode = GetUnicodeCharacterFromUTF8(text, updatedIndex);
		}
#endif // USE_GLFW_GRAPHICS
	}
};


#endif //include once
