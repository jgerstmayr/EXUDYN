#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN example
#
# Details:  The images of a run to a video (#3403): ExportedImagesLocation gives the directory and the pattern of the
#           images the renderer writes with exportImages.saveImageFileName and saveImageFormat, in
#           exudyn.config.outputDirectory, as the button 'Make mp4' of the SolutionViewer opens the dialog with them;
#           ConvertImages2Video refuses a directory without the first image and a pattern without a number field.
#           With ffmpeg-python and the program ffmpeg, three small PNG frames written here are converted to a video.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-10
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import exudyn as exu
from exudyn.interactive import ExportedImagesLocation, ConvertImages2Video
import importlib.util
import os
import shutil
import struct
import tempfile
import zlib

testIsActive = exu.sys.get('testIsActive', False)

testError = 0
numberOfChecks = 0
def Check(condition, message):
    global testError, numberOfChecks
    numberOfChecks += 1
    if not condition:
        exu.Print('imagesToVideoTest: ' + message)
        testError += 1

def Refused(function, errorType):
    try:
        function()
    except errorType:
        return True
    return False

SC = exu.SystemContainer()
mbs = SC.AddSystem()

#%%+++ where the renderer writes the images, with and without an output directory
outputDirectory = exu.config.outputDirectory #the test runner may set it; restored below
try:
    exu.config.outputDirectory = ''
    SC.visualizationSettings.exportImages.saveImageFileName = 'solution/images/frame'
    Check(ExportedImagesLocation(SC.visualizationSettings) == ['solution/images', 'frame%05d.png'],
          'PNG images in solution/images: ' + str(ExportedImagesLocation(SC.visualizationSettings)))

    SC.visualizationSettings.exportImages.saveImageFormat = 'TGA'
    SC.visualizationSettings.exportImages.saveImageFileName = 'shot'
    Check(ExportedImagesLocation(SC.visualizationSettings) == ['', 'shot%05d.tga'],
          'TGA images in the current directory: ' + str(ExportedImagesLocation(SC.visualizationSettings)))

    exu.config.outputDirectory = 'run17'
    SC.visualizationSettings.exportImages.saveImageFormat = 'PNG'
    SC.visualizationSettings.exportImages.saveImageFileName = 'images/frame'
    Check(ExportedImagesLocation(SC.visualizationSettings) == ['run17/images', 'frame%05d.png'],
          'the output directory: ' + str(ExportedImagesLocation(SC.visualizationSettings)))
finally:
    exu.config.outputDirectory = outputDirectory

#%%+++ what ConvertImages2Video refuses, before it needs ffmpeg
directory = tempfile.mkdtemp(prefix='exudynImagesToVideo')
try:
    Check(Refused(lambda: ConvertImages2Video(workingDir=directory), FileNotFoundError),
          'a directory without images is refused')
    Check(Refused(lambda: ConvertImages2Video(workingDir=directory, inputPattern='frame.png'), ValueError),
          'a pattern without a number field is refused')

    #%%+++ three frames of 16 x 16 pixels to a video, if ffmpeg is there
    def WritePNG(fileName, width, height, rgb):
        """a PNG of one color, written without an image library"""
        row = b'\x00' + bytes(rgb)*width
        def Chunk(kind, data):
            return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff)
        with open(fileName, 'wb') as file:
            file.write(b'\x89PNG\r\n\x1a\n' + Chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
                       + Chunk(b'IDAT', zlib.compress(row*height)) + Chunk(b'IEND', b''))

    for i in range(3):
        WritePNG(os.path.join(directory, 'frame{:05d}.png'.format(i)), 16, 16, [80*i, 100, 200])
    Check(Refused(lambda: ConvertImages2Video(workingDir=directory, startNumber=5), FileNotFoundError),
          'a start frame without image is refused')

    #ffmpeg-python and the program, both optional
    hasFFmpeg = importlib.util.find_spec('ffmpeg') is not None and shutil.which('ffmpeg') is not None
    if hasFFmpeg: #not counted: the result is the same without ffmpeg
        videoFile = ConvertImages2Video(workingDir=directory, outputFile='video.mp4')
        if not (os.path.isfile(videoFile) and os.path.getsize(videoFile) > 0):
            exu.Print('imagesToVideoTest: the video was not written:', videoFile)
            testError += 1
finally:
    shutil.rmtree(directory, ignore_errors=True)

u = numberOfChecks - 10*testError
exu.Print('imagesToVideoTest: errors', testError)
exu.Print('solution of imagesToVideoTest=', u)
exu.sys['testResult'] = u
