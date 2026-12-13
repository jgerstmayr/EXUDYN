#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# test_iconBar - the icons of the icon bar of the render window (#3026)
#
# The icons are drawn by C++ code into 64 x 64 RGBA images when the renderer starts; these tests read the images
# through the internal exudyn._compiledModule._IconBarImages, without a window: every icon is there, in the order
# of the bar and then the images of the second layer (#3592), and draws something that stays inside its square with a
# transparent border.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np

import exudyn as exu

order = ['quit', 'zoomAll', 'zoomRegion', 'view', 'ruler', 'mouseCoordinates', 'display', 'contour',
         'contourComponent', 'updateSpeed', 'nodes', 'bodies', 'connectors', 'markers', 'loads', 'sensors', 'scope',
         'settings', 'config0', 'config1', 'config2', 'config3',
         #the second layer of view and display; label carries the text of the choices of the contour icons (#3593)
         'viewPlane', 'viewIsometric', 'lines', 'edges', 'faces', 'transparency', 'shadow', 'label']


def testTheIconsAreThoseOfTheBarInItsOrder():
    names = [name for (name, image) in exu._compiledModule._IconBarImages()]
    assert names == order


def testEveryIconDrawsInsideItsSquare():
    for (name, image) in exu._compiledModule._IconBarImages():
        assert image.shape == (64, 64, 4) and image.dtype == np.uint8, name
        alpha = image[:, :, 3].astype(float)/255
        covered = np.mean(alpha > 0.5)
        maxCovered = 0.97 if name.startswith('config') or name == 'label' else 0.7    #buttons (#3044)
        assert 0.03 < covered < maxCovered, (name, covered)  #something, but not a filled square
        border = np.concatenate([alpha[0, :], alpha[-1, :], alpha[:, 0], alpha[:, -1]])
        assert border.max() < 0.6, (name, border.max())     #nothing cut at the border of the square


def testTheIconsDiffer():
    images = [image for (name, image) in exu._compiledModule._IconBarImages()]
    #the four stored configurations have the same picture (#3043); their numbers are written over them by the bar
    distinct = {image.tobytes() for image in images}
    assert len(distinct) == len(images) - 3
