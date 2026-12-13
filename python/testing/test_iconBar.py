#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# test_iconBar - the icons of the icon bar of the render window (#3026)
#
# The icons are drawn by C++ code into 64 x 64 RGBA images when the renderer starts; these tests read the images
# through the internal exudyn._compiledModule._IconBarImages, without a window: every icon is there, in the order
# of the bar and then the images of the second layer (#3592), and draws something that stays inside its square with a
# transparent border. The settings of the bar are visualizationSettings.general.iconBar; the former names in
# visualizationSettings.general forward to them with a DeprecationWarning, once per session (#4143, #4147).
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import warnings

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


def testTheSettingsOfTheBarAndTheirDefaults():
    settings = exu.SystemContainer().visualizationSettings
    bar = settings.general.iconBar
    assert (bar.scaling, bar.foldDistance, bar.timeout, bar.startTime) == (np.float32(0.7), 20., 300, 5000)
    assert not bar.showInImages and settings.interactive.controls.showInImages  #the controls in the images, the icon bar not
    assert settings.view0.window.showIconBar and settings.view3.window.showIconBar  #per view
    #sub-structures of general and interactive, no top-level groups; in the dictionary as well
    assert not hasattr(settings, 'iconBar') and not hasattr(settings, 'controls')
    d = settings.GetDictionary()
    assert 'iconBar' not in d and 'controls' not in d
    assert d['general']['iconBar']['timeout'] == 300 and d['interactive']['controls']['top'] == 0.25
    settings.SetDictionary({'general': {'iconBar': {'timeout': 555}}, 'interactive': {'controls': {'top': 0.5}}})
    assert bar.timeout == 555 and settings.interactive.controls.top == 0.5


def testTheFormerNamesForwardAndWarnOnce():
    #general.iconBarAndControlsInImages forwards to general.iconBar.showInImages only; the controls are in the images by default
    formerNames = [('iconBarScaling', 'scaling', 1.25, 0.5), ('iconBarFoldDistance', 'foldDistance', 35., 0.),
                   ('iconBarTimeout', 'timeout', 1000, 0), ('iconBarStartTime', 'startTime', 0, 10),
                   ('iconBarAndControlsInImages', 'showInImages', True, False)]
    settings = exu.SystemContainer().visualizationSettings
    exu.special.deprecations.Reset()
    for (former, name, value, other) in formerNames:
        count = exu.diagnostics.deprecation.counts.get('visualizationSettings.general.' + former, 0)
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter('always')
            setattr(settings.general, former, value)
            assert getattr(settings.general.iconBar, name) == value, former
            setattr(settings.general.iconBar, name, other)
            assert getattr(settings.general, former) == other, former  #reads the new one
        warned = [str(entry.message) for entry in caught if issubclass(entry.category, DeprecationWarning)]
        assert len(warned) == 1 and 'general.iconBar.' + name in warned[0], (former, warned)  #once per session
        assert exu.diagnostics.deprecation.counts['visualizationSettings.general.' + former] == count + 2, former
    #the dictionary of the settings takes the former names as well
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', DeprecationWarning)
        settings.SetDictionary({'general': {'iconBarTimeout': 777}})
    assert settings.general.iconBar.timeout == 777
