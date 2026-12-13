#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The groups the settings dialog opens with: the icons Contour and Display of the icon
#           bar open the dialog of the visualization settings with only their groups expanded
#           (openGroups). The tree is built in a withdrawn tkinter window, which is never shown;
#           without a display the test is skipped.
#
# Usage:    pytest python/testing/test_settingsDialogGroups.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-11-29
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import pytest

import exudyn
import exudyn.misc.GUI as gui


@pytest.fixture(scope='module')
def root():
    try:
        window = gui.tk.Tk()
    except gui.tk.TclError:
        pytest.skip('no display for tkinter')
    window.withdraw()
    yield window
    window.destroy()


def OpenFolders(root, openGroups, treeOpen=True):
    """the dotted paths of the folders the tree of the dialog opens with"""
    frame = gui.TkinterEditDictionaryWithTypeInfo(root, exudyn.VisualizationSettings(), gui.GetComboBoxListsDict(exudyn),
                                                  treeOpen=treeOpen, openGroups=openGroups)
    tree = frame.tree
    folders = []
    def Walk(item):
        for child in tree.get_children(item):
            if tree.get_children(child):
                if tree.item(child, 'open'):
                    folders.append(frame.ItemPath(child))
                Walk(child)
    Walk('')
    frame.destroy()
    return folders


def testTheContourIconOpensOnlyTheContourGroup(root):
    assert OpenFolders(root, ['contour']) == ['contour']


def testTheDisplayIconOpensCameraSceneAndWindowOfItsView(root):
    assert OpenFolders(root, ['view1.camera', 'view1.scene', 'view1.window']) == [
        'view1', 'view1.camera', 'view1.scene', 'view1.window']


def testWithoutGroupsTheTreeOpensAsBefore(root):
    folders = OpenFolders(root, None)
    assert 'contour' in folders and 'general' in folders
