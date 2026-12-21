#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The Qt dialog of the GeometryViewer with each installed Qt binding (PySide6, PyQt6, PyQt5), offscreen
#           (QT_QPA_PLATFORM=offscreen) and without the render window, in a child process per binding: the tree of
#           the parts and their faces, a box clicked (show and transparency of a part passed to its faces), several
#           parts set at once, the material column and the material set in the panel, a material added in the
#           materials subdialog, the options of a flexible part in its subdialog, a coupling of a part pair, the
#           bodies text, the explosion and the transparency, the help and the view windows; exudyn.misc.qtCompat takes the binding named by QT_API and keeps one already
#           imported.
#
#           Skipped without netgen; a binding that is not installed (or does not load) is skipped.
#
# Usage:    pytest python/testing/test_geometryDialog.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import json
import os
import subprocess
import sys

import pytest

#the script of the child process: argv[1] the binding, argv[2] the file of the results (json)
script = r'''
import json
import sys
import exudyn as exu
import netgen.occ
import exudyn.geometry as eg
from exudyn.misc import qtCompat
from exudyn.geometry.geometryDialog import GeometryDialog
Qt = qtCompat.Qt
QtWidgets = qtCompat.QtWidgets
result = {'binding': qtCompat.binding}
r, c = 0.01, 0.0002
zAxis = [0, 0, 1]
plate = eg.Box([-0.06, -0.04, -0.03], [0.06, 0.04, -0.02], name='plate')
block = eg.Box([-0.03, -0.03, -0.02], [0.03, 0.03, 0.02], name='block') - eg.Cylinder([0, 0, -0.02], zAxis, r + c, 0.04)
shaft = eg.Cylinder([0, 0, -0.02], zAxis, r, 0.1, name='shaft')
hub = eg.Cylinder([0, 0, 0.05], zAxis, 0.03, 0.02, name='hub') - eg.Cylinder([0, 0, 0.05], zAxis, r, 0.02)
geo = eg.Assembly([plate, block, shaft, hub], name='machine')
desc = eg.ModelDescription(geo, pairOptions={'clearance': 0.0005})
scene = eg.GeometryScene(None, description=desc)
app = qtCompat.Application()
dlg = GeometryDialog(scene)
dlg.timer.stop() #no render window
tree = dlg.tree
result['rows'] = tree.topLevelItemCount()
shaftItem = dlg._partItems[2]
shaftItem.setExpanded(True)
result['faceRows'] = shaftItem.childCount()
#a box clicked: the part not transparent (transparent by default), its faces follow
result['transparent'] = desc.parts[2]['transparent']
shaftItem.setCheckState(2, Qt.CheckState.Unchecked)
result['transparent'] = [result['transparent'], desc.parts[2]['transparent'],
                         shaftItem.child(0).checkState(2) == Qt.CheckState.Unchecked]
#a face hidden by its box
shaftItem.child(0).setCheckState(1, Qt.CheckState.Unchecked)
face = shaftItem.child(0).data(0, Qt.ItemDataRole.UserRole)[2]
result['faceHidden'] = desc.faces[face]['show'] is False
#the part hidden and shown again: its faces follow, the hidden face too
shaftItem.setCheckState(1, Qt.CheckState.Unchecked)
hidden = [shaftItem.child(k).checkState(1) == Qt.CheckState.Unchecked for k in range(shaftItem.childCount())]
shaftItem.setCheckState(1, Qt.CheckState.Checked)
shown = [shaftItem.child(k).checkState(1) == Qt.CheckState.Checked for k in range(shaftItem.childCount())]
result['partShow'] = all(hidden) and all(shown) and 'show' not in desc.faces[face]
#two parts set to ground at once
dlg._partItems[0].setSelected(True)
dlg._partItems[1].setSelected(True)
dlg.panelBody.setCurrentIndex(1 + ['rigid', 'ground', 'ffrf', 'fem'].index('ground'))
dlg.ApplyPanel()
result['ground'] = [p['bodyType'] for p in desc.parts]
#the material column, the material of the hub set in the panel
result['material'] = shaftItem.text(5)
tree.clearSelection()
dlg._partItems[3].setSelected(True)
dlg.panelBody.setCurrentIndex(0)
dlg.panelMaterial.setCurrentIndex(dlg.panelMaterial.findText('Aluminium'))
dlg.ApplyPanel()
result['panelMaterial'] = [desc.parts[3]['material'], dlg._partItems[3].text(5)]
#the materials subdialog: a new material added and given to the hub
w = dlg.Materials(part=3)
rows = w.findChildren(QtWidgets.QTableWidget)[0].rowCount()
for (field, text) in zip(w.findChildren(QtWidgets.QLineEdit), ['elastomer', '1200', '5e7', '0.45']):
    field.setText(text)
next(b for b in w.findChildren(QtWidgets.QPushButton) if b.text() == 'add').click()
result['added'] = [desc.materials.get('elastomer'), desc.parts[3]['material'], dlg.panelMaterial.findText('elastomer') > 0,
                   w.findChildren(QtWidgets.QTableWidget)[0].rowCount() - rows, w.isModal()]
w.close()
#the options subdialog of the shaft as a reduced flexible body
desc.SetPart(2, bodyType='ffrf')
w = dlg.PartOptions(2)
w.findChildren(QtWidgets.QSpinBox)[0].setValue(6)
next(e for e in w.findChildren(QtWidgets.QLineEdit) if e.placeholderText()).setText('0.004') #not that of the spin box
w.findChildren(QtWidgets.QComboBox)[0].setCurrentIndex(0)
w.findChildren(QtWidgets.QDialogButtonBox)[0].button(QtWidgets.QDialogButtonBox.StandardButton.Ok).click()
result['options'] = [desc.parts[2]['options'], w.isVisible()]
desc.SetPart(2, bodyType='rigid')
#the coupling of a part pair
desc.SetCoupling('contact', parts=['plate', 'shaft'])
dlg._FillPairs()
dlg.UpdateBodies()
result['bodies'] = dlg.bodiesText.toPlainText().split('\n')[0]
dlg.explodeSlider.setValue(50)
dlg.explodeBy.setCurrentIndex(1)
dlg.alphaSlider.setValue(10)
result['view'] = [scene.options['explode'], scene.options['explodeBy'], scene.options['transparency']]
dlg.Help()
dlg.ViewOptions()
result['windows'] = [dlg._helpWindow.isVisible(), dlg._viewWindow.isVisible()]
dlg.close()
result['stored'] = desc.view['explode']
json.dump(result, open(sys.argv[2], 'w'))
'''


def HasNetgen():
    try:
        import netgen.occ #noqa: F401
        return True
    except ImportError:
        return False


@pytest.mark.parametrize('binding', ['pyside6', 'pyqt6', 'pyqt5'])
def test_geometryDialog(binding, tmp_path):
    if not HasNetgen():
        pytest.skip('netgen is not installed')
    name = {'pyside6': 'PySide6', 'pyqt6': 'PyQt6', 'pyqt5': 'PyQt5'}[binding]
    check = subprocess.run([sys.executable, '-c', 'from ' + name + ' import QtWidgets'], capture_output=True)
    if check.returncode != 0:
        pytest.skip(name + ' is not installed or does not load here')
    env = dict(os.environ, QT_API=binding, QT_QPA_PLATFORM='offscreen', EXUDYN_SUPPRESS_UI_WINDOW_OPEN='1',
               EXUDYN_OUTPUTDIRECTORY=str(tmp_path))
    resultFile = str(tmp_path / 'result.json')
    p = subprocess.run([sys.executable, '-c', script, name, resultFile], env=env, capture_output=True, text=True,
                       timeout=300)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-2000:]
    result = json.load(open(resultFile))
    assert result['binding'] == name
    assert result['rows'] == 4 and result['faceRows'] == 3
    assert result['transparent'] == [True, False, True] and result['faceHidden'] is True
    assert result['partShow'] is True
    assert result['ground'] == ['ground', 'ground', 'rigid', 'rigid']
    assert result['material'] == 'Steel' and result['panelMaterial'] == ['Aluminium', 'Aluminium']
    assert result['added'] == [{'density': 1200., 'youngsModulus': 5e7, 'poissonsRatio': 0.45}, 'elastomer', True, 1, True]
    assert result['options'] == [{'nModes': 6, 'maxMeshSize': 0.004, 'order': 1}, False]
    assert result['bodies'] == '1 bodies, 1 joints, 2 parts fixed', result['bodies']
    assert result['view'] == [0.5, 'face', 0.1] and result['windows'] == [True, True]
    assert result['stored'] == 0.5


def test_qtCompatKeepsImportedBinding():
    """the binding already imported is used, whatever QT_API says"""
    for name in ('PyQt5', 'PySide6', 'PyQt6'):
        if subprocess.run([sys.executable, '-c', 'from ' + name + ' import QtCore'], capture_output=True).returncode == 0:
            break
    else:
        pytest.skip('no Qt binding is installed')
    other = 'pyqt6' if name != 'PyQt6' else 'pyside6'
    code = 'from ' + name + ' import QtCore\nfrom exudyn.misc import qtCompat\nprint(qtCompat.binding)'
    p = subprocess.run([sys.executable, '-c', code], env=dict(os.environ, QT_API=other), capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    assert p.stdout.strip().split('\n')[-1] == name
