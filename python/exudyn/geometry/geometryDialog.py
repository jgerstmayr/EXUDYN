#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The Qt dialog of the GeometryViewer: the parts as a tree with their faces (show, transparent, color, body
#           type, material, role), several rows set at once in a panel, the options of a flexible part and the
#           materials in subdialogs, the contact pairs grouped by part pair with their couplings, the bodies the model
#           would have, the options of the view, a help window, and the model description loaded, saved and printed;
#           the render window served by a timer of the dialog.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-21
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import numpy as np

import exudyn
from exudyn.misc.qtCompat import QtCore, QtGui, QtWidgets, Qt, Application, Exec, ShowHelp, ScaleFont
from exudyn.geometry.geometryCore import Selection, _pairCouplings
from exudyn.geometry.modelDescription import ModelDescription, namedColors, bodyTypes, faceRoles
from exudyn.geometry.multibodyModel import _bodyOptions

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'GeometryDialog', 'RunDialog',
    ]

#the columns of the tree of the parts
_cName, _cShow, _cTransparent, _cColor, _cBody, _cMaterial, _cRole = range(7)
_partHeadings = ['part / face', 'show', 'transp.', 'color', 'body', 'material', 'role / name']
_role = Qt.ItemDataRole.UserRole

_helpText = """# GeometryViewer

The viewer shows the parts of a geometry in the render window and lets you check and describe them: which parts
are fixed, which are rigid bodies, how they are coupled, which faces have a name and a role for a FEM model. What
you set here is the **model description**, which `CreateMultibodyModel(mbs, geo, description=...)` builds.

## The tree of the parts

- A row per **part** (a part of the STEP structure, or a solid); open it (the arrow) for its **faces**.
- **show**, **transp.**: click the box. On a part row it acts on the part and its faces, on a face row on that face only.
- **color**: click the cell for the named colors, or *other...* for any color; *part color* gives a face the color
  of its part again.
- **body**: click the cell - *rigid* (a rigid body), *ground* (fixed), *ffrf* (a reduced flexible body) or *fem*
  (nonlinear finite elements), meshed by netgen; its faces with a role become the interfaces of the joints.
  *options...* in the same menu, or in the menu of the right mouse button on a part: the options of a flexible part -
  **modes** (ffrf: the eigenmodes beside the static modes of the interfaces), **mesh size** (the largest element in
  meters; empty: a tenth of the diagonal of the part), **order** (1: Tet4, 2: Tet10).
- **material**: click the cell for the materials - the standard materials (Steel, Aluminium, ABS, ...) and those
  added; a rigid part takes its density, a flexible part also Young's modulus and Poisson's ratio. *new...* in the
  menu, or **materials...** below, lists them and adds a material.
- **role / name** of a face: click for the FEM role (RBE2, RBE3, FlexibleIE, fixed, load); the name is set in the
  panel below.
- **Several rows**: select them with CTRL or SHIFT and set them at once in the panel **selected**.
- **filter**: shows the parts whose name contains the text (wildcards * and ? allowed).

## The render window

- **Double click** on a part selects its row; the face under the mouse is selected in the tree and described
  below.
- The rows selected in the tree are drawn in the highlight color.
- The keys of the render window: press **H** in it.

## The contact pairs

- A row per **pair of parts** with the number and kinds of their touching faces; open it for the single pairs.
- **coupling**: click the cell. *tie* joins the two parts into one body, *revolute* and *spherical* become joints,
  *contact* is not modeled. A coupling set on a part pair acts on all its pairs.
- Below the pairs: the bodies and joints the model would have, updated at each change.

## The view

- **explode**, **by part / by face**: moves the parts (or also the faces of each part) apart.
- **view...**: the transparency, edges, names, the tessellation, the background.

## The model description

- **save...** writes it as JSON (beside the script, so that the script reads it again with
  `eg.ModelDescription.Load(file, geo)`); **load...** continues one.
- **print** prints the description and the lines of a script that make it.
"""


def _ColorIcon(rgb, size=14):
    pixmap = QtGui.QPixmap(size, size)
    pixmap.fill(QtGui.QColor.fromRgbF(float(rgb[0]), float(rgb[1]), float(rgb[2])))
    return QtGui.QIcon(pixmap)


def _ColorText(rgb):
    for (name, c) in namedColors.items():
        if np.allclose(list(rgb[:3]), c, atol=1e-3):
            return name
    return '%.2f %.2f %.2f' % tuple(rgb[:3])


class GeometryDialog(QtWidgets.QWidget):
    """the dialog of the GeometryViewer for a GeometryScene; see GeometryViewer"""

    def __init__(self, scene, title='', fileName=None, pollEvents=True):
        super().__init__()
        ScaleFont(self, scene.SC.visualizationSettings.dialogs.fontScaling) #before the widgets, which measure it
        self.scene = scene
        self.desc = scene.description
        self.fileName = fileName
        self.pollEvents = pollEvents
        self.closed = False
        self._updating = False #True while the dialog writes its own rows
        self._helpWindow = None
        self.setWindowTitle(title or 'GeometryViewer: ' + ', '.join(g.name or 'geometry' for g in scene.geometries))
        layout = QtWidgets.QVBoxLayout(self)

        #the bar of the view
        bar = QtWidgets.QHBoxLayout()
        layout.addLayout(bar)
        bar.addWidget(QtWidgets.QLabel('explode'))
        self.explodeSlider = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.explodeSlider.setRange(0, 200)
        self.explodeSlider.setValue(int(round(100*scene.options['explode'])))
        self.explodeSlider.valueChanged.connect(self.SetExplode)
        bar.addWidget(self.explodeSlider, 2)
        self.explodeBy = QtWidgets.QComboBox()
        self.explodeBy.addItems(['by part', 'by face'])
        self.explodeBy.setCurrentIndex(1 if scene.options['explodeBy'] == 'face' else 0)
        self.explodeBy.currentIndexChanged.connect(self.SetExplode)
        bar.addWidget(self.explodeBy)
        bar.addWidget(QtWidgets.QLabel('transparency'))
        self.alphaSlider = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.alphaSlider.setRange(2, 90)
        self.alphaSlider.setValue(int(round(100*scene.options['transparency'])))
        self.alphaSlider.setToolTip('the opacity of the transparent parts and faces')
        self.alphaSlider.valueChanged.connect(self.SetTransparency)
        #the sliders sized by the font: a QApplication without the display scaling of Qt5 (made by a console such as
        #Spyder) draws their handles in pixels of 96 dpi
        h = self.fontMetrics().height()
        for slider in (self.explodeSlider, self.alphaSlider):
            slider.setStyleSheet('QSlider::groove:horizontal {height: %dpx; background: #c8c8c8; border-radius: %dpx;}'
                                 'QSlider::handle:horizontal {width: %dpx; margin: -%dpx 0; background: #0078d7; '
                                 'border-radius: %dpx;}' % (max(2, h//5), max(1, h//10), max(8, (2*h)//3), max(3, h//4), max(2, h//6)))
        bar.addWidget(self.alphaSlider, 1)
        viewButton = QtWidgets.QPushButton('view...')
        viewButton.clicked.connect(self.ViewOptions)
        bar.addWidget(viewButton)
        helpButton = QtWidgets.QPushButton('?', self) #with the font of the dialog, which its width measures
        helpButton.setToolTip('what the rows, columns and clicks do')
        helpButton.setFixedWidth(helpButton.fontMetrics().horizontalAdvance('?')*4)
        helpButton.clicked.connect(self.Help)
        bar.addWidget(helpButton)

        splitter = QtWidgets.QSplitter(Qt.Orientation.Vertical)
        layout.addWidget(splitter, 1)
        self.tabs = QtWidgets.QTabWidget()
        splitter.addWidget(self.tabs)

        #the tree of the parts
        partsPage = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(partsPage)
        pl.setContentsMargins(2, 2, 2, 2)
        self.filter = QtWidgets.QLineEdit()
        self.filter.setPlaceholderText('filter the parts by name (* and ? allowed)')
        self.filter.textChanged.connect(self.Filter)
        pl.addWidget(self.filter)
        self.tree = QtWidgets.QTreeWidget()
        self.tree.setColumnCount(len(_partHeadings))
        self.tree.setHeaderLabels(_partHeadings)
        self.tree.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.ExtendedSelection)
        self.tree.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.DoubleClicked)
        self.tree.setUniformRowHeights(True)
        if self.desc is None:
            self.tree.setColumnHidden(_cBody, True)
            self.tree.setColumnHidden(_cMaterial, True)
        pl.addWidget(self.tree)
        self.tabs.addTab(partsPage, 'parts (' + str(len(scene.parts)) + ')')
        self._partItems = []
        for (i, p) in enumerate(scene.parts):
            item = QtWidgets.QTreeWidgetItem([p['name']])
            item.setData(_cName, _role, ('part', i))
            item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable | Qt.ItemFlag.ItemIsEditable)
            if len(p['faces']) > 1 or scene.partsMode != 'faces':
                item.addChild(QtWidgets.QTreeWidgetItem(['...'])) #filled when the part is opened
            self._partItems.append(item)
            self._PartRow(i)
        self.tree.addTopLevelItems(self._partItems)
        self.tree.itemExpanded.connect(self.Expanded)
        self.tree.itemClicked.connect(self.Clicked)
        self.tree.itemChanged.connect(self.Changed)
        self.tree.itemSelectionChanged.connect(self.SelectionChanged)
        if self.desc is not None:
            self.tree.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
            self.tree.customContextMenuRequested.connect(self.ContextMenu)
        header = self.tree.header()
        header.setSectionResizeMode(_cName, QtWidgets.QHeaderView.ResizeMode.Stretch)
        for c in range(1, len(_partHeadings)):
            header.setSectionResizeMode(c, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(False)

        #the contact pairs by part pair
        self.pairTree = None
        if self.desc is not None and self.desc.pairs:
            pairsPage = QtWidgets.QWidget()
            ql = QtWidgets.QVBoxLayout(pairsPage)
            ql.setContentsMargins(2, 2, 2, 2)
            self.pairTree = QtWidgets.QTreeWidget()
            self.pairTree.setHeaderLabels(['parts / faces', 'coupling', 'pairs', 'gap'])
            self.pairTree.setUniformRowHeights(True)
            ql.addWidget(self.pairTree, 3)
            self.bodiesText = QtWidgets.QPlainTextEdit()
            self.bodiesText.setReadOnly(True)
            ql.addWidget(self.bodiesText, 1)
            self.tabs.addTab(pairsPage, 'pairs (' + str(len(self.desc.pairs)) + ')')
            self._FillPairs()
            self.pairTree.itemClicked.connect(self.PairClicked)
            self.pairTree.itemSelectionChanged.connect(self.PairSelectionChanged)
            self.pairTree.header().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.Stretch)
            self.pairTree.header().setStretchLastSection(False)

        #the panel of the selected rows
        panel = QtWidgets.QGroupBox('selected')
        splitter.addWidget(panel)
        gl = QtWidgets.QGridLayout(panel)
        self.selectedLabel = QtWidgets.QLabel('-')
        gl.addWidget(self.selectedLabel, 0, 0, 1, 6)
        self.panelShow = QtWidgets.QCheckBox('show')
        self.panelTransparent = QtWidgets.QCheckBox('transparent')
        for cb in (self.panelShow, self.panelTransparent):
            cb.setTristate(True)
            cb.setCheckState(Qt.CheckState.PartiallyChecked)
        gl.addWidget(self.panelShow, 1, 0)
        gl.addWidget(self.panelTransparent, 1, 1)
        self.panelColor = QtWidgets.QComboBox()
        self.panelColor.addItem('(color)')
        for (name, c) in namedColors.items():
            self.panelColor.addItem(_ColorIcon(c), name)
        gl.addWidget(self.panelColor, 1, 2)
        self.panelBody = QtWidgets.QComboBox()
        self.panelBody.addItems(['(body)'] + bodyTypes)
        self.panelMaterial = QtWidgets.QComboBox()
        if self.desc is not None:
            self._FillMaterials()
            gl.addWidget(self.panelBody, 1, 3)
            gl.addWidget(self.panelMaterial, 1, 4)
        applyButton = QtWidgets.QPushButton('apply')
        applyButton.setToolTip('set the values chosen here for all selected parts and faces; the others stay')
        applyButton.clicked.connect(self.ApplyPanel)
        gl.addWidget(applyButton, 1, 5)
        gl.addWidget(QtWidgets.QLabel('face name'), 2, 0)
        self.faceName = QtWidgets.QLineEdit()
        self.faceName.returnPressed.connect(self.SetFaceName)
        gl.addWidget(self.faceName, 2, 1, 1, 2)
        self.faceRole = QtWidgets.QComboBox()
        self.faceRole.addItems([r if r else '(none)' for r in faceRoles])
        gl.addWidget(self.faceRole, 2, 3)
        setFace = QtWidgets.QPushButton('set face')
        setFace.clicked.connect(self.SetFaceName)
        gl.addWidget(setFace, 2, 4)
        self.info = QtWidgets.QPlainTextEdit()
        self.info.setReadOnly(True)
        self.info.setMaximumBlockCount(200)
        gl.addWidget(self.info, 3, 0, 1, 6)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)

        #the bottom bar
        bottom = QtWidgets.QHBoxLayout()
        layout.addLayout(bottom)
        if self.desc is not None:
            for (text, function) in (('load...', self.Load), ('save...', self.Save), ('print', self.Print),
                                     ('materials...', self.Materials)):
                b = QtWidgets.QPushButton(text)
                b.clicked.connect(function)
                bottom.addWidget(b)
        for (text, show) in (('show all', True), ('hide all', False)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(lambda _=None, show=show: self.ShowAll(show))
            bottom.addWidget(b)
        bottom.addStretch(1)
        closeButton = QtWidgets.QPushButton('close')
        closeButton.clicked.connect(self.close)
        bottom.addWidget(closeButton)

        self.UpdateBodies()
        self.resize(760, 820)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.Idle)
        self.timer.start(30)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the rows
    def _SetCheck(self, item, column, value):
        item.setCheckState(column, Qt.CheckState.Checked if value else Qt.CheckState.Unchecked)

    def _PartRow(self, i):
        p = self.scene.parts[i]
        item = self._partItems[i]
        self._updating = True
        self._SetCheck(item, _cShow, p['show'])
        self._SetCheck(item, _cTransparent, p['transparent'])
        item.setIcon(_cColor, _ColorIcon(p['color']))
        item.setText(_cColor, _ColorText(p['color']))
        if self.desc is not None:
            item.setText(_cBody, p['bodyType'])
            item.setText(_cMaterial, p['material'])
        item.setText(_cRole, str(len(p['faces'])) + ' faces')
        self._updating = False

    def _FaceRow(self, item, i, f):
        p = self.scene.parts[i]
        fs = self._FaceSettings(i, f, create=False)
        self._updating = True
        self._SetCheck(item, _cShow, fs.get('show', p['show']))
        self._SetCheck(item, _cTransparent, fs.get('transparent', p['transparent']))
        color = fs.get('color', p['color'])
        item.setIcon(_cColor, _ColorIcon(color))
        item.setText(_cColor, _ColorText(color) if 'color' in fs else '(part)')
        name = self.desc.FaceName(f) if self.desc is not None else (p['geometry']._table['face']['name'][f] or '')
        role = fs.get('role', '')
        item.setText(_cRole, (role + ' ' if role else '') + name)
        self._updating = False

    def _SetPart(self, i, key, value):
        """show or transparent of part i, passed to its faces: their own values of the key are dropped"""
        p = self.scene.parts[i]
        p[key] = value
        for f in p['faces'].Ids():
            self._FaceSettings(i, f, create=False).pop(key, None)

    def _FaceSettings(self, i, f, create=True):
        if create:
            return self.scene.FaceSettings(i, f)
        p = self.scene.parts[i]
        if self.desc is not None:
            return self.desc.faces.get(int(f), {})
        return self.scene.faceSettings.get((p['geometryIndex'], int(f)), {})

    def Expanded(self, item):
        """the face rows of a part, made when it is opened the first time"""
        data = item.data(_cName, _role)
        if data is None or data[0] != 'part' or item.childCount() != 1 or item.child(0).data(_cName, _role) is not None:
            return
        i = data[1]
        p = self.scene.parts[i]
        g = p['geometry']
        item.takeChild(0)
        children = []
        t = g._table['face']
        for f in p['faces'].Ids():
            text = 'face ' + str(f) + ': ' + (t['type'][f] or '?') + (' r=%.4g' % t['radius'][f] if np.isfinite(t['radius'][f]) else '')
            child = QtWidgets.QTreeWidgetItem([text])
            child.setData(_cName, _role, ('face', i, f))
            child.setFlags(child.flags() | Qt.ItemFlag.ItemIsUserCheckable)
            children.append(child)
        item.addChildren(children)
        for child in children:
            self._FaceRow(child, i, child.data(_cName, _role)[2])

    def _FaceItem(self, i, f):
        """the row of face f of part i, the part opened"""
        item = self._partItems[i]
        item.setExpanded(True)
        self.Expanded(item)
        for c in range(item.childCount()):
            child = item.child(c)
            d = child.data(_cName, _role)
            if d is not None and d[2] == f:
                return child
        return None

    def Changed(self, item, column):
        """a box clicked or a name typed"""
        if self._updating:
            return
        data = item.data(_cName, _role)
        if data is None:
            return
        checked = item.checkState(column) == Qt.CheckState.Checked
        if data[0] == 'part':
            i = data[1]
            p = self.scene.parts[i]
            if column in (_cShow, _cTransparent):
                self._SetPart(i, 'show' if column == _cShow else 'transparent', checked)
            elif column == _cName:
                p['name'] = item.text(_cName)
                self.UpdateBodies()
                return
            else:
                return
            self.scene.Update([i])
            self._RefreshFaces(i)
        else:
            (_, i, f) = data
            fs = self._FaceSettings(i, f)
            if column == _cShow:
                fs['show'] = checked
            elif column == _cTransparent:
                fs['transparent'] = checked
            else:
                return
            self.scene.Update([i])

    def _RefreshFaces(self, i):
        item = self._partItems[i]
        for c in range(item.childCount()):
            d = item.child(c).data(_cName, _role)
            if d is not None:
                self._FaceRow(item.child(c), i, d[2])

    def _Menu(self, choices, icons=None):
        """a menu of the choices at the mouse; the choice taken or None"""
        menu = QtWidgets.QMenu(self)
        menu.setFont(self.font())
        actions = []
        for (k, c) in enumerate(choices):
            a = menu.addAction(icons[k], c) if icons is not None and icons[k] is not None else menu.addAction(c)
            actions.append(a)
        chosen = Exec(menu, QtGui.QCursor.pos())
        return choices[actions.index(chosen)] if chosen in actions else None

    def _ChooseColor(self, withPart):
        names = list(namedColors) + ['other...'] + (['part color'] if withPart else [])
        icons = [_ColorIcon(c) for c in namedColors.values()] + [None] + ([None] if withPart else [])
        choice = self._Menu(names, icons)
        if choice == 'other...':
            c = QtWidgets.QColorDialog.getColor(parent=self)
            return [c.redF(), c.greenF(), c.blueF()] if c.isValid() else None
        if choice == 'part color':
            return ''
        return list(namedColors[choice]) if choice else None

    def Clicked(self, item, column):
        """a click on the cells of color, body type, material and role"""
        data = item.data(_cName, _role)
        if data is None:
            return
        if data[0] == 'part':
            i = data[1]
            p = self.scene.parts[i]
            if column == _cColor:
                color = self._ChooseColor(False)
                if color:
                    p['color'] = color
                    self.scene.Update([i])
                    self._PartRow(i)
                    self._RefreshFaces(i)
            elif column == _cBody and self.desc is not None:
                choice = self._Menu(bodyTypes + ['options...'])
                if choice == 'options...':
                    self.PartOptions(i)
                elif choice:
                    self.desc.SetPart(i, bodyType=choice)
                    self._PartRow(i)
                    self.UpdateBodies()
            elif column == _cMaterial and self.desc is not None:
                choice = self._Menu(list(self.desc.Materials()) + ['new...'])
                if choice == 'new...':
                    self.Materials(part=i)
                elif choice:
                    self.desc.SetPart(i, material=choice)
                    self._PartRow(i)
            elif column == _cName:
                self.Describe(i, None)
        else:
            (_, i, f) = data
            if column == _cColor:
                color = self._ChooseColor(True)
                if color is not None:
                    fs = self._FaceSettings(i, f)
                    if color == '':
                        fs.pop('color', None)
                    else:
                        fs['color'] = color
                    self.scene.Update([i])
                    self._FaceRow(item, i, f)
            elif column == _cRole and self.desc is not None:
                choice = self._Menu([r if r else '(none)' for r in faceRoles])
                if choice is not None:
                    self.desc.SetFace(f, role='' if choice == '(none)' else choice)
                    self._FaceRow(item, i, f)
            elif column == _cName:
                self.Describe(i, f)

    def SelectionChanged(self):
        """the selected rows drawn in the highlight color, the panel says what is selected"""
        parts, faces = self._Selected()
        self.selectedLabel.setText(str(len(parts)) + ' parts, ' + str(len(faces)) + ' faces selected' +
                                   ('; the values chosen below are set by "apply"' if parts or faces else ''))
        def k(i):
            return self.scene.parts[i]['geometryIndex']
        highlight = [(k(i), f) for (i, f) in faces]
        if len(parts) <= 50:
            highlight += [(k(i), f) for i in parts for f in self.scene.parts[i]['faces'].Ids()]
        self.scene.Highlight(highlight)
        if len(faces) == 1 and not parts:
            (i, f) = faces[0]
            self.faceName.setText(self.desc.FaceName(f) if self.desc is not None else '')
            role = self._FaceSettings(i, f, create=False).get('role', '')
            self.faceRole.setCurrentIndex(faceRoles.index(role) if role in faceRoles else 0)

    def _Selected(self):
        parts, faces = [], []
        for item in self.tree.selectedItems():
            d = item.data(_cName, _role)
            if d is None:
                continue
            if d[0] == 'part':
                parts.append(d[1])
            else:
                faces.append((d[1], d[2]))
        return (parts, faces)

    def ApplyPanel(self):
        """the values of the panel for all selected rows"""
        (parts, faces) = self._Selected()
        show = self.panelShow.checkState()
        transparent = self.panelTransparent.checkState()
        colorIndex = self.panelColor.currentIndex()
        color = list(namedColors.values())[colorIndex - 1] if colorIndex > 0 else None
        body = self.panelBody.currentText() if self.panelBody.currentIndex() > 0 else None
        material = self.panelMaterial.currentText() if self.panelMaterial.currentIndex() > 0 else None
        def Value(state):
            return None if state == Qt.CheckState.PartiallyChecked else state == Qt.CheckState.Checked
        changed = set()
        for i in parts:
            p = self.scene.parts[i]
            if Value(show) is not None:
                self._SetPart(i, 'show', Value(show))
            if Value(transparent) is not None:
                self._SetPart(i, 'transparent', Value(transparent))
            if color is not None:
                p['color'] = list(color)
            if self.desc is not None and (body is not None or material is not None):
                self.desc.SetPart(i, bodyType=body, material=material)
            changed.add(i)
            self._PartRow(i)
            self._RefreshFaces(i)
        for (i, f) in faces:
            fs = self._FaceSettings(i, f)
            if Value(show) is not None:
                fs['show'] = Value(show)
            if Value(transparent) is not None:
                fs['transparent'] = Value(transparent)
            if color is not None:
                fs['color'] = list(color)
            changed.add(i)
        for i in {i for (i, f) in faces}:
            self._RefreshFaces(i)
        self.scene.Update(sorted(changed))
        self.UpdateBodies()

    def SetFaceName(self):
        (parts, faces) = self._Selected()
        if self.desc is None or len(faces) != 1:
            self.info.appendPlainText('select one face row to name it')
            return
        (i, f) = faces[0]
        role = self.faceRole.currentText()
        name = self.faceName.text().strip()
        self.desc.SetFace(f, name=name or None, role='' if role == '(none)' else role)
        item = self._FaceItem(i, f)
        if item is not None:
            self._FaceRow(item, i, f)
        self.Describe(i, f)

    def Describe(self, i, f):
        """the text of a part or face in the info field and on the console: its query for a script"""
        p = self.scene.parts[i]
        g = p['geometry']
        if f is None:
            text = (p['name'] + ': ' + str(len(p['faces'])) + ' faces' +
                    (', ' + p['bodyType'] + ', ' + p['material'] + ' (density %g)' % self.desc.PartDensity(i) +
                     (', options ' + str(p['options']) if p['options'] else '') if self.desc is not None else ''))
        else:
            sel = Selection(g, 'face', [f])
            name = self.desc.FaceName(f) if self.desc is not None else ''
            text = sel.Describe() + '\n' + sel.Query('geo') + ("  #name '" + name + "'" if name else '')
        self.info.appendPlainText(text)
        print(text)

    def Filter(self, text):
        import fnmatch
        pattern = text.strip()
        if pattern and not any(c in pattern for c in '*?['):
            pattern = '*' + pattern + '*'
        for (i, item) in enumerate(self._partItems):
            item.setHidden(bool(pattern) and not fnmatch.fnmatch(self.scene.parts[i]['name'].lower(), pattern.lower()))

    def ShowAll(self, show):
        for i in range(len(self.scene.parts)):
            self._SetPart(i, 'show', show)
            self._PartRow(i)
            self._RefreshFaces(i)
        self.scene.Update()

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the pairs
    def _FillPairs(self):
        d = self.desc
        self.pairTree.clear()
        self._pairItems = {}
        groups = d.PartPairs()
        for ((a, b), ks) in sorted(groups.items(), key=lambda x: (x[0][0], x[0][1])):
            name = d.parts[a]['name'] + ' - ' + d.parts[b]['name'] if a != b else d.parts[a]['name'] + ' (within)'
            kinds = {}
            for k in ks:
                kinds[d.pairs[k]['kind']] = kinds.get(d.pairs[k]['kind'], 0) + 1
            item = QtWidgets.QTreeWidgetItem([name, '', str(len(ks)) + ': ' + ', '.join(str(n) + ' ' + kind for (kind, n) in kinds.items()), ''])
            item.setData(0, _role, ('partPair', a, b))
            for k in ks:
                p = d.pairs[k]
                child = QtWidgets.QTreeWidgetItem(['faces ' + str(p['faces'][0]) + ', ' + str(p['faces'][1]), '',
                                                   p['kind'], '%.3g' % p['gap']])
                child.setData(0, _role, ('pair', k))
                item.addChild(child)
            self.pairTree.addTopLevelItem(item)
            self._pairItems[(a, b)] = item
            self._PairRows(a, b)

    def _PairRows(self, a, b):
        d = self.desc
        item = self._pairItems[(a, b)]
        used = set()
        for c in range(item.childCount()):
            child = item.child(c)
            k = child.data(0, _role)[1]
            coupling = d.couplings[k]
            used.add(coupling)
            child.setText(1, coupling + ('' if coupling == d.pairs[k]['coupling'] else ' *'))
        item.setText(1, used.pop() if len(used) == 1 else 'mixed')

    def PairClicked(self, item, column):
        data = item.data(0, _role)
        if data is None or column != 1:
            return
        choice = self._Menu(_pairCouplings + ['(suggested)'])
        if choice is None:
            return
        coupling = None if choice == '(suggested)' else choice
        if data[0] == 'partPair':
            self.desc.SetCoupling(coupling, parts=[data[1], data[2]])
            self._PairRows(data[1], data[2])
        else:
            k = data[1]
            self.desc.SetCoupling(coupling, pair=k)
            parent = item.parent()
            pd = parent.data(0, _role)
            self._PairRows(pd[1], pd[2])
        self.UpdateBodies()

    def PairSelectionChanged(self):
        faces = []
        for item in self.pairTree.selectedItems():
            data = item.data(0, _role)
            ks = [data[1]] if data[0] == 'pair' else [item.child(c).data(0, _role)[1] for c in range(item.childCount())]
            faces += [(0, f) for k in ks for f in self.desc.pairs[k]['faces']]
        self.scene.Highlight(faces)

    def UpdateBodies(self):
        if self.desc is not None and self.pairTree is not None:
            self.bodiesText.setPlainText(self.desc.BodiesText())

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the view
    def SetExplode(self, _=None):
        self.scene.options['explode'] = self.explodeSlider.value()/100.
        self.scene.options['explodeBy'] = 'face' if self.explodeBy.currentIndex() == 1 else 'part'
        self.scene.Update()

    def SetTransparency(self, value):
        self.scene.options['transparency'] = value/100.
        self.scene.Update([i for (i, p) in enumerate(self.scene.parts) if p['transparent'] or
                           any(fs.get('transparent') for fs in (self.desc.faces.values() if self.desc is not None
                                                                else self.scene.faceSettings.values()))])

    def ViewOptions(self):
        """a window of the options of the view"""
        o = self.scene.options
        v = self.scene.SC.visualizationSettings
        w = QtWidgets.QDialog(self)
        w.setFont(self.font())
        w.setWindowTitle('view options')
        form = QtWidgets.QFormLayout(w)
        edges = QtWidgets.QCheckBox()
        edges.setChecked(o['edges'])
        form.addRow('edges of the faces', edges)
        names = QtWidgets.QCheckBox()
        names.setChecked(o['names'])
        form.addRow('names of the parts', names)
        useColors = QtWidgets.QCheckBox()
        useColors.setChecked(o['useColors'])
        form.addRow('colors of the CAD file', useColors)
        basis = QtWidgets.QCheckBox()
        basis.setChecked(bool(v.view0.scene.drawWorldBasis))
        form.addRow('world basis', basis)
        angle = QtWidgets.QDoubleSpinBox()
        angle.setRange(0.02, 1.)
        angle.setSingleStep(0.05)
        angle.setValue(float(o['angle']))
        angle.setToolTip('the largest angle in radians between the normals of neighboring points of the tessellation: '
                         'smaller draws curved faces finer, with more triangles')
        form.addRow('tessellation angle', angle)
        deflection = QtWidgets.QDoubleSpinBox()
        deflection.setDecimals(4)
        deflection.setRange(0., 1000.)
        deflection.setSuffix(' mm')
        deflection.setValue(1000.*o['deflection'] if o['deflection'] else 0.)
        deflection.setToolTip('the largest distance of the triangles from the surface; 0: 1e-3 of the size of the '
                              'geometry')
        form.addRow('tessellation deflection', deflection)
        background = QtWidgets.QPushButton('choose...')
        form.addRow('background', background)
        def Background():
            c = QtWidgets.QColorDialog.getColor(parent=w)
            if c.isValid():
                v.general.backgroundColor = [c.redF(), c.greenF(), c.blueF(), 1.]
                self.scene.SC.renderer.SendRedrawSignal()
        background.clicked.connect(Background)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Apply |
                                             QtWidgets.QDialogButtonBox.StandardButton.Close)
        form.addRow(buttons)
        def Apply():
            tessellation = (abs(angle.value() - o['angle']) > 1e-9 or
                            abs(deflection.value()*1e-3 - (o['deflection'] or 0.)) > 1e-12)
            o.update({'edges': edges.isChecked(), 'names': names.isChecked(), 'useColors': useColors.isChecked(),
                      'angle': angle.value(), 'deflection': deflection.value()*1e-3 if deflection.value() > 0 else None})
            v.view0.scene.drawWorldBasis = basis.isChecked()
            if tessellation:
                self.info.appendPlainText('tessellating ...')
                QtWidgets.QApplication.processEvents()
            self.scene.Update()
        buttons.button(QtWidgets.QDialogButtonBox.StandardButton.Apply).clicked.connect(Apply)
        buttons.rejected.connect(w.close)
        w.show()
        self._viewWindow = w

    def Help(self):
        self._helpWindow = ShowHelp(self, 'GeometryViewer help', _helpText)

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the subdialogs of the parts: the options of a flexible part, the materials
    def _Subdialog(self, title):
        """a modal window of the dialog with its font; shown by the caller, so that it does not block"""
        w = QtWidgets.QDialog(self)
        w.setFont(self.font())
        w.setWindowTitle(title)
        w.setWindowModality(Qt.WindowModality.ApplicationModal)
        return w

    def ContextMenu(self, position):
        """the menu of the right mouse button on a part row: its options and the materials"""
        item = self.tree.itemAt(position)
        data = item.data(_cName, _role) if item is not None else None
        if data is None or data[0] != 'part':
            return
        choice = self._Menu(['options...', 'materials...'])
        if choice == 'options...':
            self.PartOptions(data[1])
        elif choice == 'materials...':
            self.Materials(part=data[1])

    def PartOptions(self, i):
        """the subdialog of the options of the flexible body types of part i: nModes (ffrf), maxMeshSize, order;
        the values equal to the defaults are not stored"""
        p = self.desc.parts[i]
        defaults = _bodyOptions['ffrf']
        options = {**defaults, **p['options']}
        w = self._Subdialog('options of ' + p['name'])
        form = QtWidgets.QFormLayout(w)
        form.addRow(QtWidgets.QLabel('body type ' + p['bodyType'] + ('' if p['bodyType'] in ('ffrf', 'fem') else
                                     '; the options act when it is ffrf or fem')))
        nModes = QtWidgets.QSpinBox()
        nModes.setRange(0, 500)
        nModes.setValue(int(options['nModes']))
        nModes.setToolTip('ffrf: the number of eigenmodes beside the static modes of the interfaces; fem: not used')
        form.addRow('modes (ffrf)', nModes)
        meshSize = QtWidgets.QLineEdit('' if options['maxMeshSize'] is None else '%g' % options['maxMeshSize'])
        meshSize.setPlaceholderText('default: a tenth of the diagonal')
        meshSize.setToolTip('the largest element size of the mesh in meters; empty: a tenth of the diagonal of the part')
        form.addRow('mesh size [m]', meshSize)
        order = QtWidgets.QComboBox()
        order.addItems(['1: Tet4', '2: Tet10'])
        order.setCurrentIndex(int(options['order']) - 1)
        form.addRow('element order', order)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Ok |
                                             QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        form.addRow(buttons)
        def Accept():
            text = meshSize.text().strip()
            try:
                h = float(text) if text else None
            except ValueError:
                h = -1.
            if h is not None and not h > 0:
                QtWidgets.QMessageBox.warning(w, 'options', 'the mesh size must be a positive number or empty')
                return
            values = {'nModes': nModes.value(), 'maxMeshSize': h, 'order': order.currentIndex() + 1}
            other = {key: v for (key, v) in p['options'].items() if key not in values}
            self.desc.SetPart(i, options={**other, **{key: v for (key, v) in values.items() if v != defaults[key]}})
            self.info.appendPlainText(p['name'] + ': options ' + str(p['options']))
            w.accept()
        buttons.accepted.connect(Accept)
        buttons.rejected.connect(w.reject)
        w.show()
        self._optionsWindow = w
        return w

    def _FillMaterials(self):
        """the materials in the combo box of the panel"""
        current = self.panelMaterial.currentText()
        self.panelMaterial.clear()
        self.panelMaterial.addItems(['(material)'] + list(self.desc.Materials()))
        k = self.panelMaterial.findText(current)
        self.panelMaterial.setCurrentIndex(max(k, 0))

    def Materials(self, _=None, part=None):
        """the subdialog of the materials: the table of the available ones and the fields of a new one, which is
        added to the description (and given to part, an index, if given)"""
        w = self._Subdialog('materials')
        layout = QtWidgets.QVBoxLayout(w)
        table = QtWidgets.QTableWidget()
        table.setColumnCount(4)
        table.setHorizontalHeaderLabels(['material', 'density [kg/m^3]', "Young's modulus [Pa]", "Poisson's ratio"])
        table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
        table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        table.horizontalHeader().setStretchLastSection(True)
        table.verticalHeader().setVisible(False)
        table.verticalHeader().setDefaultSectionSize(int(1.4*self.fontMetrics().height()))
        layout.addWidget(table)
        def Fill():
            materials = self.desc.Materials()
            table.setRowCount(len(materials))
            for (r, (name, m)) in enumerate(materials.items()):
                cells = [name + ('' if name in self.desc.materials else '  (standard)'), '%g' % m['density'],
                         '%g' % m['youngsModulus'], '%g' % m['poissonsRatio']]
                for (c, text) in enumerate(cells):
                    table.setItem(r, c, QtWidgets.QTableWidgetItem(text))
            table.resizeColumnsToContents()
            #all rows and columns visible, up to 20 rows
            frame = 2*table.frameWidth()
            table.setMinimumWidth(table.horizontalHeader().length() + table.verticalScrollBar().sizeHint().width() + frame)
            table.setMinimumHeight(table.horizontalHeader().sizeHint().height() + frame +
                                   min(table.rowCount(), 20)*table.verticalHeader().defaultSectionSize())
        Fill()
        box = QtWidgets.QGroupBox('new material' + (' for ' + self.desc.parts[part]['name'] if part is not None else ''))
        layout.addWidget(box)
        grid = QtWidgets.QGridLayout(box)
        fields = {}
        for (c, (key, label)) in enumerate([('name', 'name'), ('density', 'density'), ('youngsModulus', "Young's modulus"),
                                           ('poissonsRatio', "Poisson's ratio")]):
            grid.addWidget(QtWidgets.QLabel(label), 0, c)
            fields[key] = QtWidgets.QLineEdit()
            grid.addWidget(fields[key], 1, c)
        add = QtWidgets.QPushButton('add')
        grid.addWidget(add, 1, 4)
        def Add():
            name = fields['name'].text().strip()
            try:
                values = {key: float(fields[key].text()) for key in ('density', 'youngsModulus', 'poissonsRatio')}
                self.desc.AddMaterial(name, **values)
            except ValueError as e:
                QtWidgets.QMessageBox.warning(w, 'materials', str(e) if 'AddMaterial' in str(e) else
                                              "density, Young's modulus and Poisson's ratio must be numbers")
                return
            if part is not None:
                self.desc.SetPart(part, material=name)
                self._PartRow(part)
            for f in fields.values():
                f.clear()
            Fill()
            self._FillMaterials()
            self.info.appendPlainText("material '" + name + "' added: " + str(self.desc.materials[name]))
        add.clicked.connect(Add)
        close = QtWidgets.QPushButton('close')
        close.clicked.connect(w.accept)
        layout.addWidget(close)
        w.show()
        self._materialsWindow = w
        return w

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the description
    def _StoreView(self):
        if self.desc is not None:
            for key in ('explode', 'explodeBy', 'transparency', 'edges', 'names'):
                self.desc.view[key] = self.scene.options[key]

    def Save(self):
        self._StoreView()
        name = QtWidgets.QFileDialog.getSaveFileName(self, 'save the model description', self.fileName or
                                                     (self.desc.geometry.name or 'model') + '.json',
                                                     'model description (*.json)')[0]
        if name:
            self.desc.Save(name)
            self.fileName = name
            self.info.appendPlainText('written: ' + name)

    def Load(self):
        name = QtWidgets.QFileDialog.getOpenFileName(self, 'load a model description', self.fileName or '',
                                                     'model description (*.json)')[0]
        if not name:
            return
        try:
            new = ModelDescription.Load(name, self.desc.geometry, pairs=self.desc.pairs)
        except (ValueError, KeyError) as e:
            QtWidgets.QMessageBox.warning(self, 'load', 'the description does not fit the geometry:\n' + str(e))
            return
        if len(new.parts) != len(self.desc.parts):
            QtWidgets.QMessageBox.warning(self, 'load', 'the description has other parts')
            return
        for (p, q) in zip(self.desc.parts, new.parts):
            for key in ('name', 'bodyType', 'material', 'color', 'transparent', 'show', 'options'):
                p[key] = q[key]
        self.desc.materials.clear()
        self.desc.materials.update(new.materials)
        self.desc.material = new.material
        self._FillMaterials()
        self.desc.faces.clear()
        self.desc.faces.update(new.faces)
        self.desc.couplings[:] = new.couplings
        self.desc.view.update(new.view)
        self.scene.options.update({k: new.view[k] for k in new.view if k in self.scene.options})
        self.fileName = name
        for (i, item) in enumerate(self._partItems):
            item.setText(_cName, self.scene.parts[i]['name'])
            self._PartRow(i)
            self._RefreshFaces(i)
        if self.pairTree is not None:
            self._FillPairs()
        self.UpdateBodies()
        self.scene.Update()
        self.info.appendPlainText('read: ' + name)

    def Print(self):
        self._StoreView()
        print(repr(self.desc))
        print(self.desc.Script())
        self.info.appendPlainText('the description and the script lines are printed on the console')

    #++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    #the render window
    def Idle(self):
        """the event loop of the render window, served by the timer of the dialog; a double click in the render
        window selects the part and the face under the mouse"""
        SC = self.scene.SC
        if self.closed:
            return
        if not SC.renderer.IsActive() or self.scene.mbs.GetRenderEngineStopFlag():
            self.close()
            return
        SC.renderer.DoIdleTasks(0, pollEvents=self.pollEvents)
        (_, itemType, index, _) = SC.renderer.GetItemSelection(resetSelection=True)
        if itemType == exudyn.ItemType.Object:
            i = self.scene.PartOfObject(index)
            if i >= 0:
                point = SC.renderer.GetSelectionPosition() if hasattr(SC.renderer, 'GetSelectionPosition') else None
                f = self.scene.FaceAt(i, point)
                self.tabs.setCurrentIndex(0)
                self.tree.clearSelection()
                item = self._FaceItem(i, f) if f is not None and self.scene.partsMode != 'faces' else self._partItems[i]
                if item is None:
                    item = self._partItems[i]
                item.setSelected(True)
                self.tree.scrollToItem(item)
                self.Describe(i, f)

    def closeEvent(self, event):
        self.closed = True
        self.timer.stop()
        self._StoreView()
        event.accept()


def RunDialog(scene, title='', fileName=None):
    """open the render window and the dialog of the scene and return when one of them is closed"""
    from exudyn.interactive import _pollEventsInTkCallback
    app = Application() # noqa: F841 - the QApplication is held while the dialog runs
    SC = scene.SC
    SC.renderer.Start()
    from exudyn.geometry.geometryViewer import _ViewRotation
    SC.renderer.SetState({'modelRotation': np.array(_ViewRotation()).tolist()})
    SC.renderer.ZoomAll()
    dialog = GeometryDialog(scene, title=title, fileName=fileName, pollEvents=_pollEventsInTkCallback)
    loop = QtCore.QEventLoop()
    dialog.destroyed.connect(loop.quit)
    dialog.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose, True)
    dialog.show()
    Exec(loop)
    SC.renderer.Stop()
    return dialog.fileName
