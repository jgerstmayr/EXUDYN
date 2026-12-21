#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library
#
# Details:  The Qt binding of the Qt dialogs of Exudyn: PySide6, PyQt6 or PyQt5, whichever is already imported in the
#           process, else the one named by the environment variable QT_API, else the first installed in this order;
#           the differences of the bindings for the classes used by Exudyn smoothed here, so that a dialog imports
#           Qt only from this module. Qt is an optional dependency: the import fails with a message naming the
#           packages to install.
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-20
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'binding', 'QtCore', 'QtGui', 'QtWidgets', 'Signal', 'qtVersion', 'Qt', 'QAction', 'QUndoStack',
    'QUndoCommand', 'QShortcut', 'DialogFont', 'Application', 'ScaleFont', 'Exec', 'ShowHelp',
    ]

#the bindings in the order of preference, with the names of QT_API (as matplotlib and qtpy use them)
_bindings = ['PySide6', 'PyQt6', 'PyQt5']
_qtApiNames = {'pyside6': 'PySide6', 'pyqt6': 'PyQt6', 'pyqt5': 'PyQt5'}


def _ChooseBinding():
    """the binding: one already imported (a second Qt in one process crashes), else QT_API, else the first that
    imports"""
    for b in _bindings:
        if b + '.QtCore' in sys.modules:
            return [b]
    api = os.environ.get('QT_API', '').lower()
    if api in _qtApiNames:
        return [_qtApiNames[api]] + [b for b in _bindings if b != _qtApiNames[api]]
    return list(_bindings)


def _Import():
    errors = []
    for b in _ChooseBinding():
        try:
            if b == 'PySide6':
                from PySide6 import QtCore, QtGui, QtWidgets
                return (b, QtCore, QtGui, QtWidgets, QtCore.Signal, QtCore.qVersion())
            if b == 'PyQt6':
                from PyQt6 import QtCore, QtGui, QtWidgets
                return (b, QtCore, QtGui, QtWidgets, QtCore.pyqtSignal, QtCore.QT_VERSION_STR)
            from PyQt5 import QtCore, QtGui, QtWidgets
            return (b, QtCore, QtGui, QtWidgets, QtCore.pyqtSignal, QtCore.QT_VERSION_STR)
        except ImportError as e:
            errors.append(b + ': ' + str(e))
    raise ImportError('this dialog of Exudyn needs Qt: install one of the bindings, e.g. "pip install '
                      'PySide6-Essentials" (or PyQt6, PyQt5); tried: ' + '; '.join(errors))


(binding, QtCore, QtGui, QtWidgets, Signal, qtVersion) = _Import()
Qt = QtCore.Qt

#classes that moved from QtWidgets (Qt5) to QtGui (Qt6)
QAction = getattr(QtGui, 'QAction', None) or QtWidgets.QAction
QUndoStack = getattr(QtGui, 'QUndoStack', None) or QtWidgets.QUndoStack
QUndoCommand = getattr(QtGui, 'QUndoCommand', None) or QtWidgets.QUndoCommand
QShortcut = getattr(QtGui, 'QShortcut', None) or QtWidgets.QShortcut


def DialogFont():
    """the font of the dialogs: the font of the application; with PyQt5 on Windows Segoe UI 9 points, the font of
    Qt6 there, because Qt5 divides the font of the system by the display scaling (2.75 instead of 8.25 points at
    300 percent) - also in a QApplication made by a console such as Spyder or IPython"""
    if binding == 'PyQt5' and sys.platform == 'win32':
        return QtGui.QFont('Segoe UI', 9)
    if binding == 'PyQt5':
        #Qt5 gives the item views another font than the other widgets; the font of the system for all
        return QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.GeneralFont)
    return QtGui.QFont(QtWidgets.QApplication.font())


def Application():
    """the QApplication of the process: the existing one, or a new one with the display scaling switched on (Qt5
    needs it before the application is created; Qt6 always scales)"""
    app = QtWidgets.QApplication.instance()
    if app is None:
        if binding == 'PyQt5':
            QtWidgets.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
            QtWidgets.QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
        app = QtWidgets.QApplication(sys.argv[:1])
        if binding == 'PyQt5':
            app.setFont(DialogFont())
    return app


def ScaleFont(widget, fontScaling):
    """set DialogFont times fontScaling (as dialogs.fontScaling of the visualization settings; 0 or less is 1) for a
    widget and its children, so that a dialog has one font also in an application made by someone else"""
    font = DialogFont()
    if fontScaling > 0:
        font.setPointSizeF(font.pointSizeF()*fontScaling)
    widget.setFont(font)


def Exec(obj, *args):
    """run the event loop of a QApplication or QEventLoop, a modal dialog or a menu (with its position): exec in
    Qt6, exec_ in Qt5"""
    return obj.exec(*args) if hasattr(obj, 'exec') else obj.exec_(*args)


def ShowHelp(parent, title, markdown, size=(640, 560)):
    """a window with a help text written in Markdown (headings, lists, bold, code, tables), not modal

    Args:
        parent: the dialog it belongs to, or None
        title: the window title
        markdown: the text
        size: the initial size in logical pixels

    Returns:
        the window, a QDialog
    """
    window = QtWidgets.QDialog(parent)
    window.setWindowTitle(title)
    if parent is not None:
        window.setFont(parent.font())
    layout = QtWidgets.QVBoxLayout(window)
    text = QtWidgets.QTextBrowser(window)
    text.setOpenExternalLinks(True)
    text.setMarkdown(markdown)
    layout.addWidget(text)
    close = QtWidgets.QPushButton('close', window)
    close.clicked.connect(window.close)
    layout.addWidget(close)
    window.resize(*size)
    window.show()
    return window
