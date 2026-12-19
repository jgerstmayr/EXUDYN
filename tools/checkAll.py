#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN maintainer tool
#
# Details:  Keeps the __all__ lists of the Python modules in python/exudyn complete.
#           For each module, the names declared in __all__ must equal its public names
#           (rule in tools/generators/publicApi.py: top-level functions, classes and assigned
#           names not starting with '_', except @docmeta(public=False)). A pure AST scan; nothing
#           is imported.
#
#           Not checked: __init__.py (the package), utilities.py (composes the lists of the modules
#           it imports), robotics/__init__.py, FEM/__init__.py, geometry/__init__.py and analysis/__init__.py. itemInterface.py is generated with its __all__ by
#           itemInterfaceEmitter.py and is checked, never written.
#
#           Also fails on an issue number (#1234) in a docstring of python/exudyn and in the generated
#           pages of the items, structures and C++ interface outside their code blocks, which come from
#           the descriptions in definitions/ (CLAUDE.md rule 7); a code comment may cite an issue, a
#           docstring not.
#
#           Also fails on a C++ or Python file changed by a commit of Claude Code whose header has no
#           AI-use line of one of the three values (CODING_STYLE.md, section 7; tools/aiUseHeaders.py
#           --write inserts it). The files come from one git log since the first commit of Claude
#           Code, so all headers are checked in about two seconds; without the history (no git, a
#           shallow clone) it is skipped.
#
# Usage:    python tools/checkAll.py            report
#           python tools/checkAll.py --check    the same, exit non-zero on a difference (CI)
#           python tools/checkAll.py --write    insert or update __all__ in the hand-written modules
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-09-15 (created)
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import argparse
import ast
import glob
import io
import os
import re
import subprocess
import sys

repositoryRoot = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(repositoryRoot, 'tools', 'generators'))
import publicApi                                                                 # noqa: E402
sys.path.insert(0, os.path.join(repositoryRoot, 'tools'))
import aiUseHeaders                                                              # noqa: E402

packageDirectory = os.path.join(repositoryRoot, 'python', 'exudyn')
notChecked = ['__init__.py', 'utilities.py', 'robotics/__init__.py', 'FEM/__init__.py', 'geometry/__init__.py', 'analysis/__init__.py']
generated = ['itemInterface.py', 'types/items.py', 'types/settings.py']
issueNumber = re.compile(r'#[0-9]{3,5}\b')
descriptionPages = ['docs/generated/items', 'docs/generated/structures', 'docs/generated/cInterface']


def Modules():
    files = []
    for path in sorted(glob.glob(os.path.join(packageDirectory, '**', '*.py'), recursive=True)):
        relative = os.path.relpath(path, packageDirectory).replace('\\', '/')
        if relative not in notChecked:
            files.append(relative)
    return files


def InsertionLine(source):
    """0-based line before which a new __all__ goes: before the first top-level definition or
    assignment, above the comment lines directly preceding it"""
    lines = source.split('\n')
    tree = ast.parse(source)
    for node in tree.body:
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            continue
        if isinstance(node, ast.Expr) and isinstance(node.value, ast.Constant):
            continue    #module docstring
        if isinstance(node, (ast.Try, ast.If)) and all(
                isinstance(n, (ast.Import, ast.ImportFrom, ast.Pass))
                for n in ast.walk(node) if isinstance(n, ast.stmt) and n is not node):
            continue    #an import block such as try: import x / except: pass
        line = min([d.lineno for d in getattr(node, 'decorator_list', [])] + [node.lineno]) - 1
        while line > 0 and lines[line - 1].lstrip().startswith('#'):
            line -= 1
        return line
    return len(lines)


def IssueNumbers():
    """the places of issue numbers in the docstrings of python/exudyn and in the pages of the descriptions of
    definitions/, as 'file:line: text'"""
    found = []
    for path in sorted(glob.glob(os.path.join(packageDirectory, '**', '*.py'), recursive=True)):
        relative = os.path.relpath(path, repositoryRoot).replace('\\', '/')
        tree = ast.parse(io.open(path, encoding='utf8').read())
        for node in ast.walk(tree):
            if isinstance(node, (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and node.body:
                first = node.body[0]
                if (isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant)
                        and isinstance(first.value.value, str)):
                    for k, line in enumerate(first.value.value.split('\n')):
                        if issueNumber.search(line):
                            found.append(relative + ':' + str(first.lineno + k) + ': ' + line.strip()[:100])
    for folder in descriptionPages:
        for path in sorted(glob.glob(os.path.join(repositoryRoot, folder, '*.md'))):
            relative = os.path.relpath(path, repositoryRoot).replace('\\', '/')
            inCode = False  #a comment in the code of an example may cite an issue
            for k, line in enumerate(io.open(path, encoding='utf8').read().split('\n')):
                if line.lstrip().startswith('```'):
                    inCode = not inCode
                elif not inCode and issueNumber.search(line):
                    found.append(relative + ':' + str(k + 1) + ': ' + line.strip()[:100])
    return found


def main():
    parser = argparse.ArgumentParser(description='keep __all__ of the exudyn modules complete')
    parser.add_argument('--check', action='store_true', help='exit non-zero on a difference')
    parser.add_argument('--write', action='store_true', help='insert or update __all__')
    args = parser.parse_args()

    failures = 0
    for relative in Modules():
        path = os.path.join(packageDirectory, relative)
        source = io.open(path, encoding='utf8', newline='').read()
        newline = '\r\n' if '\r\n' in source else '\n'
        text = source.replace('\r\n', '\n')
        public = publicApi.PublicNames(text)
        declared = publicApi.DeclaredAll(text)
        if declared is not None and declared[0] == public:
            continue
        if args.write and relative not in generated:
            lines = text.split('\n')
            allLines = publicApi.AllText(public).rstrip('\n').split('\n')
            if declared is None:
                at = InsertionLine(text)
                lines[at:at] = allLines + ['']
            else:
                first = declared[1] - 1
                if first > 0 and lines[first - 1] == publicApi.allComment:
                    first -= 1
                lines[first:declared[2]] = allLines
            io.open(path, 'w', encoding='utf8', newline='').write('\n'.join(lines).replace('\n', newline))
            print('written:', relative, len(public), 'names')
            continue
        failures += 1
        if declared is None:
            print(relative + ': no literal __all__ (' + str(len(public)) + ' public names)')
        else:
            missing = [n for n in public if n not in declared[0]]
            extra = [n for n in declared[0] if n not in public]
            print(relative + ': __all__ differs' + (' - missing ' + str(missing) if missing else '')
                  + (' - not defined ' + str(extra) if extra else '')
                  + ('' if missing or extra else ' - order differs'))
    if failures == 0:
        print('OK: __all__ of ' + str(len(Modules())) + ' modules matches their public names.')
    issues = IssueNumbers()
    for place in issues:
        print(place)
    if len(issues):
        failures += 1
        print(str(len(issues)) + ' issue numbers in docstrings or descriptions; a docstring says what is, the issues hold the history')
    else:
        print('OK: no issue numbers in the docstrings and descriptions.')
    try:
        shallow = aiUseHeaders.Git('rev-parse', '--is-shallow-repository').strip() == 'true'
    except (OSError, subprocess.CalledProcessError):
        shallow = None
    if shallow is not False:
        print('AI-use lines not checked: no git history')
    else:
        missing = aiUseHeaders.Missing()
        for place in missing:
            print('no AI-use line in the header: ' + place)
        if len(missing):
            failures += 1
            print(str(len(missing)) + ' files changed by Claude Code without an AI-use line; '
                  + 'python tools/aiUseHeaders.py --write inserts it')
        else:
            print('OK: the files changed by Claude Code have an AI-use line.')
    return 1 if (args.check and failures) else 0


if __name__ == '__main__':
    sys.exit(main())
