#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  exudyn.geometry reads from the text of a STEP file what the backend does not give: the system
#           that wrote it, the names of the products placed by the assembly instances (SolidWorks names
#           its instances NAUO1, NAUO2, ...), and whether the file has exact geometry at all; tested on
#           short texts in the styles of SolidWorks and Autodesk, without netgen.
#
# Usage:    pytest python/testing/test_geometryStepInfo.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-19
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os

import pytest

from exudyn.geometry import geometryCore
import exudyn.geometry as eg

solidWorksText = r"""ISO-10303-21;
HEADER;
FILE_DESCRIPTION (( 'STEP AP203' ), '1' );
FILE_NAME ('Assem.STEP', '2026-12-04T18:19:40', ( '' ), ( '' ), 'SwSTEP 2.0', 'SolidWorks 2026', '' );
ENDSEC;
DATA;
#10 = PRODUCT ( 'Assem', 'Assem', '', ( #99 ) ) ;
#11 = PRODUCT ( 'Gear', 'Gear', '', ( #99 ) ) ;
#12 = PRODUCT ( 'p\X2\0159\X0\evodovka - z\X2\00e1\X0\tka', 'p\X2\0159\X0\evodovka - z\X2\00e1\X0\tka', '', ( #99 ) ) ;
#20 = PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE ( 'ANY', '', #10, .NOT_KNOWN. ) ;
#21 = PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE ( 'ANY', '', #11, .NOT_KNOWN. ) ;
#22 = PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE ( 'ANY', '', #12, .NOT_KNOWN. ) ;
#30 = PRODUCT_DEFINITION ( 'UNKNOWN', '', #20, #98 ) ;
#31 = PRODUCT_DEFINITION ( 'UNKNOWN', '', #21, #98 ) ;
#32 = PRODUCT_DEFINITION ( 'UNKNOWN', '', #22, #98 ) ;
#40 = NEXT_ASSEMBLY_USAGE_OCCURRENCE ( 'NAUO1', ' ', ' ', #30, #31, $ ) ;
#41 = NEXT_ASSEMBLY_USAGE_OCCURRENCE ( 'NAUO2', ' ', ' ', #30, #31, $ ) ;
#42 = NEXT_ASSEMBLY_USAGE_OCCURRENCE ( 'NAUO3', ' ', ' ', #30, #32, $ ) ;
#50 = ADVANCED_FACE ( 'NONE', ( #51 ), #52, .T. ) ;
ENDSEC;
END-ISO-10303-21;
"""

autodeskText = """ISO-10303-21;
HEADER;
FILE_NAME(/* name */ 'CAT EXCAVATOR.step',/* time_stamp */ '2025-08-30T00:34:19+05:30',/* author */ (''),
/* organization */ (''),/* preprocessor_version */ 'ST-DEVELOPER v20.1',
/* originating_system */ 'Autodesk Translation Framework v14.10.0.0',/* authorisation */ '');
ENDSEC;
DATA;
#5=PRODUCT('project fusion2','project fusion2 v12',$,(#3));
#6=PRODUCT('BOOM CYLINDER','BOOM CYLINDER',$,(#3));
#7=PRODUCT_DEFINITION_FORMATION('',$,#5);
#8=PRODUCT_DEFINITION_FORMATION('',$,#6);
#9=PRODUCT_DEFINITION('','',#7,#4);
#13=PRODUCT_DEFINITION('','',#8,#4);
#53=NEXT_ASSEMBLY_USAGE_OCCURRENCE('BOOM CYLINDER :2','BOOM CYLINDER :2',
'BOOM CYLINDER :2',#9,#13,$);
#60=ADVANCED_FACE('',(#61),#62,.T.);
ENDSEC;
END-ISO-10303-21;
"""

#a file with triangulated faces only, as AP242 writes it for a tessellated model: OCC may crash on it
tessellatedText = """ISO-10303-21;
HEADER;
FILE_NAME('part.stp','2019-05-24T16:03:21+01:00',(''),(''),'','','');
ENDSEC;
DATA;
#1=TESSELLATED_SHELL('',(#2),$);
#2=COMPLEX_TRIANGULATED_FACE('',#3,3,((0.,0.,1.)),$,(1,2,3),(),((1,2,3)));
ENDSEC;
END-ISO-10303-21;
"""


def Info(tmp_path, text, fileName='part.step'):
    fileName = os.path.join(str(tmp_path), fileName)
    with open(fileName, 'w', encoding='latin-1') as f:
        f.write(text)
    return geometryCore._StepFileInfo(fileName)


def testTheProductOfEachInstance(tmp_path):
    info = Info(tmp_path, solidWorksText)
    assert info['system'] == 'SolidWorks 2026'
    assert info['instances'] == {'NAUO1': ('', 'Gear'), 'NAUO2': ('', 'Gear'),
                                 'NAUO3': ('', 'převodovka - zátka')}
    assert not info['tessellatedOnly']


def testCommentsAndLineBreaksOfAutodesk(tmp_path):
    info = Info(tmp_path, autodeskText)
    assert info['system'] == 'Autodesk Translation Framework v14.10.0.0'
    assert info['instances'] == {'BOOM CYLINDER :2': ('BOOM CYLINDER :2', 'BOOM CYLINDER')}


def testTheEncodingsOfStepStrings():
    S = geometryCore._StepString
    assert S("it''s") == "it's"
    assert S(r'\X2\00e400f6\X0\ and \X\E4') == 'äö and ä'
    assert S('\\X4\\0001F600\\X0\\') == '\U0001F600'
    assert S(r'\S\D') == 'Ä'
    assert S(None) == ''


def testTessellatedOnlyIsRefusedBeforeTheBackend(tmp_path):
    assert Info(tmp_path, tessellatedText)['tessellatedOnly']
    fileName = os.path.join(str(tmp_path), 'tessellated.stp')
    with open(fileName, 'w', encoding='latin-1') as f:
        f.write(tessellatedText)
    with pytest.raises(ValueError, match='triangulated faces only'):
        eg.ImportSTEP(fileName)
