#!/usr/bin/env python3
"""Package the canonical USB/bridge headers as an Arduino IDE library."""
from pathlib import Path
import shutil
import zipfile

root = Path(__file__).resolve().parents[1]
library = root / 'firmware/generated/libraries/Ar4Bridge'
headers = library / 'src/ar4_hardware'
headers.mkdir(parents=True, exist_ok=True)
for name in ('bridge.hpp', 'protocol.hpp'):
    shutil.copyfile(root / 'src/ar4_hardware/include/ar4_hardware' / name, headers / name)
(library / 'src/Ar4Bridge.h').write_text('#pragma once\n#include "ar4_hardware/bridge.hpp"\n')
(library / 'library.properties').write_text(
    'name=Ar4Bridge\nversion=0.1.0\nauthor=AR4 project\n'
    'maintainer=AR4 project\nsentence=Guarded AR4 USB protocol and bridge.\n'
    'paragraph=No real MKS codec; motion disabled pending verification.\n'
    'category=Communication\narchitectures=*\nincludes=Ar4Bridge.h\n'
)
archive = root / 'firmware/generated/Ar4Bridge.zip'
with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as output:
    for path in sorted(library.rglob('*')):
        if path.is_file():
            output.write(path, path.relative_to(library.parent))
print(archive)
