#!/usr/bin/env python3
"""Writes the install.win that NFS3 (nfs3hp) needs next to nfs3.exe when the game was copied from the CD instead of installed.

Usage: make_nfs3_install_win.py <NFS3 directory> [language]   (language: english german french spanish italian swedish)

Line meaning (derived from nfs3.exe, array at 0x7a2634, 128 bytes per line):
 0 language           6 render (gamedata\\render\\pc)      15 fedata\\art           22 fedata\\art\\slides (T%d_%02d.qfs)
 1 unknown (.\\)       7 dashhud                           16 fedata\\text          23 fedata\\art\\track (trkgo.viv, track pics)
 2 audio\\pc (temp.mus) 8 audio\\pc (show%d)                  17 fedata\\text (text.eng) 24 fedata\\art\\showcase
 3 tracks             9 audio\\sfx                         18 .\\ (ghost.gst, replay.rp3)
 4 unknown (.\\)       10-14 speech dirs english,german,     19 fedata\\stats
 5 carmodel (25 fedata\\movies)                 french,spanish,italian         20 fedata\\config   21 fedata\\menus (guess)
"""
import sys
from pathlib import Path

language = sys.argv[2] if len(sys.argv) > 2 else 'english'
speech = ['english', 'german', 'french', 'spanish', 'italian']
lines = [language, '.\\', '.\\gamedata\\audio\\pc\\', '.\\gamedata\\tracks\\', '.\\', '.\\gamedata\\carmodel\\',
         '.\\gamedata\\render\\pc\\', '.\\gamedata\\dashhud\\', '.\\gamedata\\audio\\pc\\', '.\\gamedata\\audio\\sfx\\']
lines += ['.\\gamedata\\audio\\speech\\%s\\' % s for s in speech]
lines += ['.\\fedata\\art\\', '.\\fedata\\text\\', '.\\fedata\\text\\', '.\\', '.\\fedata\\stats\\', '.\\fedata\\config\\',
          '.\\fedata\\menus\\', '.\\fedata\\art\\slides\\', '.\\fedata\\art\\track\\', '.\\fedata\\art\\showcase\\',
          '.\\fedata\\movies\\']
Path(sys.argv[1], 'install.win').write_bytes(('\r\n'.join(lines) + '\r\n').encode())
print('wrote', Path(sys.argv[1], 'install.win'))
