#!/usr/bin/env python3
"""Reads an NFS_LOG_FILES log ("ERROR: unable to open file <path>") and tells for every missing file whether a file with that name exists
somewhere else below the game directory (wrong install.win line / path bug) or nowhere (optional or really missing).
Probing patterns the games use on purpose are grouped.

Usage: check_missing_files.py <log file> <game directory>
"""
import collections
import re
import sys
from pathlib import Path

log, game = Path(sys.argv[1]), Path(sys.argv[2])
index = collections.defaultdict(list)
for p in game.rglob('*'):
    if p.is_file():
        index[p.name.lower()].append(p.relative_to(game))

missing = []
for line in log.read_text(errors='replace').splitlines():
    m = re.match(r'ERROR: unable to open file (.*)', line)
    if m:
        missing.append(m.group(1).strip())
unique = list(dict.fromkeys(missing))
print('%d failed opens, %d distinct' % (len(missing), len(unique)))
wrong, none = [], []
for path in unique:
    name = Path(path.replace('\\', '/')).name.lower()
    where = index.get(name)
    (wrong if where else none).append((path, where))
print('\n== exist elsewhere (wrong directory? check install.win / path code) ==')
for path, where in wrong:
    print('  %s  ->  %s' % (path, ', '.join(str(w) for w in where[:3])))
print('\n== exist nowhere (optional probe, or missing file) ==')
groups = collections.defaultdict(list)
for path, _ in none:
    groups[Path(path.replace('\\', '/')).name.lower()].append(path)
for name, paths in sorted(groups.items(), key=lambda kv: -len(kv[1])):
    print('  %-24s x%-3d e.g. %s' % (name, len(paths), paths[0]))
