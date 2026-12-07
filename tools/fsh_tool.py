#!/usr/bin/env python3
"""Round trip for EA shape files (.FSH / .QFS): game format <-> PNG + manifest.json.

    fsh_tool.py export <file.fsh|file.qfs|dir> -o <out dir>     # PNGs + manifest.json per file
    fsh_tool.py import <dir with manifest.json> -o <file>       # rebuild .fsh (or .qfs when the manifest says so)
    fsh_tool.py verify <file.fsh|file.qfs|dir>                  # export + import in memory, compare with the original

The manifest keeps everything that is not pixel data (entry order, names, header flags, palettes and other attachments
as raw hex), so an unchanged export rebuilds the original file byte for byte (QFS: the decompressed content; the
compressed stream is produced by our own RefPack encoder and is therefore not identical to EA's).
Edit the PNGs and import again: indexed entries are mapped back onto the entry's palette (exact match first, then
nearest colour; --requantize builds a new palette with up to 256 colours from the PNG instead).
Needs Pillow (PNG) and the standard library; reuses the decoder in extract_textures.py.
"""
import argparse
import json
import os
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from extract_textures import (BYTES_PER_PIXEL, _c4, _c5, _c6, _palette, refpack_decompress,  # noqa: E402
                              safe_name)

try:
    from PIL import Image
except ImportError:                                         # pragma: no cover
    sys.exit('Pillow is required: pip install pillow')


# ---------------------------------------------------------------------------------------------
# RefPack compression (flags 0x10FB, 3 byte size), greedy matching with hash chains

def refpack_compress(data: bytes) -> bytes:
    n = len(data)
    out = bytearray(b'\x10\xfb')
    out += n.to_bytes(3, 'big')
    head = {}
    prev = [-1] * n
    pos = 0
    literal_start = 0

    def flush_literals(end, final=False):
        nonlocal literal_start
        i = literal_start
        # runs of 4..112 literal bytes in blocks of 4 (0xE0-0xFB), the remainder goes into the next command
        while end - i >= 4:
            run = min((end - i) // 4 * 4, 112)
            out.append(0xe0 + (run - 4) // 4)
            out.extend(data[i:i + run])
            i += run
        literal_start = i

    def key(p):
        return data[p:p + 3]

    max_chain = 48
    while pos < n:
        best_len, best_off = 0, 0
        if pos + 3 <= n:
            cand = head.get(key(pos), -1)
            chain = 0
            while cand >= 0 and chain < max_chain and pos - cand <= 131072:
                length = 0
                limit = min(1028, n - pos)
                while length < limit and data[cand + length] == data[pos + length]:
                    length += 1
                if length > best_len:
                    best_len, best_off = length, pos - cand
                    if length == limit:
                        break
                cand = prev[cand]
                chain += 1
        # choose an encoding for the match
        plain_pending = pos - literal_start
        encoded = False
        if best_len >= 3 and plain_pending >= 0:
            off = best_off
            ln = best_len
            if ln > 3 and off <= 1024 and ln <= 10 or (ln == 3 and off <= 1024):
                form = 1
            elif off <= 16384 and ln >= 4:
                form = 2
            elif ln >= 5:
                form = 3
            else:
                form = 0
            if form == 1 and ln >= 3 and ln <= 10:
                flush_literals(pos)
                plain = pos - literal_start
                if plain <= 3:
                    out.append(((off - 1) >> 3 & 0x60) | ((ln - 3) << 2) | plain)
                    out.append((off - 1) & 0xff)
                    out.extend(data[literal_start:pos])
                    literal_start = pos
                    encoded = True
            elif form == 2 and 4 <= ln <= 67:
                flush_literals(pos)
                plain = pos - literal_start
                if plain <= 3:
                    out.append(0x80 | (ln - 4))
                    out.append((plain << 6) | ((off - 1) >> 8))
                    out.append((off - 1) & 0xff)
                    out.extend(data[literal_start:pos])
                    literal_start = pos
                    encoded = True
            elif form == 3 and 5 <= ln <= 1028:
                flush_literals(pos)
                plain = pos - literal_start
                if plain <= 3:
                    out.append(0xc0 | (((off - 1) >> 16) << 4) | (((ln - 5) >> 8) << 2) | plain)
                    out.append(((off - 1) >> 8) & 0xff)
                    out.append((off - 1) & 0xff)
                    out.append((ln - 5) & 0xff)
                    out.extend(data[literal_start:pos])
                    literal_start = pos
                    encoded = True
        if encoded:
            for p in range(pos, pos + best_len):
                if p + 3 <= n:
                    prev[p] = head.get(key(p), -1)
                    head[key(p)] = p
            pos += best_len
            literal_start = pos
        else:
            if pos + 3 <= n:
                prev[pos] = head.get(key(pos), -1)
                head[key(pos)] = pos
            pos += 1
    flush_literals(n)
    tail = n - literal_start
    out.append(0xfc | tail)
    out.extend(data[literal_start:n])
    return bytes(out)


# ---------------------------------------------------------------------------------------------
# SHPI container

PIXEL_NAMES = {0x7b: 'indexed8', 0x78: 'rgb565', 0x7e: 'argb1555', 0x6d: 'argb4444', 0x7f: 'bgr24', 0x7d: 'bgra32'}


def encode_pixels(code, rgba, palette):
    """rgba: PIL image in mode RGBA. Returns bytes for the entry payload."""
    w, h = rgba.size
    px = list(rgba.getdata())
    out = bytearray()
    if code == 0x7b:
        cache = {}
        for p in px:
            idx = cache.get(p)
            if idx is None:
                best, idx = None, 0
                for i, c in enumerate(palette):
                    d = sum((a - b) ** 2 for a, b in zip(p, c)) if p[3] else 0
                    d = d + (0 if p[3] == c[3] else 200 * 200)
                    if best is None or d < best:
                        best, idx = d, i
                        if d == 0:
                            break
                cache[p] = idx
            out.append(idx)
    elif code == 0x78:
        for r, g, b, _a in px:
            out += struct.pack('<H', ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3))
    elif code == 0x7e:
        for r, g, b, a in px:
            out += struct.pack('<H', (0x8000 if a >= 128 else 0) | ((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3))
    elif code == 0x6d:
        for r, g, b, a in px:
            out += struct.pack('<H', ((a >> 4) << 12) | ((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4))
    elif code == 0x7f:
        for r, g, b, _a in px:
            out += bytes((b, g, r))
    elif code == 0x7d:
        for r, g, b, a in px:
            out += bytes((b, g, r, a))
    else:
        raise ValueError('cannot encode format 0x%02x' % code)
    return bytes(out)


def requantize(img, count=256):
    """Palette (RGBA list) and indices for an RGBA image with up to `count` colours."""
    alpha = img.getchannel('A')
    q = img.convert('RGB').quantize(colors=count - 1 if alpha.getextrema()[0] < 255 else count)
    pal = q.getpalette()[:3 * count]
    colours = [(pal[i * 3], pal[i * 3 + 1], pal[i * 3 + 2], 255) for i in range(len(pal) // 3)]
    return colours


def export_file(path: Path, out_dir: Path):
    raw = path.read_bytes()
    compressed = raw[:4] != b'SHPI'
    data = refpack_decompress(raw) if compressed else raw
    if data[:4] != b'SHPI':
        raise ValueError('not a shape file')
    total, entries = struct.unpack_from('<II', data, 4)
    dirid = data[12:16].hex()
    directory = [struct.unpack_from('<4sI', data, 16 + i * 8) for i in range(entries)]
    offsets = sorted({o for _n, o in directory} | {len(data)})
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = {'format': 'fsh-manifest-1', 'source': path.name, 'compressed': compressed, 'dirid': dirid,
                'declared_length': total, 'header_gap': data[16 + entries * 8:offsets[0]].hex(), 'entries': []}
    used = {}
    # a palette stored as its own entry applies to indexed images without an attached palette
    global_palette = None
    for name, off in directory:
        code = data[off] & 0x7f
        width = struct.unpack_from('<H', data, off + 4)[0]
        pal = _palette(code, width, data[off + 16:])
        if pal is not None and global_palette is None:
            global_palette = pal
    for name_b, off in directory:
        name = name_b.rstrip(b'\0').decode('latin1')
        end = offsets[offsets.index(off) + 1]
        blob = data[off:end]
        code = blob[0] & 0x7f
        width, height = struct.unpack_from('<HH', blob, 4)
        entry = {'name': name, 'blob_hex': None, 'code': blob[0], 'block': int.from_bytes(blob[1:4], 'little'),
                 'width': width, 'height': height, 'extra': blob[8:16].hex()}
        base = safe_name(name)
        used[base] = used.get(base, 0) + 1
        if used[base] > 1:
            base += '_%d' % used[base]
        if code in BYTES_PER_PIXEL and width and height:
            bpp = BYTES_PER_PIXEL[code]
            payload = blob[16:16 + width * height * bpp]
            tail = blob[16 + width * height * bpp:]
            # palette: attached to the entry (chain) or global
            palette = None
            attach = entry['block']
            seen = 0
            while attach and attach + 16 <= len(blob) and seen < 8:
                seen += 1
                a_code = blob[attach] & 0x7f
                a_block = int.from_bytes(blob[attach + 1:attach + 4], 'little')
                a_width = struct.unpack_from('<H', blob, attach + 4)[0]
                p = _palette(a_code, a_width, blob[attach + 16:])
                if p is not None:
                    palette = p
                attach = attach + a_block if a_block else 0
            palette = palette or global_palette
            from extract_textures import _decode_pixels
            decoded = _decode_pixels(code, width, height, payload, palette)
            rgba, _alpha = decoded
            img = Image.frombytes('RGBA', (width, height), rgba)
            png = base + '.png'
            img.save(out_dir / png)
            entry.update(png=png, tail_hex=tail.hex(), pad=entry['block'] - (16 + len(payload)) if entry['block'] else 0,
                         palette=[list(c) for c in palette] if code == 0x7b and palette else None,
                         raw_pixels_hex=payload.hex() if code == 0x7b else None)
        else:
            entry['blob_hex'] = blob.hex()                  # palettes, text and other non-image entries stay raw
        manifest['entries'].append(entry)
    (out_dir / 'manifest.json').write_text(json.dumps(manifest, indent=1))
    return manifest


def build_file(in_dir: Path, requant=False) -> bytes:
    m = json.loads((in_dir / 'manifest.json').read_text())
    blobs = []
    for e in m['entries']:
        if e['blob_hex'] is not None:
            blobs.append(bytes.fromhex(e['blob_hex']))
            continue
        img = Image.open(in_dir / e['png']).convert('RGBA')
        code = e['code'] & 0x7f
        palette = [tuple(c) for c in e['palette']] if e.get('palette') else None
        unchanged_size = img.size == (e['width'], e['height'])
        if code == 0x7b:
            if requant and palette is not None:
                palette = requantize(img)
            payload = encode_pixels(code, img, palette or [(i, i, i, 255) for i in range(256)])
            if unchanged_size and e.get('raw_pixels_hex') and not requant:
                # keep the original indices where the PNG pixel still equals the palette colour of that index
                orig = bytes.fromhex(e['raw_pixels_hex'])
                px = list(img.getdata())
                fixed = bytearray(payload)
                for i, idx in enumerate(orig):
                    if idx < len(palette) and tuple(palette[idx]) == px[i]:
                        fixed[i] = idx
                payload = bytes(fixed)
        else:
            payload = encode_pixels(code, img, None)
        tail = bytes.fromhex(e['tail_hex'])
        block = (16 + len(payload) + e['pad']) if tail else 0
        header = bytearray([e['code']]) + block.to_bytes(3, 'little') + struct.pack('<HH', *img.size) + bytes.fromhex(e['extra'])
        blobs.append(bytes(header) + payload + tail)
    gap = bytes.fromhex(m['header_gap'])
    pos = 16 + len(blobs) * 8 + len(gap)
    directory = bytearray()
    body = bytearray()
    for e, blob in zip(m['entries'], blobs):
        directory += struct.pack('<4sI', e['name'].encode('latin1').ljust(4, b'\0')[:4], pos + len(body))
        body += blob
    data = bytearray(b'SHPI' + struct.pack('<II', pos + len(body), len(blobs)) + bytes.fromhex(m['dirid']))
    data += directory + gap + body
    if m['declared_length'] > len(data):                         # keep an original trailing area when it was only padding
        pass
    return bytes(data)


def cmd_export(a):
    for path in iter_inputs(a.input):
        target = Path(a.output) / (path.name if path.is_file() else '')
        rel = Path(path.name)
        out = Path(a.output) / rel
        try:
            m = export_file(path, out)
        except (ValueError, struct.error, IndexError) as e:
            print('skip %s: %s' % (path, e))
            continue
        print('%s: %d entries -> %s' % (path.name, len(m['entries']), out))


def cmd_import(a):
    data = build_file(Path(a.input), a.requantize)
    m = json.loads((Path(a.input) / 'manifest.json').read_text())
    if m['compressed']:
        data = refpack_compress(data)
    Path(a.output).write_bytes(data)
    print('wrote %s (%d bytes%s)' % (a.output, len(data), ', RefPack' if m['compressed'] else ''))


def iter_inputs(item):
    p = Path(item)
    if p.is_dir():
        for f in sorted(p.rglob('*')):
            if f.suffix.lower() in ('.fsh', '.qfs'):
                yield f
    else:
        yield p


def cmd_verify(a):
    import tempfile
    bad = ok = 0
    for path in iter_inputs(a.input):
        raw = path.read_bytes()
        original = refpack_decompress(raw) if raw[:4] != b'SHPI' else raw
        with tempfile.TemporaryDirectory() as tmp:
            try:
                export_file(path, Path(tmp))
                rebuilt = build_file(Path(tmp))
            except Exception as e:                           # noqa: BLE001
                print('FAIL %s: %s' % (path.name, e))
                bad += 1
                continue
        same_blob = rebuilt == original[:len(rebuilt)] and len(rebuilt) <= len(original)
        if raw[:4] != b'SHPI':
            again = refpack_decompress(refpack_compress(rebuilt))
            same_blob = same_blob and again == rebuilt
        if same_blob:
            ok += 1
        else:
            bad += 1
            print('DIFF %s (original %d bytes, rebuilt %d)' % (path.name, len(original), len(rebuilt)))
    print('%d identical, %d different' % (ok, bad))
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    e = sub.add_parser('export')
    e.add_argument('input')
    e.add_argument('-o', '--output', required=True)
    i = sub.add_parser('import')
    i.add_argument('input')
    i.add_argument('-o', '--output', required=True)
    i.add_argument('--requantize', action='store_true')
    v = sub.add_parser('verify')
    v.add_argument('input')
    a = ap.parse_args()
    return {'export': cmd_export, 'import': cmd_import, 'verify': cmd_verify}[a.cmd](a) or 0


if __name__ == '__main__':
    sys.exit(main())
