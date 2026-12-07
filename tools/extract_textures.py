#!/usr/bin/env python3
"""Extract textures from Need for Speed II SE game data to PNG files.

Handles EA "SHPI" shape files (.FSH) and RefPack/QFS-compressed shape files (.QFS).
No dependencies beyond the Python standard library.

Usage:
    extract_textures.py <file or directory> [...] -o <output directory>

Directories are searched recursively for *.fsh and *.qfs (case-insensitive). Each image is
written as <output>/<relative path of the source file>/<entry name>.png. Images with an alpha
channel (ARGB 1555/4444/8888, or a palette with alpha) are written as RGBA.
"""

import argparse
import os
import struct
import sys
import zlib


# --------------------------------------------------------------------------------------------
# RefPack (QFS) decompression

def refpack_decompress(data):
    """Decompress EA RefPack data (header 0x10FB). Returns bytes."""
    if len(data) < 5:
        raise ValueError('too short for RefPack')
    flags = (data[0] << 8) | data[1]
    if (flags & 0x3eff) != 0x10fb:
        raise ValueError('not RefPack data (flags 0x%04x)' % flags)
    pos = 2
    size_bytes = 4 if flags & 0x8000 else 3
    if flags & 0x0100:          # compressed size present, skip it
        pos += size_bytes
    size = int.from_bytes(data[pos:pos + size_bytes], 'big')
    pos += size_bytes

    out = bytearray()
    n = len(data)
    while pos < n:
        b0 = data[pos]
        if b0 < 0x80:
            b1 = data[pos + 1]
            plain = b0 & 0x03
            copy = ((b0 & 0x1c) >> 2) + 3
            offset = ((b0 & 0x60) << 3) + b1 + 1
            pos += 2
        elif b0 < 0xc0:
            b1, b2 = data[pos + 1], data[pos + 2]
            plain = (b1 >> 6) & 0x03
            copy = (b0 & 0x3f) + 4
            offset = ((b1 & 0x3f) << 8) + b2 + 1
            pos += 3
        elif b0 < 0xe0:
            b1, b2, b3 = data[pos + 1], data[pos + 2], data[pos + 3]
            plain = b0 & 0x03
            copy = ((b0 & 0x0c) << 6) + b3 + 5
            offset = ((b0 & 0x10) << 12) + (b1 << 8) + b2 + 1
            pos += 4
        elif b0 < 0xfc:
            plain = ((b0 & 0x1f) << 2) + 4
            copy = 0
            offset = 0
            pos += 1
        else:                   # end of stream, up to 3 trailing literal bytes
            plain = b0 & 0x03
            out += data[pos + 1:pos + 1 + plain]
            break
        out += data[pos:pos + plain]
        pos += plain
        for _ in range(copy):   # overlapping copies are allowed, so byte by byte
            out.append(out[-offset])
    if len(out) != size:
        print('  warning: RefPack size %d, expected %d' % (len(out), size), file=sys.stderr)
    return bytes(out)


# --------------------------------------------------------------------------------------------
# SHPI (FSH) parsing

def _palette(code, width, payload):
    """Returns a list of (r, g, b, a) or None."""
    colours = []
    if code in (0x22,):                 # 24 bit, 6 bits per channel (VGA)
        for i in range(width):
            r, g, b = payload[i * 3:i * 3 + 3]
            colours.append(((r & 0x3f) * 255 // 63, (g & 0x3f) * 255 // 63, (b & 0x3f) * 255 // 63, 255))
    elif code in (0x24,):               # 24 bit RGB
        for i in range(width):
            r, g, b = payload[i * 3:i * 3 + 3]
            colours.append((r, g, b, 255))
    elif code in (0x2a,):               # 32 bit, stored B G R A
        for i in range(width):
            b, g, r, a = payload[i * 4:i * 4 + 4]
            colours.append((r, g, b, a))
    elif code in (0x2d,):               # 16 bit ARGB 1555
        for i in range(width):
            v = struct.unpack_from('<H', payload, i * 2)[0]
            colours.append((_c5(v >> 10), _c5(v >> 5), _c5(v), 255 if v & 0x8000 else 0))
    elif code in (0x29,):               # 16 bit RGB 565
        for i in range(width):
            v = struct.unpack_from('<H', payload, i * 2)[0]
            colours.append((_c5(v >> 11), _c6(v >> 5), _c5(v), 255))
    else:
        return None
    return colours


def _c5(v):
    v &= 0x1f
    return (v << 3) | (v >> 2)


def _c6(v):
    v &= 0x3f
    return (v << 2) | (v >> 4)


def _c4(v):
    v &= 0x0f
    return v * 17


def _decode_pixels(code, width, height, payload, palette):
    """Returns (rgba bytes, has_alpha) or None for unsupported formats."""
    count = width * height
    out = bytearray(count * 4)
    alpha = False
    if code == 0x7b:                    # 8 bit indexed
        if palette is None:
            palette = [(i, i, i, 255) for i in range(256)]
        for i in range(count):
            r, g, b, a = palette[payload[i]] if payload[i] < len(palette) else (0, 0, 0, 255)
            out[i * 4:i * 4 + 4] = bytes((r, g, b, a))
            alpha |= a != 255
    elif code == 0x78:                  # 16 bit RGB 565
        for i in range(count):
            v = struct.unpack_from('<H', payload, i * 2)[0]
            out[i * 4:i * 4 + 4] = bytes((_c5(v >> 11), _c6(v >> 5), _c5(v), 255))
    elif code == 0x7e:                  # 16 bit ARGB 1555
        for i in range(count):
            v = struct.unpack_from('<H', payload, i * 2)[0]
            a = 255 if v & 0x8000 else 0
            out[i * 4:i * 4 + 4] = bytes((_c5(v >> 10), _c5(v >> 5), _c5(v), a))
            alpha |= a != 255
    elif code == 0x6d:                  # 16 bit ARGB 4444
        for i in range(count):
            v = struct.unpack_from('<H', payload, i * 2)[0]
            a = _c4(v >> 12)
            out[i * 4:i * 4 + 4] = bytes((_c4(v >> 8), _c4(v >> 4), _c4(v), a))
            alpha |= a != 255
    elif code == 0x7f:                  # 24 bit, stored B G R
        for i in range(count):
            b, g, r = payload[i * 3:i * 3 + 3]
            out[i * 4:i * 4 + 4] = bytes((r, g, b, 255))
    elif code == 0x7d:                  # 32 bit, stored B G R A
        for i in range(count):
            b, g, r, a = payload[i * 4:i * 4 + 4]
            out[i * 4:i * 4 + 4] = bytes((r, g, b, a))
            alpha |= a != 255
    else:
        return None
    return bytes(out), alpha


BYTES_PER_PIXEL = {0x7b: 1, 0x78: 2, 0x7e: 2, 0x6d: 2, 0x7f: 3, 0x7d: 4}


def parse_shpi(data):
    """Yields (name, width, height, rgba bytes, has_alpha) for each image in an SHPI file."""
    if data[:4] != b'SHPI':
        raise ValueError('not an SHPI file')
    _length, entries = struct.unpack_from('<II', data, 4)
    directory = []
    for i in range(entries):
        name, offset = struct.unpack_from('<4sI', data, 16 + i * 8)
        directory.append((name.rstrip(b'\0').decode('latin1'), offset))

    # a palette stored as its own entry (e.g. "!pal" or "0000" in car files) applies to all
    # indexed images without an attached palette; the first one wins
    global_palette = None
    for name, offset in directory:
        code = data[offset] & 0x7f
        width, height = struct.unpack_from('<HH', data, offset + 4)
        pal = _palette(code, width, data[offset + 16:])
        if pal is not None and global_palette is None:
            global_palette = pal

    for name, offset in directory:
        header = data[offset:offset + 16]
        code = header[0] & 0x7f
        block = int.from_bytes(header[1:4], 'little')
        width, height = struct.unpack_from('<HH', header, 4)
        if code not in BYTES_PER_PIXEL or width == 0 or height == 0:
            continue
        pixels = data[offset + 16:offset + 16 + width * height * BYTES_PER_PIXEL[code]]
        # attachments (local palette etc.) follow the image, chained by block offsets
        palette = None
        attach = offset + block if block else 0
        seen = 0
        while attach and attach + 16 <= len(data) and seen < 8:
            seen += 1
            a_header = data[attach:attach + 16]
            a_code = a_header[0] & 0x7f
            a_block = int.from_bytes(a_header[1:4], 'little')
            a_width = struct.unpack_from('<H', a_header, 4)[0]
            pal = _palette(a_code, a_width, data[attach + 16:])
            if pal is not None:
                palette = pal
            attach = attach + a_block if a_block else 0
        decoded = _decode_pixels(code, width, height, pixels, palette or global_palette)
        if decoded is None:
            continue
        rgba, has_alpha = decoded
        yield name, width, height, rgba, has_alpha


# --------------------------------------------------------------------------------------------
# PNG output

def write_png(path, width, height, rgba, with_alpha):
    rows = bytearray()
    for y in range(height):
        rows.append(0)
        line = rgba[y * width * 4:(y + 1) * width * 4]
        if with_alpha:
            rows += line
        else:
            for x in range(width):
                rows += line[x * 4:x * 4 + 3]

    def chunk(tag, payload):
        return struct.pack('>I', len(payload)) + tag + payload + struct.pack('>I', zlib.crc32(tag + payload) & 0xffffffff)

    colour_type = 6 if with_alpha else 2
    png = b'\x89PNG\r\n\x1a\n'
    png += chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, colour_type, 0, 0, 0))
    png += chunk(b'IDAT', zlib.compress(bytes(rows), 9))
    png += chunk(b'IEND', b'')
    with open(path, 'wb') as f:
        f.write(png)


# --------------------------------------------------------------------------------------------

def load_shape_file(path):
    data = open(path, 'rb').read()
    if data[:4] == b'SHPI':
        return data
    if len(data) > 2 and (((data[0] << 8) | data[1]) & 0x3eff) == 0x10fb:
        return refpack_decompress(data)
    if len(data) > 2 and data[1] == 0xfb and (data[0] & 0xfe) == 0x30:
        raise ValueError('EA Huffman compression (0x%02xfb) is not supported yet' % data[0])
    raise ValueError('neither SHPI nor RefPack')


def safe_name(name):
    keep = ''.join(c if c.isalnum() or c in '-_.' else '_' for c in name)
    return keep or 'unnamed'


def extract(path, root, output):
    try:
        shpi = load_shape_file(path)
        images = list(parse_shpi(shpi))
    except (ValueError, struct.error, IndexError) as e:
        print('skip %s: %s' % (path, e), file=sys.stderr)
        return 0
    rel = os.path.relpath(path, root) if root else os.path.basename(path)
    target = os.path.join(output, rel)
    os.makedirs(target, exist_ok=True)
    used = {}
    for name, width, height, rgba, has_alpha in images:
        base = safe_name(name)
        used[base] = used.get(base, 0) + 1
        if used[base] > 1:
            base += '_%d' % used[base]
        write_png(os.path.join(target, base + '.png'), width, height, rgba, has_alpha)
    print('%s: %d image(s)' % (rel, len(images)))
    return len(images)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('inputs', nargs='+', help='.fsh/.qfs files or directories (searched recursively)')
    parser.add_argument('-o', '--output', required=True, help='output directory')
    args = parser.parse_args()
    total = 0
    for item in args.inputs:
        if os.path.isdir(item):
            for dirpath, _dirs, files in os.walk(item):
                for f in sorted(files):
                    if f.lower().endswith(('.fsh', '.qfs')):
                        total += extract(os.path.join(dirpath, f), item, args.output)
        else:
            total += extract(item, None, args.output)
    print('%d image(s) written to %s' % (total, args.output))


if __name__ == '__main__':
    main()
