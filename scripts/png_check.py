#!/usr/bin/env python3
import argparse, json, struct, sys, zlib

def read_png(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG")
    pos = 8
    width = height = bit_depth = color_type = None
    idat = bytearray()
    while pos < len(data):
        (length,) = struct.unpack(">I", data[pos:pos+4]); pos += 4
        chunk_type = data[pos:pos+4]; pos += 4
        chunk = data[pos:pos+length]; pos += length
        pos += 4  # crc
        if chunk_type == b"IHDR":
            width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(">IIBBBBB", chunk)
            if interlace != 0:
                raise ValueError("interlaced PNG not supported")
        elif chunk_type == b"IDAT":
            idat.extend(chunk)
        elif chunk_type == b"IEND":
            break
    if bit_depth != 8 or color_type not in (2, 6):
        raise ValueError(f"unsupported PNG: bit_depth={bit_depth} color_type={color_type}")
    channels = 3 if color_type == 2 else 4
    raw = zlib.decompress(bytes(idat))
    stride = width * channels
    prev = bytearray(stride)
    rows = []
    off = 0
    for y in range(height):
        filt = raw[off]; off += 1
        row = bytearray(raw[off:off+stride]); off += stride
        # unfilter
        for x in range(stride):
            left = row[x - channels] if x >= channels else 0
            up = prev[x]
            ul = prev[x - channels] if x >= channels else 0
            val = row[x]
            if filt == 0:
                pass
            elif filt == 1:
                val = (val + left) & 0xff
            elif filt == 2:
                val = (val + up) & 0xff
            elif filt == 3:
                val = (val + ((left + up) // 2)) & 0xff
            elif filt == 4:
                # paeth
                p = left + up - ul
                pa = abs(p - left); pb = abs(p - up); pc = abs(p - ul)
                if pa <= pb and pa <= pc:
                    pred = left
                elif pb <= pc:
                    pred = up
                else:
                    pred = ul
                val = (val + pred) & 0xff
            else:
                raise ValueError(f"unknown filter {filt}")
            row[x] = val
        rows.append(row)
        prev = row
    # build pixel list
    pixels = []
    for row in rows:
        for x in range(width):
            i = x * channels
            r, g, b = row[i], row[i+1], row[i+2]
            pixels.append((r, g, b))
    return width, height, pixels

def try_pil(path):
    try:
        from PIL import Image
    except Exception:
        return None
    im = Image.open(path).convert("RGB")
    w, h = im.size
    px = list(im.getdata())
    return w, h, px

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--min-stddev", type=float, default=5.0)
    ap.add_argument("--min-coverage", type=float, default=0.01)
    ap.add_argument("--expect-size", type=str, default=None)
    args = ap.parse_args()
    try:
        w, h, pixels = read_png(args.file)
    except Exception as e:
        # fallback to PIL
        res = try_pil(args.file)
        if res is None:
            print(json.dumps({"error": str(e)})); sys.exit(2)
        w, h, pixels = res

    n = len(pixels)
    # mean/stddev over luminance
    lum = [0.299*p[0]+0.587*p[1]+0.114*p[2] for p in pixels]
    mean = sum(lum)/n
    var = sum((v-mean)**2 for v in lum)/n
    std = var**0.5
    mn = min(lum); mx = max(lum)
    # unique colors sampled
    sample = pixels if n <= 100000 else pixels[::max(1, n//100000)]
    uniq = len(set(sample))
    # background = corner pixel
    bg = pixels[0]
    diff = sum(1 for p in pixels if p != bg)
    coverage = diff / n
    size_ok = True
    if args.expect_size:
        ew, eh = args.expect_size.lower().split("x")
        size_ok = (w == int(ew) and h == int(eh))
    pass_std = std >= args.min_stddev
    pass_cov = coverage >= args.min_coverage
    passed = size_ok and pass_std and pass_cov
    summary = {
        "file": args.file,
        "width": w, "height": h,
        "mean": round(mean, 3),
        "stddev": round(std, 3),
        "min": round(mn, 3),
        "max": round(mx, 3),
        "unique_colors_sampled": uniq,
        "coverage": round(coverage, 4),
        "size_ok": size_ok,
        "PASS" if passed else "FAIL": True,
    }
    # print PASS/FAIL marker
    print(json.dumps(summary))
    print("PASS" if passed else "FAIL")
    sys.exit(0 if passed else 1)

if __name__ == "__main__":
    main()
