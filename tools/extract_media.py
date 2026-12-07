#!/usr/bin/env python3
"""Converts the NFS II SE music and movies into modern formats (needs ffmpeg).

Music:  GAMEDATA/audio/pc/*.asf (complete songs) and *.mus (interactive race music; the sections are
        listed in the matching .map, here converted as one continuous stream). EA ADPCM, 22050 Hz stereo.
Movies: FEDATA/PC/MOVIES/*.DCT (EA container, MDEC video 304x224 @ 15 fps + EA ADPCM audio).

Usage:
    extract_media.py <game dir> <output dir> [--music opus|flac|mp3] [--video mp4|webm] [--scale N] [--only music|video]

Output: <out>/music/<name>.<ext>, <out>/video/<name>.<ext>
"""
import argparse
import shutil
import subprocess
import sys
from pathlib import Path

MUSIC_CODECS = {
    "opus": ["-c:a", "libopus", "-b:a", "160k"],
    "flac": ["-c:a", "flac"],
    "mp3": ["-c:a", "libmp3lame", "-q:a", "2"],
}
VIDEO_CODECS = {
    "mp4": ["-c:v", "libx264", "-crf", "16", "-preset", "slow", "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "192k",
            "-movflags", "+faststart"],
    "webm": ["-c:v", "libvpx-vp9", "-crf", "24", "-b:v", "0", "-pix_fmt", "yuv420p", "-c:a", "libopus", "-b:a", "160k"],
}


def find_ci(root: Path, *parts: str) -> Path | None:
    """Case-insensitive path lookup (the game files are mixed case)."""
    cur = root
    for part in parts:
        match = next((p for p in cur.iterdir() if p.name.lower() == part.lower()), None) if cur.is_dir() else None
        if match is None:
            return None
        cur = match
    return cur


def run_ffmpeg(src: Path, dst: Path, args: list[str]) -> bool:
    dst.parent.mkdir(parents=True, exist_ok=True)
    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(src), *args, str(dst)]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print(f"  FAILED {src.name}: {res.stderr.strip()[:300]}", file=sys.stderr)
        return False
    return True


def convert_music(game: Path, out: Path, fmt: str) -> int:
    audio = find_ci(game, "GAMEDATA", "audio", "pc")
    if audio is None:
        print("music: GAMEDATA/audio/pc not found", file=sys.stderr)
        return 0
    files = sorted(p for p in audio.iterdir() if p.suffix.lower() in (".asf", ".mus"))
    done = 0
    for src in files:
        # .asf and .mus can share a base name (e.g. pacrock.asf = song, pacrock.mus = race music)
        dst = out / "music" / f"{src.stem.lower()}_{src.suffix[1:].lower()}.{fmt}"
        print(f"music {src.name} -> {dst.name}")
        done += run_ffmpeg(src, dst, ["-vn", *MUSIC_CODECS[fmt]])
    return done


def convert_video(game: Path, out: Path, fmt: str, scale: int) -> int:
    movies = find_ci(game, "FEDATA", "PC", "MOVIES")
    if movies is None:
        print("video: FEDATA/PC/MOVIES not found", file=sys.stderr)
        return 0
    files = sorted(p for p in movies.iterdir() if p.suffix.lower() == ".dct")
    vf = ["-vf", f"scale=iw*{scale}:ih*{scale}:flags=lanczos"] if scale > 1 else []
    done = 0
    for src in files:
        dst = out / "video" / f"{src.stem.lower()}.{fmt}"
        print(f"video {src.name} -> {dst.name}")
        done += run_ffmpeg(src, dst, [*vf, *VIDEO_CODECS[fmt]])
    return done


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("game", type=Path, help="NFS II SE directory (with GAMEDATA and FEDATA)")
    ap.add_argument("out", type=Path, help="output directory")
    ap.add_argument("--music", choices=MUSIC_CODECS, default="opus")
    ap.add_argument("--video", choices=VIDEO_CODECS, default="mp4")
    ap.add_argument("--scale", type=int, default=1, help="integer upscale factor for the movies (e.g. 3 -> 912x672)")
    ap.add_argument("--only", choices=("music", "video"))
    a = ap.parse_args()
    if shutil.which("ffmpeg") is None:
        print("ffmpeg not found", file=sys.stderr)
        return 1
    n = 0
    if a.only in (None, "music"):
        n += convert_music(a.game, a.out, a.music)
    if a.only in (None, "video"):
        n += convert_video(a.game, a.out, a.video, a.scale)
    print(f"{n} files converted to {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
