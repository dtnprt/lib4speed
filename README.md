<p align="center"><img src="docs/logo/logo.png" alt="lib4speed" width="720"></p>

# lib4speed

An open source engine for the late-90s Need for Speed games, written from scratch in C++20 with SDL3 and OpenGL.
The engine is built around **Need for Speed: High Stakes** (NFS4): its tracks, car physics and computer drivers are
rebuilt and checked against the original game. Need for Speed III: Hot Pursuit and Need for Speed II SE are ported
onto it, with the goal of driving every car on every track, cross-platform and with 1-4 player split-screen.

lib4speed contains **no game data**. You need the files of an original copy of the game.

<p align="center">
  <img src="docs/screenshots/nfs4-hills.jpg" alt="NFS4 Hills in lib4speed" width="49%">
  <img src="docs/screenshots/nfs3-opponents.jpg" alt="NFS III Hometown with opponents" width="49%">
</p>

> Work in progress. What works today:
> - NFS III and NFS4 tracks, cars with their physics, cameras, HUD, engine and tyre sound, particles.
> - NFS4's computer drivers, ported from the original and compared with it value by value: racers, traffic and the
>   Hot Pursuit police (patrol, chases, busts, roadblocks, the radio dispatcher).
>
> Menus, race rules and many effects are still being built. See [docs/todo.md](docs/todo.md).

## Building

Requirements: CMake ≥ 3.16, a C++20 compiler (GCC, Clang or MSVC), SDL3 and OpenGL development files.

```sh
cmake -B build
cmake --build build -j
```

Targets: `lib4speed-viewer` (the engine), `lib4speed-launcher` (front end), `nfs3-trackinfo` / `nfs2se-trackinfo`
(loader checks).

## Running

Point the viewer at a track folder of your installation:

```sh
build/lib4speed-viewer <nfs3>/gamedata/tracks/trk000 --car corv --opponents 7    # NFS III
build/lib4speed-viewer <nfs4>/DATA/TRACKS/HILLS --car CCOR --traffic             # NFS4 with traffic
L4S_POLICE=3 build/lib4speed-viewer <nfs4>/DATA/TRACKS/HILLS --car CCOR --traffic # ... and police
```

| Key | Action |
|---|---|
| Arrow keys | drive |
| C | cycle camera views |
| P | cycle paint |
| F9 | screenshot (`lib4speed_<n>.png`) |

Useful options: `--car <name>`, `--paint <n>`, `--opponents <n>`, `--wet`, `--lights`, `--manual`, `--size WxH`.

## Tools

Python 3 scripts in `tools/`: `fsh_tool.py` (FSH/QFS textures), `extract_media.py`, `extract_textures.py`,
`check_missing_files.py`, `make_nfs3_install_win.py`.

## License

lib4speed is MIT licensed, see [LICENSE](LICENSE). Bundled third-party code keeps its own licenses, see
[THIRD_PARTY.md](THIRD_PARTY.md). Based on [LibOpenNFS](https://github.com/AmrikSadhra/LibOpenNFS) by Amrik Sadhra.

"Need for Speed" is a trademark of Electronic Arts Inc. This project is not affiliated with or endorsed by
Electronic Arts.
