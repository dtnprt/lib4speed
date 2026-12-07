# Third-party code

The lib4speed code in this repository is MIT licensed (see `LICENSE`). Bundled third-party code keeps its own license:

| Path | Project | License |
|---|---|---|
| `third_party/LibOpenNFS/` | [LibOpenNFS](https://github.com/AmrikSadhra/LibOpenNFS) (Amrik Sadhra, Wouter Wijsman), with lib4speed changes | MIT, `third_party/LibOpenNFS/LICENSE` |
| `third_party/LibOpenNFS/lib/glm/` | [GLM](https://github.com/g-truc/glm) | MIT / Happy Bunny, `copying.txt` |
| `third_party/LibOpenNFS/lib/magic_enum/` | [magic_enum](https://github.com/Neargye/magic_enum) | MIT, see the header |
| `third_party/LibOpenNFS/lib/CrpLib/` | CrpLib (NFS4/NFS5 CRP parser), shipped with LibOpenNFS | as in LibOpenNFS |
| `third_party/imgui/` | [Dear ImGui](https://github.com/ocornut/imgui) | MIT, `third_party/imgui/LICENSE.txt` |

SDL3 and OpenGL are not bundled; they come from the system (SDL3 is zlib licensed).

## Game data

This repository contains **no** game data, executables or code from Electronic Arts. lib4speed reads the files of
an original, legally owned copy of Need for Speed III: Hot Pursuit at runtime. "Need for Speed" is a trademark of
Electronic Arts Inc. This project is not affiliated with or endorsed by Electronic Arts.
