# LUMOS-App-Camera

Camera viewfinder and photo capture application for [LUMOS](https://github.com/Open-System-Query/lumos).

[![License: GPL-3.0-only](https://img.shields.io/badge/License-GPL--3.0--only-blue.svg)](LICENSE)

<p>
  <img src="docs/media/preview.png" alt="LUMOS Camera" width="280" />
</p>

---

## Features

- Live viewfinder supporting rear and front cameras, flash and torch modes, and composition grid overlay.
- Hardware shutter and on-screen capture with single-shot and burst photo saving.
- Orientation-aware capture pipeline and review handoff to Photos.

## Manifest

| Field | Value |
| --- | --- |
| **App ID** | `camera` |
| **Category** | Media |
| **Permissions** | `hardware.camera`, `storage.media` |
| **SDK Services** | `Camera`, `Display`, `System` |

## Storage

- `/data/lumos/Photos/`: captured still images (`IMG_*.png`)

## Building

Built independently against `LUMOS.Sdk` and packaged as a `.lumos` app:

```sh
# Standalone check
dotnet build Source/LUMOS.App.Camera/LUMOS.App.Camera.csproj -c Release

# Package and install over USB
ldb pack . ./camera.lumos
ldb install ./camera.lumos
```

## License

GPL-3.0-only. See [LICENSE](LICENSE).
