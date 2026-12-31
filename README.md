# MeshForge

Repair meshes and rebuild their topology: a mesh repair and retopology application for
Linux. MeshForge turns broken meshes from scans, sculpts and other modellers into clean,
closed solids — closing holes and fixing non-manifold edges, flipped normals and
self-intersections — then rebuilds their topology as clean quads, automatically or by
hand, ready for printing, casting or further work. It imports STL, OBJ, PLY, XYZ and E57
point clouds, glTF, GLB, 3MF and Blender `.blend`, and exports STL, OBJ, PLY, glTF, GLB,
3MF and `.blend`.

**Version:** 1.0.0 — Thursday 31 December 2026
**Flatpak ID:** `io.github.archerprojects.MeshForge`
**Platform:** Linux (Flatpak) · Wayland and X11 · x86_64
**Developer:** archerprojects — GitHub [@archerprojects](https://github.com/archerprojects)
**Licence:** GPL-3.0-or-later (see [`LICENSE`](LICENSE) and [`THIRD_PARTY.md`](THIRD_PARTY.md))

---

## Screenshots

*Inspect & Repair:*

![Inspect & Repair](screenshots/meshforge1.png)

*Generate:*

![Generate](screenshots/meshforge2.png)

*Vertex Groups:*

![Vertex Groups](screenshots/meshforge3.png)

---

## Install

MeshForge is currently released **on GitHub only**: it is not on Flathub. Each release on the
[releases page](https://github.com/archerprojects/meshforge/releases) has a `.flatpak`
file that is **not self-contained**. It requires the *runtime*: **freedesktop 26.08 runtime**,
that is supplied from Flathub.

> [!IMPORTANT]
> **Install with the commands below. Don't use Software Manager or any other app store
> or Flatpak manager.** They install it system-wide, and an older copy in your home
> installation keeps starting instead. The commands use `--user`, which puts MeshForge
> in your own home installation.

### Required runtimes

MeshForge requires the following runtimes to be installed on your system:

- [`org.freedesktop.Platform//26.08`](https://freedesktop-sdk.io/)
- [`org.freedesktop.Platform.GL.default//26.08`](https://gitlab.com/freedesktop-sdk/freedesktop-sdk) (installed with the runtime)
- NVIDIA cards: [`org.freedesktop.Platform.GL.nvidia`](https://github.com/flathub/org.freedesktop.Platform.GL.nvidia), matching your driver (installed with the runtime)

**1. Flatpak and the Flathub remote (once per machine).** Linux Mint and Fedora already
have Flatpak; on Ubuntu or Debian, first run `sudo apt install flatpak` (other systems:
[Flatpak setup](https://flatpak.org/setup/)). Then add Flathub, where the runtime comes
from ([Flathub's repository file](https://dl.flathub.org/repo/flathub.flatpakrepo)):

```bash
flatpak remote-add --if-not-exists --user flathub https://dl.flathub.org/repo/flathub.flatpakrepo
```

**2. The runtime (once per machine).** `org.freedesktop.Platform//26.08`, from the
[freedesktop SDK project](https://freedesktop-sdk.io/) (see also Flatpak's
[list of runtimes](https://docs.flatpak.org/en/latest/available-runtimes.html)). Flatpak
also fetches its graphics and language extensions with it, including the driver extension
that matches your graphics card.

```bash
flatpak install -y --user flathub org.freedesktop.Platform//26.08
```

**3. MeshForge (to install, and to update).**

> [!TIP]
> Download the `.flatpak` file (for example `MeshForge-1.0.0-x86_64.flatpak`)
> from the **Assets** list at the bottom of the latest release:
> https://github.com/archerprojects/meshforge/releases/latest
>
> Your browser saves it to your **Downloads** folder. Then paste the command below. It
> installs the newest MeshForge file in Downloads into your home installation; you
> don't need to change folder or type the version.

```bash
flatpak install -y --user --reinstall "$(ls -t ~/Downloads/MeshForge-*-x86_64.flatpak | head -1)"
```

**4. Run.** Open **MeshForge** from the Graphics menu, or:

```bash
flatpak run io.github.archerprojects.MeshForge
```

### Update

Download the new `.flatpak` from the latest release and paste the step 3 command again.
It replaces the copy in your home installation. Your settings and keymaps are kept: they
live in `~/.var/app/io.github.archerprojects.MeshForge/`, outside the app, and installing
never touches them. Your meshes are wherever you saved them.
If it says "This version … is already installed", you already have the latest release.
The runtime (steps 1 and 2) is not needed again.

### If an older version keeps starting

A copy installed system-wide (for example by Software Manager) never starts while a copy
sits in your home installation. Download the latest release and paste the step 3 command:
the copy it puts in your home installation is the one that starts. To see every copy:

```bash
flatpak list --app --columns=application,version,installation | grep -i meshforge
```

### Uninstall

Remove every copy (your settings in `~/.var/app/` are kept unless you delete them):

```bash
flatpak uninstall --user io.github.archerprojects.MeshForge
flatpak uninstall --system io.github.archerprojects.MeshForge
```

The second line asks for your password, and says nothing is installed if there is no
system-wide copy.

---

## Build from source (developers only, not needed to install)

MeshForge is written in Rust (winit, wgpu and egui). Rust 1.95 or newer builds it;
[rustup](https://rustup.rs/) installs the toolchain. `--locked` builds exactly the crate
versions in `Cargo.lock`.

```bash
cargo run -p meshforge                              # run while developing
cargo build --workspace --release --locked          # release build: target/release/meshforge
cargo test --workspace --locked                     # the tests
```

To build the Flatpak bundle yourself you need **flatpak** and **flatpak-builder**, and
the freedesktop **SDK 26.08** with its **Rust extension**:

```bash
flatpak install flathub org.freedesktop.Platform//26.08 org.freedesktop.Sdk//26.08 org.freedesktop.Sdk.Extension.rust-stable//26.08
```

Then, from the repository folder (regenerate `cargo-sources.json` first whenever
`Cargo.lock`'s external crates change, with `flatpak-cargo-generator.py` from
[flatpak-builder-tools](https://github.com/flatpak/flatpak-builder-tools)):

```bash
python3 flatpak-cargo-generator.py Cargo.lock -o packaging/flatpak/cargo-sources.json
flatpak-builder --install-deps-from=flathub --force-clean --repo=repo build-dir packaging/flatpak/io.github.archerprojects.MeshForge.yml
flatpak build-bundle repo MeshForge-1.0.0-x86_64.flatpak io.github.archerprojects.MeshForge --runtime-repo=https://flathub.org/repo/flathub.flatpakrepo
```

---

## Credits & Licensing

MeshForge is free software under the GNU General Public License, version 3 or later
([`LICENSE`](LICENSE)). The licences of the crates it is built from, and of the two
methods it ports — Instant Meshes' quad extraction and QuadriFlow's flow stage, both
under the BSD licence — are in [`THIRD_PARTY.md`](THIRD_PARTY.md).

MeshForge is not affiliated with or endorsed by the Blender Foundation. "Blender" is used
only to name a file format MeshForge reads and writes and the vertex-group concept it
mirrors.

---

*End README.md — version 1.0.0 — Thursday 31 December 2026*
