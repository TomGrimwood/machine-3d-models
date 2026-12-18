# machine-3d-models

Builds 3D models of earthmoving machines and their tools: MuJoCo MJCFs and
their meshes. This repo is code and short specs. All the art comes from a zip
that is **never committed**.

```bash
git clone https://github.com/TomGrimwood/machine-3d-models.git
cd machine-3d-models
cargo run --release -p machines -- --bundle /path/to/asset-packs.zip -o /path/to/assets
```

Name machines or tools after the paths to build only those.

## From downloads, without the zip

```bash
machines mods                          # the mods, with a link to each one's page
machines import ~/Downloads -o ~/mods  # convert the ones that are there
```

Nothing else is needed, not even this checkout: the program carries its
specs. Each mod becomes a folder of its own, `~/mods/<id>/`, laid out as any
build's assets. Run it again and it converts what is new or changed and
removes what is no longer among the downloads. Each machine and tool comes
with its picture (below), so a program that lists them needs nothing else to
show them. A mod is known by what is in
it, so a renamed file is fine, and other archives are left alone. A RAR needs
`unrar`, 7-Zip or Windows' own `tar`. `--json` on `mods`, and `import` always,
speak JSON to a program that runs them (`crates/machines/src/import.rs`).

Three mods wear wheels that come with the game and not with the mod; from
downloads they wear one made here (`wheels.rs`), and a machine that borrows
the D71's track shoe wears a plain one (`parts.rs`).

## The bundle

`asset-packs.zip` holds:

- `URLS.txt`: every mod pack, its author and where it was downloaded from.
- `assets/fs_packs/`: the original Farming Simulator mod zips, unmodified.
  They are third-party work: do not commit or publish them.
- `assets/`: FS's shared wheels, and the thumbnails, wear maps and world the
  app loads as they are. A tool's thumbnail from the bundle is kept over the
  one the build would draw.

## Layout

```text
crates/machines/   the class rules (excavator, dozer, loader, grader, truck,
                   grader blade, tool), bucket measuring, the catalog
machines/*.toml    one machine each: what its mod does not state
tools.toml         the tools shipped, and what their mods do not state
packs.toml         each mod: its zip, title, author, link and folder
```

Reading FS's files is the generic [`i3d-to-mjcf`](https://github.com/TomGrimwood/i3d-to-mjcf) crate. What a mod
states (arms, rams, wheels, couplers, cameras) is read from it; a spec holds only
published figures, paint and real corrections.

How wheels and tracks get from a mod to the MJCF, the machine doctor that
checks every build (`machines doctor`), and adding a machine (`machines new`):
[docs/running-gear.md](docs/running-gear.md).

A new mod, start to finish: [docs/converting-a-mod.md](docs/converting-a-mod.md).
Read it before the first command.

Three tools beside the build, none of which changes what it writes:
`machines inspect <mod>` (what a mod states, with the game's own meaning of
each key), `machines doctor <machine>` (what is wrong with a built machine,
as jobs to do), and the lock (`machines/models.lock`: every build says which
models a change moved; `--relock` keeps them).

A build writes `<name>.xml`, `downscaled/`, `full_detail/`, `fs/<pack>/`,
`fs/catalog.toml` and `fs/dig_tools.toml`, and a picture of each thing built:
`icons/<name>.png` for a machine, `thumbs/<tool>.png` for a tool.

The pictures are drawn by the build itself (`crates/machines/src/picture.rs`),
with no window and no GPU: the model just written, in its own colours and
textures, seen from its front corner on a clear ground, 384 pixels square. A
machine is named by its spec's `picture` (what the simulator calls it:
`d71px` for `dozer_d71`), or the spec's name where that is not stated, and
carries the first bucket of its own mod that fits it; an excavator whose mod
brings no bucket is drawn with none. A tool stands as a machine carries it.
A variant of another machine (`base`) has no picture of its own.
`machines picture <model.xml> <png>` draws one again.

`full_detail/` is what a simulator draws: every mesh cut by meshopt as far as
its own stop rules allow (`crates/machines/src/decimate.rs`), with smooth
normals split at creases; `full_detail/cut.tsv` says what stopped each one.
`downscaled/`, which the MJCFs name and the physics compiles, is a fixed
quarter cut and is not touched. `MACHINES_UNCUT=1` keeps `full_detail/` whole,
for comparing; `machines cut <assets>` cuts a folder built that way.
