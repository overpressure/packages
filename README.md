# overpressure packages

**TL;DR:** the Arch packages that [overpressure](https://github.com/overpressure/overpressure) builds for
its headsets' system images, and each headset's image definition. Every package owns its recipe, patches,
files and tests. The packages are arranged in layers, from what any headset running Valve's Frame
userspace needs to what one headset needs. Tagged releases publish them, built in overpressure's build
image, so that an image's build downloads them instead of compiling them.

## Layers

| Folder | For | Names |
| --- | --- | --- |
| `common/` | Valve's Frame userspace on any headset | `overpressure-*` |
| `sm8250/` | the Snapdragon XR2 (SM8250) | `sm8250-*` |
| `phoenix/` | the PICO 4 | `pico4-*` |
| `hollywood/` | the Meta Quest 2: none yet | |

`headsets/<codename>/<flavour>/` holds each headset's image definition, one per flavour (the system its install
builds: `steamos`, ...). What each folder holds: [docs/reference/layout.md](docs/reference/layout.md).

## Documentation

| Document | Contents |
| --- | --- |
| [docs/reference/layout.md](docs/reference/layout.md) | the layers and other folders, what each holds, the recipes |
| [docs/reference/image-definitions.md](docs/reference/image-definitions.md) | a headset's image definition per flavour |
| [docs/develop/building.md](docs/develop/building.md) | building the packages in overpressure's build image, the checks |
| [docs/develop/releasing.md](docs/develop/releasing.md) | how CI builds them, versions, releases and how a headset uses one |

## License

The recipes and the project's own files are under [the Unlicense](LICENSE); a recipe's `license=` names
what the package it builds is under. Patches and files derived from an upstream are under its license:
[THIRD-PARTY.md](THIRD-PARTY.md).
