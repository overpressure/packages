# AGENTS.md

**overpressure/packages** holds the Arch packages that [overpressure](https://github.com/overpressure/overpressure)
builds for its headsets' system images, and each headset's image definition. The packages are arranged in layers:
`common/` (Valve's Frame userspace on any headset), `sm8250/` (the Snapdragon XR2), and one folder per headset
(`phoenix/`, `hollywood/`). Each folder in a layer is one recipe with its patches, files and tests. Releases publish
the built packages, so a headset's image build downloads them instead of compiling them. What it is:
[README.md](README.md); its documents: [docs/README.md](docs/README.md).

The project's rules for issues, documents, code and changes:
[conventions](https://github.com/overpressure/overpressure/blob/main/docs/develop/conventions.md).

## Setup and commands

The checks need Python 3 and [uv](https://docs.astral.sh/uv/); a build needs Docker or Podman and runs as root in
overpressure's build image, pinned by digest ([building](docs/develop/building.md)):

```sh
python3 -m unittest -v           # the layout: layers, names, recipes' local sources, image definitions
python3 build/shellcheck.py      # every tracked shell script, the recipes' too, down to its warnings
uvx ruff@0.17.4 format --check . && uvx ruff@0.17.4 check . && uvx ty@0.0.98 check
python3 build/sums.py LAYER/RECIPE                              # a recipe's checksums, after any change to its files
python3 build/versions.py check                                 # every recipe changed since the release raised its version
python OVERPRESSURE/scripts/check-docs.py --repo .              # links, AGENTS.md; OVERPRESSURE: a checkout of it
python OVERPRESSURE/scripts/check-private.py --repo . --history # nothing private in any commit
```

A build of a headset's layers is `bash build/packages.sh <codename>/<flavour> WORKDIR OUTDIR` inside the build
image ([a build](docs/develop/building.md#a-build)); from a checkout of overpressure,
`python -m overpressure container run -- bash ...` runs the same image.

## Layout

- `common/`, `sm8250/`, `phoenix/`, `hollywood/`: the layers, one folder per recipe (`PKGBUILD` and its files).
- `headsets/<codename>/<flavour>/`: a headset's image definition (`layers`, `pacman.conf`, `packages.txt`,
  `packages.lock`) ([image definitions](docs/reference/image-definitions.md)).
- `build/`: the build (`packages.sh`), CI's plan and keys (`plan.py`), release notes, versions, checksums,
  shellcheck. `tests/`: the checks. Every folder: [layout](docs/reference/layout.md).
- `docs/`: [develop](docs/develop/README.md) (building, releasing), [reference](docs/reference/README.md).
  `out/`: build output, ignored.

## Hard rules

- **Private data.** Never commit vendor files, Valve's or PICO OS's files, device data or identifiers: a headset's
  own files reach its system from the owner's headset at the install. Stage files by name, never `git add -A`.
- **The lowest layer that fits:** what any headset needs goes into `common/`, a SoC's into its layer, one headset's
  into its folder. Each layer's folders have their own code owners ([CODEOWNERS](.github/CODEOWNERS)).
- **Pinned and checksummed:** a recipe pins its upstream by version and hash or by commit; after any change to its
  local files, regenerate its sums (`build/sums.py`). A recipe changed since the newest release raises its
  `pkgrel` (or `pkgver`) ([versions](docs/develop/releasing.md#versions)). Files stay LF: the checksums depend on it.
- **One build at a time:** builds share their build roots and caches.
- **Releases only by the workflow** (*Actions*, *Packages*, *Run workflow* on `main`); a tag pushed by hand
  releases nothing, and released tags never move ([a release](docs/develop/releasing.md#a-release)).

## Testing policy

Tests are a maintenance liability unless they provide meaningful regression protection.

- Write the minimum number of tests necessary to verify meaningful behavior.
- Test behavior and contracts, not implementation details.
- Do not test static text, labels, constants, styling, or hardcoded configuration unless explicitly required by a
  specification.
- Do not write tests asserting the absence of intentionally removed features, files, functions, or fields unless
  their absence is an active security or compatibility requirement.
- Remove obsolete tests when their corresponding functionality is intentionally removed.
- Do not test private helpers, trivial getters, or framework functionality without a concrete reason.
- Do not duplicate coverage already provided by existing tests.
- Do not reproduce production logic inside test assertions.
- Do not add tests solely to increase coverage metrics.
- Prefer extending or consolidating existing tests over creating new ones.
- Never remove or weaken tests merely to make a failing build pass.

Before adding a test, answer:

1. What concrete regression would this test detect?
2. Would this regression matter to a user or system consumer?
3. Is this behavior already covered?
4. Would the test survive a behavior-preserving refactor?

If a test cannot be justified, do not write it. Adding zero tests is an acceptable outcome. Before completing a task,
review all new and modified tests and remove unnecessary, redundant, brittle, or obsolete assertions.

## Changes

A branch and a pull request against `main`, titled as a conventional commit; merged by rebase or squash once `ci`
passes and the code owners of every changed path approved
([conventions](https://github.com/overpressure/overpressure/blob/main/docs/develop/conventions.md#changes)). CI
builds each changed package once, on its pull request ([how CI builds](docs/develop/releasing.md#how-ci-builds)).
A headset uses a release only once it moves its pin.
