# Raven Analog

Analog mod, made by the same developers as C5VRX

**Install only one analog mod at a time.** Deselect Analog FPV and stop standalone Raven before using this mod.

Raven adds **Raven Analog** to **Select Aircraft** on DJI Goggles 3 running firmware **01.00.1600**. Open the TinkerGlass Mods console for band search and channels. The receiver uses the gogglesâ€™ radio for 5.8 GHz analog video. The digital link is unavailable in analog mode.

This is an alpha build. The package and install planner have been tested on the host. Operation on goggles still needs verification.

## Installation

This repository supplies the TinkerGlass version. TinkerGlass manages installation and removal. Your existing background and sound mods remain in charge. For the standalone web flasher and N3 builds, see [Raven](https://github.com/raven-analog/raven).

A [release](https://github.com/raven-analog/tinkerglass-mod-raven/releases) provides `tinkerglass-mod.zip`. A successful source sync also provides a test archive in [Actions](https://github.com/raven-analog/tinkerglass-mod-raven/actions/workflows/sync.yml). A test archive does not publish a release.

## Source and builds

Raven is developed in [raven-analog/raven](https://github.com/raven-analog/raven). Please submit [issues](https://github.com/raven-analog/raven/issues) and receiver changes there. [SOURCE.json](SOURCE.json) pins the Raven commit used to generate this tree, including the source and build scripts for the two G3 receiver images. The [build instructions](https://github.com/raven-analog/raven/blob/v0.1.9.2/tinkerglass/README.md) describe how to regenerate them.

To build from this checkout, install Node 24, pnpm 12.23.0 and the Android NDK, set `ANDROID_NDK_HOME`, and run these commands from the parent directory.

```sh
git clone https://github.com/tinkerglass-org/tinkerglass.git
cd tinkerglass
git checkout 27ce5cb5b4efb7c64e112eaace8b85d094d12366
pnpm install --frozen-lockfile
./tg dev pack --dir=../tinkerglass-mod-raven
```

The archive is written to `tinkerglass/out/tinkerglass-mod.zip`.

## Sync and release

- **Sync Raven** checks every hour for a new stable [Raven](https://github.com/raven-analog/raven) release and mirrors it, so all work happens in Raven and this repository only follows. A release without the TinkerGlass export (`host/raven_analog/tg_mod.py`) or older than the current mirror is skipped. Run the workflow manually with a version branch such as `v0.1.9.2` to test a branch.
- The workflow builds the G3 mod and checks compatibility with the TinkerGlass planner before replacing `src/`, `assets/`, `mod.json`, `SOURCE.json` and `NOTICE`. The workflows and this README stay in this repository.
- The marketplace version comes from `tinkerglass/MOD_VERSION` in Raven. Bump it in Raven before the next mod release. Only a matching `v<version>` tag pushed here runs the [TinkerGlass release workflow](https://github.com/tinkerglass-org/tinkerglass/blob/27ce5cb5b4efb7c64e112eaace8b85d094d12366/.github/workflows/mod-release.yml), which signs, publishes and announces the package.

## License

[AGPL-3.0-or-later](LICENSE). See [NOTICE](NOTICE) and the [OpenDJI license](src/receiver/LICENSE.OpenDJI) for credits and third-party terms.
