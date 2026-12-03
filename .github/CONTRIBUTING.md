# Contributing

Work happens on branches merged into `main` through pull requests, one change per pull request.

## Environment

Two separate setups, by what they are for:

- **Library development** (host build, tests, formatting, docs): install [pixi](https://pixi.sh). `pixi.toml` pins
  every tool and defines the commands below; `pixi run` sets up the environment on first use.
- **The V5 build and uploading**: PROS, exactly as teams use it. Install the PROS VS Code extension and accept its
  update prompts, so you build with the same CLI and toolchain as teams. CI builds with the latest PROS release too.

## Commands

```sh
pixi run test     # host build and tests, with address and undefined-behavior sanitizers: the quick loop
pixi run lint     # fails if anything is not formatted
pixi run coverage # runs the tests, then reports which lines they ran
pixi run format   # formats the library and tests
pixi run docs     # builds the documentation into website/
make              # builds the V5 program (pros make works too); needs PROS
```

Every warning is an error, on the host and the V5 build. CI also builds a program against the PROS template
(`src/main.cpp`) in a new project on the latest kernel, as a team would.

## Releasing

Push a version tag. CI builds the template with that version, tests it, and attaches it to a GitHub release.

```sh
git tag v1.2.0
git push origin v1.2.0
```

A tag with a suffix, like `v1.2.0-beta.1`, makes a prerelease, which goes to the beta depot instead of the stable one.
