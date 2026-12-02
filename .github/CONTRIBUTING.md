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
pixi run test     # host build and tests, with address and undefined-behaviour sanitizers: the quick loop
pixi run check    # what the Test and Lint workflows run: test, lint (format check), coverage. Run it before a pull request.
pixi run format   # formats the library and tests
pixi run docs     # builds the documentation into website/
make              # builds the V5 program (pros make works too); needs PROS
```

Every warning is an error, on the host and the V5 build. CI also builds a program against the PROS template
(`src/main.cpp`) in a new project on the latest kernel, as a team would.
