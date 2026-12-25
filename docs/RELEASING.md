# Releasing costar

A release is a `v<version>` tag. Pushing it runs
[`.github/workflows/release.yml`](../.github/workflows/release.yml), which
publishes:
- the GitHub release `v<version>`, with:
  - `costar-<version>-ubuntu-24.04-x86_64.tar.gz` and
    `costar-<version>-ubuntu-24.04-aarch64.tar.gz`, the install tarballs that
    the action ([`action.yml`](../action.yml)) installs;
  - the Python client's sdist and wheel;
- the image `ghcr.io/zacharyvmm/costar:<version>`, also tagged
  `<major>.<minor>` and `latest`.

The action needs no publishing of its own: `uses: zacharyvmm/costar@v<version>`
is that tag of this repository, and it installs that tag's tarball.

## Versions

costar is 0.x. A release with new features, or a change to the host ABI
(`include/costar_host.h`), the scenario format or the CMake functions, bumps
the minor version (0.2.0 → 0.3.0). One with only fixes bumps the patch
(0.2.0 → 0.2.1). The installed package is `SameMinorVersion`, so projects
asking for `find_package(costar 0.2)` accept 0.2.x but not 0.3.

## Steps

1. **Bump the version** on `main`, in one commit:
   - `project(costar VERSION ...)` in [`CMakeLists.txt`](../CMakeLists.txt);
   - `version` in [`python/pyproject.toml`](../python/pyproject.toml);
   - after a minor bump, `find_package(costar 0.N ...)` in
     [`examples/consumer`](../examples/consumer/CMakeLists.txt) (costar's
     tests fail until it matches), the README and
     [ARCHITECTURE.md](ARCHITECTURE.md);
   - the versions in the README's examples (`@v<version>`, the image tags,
     the tarball and wheel URLs).

   `git grep -n` for the old version finds them.
   [`tools/release/check-version.sh`](../tools/release/check-version.sh)
   checks that the first two agree, and that a tag matches them.
2. **Dry run.** In GitHub, Actions → Release → Run workflow, on `main`. It
   checks the versions, builds and tests in Release, packages a tarball
   for x86_64 and one for arm64, checks that `examples/consumer` builds against each, builds the
   Python client, and builds the image (running costar's tests in it). It
   publishes nothing; the tarballs and the Python packages are the run's
   `release-assets-x86_64` and `release-assets-aarch64` artifacts.
3. **Tag and push:**
   ```bash
   git tag -a v0.2.0 -m "costar 0.2.0"
   git push origin v0.2.0
   ```
   If the tag doesn't match `project(costar VERSION)`, the first job fails
   and says so; nothing is published.
4. **Check the release:**
   - the release page has both tarballs, the sdist and the wheel, and its
     generated notes. Edit the notes to say what changed for users (new
     scenario keys, CLI flags, ABI changes that need images rebuilt);
   - `docker pull ghcr.io/zacharyvmm/costar:0.2.0`;
   - a workflow with `uses: zacharyvmm/costar@v0.2.0` installs it.
5. **The first release only:** the image's package on GHCR is private at
   first. In its package settings, make it public, and connect it to this
   repository.

A tag with a pre-release suffix is a pre-release of the version in
`CMakeLists.txt` and `pyproject.toml`, which stay `0.3.0` (CMake versions
can't have a suffix). The suffix is `alpha`, `beta` or `rc`, a dot, and a
number without leading zeros (`v0.3.0-alpha.1`, `v0.3.0-beta.2`,
`v0.3.0-rc.10`). Semantic versioning and Python's versions (PEP 440) both
treat these as pre-releases, order them the same way (`rc.2` before
`rc.10`), and map them one to one. Other suffixes are refused.
- the GitHub release is `v0.3.0-rc.1`, marked as a pre-release;
- the tarballs are `costar-0.3.0-rc.1-ubuntu-24.04-<arch>.tar.gz`, and the
  wheel's version is `0.3.0rc1` (pip's spelling: `-beta.2` is `b2`);
- the image gets only the `0.3.0-rc.1` tag, not `0.3` or `latest`;
- the action installs it when asked by name:
  `uses: zacharyvmm/costar@v0.3.0-rc.1` with `version: 0.3.0-rc.1`. (Without
  `version`, it looks for the release `v0.3.0`.)

The installed CMake package says `0.3.0`.

## The QEMU plugin's licence

The tarballs and the image have costar's QEMU plugin (`lib/costar/costar-qemu-clock.so`),
which is under the GPL, version 2 or later; everything else of costar's is under the
MIT licence. The GPL asks that whoever gets the binary can get its source too, so
`cmake --install` puts these beside it, and a test checks that they build it:
- `share/costar/src/costar/qemu/plugin/costar_qemu_clock.c`, whose first lines say how
  to build it, and `share/costar/src/costar/qemu/protocol.h`, which it includes;
- `share/costar/LICENSES/GPL-2.0-or-later.txt`.

QEMU itself isn't in any of them. Keep the plugin a program that only QEMU loads:
linked into costar, it would put costar under the GPL as well.

## When it fails

Nothing is published until the tarball, the Python packages and the image
have been built and tested; the image is pushed before the GitHub release is
made. To redo a release, fix `main`, then move the tag:

```bash
git push --delete origin v0.2.0 && git tag -d v0.2.0
git tag -a v0.2.0 -m "costar 0.2.0" && git push origin v0.2.0
```

Delete the GitHub release first if it was made. A rerun pushes the image's
tags again, over the old ones. Once a release has been used, don't move its
tag: make a patch release.

## Not published

- **PyPI.** The name `costar` there is another project's, so the client is
  installed from the release's wheel, or from `python/`.
- **Other platforms.** The tarballs are for Ubuntu 24.04 (its glibc,
  Boost.Context 1.83), on x86_64 and arm64. Elsewhere, macOS and Windows
  included, build from source.
- **An arm64 image.** The container image is for x86_64 only.
