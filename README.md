# Pitstop Lessons

The lesson catalog for [Pitstop](https://github.com/jvaughn818/Pitstop), the
browser-based IDE for learning FRC robot programming. The hosted service reads
this repository (`LESSONS_CATALOG_REPO=jvaughn818/Pitstop-Lessons`), so a
change merged to `main` reaches students within about a minute, with no
Pitstop release.

## Layout

```text
modules.json              the catalog manifest (schemaVersion 1)
guides/whats-new-2027.md  the What's New tab's 2026 → 2027 guide
modules/<id>/             one complete starting project per lesson
```

`plain-java` lessons run from the editor's ▷ button. `robot` lessons are
Gradle/WPILib projects run from Pitstop's Driver Station. The full format, the
lesson style and the `lesson:` links in guides are described in Pitstop's
[lesson authoring guide](https://github.com/jvaughn818/Pitstop/blob/main/docs/lessons/authoring-modules.md).

## Keeping it in sync with Pitstop

This repository mirrors `catalog/` in the Pitstop repository, which is also
baked into the workspace image (its Gradle cache is primed from it), and
Pitstop's tests check the manifest and the guide's lesson links. Make
lesson changes in Pitstop's `catalog/` first, then copy them here from a
Pitstop checkout next to this one:

```bash
git rm -q -r modules modules.json guides
git -C ../Pitstop archive HEAD:catalog | tar -x -C .
git add -A && git commit -m "Sync with Pitstop catalog/"
```

## License

MIT, like Pitstop (see `LICENSE`). Some starter projects include the license
of the template they started from, such as `WPILib-License.md`.
