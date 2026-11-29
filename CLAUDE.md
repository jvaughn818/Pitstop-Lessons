# CLAUDE.md

## What this repo is

The lesson catalog the hosted Pitstop service reads. It mirrors `catalog/` in
the Pitstop repository (`jvaughn818/Pitstop`); see `README.md` for how to sync
the two. Make lesson changes in Pitstop's `catalog/` first, where the tests
run, then copy them here.

## Format

- `modules.json` (`schemaVersion` 1) lists every lesson: `id`, `title`,
  `description`, `subdir`, `kind`, `order`, and optionally `season`, `group`,
  `owner`, `author`. Every module needs both a `modules/<id>/` directory and a
  manifest entry.
- `kind: "plain-java"`: a bare Java project run from the editor's ▷ button.
- `kind: "robot"`: a Gradle/WPILib project run from Pitstop's Driver Station.
- `guides/whats-new-2027.md` is the What's New tab's guide. Its
  `[title](lesson:<id>)` links must name lessons in `modules.json`.

Pitstop's `docs/lessons/authoring-modules.md` is the full reference, including
the lesson style. Lesson starter code is intentionally incomplete: don't
complete an exercise unless asked.
