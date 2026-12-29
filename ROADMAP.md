# Roadmap

The order of camlib's remaining work. Read [AGENTS.md](AGENTS.md) for the
engineering and contribution rules. The first-release checklist is
[issue #21](https://github.com/stevecad/camlib/issues/21).

## How to use this roadmap

- Until v0.1.0, follow the release order below. An open feature or optimization
  is not automatically a release gate.
- Correctness defects in the release scope take priority. Respect existing
  claims, explicit parked status and each issue's dependencies. Independent
  release/workflow tasks may proceed while an owned fix is in progress.
- Open issues describe the backlog. Closed work is omitted; refresh
  this file in roadmap-only PRs, never alongside toolpath implementation.
- New evidence of unsafe output or a broken advertised workflow promotes an
  otherwise deferred issue into the release gates. No tolerance or verification
  check is weakened to meet a release date.

## Ordered work for v0.1.0

Scope: everything on main. Milling on three to five axes, turning, mill-turn and
plasma/laser cutting, with the Python `camlib` API distributed as `cam-engine`.
The feature and optimization issues of the former phases 1 to 6 are closed.

1. **Qualify a candidate under #21.** Select an exact main commit. Check the
   capability matrix and setup premises. Pass required CI, engine verification,
   posted-program decoding and replay, interpreter tests, and benchmark
   expectations. Rehearse clean installation and example export/refusal tests
   from the Linux x86_64/aarch64 wheels, Windows x64 wheel and sdist without
   publishing. Verify the publication configuration.
2. **Publish under #21.** Reconcile the changelog, capabilities and installation
   docs with the evidence, then publish the maintainer-selected `v0.1.0`
   commit and verify a clean public-package installation.

Voluntary machine runs belong in #20 and can follow publication. Record
controller previews, air runs and measured cuts separately for the post,
controller version and setup tested. Mark missing hardware coverage as
untested. A demonstrated correctness defect in the release scope blocks
release regardless of how it was found.

## Open issues

- #20 Voluntary controller-specific reports from physical machine runs.
- #21 First-release candidate qualification and publication.
