# Coordinated dependency checks

`.github/ci-dependencies.json` records immutable companion SDK commits for the
supported compatibility set. Update these snapshots when adopting companion
contract or diagnostic changes; branch names and unpublished package versions
are not used as compatibility identifiers.

Pull requests, main pushes and dispatches without ref overrides test this set.
Scheduled runs continue to test the latest companion `main` branches. The
`dependency_ref` and per-repository workflow dispatch inputs override snapshots.

The checkout revisions are recorded by the existing test and integration jobs.
