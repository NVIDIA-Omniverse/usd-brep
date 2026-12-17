<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Contributing

USD BRep is currently not accepting external code contributions. Issues and
bug reports are welcome through the project issue tracker. Security issues
should be reported using `SECURITY.md`, not public issues.

This guide records the development expectations for maintainers and approved
contributors. It also sets out how external code contributions will work once
the project accepts them, from [Developer Certificate of Origin](#developer-certificate-of-origin)
to [How Changes Land](#how-changes-land). Until then, please do not open pull
requests: open an issue instead.

## Reporting Bugs

Follow the [USD BRep bug-report workflow](.agents/skills/usd-brep-bug-report/SKILL.md)
and use its [report template](.agents/skills/usd-brep-bug-report/assets/bug-report.md).
Check [KNOWN_ISSUES.md](KNOWN_ISSUES.md) and the
[public issue tracker](https://github.com/NVIDIA-Omniverse/usd-brep/issues) first.
Verify the API contract and validate inputs immediately before the failing
operation with the local USD BRep asset validator and SMLib `AssertValid`, as
applicable. Supply a minimal reproduction runnable from this repo using its own
APIs, tools, and documented dependencies, without outside tools or derivative works.

## Getting Started

Install the prerequisites listed in [BUILDING.md](BUILDING.md), then build and
test from the repository root. `prebuild` stages the omniSolid schema plugin the
USD tests need at runtime; `repo build` alone does not create it.

```bash
./prebuild.sh
./repo.sh build
./tests.sh linux-x86_64
```

On Windows, use the equivalent batch wrappers:

```bat
prebuild.bat
repo.bat build
tests.bat
```

The repo tooling fetches USD, Python, Premake, and other build dependencies via
Packman. A host C++ toolchain is still required.

## Before Submitting Changes

Run the formatter used by CI:

```bash
./repo.sh format
```

For code changes, run the relevant focused tests first, then run the full suite
when the change affects shared behavior:

```bash
./tests.sh linux-x86_64
```

If you change Python bindings, include tests under `source/SmPyLib/tests/`.
If you change C++ kernel, SM_API, or USD bridge behavior, include focused
coverage near the affected layer where practical.

## Code Style

- C++ uses the repository `.clang-format` configuration.
- Python follows PEP 8 with the repository 120-column line limit.
- Keep changes scoped. Avoid unrelated refactors, generated-file churn, and
  formatting-only edits mixed into behavioral changes.
- Prefer existing helper APIs and local patterns over new abstractions.

## Operations And Bindings

SMLib operations span the C++ kernel, the C-style C++ `SM_API`, the USD bridge,
and the `_omni_solid` Python bindings. When adding or changing an operation:

1. Keep the implementation in the appropriate layer (`source/SMLib/`,
   `source/SM_API/`, `source/SM_API_USD/`, or `source/SmPyLib/`).
2. Preserve the documented mutation semantics for Python bindings.
3. Add or update focused tests for the affected API surface.
4. Update the relevant operation guide under `.agents/operations/`.
5. Update public documentation or type stubs when user-visible behavior changes.

See `.agents/operations/INDEX.md` and `AGENTS.md` for the operation map,
layering notes, and binding conventions.

## Documentation

Keep docs in sync with behavior. When adding or changing an operation, update
the relevant operation guide and any public documentation that describes its
arguments, defaults, mutation semantics, or safety constraints.

`KNOWN_ISSUES.md` lists known bugs that users can hit. When a change fixes one,
remove its entry and add a `CHANGELOG.md` entry in the same change.

## Developer Certificate of Origin

USD BRep uses the [Developer Certificate of Origin](https://developercertificate.org/)
(DCO) instead of a Contributor License Agreement. By signing off a commit, you
certify that you wrote the change, or otherwise have the right to submit it,
under the project's [Apache 2.0 license](LICENSE).

Every commit in a pull request needs a sign-off line whose email address matches
the commit author. `git commit -s` adds it:

```text
Signed-off-by: Your Name <your@email.com>
```

Pull requests with unsigned commits cannot be accepted. To sign off commits you
have already made, run `git rebase --signoff main`. It signs with your current
Git identity, so check that each sign-off matches its commit's author before
you force-push:

```bash
git log --format='%an <%ae>%n%(trailers:key=Signed-off-by)' main..
```

Keep the branch free of merge commits (rebase onto `main` instead of merging
it in): the rebase drops merge commits, and with them any edits made in them.

## Proposing a Change

Search the [issue tracker](https://github.com/NVIDIA-Omniverse/usd-brep/issues)
first, and link any related issue from your pull request.

- **Small changes**, such as a bug fix with its test or a documentation
  correction, can go straight to a pull request.
- **Major changes** need agreement on an issue before you start, so the work
  fits the project's direction and is not redone in review. Open an issue, or
  comment on an existing one, and outline your approach. A change is major if
  it adds or changes a public API (`SM_API`, the `usd_brep` Python module, or
  the command-line tools), changes the omniSolid USD schema, adds a build or
  runtime dependency, or touches many files across layers.
- **Schema changes** must stay consistent with the UsdSolid proposal in
  [proposals/](proposals/README.md), which records the schema's design.

For work that spans several pull requests, use one issue to link them.

## Pull Requests

- Branch from `main` and target `main`. Name the branch after the change, for
  example `fix-fillet-arc-span`.
- Keep each pull request to one purpose. Rebase and squash exploratory or
  fix-up commits, so each commit that remains is complete, builds and passes its
  tests.
- Run `./repo.sh format` and the tests in
  [Before Submitting Changes](#before-submitting-changes). New behavior needs
  tests; a bug fix needs a test that fails without the fix.
- Add a `CHANGELOG.md` entry under `[Unreleased]` for any change users can see,
  and update the documentation it affects (see [Documentation](#documentation)).
- Write the description for a reviewer who has not seen the problem:
  - a one-line summary;
  - what happened before the change, and why that was a problem;
  - what the change does, and what users will notice;
  - how you tested it, on which platforms;
  - related issues and pull requests, and any follow-up the change needs.
  Keep the description up to date as the change evolves in review.

Maintainers review pull requests on GitHub. Each review comment needs to be
addressed, or discussed until it is resolved, before the change can land.

## AI-Assisted Contributions

AI-assisted contributions follow the same rules as any other. Say in the pull
request description which tools you used and for what. The person who signs off
the commits is responsible for the change: understand it, test it, and be ready
to explain it in review.

## How Changes Land

Development happens in an NVIDIA internal repository because its CI checks every
change against proprietary test data, which cannot be published. The GitHub
repository is published from it, one commit for each release, so pull requests
are not merged on GitHub. Instead:

1. A maintainer applies the reviewed change to the internal repository.
2. There it runs the full CI: builds, tests and release-package checks on
   Linux x86_64, Linux aarch64 and Windows for each supported OpenUSD version,
   GPU rendering tests, and the tests that use the proprietary data.
3. If that CI finds a problem, the maintainer reports it on the pull request,
   and the change is held back. Once the pull request is updated with a fix,
   the change goes through steps 1 and 2 again.
4. Once the internal CI passes, the change reaches GitHub with the next release.
   The maintainer then closes the pull request with a link to that release.

## Community Standards

Follow `CODE_OF_CONDUCT.md` in all project interactions. Report vulnerabilities
according to `SECURITY.md`.
