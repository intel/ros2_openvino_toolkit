#!/usr/bin/env python3
# Copyright (C) 2026 Intel Corporation
#
# SPDX-License-Identifier: Apache-2.0

"""Extract release notes from CHANGELOG.md or verify it covers debian/changelog versions."""

import argparse
from pathlib import Path
import re
import subprocess
import sys

SECTION_RE = re.compile(r'^##\s+\[([^\]]+)\](?:\s*-\s*.*)?\s*$')
DEB_HEADER_RE = re.compile(r'^\S+\s+\(([^)]+)\)\s+')
DEB_CHANGELOGS = (
    'openvino_param_lib/debian/changelog',
    'openvino_wrapper_lib/debian/changelog',
    'sample/debian/changelog',
)
PACKAGED_DIRS = (
    'object_msgs',
    'openvino_msgs',
    'openvino_param_lib',
    'openvino_wrapper_lib',
    'sample',
)


def parse_changelog(changelog_path: Path) -> dict[str, str]:
    """Return a mapping of version -> markdown body from CHANGELOG.md."""
    sections: dict[str, list[str]] = {}
    current_version = None
    for line in changelog_path.read_text(encoding='utf-8').splitlines():
        match = SECTION_RE.match(line)
        if match:
            current_version = match.group(1).strip()
            sections[current_version] = []
        elif current_version is not None:
            sections[current_version].append(line)
    return {ver: '\n'.join(lines).strip() for ver, lines in sections.items()}


def latest_debian_versions(repo_root: Path) -> dict[str, str]:
    """Return {relative_path: latest_version} for each tracked debian/changelog."""
    versions: dict[str, str] = {}
    for rel in DEB_CHANGELOGS:
        path = repo_root / rel
        if not path.is_file():
            continue
        for line in path.read_text(encoding='utf-8').splitlines():
            match = DEB_HEADER_RE.match(line)
            if match:
                versions[rel] = match.group(1).strip()
                break
    return versions


def find_notes(sections: dict[str, str], version: str) -> str | None:
    """Look up release notes for version (falling back to <version>-1 for base tags)."""
    candidates = [version]
    if '-' not in version:
        candidates.append(f'{version}-1')
    for candidate in candidates:
        notes = sections.get(candidate)
        if notes:
            return notes
    return None


def check_pr_diff(repo_root: Path, base_ref: str) -> int:
    """Verify every packaged directory with changed files also updated its debian/changelog."""
    result = subprocess.run(
        ['git', '-C', str(repo_root), 'diff', '--name-only', f'{base_ref}...HEAD'],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        print(f'ERROR: git diff against "{base_ref}" failed:\n{result.stderr}', file=sys.stderr)
        return 1

    changed_files = [line.strip() for line in result.stdout.splitlines() if line.strip()]
    missing_changelogs: list[str] = []
    checked_packages: list[str] = []

    for pkg in PACKAGED_DIRS:
        prefix = f'{pkg}/'
        changelog = f'{pkg}/debian/changelog'
        pkg_changes = [f for f in changed_files if f.startswith(prefix)]
        if not pkg_changes:
            continue
        checked_packages.append(pkg)
        if changelog not in pkg_changes:
            missing_changelogs.append(f'{pkg} (update {changelog})')

    if missing_changelogs:
        print(
            'ERROR: Source files were modified without updating the corresponding '
            'debian/changelog:\n  - ' + '\n  - '.join(missing_changelogs) +
            '\nUpdate the package debian/changelog (and matching CHANGELOG.md entry if bumping '
            'the version), or apply the "skip-changelog-check" PR label if intentional.',
            file=sys.stderr,
        )
        return 1

    if checked_packages:
        print(f'OK: debian/changelog updated for all modified packages: {checked_packages}')
    else:
        print('OK: No packaged source directories modified.')
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--changelog',
        type=Path,
        default=Path(__file__).resolve().parents[2] / 'CHANGELOG.md',
        help='Path to top-level CHANGELOG.md',
    )
    parser.add_argument(
        '--version',
        help='Extract the release notes section for this version (e.g. 2026.5.0-3)',
    )
    parser.add_argument(
        '--output',
        type=Path,
        help='Write extracted release notes to this file instead of stdout',
    )
    parser.add_argument(
        '--check',
        action='store_true',
        help='Verify CHANGELOG.md has an entry for every current debian/changelog version',
    )
    parser.add_argument(
        '--check-pr-diff',
        metavar='BASE_REF',
        help='Verify any modified package directory also updated its debian/changelog vs BASE_REF',
    )
    args = parser.parse_args()

    if args.check_pr_diff:
        rc = check_pr_diff(args.changelog.parent, args.check_pr_diff)
        if rc != 0:
            return rc
        if not args.check and not args.version:
            return 0

    if not args.changelog.is_file():
        print(f'ERROR: Changelog file not found: {args.changelog}', file=sys.stderr)
        return 1

    sections = parse_changelog(args.changelog)

    if args.check:
        repo_root = args.changelog.parent
        deb_versions = latest_debian_versions(repo_root)
        missing = [
            f'{rel} ({ver})'
            for rel, ver in deb_versions.items()
            if find_notes(sections, ver) is None
        ]
        if missing:
            print(
                'ERROR: CHANGELOG.md is missing release notes for current Debian package '
                'version(s):\n  - ' + '\n  - '.join(missing) +
                '\nAdd a matching "## [<version>] - YYYY-MM-DD" section to CHANGELOG.md.',
                file=sys.stderr,
            )
            return 1
        print(f'OK: CHANGELOG.md covers all debian/changelog versions: {sorted(set(deb_versions.values()))}')
        return 0

    if not args.version:
        parser.error('Either --version or --check must be specified.')

    notes = find_notes(sections, args.version)
    if notes is None:
        print(
            f'ERROR: No release notes section found for version "{args.version}" in {args.changelog}.',
            file=sys.stderr,
        )
        return 1

    if args.output:
        args.output.write_text(notes + '\n', encoding='utf-8')
    else:
        print(notes)
    return 0


if __name__ == '__main__':
    sys.exit(main())
