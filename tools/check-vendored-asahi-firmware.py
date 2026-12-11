#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check that the vendored asahi_firmware modules are byte-identical to
aurora-silicon/aurora-installer at VENDORED_FROM (their one home).

A fix belongs in aurora-installer; refresh the copies here by copying the
files from a newer installer commit and bumping VENDORED_FROM. With
--against-main, also report (as a warning) files the installer has changed
since VENDORED_FROM, so a fix there is not left behind.

    check-vendored-asahi-firmware.py [--against-main]
"""
import argparse
import ast
import hashlib
import pathlib
import sys
import urllib.request

DIR = pathlib.Path(__file__).resolve().parents[1] / 'packaging/upgrade/aurora_speaker_upgrade/asahi_firmware'
RAW = 'https://raw.githubusercontent.com/{repo}/{ref}/asahi_firmware/{name}'


def vendored_from():
    tree = ast.parse((DIR / '__init__.py').read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'VENDORED_FROM':
            repo, ref = node.value.value.split('@')
            return repo, ref
    sys.exit(f'VENDORED_FROM missing from {DIR / "__init__.py"}')


def fetch(repo, ref, name):
    with urllib.request.urlopen(RAW.format(repo=repo, ref=ref, name=name), timeout=30) as r:
        return r.read()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--against-main', action='store_true')
    args = ap.parse_args()
    repo, ref = vendored_from()
    names = sorted(p.name for p in DIR.glob('*.py') if p.name != '__init__.py')
    bad = 0
    for name in names:
        local = (DIR / name).read_bytes()
        if fetch(repo, ref, name) != local:
            print(f'::error file={DIR.relative_to(DIR.parents[3]) / name}::{name} differs from {repo}@{ref[:12]}. '
                  'Fix it in aurora-installer, then copy it here and bump VENDORED_FROM.')
            bad += 1
        elif args.against_main and fetch(repo, 'main', name) != local:
            print(f'::warning::{name} changed in {repo} main since {ref[:12]}; refresh the vendored copy.')
    print(f'{len(names) - bad}/{len(names)} vendored files match {repo}@{ref[:12]}')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
