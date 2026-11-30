#!/usr/bin/env python3
"""Inspect or create the tested home-directory compatibility links."""
import argparse
from pathlib import Path


def prepare_links(home, repository, integration, apply=False):
    pairs = [(home / 'cogrobo_proj', repository), (home / 'cogrobo_quest3', integration)]
    # Validate both destinations before creating either link.
    for alias, target in pairs:
        if (alias.exists() or alias.is_symlink()) and alias.resolve() != target.resolve():
            raise ValueError(f'{alias} already exists and is not {target}. Existing files were left untouched.')
    for alias, target in pairs:
        if alias.exists() or alias.is_symlink():
            print(f'Ready: {alias}')
        elif apply:
            alias.symlink_to(target.resolve(), target_is_directory=True)
            print(f'Linked: {alias} -> {target.resolve()}')
        else:
            print(f'Missing: {alias}; run --link to create the compatibility symlink')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--link', action='store_true', help='Create missing compatibility symlinks')
    group.add_argument('--check', action='store_true', help='Inspect paths without changing files (default)')
    args = parser.parse_args()
    integration = Path(__file__).resolve().parent
    repository = integration.parent
    if not (repository / 'strawberry_sim_ws/sim.sh').is_file():
        parser.error('Run this helper from the complete cogrobo_proj repository checkout.')
    try:
        prepare_links(Path.home(), repository, integration, args.link)
    except ValueError as error:
        parser.exit(1, str(error) + '\n')


if __name__ == '__main__':
    main()
