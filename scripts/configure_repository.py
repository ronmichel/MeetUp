#!/usr/bin/env python3
"""Set public GitHub metadata without embedding an owner's identity in a template."""
import argparse
import json
from pathlib import Path
import re


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('repository', help='Public GitHub repository in OWNER/REPO form')
    parser.add_argument('--codeowner', help='Public GitHub maintainer handle (without @); defaults to OWNER')
    args = parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9-]+/[A-Za-z0-9_.-]+', args.repository):
        parser.error('repository must be OWNER/REPO, not a URL or credentials')
    owner, repo = args.repository.split('/')
    if repo in ('.', '..'):
        parser.error('invalid repository name')
    maintainer = args.codeowner or owner
    if not re.fullmatch(r'[A-Za-z0-9-]+', maintainer):
        parser.error('codeowner must be a public GitHub handle without @')
    path = Path(__file__).resolve().parents[1] / 'custom_components' / 'meetup' / 'manifest.json'
    manifest = json.loads(path.read_text(encoding='utf-8'))
    url = 'https://github.com/' + args.repository
    manifest.update(documentation=url + '#readme', issue_tracker=url + '/issues', codeowners=['@' + maintainer])
    ordered = {'domain': manifest['domain'], 'name': manifest['name']}
    ordered.update((key, manifest[key]) for key in sorted(manifest) if key not in ordered)
    path.write_text(json.dumps(ordered, indent=2) + '\n', encoding='utf-8')
    print('Public repository metadata updated. Review and commit manifest.json.')


if __name__ == '__main__':
    main()
