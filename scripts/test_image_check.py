# Copyright 2026 Positronic
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #304: test scripts/image_check.sh in a throwaway git repo with a fake docker on PATH. The
#   image's label equal to the hash of origin/dev's docker/Dockerfile + docker/setup-user.sh
#   prints [ok]; a different label, no label, no image, no origin/dev, or an origin/dev without
#   the two files print [warn] with the fix. It always exits 0 (it warns, never blocks). Also
#   check the hash the Makefile gives compose.yaml is the one the script expects.

"""scripts/image_check.sh: warn when the dev image was built from other docker/ files."""

import hashlib
import os
import pathlib
import shutil
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'image_check.sh'
DOCKERFILE = b'FROM ros:jazzy\nRUN true\n'
SETUP_USER = b'#!/bin/sh\necho user\n'


def inputs_hash(dockerfile, setup_user):
    """Return the hash the Makefile writes on the image: Dockerfile then setup-user.sh."""
    return hashlib.sha256(dockerfile + setup_user).hexdigest()[:16]


def git(repo, *arguments):
    """Run git in repo, quietly, with an identity so commit works anywhere."""
    subprocess.run(
        ['git', '-c', 'user.name=t', '-c', 'user.email=t@t', *arguments],
        cwd=repo, check=True, capture_output=True)


@pytest.fixture
def repo(tmp_path):
    """Return a git repo whose origin/dev has the two docker/ files."""
    repo = tmp_path / 'repo'
    (repo / 'docker').mkdir(parents=True)
    (repo / 'docker' / 'Dockerfile').write_bytes(DOCKERFILE)
    (repo / 'docker' / 'setup-user.sh').write_bytes(SETUP_USER)
    git(repo, 'init', '-q')
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', 'docker')
    git(repo, 'update-ref', 'refs/remotes/origin/dev', 'HEAD')
    return repo


def run(repo, tmp_path, docker_script):
    """Run the check in repo with a fake docker whose body is docker_script."""
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir(exist_ok=True)
    docker = bin_dir / 'docker'
    docker.write_text('#!/bin/sh\n' + docker_script + '\n')
    docker.chmod(0o755)
    env = dict(os.environ, PATH=f'{bin_dir}{os.pathsep}{os.environ["PATH"]}')
    return subprocess.run(['bash', str(SCRIPT)], cwd=repo, env=env,
                          capture_output=True, text=True, check=False)


def label(value):
    """Return a fake docker that answers image inspect with this label value."""
    return f'echo "{value}"'


def test_same_files_as_origin_dev_is_ok(repo, tmp_path):
    """The label is the hash of origin/dev's two files: ok."""
    result = run(repo, tmp_path, label(inputs_hash(DOCKERFILE, SETUP_USER)))
    assert result.returncode == 0
    assert '[ok]' in result.stdout


def test_other_files_warn_and_do_not_block(repo, tmp_path):
    """An image of another Dockerfile: warn, name the fix, exit 0."""
    result = run(repo, tmp_path, label(inputs_hash(b'FROM other\n', SETUP_USER)))
    assert result.returncode == 0
    assert '[warn]' in result.stdout and 'make image' in result.stdout


def test_setup_user_counts_too(repo, tmp_path):
    """Only setup-user.sh differs: still a warning."""
    result = run(repo, tmp_path, label(inputs_hash(DOCKERFILE, b'other')))
    assert '[warn]' in result.stdout


def test_a_local_change_not_on_origin_dev_is_compared_with_origin_dev(repo, tmp_path):
    """The working tree's Dockerfile doesn't matter: the check reads origin/dev's."""
    (repo / 'docker' / 'Dockerfile').write_bytes(b'FROM changed\n')
    result = run(repo, tmp_path, label(inputs_hash(DOCKERFILE, SETUP_USER)))
    assert '[ok]' in result.stdout


@pytest.mark.parametrize('value', ['', '<no value>'])
def test_image_without_the_label_warns(repo, tmp_path, value):
    """An image built outside make (empty label) or before #304 (no label)."""
    result = run(repo, tmp_path, label(value))
    assert result.returncode == 0
    assert '[warn]' in result.stdout and 'no record' in result.stdout


def test_no_image_warns(repo, tmp_path):
    """docker image inspect fails: there is no image yet."""
    result = run(repo, tmp_path, 'exit 1')
    assert result.returncode == 0
    assert 'no image' in result.stdout


def test_no_origin_dev_warns(repo, tmp_path):
    """No origin/dev (never fetched): warn, don't compare."""
    git(repo, 'update-ref', '-d', 'refs/remotes/origin/dev')
    result = run(repo, tmp_path, label(inputs_hash(DOCKERFILE, SETUP_USER)))
    assert result.returncode == 0
    assert 'git fetch' in result.stdout


def test_origin_dev_without_the_files_warns(repo, tmp_path):
    """An origin/dev without docker/setup-user.sh: not the hash of half the files."""
    git(repo, 'rm', '-q', 'docker/setup-user.sh')
    git(repo, 'commit', '-q', '-m', 'drop')
    git(repo, 'update-ref', 'refs/remotes/origin/dev', 'HEAD')
    result = run(repo, tmp_path, label(inputs_hash(DOCKERFILE, b'')))
    assert result.returncode == 0
    assert "can't read" in result.stdout


@pytest.mark.skipif(shutil.which('make') is None, reason='needs make')
def test_makefile_writes_the_hash_the_check_expects():
    """POSITRONIC_IMAGE_INPUTS of the Makefile is the hash of the repo's two files."""
    result = subprocess.run(
        ['make', '-s', '--no-print-directory', '--eval',
         'print-inputs: ; @echo $(POSITRONIC_IMAGE_INPUTS)', 'print-inputs'],
        cwd=ROOT, capture_output=True, text=True, check=True)
    files = [(ROOT / 'docker' / name).read_bytes() for name in ('Dockerfile', 'setup-user.sh')]
    assert result.stdout.strip() == inputs_hash(*files)
