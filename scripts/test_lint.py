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
#   Write a pytest suite for scripts/lint.sh's check that make format changes nothing (#234), on
#   a tiny copy of the repo (lint.sh, .clang-format, one C++ file in src/): a comment inside a
#   lambda body indented like the body, which uncrustify accepts and clang-format moves, fails
#   the check, lists the file and the diff, and leaves the file and src/ as they were; after
#   lint.sh --fix the same check passes. Skip when clang-format or ament_uncrustify is missing
#   (outside the dev container).
"""Unit tests for lint.sh's "make format changes nothing" check (#234)."""

import os
import re
import shutil
import subprocess

import pytest

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')

pytestmark = pytest.mark.skipif(
    not (shutil.which('clang-format') and shutil.which('ament_uncrustify')),
    reason='needs clang-format and ament_uncrustify (dev container)')

# Uncrustify accepts the comment at the body's indent; clang-format moves it 2 to the left.
LAMBDA_COMMENT = """\
#include <functional>

bool spin_until(const std::function<bool()> & done);

bool activate()
{
  return spin_until([]() {
      // One level deeper than clang-format wants.
      return true;
  });
}
"""


def make_repo(tmp_path):
    (tmp_path / 'scripts').mkdir()
    shutil.copy(os.path.join(REPO, 'scripts', 'lint.sh'), tmp_path / 'scripts')
    shutil.copy(os.path.join(REPO, '.clang-format'), tmp_path)
    source = tmp_path / 'src' / 'pkg' / 'src' / 'activate.cpp'
    source.parent.mkdir(parents=True)
    source.write_text(LAMBDA_COMMENT)
    return source


def lint(tmp_path, *args):
    env = dict(os.environ, NO_COLOR='1')
    env.pop('VERBOSE', None)
    env.pop('FORCE_COLOR', None)
    return subprocess.run(['bash', str(tmp_path / 'scripts' / 'lint.sh'), *args], env=env,
                          capture_output=True, text=True, check=False)


def tree(path):
    return sorted(str(p.relative_to(path)) for p in path.rglob('*'))


def test_a_file_make_format_would_change_fails_and_shows_the_diff(tmp_path):
    make_repo(tmp_path)
    result = lint(tmp_path)
    assert result.returncode == 1
    assert re.search(r'✘\s+format\s', result.stdout)
    assert 'make format would change 1 file:' in result.stdout
    assert 'src/pkg/src/activate.cpp' in result.stdout
    assert '-      // One level deeper' in result.stdout
    assert '+    // One level deeper' in result.stdout
    assert 'fixed by: make format' in result.stdout


def test_the_check_leaves_src_as_it_was(tmp_path):
    source = make_repo(tmp_path)
    before = tree(tmp_path / 'src')
    lint(tmp_path)
    assert source.read_text() == LAMBDA_COMMENT
    assert tree(tmp_path / 'src') == before


def test_after_make_format_the_check_passes(tmp_path):
    source = make_repo(tmp_path)
    assert lint(tmp_path, '--fix').returncode == 0
    assert source.read_text() != LAMBDA_COMMENT
    result = lint(tmp_path)
    assert re.search(r'✔\s+format\s', result.stdout)
    assert 'make format would change' not in result.stdout
