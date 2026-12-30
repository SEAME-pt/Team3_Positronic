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
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Write a pytest for the detect_image tool of issue #271, with no GPU: the program is linked
#   with saved_engine.cpp, whose engine file is a saved output. With the output recorded on the
#   Jetson and a grey image of the size of that run it writes the same tensor file, byte for
#   byte, and the four boxes. The three numbers are used when they are given, 0, 1 and a
#   min_score equal to the score threshold among them, each run replaces the two files, and a run
#   with no box is not a failure. A missing or an extra argument, a threshold that is not a
#   number from 0 to 1 and a min_score above the score threshold, given or by default, end with
#   exit code 2 and the usage. An engine or an image that is not one, an image with more pixels
#   than OpenCV takes, a run that fails, an output with a NaN or an infinity, a folder that does
#   not exist and a full disk at each of the two files end with exit code 1 and the name of the
#   file or the reason.

"""Check the files, the exit codes and the errors of detect_image."""

import os
import subprocess

import pytest

ENGINE = os.path.join(os.path.dirname(__file__), 'data', 'bus_tensor.txt')


@pytest.fixture
def image(tmp_path):
    """Return a black image, with one channel, of the size of the recorded run."""
    path = tmp_path / 'image.pgm'
    path.write_bytes(b'P5\n810 1080\n255\n' + bytes(810 * 1080))
    return str(path)


def run(*arguments):
    """Run the tool: (exit code, what it wrote on stderr)."""
    done = subprocess.run([os.environ['DETECT_IMAGE'], *map(str, arguments)],
                          capture_output=True, text=True, timeout=30.0, check=False)
    return done.returncode, done.stderr


def test_recorded_output_gives_the_recorded_file_and_its_boxes(image, tmp_path):
    """Check the two files against the ones of the Jetson."""
    assert run(ENGINE, image, tmp_path) == (0, '')
    with open(ENGINE, encoding='utf-8') as recorded:
        assert (tmp_path / 'tensor.txt').read_text(encoding='utf-8') == recorded.read()
    comment, *boxes = (tmp_path / 'boxes.txt').read_text(encoding='utf-8').splitlines()
    assert comment == '# x1 y1 x2 y2 score class, score threshold 0.25, IoU threshold 0.45'
    assert boxes[0] == '47.8300781 394.875 226.810547 906.1875 0.846679688 0'
    assert [box.split()[-1] for box in boxes] == ['0', '5', '0', '0']


def test_given_thresholds_are_used_and_the_files_replaced(image, tmp_path):
    """Check how many boxes and candidates each run in the same folder writes."""
    for thresholds, boxes, candidates in [
        (('0.8', '1', '0.8'), 7, 7),
        (('0.25', '0', '0'), 3, 2100),
        (('1', '1', '1'), 0, 0),
    ]:
        assert run(ENGINE, image, tmp_path, *thresholds) == (0, '')
        for name, lines in [('boxes.txt', 1 + boxes), ('tensor.txt', 5 + candidates)]:
            assert len((tmp_path / name).read_text(encoding='utf-8').splitlines()) == lines


@pytest.mark.parametrize('thresholds', [
    ['0.3', '0.4', '0.1', '9'], [''], ['abc'], ['0.5x'], ['nan'], ['-0.01'], ['1.01'],
    ['0.04'], ['0.25', 'abc'], ['0.25', '-0.01'], ['0.25', '1.01'],
    ['0.25', '0.45', 'abc'], ['0.25', '0.45', '0.26'],
])
def test_wrong_arguments_give_2_and_the_usage(thresholds, image, tmp_path):
    """Check that no value falls back to its default."""
    code, error = run(ENGINE, image, tmp_path, *thresholds)
    assert code == 2
    assert error.startswith('usage: ')
    assert not (tmp_path / 'tensor.txt').exists()


def test_missing_argument_gives_2_and_the_usage(image):
    """Check a command line with no output folder."""
    code, error = run(ENGINE, image)
    assert code == 2
    assert error.startswith('usage: ')


def test_failures_give_1_and_the_file(image, tmp_path):
    """Check what a run that cannot end well says."""
    huge = tmp_path / 'huge.pgm'
    huge.write_bytes(b'P5\n60000 60000\n255\n')
    for arguments, name in [
        (('no.engine', image, tmp_path), 'no.engine'),
        ((ENGINE, 'no.jpg', tmp_path), 'no.jpg'),
        ((ENGINE, ENGINE, tmp_path), f"image '{ENGINE}': the file cannot be read"),
        ((ENGINE, huge, tmp_path), 'huge.pgm'),
        (('failed run', image, tmp_path), 'the run failed'),
        (('nan', image, tmp_path), 'not finite'),
        (('inf', image, tmp_path), 'not finite'),
        ((ENGINE, image, tmp_path / 'none'), 'none/tensor.txt'),
    ]:
        code, error = run(*arguments)
        assert code == 1
        assert name in error


@pytest.mark.parametrize('name', ['tensor.txt', 'boxes.txt'])
def test_full_disk_gives_1_and_the_file(name, image, tmp_path):
    """Check each of the two files on a device with no room."""
    (tmp_path / name).symlink_to('/dev/full')
    code, error = run(ENGINE, image, tmp_path)
    assert code == 1
    assert f'cannot write {tmp_path / name}' in error
