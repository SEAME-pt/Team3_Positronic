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
#   #259: unit tests for halts_and_gaps.py, without ROS or the arm, on made-up trials and bag
#   messages. The CSV is read and checked (missing column, bad times); each trial gets the
#   halts and the largest /dynamic_joint_states and /mission/heartbeat gaps in its window,
#   with the edges exactly at and just past the window and the end of the bag; only trials
#   that start while MONITORING and exit 0 count; the baseline leaves out the open gap at the
#   end and the time not MONITORING; the report and main's failure paths (no arguments, a
#   missing CSV, CSV files without trials); a halt in a trial that does not count is named
#   in the totals. No timing-dependent asserts, no tests of the standard library.

"""Tests for halts_and_gaps.py on bags written by hand, no ROS needed."""

import io

import halts_and_gaps as hg
import pytest
import run_commands

S = hg.NS_PER_S
MS = 1_000_000
AFTER = round(hg.AFTER_S * S)
HEADER = ','.join(run_commands.COLUMNS) + '\n'


def rows(*lines):
    """Return run_commands.py CSV text with these rows."""
    return io.StringIO(HEADER + ''.join(line + '\n' for line in lines))


def trial(number, start_s, end_s, command='ros2 node list', machine='nano', code='0'):
    """Return one trial as read_trials() gives it."""
    return {'machine': machine, 'trial': str(number), 'command': command, 'exit_code': code,
            'start_s': str(start_s), 'end_s': str(end_s),
            'start_ns': round(start_s * S), 'end_ns': round(end_s * S)}


def every(start_s, end_s, period_ms):
    """Return reception times in ns, every period_ms from start_s up to end_s."""
    return list(range(round(start_s * S), round(end_s * S) + 1, period_ms * MS))


def bag(dynamic, statuses, heartbeat=(), end=None):
    """Return a bag for analyse(), times in ns."""
    dynamic = list(dynamic)
    return {'dynamic': dynamic, 'heartbeat': list(heartbeat),
            'status': list(statuses), 'end': end if end is not None else dynamic[-1]}


MONITORING_AT_0 = [(0, hg.MODE_MONITORING, 0)]


# --- read_trials -----------------------------------------------------------------------------

def test_read_trials_adds_ns_and_sorts_by_start():
    trials = hg.read_trials(rows('laptop,1,ros2 node list,200.5,201.0,0',
                                 'nano,1,ros2 node list,100.25,101.0,0'))
    assert [t['machine'] for t in trials] == ['nano', 'laptop']
    assert trials[0]['start_ns'] == 100_250_000_000
    assert trials[1]['end_ns'] == 201 * S


def test_read_trials_refuses_a_missing_column():
    with pytest.raises(ValueError, match='end_s'):
        hg.read_trials(io.StringIO('machine,trial,command,start_s,exit_code\n'))


@pytest.mark.parametrize('times', ['nan,1.0,0', '1.0,inf,0', '-inf,1.0,0', 'abc,1.0,0',
                                   '2.0,1.0,0', '1.0'])
def test_read_trials_refuses_bad_times(times):
    with pytest.raises(ValueError, match='line 2'):
        hg.read_trials(rows(f'nano,1,ros2 node list,{times}'))


def test_read_trials_takes_a_command_that_ends_when_it_starts():
    assert hg.read_trials(rows('nano,1,ros2 node list,1.0,1.0,0'))[0]['end_ns'] == S


# --- pieces ----------------------------------------------------------------------------------

def test_gaps_run_to_the_end_of_the_bag():
    assert hg.gaps([0, 10, 30], 100) == [(0, 10), (10, 30), (30, 100)]
    assert hg.gaps([0, 10], 10) == [(0, 10)]
    assert hg.gaps([], 100) == []
    assert hg.gaps([5], 5) == []


def test_overlaps_needs_shared_time():
    span = (10, 20)
    assert hg.overlaps((5, 11), span)
    assert hg.overlaps((19, 30), span)
    assert hg.overlaps((0, 100), span)
    assert not hg.overlaps((5, 10), span)
    assert not hg.overlaps((20, 25), span)


def test_mode_at_takes_the_last_status_at_or_before():
    statuses = [(10, 1, 0), (20, 2, 0), (30, 3, 4)]
    assert hg.mode_at(statuses, 5) is None
    assert hg.mode_at(statuses, 20) == 2
    assert hg.mode_at(statuses, 29) == 2
    assert hg.mode_at(statuses, 1000) == 3


def test_halts_counts_each_change_into_halting_once():
    statuses = [(1, 2, 0), (2, 3, 4), (3, 3, 4), (4, 0, 4), (5, 2, 0), (6, 3, 99)]
    assert hg.halts(statuses) == [(2, 'FAULT_DATA_LOST'), (6, '99')]


def test_stopped_straight_after_monitoring_is_a_halt_whose_halting_was_lost():
    assert hg.halts([(1, 2, 0), (2, 0, 4)]) == [(2, 'FAULT_DATA_LOST')]
    # A resume that ends in STOPPED never let the arm move: not a halt.
    assert hg.halts([(1, 0, 4), (2, 1, 0), (3, 0, 6)]) == []


# --- analyse ---------------------------------------------------------------------------------

def test_a_quiet_trial_has_no_halt_and_the_period_as_its_gap():
    trials = [trial(1, 60, 62)]
    result, baseline = hg.analyse(trials, bag(every(0, 120, 33), MONITORING_AT_0,
                                              heartbeat=every(0, 120, 40)))
    row = result[0]
    assert row['counts'] and row['mode'] == 'MONITORING'
    assert row['halts'] == []
    assert row['dyn_ms'] == pytest.approx(33.0)
    assert row['hb_ms'] == pytest.approx(40.0)
    assert baseline['dyn_ms'] == pytest.approx(33.0) and baseline['halts'] == []


def test_a_pause_and_a_halt_in_the_window_belong_to_the_trial():
    times = [at for at in every(0, 120, 33) if not 63 * S < at < 63 * S + 340 * MS]
    statuses = MONITORING_AT_0 + [(63 * S + 300 * MS, hg.MODE_HALTING, 4),
                                  (63 * S + 400 * MS, 0, 4)]
    result, baseline = hg.analyse([trial(1, 60, 62)], bag(times, statuses))
    assert result[0]['halts'] == ['FAULT_DATA_LOST']
    assert result[0]['dyn_ms'] == pytest.approx(363.0)
    assert baseline['dyn_ms'] == pytest.approx(33.0)
    assert baseline['halts'] == []


def test_a_halt_exactly_at_the_end_of_the_window_counts_and_just_after_does_not():
    # The window ends before the next command starts.
    assert hg.AFTER_S < run_commands.PAUSE_S
    end = 62 * S + AFTER
    for at, inside in ((end, True), (end + 1, False)):
        statuses = MONITORING_AT_0 + [(at, hg.MODE_HALTING, 2)]
        result, baseline = hg.analyse([trial(1, 60, 62)], bag(every(0, 120, 33), statuses))
        assert (result[0]['halts'] == ['HEARTBEAT_LOST']) is inside
        assert (baseline['halts'] == ['HEARTBEAT_LOST']) is not inside


def test_a_trial_that_starts_when_not_monitoring_does_not_count():
    statuses = [(0, 0, 0), (100 * S, hg.MODE_MONITORING, 0)]
    result, _ = hg.analyse([trial(1, 60, 62), trial(2, 101, 102)],
                           bag(every(0, 120, 33), statuses))
    assert [(row['mode'], row['counts']) for row in result] == [('STOPPED', False),
                                                                ('MONITORING', True)]


def test_a_failed_command_does_not_count():
    result, _ = hg.analyse([trial(1, 60, 62, code='1'), trial(2, 70, 72, code='timeout')],
                           bag(every(0, 120, 33), MONITORING_AT_0))
    assert [row['counts'] for row in result] == [False, False]


def test_a_window_ending_exactly_at_the_end_of_the_bag_counts_and_just_after_does_not():
    times = every(0, 120, 33)
    for end, counts in ((62 * S + AFTER, True), (62 * S + AFTER - 1, False)):
        result, _ = hg.analyse([trial(1, 60, 62)], bag(times, MONITORING_AT_0, end=end))
        assert result[0]['counts'] is counts


def test_a_trial_before_any_status_does_not_count():
    result, _ = hg.analyse([trial(1, 60, 62)], bag(every(0, 120, 33), []))
    assert result[0]['mode'] == 'None' and not result[0]['counts']


def test_a_stream_that_stops_counts_until_the_end_of_the_bag():
    times = every(0, 61, 33)
    data = bag(times, MONITORING_AT_0, end=120 * S)
    row = hg.analyse([trial(1, 60, 62)], data)[0][0]
    assert row['dyn_ms'] == pytest.approx((120 * S - times[-1]) / MS)


def test_a_window_with_no_message_at_all_has_no_gap():
    row = hg.analyse([trial(1, 500, 501)], bag(every(0, 120, 33), MONITORING_AT_0))[0][0]
    assert row['dyn_ms'] is None and row['hb_ms'] is None
    assert not row['counts']


def test_the_baseline_leaves_out_the_open_gap_at_the_end_of_the_bag():
    data = bag(every(0, 100, 33), MONITORING_AT_0, heartbeat=every(0, 100, 40), end=160 * S)
    _, baseline = hg.analyse([trial(1, 60, 62)], data)
    assert baseline['dyn_ms'] == pytest.approx(33.0)
    assert baseline['hb_ms'] == pytest.approx(40.0)


def test_the_baseline_leaves_out_time_that_is_not_monitoring():
    times = [at for at in every(0, 120, 33) if not 10 * S < at < 11 * S]
    statuses = [(0, 0, 0), (20 * S, hg.MODE_MONITORING, 0)]
    _, baseline = hg.analyse([trial(1, 60, 62)], bag(times, statuses))
    assert baseline['dyn_ms'] == pytest.approx(33.0)


# --- report and main -------------------------------------------------------------------------

def test_report_counts_only_monitoring_trials_and_names_the_halt():
    statuses = [(0, 0, 0), (50 * S, hg.MODE_MONITORING, 0), (91 * S, hg.MODE_HALTING, 4)]
    trials = [trial(1, 40, 41), trial(2, 60, 61, 'ros2 lifecycle get /safety_supervisor'),
              trial(3, 90, 91, machine='laptop')]
    lines = hg.report(*hg.analyse(trials, bag(every(0, 120, 33), statuses)))
    assert len(lines) == 1 + 3 + 5
    assert 'trials counted: 2 of 3, with a halt: 1' in lines
    assert '  halt: laptop trial 3 ros2 node list: FAULT_DATA_LOST' in lines
    assert lines[-1].endswith('halts outside the trials: none')


def test_a_halt_a_person_asked_for_stays_in_its_row_but_is_not_counted():
    statuses = MONITORING_AT_0 + [(63 * S, hg.MODE_HALTING, 5)]
    rows, baseline = hg.analyse([trial(1, 60, 62)], bag(every(0, 120, 33), statuses))
    lines = hg.report(rows, baseline)
    assert rows[0]['halts'] == ['DEACTIVATED']
    assert 'trials counted: 1 of 1, with a halt: 0' in lines


def test_a_halt_in_a_trial_not_counted_is_named_in_the_totals():
    # Trial 2's only halt is one a person asked for: not named, as in a counted trial.
    statuses = MONITORING_AT_0 + [(61 * S, hg.MODE_HALTING, 4), (62 * S, hg.MODE_MONITORING, 0),
                                  (71 * S, hg.MODE_HALTING, 1)]
    trials = [trial(1, 60, 62, code='1'), trial(2, 70, 72, code='1')]
    lines = hg.report(*hg.analyse(trials, bag(every(0, 120, 33), statuses)))
    assert 'trials counted: 0 of 2, with a halt: 0' in lines
    assert [line for line in lines if 'not counted' in line] == [
        '  halt in a trial not counted: nano trial 1 ros2 node list: FAULT_DATA_LOST']


def test_report_without_any_gap_prints_dashes():
    lines = hg.report([], {'dyn_ms': None, 'hb_ms': None, 'halts': []})
    assert 'trials counted: 0 of 0, with a halt: 0' in lines
    assert '/dynamic_joint_states - ms' in lines[-2]


def test_main_needs_a_bag_and_a_csv(capsys):
    assert hg.main([]) == 2
    assert hg.main(['bags/x']) == 2
    assert 'usage' in capsys.readouterr().err


def test_main_reports_a_missing_csv(tmp_path, capsys):
    assert hg.main([str(tmp_path), str(tmp_path / 'none.csv')]) == 2
    assert 'halts_and_gaps:' in capsys.readouterr().err


def test_main_refuses_csv_files_without_trials(tmp_path, capsys):
    empty = tmp_path / 'empty.csv'
    empty.write_text(HEADER)
    assert hg.main([str(tmp_path), str(empty)]) == 2
    assert 'no trial' in capsys.readouterr().err


def test_main_prints_the_report(tmp_path, capsys, monkeypatch):
    path = tmp_path / 'nano.csv'
    path.write_text(HEADER + 'nano,1,ros2 node list,60.0,62.0,0\n')
    monkeypatch.setattr(hg, 'read_bag', lambda folder: bag(every(0, 120, 33), MONITORING_AT_0))
    assert hg.main([str(tmp_path), str(path)]) == 0
    out = capsys.readouterr().out
    assert 'trials counted: 1 of 1, with a halt: 0' in out
