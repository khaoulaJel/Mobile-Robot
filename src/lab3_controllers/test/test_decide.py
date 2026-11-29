"""The decision rules, fixed before the robot runs."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
import decide  # noqa: E402


def entry(turns=6, under1=6, mean=0.1, worst=0.3, time=3.0, aborted=0):
    return dict(turns=turns, aborted=aborted, under1=under1, mean=mean, worst=worst, time=time, sessions=['s'])


def test_a_candidate_with_one_turn_over_1_deg_or_too_few_turns_cannot_win():
    table = {'fast': entry(under1=5, worst=0.05), 'few': entry(turns=3, under1=3, worst=0.05), 'abort': entry(aborted=1, worst=0.01),
             'good': entry(worst=0.6)}
    assert decide.heading_winner(table)[0] == 'good'
    assert decide.heading_winner({'few': entry(turns=3, under1=3)})[0] is None


def test_worst_error_decides_when_the_difference_is_clear():
    assert decide.heading_winner({'a': entry(worst=0.25, mean=0.2), 'b': entry(worst=0.45, mean=0.05)})[0] == 'a'


def test_tied_worst_then_mean_then_time_and_a_full_tie_is_called_provisional():
    assert decide.heading_winner({'a': entry(worst=0.30, mean=0.20), 'b': entry(worst=0.35, mean=0.08)})[0] == 'b'
    name, text = decide.heading_winner({'a': entry(worst=0.30, mean=0.10, time=5.0), 'b': entry(worst=0.33, mean=0.12, time=2.0)})
    assert name == 'b' and text.startswith('PROVISIONAL')


def test_heading_table_pools_only_comparison_turns():
    rows = [dict(note='pi/2', profile='candidate PID', status='ARRIVED', error='-0.2', time_s='2', session='1'),
            dict(note='pi/2', profile='candidate PID', status='ABORTED: x', error='40', time_s='', session='2'),
            dict(note='setup', profile='candidate PID', status='ARRIVED', error='9', time_s='2', session='1'),
            dict(note='pi/2', profile='robot_measured.yaml', status='ARRIVED', error='9', time_s='2', session='1')]
    t = decide.heading_table(rows)
    assert list(t) == ['PID'] and t['PID']['turns'] == 2 and t['PID']['aborted'] == 1 and t['PID']['worst'] == 0.2


def test_no_path_winner_below_three_runs(tmp_path):
    (tmp_path / 'paths.csv').write_text('shape,controller,note,status,rms_cm,max_cm,end_cm,end_deg,time_s\n'
                                        'square,a,,COMPLETE,0.5,1,0.3,0.2,30\nsquare,b,,COMPLETE,0.9,2,0.3,0.2,30\n')
    text = decide.report(str(tmp_path))
    assert 'no winner yet' in text and (tmp_path / 'decision.txt').exists()
