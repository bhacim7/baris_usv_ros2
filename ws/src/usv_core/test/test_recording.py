"""Tests for the names of the boat's recordings (usv_core.recording)."""

import time

import pytest
from usv_core import recording

NOW = time.struct_time((2027, 2, 18, 9, 5, 7, 0, 0, 0))


def test_the_name_asked_for_the_boat_and_the_time_or_none():
    def name(asked, **k):
        return recording.choose_name(asked, 'azure', NOW, **k)
    assert name('') == '' and name('no', always=True) == ''
    assert name('', always=True) == name('yes') == 'azure_20270218_090507'
    assert name('pier_1') == 'pier_1'
    for bad in ('../x', 'a b', '-x'):
        with pytest.raises(ValueError, match='letters'):
            name(bad)


def test_a_recording_is_never_written_over(tmp_path):
    there = {'pier', 'azure_20270218_090507'}
    with pytest.raises(ValueError, match='there is a recording'):
        recording.choose_name('pier', 'azure', NOW, there.__contains__)
    assert recording.choose_name('yes', 'azure', NOW, there.__contains__) \
        == 'azure_20270218_090507_2'
    film = tmp_path / 'pier.svo2'
    assert recording.free_path(str(film)) == str(film)
    film.write_text('')
    assert recording.free_path(str(film)) == str(tmp_path / 'pier_2.svo2')
    assert recording.free_gb(str(tmp_path)) > 0
