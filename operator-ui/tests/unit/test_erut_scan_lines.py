"""ERUT 스캔 줄 목록 읽기(if-0.21 scan.lines, Q-91 — 2026-12-29)."""

import copy

import pytest

from smr_operator_ui.services.scan_lines import SCAN_LINES_MAX, read_scan_lines

YS = [75, 92, 108, 275, 292, 308, 475, 492, 508, 675, 692, 708, 875, 892, 908]


def zigzag(ys, left=100, right=600, from_left=True):
    lines, at_left = [], from_left
    for y in ys:
        a, b = (left, right) if at_left else (right, left)
        lines.append({"start": {"x": a, "y": y}, "end": {"x": b, "y": y}})
        at_left = not at_left
    return lines


def read(lines, area=(100, 75, 600, 908), **scan):
    return read_scan_lines({"lines": lines, **scan}, area)


def test_the_spec_example_with_15_lines_is_taken_as_it_is():
    got = read(zigzag(YS))
    assert len(YS) == SCAN_LINES_MAX == 15
    assert not got.reason and not got.unsupported
    assert got.heights == tuple(float(y - 75) for y in YS)


def test_decimal_and_repeated_heights():
    got = read(zigzag([75, 75, 91.7, 120.35]), (100, 75, 600, 121))
    assert not got.reason and got.heights == pytest.approx((0, 0, 16.7, 45.4), abs=0.051)


def test_more_than_15_lines_tells_the_limit():
    got = read(zigzag(range(75, 91)), (100, 75, 600, 90))
    assert "15줄" in got.reason and got.fields == {"max_lines": 15}


def _broken(change):
    lines = copy.deepcopy(zigzag(YS))
    change(lines)
    return lines


@pytest.mark.parametrize("lines, word", [
    (None, "배열"), ({}, "배열"), (zigzag([75]), "2줄"), (zigzag([75, 75]), "서로 다른 높이"),
    (_broken(lambda li: li[2].pop("end")), "3번째"),
    (_broken(lambda li: li[2]["end"].update(x=True)), "3번째"),
    (_broken(lambda li: li[2]["end"].update(x=float("nan"))), "3번째"),
    (_broken(lambda li: li[2]["end"].update(y=109)), "start.y 와 end.y"),
    (_broken(lambda li: li[2]["end"].update(x=100)), "길이가 0"),
    (_broken(lambda li: li.pop(3)), "앞 줄이 끝난 x"),
    (_broken(lambda li: (li[2]["start"].update(y=80), li[2]["end"].update(y=80))), "낮습니다"),
])
def test_lists_against_the_rules_are_bad_requests(lines, word):
    got = read(lines)
    assert word in got.reason and not got.heights


@pytest.mark.parametrize("area", [(0, 75, 600, 908), (100, 75, 700, 908), (100, 70, 600, 908), (100, 75, 600, 940)])
def test_the_area_must_be_the_smallest_box_around_the_lines(area):
    assert "사각형" in read(zigzag(YS), area).reason


def test_list_and_side_pitch_together_are_a_bad_request():
    assert "함께" in read(zigzag(YS), pitch_left=0, pitch_right=40).reason


def test_lines_the_robot_cannot_run_are_unsupported_not_wrong():
    got = read(zigzag(YS, from_left=False))
    assert not got.reason and "왼쪽 끝" in got.unsupported
    short = [{"start": {"x": 100, "y": 75}, "end": {"x": 600, "y": 75}},
             {"start": {"x": 600, "y": 92}, "end": {"x": 300, "y": 92}},
             {"start": {"x": 300, "y": 908}, "end": {"x": 600, "y": 908}}]
    got = read(short)
    assert not got.reason and "전체 폭" in got.unsupported
