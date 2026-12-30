from real_nav.report import FieldReport, latest, summary


def test_local_summary_filters_ids_and_handles_truncated_line(tmp_path, capsys):
    warnings = []
    log = FieldReport(tmp_path, warnings.append)
    row = dict(
        stage="已锁向",
        mode="nav",
        name="a",
        drive=True,
        scans=23,
        note="锁向",
        sensors="10 Hz",
        token="one-use",
        session="abc",
        points="cloud",
    )
    log.update(row)
    log.update(row)
    log.update(dict(row, stage="导航中", note="近场有障碍", tracks=2))
    log.update(dict(row, stage="暂停", note="输入超时"))
    log.close()
    assert not warnings
    p = tmp_path / "field.jsonl"
    assert (
        "one-use" not in p.read_text() and "abc" not in p.read_text() and "cloud" not in p.read_text()
    )
    with p.open("a") as f:
        f.write('{"notes":')
    assert [r["stage"] for r in latest(tmp_path)] == ["已锁向", "导航中", "暂停"]
    summary(tmp_path)
    text = capsys.readouterr().out
    assert "23 帧" in text and "近场有障碍" in text and "输入超时" in text


def test_read_only_summary_does_not_affect_operation(tmp_path):
    bad = tmp_path / "not_a_folder"
    bad.write_text("keep")
    errors = []
    log = FieldReport(bad, errors.append)
    log.update(dict(stage="采集"))
    log.close()
    assert errors and bad.read_text() == "keep"
