from parking_guard.registry import Registry, edit_distance, valid_format


def test_classify_three_levels(tmp_path):
    r = Registry(str(tmp_path / "reg.json"))
    assert r.add("12가 3456")[0] and r.add("231더5604")[0]
    assert r.classify("12가3456") == ("registered", "12가3456")
    assert r.classify("12가3458")[0] == "check"          # 한 글자 오독 → 확인 필요 (울리지 않음)
    assert r.classify("12나3456")[0] == "check"
    assert r.classify("67라1290")[0] == "unregistered"


def test_saved_and_reloaded(tmp_path):
    p = str(tmp_path / "reg.json")
    r = Registry(p); r.add("45나7812")
    assert Registry(p).plates == ["45나7812"]
    r.remove("45나7812")
    assert Registry(p).plates == []


def test_bad_format_rejected(tmp_path):
    r = Registry(str(tmp_path / "reg.json"))
    assert not r.add("12345")[0] and not r.add("가나다")[0]
    assert valid_format("123가4567") and not valid_format("1가23")


def test_alert_once_per_day():
    r = Registry()
    assert r.should_alert("67라1290", now=0)
    assert not r.should_alert("67라1290", now=3600)
    assert r.should_alert("67라1290", now=25 * 3600)


def test_edit_distance():
    assert edit_distance("12가3456", "12가3456") == 0
    assert edit_distance("12가3456", "12가345") == 1
    assert edit_distance("12가3456", "21가3465") == 4
