import builtins
from types import SimpleNamespace

import pytest

import conftest  # Add root path to sys.path
from PathTracking.pure_pursuit import pure_pursuit as m


def test_escape_exits_without_site_helper(monkeypatch):
    monkeypatch.delattr(builtins, "exit", raising=False)
    with pytest.raises(SystemExit) as exc:
        m.on_key(SimpleNamespace(key="escape"))
    assert exc.value.code == 0


def test1():
    m.show_animation = False
    m.main()

def test_backward():
    m.show_animation = False
    m.is_reverse_mode = True
    m.main()

if __name__ == '__main__':
    conftest.run_this_test(__file__)
