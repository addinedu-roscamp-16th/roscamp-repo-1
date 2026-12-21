"""[신규 2026-12-21] 바구니 잡음 판정 범위(12-18 값 유지)와 관측 이동량을 지령값으로 계산."""
from frybot_arm.arms.aa85 import aa85_basket


def test_grip_held_range():
    lo, hi = aa85_basket.GRIP_HELD
    assert not lo <= 11 <= hi      # 빈 닫힘 근처(C0003 11·C0004 10 은 손잡이를 놓친 값)
    assert not lo <= 10 <= hi      # 빈 닫힘(12-18)
    assert lo <= 13 <= hi and lo <= 14 <= hi   # 12-18 성공 값


def test_see_basket_uses_command_when_close(monkeypatch):
    """[2026-12-21] 읽은 값이 지령과 2° 안이면 이동량은 지령값으로 계산, 멀면 읽은 값."""
    from frybot_arm.arms.aa85 import aa85_motions as M
    seen = []
    monkeypatch.setattr(aa85_basket, 'tag_shift', lambda q, img, cal, tid, ref: seen.append(list(q)) or
                        aa85_basket.np.zeros(3))
    b = aa85_basket.Basket.__new__(aa85_basket.Basket)
    b.cal = {'tag': {'id': 24}, 'basket': {}}
    b.flush = lambda: None
    b.fb = lambda *a: None
    b.log = lambda **k: None
    b._snap = lambda name=None: None
    b.n = 0
    read = [v + 0.7 for v in M.FRY_2]
    b._read = lambda: list(read)
    b.see_basket(q_cmd=M.FRY_2)
    assert seen[-1] == list(M.FRY_2)
    read = [v + 3.0 for v in M.FRY_2]
    b.see_basket(q_cmd=M.FRY_2)
    assert seen[-1] == read
    b.see_basket()
    assert seen[-1] == read
