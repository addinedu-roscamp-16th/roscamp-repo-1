import unittest
from demo import scene, preview, observe, propose

CMD = "왼쪽 빨간 블록을 오른쪽으로 옮겨줘"


class TestDemo(unittest.TestCase):
    def test_move(self):
        before = scene({"왼쪽": "빨간"})
        decision, after = preview(before, CMD)
        self.assertEqual(decision["mode"], "SIM_ONLY")
        self.assertEqual(decision["action"], "PICK_PLACE")
        self.assertEqual(observe(after), {"오른쪽": "빨간"})
        self.assertEqual(observe(before), {"왼쪽": "빨간"})

    def test_language_changes_decision(self):
        img = scene({"오른쪽": "파란"})
        self.assertEqual(propose(img, "파란 블록을 가운데로 옮겨줘")["target"], "가운데")
        self.assertEqual(propose(img, CMD)["action"], "HOLD")

    def test_hold(self):
        red = {"왼쪽": "빨간"}
        img = scene(red)
        unknown = img.copy()
        unknown.putpixel((50, 100), (255, 255, 255))
        for frame, text in [
            (scene(red, True), CMD), (unknown, CMD), (img.resize((320, 200)), CMD),
            (scene({}), CMD), (scene(dict(red, 오른쪽="파란")), CMD),
            (scene(dict(red, 가운데="파란")), CMD),
            (scene(dict(red, 가운데="빨간")), "빨간 블록을 오른쪽으로 옮겨줘"),
            (img, "멈춰"), (img, CMD + " 그리고 복귀해"), (img, "빨간 블록을 왼쪽으로 옮겨줘")
        ]:
            with self.subTest(text=text):
                decision, after = preview(frame, text)
                self.assertEqual(decision["action"], "HOLD")
                self.assertEqual(frame.tobytes(), after.tobytes())
