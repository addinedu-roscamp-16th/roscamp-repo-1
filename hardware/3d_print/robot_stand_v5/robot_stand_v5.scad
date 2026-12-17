// 로봇 받침대 v5 (2026-12-17) — 바닥 297 x 210, 높이 140 mm
//   v4 에서 바뀐 점: 위쪽 덩어리(297 x 160 x 100)를 뒤(+Y)로 25 옮김.
//   앞 턱 75, 뒤는 위가 바닥보다 25 튀어나옴 → 전체 깊이 235
//   서포트가 필요 없게 두 조각 모두 바깥 끝면을 바닥에 대고 눕혀 출력
//   속은 슬라이서 채움(infill)으로 채워짐. 채움 비율은 README 참고
// 원점: 바닥판 중심, +Z 위, -Y 앞(계단 쪽)
// part = "assembly" | "explode" | "left" | "right" | "left_print" | "right_print"
part = "assembly";

W = 297; D = 210; H = 140;   // 바닥 크기와 전체 높이
LOW_H = 40;                  // 아래 덩어리(턱) 높이
TOP_D = 160;                 // 윗면 깊이
SHIFT = 25;                  // 위쪽을 뒤로 옮긴 거리
C = 4;                       // 세로 모서리 45도 깎기 (눕혀 출력 가능)

Y0 = -D/2 + (D - TOP_D) + SHIFT;   // 위쪽 앞면 y = -30
Y1 = Y0 + TOP_D;                   // 위쪽 뒷면 y = 130

// 도브테일: 위아래 덩어리가 겹치는 y -30 ~ 105 안에만 둠
DT_YS = [-5, 37.5, 80];
DT_NECK = 20; DT_HEAD = 32; DT_L = 12;
DT_TOP = 8;                  // 윗면에서 이만큼 아래에서 끝남 (윗면에 자국 없음)
FIT = 0.2;                   // 면마다 틈

// x 폭 W, y 는 a ~ b 인 판. 네 귀퉁이를 C 만큼 깎음
module plate(a, b) polygon([
  [-W/2 + C, a], [W/2 - C, a], [W/2, a + C], [W/2, b - C],
  [W/2 - C, b], [-W/2 + C, b], [-W/2, b - C], [-W/2, a + C]]);

module body() {
  linear_extrude(LOW_H) plate(-D/2, D/2);
  translate([0, 0, LOW_H - 0.01]) linear_extrude(H - LOW_H + 0.01)
    plate(Y0, Y1);
}

module half_body(s) intersection() {
  translate([s > 0 ? 0 : -W, -D, -1]) cube([W, 2*D, H + 2]);
  body();
}

module dovetail(g = 0) difference() {
  translate([0, 0, g > 0 ? -1 : 0])
    linear_extrude(H - DT_TOP + g + (g > 0 ? 1 : 0)) offset(delta = g)
      polygon([[-1, -DT_NECK/2], [0, -DT_NECK/2], [DT_L, -DT_HEAD/2],
               [DT_L, DT_HEAD/2], [0, DT_NECK/2], [-1, DT_NECK/2]]);
  translate([0, 0, H - DT_TOP + 2*g]) rotate([0, 45, 0])
    translate([0, -D/2, 0]) cube([60, D, 60]);
}

module left() {
  half_body(-1);
  for (y = DT_YS) translate([0, y, 0]) dovetail();
}

module right() difference() {
  half_body(1);
  for (y = DT_YS) translate([0, y, 0]) dovetail(FIT);
}

if (part == "assembly") { color("SteelBlue") left(); color("Orange") right(); }
if (part == "explode") {
  color("SteelBlue") left();
  translate([70, 0, 0]) color("Orange") right();
}
if (part == "left") left();
if (part == "right") right();
// 바깥 끝면이 베드에 닿고 이음면이 위로 감
if (part == "left_print") translate([0, 0, W/2]) rotate([0, -90, 0]) left();
if (part == "right_print") translate([0, 0, W/2]) rotate([0, 90, 0]) right();
if (part == "overlap") intersection() { left(); right(); }   // 검사용
