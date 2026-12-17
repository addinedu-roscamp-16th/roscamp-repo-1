// 로봇 받침대 v3 (2026-12-17) — 조립 바깥 치수 297 x 210 x 140 mm
//   v1 에서 바뀐 점: 윗면 구멍·옆 창·빈 속을 없애고 속이 찬 덩어리로 함.
//   JetCobot 은 흡착판 달린 자체 베이스로 윗면에 붙임.
//   속은 슬라이서 채움(infill)으로 채워짐. 채움 비율은 README 참고
//   X1C 베드(256)보다 길어 좌우 두 조각. 도브테일 3개로 결합(볼트 없음)
//   v2 에서 바뀐 점: 왼쪽 끝 위를 폭 50 x 높이 100 으로 깎아 계단 모양
//   (높이 40 턱이 남음). 왼쪽은 바로 세워, 오른쪽은 뒤집어 출력
// 원점: 바닥 중심, +Z 위
// part = "assembly" | "explode" | "left" | "right" | "left_print" | "right_print"
part = "assembly";
$fn = 64;

W = 297; D = 210; H = 140;   // 바깥 치수
R = 6;                       // 바깥 모서리 둥글기

DT_YS = [-65, 0, 65];        // 도브테일 자리
DT_NECK = 20; DT_HEAD = 32; DT_L = 12;
DT_TOP = 8;                  // 윗면에서 이만큼 아래에서 끝남 (윗면에 자국 없음)
FIT = 0.2;                   // 면마다 틈

// [수정 2026-12-17] 왼쪽 끝 계단: 폭, 위에서 깎는 높이
CUT_W = 50; CUT_H = 100;

module block() difference() {
  linear_extrude(H)
    offset(R) square([W - 2*R, D - 2*R], center = true);
  translate([-W/2 - 1, -D, H - CUT_H]) cube([CUT_W + 1, 2*D, CUT_H + 1]);
}

module half_body(s) intersection() {
  translate([s > 0 ? 0 : -W, -D, -1]) cube([W, 2*D, H + 2]);
  block();
}

// 도브테일 기둥. 위 끝은 45도로 깎아 뒤집어 출력할 때 서포트가 필요 없음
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
  // [수정 2026-12-17] 바로 세워 출력하므로 첫 층이 퍼져 끼움이
  //   빡빡해지지 않게 돌기 맨 아래 1mm 를 0.4 줄임
  for (y = DT_YS) translate([0, y, 0]) difference() {
    dovetail();
    translate([0, 0, -1]) linear_extrude(2) difference() {
      translate([0, -D/2]) square([DT_L + 5, D]);
      offset(delta = -0.4) projection(cut = true)
        translate([0, 0, -10]) dovetail();
    }
  }
}

module right() difference() {
  half_body(1);
  for (y = DT_YS) translate([0, y, 0]) dovetail(FIT);
}

module flip() translate([0, 0, H]) rotate([180, 0, 0]) children();

if (part == "assembly") { color("SteelBlue") left(); color("Orange") right(); }
if (part == "explode") {
  color("SteelBlue") left();
  translate([70, 0, 0]) color("Orange") right();
}
if (part == "left") left();
if (part == "right") right();
if (part == "left_print") left();   // 바로 세워 출력
if (part == "right_print") flip() right();
if (part == "overlap") intersection() { left(); right(); }   // 검사용
