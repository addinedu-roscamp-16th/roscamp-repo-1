// 로봇 받침대 v1 (2026-12-17) — 조립 바깥 치수 297 x 210 x 140 mm
//   X1C 베드(256)보다 길어 좌우 두 조각(L, R)으로 나눔. 윗면이 바닥에
//   닿게 뒤집어 출력하면 서포트가 필요 없음.
//   결합: R 을 L 위에서 아래로 밀어 도브테일 2개를 끼우고 M4 볼트 4개로 조임
// 원점: 바닥 중심, +Z 위
// part = "assembly" | "explode" | "left" | "right" | "left_print" | "right_print"
part = "assembly";
$fn = 64;

W = 297; D = 210; H = 140;   // 바깥 치수
TOP = 5;                     // 윗판 두께
WALL = 3;                    // 바깥벽
JW = 4;                      // 이음벽 (조각마다)
RIB = 3; RIB_H = 20;         // 윗판 아래 보강 살
R = 6;                       // 바깥 모서리 둥글기

// 로봇 고정 구멍: [x, y, 지름] 을 넣으면 윗판에 뚫림.
//   x = 0 근처(±20)는 이음벽·도브테일 자리라 피할 것
// [수정 2026-12-17] JetCobot(myCobot 280 Pi) 바닥 고정 구멍 추가.
//   44 x 44 간격 4개, M4 (myCobot_280_PI_EN.pdf 20쪽 도면)
ARM_P = 44; ARM_D = 4.5;
HOLES = [for (x = [-1, 1], y = [-1, 1]) [x*ARM_P/2, y*ARM_P/2, ARM_D]];

// 도브테일
DT_Y = 50; DT_NECK = 12; DT_HEAD = 18; DT_L = 8;
FIT = 0.2;                   // 면마다 틈
// 이음 볼트 (M4 x 16 + 너트)
BOLT_D = 4.5; BOLT_Y = 85; BOLT_Z = [25, 105];
// 벽 창 (무게·출력 시간 줄임, 케이블 통로). 위아래 45도라 브리지 없음
WIN_LO = 18; WIN_HI = 112;

module outline() offset(R) square([W - 2*R, D - 2*R], center = true);

// 이음면에서 x+ 로 튀어나온 도브테일 단면, g = 면마다 틈
module dovetail(g = 0) offset(delta = g)
  polygon([[-1, -DT_NECK/2], [0, -DT_NECK/2], [DT_L, -DT_HEAD/2],
           [DT_L, DT_HEAD/2], [0, DT_NECK/2], [-1, DT_NECK/2]]);

// 폭 w 육각 창, 두께 방향 = Y
module window(w) rotate([90, 0, 0]) linear_extrude(40, center = true)
  polygon([[0, WIN_LO], [w/2, WIN_LO + w/2], [w/2, WIN_HI - w/2],
           [0, WIN_HI], [-w/2, WIN_HI - w/2], [-w/2, WIN_LO + w/2]]);

// 한쪽 절반의 기본 몸통. s = -1 왼쪽, 1 오른쪽
module half_body(s) intersection() {
  translate([s > 0 ? 0 : -W, -D, 0]) cube([W, 2*D, H]);
  difference() {
    union() {
      translate([0, 0, H - TOP]) linear_extrude(TOP) outline();
      linear_extrude(H) difference() { outline(); offset(-WALL) outline(); }
      translate([-JW, -D/2 + 1, 0]) cube([2*JW, D - 2, H]);
      // 윗판 보강 살
      intersection() {
        translate([0, 0, H - TOP - RIB_H]) linear_extrude(RIB_H + 1) outline();
        union() {
          for (y = [-DT_Y, 0, DT_Y])
            translate([-W/2, y - RIB/2, 0]) cube([W, RIB, H]);
          for (x = [-W/4, W/4])
            translate([x - RIB/2, -D/2, 0]) cube([RIB, D, H]);
        }
      }
    }
    // 앞뒤 벽 창 (조각마다 하나)
    for (x = [-W/4, W/4], y = [-D/2, D/2]) translate([x, y, 0]) window(80);
    // 양 끝 벽 창
    for (x = [-W/2, W/2], y = [-D/4 + 3, D/4 - 3])
      translate([x, y, 0]) rotate(90) window(70);
    // 이음벽 가운데 창
    rotate(90) window(60);
    for (y = [-BOLT_Y, BOLT_Y], z = BOLT_Z)
      translate([0, y, z]) rotate([0, 90, 0])
        cylinder(d = BOLT_D, h = 60, center = true);
    for (p = HOLES) translate([p[0], p[1], H - TOP - RIB_H - 1])
      cylinder(d = p[2], h = TOP + RIB_H + 2);
  }
}

module left() {
  half_body(-1);
  for (y = [-DT_Y, DT_Y]) translate([0, y, 0]) linear_extrude(H) dovetail();
}

module right() difference() {
  union() {
    half_body(1);
    // 도브테일 홈을 감싸는 블록
    for (y = [-DT_Y, DT_Y])
      translate([0, y - DT_HEAD/2 - 4, 0]) cube([DT_L + 4, DT_HEAD + 8, H]);
  }
  for (y = [-DT_Y, DT_Y]) translate([0, y, 0]) {
    translate([0, 0, -1]) linear_extrude(H + 2) dovetail(FIT);
    // 첫 층이 퍼져 홈이 좁아지는 것 대비
    translate([0, 0, H - 0.8]) linear_extrude(2) dovetail(FIT + 0.3);
  }
}

module flip() translate([0, 0, H]) rotate([180, 0, 0]) children();

if (part == "assembly") { color("SteelBlue") left(); color("Orange") right(); }
if (part == "explode") {
  color("SteelBlue") left();
  translate([0, 0, 90]) color("Orange") right();
}
if (part == "left") left();
if (part == "right") right();
if (part == "left_print") flip() left();
if (part == "right_print") flip() right();
if (part == "overlap") intersection() { left(); right(); }   // 검사용
