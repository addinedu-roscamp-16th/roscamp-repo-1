// 튀김 바스켓 v8 — 4 부품 조립형 (2026-12-03)
//   망(basket)  : 80% 바스켓 망 + 양 끝 벽의 끼움 받침. 세운 그대로 출력, 서포트 없음
//   고리(hook)  : 튀김기 v4 봉(지름 5)에 거는 갈고리. 옆으로 눕혀 출력, 서포트 없음
//   목(neck)    : 망 → 흰 블록을 잇는 손잡이 목 + 마름모 장부. 옆으로 눕혀 출력 (층이 목 길이 방향 → 굽힘에 강함)
//   블록(grip)  : 흰 잡는 블록 (뒤집개와 같은 실패 모양). 세워 출력
// 이음: 망 받침의 세로 홈에 고리·목의 끼움 혀를 위에서 아래로 밀어 넣음 (홈 바닥 턱에 닿을 때까지)
//   혀 단면 = 45° 주먹장 (목 2 + 벌어짐 2, 너비 6 → 10): 옆으로는 안 빠지고 위아래로만 미끄러짐
//   바스켓을 들거나 봉에 걸면 무게가 혀를 홈 바닥 쪽으로 누름 → 빠지는 방향 아님
//   내려놓을 때 혀가 위로 밀려 나오지 않게 2.2mm 핀(필라멘트 조각 / 2mm 핀 / M2 나사)을 Y 로 꽂아 잠금
//   꽉 끼우지 않음 (면마다 틈 0.15): 뒤집개처럼 빡빡하면 빼기 어려움 (사용자 2026-12-03)
// 위치: v7(frying_basket_grip.scad, SC 0.8)과 같음. 잡는 점 ↔ 고리 홈 가운데 x 147, 높이 차 31 → 튀김 동작 그대로
// 원점·축: frying_basket_mini.stl 과 같음 (바닥 z0, 손잡이 -X, 고리 +X, 그리퍼는 위에서 내려와 Y 로 닫힘)
// part = "basket" | "hook" | "neck" | "grip" (제자리)
//      | "hook_print" | "neck_print" | "grip_print" (출력 자세)
//      | "assembly" | "explode" | "assembly_section"
$fn = 48;
part = "assembly";

/* 망 */
// 2026-12-03 사용자: 망 구멍을 크게 → 옛 망(frying_basket_mini.stl 80%) 대신 새로 그린 망. 겉 크기는 같음
//   벽: 두께 2, 마름모 구멍(대각 8, 살 2) → 구멍 윗변이 45° 라 브리지·서포트 없음. 위 테두리 4mm · 아래 띠 3mm 는 막힘
//   바닥: 두께 1.6, 네모 구멍 7.6 (살 2.4, 바닥에 붙어 출력되니 모양 자유). 너겟(30 x 18 x 14)은 안 빠짐
//   끝 벽(±X)은 끼움 받침 폭(가운데 20mm)만 막힘
RIM_Z = 33.2;                               // 테두리 윗면 (옛 망 41.5 x 0.8)
B0 = [30.8, 22.8];                          // 바닥 바깥 반폭 x, y
SLP = 6.8 / RIM_Z;                          // 벽 기울기 (높이 1 당 바깥으로) → 테두리 반폭 37.6, 29.6
X_RIM = B0[0] + SLP * RIM_Z;                // 테두리 바깥 x 37.6
function wall_x(z) = B0[0] + SLP * z;       // 끝 벽 바깥면 x
function wall_y(z) = B0[1] + SLP * z;       // 옆 벽 바깥면 y
WALL = 1.6; FLOOR = 1.2; CR = 2;            // 벽 · 바닥 두께 (0.4 노즐 4줄 · 6층), 모서리 둥글기
HOLE = 4.5; BAR = 1.6;                      // 벽 마름모 반대각, 살 폭 → 구멍 약 64%
PITCH = 2 * HOLE + BAR * sqrt(2);           // 같은 줄 마름모 간격 11.3 (줄 사이는 반, 엇갈림)
F_HOLE = 8; F_BAR = 1.6;                    // 바닥 네모 구멍, 살 → 약 70%
RIM_B = 3; BOT_B = 2; CORNER = 2.5;         // 위 테두리 · 아래 띠 높이, 모서리 세로 살 폭 (구멍 없음)
SOCK_FREE = 10;                             // 끝 벽에서 받침 자리 반폭 (구멍 없음)

/* 끼움 받침 (망 양 끝 벽 바깥, 아래는 45° 받침이라 서포트 없음) */
BD = 7;                                     // 테두리에서 튀어나온 깊이 (홈 깊이 5 + 뒤 벽)
BX = X_RIM + BD;                            // 받침 바깥면 x 43.6 (고리·목의 등판이 닿는 면)
BZ0 = RIM_Z - 17;                           // 받침 아래 끝 16.2
DV_Z0 = BZ0 + 2;                            // 홈 바닥 턱 18.2 (혀가 여기 얹힘)
FIT = 0.15;                                 // 면마다 틈
// 혀 단면 (받침 바깥면 x = 0 기준, 안쪽 -x): 목 깊이 1.5 → 45° 로 2 씩 벌어짐 → 끝 1.5 는 부품 폭(2h) 그대로
//   끝 너비를 부품 폭과 같게: 옆으로 눕혀 출력할 때 혀 끝 1.5mm 가 바닥에 닿아 뜨지 않음 (목 아래는 1.5mm 브리지)
function DV(h) = [[0.5, -(h - 2)], [-1.5, -(h - 2)], [-3.5, -h], [-5, -h], [-5, h], [-3.5, h], [-1.5, h - 2], [0.5, h - 2]];
function sock_w(h) = 2 * h + 6;              // 받침 폭: 홈 양옆 벽 3mm
PIN_D = 2.2;
PIN_Z = (DV_Z0 + RIM_Z) / 2;                // 잠금 핀 높이 25.7 (Y 로 관통)
PIN_DX = -3;                                // 잠금 핀 x (받침 바깥면에서 안쪽 3)

/* 고리 (튀김기 v4 봉) */
// 2026-12-03 사용자: 수평으로 걸려야 함 → 둥근 봉(지름 5) 대신 네모 막대(튀김기 v5, fryer_v5.scad)
//   둥근 봉에 걸면 바스켓이 봉을 축으로 돌아 손잡이 쪽으로 약 26° 기욺 (무게중심이 봉보다 손잡이 쪽 9cm)
//   네모 막대: 팔 아랫면이 막대 윗면에, 등판(로봇 쪽 홈 벽)이 막대 로봇 쪽 면에 기대 → 돌지 않음
//   로봇 쪽 틈 GAP_R 0.4 → 막대 높이 10 에서 기우는 각도 asin(0.4/10) ≈ 2.3°. 튀김기 쪽(립) 틈은 넉넉히 1.5 (내려 걸 때 여유)
RBAR = [6, 16];                              // 튀김기 막대 폭(봉→조작부 방향), 높이. 윗면 = 옛 봉 윗면 (z 92.5)
GAP_R = 1.0; GAP_B = 2.0;                    // 2026-12-03 사용자: 너무 딱 맞음 → 0.4/1.5 에서 넓힘. 기울기 asin(1/16) ≈ 3.6° (막대 10 → 16)                    // 홈 틈: 로봇 쪽(등판), 튀김기 쪽(립)
HOOK_W = 14; ARM_T = 4; ARM_Z0 = RIM_Z - 2.5; SLOT = GAP_R + RBAR[0] + GAP_B; LIP_T = 2.5; LIP_DROP = 8;
HP_Z0 = ARM_Z0 - RBAR[1] - 1.5;             // 등판 아래 끝: 막대 아랫면 1.5 아래 (막대 높이 전체로 기대게)
FUN = 2;                                     // 등판 아래 끝 깔때기 (막대가 들어올 때 안내, 45°)
BP = 3.4;                                   // 고리·목 등판 두께 (받침 바깥면 → 바깥)
REACH = 147;                                // 잡는 점 → 막대 가운데 x 거리 (옛 봉 가운데와 같은 자리)

/* 흰 블록 · 장부 (v7 과 같음) */
POST = [21.5, 22, 30]; PLATE = [4, 40, 32]; PX = POST[0] / 2;
GZ0 = ARM_Z0 + 14;                          // 블록 아래 z 44.7
// 2026-12-03 사용자: 고리가 너무 큼 → 홈을 등판 바로 바깥에 붙여 고리를 줄이고, 대신 목을 늘려 잡는 점 ↔ 홈 거리(147)는 유지
SLOT_X0 = BX + BP;                          // 고리 홈 안쪽 x 48 (등판 바깥면)
SLOT_C = SLOT_X0 + GAP_R + RBAR[0] / 2;      // 막대 가운데 x 51.4
GX = SLOT_C - REACH;                        // 블록 가운데 x -95.6
X_SHOULDER = GX + PX + PLATE[0];            // 블록 +X 면 = 목 어깨 -79.25
TEN = 8; TEN_L = 18; TEN_Z = GZ0 + 10; GPIN_X = GX + 3;
NECK_W = 10.4;                              // 목 폭 = 눕혀 출력할 때 높이. 마름모 장부(대각 11.3)는 이 폭으로 위아래 0.45 씩 잘라 바닥에 닿게
 NECK_END = [TEN_Z - 6, TEN_Z + 6];   // 어깨 높이 12 (마름모 장부 높이 11.3 을 덮음)
BEAM = 7;                                   // 목 막대 두께 (세로). 2026-12-03 사용자: 목도 최대한 가볍게 → 넓은 판 대신 막대

// ---------- 공용 ----------
module xz(w) translate([0, w / 2, 0]) rotate([90, 0, 0]) linear_extrude(w) children();   // XZ 평면 2D → Y 폭 w
module diamond(s) rotate(45) square(s, center = true);
module dv2d(h, f = 0) offset(delta = f) polygon(DV(h));
function half(sx) = sx > 0 ? HOOK_W / 2 : NECK_W / 2;   // +X 받침 = 고리, -X 받침 = 목
// 혀 (sx = +1: +X 받침, -1: -X 받침). 받침 바깥면 x = sx*BX, z DV_Z0 ~ RIM_Z
module tongue(sx) translate([sx * BX, 0, DV_Z0]) mirror([sx > 0 ? 0 : 1, 0, 0]) linear_extrude(RIM_Z - DV_Z0) dv2d(half(sx));
module lock_pin(sx) translate([sx * (BX + PIN_DX), 0, PIN_Z]) rotate([90, 0, 0]) cylinder(d = PIN_D, h = sock_w(half(sx)) + 2, center = true);

// ---------- 망 ----------
module rrect(hx, hy, r) offset(r) square([2 * (hx - r), 2 * (hy - r)], center = true);
module slab(z, hx, hy) translate([0, 0, z]) linear_extrude(0.01) rrect(hx, hy, CR);
module dia2d() rotate(45) square(HOLE * sqrt(2), center = true);
// 마름모 격자 (XZ 평면, x -70~70, z 0~42) — 영역으로 잘라 씀. 가장자리 마름모는 잘려서 반쪽 구멍이 됨
module dia_field() for (r = [0 : 8], k = [-7 : 7]) translate([k * PITCH + (r % 2) * PITCH / 2, r * PITCH / 2]) dia2d();
// 벽 안쪽 높이 z 의 구멍 영역 (모서리 살 · 띠를 뺀 사다리꼴): 반폭 = 바깥 반폭 - 벽 - 모서리 살
module zone(w0, extra = 0) hull() for (z = [BOT_B, RIM_Z - RIM_B]) translate([0, 0, z]) linear_extrude(0.01)
  square([2 * (w0 + SLP * z - WALL - CORNER), 2 * (100 + extra)], center = true);
module grid() difference() {
  hull() { slab(0, B0[0], B0[1]); slab(RIM_Z, wall_x(RIM_Z), wall_y(RIM_Z)); }
  hull() { slab(FLOOR, wall_x(FLOOR) - WALL, wall_y(FLOOR) - WALL); slab(RIM_Z + 1, wall_x(RIM_Z + 1) - WALL, wall_y(RIM_Z + 1) - WALL); }
  intersection() {                                                   // 옆 벽(±Y): Y 로 뚫음
    rotate([90, 0, 0]) linear_extrude(200, center = true) dia_field();
    zone(B0[0]);
  }
  intersection() {                                                   // 끝 벽(±X): X 로 뚫음, 받침 자리 빼고
    rotate([0, 0, 90]) rotate([90, 0, 0]) linear_extrude(200, center = true) dia_field();
    rotate([0, 0, 90]) zone(B0[1]);
    for (s = [-1, 1]) translate([-100, s > 0 ? SOCK_FREE + BAR : -100, -1]) cube([200, 100 - SOCK_FREE - BAR, 50]);
  }
  intersection() {                                                   // 바닥 (네모)
    for (i = [-6 : 6], j = [-6 : 6]) translate([i * (F_HOLE + F_BAR) - F_HOLE / 2, j * (F_HOLE + F_BAR) - F_HOLE / 2, -1]) cube([F_HOLE, F_HOLE, FLOOR + 2]);
    translate([0, 0, -1]) linear_extrude(FLOOR + 2) square([2 * (B0[0] - WALL - F_BAR), 2 * (B0[1] - WALL - F_BAR)], center = true);
  }
}
module socket(sx) let(h = half(sx)) mirror([sx > 0 ? 0 : 1, 0, 0]) difference() {
  zc = (B0[0] - BX + BZ0) / (1 - SLP) - 1;               // 45° 받침이 벽에 닿는 높이
  xz(sock_w(h)) polygon([[wall_x(zc) - 1.5, zc], [BX, BZ0], [BX, RIM_Z], [wall_x(RIM_Z) - 1.5, RIM_Z]]);
  translate([BX, 0, DV_Z0]) linear_extrude(RIM_Z) dv2d(h, FIT);                    // 홈 (위로 열림)
  translate([BX, 0, RIM_Z - 1]) linear_extrude(1.01, scale = 1.25) dv2d(h, FIT);   // 입구 모따기
  translate([BX + PIN_DX, 0, PIN_Z]) rotate([90, 0, 0]) cylinder(d = PIN_D, h = sock_w(h) + 2, center = true);   // 잠금 핀 (거울 전 +X 자리)
}
module basket() { grid(); socket(1); socket(-1); }

// ---------- 고리 ----------
module hook() difference() {
  union() {
    xz(HOOK_W) {
      translate([BX, HP_Z0]) square([BP, ARM_Z0 + ARM_T - HP_Z0]);                          // 등판 (막대 아랫면보다 아래까지)
      translate([BX, ARM_Z0]) square([SLOT_X0 + SLOT + LIP_T - BX, ARM_T]);                 // 팔
      translate([SLOT_X0 + SLOT, ARM_Z0 - LIP_DROP]) square([LIP_T, LIP_DROP + 0.01]);      // 립
    }
    tongue(1);
  }
  lock_pin(1);
  xz(HOOK_W + 2) polygon([[SLOT_X0 + 0.01, HP_Z0 - 0.01], [SLOT_X0 - FUN, HP_Z0 - 0.01], [SLOT_X0 + 0.01, HP_Z0 + FUN]]);   // 등판 아래 모서리 깔때기
}

// ---------- 목 ----------
module tenon() translate([X_SHOULDER + 0.01, 0, TEN_Z]) rotate([0, -90, 0]) difference() {
  intersection() { linear_extrude(TEN_L) rotate(90) diamond(TEN); translate([-50, -NECK_W / 2, 0]) cube([100, NECK_W, 100]); }
  translate([0, 0, TEN_L - 1.2]) difference() {                  // 끝 모따기
    linear_extrude(1.3) square(30, center = true);
    linear_extrude(1.3, scale = 0.8) rotate(90) diamond(TEN);
  }
}
module neck() difference() {
  union() {
    xz(NECK_W) {
      translate([-BX - BP, DV_Z0]) square([BP, RIM_Z - DV_Z0]);                                 // 등판 (혀 높이만큼)
      hull() {                                                                                  // 막대: 등판 위쪽 → 어깨
        translate([-BX - BP, RIM_Z - BEAM]) square([BP, BEAM]);
        translate([X_SHOULDER, NECK_END[1] - BEAM]) square([1, BEAM]);
      }
      translate([X_SHOULDER, NECK_END[0]]) square([4, NECK_END[1] - NECK_END[0]]);              // 어깨 (장부 뿌리)
      hull() {                                                                                  // 어깨 아래 → 막대 이음 (장부 뿌리 보강)
        translate([X_SHOULDER, NECK_END[0]]) square([4, 1]);
        translate([X_SHOULDER + 12, NECK_END[1] - BEAM - (NECK_END[1] - BEAM - RIM_Z + BEAM) * 12 / (-BX - BP - X_SHOULDER)]) square([0.1, 0.1]);
      }
    }
    tenon();
    tongue(-1);
  }
  lock_pin(-1);
  translate([GPIN_X, 0, GZ0 - 1]) cylinder(d = PIN_D, h = PLATE[2] + 2);
}

// ---------- 흰 블록 ----------
module grip() difference() {
  union() {
    translate([GX - PX, -POST[1] / 2, GZ0]) cube(POST);
    for (sx = [-1, 1]) translate([sx > 0 ? GX + PX : GX - PX - PLATE[0], -PLATE[1] / 2, GZ0]) cube(PLATE);
  }
  for (sx = [-1, 1]) translate([GX + sx * PX, 0, GZ0 + PLATE[2]]) rotate([0, 45, 0]) cube([2.83, PLATE[1] + 2, 2.83], center = true);
  translate([X_SHOULDER + 1, 0, TEN_Z]) rotate([0, -90, 0]) {
    linear_extrude(TEN_L + 1.5) rotate(90) diamond(TEN + 2 * FIT);
    translate([0, 0, 0.4]) mirror([0, 0, 1]) linear_extrude(1.2, scale = 0.8) rotate(90) diamond(TEN + 2 * FIT + 2.4);
  }
  translate([GPIN_X, 0, GZ0 - 1]) cylinder(d = PIN_D, h = PLATE[2] + 2);
  // (2026-12-03 시험: 기둥 속을 파도 11.7 → 11.6 g 로 거의 그대로 → 뒤집개 블록과 같게 꽉 찬 채로 둠)
}

// ---------- 출력 자세 ----------
module lay(w) translate([0, 0, w / 2]) rotate([90, 0, 0]) children();   // Y 를 위로: 옆면(-Y)이 바닥
module hook_print() translate([0, 70, 0]) lay(HOOK_W) hook();
module neck_print() translate([0, -70, 0]) lay(NECK_W) neck();
module grip_print() translate([0, 0, -GZ0]) grip();

module all_parts(e = 0) {
  color([0.55, 0.57, 0.6]) basket();
  color([0.85, 0.55, 0.2]) translate([e * 0.5, 0, e]) hook();
  color([0.3, 0.5, 0.8]) translate([-e * 0.5, 0, e]) neck();
  color("white") translate([-e * 0.5, 0, e * 1.6]) grip();
}

if (part == "basket") basket();
else if (part == "hook") hook();
else if (part == "neck") neck();
else if (part == "grip") grip();
else if (part == "hook_print") hook_print();
else if (part == "neck_print") neck_print();
else if (part == "grip_print") grip_print();
else if (part == "explode") all_parts(30);
else if (part == "assembly_section") difference() { all_parts(); translate([-200, -100, -1]) cube([400, 100, 200]); }
else all_parts();
