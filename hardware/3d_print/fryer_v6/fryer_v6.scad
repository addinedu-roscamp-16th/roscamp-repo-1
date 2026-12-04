// 튀김기 v6 (2026-12-03) — v5 를 3 부품 조립형으로: 몸통(받침 기둥 · 표시등 · 스위치 · 다이얼 받침 포함) + 막대 + 다이얼 손잡이
//   막대: 기둥 위 홈에 위에서 내려 얹고, 기둥 옆에서 2.2mm 핀(필라멘트 조각)을 Y 로 꽂아 잠금. 면마다 틈 0.15 (손으로 빼고 끼움)
//         → 브리지 92mm 없이 눕혀 출력, 막대만 따로 바꿔 끼울 수 있음 (높이 · 모양 시험)
//   다이얼: 손잡이 축(지름 4, 두 갈래)이 몸통 구멍(4.4) 안 홈에 '딸깍' 걸림 → 빠지지 않고 돌아감. 세게 당기면 빠짐
//   막대 · 기둥 · 다이얼 자리는 v5 와 같음 → 바스켓 거는 자리 · 로봇 동작 그대로
// part = "body" | "hanger" | "knob" | "assembly" | "explode" | "hanger_print" | "knob_print"
// ---- 이하 v5 설명 ----
// 튀김기 v5 (2026-12-03, v4 에서 봉 → 네모 막대 · 폭 줄임 · 속 비움) — 원본 v4 (2026-11-23) — 업소용 전기 튀김기 형태 (스테인리스 몸통 + 기름통 테두리 + 뒤쪽 조작부 박스)
// 바닥 136 x 170 (v3는 160 x 137), 기름통 윗면 높이 50 (v3와 같음), 봉 받침대 꼭대기 94
// 조작부 박스는 -Y 쪽(테이블 앞 가장자리, 로봇 반대편). 로봇 쪽(+Y)은 낮게 열려 있음.
// 원점: 바닥 중심
$fn = 48;
part = "assembly";
FIT = 0.15;                // 면마다 틈 (막대 홈)
PIN_D = 2.2;
W = 110; D = 170;          // 바닥 (2026-12-03 v5: 136 → 110, 바스켓 80% 라 기름통 폭을 줄임. 깊이·높이·막대 자리는 그대로 → 로봇 동작 그대로) (2026-11-23: 160x170 → 가로만 축소, 바스켓은 손잡이가 로봇 쪽(+Y)이라 세로로 김)
H = 46;                    // 몸통 윗면
RIM_TOP = 50;              // 기름통 테두리 윗면
r = 4;                     // 몸통 모서리 둥글기
// 조작부 박스 (-Y 쪽)
CB_D = 20;                 // 깊이(Y) — 2026-11-25 32→20: 바스켓 고리가 봉을 빠져나가 기름통에 들어가도록 기름통을 길게
CB_LO = 76; CB_HI = 84;    // 앞(기름통 쪽)/뒤 높이 — 윗면이 살짝 기울어짐
CB_W = W - 8;
// 기름통
iw = 80; id = 140;         // v5: 폭 106 → 80 (바스켓 폭 59 + 양옆 10)
//        // 안쪽: 바스켓 가로 74 → 옆 여유 16씩. 세로 140 (2026-11-25 125→140): 봉에서 들어 로봇 쪽으로 1.5cm 밀어 고리가 봉을 지나도 바스켓 앞 끝이 벽 안쪽
FLOOR = 5;
RIM = 5;                   // 테두리 폭
y_ctrl0 = -D/2;            // 조작부 시작
y_well0 = -D/2 + CB_D + 3; // 기름통 안쪽 시작 (조작부 앞 3mm)
wy = y_well0 + id/2;       // 기름통 중심 y

module rbox(w, d, h, rr) {
  translate([-w/2 + rr, -d/2 + rr, 0]) minkowski() { cube([w - 2*rr, d - 2*rr, h/2]); cylinder(r = rr, h = h/2); }
}

module shell() difference() {
  union() {
    // 몸통
    rbox(W, D, H, r);
    // 기름통 테두리 (몸통 위로 4mm 올라옴)
    translate([0, wy, H - 0.01]) rbox(iw + 2*RIM, id + 2*RIM, RIM_TOP - H + 0.01, 3);
    // 조작부 박스 (윗면 기울기)
    hull() {
      translate([-CB_W/2, y_ctrl0 + 2, H - 0.01]) cube([CB_W, 1, CB_HI - H]);          // 뒤(높음)
      translate([-CB_W/2, y_ctrl0 + CB_D - 1, H - 0.01]) cube([CB_W, 1, CB_LO - H]);    // 앞(낮음)
    }
  }
  // 기름통 안쪽
  translate([-iw/2, y_well0, FLOOR]) cube([iw, id, 100]);
  // 속 비움 (2026-12-03): 몸통 속 빈 칸, 겉벽 · 바닥 · 윗면 2mm, 기름통 벽 2mm. 빈 칸 천장은 폭 20mm 이하 브리지
  difference() {
    translate([0, 0, 2]) rbox(W - 4, D - 4, H - 4, r - 2);
    translate([0, wy, -1]) rbox(iw + 4, id + 4, H + 2, 3);
  }
  // 몸통 옆 홈 라인 (장식)
  for (z = [12]) translate([0, 0, z]) difference() {
    rbox(W + 2, D + 2, 1.2, r);
    translate([0, 0, -1]) rbox(W - 1.2, D - 1.2, 4, r);
  }
  // 조작부 라벨 패널 (윗면 0.8mm 오목)
  slope = atan2(CB_HI - CB_LO, CB_D - 3);
  translate([-CB_W/2 + 14, y_ctrl0 + 2, CB_HI]) rotate([-slope, 0, 0]) translate([0, 4, -0.8]) cube([54, CB_D - 12, 2]);   // v6: 왼쪽 걸이 팔 자리 피해 x -43 → -37
}

// 조작부 윗면 소품: 온도 다이얼 + 표시등 2개 + 스위치
slope = atan2(CB_HI - CB_LO, CB_D - 3);
module on_top(x, yy) {
  translate([x, y_ctrl0 + 2, CB_HI]) rotate([-slope, 0, 0]) translate([0, yy, -0.5]) children();
}
// 2026-12-03 v5 폭 줄일 때 기둥(x ±40~46)과 다이얼·왼쪽 표시등이 겹쳤음 → 소품을 안쪽으로 (다이얼 42 → 26, 표시등 -44,-32 → -28,-18)
DIAL = [26, CB_D/2 - 1];
BEZ_H = 2;                                   // 다이얼 받침(고정) 높이, 반지름 8
KN_R = 6; KN_H = 5;                          // 손잡이 (v5 다이얼 r6, 받침 위 5 = 전체 7 그대로)
SH_D = 4; HOLE_D = 4.4; SH_L = 9;            // 축 지름, 구멍 지름 (면마다 0.2 → 잘 돌아감), 축 길이 (받침 윗면 아래)
SLOT_W = 1.2; SLOT_L = 6;                    // 축 끝 두 갈래 틈
LIP_R = 2.45; LIP_Z = [6.3, 7.3];            // 걸림 턱 반지름 (구멍 반지름 2.2 보다 0.25 큼), 받침 윗면에서 깊이
GROOVE_R = 2.65; GROOVE_Z = [5.8, 8.6];      // 몸통 구멍 안 홈

module dial_hole()                           // 몸통에서 뺄 것 (받침 윗면 = 로컬 z BEZ_H - 0.5 기준 아래로)
  on_top(DIAL[0], DIAL[1]) translate([0, 0, BEZ_H - 0.5]) mirror([0, 0, 1]) {
    translate([0, 0, -1]) cylinder(d = HOLE_D, h = SH_L + 1.5);
    translate([0, 0, GROOVE_Z[0]]) cylinder(r1 = HOLE_D / 2, r2 = GROOVE_R, h = 0.45);    // 홈 위쪽 45°
    translate([0, 0, GROOVE_Z[0] + 0.45]) cylinder(r = GROOVE_R, h = GROOVE_Z[1] - GROOVE_Z[0] - 0.9);
    translate([0, 0, GROOVE_Z[1] - 0.45]) cylinder(r1 = GROOVE_R, r2 = HOLE_D / 2, h = 0.45);
    translate([0, 0, -0.01]) cylinder(r1 = HOLE_D / 2 + 0.4, r2 = HOLE_D / 2, h = 0.4);  // 입구 모따기
  }

// 손잡이: 로컬 z 0 = 받침 윗면. 위로 손잡이, 아래로 축
module knob_local() difference() {
  union() {
    translate([0, 0, 0.2]) cylinder(r = KN_R, h = KN_H - 0.2);            // 받침 위 0.2 띄움 → 잘 돌아감
    translate([0, 0, -SH_L]) cylinder(d = SH_D, h = SH_L + 0.3);
    translate([0, 0, -LIP_Z[1]]) cylinder(r = LIP_R, h = LIP_Z[1] - LIP_Z[0]);                 // 턱
    translate([0, 0, -LIP_Z[1] - 1]) cylinder(r1 = SH_D / 2 - 0.1, r2 = LIP_R, h = 1);          // 턱 아래 비탈 (끼울 때)
    translate([0, 0, -LIP_Z[0]]) cylinder(r1 = LIP_R, r2 = SH_D / 2, h = 0.45);                 // 턱 위 45° (세게 당기면 빠짐)
  }
  translate([-SLOT_W / 2, -5, -SH_L - 1]) cube([SLOT_W, 10, SLOT_L + 1]);                  // 두 갈래
  translate([-0.6, 0.5, KN_H - 0.6]) cube([1.2, 5, 1]);                                     // 눈금 (파인 홈 → 윗면 평평, 뒤집어 출력)
}
module knob() on_top(DIAL[0], DIAL[1]) translate([0, 0, BEZ_H - 0.5]) knob_local();

// 바스켓 거는 막대 + 받침 기둥 (v5 와 같은 자리)
// 봉과 조작부 사이 22.5mm 틈 (2026-11-23: 10→25 앞으로, 로봇이 걸기 쉽게)
// 높이: 막대 윗면 92.5 → 바스켓 바닥이 기름통 테두리(50)보다 위 (기름 빼기)
ROD_R = 2.5; ROD_Y = 25; ROD_Z = 90; ROD_X = 46;
y_face = y_ctrl0 + CB_D - 0.5;
BAR = [6, 16];                               // 막대 폭(Y), 높이. 윗면 92.5
PB = 46;
BAR_Y0 = y_face + ROD_Y - BAR[0] / 2;        // 막대 조작부 쪽 면
BAR_Z0 = ROD_Z + ROD_R - BAR[1];             // 막대 아랫면 76.5
// 2026-12-03 사용자: 기둥도 조립으로 → 기둥을 몸통에서 떼고 막대와 한 부품 '걸이'(막대 + 양 끝 팔 + 장부)로 만듦
//   팔은 조작부 윗면 앞쪽에 얹히고, 팔 아래 네모 장부(5x5)가 조작부 윗면 구멍에 꽂힘. 조작부 옆면에서 2.2mm 핀을 X 로 꽂아 잠금
//   몸통은 기둥 없는 단순한 상자 → 출력 쉬움. 걸이 하나만 다시 뽑으면 막대 높이·모양을 바꿀 수 있음
//   걸이는 뒤집어(윗면 92.5 가 바닥) 출력 → 서포트 없음, 막대 브리지 없음
POST_T = 6;                                  // 팔 두께 (X), 자리 x ±40~46 (v5 기둥 자리)
YB = y_ctrl0 + 3; YF = y_ctrl0 + CB_D - 1;   // 조작부 윗면 경사 뒤 끝 -82 (84), 앞 끝 -66 (76)
function box_top(y) = y >= YF ? CB_LO : CB_LO + (YF - y) * (CB_HI - CB_LO) / (YF - YB);
TOP = ROD_Z + ROD_R;                         // 막대 · 팔 윗면 92.5
BAR_Y1 = BAR_Y0 + BAR[0];                    // 막대 로봇 쪽 면
ARM_BACK = y_ctrl0 + 9;                      // 팔 뒤 끝 -76 (조작부 윗면에 11mm 얹힘)
TEN = 5; TEN_Y = y_ctrl0 + 13; TEN_D = 12;   // 장부 크기, 가운데 y -72, 조작부 윗면 아래 깊이
TEN_Z0 = box_top(TEN_Y + TEN / 2) - TEN_D;   // 장부 아래 끝
HPIN_Z = TEN_Z0 + 4;                         // 잠금 핀 높이 (X 방향)
function arm_x(s) = s > 0 ? ROD_X - POST_T : -ROD_X;
function arm_cx(s) = arm_x(s) + POST_T / 2;  // ±43
module arm(s) translate([arm_x(s), 0, 0]) rotate([90, 0, 90]) linear_extrude(POST_T)
  polygon([[BAR_Y1, CB_LO + FIT], [BAR_Y1, TOP], [ARM_BACK, TOP], [ARM_BACK, box_top(ARM_BACK) + FIT], [YF, CB_LO + FIT]]);
module tenon_at(s, grow = 0) translate([arm_cx(s) - TEN / 2 - grow, TEN_Y - TEN / 2 - grow, TEN_Z0 - grow]) cube([TEN + 2 * grow, TEN + 2 * grow, box_top(TEN_Y - TEN / 2) - TEN_Z0 + 2 + (grow > 0 ? 20 : 0)]);
module hpin(s) translate([s * (CB_W / 2 + 1), TEN_Y, HPIN_Z]) rotate([0, -s * 90, 0]) cylinder(d = PIN_D, h = CB_W / 2 + 1 - arm_cx(s) + TEN / 2 + 1.5);
module hanger() difference() {
  union() {
    translate([-ROD_X, BAR_Y0, BAR_Z0]) cube([2 * ROD_X, BAR[0], BAR[1]]);   // 막대 (v5 와 같은 자리)
    for (s = [-1, 1]) { arm(s); tenon_at(s); }
  }
  for (s = [-1, 1]) hpin(s);
}

module body() difference() {
  union() {
    shell();
    on_top(DIAL[0], DIAL[1]) cylinder(r = 8, h = BEZ_H);                          // 다이얼 받침 (고정)
    for (x = [-28, -18]) on_top(x, DIAL[1]) cylinder(r = 3, h = 2.5);            // 표시등
    on_top(10, DIAL[1]) translate([-6, -4, 0]) cube([12, 8, 1.5]);                // 스위치
  }
  for (s = [-1, 1]) { tenon_at(s, FIT); hpin(s); }                               // 장부 구멍 · 핀 구멍
  dial_hole();
}

// 출력 자세
module hanger_print() translate([0, 0, TOP]) rotate([180, 0, 0]) hanger();       // 뒤집음: 윗면 92.5 가 바닥, 장부가 위로
module knob_print() translate([0, 0, KN_H]) rotate([180, 0, 0]) knob_local();     // 뒤집음: 손잡이 윗면이 바닥

if (part == "body") body();
else if (part == "hanger") hanger();
else if (part == "knob") knob();
else if (part == "hanger_print") hanger_print();
else if (part == "knob_print") knob_print();
else if (part == "explode") { color([0.75, 0.76, 0.78]) body(); color([0.85, 0.55, 0.2]) translate([0, 0, 30]) hanger(); color([0.2, 0.2, 0.2]) translate([0, 0, 15]) knob(); }
else if (part == "none") ;
else { color([0.75, 0.76, 0.78]) body(); color([0.85, 0.55, 0.2]) hanger(); color([0.2, 0.2, 0.2]) knob(); }
