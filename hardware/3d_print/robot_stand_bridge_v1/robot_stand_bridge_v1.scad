// 로봇 받침대 다리형 v1 (2026-12-17) — 바닥 297 x 210, 높이 140 mm
//   상판 양옆에 비스듬한 다리가 달린 모양. 새로 설계한 것이며
//   MakerWorld 1123111 (Monitor Stand, Wiciu121)은 모양만 참고함
//   같은 조각 2개를 이음면끼리 마주 대고 안쪽 테두리를 M4 볼트 7개로 조임
// 원점: 바닥 중심, +Z 위. 다리는 앞뒤(±Y), 이음면은 x = 0
// part = "assembly" | "explode" | "piece" | "print"
part = "assembly";
$fn = 64;

W = 297; D = 210; H = 140;   // 바깥 치수
TOP = 175;                   // 윗면 폭 (모서리 둥글기 전). 평평한 폭은 약 160
T = 15;                      // 상판·다리 두께
R_OUT = 8; R_IN = 20;        // 바깥·안쪽 모서리 둥글기
FL = 25; FL_T = 6;           // 이음면 안쪽 테두리 깊이, 두께
BOLT_D = 4.5;

// 바깥 윤곽 (y, z). 아래로 늘려 두고 z = 0 에서 자름
S = (D - TOP)/2/H;           // 다리 기울기
module outer() offset(R_OUT) offset(delta = -R_OUT) polygon([
  [-TOP/2, H], [TOP/2, H],
  [D/2 + 100*S, -100], [-D/2 - 100*S, -100]]);
module inner(t) offset(R_IN) offset(delta = -t - R_IN) outer();
module ground() translate([-D, 0]) square([2*D, 2*H]);

module arch(t) intersection() {
  difference() { outer(); translate([0, -t]) inner(t); inner(t); }
  ground();
}

// 볼트 자리 (y, z): 상판 아래 3개, 다리마다 2개
BZ = H - T - FL/2;
function leg_y(z) = D/2 - S*z - T - FL/2;
BOLTS = [[-45, BZ], [0, BZ], [45, BZ],
         for (s = [-1, 1], z = [25, 75]) [s*leg_y(z), z]];

// 이음면이 z = 0, 바깥 끝이 z = W/2 인 조각 (출력 방향)
module piece_flat() {
  linear_extrude(W/2) arch(T);
  linear_extrude(FL_T) difference() {
    arch(T + FL);
    for (b = BOLTS) translate(b) circle(d = BOLT_D);
  }
}

module piece() rotate([90, 0, 90]) piece_flat();

if (part == "assembly") {
  color("SteelBlue") piece();
  color("Orange") rotate(180) piece();
}
if (part == "explode") {
  translate([50, 0, 0]) color("SteelBlue") piece();
  translate([-50, 0, 0]) color("Orange") rotate(180) piece();
}
if (part == "piece") piece();
if (part == "print") translate([0, -H/2, 0]) piece_flat();
if (part == "overlap") intersection() { piece(); rotate(180) piece(); }
