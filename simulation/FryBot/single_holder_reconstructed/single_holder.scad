// Reconstructed from plate_holder.gcode_one.gcode.3mf. Dimensions in mm.
$fn=64;
difference(){
    union(){
        translate([-35.6,-35.6,0]) cube([71.2,71.2,5]);
        translate([-20.6,-20.6,4.9]) cube([41.2,41.2,15.1]);
    }
    for (x=[-28.1,28.1], y=[-28.1,28.1]) translate([x,y,0]){
        translate([0,0,-0.1]) cylinder(h=3.11,r=2.5);
        translate([0,0,3]) cylinder(h=2.1,r1=2.5,r2=4.6);
    }
    translate([0,0,16]) linear_extrude(height=4.1,scale=27.2/19) square([19,19],center=true);
}
