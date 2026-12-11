bh=3;
sl=23;
sw=12;
sh=18;
module base() {
    cylinder(r=48/2,h=bh,$fn=50);
    difference() {
        translate([0,0,bh+sh/2]) cube([sl+10,sw,sh],true);
        translate([0,0,bh+sh/2]) cube([sl,sw+1,sh+1],true);
        translate([sl/2+2.5,0,bh+sh/2-2]) cylinder(r=1,h=15,$fn=50);
        translate([-sl/2-2.5,0,bh+sh/2-2]) cylinder(r=1,h=15,$fn=50);
        translate([-(sl/2+2.5),2,1.5+3+3]) cube([8,8,3],true);
    }
}

module top() {
    bh=0;
    difference() {
        translate([0,sw/2+1.5,bh+sh/2]) cube([sl+10,3,sh],true);
        translate([0,sw/2+2,(sl-7/2)/2]) rotate([90,180,0]) union() {
            translate([0,3,-1.1]) cylinder(r=8/2,h=4,$fn=40);
            translate([0,-3,1]) cube([6,12,2],true);
        }
    }
    difference() {
        translate([0,0,bh+sh/2]) cube([sl+10,sw,sh],true);
        translate([(sl/2+2.5),-2,1+3]) cube([8,8,3],true);
        translate([0,0,bh+sh/2]) cube([sl,sw+1,sh+1],true);
        translate([sl/2+2.5,0,bh+sh/2-2]) cylinder(r=1,h=15,$fn=50);
        translate([-sl/2-2.5,0,bh+sh/2-2]) cylinder(r=1,h=15,$fn=50);
    }
    translate([0,1.5,-1.5]) cube([sl+10,sw+3,3],true);
    translate([5,0,-3-3]) cylinder(r=1,h=3,$fn=50);
}

module mount() {
    difference() {
        cube([26+11,12,43],true);
        translate([-3,0,0]) cube([27+11,12,36],true);
        translate([-33/2+8/2,0,34/2]) rotate([0,0,90]) union() {
            translate([0,0,0.5]) cylinder(r=8/2,h=3,$fn=40);
            translate([0,0,-1.1]) cylinder(r=1.5,h=6,$fn=40);
            translate([0,-6.5,1.5]) cube([6,18,4],true);
        }
        translate([-33/2+8/2,0,-33/2-6]) rotate([0,0,90]) cylinder(r=1.5,h=6,$fn=40);
        translate([2.5,0,0]) rotate([0,90,0]) cylinder(r=3,h=14+11,$fn=50);
    }
    translate([11.5+7,0,0]) rotate([0,90,0]) difference() {
        cylinder(r=6,h=14,$fn=50);
        translate([0,4,7]) cube([14,5,14],true);
        cylinder(r=3,h=14,$fn=50);
    }
}
//translate([50,0,sh]) rotate([180,0,180]) top();
translate([-60,0,sw/2]) rotate([90,0,0]) mount();
//base();

