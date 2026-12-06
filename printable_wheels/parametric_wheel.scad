// FEETECH C044 prototype wheel. Units mm. No verified physical load rating.
// Select part = "core", "tire", "coupon", "assembly".
// Horn interface follows the METAL DRIVEN horn on Feetech drawing page 7.
// Print the coupon and verify your actual horn before printing four wheels.
// The metal horn supplies the spline; no printed spline is included.
part = "assembly";
wheel_d = 80; // Complete wheel diameter including tread: 60 / 80 / 100 / 120
width = 24;
web = 6.5;
rim_wall = 5;
horn_pcd = 14;
horn_pocket_d = 20.25; // Tune from the supplied four fit coupons
horn_pocket_depth = 0.6;
bolt_clearance = 3.4;
center_access_d = 7;
tire_interference_d = 0.4; // Starting point only; depends on TPU and printer
$fn = 256;
seat_r = wheel_d/2 - 3;
base_r = wheel_d/2 - 0.8;
inner_r = seat_r - rim_wall;
tread_edge = 1.0;
tread_ramp = 1.2;

function seat_profile(r) = [
    [r-.4,0],[r,.4],[r,4.5],[r-.65,5.5],[r,6.5],
    [r,17.5],[r-.65,18.5],[r,19.5],[r,width-.4],[r-.4,width]
];

module mount_cuts() {
    translate([0,0,-1]) cylinder(h=width+2,d=center_access_d);
    translate([0,0,-1]) cylinder(h=horn_pocket_depth+1,d=horn_pocket_d);
    cylinder(h=.2,d1=horn_pocket_d+.4,d2=horn_pocket_d);
    for(a=[0:90:270]) rotate([0,0,a]) translate([horn_pcd/2,0,-1])
        cylinder(h=width+2,d=bolt_clearance,$fn=64);
}

module core() {
    difference() {
        union() {
            difference() {
                rotate_extrude() polygon(concat([[0,0]],seat_profile(seat_r),[[0,width]]));
                translate([0,0,web]) cylinder(h=width+1,r=inner_r);
            }
            for(a=[0:45:315]) rotate([0,0,a+22.5])
                translate([12.5,-1.6,web-.1]) cube([inner_r-12.5+.4,3.2,8]);
        }
        mount_cuts();
    }
}

module tread_branch(z0,y0,shear) {
    multmatrix([[1,0,0,0],[0,1,shear,y0],[0,0,1,z0],[0,0,0,1]])
        translate([base_r-.3,-1.4,0]) cube([1.3,2.8,11]);
}

module tire() {
    union() {
        rotate_extrude() polygon(concat(
            [for(p=seat_profile(seat_r)) [p[0]-tire_interference_d/2,p[1]]],
            [[base_r-.35,width],[base_r,width-.35],[base_r,.35],[base_r-.35,0]]
        ));
        intersection() {
            union() {
                count=round(PI*wheel_d/8);
                for(i=[0:count-1]) rotate([0,0,i*360/count]) {
                    tread_branch(1,-2,4/11);
                    tread_branch(12,2,-4/11);
                }
            }
            rotate_extrude() polygon([
                [0,tread_edge],[base_r,tread_edge],
                [wheel_d/2,tread_edge+tread_ramp],
                [wheel_d/2,width-tread_edge-tread_ramp],
                [base_r,width-tread_edge],[0,width-tread_edge]
            ]);
        }
    }
}

module coupon() { difference() { cylinder(h=web,d=32); mount_cuts(); } }

assert(wheel_d>=60 && wheel_d<=120,"Validated diameter range is 60 to 120 mm");
assert(width==24,"Retaining grooves and tread currently require 24 mm width");
assert(web>=6.5 && web<=8,"Changing web thickness also changes bolt engagement");
if(part=="core") core();
else if(part=="tire") tire();
else if(part=="coupon") coupon();
else if(part=="assembly") { color("SteelBlue") core(); color([.16,.19,.22]) tire(); }
else assert(false,"Unknown part selection");
