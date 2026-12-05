// Fin-Ray-Finger zum Aufstecken auf die Backen des RoArm-M2-Greifers.
//
// Problem: Der Greifer schließt als V (ein Servo, eine Drehbacke). Je fester er drückt, desto fester
// drückt er das Werkzeug zur Öffnung hinaus. Ein Fin-Ray-Finger biegt sich unter Druck zum Werkzeug
// HIN und legt sich darum, statt es wegzuschieben.
//
// Aufbau: Hülse über die vorhandene Backe (M3-Schraube klemmt), davor der Finger als Verlängerung.
// Druck: liegend (das Profil flach auf dem Bett), keine Stützen nötig. PLA: Wände nicht dünner als
// 1 mm, sonst brechen sie. 100 % Infill ist egal, die Teile sind fast nur Wand.
// Je Backe ein Stück, die Hülse kommt von der Spitze her über das Blech, die M3-Schraube auf der Außenseite.
//
//   openscad -o finray_fest.stl finray.scad                     feste Backe
//   openscad -o finray_beweglich.stl -D jaw_w=39.4 finray.scad   bewegliche Backe

// --- Backenmaße: aus Waveshares CAD (roarm_ws_em0, meshes/link3.STL + gripper_link.STL) ---
// Beide Backen sind 1,5-mm-Bleche, ~40 mm lang, vorn spitz; geschlossen ~4 mm Spalt.
// feste Backe ~34,5 mm breit, bewegliche ~39,4 mm -> zwei Varianten (siehe Befehle oben).
jaw_w   = 34.5;  // mm: Breite der Backe (quer zur Greifrichtung)
jaw_t   = 1.5;   // mm: Dicke der Backe (in Greifrichtung)
clamp_l = 16;    // mm: so weit wird die Hülse über die Backe geschoben (weiter stößt sie an den Servo)
fit     = 0.3;   // mm Spiel je Seite; klemmt die Hülse zu stark: größer

// --- Finger ---
len     = 45;    // mm: Fingerlänge ab Backenspitze (Greifhöhe in /armtest um so viel erhöhen!)
root    = 16;    // mm: Fingertiefe an der Wurzel; ~1/3 der Länge, sonst knickt er statt sich anzulegen
wall    = 1.2;   // mm: Außenwände (PLA: ≥ 1,0)
rib     = 1.0;   // mm: Querrippen
ribs    = 5;     // Anzahl Querrippen
sleeve  = 2.0;   // mm: Wandstärke der Hülse

$fn = 32;

module profile() {  // 2D, x = entlang der Backe zur Spitze, y = zum Werkzeug hin; Kontaktflanke bei y = 0
    back = function(x) -root * (1 - x / len);  // hintere Flanke läuft zur Spitze auf die Kontaktflanke zu
    difference() {
        polygon([[0, 0], [len, 0], [0, -root]]);
        offset(delta = -wall) polygon([[0, 0], [len, 0], [0, -root]]);
    }
    intersection() {
        polygon([[0, 0], [len, 0], [0, -root]]);
        for (i = [1 : ribs]) {
            x = len * i / (ribs + 1);   // Rippen senkrecht zur Kontaktflanke
            translate([x - rib / 2, back(x) - 1]) square([rib, 1 - back(x)]);
        }
    }
    translate([-0.01, -root]) square([wall * 1.5, root]);  // kräftige Wurzel
}

module sleeve() {  // Hülse über die Backe; Backeninnenseite liegt bündig mit der Kontaktflanke
    ti = jaw_t + 2 * fit;
    wi = jaw_w + 2 * fit;
    difference() {
        translate([-clamp_l, -ti - sleeve, -sleeve]) cube([clamp_l, ti + 2 * sleeve, wi + 2 * sleeve]);
        translate([-clamp_l - 1, -ti, 0]) cube([clamp_l + 1, ti, wi]);
        // M3 zum Klemmen: 2,5 mm vorbohren, Schraube schneidet ihr Gewinde selbst
        translate([-clamp_l / 2, -ti - sleeve - 1, wi / 2]) rotate([-90, 0, 0]) cylinder(d = 2.5, h = sleeve + 2);
    }
    // Übergang Hülse -> Finger: volle Fingertiefe, damit die Wurzel nicht abreißt
    hull() {
        translate([-2, -ti - sleeve, -sleeve]) cube([2, ti + 2 * sleeve, wi + 2 * sleeve]);
        translate([0, sleeve - root, -sleeve]) cube([0.01, root, wi + 2 * sleeve]);
    }
}

module finger() {
    // Kontaktflanke liegt um die Hülsenwand vor der Backe, damit nur der Finger das Werkzeug berührt
    translate([0, sleeve, -sleeve]) linear_extrude(jaw_w + 2 * fit + 2 * sleeve) profile();
    sleeve();
}

finger();
