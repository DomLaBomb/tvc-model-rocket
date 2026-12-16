# TVC Mount Changelog

Each version lists the changes made to the version before it. Collision points are the gimbal angles at which parts make contact; they set the usable gimbal range.

## v3 (flown): changes from v2

**General**
- Switched to the "Engineering" slicer profile for all parts

**Collar 1**
- Reworked the bracket between the ring and the control arm; printed this area at 100% infill
- Changed the collar from concentric rings to a squarer shape to prevent binding caused by printer inaccuracies
- Added 0.2 mm of clearance to the servo spacing and pinhole corners
- Added 0.1 mm of clearance to the wire cutout
- Collision point 1 (motor sleeve and top of collar 1): 7.92°
- Collision point 2 (motor sleeve and bottom of servo 1 bracket): 5.67°

**Collar 2**
- Changed the collar from concentric rings to a squarer shape to prevent binding caused by printer inaccuracies
- Added 0.2 mm of clearance to the servo spacing and pinhole corners
- Added 0.1 mm of clearance to the wire cutout
- Collision point 1 (top of servo 1 bracket on collar 1, toward the back): 5.85°
- Collision point 2 (motor sleeve and top of servo 2 bracket): 5.67°

## v2: changes from v1

**General**
- Changed all hole sizes from 3.0 mm to 2.9 mm

**Collar 1**
- Removed the outside strap on the servo bracket and added a 3 mm inside strap. In v1 the bracket left too little clearance, and it had to be broken to slide the servo in; without the outside strap, the bracket flexes enough for the servo to slide in
- Widened the wire groove by 0.15 mm on each side
- Lengthened the wire clip 1.5× and increased its taper by 0.1 mm
- Widened the collar bracket by 8 mm
- Added depth to the control arm; tapered and chamfered its top end so the pushrod fits in easily
- Moved the servo bracket 0.5 mm toward the airframe
- Raised the motor sleeve screw plateaus by 0.5 mm
- Collision point 1 (motor sleeve and top of collar 1): 7.92°
- Collision point 2 (motor sleeve and bottom of servo 1 bracket): increased from 4.99° to 5.67°

**Collar 2**
- Increased the total diameter by 0.4 mm
- Removed the outside strap on the servo bracket and added a 3 mm inside strap (same fix as collar 1)
- Widened the wire groove by 0.15 mm on each side
- Moved the servo bracket 0.5 mm toward the airframe
- Collision point 1 (top of servo 1 bracket on collar 1, toward the back): 5.85°
- Collision point 2 (motor sleeve and top of servo 2 bracket): increased from 4.99° to 5.67°

**Motor sleeve**
- Extended the cover by 2.4 mm to cover the paper part of the motor
- Oriented holes left-to-right instead of front-to-back on the print bed to keep the layer seam out of them
- Made the linkage stopper a through hole

## v1: initial design

### Design basis

| Component | Dimension |
|---|---|
| Motor (F15-4) | 29 mm diameter, 114 mm long |
| Engine housing | 31.1 mm ID, 34.3 mm OD (1.6 mm wall), 100 mm internal length |
| Airframe | 76.2 mm ID, 79.3 mm OD |
| Radial space between housing and airframe | 38.1 mm − 17.15 mm ≈ 21 mm |

### Collars

The gimbal uses two nested collars. The inner collar (collar 1) pivots around the engine housing, and the outer collar (collar 2) pivots around the inner collar, giving two axes of rotation.

| | Inner collar | Outer collar |
|---|---|---|
| Inside diameter | 36.3 mm | 42.3 mm |
| Outside diameter | 40.3 mm | 46.3 mm |
| Wall thickness | 2.0 mm | 2.0 mm |
| Height | 12 mm | 12 mm |

Radial budget, from the engine housing (17.15 mm radius) outward:

| Layer | Radial thickness | Cumulative radius |
|---|---|---|
| Gap: housing to inner collar | 1.0 mm | 18.15 mm |
| Inner collar wall | 2.0 mm | 20.15 mm |
| Gap: inner to outer collar | 1.0 mm | 21.15 mm |
| Outer collar wall | 2.0 mm | 23.15 mm |
| Remaining to airframe wall (38.1 mm) | 14.95 mm | — |

The gimbal itself uses 6 mm of the ≈ 21 mm radial space, leaving about 15 mm for the servos and linkage.

### Linkage

- Servo lever arm: 37 mm off center

### Servo clearance

Early layouts placed the servos 18.5 mm off center, short of the 19.9 mm needed to clear the gimbal's motion. I used all four of the following fixes, some before printing v1 and the rest in v2:

- Moved the servos closer to center on the y-axis
- Moved servo 1 in the −x direction (which also required moving it in −z)
- Moved servo 2 in the −z direction (which also required moving it in +x)
- Reduced the gaps between collars to fit a strict 5° range (saving 0.8 mm of radial space)

### Issue found in v1

The servo brackets left too little clearance for the servos to slide in, and one bracket had to be broken to install its servo. Fixed in v2 by removing the brackets' outside straps.
