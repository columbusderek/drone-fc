# Shopping list: frame and camera tilt

Made 2026-12-21 from the frame model (`frame.scad`, `camera.scad`). US dollars, before shipping and tax.

- **seen** = price on the seller's page or in a search listing on 2026-12-21. Listings can be old; the cart is what counts.
- **est.** = my guess, no price found.

**Total: about $450** ($165 seen + $285 est.), without the Remote ID module. The gel bushes are priced in pounds; my
dollar figure for them is a guess, and shipping may add a lot.

## 1. Order now

### Aluminium

| Part | Buy | For | Price | Where |
|---|---|---|---|---|
| Sheet 1/16" (0.062") 6061-T6, 12 x 24" | 1 | Top and bottom plates (314 x 99 mm each), camera deck (112 x 100 mm). **A 12 x 12" sheet is too short.** The rest is spare | $22.32 seen | [Speedy Metals](https://www.speedymetals.com/p-82-61sh062.aspx) |
| Sheet 0.090" 6061-T6, 12 x 12" | 1 | 4 leg strips, 19 x 157 mm. The rest is spare legs | $22.05 seen | [Speedy Metals](https://www.speedymetals.com/p-84-61sh090.aspx) |
| Flat bar 1/8 x 2" 6061-T6511, 18" | 1 | 4 motor pads, 51 x 34 mm, plus spares | $4.63 seen (old listing) | [Speedy Metals](https://speedymetals.com/p-2228-18-x-2-6061-t6511-aluminum-extruded.aspx) |
| Round tube 1/2" OD x 0.035" 6061-T6, 24" | 1 | Camera tube 190 mm, GPS mast 78.4 mm, one spare of each | $9.00 seen | [Speedy Metals](https://www.speedymetals.com/p-4556-12-od-x-0035-wall-tube-6061-t6-aluminum.aspx) |
| Square tube 1/2 x 1/2 x 1/16" **6063**, 48" | 1 | Arms: 2 x 153.7 mm and 2 x 112.4 mm, plus a full spare set | $10.87 seen | [Orange Aluminum](https://orangealuminum.com/st630500063/) or [MetalsDepot](https://www.metalsdepot.com/aluminum-products/aluminum-square-tube) |
| Angle 1-1/2 x 1-1/2 x 1/16", shortest length sold | 1 | 2 camera uprights, 26 mm wide each | $10 est. | [Orange Aluminum](https://orangealuminum.com/a631500063); Home Depot sells [8 ft for $30.32](https://homedepot.com/p/p/332733442) |

I found the square tube in 6063, not in 6061-T6. It is just as stiff. It is weaker, but at full thrust the arm
sees about 12 MPa, and 6063-T52 yields at about 145 MPa. It will bend sooner in a crash; that is what the spare set is for.

### Camera tilt

| Part | Buy | Notes | Price | Where |
|---|---|---|---|---|
| Pololu 5107: 30:1 LP 6 V gearmotor, encoder, side connector | 1 | 450 rpm at 6 V, about 375 rpm at 5 V: a full half turn in about 3 s. 3 mm D shaft, 9 mm long | $29.95 seen | [Pololu](https://www.pololu.com/product/5107) |
| Cable for its encoder: 6-pin JST SH, female | 1 | | $4 est. | Pololu |
| Pololu 4036: DRV8876 motor driver, adjustable current limit | 1 | 4.5 to 37 V, 1.3 A; the motor draws 0.36 A stalled | $8.15 seen | [Pololu](https://www.pololu.com/product/4036) |
| uxcell worm set: module 0.5, 40 teeth, 1:40, **both bores 3 mm**, steel worm, brass wheel | 1 | See "Fit" below | $15 est. | [Amazon B0GH55T1TK](https://www.amazon.com/uxcell-Reduction-Rotation-Reduce-Transmission/dp/B0GH55T1TK) |
| Flanged bronze bush, 1/2" bore, 5/8" outside, 1/2" long | 2 | Cut down to about 1/4" | $8 est. | [McMaster 6338K418](https://www.mcmaster.com/product/6338K418/) |
| Music wire 0.047" (1.2 mm) | 1 | Wind the anti-play spring: 5 coils, 16 mm inside. I found no ready-made match | $6 est. | Hardware or hobby shop |

The two tube collars are **printed**: bought 1/2" collars are 28.6 mm outside, the model has room for 24 mm, and the left one
needs the stop lug anyway.

### Sensor and electrical

| Part | Buy | Notes | Price | Where |
|---|---|---|---|---|
| MicoAir MTF-01P (flow + distance, looks down) | 1 | Take the P version; check that a cable is in the box | $41.99 seen | [Pyrodrone](https://pyrodrone.com/collections/sale-excluded/products/micoair-mtf-01p-optical-flow-12m-range-2in1-sensor) |
| VIFLY ShortSaver 2 smoke stopper, XT60 | 1 | For every first power-up | $15.99 seen | [Pyrodrone](https://pyrodrone.com/collections/smoke-stoppers/products/vifly-short-saver-2) |
| USB power meter | 1 | Shows the current when the flight controller is first powered | $12 est. | any |
| JST **GH** 1.25 mm pre-crimped kit, 2 to 10 pin | 1 | Needs 2, 4, 4, 6 and 10 pin. **Not** PicoBlade / MX1.25 / "PB1.25": they do not fit | $20 est. | [Unmanned Tech, £12.95](https://www.unmannedtechshop.co.uk/products/jst-gh-1-25mm-custom-cable-master-kit-pre-crimped-silicone-wires-2-10-pin) or a US seller |
| Barrel plug PP3-002B, 2.5 x 5.5 mm; capacitor 220 µF 50 V, Panasonic EEU-FR1H221 | 2 each | Jetson supply | $5 est. | [DigiKey](https://www.digikey.com/) |
| 5 V buzzer, active or passive | 1 | The flight controller drives it at about 4 kHz | $2 est. | any |
| XT60 pigtails; silicone wire 12, 18 and 22 AWG, red and black | 1 set | Skip sizes you have | $20 est. | any |

### Soft mounts for the camera deck

They replace the damping balls. The balls are too soft: the cameras would tilt too much against the flight controller's IMU.

| Part | Needed | Buy | Notes | Price | Where |
|---|---|---|---|---|---|
| Taica gel bush, type **S** (not S-5 or S-6) | 4 | 6 | M3, 11 mm wide, made for 0.2 to 0.75 kg on four. The gel tears easily, so two spares | £8.97 each for 5 or more, seen ($72 est.) | [RS 474-802](https://uk.rs-online.com/web/p/anti-vibration-mounts/0474802) (UK page; try the RS US shop first) |
| M3 hex post, female-female, **12 mm**, aluminium | 4 | 1 pack | | $6 est. | any |
| Wide M3 washer, 9 mm outside, 0.8 mm thick | 8 | 1 pack | Above and below each bush | $3 est. | any |
| Brass tube 5/32" OD, 1/8" bore | 4 pieces, 6.6 mm long | 1 | Sleeves inside the bushes. The 6.0 mm sleeve supplied is for a 1.0 mm plate, the deck is 1.6 mm | $4 est. | hobby shop |

Screws, from the M3 assortment: 4 x M3 x 14 from above, 4 x M3 x 6 from below. If the assortment has no 14 mm, use 12 mm.
**Not 16 mm:** it would meet the lower screw inside the post.

### Screws, spacers, soft parts

| Part | Needed | Buy | Price |
|---|---|---|---|
| Aluminium spacer 1/4" OD, #6 bore, **3/8"** long | 8, inside the arm tubes | 1 pack, McMaster | $9 est. |
| Aluminium spacer 1/4" OD, #6 bore, **1/2"** long | 8, between the plates | 1 pack, McMaster | $9 est. |
| M3 stainless socket screws, 6 to 30 mm, with **nylon lock nuts** and washers | about 50 | 1 assortment | $20 est. |
| M2 and M2.5 screws, nuts and washers | about 15 of each | 1 assortment | $15 est. |
| M2.5 standoffs: 4 x 22 mm (or 20 mm + 2 mm of washers), 3 x 6 mm | 7 | 1 brass or nylon kit | $12 est. |
| Battery straps, 20 mm wide | 2 | 1 pack | $10 est. |
| Soft M3 grommets for 4 mm holes (4), rubber feet 12 x 4 mm (4), 5 mm soft foam strip, open-cell foam, cable ties | | | $15 est. |
| Blue threadlocker | 1 | | $8 est. |

## 2. Wait

| Part | Why |
|---|---|
| Remote ID module | Needed only before outdoor flights (stage D8). Dronetag Beacon $219; Dronetag BS about $89 in an older listing. Check the FAA accepted list on the day you buy |
| Motor screws, M3 x 16 | Length depends on the thread depth in the motor, not measured yet. The pad is 3.2 mm thick. The M3 kit probably covers it |

## 3. Already have or ordered (do not buy)

Motors, props, ESC, batteries, UBECs, Jetson and SSD, camera kit, 300 mm ribbons, GPS, receiver, Pico, filament.
Ordered: Pololu D36V50F12 12 V regulator, 65 g damping balls (no longer used).

## 4. Fit: hold these cuts until the parts are here

| Do not cut or drill | Until you have |
|---|---|
| The four 7 mm soft-mount holes in the deck | The gel bushes. 7 mm is from the maker's drawing |
| Motor-mount holes in the deck, and the printed motor cradle | The worm and gearmotor. The worm is 18 mm long, the model assumed 10 mm |
| Bush holes in the uprights | The bushes |
| Any hole or slot in the body plates | You have measured the 5 V supply (UBEC), which sits on them |

The arms, legs, motor pads, camera tube and mast can be cut as soon as the metal arrives.

**Worm:** in a scratch copy I moved the motor back 8 mm and set the shafts 15.5 mm apart instead of 15. All model checks
passed. `camera.scad` is not changed yet; it needs the real worm diameter first. The motor then ends 0.5 mm from the Pico
in plan view, so the Pico may have to shift.

**Wheel:** it has to be bored from 3 mm to 12.7 mm for the tube. The listing does not give the hub diameter. If the hub is
under about 15 mm, too little is left for the 2 mm cross pin. The fallback is the KHK pair
[BG0.5-40R1](https://www.khkgears.us/catalog/product/BG0.5-40R1) and
[SW0.5-R1](https://www.khkgears.us/catalog/product/SW0.5-R1): 15 mm hub, 15.5 mm between shafts, but 5 mm bores (the worm
then needs a sleeve) and roughly $45.
