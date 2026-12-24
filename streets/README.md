# The street layer

These files hold everything that the Mac app draws and simulates at street level in a region of 6.2 by 5.1 kilometres around central Perth, South Perth and Kings Park. The C++ headers `src/street_*.hpp` read them, and `src/street.metal` shades them. Coordinates use the project grid, in metres east and south of 31.96° S, 115.855° E.

| File | What it holds | Source |
| --- | --- | --- |
| `ground.gz` | Carriageways, kerbs, medians, footpaths, a 1 m land-cover map, terrain, grass avenues | OpenStreetMap, City of Perth kerb survey, Copernicus terrain |
| `buildings.gz` | 14,064 footprints with height, use, facade family, roof form and frontages | OpenStreetMap, Microsoft building footprints |
| `network.gz` | 8,444 street links, one for each direction of travel, with lanes, turns, crossings, signals and daily volumes | OpenStreetMap, Main Roads WA traffic counts |
| `timetable.gz` | Transperth trips from 15 December 2026 to 15 March 2027, matched to the streets | Transperth |
| `footways.gz` | Footpaths, their width, doorways and crossings | OpenStreetMap |
| `tunnel.gz` | The two bores of the Northbridge Tunnel, their mouths and the cuttings that lead there | OpenStreetMap; shape and fittings from [video and photographs](../references/ATTRIBUTION.md#northbridge-tunnel) |
| `people.gz`, `people-*.gz` | 40 people and 24 movements | Microsoft Rocketbox |
| `trees.gz`, `leaves-*.jpg` | 12 kinds of tree and shrub, grown by `trees.py` | Drawn for this project |
| `surface-*.jpg` | 28 ground, wall and roof materials | Drawn by `textures.py`; asphalt and lawn from Poly Haven |
| `blackletter.gz` | The letters on the signs of London Court | Drawn by `blackletter.py` from [Manufacturing Consent](../CREDITS.md#the-street-layer) |
| `openness.gz` | How much sky each part of the street sees | Computed from the buildings |
| `landmarks.json` | Heights, facades and roofs set by hand from photographs | [Photo list](../references/street-photos.json) |
| `kept.json`, `corridor.json` | Buildings and the foreshore strip that keep their earlier hand-made models | This project |

## What is measured and what is estimated

- **Buses** run the published trips for the date and time shown in the app. They keep to the mapped streets of their route and wait at the lights, so they can run late as real ones do. The feed has no passenger numbers, so the number of people on board is a guess from the hour.
- **Traffic** starts from the weekday counts in Main Roads' Metropolitan Traffic Digest and a daily pattern. Streets without a count use a typical figure for their class. Each driver then follows lanes, gives way and obeys the signals. Bus stations, bus ramps and bus lanes that the map closes to cars carry buses alone.
- **Junctions.** The map draws each street to the middle of a junction. `pack_network.py` works out where its lanes really end, and the stop lines, arrows and signals stand there. Where two roads merge or part, `network.py` gives each its own lanes. `ground.py` follows every lane and turn with the wheels of a car, or of a bus on bus roads, and keeps the kerbs out of their way. The islands between carriageways and slip roads fill what is left, so their shapes are estimates unless the map has them. Where the map draws the two directions of a street closer together than their lanes are wide, the app moves both over and paints a double line between them.
- **Signals** stand where OpenStreetMap maps them: 171 junctions and 39 crossings between junctions. The phases and timing are designed for the shape of each junction. They are not Main Roads' own timings.
- **People** follow mapped footpaths. How many there are is estimated from the street, the hour and the day. Building workers are out on workdays, and jackets and jumpers in the cooler months. At every step each of them works out whom they would meet in the next few seconds and changes direction or pace by their share. [`street_avoid.hpp`](../src/street_avoid.hpp) follows [Reciprocal n-Body Collision Avoidance](https://gamma.cs.unc.edu/ORCA/) by van den Berg, Guy, Lin and Manocha (2011). Bodies are solid, so a bump pushes both sides.
- **Places without cars.** The City of Perth lets vehicles into Hay Street Mall and Murray Street Mall only [with a permit, mostly at night](https://perth.wa.gov.au/businesses/health-approvals-licenses-and-permits/mall-access-deliveries-and-loading-docks), and closes them with [bollards](https://yoursay.perth.wa.gov.au/mall-safety-bollards). The app keeps cars out of both, of Forrest Place and of London Court at all hours. The number, shape and places of its bollards are estimates.
- **Parking.** Bays at the kerb are drawn where the City of Perth has measured them. The lines in car parks are worked out from the cars that stand there.
- **The Northbridge Tunnel** lies where the map draws it, with three lanes each way and an exit every 60 metres. How deep it runs, how steeply it dips at the mouths and the widths of its walls are estimates. `network.py` rounds the corners of the mapped line, `tunnel.py` gives the road one smooth line from the streets at one end to those at the other, and `levels.py` keeps it at least 7 metres below the streets above. The leaf pattern on the terracotta portals is drawn for this project and does not copy the artwork there. The unnamed slip roads share the traffic count of the tunnel.
- **Terrain** comes from a 30 metre surface model, which turns the cliffs of Kings Park into a long slope. `levels.py` carries the level of the park out to the edge that OpenStreetMap maps and drops from there. Heights near that edge are therefore estimates.
- **Bridges** are mapped without heights. `levels.py` gives each one room for whatever passes beneath it, limits how steep a street can be, keeps the two directions of a divided street level with each other and lays every junction in one plane, and `footbridges.py` brings streets, ramps and stairs down to the ground from there. Their slopes are therefore estimates. Where a bridge and a street still do not meet at the same height, the app lays a short ramp from kerb to kerb when it starts ([`street_ways.hpp`](../src/street_ways.hpp)).
- **Buildings across a street.** `buildings.py` lifts the ones that are bridges, opens a passage through others and cuts the rest back to the kerb.
- **New buildings.** The photographs of the WACA Ground and of ECU City show them before they were finished in 2026. The WACA's northern pavilion and ECU City's glass follow written descriptions, so their details are estimates.
- **London Court** stands on its mapped outline. `street_court.hpp` builds the fronts, the passages and 24 houses after photographs and videos. Their widths, heights and order are estimates, and the shops are invented.
- **Trees** in the City of Perth stand at their surveyed positions with their recorded species. Elsewhere they are placed by land use. Around five lookouts of Kings Park they are kept low enough to leave the view open.

After 15 March 2027 the app repeats the last matching week of the timetable. Run `transit.py` on a newer feed to update it.

## Rebuild

The steps need Python 3.12 with `numpy scipy shapely osmium opencv-python-headless numba mapbox_earcut cairocffi`, the [inputs of the original scene](../docs/RENDER.md#rebuild-the-geography). Work files go to `build/streets`.

```sh
mkdir -p build/streets
python streets/osm.py geo/raw/Perth.osm.pbf build/streets/osm.pkl
python streets/network.py build/streets/osm.pkl build/streets/network.pkl
python streets/levels.py build/streets geo/height.npy geo/river.wkb data/geo.bin
python streets/footbridges.py build/streets
python streets/pack_network.py build/streets streets data/geo.bin
clang++ -std=c++20 -O2 streets/paths.cpp -lz -o build/paths && build/paths build/streets/paths.f32
python streets/ground.py build/streets geo && python streets/pack_ground.py build/streets streets
python streets/tunnel.py build/streets streets
python streets/buildings.py build/streets geo && python streets/pack_buildings.py build/streets streets
python streets/openness.py build/streets streets
python streets/footways.py build/streets streets
python streets/transit.py GTFS_FOLDER build/streets streets
python streets/textures.py streets && python streets/trees.py streets
python streets/blackletter.py FONT.woff streets/blackletter.gz
```

`paths.cpp` needs a Mac, because it reads the packed streets through the app's own headers. `corridor.py` finds the outline of the strip that keeps its hand-made roads. It needs a dump of the triangles of those roads, so run it only after you change them.

`people.py` also needs Blender's Python module, `embreex`, `trimesh`, `pillow` and files from Microsoft Rocketbox. The usage line at the top of each script lists its arguments.

## Terms

Timetable information is from [Transperth](https://www.transperth.wa.gov.au), where it is available free of charge. This project is not endorsed by Transperth or the Public Transport Authority. Map data © OpenStreetMap contributors, and the derived files `ground.gz`, `buildings.gz`, `network.gz` and `footways.gz` are available under [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/). See [CREDITS.md](../CREDITS.md#the-street-layer) for the full notices and [LICENSE-Rocketbox.txt](LICENSE-Rocketbox.txt) for the people.
