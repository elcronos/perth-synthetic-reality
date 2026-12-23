# Asset attribution and licensing manifest

## What the MIT licence covers

The original source code, shaders, build scripts, prompt and project documentation are available under [MIT](LICENSE). Keep the copyright and permission notice in copies or substantial portions of the software. Third-party data, their geographic derivatives, reference material, names and marks retain the terms below. The MIT grant does not relicense these inputs or the rendered films. Host libraries, system fonts and neural voice weights are external dependencies.

## Interactive driving

[agileandy’s PR #1](https://github.com/elcronos/perth-synthetic-reality/pull/1) contributed the WebGL driving mode, including mapz driving physics, map and traffic code, under the repository’s MIT licence. This version uses [commit 6f22242](https://github.com/elcronos/perth-synthetic-reality/commit/6f22242a0108beb2127806c1b1d4fff6f867d4bb). The C++ version adapts that logic and shares the road, collision and map assets. The road graph in `portable/roads.json`, derived layers in `portable/drive.gz` and `portable/minimap.jpg` include OpenStreetMap contributions under ODbL 1.0.

The native street layer uses OpenStreetMap building outlines, amenities, street furniture, land cover and trees from the [Perth extract](geo/README.md). The derived `geo/street.json.gz` and `geo/street-cover.gz` are available under ODbL 1.0. Storefront names are mapped points of interest. Signs, vehicle models and architectural features are artistic reconstructions.

[Trees in the City](https://catalogue.data.wa.gov.au/dataset/perth-trees-in-the-city) © City of Perth, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The separate `geo/perth-trees.json.gz` snapshot contains local coordinates, tree identifiers, botanical names and reported heights within the driving area. The scene omits duplicates and conflicting placements, estimates missing heights and uses procedural vegetation models.

[Kerb Lines](https://www.arcgis.com/home/item.html?id=a5412ab1df0045df87b748f644831ed2) and [Parking Bays Restrictions](https://www.arcgis.com/home/item.html?id=f0224db0c0784dd88fb5820676eced5f) © City of Perth, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The [driving layer](geo/README.md#road-widths-and-parking) converts kerb lines to estimated mid-block widths and filters parking polygons for vehicle and line placement. The adaptations are in `geo/road-widths.json`, `geo/parking-bays.json`, the road mesh, the maps and the street layer. Occupancy is simulated.

[KartaView sequence 1463770](https://kartaview.org/details/1463770/392/track-info) © Grab and KartaView Contributors, [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/). Eleven westbound views from 31 May 2019 informed the [Riverside Drive plantings](src/motor_riverside.hpp), [palms](src/motor_palms.hpp) and [road markings and signs](src/motor_river_signs.hpp). The scene uses reconstructed geometry. It does not embed the photographs. Tree heights, sign positions, drainage, lighting between mapped poles and the shape of the parking taper are estimates.

The [foreshore cruise reference guide](references/ATTRIBUTION.md#foreshore-cruise-references) identifies the scenes from DL Studio – Australia's [Scenic Perth Drive](https://www.youtube.com/watch?v=44W-iCisZ60), additional architectural photographs and the mapped waterfront features. The video and external hotel photographs served as visual references only. All modelled signs, building details, scenery and lighting are local geometry or shader effects.

The [Poly Haven CC0 materials](https://polyhaven.com/license) in `references/materials/` are [Asphalt 03](https://polyhaven.com/a/asphalt_03) by Charlotte Baglioni and Dario Barresi and [Aerial Asphalt 01](https://polyhaven.com/a/aerial_asphalt_01) by Rob Tuytel. The shader combines aggregate colour, relief and seams with simulated rain and traffic wear.

The app uses the [Grass Ground](https://polyhaven.com/a/grass_ground) scan by Charlotte Baglioni, Poly Haven, [CC0](https://polyhaven.com/license), for grass colour and surface relief. The [diffuse map](references/materials/grass_ground_diff_1k.jpg) and [normal map](references/materials/grass_ground_nor_gl_1k.jpg) ship with the app.

The [photo guide](references/ATTRIBUTION.md) has individual source, author and licence links for all eleven Wikimedia Commons images. The interactive video shows the original Quay Bridge crop by Tomer_T from Dietmar Rabich’s photograph, the Perth Station photograph by -wuppertaler and the Wellington Buildings photograph by Steelkamp. The last photograph informed the 3D corner model. Keep the respective credits with those images. The optional Street View command opens Google Maps externally. The project includes no Google imagery.

The native interactive cockpit, mirror, vehicles, icon and engine audio are procedural. The local Mac app includes SDL and libjpeg-turbo. Their notices are in `Contents/Resources/Licenses`.

## The street layer

The files in [`streets/`](streets/README.md) drive the live aerial and street modes.

- **Timetable.** Bus, train and ferry times come from Transperth's published timetable feed. The information is available free of charge from [www.transperth.wa.gov.au](https://www.transperth.wa.gov.au). The project reorganised it and matched it to a street network, so it may contain errors that the original does not. Transperth and the Public Transport Authority of Western Australia neither endorse nor take part in this project. Check their website before you travel.
- **Map.** Streets, footpaths, crossings, signals, bus stops, buildings and land use © OpenStreetMap contributors, ODbL 1.0. The derived `ground.gz`, `buildings.gz`, `network.gz` and `footways.gz` are available under [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/).
- **City of Perth.** Kerb lines and the tree survey © City of Perth, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), adapted as described above.
- **Traffic volumes.** Weekday counts from the [Metropolitan Traffic Digest](https://www.mainroads.wa.gov.au) © Main Roads Western Australia, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), assigned to streets and spread over the day by this project.
- **People.** Avatars and motion from the [Microsoft Rocketbox Avatar Library](https://github.com/microsoft/Microsoft-Rocketbox), © 2020 Microsoft, [MIT licence](streets/LICENSE-Rocketbox.txt). Meshes and clips were reduced and the textures repacked.
- **Materials.** Asphalt and lawn start from the Poly Haven CC0 scans listed above. The other materials, the trees, the vehicles and the sounds are synthesised by the code in this repository.
- **Lettering.** The signs of London Court are set in [Manufacturing Consent](https://github.com/googlefonts/manufacturing-consent-font), © 2019 The Manufacturing Consent Project Authors, under the [SIL Open Font License 1.1](streets/LICENSE-ManufacturingConsent.txt). `blackletter.gz` holds pictures of its letters.
- **Photographs.** [479 Wikimedia Commons photographs](references/street-photos.json) of Perth's streets, buildings, buses and parks guided shapes, colours and proportions. None of them is included in the project, nor is any frame of the [videos](references/ATTRIBUTION.md#london-court) that show London Court. The shop names there are invented.

## Film and still credits

Map data © OpenStreetMap contributors, distributed under the Open Database License 1.0. [openstreetmap.org/copyright](https://www.openstreetmap.org/copyright)

Additional building geometry and estimates from Microsoft Global ML Building Footprints under CDLA-Permissive 2.0. [Microsoft source](https://github.com/microsoft/GlobalMLBuildingFootprints) · [Licence copy](geo/CDLA-Permissive-2.0.txt)

Terrain produced using Copernicus WorldDEM-30 © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved. The original surface model was filtered, resampled and locally graded. [Copernicus data terms](https://dataspace.copernicus.eu/explore-data/data-collections/copernicus-contributing-missions/collections-description/COP-DEM)

Lighting from *Industrial Sunset (Pure Sky)* by Sergej Majboroda and Jarod Guest, Poly Haven, CC0. [Asset page](https://polyhaven.com/a/industrial_sunset_puresky) · [CC0 terms](https://polyhaven.com/license)

The [4K Riverside Drive film](https://elcronos.github.io/perth-synthetic-reality/films/riverside-drive/) uses the native simulator’s [3D cabin](src/motor_interior.hpp), live mirrors, [vehicle models](src/drive_cars.hpp) and [synthesised stereo sound](src/motor_sound.hpp). The signs use Helvetica Neue from macOS at render time.

The legacy `--drive` renderer uses a transparent [cockpit foreground](src/drive-interior.png) created with OpenAI image generation for the original film.

The video files contain these credits in their metadata. Use the credits above in the description or alongside any shared film or still, since platforms can strip metadata. Supply the corresponding adapted geographic data under ODbL for public distribution. The packaged source and data provide the inputs and procedures for rebuilding them.

## Geographic database and reconstruction inputs

The adapted OpenStreetMap database, including building geometry, simplified map animation, road placement and the browser geometry derived from it, is available under the [Open Database License 1.0](https://opendatacommons.org/licenses/odbl/1-0/). The [release](https://github.com/elcronos/perth-synthetic-reality/releases/tag/v1.0.0) offers the machine-readable scene, filtered map and supplementary inputs, together with this repository's rebuild instructions. Microsoft and Copernicus contributions retain their respective credits and terms. Attribute the database if you publish a downstream work. Keep the CDLA agreement with any redistribution of Microsoft's data.

Unmodified Copernicus GLO-30 tile notice

> © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.

The modified terrain notice is in the film credits above. See [Copernicus DEM terms and credits](https://dataspace.copernicus.eu/explore-data/data-collections/copernicus-contributing-missions/collections-description/COP-DEM).

## Inventory

| Files or element | Origin and treatment |
| --- | --- |
| `geo/raw/Perth.osm.pbf`, `geo/palms.json`, `landmarks/footprints.json`, `landmarks/exclude.json` | Filtered BBBike Perth extract and selected OpenStreetMap API features. © OpenStreetMap contributors, ODbL 1.0. The derived geographic database, including transformed outlines, is offered under the same licence. [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/) |
| `geo/raw/ms.geojsonl.gz` | Microsoft Australia tile 310320100. CDLA-Permissive-2.0. The agreement accompanies the data. |
| `geo/raw/dem.tif`, `geo/raw/dem2.tif` | Copernicus DEM GLO-30 tiles S32 E115 and S33 E115. See above and the [source links, notices and transformations](geo/README.md). |
| `data/geo.bin`, `data/ground.jpg` | Derived terrain, buildings, streets, transport infrastructure and land cover from the geographic inputs. The ground atlas is procedurally painted from map features. |
| `data/landmarks.bin` | Bespoke meshes using map outlines, published dimensions and architectural references documented in [landmark notes](landmarks/README.md). Tenant names and marks belong to their respective owners. |
| `data/life.bin`, `data/wakes.txt`, `data/tree*`, `data/geo_trees.npy` | Original procedural models and animations placed using mapped routes, reserves and terrain. See [placement and design sources](life/README.md). |
| `build/sunset.hdr`, `data/sky.rgba16` | Poly Haven 8K HDR panorama, rotated, remapped in elevation and normalized. [Original download](https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/8k/industrial_sunset_puresky_8k.hdr). SHA-256 of the source file is `bbc9ac6d2bc103ad7f4b3db6e7736717e0f9c6dc9af3300c2e4fdda9b7a247e8`. |
| `data/audio40.wav`, `data/audio.wav` | Original deterministic stereo synthesis of rotor, transmission, airflow, cabin and urban layers. No music or third-party audio samples. |
| `src/quay-map.json` and `portable/` scene assets | Derived map and geometry © OpenStreetMap contributors, ODbL 1.0. Microsoft building data, Copernicus elevation and Poly Haven sky retain the terms above. |
| `streets/*.gz`, `streets/*.jpg` | Derived from the sources in [The street layer](#the-street-layer) by the scripts in the same folder. |
| Narrated portrait edition | Synthetic `am_puck` voice from [Kokoro-82M](https://huggingface.co/hexgrad/Kokoro-82M) via [kokoro-onnx](https://github.com/thewh1teagle/kokoro-onnx). Weights downloaded separately. The Claude comparison is the creator’s experience. |
| GitHub invitation | An original end card with a QR code generated locally. The typography uses macOS system fonts. No fonts are distributed. |

The supplied reference photograph and the architectural photographs informed the visual comparison only. Government 3D meshes, Landgate aerial tiles and restricted LiDAR are absent from the scene. The raw geographic and baked asset digests are in [geo/SHA256SUMS](geo/SHA256SUMS) and [data/SHA256SUMS](data/SHA256SUMS).

The project compiles against Apple frameworks, SDL2 and libjpeg-turbo. Python dependencies and FFmpeg run externally. Their packages and source licences are maintained by their respective projects. The source package includes project-specific code and data, with installed dependencies supplied by the host.
