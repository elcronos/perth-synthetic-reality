<h1 align="center">Perth · Synthetic Reality</h1>
<p align="center">Fly over the Swan River, drive the streets of Perth, open the door and walk. A 3D city built from open data.</p>
<p align="center">
  <strong><a href="https://elcronos.github.io/perth-synthetic-reality/">Explore in your browser</a></strong> &nbsp; · &nbsp;
  <a href="https://elcronos.github.io/perth-synthetic-reality/films/">Watch the films</a> &nbsp; · &nbsp;
  <a href="#macos">Build on macOS</a> &nbsp; · &nbsp;
  <a href="#windows-and-web">Windows and web</a>
</p>

| [Fly over Perth](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-reveal-4k.mp4) | [Drive through Perth](https://elcronos.github.io/perth-synthetic-reality/films/riverside-drive/) |
| --- | --- |
| [![The Perth skyline beyond the arches of Elizabeth Quay Bridge](docs/images/swan.jpg)](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-reveal-4k.mp4) | [![Passing a blue crossover on Riverside Drive at sunset](docs/images/riverside-drive.jpg)](https://elcronos.github.io/perth-synthetic-reality/films/riverside-drive/) |
| Pause the flight, detach the camera and orbit a frozen moment at Elizabeth Quay. | Drive the mapped streets or follow a guided 4.85 km route from Plain Street to Mounts Bay Road. |

*Native Metal renders. The right-hand still is from Riverside Drive at 0:14. Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright) · [Data and film credits](CREDITS.md)*

## Films

| Film | Duration | Playback |
| --- | ---: | --- |
| **[Riverside Drive](https://elcronos.github.io/perth-synthetic-reality/films/riverside-drive/)** · Overtake a blue crossover at sunset and watch it recede in the rear-view mirror | 0:40 | [Stream 4K](https://elcronos.github.io/perth-synthetic-reality/films/riverside-drive.mp4) |
| **[Barrack Street](https://elcronos.github.io/perth-synthetic-reality/films/barrack-street/)** · Watch the car stop at the lights and turn past the Ritz-Carlton | 0:24 | [1080p MP4](https://elcronos.github.io/perth-synthetic-reality/films/barrack-street.mp4) |
| **[Foreshore Cruise](https://elcronos.github.io/perth-synthetic-reality/films/foreshore-cruise/)** · Seven chapters from Plain Street to the Old Swan Brewery and beyond | 6:20 | [720p MP4](https://elcronos.github.io/perth-synthetic-reality/films/foreshore-cruise.mp4) |
| **The Reveal** · Aerial flight, time freeze and free camera | 1:00 | [4K download](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-reveal-4k.mp4) |

Download **Riverside Drive** as the [4K master (626 MB)](https://github.com/elcronos/perth-synthetic-reality/releases/download/riverside-drive-4k/perth-riverside-drive-4k.mp4) or the [1080p copy (70 MB)](https://github.com/elcronos/perth-synthetic-reality/releases/download/riverside-drive-4k/perth-riverside-drive-1080p.mp4). [Checksums and credits](https://github.com/elcronos/perth-synthetic-reality/releases/tag/riverside-drive-4k)

**Foreshore Cruise** was recorded before timed traffic lights were added. The current simulation completes the route in about **6:29**, including a wait on Riverside Drive.

[Render Riverside Drive in 4K](docs/RENDER.md#drive-into-perth-at-sunset) · [Record the full cruise](docs/RENDER.md#foreshore-cruise)

## Run it yourself

### macOS

The native C++20 and Metal project builds one application with a flight viewer, a driving simulator and an offline renderer. Use an Apple silicon Mac with Metal ray tracing support, [Command Line Tools](https://developer.apple.com/documentation/xcode/installing-the-command-line-tools), [Homebrew](https://brew.sh/) and at least 2 GB of free space.

```sh
git clone https://github.com/elcronos/perth-synthetic-reality.git
cd perth-synthetic-reality
brew install sdl2-compat jpeg-turbo
./Perth.command
```

The first launch builds the app and verifies the [329 MiB scene](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-scene.zip). Double-click **Perth.command** next time and choose **Aerial** or **Street**. The two Finder shortcuts open those modes directly.

| Mode | Launch from Terminal | Try this first |
| --- | --- | --- |
| Aerial | `./build/perth aerial` | A guided flight starts by itself. Press **WASD** to take over, **V** to resume it and **Return** to land in the street below. |
| Street | `./build/perth drive` | Drive with **WASD**. Press **E** to stop and step out, walk, and press **E** beside the car or at an open bus door to get in. **T** takes off from anywhere. |
| Film | `./build/perth flight` | The original 40-second flight with its timeline. Pause with **Space** at 0:18, press **F** to detach and **N** for night. |

Both live modes start at the current time in Perth. **N** steps through now, noon, golden hour and night, and **[** and **]** move the clock by 15 minutes. **H** shows every key.

[Build a standalone Perth.app](docs/RENDER.md#build-and-check-the-mac-app) · [Driving controls](docs/RENDER.md#drive-the-city) · [Camera controls](#flight-controls) · [Tests](docs/RENDER.md#verification)

### Windows and web

**[Open the WebGL viewer](https://elcronos.github.io/perth-synthetic-reality/)** in Chrome or Edge with hardware acceleration enabled. Choose one of five aerial viewpoints, press **C** to drive, **M** to browse the map and **Esc** to return to orbit.

To build the offline browser version on Windows, install Python 3.10 or later, [extract the source ZIP](https://github.com/elcronos/perth-synthetic-reality/archive/refs/heads/main.zip) and run these commands in PowerShell from the project root.

```powershell
py -3 portable\bundle.py
Start-Process .\build\release\perth-demo.html
```

The [browser version](portable/README.md) includes orbit views, a chase camera and traffic. The native flight timeline, cockpit, cruise and high-resolution movie renderer require macOS. Browser testing used Chrome on macOS. Windows hardware remains untested.

### Flight controls

<details>
<summary>Keyboard shortcuts and a first still render</summary>

| Control | Action |
| --- | --- |
| Space · ← / → | Play or pause · step one frame |
| 1 / 2 / 3 / 4 / 5 | Flight, Elizabeth Quay, Kings Park, rooftops, Civic Heart |
| F · drag · scroll | Detach or rejoin · look around · change lens |
| W A S D · E / Q · Shift | Move · rise or descend · travel faster |
| N · [ / ] | Toggle night · adjust lighting gradually |
| R · Home · Esc | Resume on the path · restart · quit |

After closing the viewer, render frame 432 (18 seconds at 24 fps) with four samples. Look for `build/first/0432.jpg`.

```sh
./build/perth 1280 720 4 432 432 build/first 1 --still
```

If an extracted ZIP lost its executable permissions, run `chmod +x ./*.sh ./*.command scripts/*.sh` in the project folder. The [rendering guide](docs/RENDER.md) covers the full 4K sequence, audio and export.

</details>

## At street level

[agileandy’s browser driving contribution](https://github.com/elcronos/perth-synthetic-reality/pull/1) brought the road network, vehicle physics, map and traffic to the project. The native simulator shares those roads and adds a right-hand-drive cabin, live mirrors, 3D instruments, stereo sound and reflections. The sedan, crossover and wagon share a palette of 12 finishes.

The [street layer](streets/README.md) covers 6.2 by 5.1 km of the CBD, Northbridge, West Perth, Kings Park and South Perth.

- **Streets and buildings.** Kerbs, medians, footpaths, crossings and parking bays follow the map and the City's surveys. 14,064 buildings have windows with depth, shopfronts and roofs. The Town Hall, both cathedrals, His Majesty's Theatre, the State Buildings, the Barracks Arch, the museum, Parliament House, the WACA Ground and others were shaped by hand from [photographs](references/street-photos.json). Bridges, ramps and stairs meet the streets around them.
- **Physics.** Every wheel has its own suspension and tyre. The car leans, slides, dents, sheds glass and knocks down light poles, and other vehicles have mass too. Seen from outside, the driver opens the door, climbs out and shuts it again.
- **Buses.** Transperth services follow their real routes at the published times for the day and hour. The front of each bus shows its number and destination. It pulls in to the kerb, people queue and step on one after another, and others get off by the middle door. Wait at a stop, board through the front door and take a seat by the window.
- **Traffic and people.** 171 signalised junctions control cars, buses and pedestrians, and drivers stop for anybody who is still on the road. Volumes start from Main Roads traffic counts. Forty different people walk, wait and talk. From close by you can see the folds and seams of their clothes, and they blink and look around. Everybody looks a few seconds ahead and steps aside before they would meet. Walk into somebody and they stagger; run into them and they fall.
- **Northbridge Tunnel.** Graham Farmer Freeway dips under Northbridge in two bores of 1.6 km. Lamps, signs, exits and portals follow [dashcam video and photographs](references/ATTRIBUTION.md#northbridge-tunnel).
- **London Court.** The arcade of 1937 has both of its clock fronts, its passages and the lane of half-timbered houses, after [photographs and walking videos](references/ATTRIBUTION.md#london-court). Look into the shop windows, or set your watch: the clocks there and on the Town Hall show the time in the simulation.
- **Places without cars.** Hay Street Mall, Murray Street Mall, Forrest Place and London Court belong to people on foot. A car stops before them, so park and walk.
- **Kings Park.** The escarpment follows its mapped edge, with Fraser Avenue, the State War Memorial and its view over the river to the city. Climb the 101 steps of the DNA Tower or walk the Broadwalk.
- **Daylight.** The sun and sky follow the clock, balanced to white as in a camera. Lawns, leaves, brick and asphalt were matched to photographs taken under a blue sky.
- **Trees.** City of Perth survey positions and species, with lemon-scented gums along Fraser Avenue. Leaves shade each other and throw flecks of light on the ground.

| | |
| --- | --- |
| ![The city and the river from the lookout in Kings Park](docs/images/street/kings-park.jpg) | ![Shoppers in Hay Street Mall below the clock of London Court](docs/images/street/hay-street-mall.jpg) |
| ![People in the lane of London Court, with its hanging signs and lit shop windows](docs/images/street/london-court.jpg) | ![The 930 at its stop on St Georges Terrace](docs/images/street/bus.jpg) |
| ![Fraser Avenue and its lemon-scented gums from the driver's seat](docs/images/street/fraser-avenue.jpg) | ![A red car against a light pole that it has knocked over](docs/images/street/crash.jpg) |
| ![The westbound entrance of the Northbridge Tunnel from the driver's seat](docs/images/street/northbridge-tunnel.jpg) | ![People in a street of the city at lunchtime](docs/images/street/people.jpg) |
| ![Traffic on the Kwinana Freeway beside South Perth](docs/images/street/narrows.jpg) | ![The State War Memorial above the river](docs/images/street/war-memorial.jpg) |

<sub>Rendered off-screen from the app's own scene and shaders by a software stand-in for the GPU, not captured on a Mac.</sub>

The [data guide](streets/README.md#what-is-measured-and-what-is-estimated) says which parts are measured and which are estimates. The foreshore route keeps its hand-made models. The [visual review](docs/FORESHORE_REVIEW.md) compares those with route footage and photographs.

## The experiment

I wanted to explore the 3D capabilities of **GPT-6.3 Astra Ultra**. Perth gave me a way to judge the result. The bend of the Swan River, the spacing of the towers and the shape of the bridge at Elizabeth Quay all have to make sense from more than one angle.

Here’s how I opened [the original prompt](docs/ORIGINAL-PROMPT.md).

> Create a breathtaking, 40-second photorealistic cinematic flight over Perth, Western Australia, rendered entirely using a custom GPU-accelerated rendering engine that you develop in C++ or Rust.

The most revealing instruction came later in the same prompt.

> Separate the camera trajectory from the world simulation so that the footage can be paused at any frame, the camera repositioned and the same moment rendered from an entirely different perspective.

You can see that test in the [60-second film](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-reveal-4k.mp4). The first 40 seconds follow one continuous flight from South Perth across the river and up through the CBD towards Kings Park. Then the film returns to **00:18**. Watch the clock in the lower left as the camera circles the quay and the lights come on.

| 00:42 · Flight paused | 00:53 · Camera detached |
| --- | --- |
| ![The waterfront at sunset, paused at simulation time 18 seconds](docs/images/quay-sunset.jpg) | ![A higher view looking west past the lit towers, still at simulation time 18 seconds](docs/images/quay-night.jpg) |

**What came from the prompt?** I specified the route, asked for real geographic data and left the graphics backend open. Astra used Python to turn map features into geometry and built the film renderer in C++ and Metal. In later passes I supplied reference photos for Civic Heart, asked for a visual explanation of the map pipeline and requested a browser version anyone could open.

[Read the full brief verbatim](docs/ORIGINAL-PROMPT.md) · [Reproduce this checkout](PROMPT.md#run-this-project) · [Start from an empty folder](PROMPT.md#start-with-an-empty-folder)

## How the city is made

![Four stages of the Perth map showing streets, building outlines, a tilted terrain surface and extruded buildings](docs/images/map-stages.jpg)

*The diagram follows 1,034 road features and 899 simplified building outlines around Elizabeth Quay. Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). Some heights are estimates.*

1. **Trace the city.** [The map extractor](geo/extract.py) reads OpenStreetMap roads, riverbanks, parks, piers and building outlines. It converts latitude and longitude to a local grid in metres so that streets, bridges and buildings line up.
2. **Shape the ground.** [The elevation pipeline](geo/elevation.py) filters trees and rooftops from the Copernicus GLO-30 surface model and aligns the shore with the water. The source resolution is about 30 metres.
3. **Raise the buildings.** [Footprint matching](geo/supplement.py) fills gaps with Microsoft building data. [The mesh builder](geo/city.py) uses mapped heights or floor counts first, then matched predictions and local estimates. The regional mesh contains **110,173 buildings and building parts**.
4. **Add the details that identify Perth.** [Landmark models](landmarks/build.py) replace generic extrusions at sites such as the Bell Tower, the quay bridge and Civic Heart. [The scene generators](life/README.md) add trees, road traffic, ferries and wakes.
5. **Light the scene.** [Metal shaders](src/perth.metal) draw the visible surfaces and trace rays into the static scene for reflections in glass and water. The aerial renderer combines 16 exposures for each film frame to smooth edges and motion.
6. **Move the camera independently.** [The camera code](src/camera.hpp) interpolates position, orientation and lens settings along the flight path. Holding the world clock at 18 seconds lets the camera move while every boat stays put.

[Download the narrated 4:5 walkthrough](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-openstreetmap-4x5.mp4) to see the map become a city at **00:18**. [Narration](docs/narration.txt) · [Subtitles](docs/narration.srt) · [Ambient version](https://github.com/elcronos/perth-synthetic-reality/releases/download/v1.0.0/perth-ambient-4x5.mp4)

## A closer look at Civic Heart

A building outline tells you where a tower stands. It leaves out the curve of the glass, the slope of the crown and the way the balconies meet the podium. I supplied four reference angles for this revision. The images below are renders of the [procedural model](landmarks/README.md). The reference photographs remain outside the repository.

| Mill Point and Mends towers | Glazed crown against the CBD |
| --- | --- |
| ![Both towers and the shared podium at dusk](docs/images/civic/0000.jpg) | ![Sloped fins, crown glazing, service screens and horizontal bands](docs/images/civic/0001.jpg) |
| ![South-facing view of the pool deck and lower tower](docs/images/civic/0002.jpg) | ![Looking up at the curved corner and illuminated facade](docs/images/civic/0003.jpg) |

Select **Civic Heart** in the [live viewer](https://elcronos.github.io/perth-synthetic-reality/) or press **5** in the Mac app. To render these four views on Mac, run the following after the native setup.

```sh
./build/perth 3072 2304 24 0 3 film/civic-heart 1 --civic
```

## Results and limits

The original **40-second flight** consists of **960 frames at 3840 × 2160 and 24 fps**. The [render log](docs/evidence/flight-render.log) records **9 minutes 29 seconds** for those frames on an M1 Max MacBook Pro with 64 GB of unified memory.

The [production report](REPORT.md) records the original timeline, repeatability checks and GPU measurements.

Photorealism was the goal. The river crossing holds up best. Estimated façades are easier to spot up close, signs and shop interiors are simpler than real ones, and people look like figures in a good game. The model combines several stages of Perth’s development, and some heights are inferred. The original prompt’s test with a Perth resident is still open.

## Reproduce or contribute

| I want to… | Start here |
| --- | --- |
| Repeat the experiment | [Original prompt](docs/ORIGINAL-PROMPT.md) · [Two edited prompts for reruns](PROMPT.md) |
| Rebuild Perth from source data | [Geography guide](geo/README.md) · [Rebuild commands](docs/RENDER.md#rebuild-the-geography) · [Inputs and checksums](https://github.com/elcronos/perth-synthetic-reality/releases/tag/v1.0.0) |
| Render the film or change the flight path | [4K production guide](docs/RENDER.md) · [Camera keyframes](src/camera.hpp) |
| Adapt the scene to another renderer | [Buffer layout and units](FORMAT.md) · [WebGL implementation](portable/README.md) |

For a visual change, include a camera position, the commands you ran and a before-and-after view. Keep large generated files out of Git and document the source and reuse terms of any new data.

## Licence and attribution

The original code and documentation use the [MIT licence](LICENSE). Retain the copyright and permission notice. The films, geographic data and third-party assets have separate terms. See [CREDITS.md](CREDITS.md) for the full notices.

Bus times are from [Transperth](https://www.transperth.wa.gov.au), where they are available free of charge. This project is independent of Transperth and the Public Transport Authority.

Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright). The adapted geographic database is available under [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/). Additional buildings come from [Microsoft](geo/CDLA-Permissive-2.0.txt) and the sky from [Poly Haven](https://polyhaven.com/a/industrial_sunset_puresky).

Terrain produced using Copernicus WorldDEM-30 © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.
