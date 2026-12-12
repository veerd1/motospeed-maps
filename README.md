# MotoSpeed maps

Builds the road map for the MotoSpeed gauge from OpenStreetMap data, once a day, with GitHub Actions.
The finished files are on the **latest** release:

- `osm.map` is the map the gauge reads (`maps/osm.map` on its microSD card).
- `version.txt` says which day's data it was made from, the area, and the size.

Change the area in `.github/workflows/build-map.yml` (south, west, north, east in degrees), then run
the "Build map" workflow from the Actions tab to rebuild now.

`osm2map.cpp` is the converter. To run it on a computer:

    g++ -O2 -std=c++17 -o osm2map osm2map.cpp -lz
    ./osm2map texas-latest.osm.pbf osm.map 32.5 -97.7 33.2 -96.5

Map data (c) OpenStreetMap contributors, under the Open Database License 1.0.
