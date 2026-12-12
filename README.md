# MotoSpeed maps

Builds the road maps for the MotoSpeed gauge from OpenStreetMap data, once a day, with GitHub Actions.
The finished files are on the **latest** release:

- `<area>.map`: one map per area listed in `areas.conf`. The gauge keeps several on its microSD card and
  switches by itself as you ride from one area into the next (they overlap by about 10 miles).
- `areas.txt`: the list the gauge reads: area name, its edges, size, and the date of the data.

Change or add areas in `areas.conf` (name south west north east, in degrees), then run the "Build maps"
workflow from the Actions tab to rebuild now.

`osm2map.cpp` is the converter. To run it on a computer:

    g++ -O2 -std=c++17 -o osm2map osm2map.cpp -lz
    ./osm2map texas-latest.osm.pbf dfw.map 32.5 -97.7 33.2 -96.5

Map data (c) OpenStreetMap contributors, under the Open Database License 1.0.
