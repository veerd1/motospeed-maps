// osm2map: turns an OpenStreetMap extract (.osm.pbf, e.g. texas-latest.osm.pbf from Geofabrik) into
// the gauge's road map file, maps/osm.map, for the microSD card.
//
//   clang++ -O2 -std=c++17 -o tools/osm2map tools/osm2map.cpp -lz
//   tools/osm2map maps/texas-latest.osm.pbf maps/card/maps/osm.map
//
// Then copy the card/maps folder to the root of the gauge's microSD card.
//
// Only roads are kept (no buildings, paths or driveways), as lines with their class and name.
// Map data (c) OpenStreetMap contributors, ODbL 1.0: the gauge shows the credit on the map.
//
// File format (little-endian), read by src/app/mapfile.cpp:
//   "MSMAP2\0\0", u32 levels, u32 reserved, char date[16], then per level:
//     f64 lat0, f64 lon0 (south-west corner), f64 tileDeg, u32 rows, u32 cols, u64 indexOffset
//   Index per level: rows * cols entries of {u32 offset, u32 length} (length 0 = empty), row-major from
//   the south-west.
//   Tile: u16 nNames, names as {u8 len, bytes}, u32 nWays, ways as
//     {u8 class (+0x80 if the road has lane data), u16 nameIndex (0xFFFF none), u16 nPoints,
//      nPoints x {i16 x, i16 y}, and if class has 0x80: u8 nF, nF lane bytes, u8 nB, nB lane bytes}
//   Classes 0-5 are roads (see below); 6 = water area, 7 = park/forest area (both closed, filled; the
//   points are the outline, not repeated, and already cut to the tile); 8 = river or canal (a line).
//   Lane data (turn:lanes in OpenStreetMap): one byte per lane, left to right looking the way the road
//   goes (nF: travelling along the way's points, nB: against them; 0 lanes = unknown). Bits:
//   1 left (or sharp left), 2 slight left, 4 through, 8 slight right, 16 right (or sharp right),
//   32 reverse (U-turn), 64 merge, 128 "none" (unmarked).
//   x, y are in units of tileDeg / 8192 from the tile's south-west corner (east, north), so a way may
//   reach up to four tiles beyond its own.
//   Classes: 0 motorway, 1 trunk, 2 primary, 3 secondary, 4 tertiary, 5 residential / unclassified /
//   living street. Level 0 (detail) has all; level 1 (overview) classes 0-3 only.
#include <zlib.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

// ---------------------------------------------------------------- protobuf reading

struct Pb {
    const uint8_t *p, *e;
    Pb(const uint8_t *a, size_t n) : p(a), e(a + n) {}
    bool more() const { return p < e; }
    uint64_t varint() {
        uint64_t v = 0;
        int s = 0;
        while (p < e) {
            uint8_t b = *p++;
            v |= (uint64_t)(b & 0x7f) << s;
            if (!(b & 0x80)) break;
            s += 7;
        }
        return v;
    }
    int64_t svarint() {
        uint64_t v = varint();
        return (int64_t)(v >> 1) ^ -(int64_t)(v & 1);
    }
    // Next field: number and wire type. For length-delimited, sub gets the bytes.
    bool field(int &num, int &wt, Pb &sub, uint64_t &val) {
        if (p >= e) return false;
        uint64_t k = varint();
        num = (int)(k >> 3);
        wt = (int)(k & 7);
        if (wt == 0) val = varint();
        else if (wt == 2) {
            uint64_t n = varint();
            sub = Pb(p, (size_t)n);
            p += n;
        } else if (wt == 1) p += 8;
        else if (wt == 5) p += 4;
        else { p = e; return false; }
        return true;
    }
};

static bool readBlob(FILE *f, std::string &type, std::vector<uint8_t> &out) {
    uint8_t lb[4];
    if (fread(lb, 1, 4, f) != 4) return false;
    uint32_t hl = (lb[0] << 24) | (lb[1] << 16) | (lb[2] << 8) | lb[3];
    std::vector<uint8_t> hb(hl);
    if (fread(hb.data(), 1, hl, f) != hl) return false;
    Pb h(hb.data(), hl);
    int num, wt;
    Pb sub(nullptr, 0);
    uint64_t val = 0, dataSize = 0;
    type.clear();
    while (h.field(num, wt, sub, val)) {
        if (num == 1 && wt == 2) type.assign((const char *)sub.p, sub.e - sub.p);
        if (num == 3 && wt == 0) dataSize = val;
    }
    std::vector<uint8_t> blob(dataSize);
    if (fread(blob.data(), 1, dataSize, f) != dataSize) return false;
    Pb b(blob.data(), dataSize);
    uint64_t rawSize = 0;
    const uint8_t *z = nullptr, *raw = nullptr;
    size_t zn = 0, rn = 0;
    while (b.field(num, wt, sub, val)) {
        if (num == 1 && wt == 2) { raw = sub.p; rn = sub.e - sub.p; }
        if (num == 2 && wt == 0) rawSize = val;
        if (num == 3 && wt == 2) { z = sub.p; zn = sub.e - sub.p; }
    }
    if (raw) { out.assign(raw, raw + rn); return true; }
    if (!z) { out.clear(); return true; }
    out.resize(rawSize);
    uLongf dl = rawSize;
    if (uncompress(out.data(), &dl, z, zn) != Z_OK) { fprintf(stderr, "zlib error\n"); return false; }
    out.resize(dl);
    return true;
}

// ---------------------------------------------------------------- what we keep

struct Lanes {
    uint8_t n = 0;
    uint8_t b[8] = {0};
};
struct Way {
    uint8_t cls;
    uint32_t name;   // index into names, or UINT32_MAX
    std::vector<int64_t> refs;
    Lanes fwd, bwd;  // turn lanes along / against the way's points
};

// "left|through|through;right" -> one byte per lane. 0 lanes if it doesn't parse or has more than 8.
static Lanes parseLanes(const std::string &v) {
    Lanes L;
    size_t i = 0;
    while (i <= v.size()) {
        size_t e = v.find('|', i);
        if (e == std::string::npos) e = v.size();
        std::string lane = v.substr(i, e - i);
        uint8_t m = 0;
        size_t j = 0;
        while (j <= lane.size()) {
            size_t k = lane.find(';', j);
            if (k == std::string::npos) k = lane.size();
            std::string t = lane.substr(j, k - j);
            if (t == "left" || t == "sharp_left") m |= 1;
            else if (t == "slight_left") m |= 2;
            else if (t == "through") m |= 4;
            else if (t == "slight_right") m |= 8;
            else if (t == "right" || t == "sharp_right") m |= 16;
            else if (t == "reverse") m |= 32;
            else if (t == "merge_to_left" || t == "merge_to_right") m |= 64;
            else m |= 128;   // none, or anything else
            j = k + 1;
        }
        if (L.n >= 8) return Lanes();
        L.b[L.n++] = m;
        i = e + 1;
    }
    return L;
}
static std::vector<Way> ways;
// Lane tags seen on roads (printed at the end; the gauge's map doesn't keep them).
static size_t statBuild = 0, statBuildPts = 0, statWater = 0, statWaterway = 0, statPark = 0, statRail = 0, statMaxspeed = 0, statWays = 0;
static size_t statRoads = 0, statLanes = 0, statTurnLanes = 0, statMotorwayRoads = 0, statMotorwayTurnLanes = 0;
static std::vector<std::string> names;
static std::unordered_map<std::string, uint32_t> nameIds;

static int roadClass(const std::string &hw) {
    static const std::map<std::string, int> m = {
        {"motorway", 0}, {"motorway_link", 0}, {"trunk", 1}, {"trunk_link", 1}, {"primary", 2},
        {"primary_link", 2}, {"secondary", 3}, {"secondary_link", 3}, {"tertiary", 4}, {"tertiary_link", 4},
        {"residential", 5}, {"unclassified", 5}, {"living_street", 5},
    };
    auto it = m.find(hw);
    return it == m.end() ? -1 : it->second;
}

static void readStrings(Pb blk, std::vector<std::string> &st) {
    int num, wt;
    Pb sub(nullptr, 0);
    uint64_t val;
    st.clear();
    while (blk.field(num, wt, sub, val))
        if (num == 1 && wt == 2) {
            Pb t = sub;
            int n2, w2;
            Pb s2(nullptr, 0);
            uint64_t v2;
            while (t.field(n2, w2, s2, v2))
                if (n2 == 1 && w2 == 2) st.emplace_back((const char *)s2.p, s2.e - s2.p);
        }
}

// Pass 0: big lakes and parks are "relations" (an outline made of several ways). Find the water ones
// and note their outer ways, so pass 1 can keep those ways' points and we can join them into rings.
struct Rel { uint8_t cls; std::vector<int64_t> outers; };
static std::vector<Rel> rels;
static std::unordered_map<int64_t, int> wantWay;                       // outer way id -> 1
static std::unordered_map<int64_t, std::vector<int64_t>> memberRefs;   // its node ids (filled in pass 1)

static void relationsFromBlock(const std::vector<uint8_t> &data) {
    Pb blk(data.data(), data.size());
    std::vector<std::string> st;
    readStrings(blk, st);
    int num, wt;
    Pb sub(nullptr, 0);
    uint64_t val;
    while (blk.field(num, wt, sub, val)) {
        if (num != 2 || wt != 2) continue;
        Pb grp = sub;
        int gn, gw;
        Pb gs(nullptr, 0);
        uint64_t gv;
        while (grp.field(gn, gw, gs, gv)) {
            if (gn != 4 || gw != 2) continue;
            Pb r = gs;
            std::vector<uint32_t> keys, vals, roles, types;
            std::vector<int64_t> mem;
            int rn, rw;
            Pb rsb(nullptr, 0);
            uint64_t rv;
            while (r.field(rn, rw, rsb, rv)) {
                if (rw != 2) continue;
                Pb q = rsb;
                if (rn == 2) while (q.more()) keys.push_back((uint32_t)q.varint());
                else if (rn == 3) while (q.more()) vals.push_back((uint32_t)q.varint());
                else if (rn == 8) while (q.more()) roles.push_back((uint32_t)q.varint());
                else if (rn == 9) { int64_t id = 0; while (q.more()) { id += q.svarint(); mem.push_back(id); } }
                else if (rn == 10) while (q.more()) types.push_back((uint32_t)q.varint());
            }
            bool multi = false;
            std::string nat, lu, leis;
            for (size_t i = 0; i < keys.size() && i < vals.size(); i++) {
                const std::string &k = st[keys[i]];
                if (k == "type") multi = st[vals[i]] == "multipolygon";
                else if (k == "natural") nat = st[vals[i]];
                else if (k == "landuse") lu = st[vals[i]];
                else if (k == "leisure") leis = st[vals[i]];
            }
            if (!multi) continue;
            int cls = -1;
            if (nat == "water" || lu == "reservoir" || lu == "basin") cls = 6;
            else if (leis == "park" || leis == "golf_course" || leis == "nature_reserve" || nat == "wood" || lu == "forest") cls = 7;
            if (cls < 0) continue;
            Rel rel;
            rel.cls = (uint8_t)cls;
            for (size_t i = 0; i < mem.size() && i < roles.size() && i < types.size(); i++)
                if (types[i] == 1 && st[roles[i]] == "outer") { rel.outers.push_back(mem[i]); wantWay[mem[i]] = 1; }
            if (!rel.outers.empty()) rels.push_back(std::move(rel));
        }
    }
}

// Joins a relation's outer ways end to end into closed rings; each ring becomes a filled area.
static size_t statRings = 0, statRelUnclosed = 0;
static void assembleRings(const Rel &r, std::vector<Way> &out) {
    std::vector<const std::vector<int64_t> *> parts;
    for (int64_t id : r.outers) {
        auto it = memberRefs.find(id);
        if (it != memberRefs.end() && it->second.size() >= 2) parts.push_back(&it->second);
    }
    std::vector<char> used(parts.size(), 0);
    std::unordered_multimap<int64_t, int> ends;
    for (size_t i = 0; i < parts.size(); i++) { ends.emplace(parts[i]->front(), (int)i); ends.emplace(parts[i]->back(), (int)i); }
    for (size_t i = 0; i < parts.size(); i++) {
        if (used[i]) continue;
        used[i] = 1;
        std::vector<int64_t> ring = *parts[i];
        while (ring.front() != ring.back()) {
            int64_t e = ring.back();
            int found = -1;
            auto range = ends.equal_range(e);
            for (auto it = range.first; it != range.second; ++it)
                if (!used[it->second]) { found = it->second; break; }
            if (found < 0) break;
            used[found] = 1;
            const std::vector<int64_t> &nx = *parts[found];
            if (nx.front() == e) ring.insert(ring.end(), nx.begin() + 1, nx.end());
            else ring.insert(ring.end(), nx.rbegin() + 1, nx.rend());
        }
        if (ring.size() >= 4 && ring.front() == ring.back()) {
            Way w;
            w.cls = r.cls;
            w.name = UINT32_MAX;
            w.refs = std::move(ring);
            out.push_back(std::move(w));
            statRings++;
        } else {
            statRelUnclosed++;
        }
    }
}

// Pass 1: road ways.
static void waysFromBlock(const std::vector<uint8_t> &data) {
    Pb blk(data.data(), data.size());
    std::vector<std::string> st;
    readStrings(blk, st);
    int num, wt;
    Pb sub(nullptr, 0);
    uint64_t val;
    while (blk.field(num, wt, sub, val)) {
        if (num != 2 || wt != 2) continue;
        Pb grp = sub;
        int gn, gw;
        Pb gs(nullptr, 0);
        uint64_t gv;
        while (grp.field(gn, gw, gs, gv)) {
            if (gn != 3 || gw != 2) continue;
            Pb w = gs;
            std::vector<uint32_t> keys, vals;
            std::vector<int64_t> refs;
            int wn, ww;
            Pb wsb(nullptr, 0);
            uint64_t wv;
            int64_t wid = 0;
            while (w.field(wn, ww, wsb, wv)) {
                if (wn == 1 && ww == 0) wid = (int64_t)wv;
                if (wn == 2 && ww == 2) { Pb q = wsb; while (q.more()) keys.push_back((uint32_t)q.varint()); }
                if (wn == 3 && ww == 2) { Pb q = wsb; while (q.more()) vals.push_back((uint32_t)q.varint()); }
                if (wn == 8 && ww == 2) {
                    Pb q = wsb;
                    int64_t id = 0;
                    while (q.more()) { id += q.svarint(); refs.push_back(id); }
                }
            }
            if (!wantWay.empty() && wantWay.count(wid)) memberRefs[wid] = refs;
            int cls = -1;
            bool hasLanes = false, hasTurnLanes = false, isBuilding = false, isWater = false, isWaterway = false, isPark = false, isRail = false, hasMax = false;
            std::string name, ref, hw, tl, tf, tb, ow, nat, wway, leis, lu;
            for (size_t i = 0; i < keys.size() && i < vals.size(); i++) {
                const std::string &k = st[keys[i]];
                if (k == "highway") { cls = roadClass(st[vals[i]]); hw = st[vals[i]]; }
                else if (k == "name") name = st[vals[i]];
                else if (k == "ref") ref = st[vals[i]];
                else if (k == "area" && st[vals[i]] == "yes") cls = -2;
                else if (k == "lanes") hasLanes = true;
                else if (k == "turn:lanes") { hasTurnLanes = true; tl = st[vals[i]]; }
                else if (k == "turn:lanes:forward") { hasTurnLanes = true; tf = st[vals[i]]; }
                else if (k == "turn:lanes:backward") { hasTurnLanes = true; tb = st[vals[i]]; }
                else if (k == "oneway") ow = st[vals[i]];
                else if (k == "building") isBuilding = true;
                else if (k == "natural") nat = st[vals[i]];
                else if (k == "waterway") wway = st[vals[i]];
                else if (k == "leisure") leis = st[vals[i]];
                else if (k == "landuse") lu = st[vals[i]];
                else if (k == "railway" && st[vals[i]] == "rail") isRail = true;
                else if (k == "maxspeed") hasMax = true;
            }
            statWays++;
            if (isBuilding) { statBuild++; statBuildPts += refs.size(); }
            if (isRail) statRail++;
            if (cls >= 0 && hasMax) statMaxspeed++;
            if (cls < 0) {   // not a road: a lake, a park or forest, or a river?
                bool closed = refs.size() >= 4 && refs.front() == refs.back();
                if (closed && (nat == "water" || lu == "reservoir" || lu == "basin")) cls = 6;
                else if (closed && (leis == "park" || leis == "golf_course" || leis == "nature_reserve" || nat == "wood" || lu == "forest")) cls = 7;
                else if (wway == "river" || wway == "canal") cls = 8;
                if (cls == 6) statWater++;
                if (cls == 7) statPark++;
                if (cls == 8) statWaterway++;
            }
            if (cls < 0 || refs.size() < 2) continue;
            if (cls <= 5) {
                statRoads++;
                if (hasLanes) statLanes++;
                if (hasTurnLanes) statTurnLanes++;
                if (cls <= 1) { statMotorwayRoads++; if (hasTurnLanes) statMotorwayTurnLanes++; }
            } else {
                name.clear();   // water and parks carry no names (keeps the name table small)
            }
            if (name.empty()) name = ref;
            if (name.size() > 47) name.resize(47);
            Way way;
            way.cls = (uint8_t)cls;
            way.name = UINT32_MAX;
            {   // lanes: turn:lanes means the direction of travel on a one-way road
                bool oneway = ow == "yes" || ow == "1" || ow == "true" || (ow.empty() && (hw == "motorway" || hw == "motorway_link"));
                bool reversed = ow == "-1";
                std::string f = !tf.empty() ? tf : (oneway && !reversed ? tl : "");
                std::string b = !tb.empty() ? tb : (reversed ? tl : "");
                if (!f.empty()) way.fwd = parseLanes(f);
                if (!b.empty()) way.bwd = parseLanes(b);
            }
            if (!name.empty()) {
                auto it = nameIds.find(name);
                if (it == nameIds.end()) {
                    it = nameIds.emplace(name, (uint32_t)names.size()).first;
                    names.push_back(name);
                }
                way.name = it->second;
            }
            way.refs = std::move(refs);
            ways.push_back(std::move(way));
        }
    }
}

// Pass 2: positions of the nodes the roads use.
static std::vector<int64_t> needIds;                 // sorted
static std::vector<int32_t> needLat, needLon;        // 1e-7 degrees
static std::vector<uint8_t> haveNode;

// Optional area box (1e-7 degrees): nodes outside it are dropped, so roads are cut at its edge.
static bool useBox = false;
static int64_t boxLat0, boxLat1, boxLon0, boxLon1;

static void storeNode(int64_t id, int64_t lat, int64_t lon) {
    if (useBox && (lat < boxLat0 || lat > boxLat1 || lon < boxLon0 || lon > boxLon1)) return;
    auto it = std::lower_bound(needIds.begin(), needIds.end(), id);
    if (it == needIds.end() || *it != id) return;
    size_t i = it - needIds.begin();
    needLat[i] = (int32_t)lat;
    needLon[i] = (int32_t)lon;
    haveNode[i] = 1;
}

static void nodesFromBlock(const std::vector<uint8_t> &data) {
    Pb blk(data.data(), data.size());
    int64_t gran = 100, latOff = 0, lonOff = 0;
    int num, wt;
    Pb sub(nullptr, 0);
    uint64_t val;
    {
        Pb b2 = blk;
        while (b2.field(num, wt, sub, val)) {
            if (num == 17 && wt == 0) gran = (int64_t)val;
            if (num == 19 && wt == 0) latOff = (int64_t)val;
            if (num == 20 && wt == 0) lonOff = (int64_t)val;
        }
    }
    // Results in 1e-7 degrees: (offset + gran * value) is in nanodegrees.
    auto toE7 = [&](int64_t v, int64_t off) { return (off + gran * v) / 100; };
    while (blk.field(num, wt, sub, val)) {
        if (num != 2 || wt != 2) continue;
        Pb grp = sub;
        int gn, gw;
        Pb gs(nullptr, 0);
        uint64_t gv;
        while (grp.field(gn, gw, gs, gv)) {
            if (gn == 2 && gw == 2) {   // dense nodes
                Pb d = gs;
                std::vector<int64_t> ids, lats, lons;
                int dn, dw;
                Pb ds(nullptr, 0);
                uint64_t dv;
                while (d.field(dn, dw, ds, dv)) {
                    if (dw != 2) continue;
                    std::vector<int64_t> *dst = dn == 1 ? &ids : dn == 8 ? &lats : dn == 9 ? &lons : nullptr;
                    if (!dst) continue;
                    Pb q = ds;
                    int64_t acc = 0;
                    while (q.more()) { acc += q.svarint(); dst->push_back(acc); }
                }
                for (size_t i = 0; i < ids.size() && i < lats.size() && i < lons.size(); i++)
                    storeNode(ids[i], toE7(lats[i], latOff), toE7(lons[i], lonOff));
            } else if (gn == 1 && gw == 2) {   // plain nodes (rare)
                Pb nd = gs;
                int64_t id = 0, la = 0, lo = 0;
                int nn, nw;
                Pb ns(nullptr, 0);
                uint64_t nv;
                while (nd.field(nn, nw, ns, nv)) {
                    if (nn == 1 && nw == 0) id = (int64_t)(nv >> 1) ^ -(int64_t)(nv & 1);
                    if (nn == 8 && nw == 0) la = (int64_t)(nv >> 1) ^ -(int64_t)(nv & 1);
                    if (nn == 9 && nw == 0) lo = (int64_t)(nv >> 1) ^ -(int64_t)(nv & 1);
                }
                storeNode(id, toE7(la, latOff), toE7(lo, lonOff));
            }
        }
    }
}

static bool readAll(const char *path, int mode) {   // 0 relations, 1 ways, 2 node positions
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return false; }
    std::string type;
    std::vector<uint8_t> data;
    long blocks = 0;
    while (readBlob(f, type, data)) {
        if (type != "OSMData") continue;
        if (mode == 0) relationsFromBlock(data);
        else if (mode == 1) waysFromBlock(data);
        else nodesFromBlock(data);
        if (++blocks % 2000 == 0) { fprintf(stderr, "  %ld blocks\r", blocks); fflush(stderr); }
    }
    fclose(f);
    fprintf(stderr, "  %ld blocks\n", blocks);
    return true;
}

// ---------------------------------------------------------------- tiles

struct Pt { double lat, lon; };

// Douglas-Peucker in metres, keeping the ends.
static void simplify(const std::vector<Pt> &in, double tol, std::vector<Pt> &out) {
    out.clear();
    if (in.size() <= 2 || tol <= 0) { out = in; return; }
    double k = cos(in[0].lat * M_PI / 180) * 111320.0;
    std::vector<char> keep(in.size(), 0);
    keep.front() = keep.back() = 1;
    std::vector<std::pair<size_t, size_t>> st{{0, in.size() - 1}};
    while (!st.empty()) {
        auto [a, b] = st.back();
        st.pop_back();
        if (b <= a + 1) continue;
        double ax = in[a].lon * k, ay = in[a].lat * 111320.0, bx = in[b].lon * k, by = in[b].lat * 111320.0;
        double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy, worst = 0;
        size_t wi = a;
        for (size_t i = a + 1; i < b; i++) {
            double px = in[i].lon * k, py = in[i].lat * 111320.0;
            double u = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
            u = std::min(1.0, std::max(0.0, u));
            double d = hypot(ax + u * dx - px, ay + u * dy - py);
            if (d > worst) { worst = d; wi = i; }
        }
        if (worst > tol) { keep[wi] = 1; st.push_back({a, wi}); st.push_back({wi, b}); }
    }
    for (size_t i = 0; i < in.size(); i++)
        if (keep[i]) out.push_back(in[i]);
}

struct Chunk {
    uint8_t cls;
    uint32_t name;
    std::vector<Pt> pts;
    Lanes fwd, bwd;
};

struct Level {
    double lat0, lon0, tile;
    uint32_t rows, cols;
    int maxClass;
    double tol;
    double minWater, minPark;   // smallest area kept, square metres
    std::unordered_map<uint64_t, std::vector<uint32_t>> tiles;   // tile -> chunk indexes
    std::vector<Chunk> chunks;
};

// Cuts a closed outline to a rectangle (Sutherland-Hodgman).
static std::vector<Pt> clipRect(std::vector<Pt> in, double la0, double la1, double lo0, double lo1) {
    for (int edge = 0; edge < 4 && !in.empty(); edge++) {
        auto inside = [&](const Pt &p) {
            return edge == 0 ? p.lat >= la0 : edge == 1 ? p.lat <= la1 : edge == 2 ? p.lon >= lo0 : p.lon <= lo1;
        };
        auto cross = [&](const Pt &a, const Pt &b) {
            double t;
            Pt r;
            if (edge < 2) {
                double y = edge == 0 ? la0 : la1;
                t = (y - a.lat) / (b.lat - a.lat);
                r = {y, a.lon + (b.lon - a.lon) * t};
            } else {
                double x = edge == 2 ? lo0 : lo1;
                t = (x - a.lon) / (b.lon - a.lon);
                r = {a.lat + (b.lat - a.lat) * t, x};
            }
            return r;
        };
        std::vector<Pt> out;
        for (size_t i = 0; i < in.size(); i++) {
            const Pt &cur = in[i], &prev = in[(i + in.size() - 1) % in.size()];
            bool ci = inside(cur), pi = inside(prev);
            if (ci) {
                if (!pi) out.push_back(cross(prev, cur));
                out.push_back(cur);
            } else if (pi) out.push_back(cross(prev, cur));
        }
        in = std::move(out);
    }
    return in;
}

// A lake or a park: simplified, then cut to every tile it touches so each tile can fill its own piece.
static void addArea(Level &L, const Way &w, std::vector<Pt> ring) {
    if (ring.size() >= 2 && ring.front().lat == ring.back().lat && ring.front().lon == ring.back().lon) {}
    else ring.push_back(ring.front());
    double k = cos(ring[0].lat * M_PI / 180) * 111320.0, a = 0;
    for (size_t i = 0; i + 1 < ring.size(); i++)
        a += (ring[i].lon * k) * (ring[i + 1].lat * 111320.0) - (ring[i + 1].lon * k) * (ring[i].lat * 111320.0);
    a = fabs(a) / 2;
    if (a < (w.cls == 6 ? L.minWater : L.minPark)) return;
    std::vector<Pt> s;
    simplify(ring, L.tol * 1.5, s);
    if (s.size() < 4) return;
    s.pop_back();
    double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
    for (auto &p : s) { la0 = std::min(la0, p.lat); la1 = std::max(la1, p.lat); lo0 = std::min(lo0, p.lon); lo1 = std::max(lo1, p.lon); }
    int r0 = (int)floor((la0 - L.lat0) / L.tile), r1 = (int)floor((la1 - L.lat0) / L.tile);
    int c0 = (int)floor((lo0 - L.lon0) / L.tile), c1 = (int)floor((lo1 - L.lon0) / L.tile);
    double m = L.tile * 0.02;
    for (int r = std::max(0, r0); r <= std::min((int)L.rows - 1, r1); r++)
        for (int c = std::max(0, c0); c <= std::min((int)L.cols - 1, c1); c++) {
            double tl = L.lat0 + r * L.tile, tn = L.lon0 + c * L.tile;
            std::vector<Pt> cl = (r0 == r1 && c0 == c1) ? s : clipRect(s, tl - m, tl + L.tile + m, tn - m, tn + L.tile + m);
            if (cl.size() < 3) continue;
            uint32_t ci = (uint32_t)L.chunks.size();
            L.chunks.push_back(Chunk{w.cls, UINT32_MAX, std::move(cl), Lanes(), Lanes()});
            L.tiles[(uint64_t)r * L.cols + c].push_back(ci);
        }
}

static void addWay(Level &L, const Way &w, const std::vector<Pt> &pts) {
    if (w.cls == 6 || w.cls == 7) { addArea(L, w, pts); return; }
    if ((int)w.cls <= 5 && (int)w.cls > L.maxClass) return;
    std::vector<Pt> s;
    simplify(pts, L.tol, s);
    // Long straight pieces get extra points so no step is more than half a tile.
    std::vector<Pt> d;
    for (size_t i = 0; i < s.size(); i++) {
        if (i) {
            double dl = std::max(fabs(s[i].lat - s[i - 1].lat), fabs(s[i].lon - s[i - 1].lon));
            int n = (int)ceil(dl / (L.tile * 0.5));
            for (int j = 1; j < n; j++)
                d.push_back({s[i - 1].lat + (s[i].lat - s[i - 1].lat) * j / n, s[i - 1].lon + (s[i].lon - s[i - 1].lon) * j / n});
        }
        d.push_back(s[i]);
    }
    // Chunks no wider than two tiles and at most 250 points, overlapping by one point.
    size_t i = 0;
    while (i + 1 < d.size()) {
        Chunk c{w.cls, w.name, {d[i]}, w.fwd, w.bwd};
        double la0 = d[i].lat, la1 = la0, lo0 = d[i].lon, lo1 = lo0;
        size_t j = i + 1;
        for (; j < d.size(); j++) {
            double nla0 = std::min(la0, d[j].lat), nla1 = std::max(la1, d[j].lat);
            double nlo0 = std::min(lo0, d[j].lon), nlo1 = std::max(lo1, d[j].lon);
            if ((nla1 - nla0 > 2 * L.tile || nlo1 - nlo0 > 2 * L.tile || c.pts.size() >= 250) && c.pts.size() >= 2) break;
            la0 = nla0; la1 = nla1; lo0 = nlo0; lo1 = nlo1;
            c.pts.push_back(d[j]);
        }
        uint32_t ci = (uint32_t)L.chunks.size();
        int r0 = (int)floor((la0 - L.lat0) / L.tile), r1 = (int)floor((la1 - L.lat0) / L.tile);
        int c0 = (int)floor((lo0 - L.lon0) / L.tile), c1 = (int)floor((lo1 - L.lon0) / L.tile);
        for (int r = std::max(0, r0); r <= std::min((int)L.rows - 1, r1); r++)
            for (int cc = std::max(0, c0); cc <= std::min((int)L.cols - 1, c1); cc++)
                L.tiles[(uint64_t)r * L.cols + cc].push_back(ci);
        L.chunks.push_back(std::move(c));
        i = j - 1;
    }
}

static void put16(std::vector<uint8_t> &b, uint16_t v) { b.push_back(v & 255); b.push_back(v >> 8); }
static void put32(std::vector<uint8_t> &b, uint32_t v) { for (int i = 0; i < 4; i++) b.push_back((v >> (8 * i)) & 255); }

static std::vector<uint8_t> tileBytes(const Level &L, uint32_t r, uint32_t c, const std::vector<uint32_t> &ids) {
    std::vector<uint8_t> b;
    std::vector<uint32_t> nm;
    std::unordered_map<uint32_t, uint16_t> local;
    for (uint32_t ci : ids) {
        uint32_t n = L.chunks[ci].name;
        if (n != UINT32_MAX && !local.count(n) && nm.size() < 0xFFFE) { local[n] = (uint16_t)nm.size(); nm.push_back(n); }
    }
    put16(b, (uint16_t)nm.size());
    for (uint32_t n : nm) {
        const std::string &s = names[n];
        b.push_back((uint8_t)s.size());
        b.insert(b.end(), s.begin(), s.end());
    }
    // Draw order: parks, water, rivers, then small roads first so big ones draw on top.
    auto key = [](int c) { return c == 7 ? 0 : c == 6 ? 1 : c == 8 ? 2 : 3 + (5 - c); };
    std::vector<uint32_t> order = ids;
    std::stable_sort(order.begin(), order.end(), [&](uint32_t a, uint32_t z) { return key(L.chunks[a].cls) < key(L.chunks[z].cls); });
    put32(b, (uint32_t)order.size());
    double lat0 = L.lat0 + r * L.tile, lon0 = L.lon0 + c * L.tile, unit = L.tile / 8192.0;
    for (uint32_t ci : order) {
        const Chunk &ch = L.chunks[ci];
        bool lanes = ch.fwd.n || ch.bwd.n;
        b.push_back(ch.cls | (lanes ? 0x80 : 0));
        auto it = ch.name == UINT32_MAX ? local.end() : local.find(ch.name);
        put16(b, it == local.end() ? 0xFFFF : it->second);
        put16(b, (uint16_t)ch.pts.size());
        for (const Pt &p : ch.pts) {
            long x = lround((p.lon - lon0) / unit), y = lround((p.lat - lat0) / unit);
            x = std::max(-32767L, std::min(32767L, x));
            y = std::max(-32767L, std::min(32767L, y));
            put16(b, (uint16_t)(int16_t)x);
            put16(b, (uint16_t)(int16_t)y);
        }
        if (lanes) {
            b.push_back(ch.fwd.n);
            b.insert(b.end(), ch.fwd.b, ch.fwd.b + ch.fwd.n);
            b.push_back(ch.bwd.n);
            b.insert(b.end(), ch.bwd.b, ch.bwd.b + ch.bwd.n);
        }
    }
    return b;
}

int main(int argc, char **argv) {
    if (argc != 3 && argc != 7) {
        fprintf(stderr, "usage: osm2map input.osm.pbf output.map [south west north east]\n"
                        "  the four numbers (degrees) cut out one area, e.g. 32.5 -97.6 33.1 -96.6\n");
        return 1;
    }
    if (argc == 7) {
        useBox = true;
        boxLat0 = llround(atof(argv[3]) * 1e7);
        boxLon0 = llround(atof(argv[4]) * 1e7);
        boxLat1 = llround(atof(argv[5]) * 1e7);
        boxLon1 = llround(atof(argv[6]) * 1e7);
        if (boxLat0 >= boxLat1 || boxLon0 >= boxLon1) { fprintf(stderr, "area: south/west must be less than north/east\n"); return 1; }
    }
    time_t t0 = time(nullptr);
    fprintf(stderr, "pass 0: lake and park outlines made of several ways\n");
    if (!readAll(argv[1], 0)) return 1;
    fprintf(stderr, "  %zu water/park relations, %zu outer ways wanted\n", rels.size(), wantWay.size());
    fprintf(stderr, "pass 1: roads and areas\n");
    if (!readAll(argv[1], 1)) return 1;
    for (const Rel &r : rels) assembleRings(r, ways);
    fprintf(stderr, "  joined %zu rings from relations (%zu pieces could not be closed)\n", statRings, statRelUnclosed);
    memberRefs.clear();
    fprintf(stderr, "  %zu road ways, %zu names\n", ways.size(), names.size());
    fprintf(stderr, "  area data kept from pass 1: water areas %zu, parks/forest %zu, rivers/canals %zu\n", statWater, statPark, statWaterway);
    if (0) fprintf(stderr, "  other data: %zu ways in all; buildings %zu (%zu points); water areas %zu; waterways %zu; parks/forest/grass %zu; railways %zu; roads with maxspeed %zu\n", statWays, statBuild, statBuildPts, statWater, statWaterway, statPark, statRail, statMaxspeed);
    fprintf(stderr, "  lane tags: %zu of %zu roads have 'lanes' (%.1f%%), %zu have 'turn:lanes' (%.2f%%); motorway/trunk: %zu of %zu have turn:lanes\n",
            statLanes, statRoads, 100.0 * statLanes / statRoads, statTurnLanes, 100.0 * statTurnLanes / statRoads, statMotorwayTurnLanes, statMotorwayRoads);
    for (auto &w : ways) needIds.insert(needIds.end(), w.refs.begin(), w.refs.end());
    std::sort(needIds.begin(), needIds.end());
    needIds.erase(std::unique(needIds.begin(), needIds.end()), needIds.end());
    needLat.assign(needIds.size(), 0);
    needLon.assign(needIds.size(), 0);
    haveNode.assign(needIds.size(), 0);
    fprintf(stderr, "pass 2: %zu road points\n", needIds.size());
    if (!readAll(argv[1], 2)) return 1;

    // Extent of the data.
    double la0 = 90, la1 = -90, lo0 = 180, lo1 = -180;
    for (size_t i = 0; i < needIds.size(); i++) {
        if (!haveNode[i]) continue;
        double la = needLat[i] * 1e-7, lo = needLon[i] * 1e-7;
        la0 = std::min(la0, la); la1 = std::max(la1, la); lo0 = std::min(lo0, lo); lo1 = std::max(lo1, lo);
    }
    fprintf(stderr, "  extent %.3f..%.3f N, %.3f..%.3f E\n", la0, la1, lo0, lo1);

    Level lv[2];
    double tiles[2] = {0.04, 0.32};
    int maxCls[2] = {5, 3};
    double tol[2] = {2.0, 20.0};
    double minWater[2] = {250, 50000}, minPark[2] = {2500, 500000};
    for (int l = 0; l < 2; l++) {
        lv[l].tile = tiles[l];
        lv[l].lat0 = floor(la0 / tiles[l]) * tiles[l];
        lv[l].lon0 = floor(lo0 / tiles[l]) * tiles[l];
        lv[l].rows = (uint32_t)ceil((la1 - lv[l].lat0) / tiles[l]) + 1;
        lv[l].cols = (uint32_t)ceil((lo1 - lv[l].lon0) / tiles[l]) + 1;
        lv[l].maxClass = maxCls[l];
        lv[l].tol = tol[l];
        lv[l].minWater = minWater[l];
        lv[l].minPark = minPark[l];
    }
    std::vector<Pt> pts;
    size_t missing = 0;
    for (auto &w : ways) {
        pts.clear();
        for (int64_t id : w.refs) {
            size_t i = std::lower_bound(needIds.begin(), needIds.end(), id) - needIds.begin();
            if (i < needIds.size() && needIds[i] == id && haveNode[i]) pts.push_back({needLat[i] * 1e-7, needLon[i] * 1e-7});
            else missing++;
        }
        if (pts.size() < 2) continue;
        for (auto &L : lv) addWay(L, w, pts);
    }
    if (missing) fprintf(stderr, "  %zu road points outside the extract (roads cut at its edge)\n", missing);

    // Write.
    FILE *out = fopen(argv[2], "wb");
    if (!out) { perror(argv[2]); return 1; }
    std::vector<uint8_t> head;
    const char magic[8] = {'M', 'S', 'M', 'A', 'P', '2', 0, 0};
    head.insert(head.end(), magic, magic + 8);
    put32(head, 2);
    put32(head, 0);
    char date[16] = {0};
    time_t now = time(nullptr);
    strftime(date, sizeof date, "%Y-%m-%d", gmtime(&now));
    head.insert(head.end(), date, date + 16);
    size_t levelHdr = head.size();
    for (int l = 0; l < 2; l++) head.resize(head.size() + 8 * 3 + 4 * 2 + 8);
    uint64_t pos = head.size();
    std::vector<uint64_t> idxOff(2);
    for (int l = 0; l < 2; l++) {
        idxOff[l] = pos;
        pos += (uint64_t)lv[l].rows * lv[l].cols * 8;
    }
    fwrite(head.data(), 1, head.size(), out);
    std::vector<std::vector<uint8_t>> index(2);
    for (int l = 0; l < 2; l++) index[l].assign((size_t)lv[l].rows * lv[l].cols * 8, 0);
    fseek(out, (long)pos, SEEK_SET);
    size_t tileCount = 0;
    for (int l = 0; l < 2; l++) {
        std::vector<uint64_t> keys;
        for (auto &kv : lv[l].tiles) keys.push_back(kv.first);
        std::sort(keys.begin(), keys.end());
        for (uint64_t k : keys) {
            uint32_t r = (uint32_t)(k / lv[l].cols), c = (uint32_t)(k % lv[l].cols);
            std::vector<uint8_t> b = tileBytes(lv[l], r, c, lv[l].tiles[k]);
            if (pos + b.size() > 0xFFFFFFFFull) { fprintf(stderr, "map over 4 GB\n"); return 1; }
            uint8_t *e = &index[l][(size_t)k * 8];
            for (int i = 0; i < 4; i++) { e[i] = (pos >> (8 * i)) & 255; e[4 + i] = (b.size() >> (8 * i)) & 255; }
            fwrite(b.data(), 1, b.size(), out);
            pos += b.size();
            tileCount++;
        }
    }
    // Level headers and indexes.
    for (int l = 0; l < 2; l++) {
        std::vector<uint8_t> h;
        auto putD = [&](double d) { uint64_t u; memcpy(&u, &d, 8); for (int i = 0; i < 8; i++) h.push_back((u >> (8 * i)) & 255); };
        putD(lv[l].lat0);
        putD(lv[l].lon0);
        putD(lv[l].tile);
        put32(h, lv[l].rows);
        put32(h, lv[l].cols);
        for (int i = 0; i < 8; i++) h.push_back((idxOff[l] >> (8 * i)) & 255);
        fseek(out, (long)(levelHdr + l * h.size()), SEEK_SET);
        fwrite(h.data(), 1, h.size(), out);
        fseek(out, (long)idxOff[l], SEEK_SET);
        fwrite(index[l].data(), 1, index[l].size(), out);
    }
    fclose(out);
    fprintf(stderr, "wrote %s: %zu tiles, %.1f MB, in %ld s\n", argv[2], tileCount, pos / 1e6, (long)(time(nullptr) - t0));
    return 0;
}
