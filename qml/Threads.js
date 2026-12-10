.pragma library

// The thread catalogue (owner, 2026-11-20, Hole/Thread phase 1). Every size here is worked out from the
// standards' own published formulas and size lists, typed in by us; nothing is copied from any app's
// thread files. Lengths are mm. Each thread:
//   key, name, fam (family id), system ("metric" | "inch"), pipe, taper (0, or 1/16 on the diameter),
//   angle (deg, included), pitch (mm), tpi (inch threads), starts, major (mm; tapers: at the gauge plane),
//   holeMinor (the internal thread's minor: the hole a thread is cut into), shaftMinor (an external
//   thread's root), gauge (tapers: gauge length, mm), nominal (pipe: the nominal size text), words (search).
//
// Families, with their profile depths (the basic profiles):
//   ISO metric (ISO 68-1, 261, 262) and Unified (ASME B1.1): 60 deg; hole minor D - 1.082532 P,
//     external root D - 1.226869 P.
//   Whitworth (BS 84: BSW, BSF) and British pipe (ISO 228 G, ISO 7 R/Rc/Rp; JIS B 0202/0203 PF/PT/PS):
//     55 deg; depth 0.640327 P both sides.
//   BA (BS 93): 47.5 deg; depth 0.6 P.
//   NPT / NPTF / NPSM (ASME B1.20.1, B1.20.3): 60 deg; truncated depth 0.8 P; taper 1:16 on the diameter.
//   NPSC (ASME B1.20.1, straight, couplings onto NPT pipe): NPT's form, straight at its E1 pitch diameter.
//   Hose (ASME B1.20.7 NPSH, NH garden hose GHT; NFPA 1963 NH fire hose): 60 deg, depth 0.649519 P each side
//     of the pitch diameter (the external thread's largest).
//   Hydraulic fittings (SAE J514 JIC 37 deg flare and O-ring boss, J1453 O-ring face seal, J512 45 deg and
//     inverted flare; ISO 6149 and DIN 2353 / ISO 8434-1 metric): Unified or ISO metric threads, named by fitting.
//   ACME (ASME B1.5): 29 deg, depth 0.5 P; Stub ACME (B1.8): depth 0.3 P.
//   Trapezoidal (ISO 2904): 30 deg; hole minor d - P; external root d - 2 (0.5 P + ac).
//   Buttress (DIN 513): 33 deg (3 + 30); hole minor d - 1.5 P; external root d - 1.735534 P.

const IN = 25.4

// ---- size lists ------------------------------------------------------------------------------------

// ISO 261 coarse series: [d, P]
const isoCoarse = [[1, 0.25], [1.1, 0.25], [1.2, 0.25], [1.4, 0.3], [1.6, 0.35], [1.8, 0.35], [2, 0.4], [2.2, 0.45],
    [2.5, 0.45], [3, 0.5], [3.5, 0.6], [4, 0.7], [4.5, 0.75], [5, 0.8], [6, 1], [7, 1], [8, 1.25], [10, 1.5],
    [11, 1.5], [12, 1.75], [14, 2], [16, 2], [18, 2.5], [20, 2.5], [22, 2.5], [24, 3], [27, 3], [30, 3.5],
    [33, 3.5], [36, 4], [39, 4], [42, 4.5], [45, 4.5], [48, 5], [52, 5], [56, 5.5], [60, 5.5], [64, 6], [68, 6]]
// ISO 261 fine pitches: [d, [P...]]
const isoFine = [[1, [0.2]], [1.2, [0.2]], [1.4, [0.2]], [1.6, [0.2]], [1.8, [0.2]], [2, [0.25]], [2.5, [0.35]],
    [3, [0.35]], [3.5, [0.35]], [4, [0.5]], [4.5, [0.5]], [5, [0.5]], [5.5, [0.5]], [6, [0.75]], [7, [0.75]],
    [8, [1, 0.75]], [9, [1, 0.75]], [10, [1.25, 1, 0.75]], [11, [1, 0.75]], [12, [1.5, 1.25, 1]], [13.5, [1]],
    [14, [1.5, 1.25, 1]], [15, [1.5, 1]], [16, [1.5, 1]], [17, [1.5, 1]], [18, [2, 1.5, 1]], [20, [2, 1.5, 1]],
    [22, [2, 1.5, 1]], [24, [2, 1.5, 1]], [25, [2, 1.5, 1]], [26, [1.5]], [27, [2, 1.5, 1]], [28, [2, 1.5, 1]],
    [30, [3, 2, 1.5, 1]], [32, [2, 1.5]], [33, [3, 2, 1.5]], [35, [1.5]], [36, [3, 2, 1.5]], [38, [1.5]],
    [39, [3, 2, 1.5]], [40, [3, 2, 1.5]], [42, [4, 3, 2, 1.5]], [45, [4, 3, 2, 1.5]], [48, [4, 3, 2, 1.5]],
    [50, [3, 2, 1.5]], [52, [4, 3, 2, 1.5]], [55, [4, 3, 2, 1.5]], [56, [4, 3, 2, 1.5]], [60, [4, 3, 2, 1.5]],
    [64, [4, 3, 2, 1.5]]]

// Unified (ASME B1.1): [size text, tpi]. Numbered sizes: 0.060 + 0.013 n in.
const unc = [["#1", 64], ["#2", 56], ["#3", 48], ["#4", 40], ["#5", 40], ["#6", 32], ["#8", 32], ["#10", 24], ["#12", 24],
    ["1/4", 20], ["5/16", 18], ["3/8", 16], ["7/16", 14], ["1/2", 13], ["9/16", 12], ["5/8", 11], ["3/4", 10], ["7/8", 9],
    ["1", 8], ["1-1/8", 7], ["1-1/4", 7], ["1-3/8", 6], ["1-1/2", 6], ["1-3/4", 5], ["2", 4.5], ["2-1/4", 4.5],
    ["2-1/2", 4], ["2-3/4", 4], ["3", 4], ["3-1/4", 4], ["3-1/2", 4], ["3-3/4", 4], ["4", 4]]
const unf = [["#0", 80], ["#1", 72], ["#2", 64], ["#3", 56], ["#4", 48], ["#5", 44], ["#6", 40], ["#8", 36], ["#10", 32],
    ["#12", 28], ["1/4", 28], ["5/16", 24], ["3/8", 24], ["7/16", 20], ["1/2", 20], ["9/16", 18], ["5/8", 18], ["3/4", 16],
    ["7/8", 14], ["1", 12], ["1-1/8", 12], ["1-1/4", 12], ["1-3/8", 12], ["1-1/2", 12]]
const unef = [["#12", 32], ["1/4", 32], ["5/16", 32], ["3/8", 32], ["7/16", 28], ["1/2", 28], ["9/16", 24], ["5/8", 24],
    ["11/16", 24], ["3/4", 20], ["13/16", 20], ["7/8", 20], ["15/16", 20], ["1", 20], ["1-1/16", 18], ["1-1/8", 18],
    ["1-3/16", 18], ["1-1/4", 18], ["1-5/16", 18], ["1-3/8", 18], ["1-7/16", 18], ["1-1/2", 18], ["1-9/16", 18],
    ["1-5/8", 18], ["1-11/16", 18]]
// Unified special (UNS, ASME B1.1: the Unified form on a size and pitch off the series) asked for (owner, 2026-12-05).
const uns = [["5/8", 27], ["5/8", 28], ["1/2", 36], ["0.578", 28], ["3/4", 24]]

// Whitworth (BS 84)
const bsw = [["1/16", 60], ["3/32", 48], ["1/8", 40], ["5/32", 32], ["3/16", 24], ["7/32", 24], ["1/4", 20], ["5/16", 18],
    ["3/8", 16], ["7/16", 14], ["1/2", 12], ["9/16", 12], ["5/8", 11], ["11/16", 11], ["3/4", 10], ["7/8", 9], ["1", 8],
    ["1-1/8", 7], ["1-1/4", 7], ["1-1/2", 6], ["1-3/4", 5], ["2", 4.5]]
const bsf = [["3/16", 32], ["7/32", 28], ["1/4", 26], ["9/32", 26], ["5/16", 22], ["3/8", 20], ["7/16", 18], ["1/2", 16],
    ["9/16", 16], ["5/8", 14], ["11/16", 14], ["3/4", 12], ["7/8", 11], ["1", 10], ["1-1/8", 9], ["1-1/4", 9],
    ["1-3/8", 8], ["1-1/2", 8], ["1-5/8", 8], ["1-3/4", 7], ["2", 7]]

// BA (BS 93): [number, d mm, P mm]
const ba = [[0, 6.0, 1.0], [1, 5.3, 0.9], [2, 4.7, 0.81], [3, 4.1, 0.73], [4, 3.6, 0.66], [5, 3.2, 0.59], [6, 2.8, 0.53],
    [7, 2.5, 0.48], [8, 2.2, 0.43], [9, 1.9, 0.39], [10, 1.7, 0.35], [11, 1.5, 0.31], [12, 1.3, 0.28], [13, 1.2, 0.25],
    [14, 1.0, 0.23], [15, 0.9, 0.21], [16, 0.79, 0.19]]

// British pipe (ISO 228-1 / ISO 7-1): [nominal, tpi, major at the gauge plane mm, gauge length mm (ISO 7 sizes only)]
const bsp = [["1/16", 28, 7.723, 4.0], ["1/8", 28, 9.728, 4.0], ["1/4", 19, 13.157, 6.0], ["3/8", 19, 16.662, 6.4],
    ["1/2", 14, 20.955, 8.2], ["5/8", 14, 22.911, 0], ["3/4", 14, 26.441, 9.5], ["7/8", 14, 30.201, 0],
    ["1", 11, 33.249, 10.4], ["1-1/8", 11, 37.897, 0], ["1-1/4", 11, 41.910, 12.7], ["1-1/2", 11, 47.803, 12.7],
    ["1-3/4", 11, 53.746, 0], ["2", 11, 59.614, 15.9], ["2-1/4", 11, 65.710, 0], ["2-1/2", 11, 75.184, 17.5],
    ["2-3/4", 11, 81.534, 0], ["3", 11, 87.884, 20.6], ["3-1/2", 11, 100.330, 22.2], ["4", 11, 113.030, 25.4],
    ["4-1/2", 11, 125.730, 0], ["5", 11, 138.430, 28.6], ["5-1/2", 11, 151.130, 0], ["6", 11, 163.830, 28.6]]

// NPT (ASME B1.20.1): [nominal, tpi, pipe OD in, E1 (pitch diameter at the hand-tight plane) in, L1 in]
const npt = [["1/16", 27, 0.3125, 0.28118, 0.160], ["1/8", 27, 0.405, 0.37360, 0.1615], ["1/4", 18, 0.540, 0.49163, 0.2278],
    ["3/8", 18, 0.675, 0.62701, 0.240], ["1/2", 14, 0.840, 0.77843, 0.320], ["3/4", 14, 1.050, 0.98887, 0.339],
    ["1", 11.5, 1.315, 1.23863, 0.400], ["1-1/4", 11.5, 1.660, 1.58338, 0.420], ["1-1/2", 11.5, 1.900, 1.82234, 0.420],
    ["2", 11.5, 2.375, 2.29627, 0.436], ["2-1/2", 8, 2.875, 2.76216, 0.682], ["3", 8, 3.500, 3.38850, 0.766],
    ["3-1/2", 8, 4.000, 3.88881, 0.821], ["4", 8, 4.500, 4.38712, 0.844], ["5", 8, 5.563, 5.44929, 0.937],
    ["6", 8, 6.625, 6.50597, 0.958]]

// NPSH hose coupling (ASME B1.20.7): [nominal, tpi, pitch diameter in (the nipple's largest)]
const npsh = [["1/2", 14, 0.7784], ["3/4", 14, 0.9889], ["1", 11.5, 1.2396], ["1-1/4", 11.5, 1.5834], ["1-1/2", 11.5, 1.8223],
    ["2", 11.5, 2.2963], ["2-1/2", 8, 2.7622], ["3", 8, 3.3885], ["3-1/2", 8, 3.8888], ["4", 8, 4.3871]]
// Garden hose (ASME B1.20.7 3/4-11.5 NH, "GHT"): pitch diameter 1.0060 in, major 1.0625 in.
// Fire hose (NFPA 1963 NH, "NST"): [nominal, tpi, pitch diameter in]
const fireHose = [["3/4", 8, 1.2938], ["1", 8, 1.2938], ["1-1/2", 9, 1.9178], ["2-1/2", 7.5, 2.9820], ["3", 6, 3.5156],
    ["3-1/2", 6, 4.1356], ["4", 4, 4.8485], ["4-1/2", 4, 5.5985], ["5", 4, 6.0976], ["6", 4, 6.8626]]

// Hydraulic fittings, inch: [dash, thread size, tpi]
const jic = [[2, "5/16", 24], [3, "3/8", 24], [4, "7/16", 20], [5, "1/2", 20], [6, "9/16", 18], [8, "3/4", 16], [10, "7/8", 14],
    [12, "1-1/16", 12], [14, "1-3/16", 12], [16, "1-5/16", 12], [20, "1-5/8", 12], [24, "1-7/8", 12], [32, "2-1/2", 12]]
const orfs = [[4, "9/16", 18], [6, "11/16", 16], [8, "13/16", 16], [10, "1", 14], [12, "1-3/16", 12], [16, "1-7/16", 12],
    [20, "1-11/16", 12], [24, "2", 12]]
// SAE J512 by tube size: [tube, thread size, tpi]
const flare45 = [["1/8", "5/16", 24], ["3/16", "3/8", 24], ["1/4", "7/16", 20], ["5/16", "1/2", 20], ["3/8", "5/8", 18],
    ["1/2", "3/4", 16], ["5/8", "7/8", 14], ["3/4", "1-1/16", 14], ["7/8", "1-1/4", 12]]
const flareInv = [["1/8", "5/16", 28], ["3/16", "3/8", 24], ["1/4", "7/16", 24], ["5/16", "1/2", 20], ["3/8", "5/8", 18],
    ["1/2", "3/4", 18], ["5/8", "7/8", 18], ["3/4", "1-1/16", 16]]
// Hydraulic fittings, metric: ISO 6149 O-ring ports [d, P]; DIN 2353 / ISO 8434-1 24 deg cone [series+tube, d, P]
const iso6149 = [[8, 1], [10, 1], [12, 1.5], [14, 1.5], [16, 1.5], [18, 1.5], [20, 1.5], [22, 1.5], [27, 2], [30, 2], [33, 2],
    [42, 2], [48, 2], [60, 2]]
const din2353 = [["4LL", 8, 1], ["5LL", 10, 1], ["6LL", 10, 1], ["8LL", 12, 1], ["6L", 12, 1.5], ["8L", 14, 1.5], ["10L", 16, 1.5],
    ["12L", 18, 1.5], ["15L", 22, 1.5], ["18L", 26, 1.5], ["22L", 30, 2], ["28L", 36, 2], ["35L", 45, 2], ["42L", 52, 2],
    ["6S", 14, 1.5], ["8S", 16, 1.5], ["10S", 18, 1.5], ["12S", 20, 1.5], ["14S", 22, 1.5], ["16S", 24, 1.5], ["20S", 30, 2],
    ["25S", 36, 2], ["30S", 42, 2], ["38S", 52, 2]]

// ACME (ASME B1.5) general purpose; Stub ACME (B1.8) takes the same sizes.
const acme = [["1/4", 16], ["5/16", 14], ["3/8", 12], ["7/16", 12], ["1/2", 10], ["5/8", 8], ["3/4", 6], ["7/8", 6],
    ["1", 5], ["1-1/8", 5], ["1-1/4", 5], ["1-3/8", 4], ["1-1/2", 4], ["1-3/4", 4], ["2", 4], ["2-1/4", 3],
    ["2-1/2", 3], ["2-3/4", 3], ["3", 2], ["3-1/2", 2], ["4", 2], ["4-1/2", 2], ["5", 2]]

// Trapezoidal (ISO 2904): [d, P, starts]. Tr8x8 (P2): the 4-start lead screw of most 3D printers.
const trap = [[8, 1.5, 1], [8, 2, 1], [8, 8, 4], [10, 2, 1], [10, 3, 1], [12, 3, 1], [14, 3, 1], [14, 4, 1], [16, 4, 1],
    [18, 4, 1], [20, 4, 1], [22, 5, 1], [24, 5, 1], [26, 5, 1], [28, 5, 1], [30, 6, 1], [32, 6, 1], [36, 6, 1],
    [40, 7, 1], [44, 7, 1], [48, 8, 1], [50, 8, 1], [52, 8, 1], [60, 9, 1], [70, 10, 1], [80, 10, 1]]

// Buttress (DIN 513): [d, P]
const buttress = [[10, 2], [12, 3], [16, 4], [20, 4], [24, 5], [28, 5], [32, 6], [36, 6], [40, 7], [44, 7], [48, 8],
    [52, 8], [60, 9], [70, 10], [80, 10]]

// ---- families --------------------------------------------------------------------------------------
// rank: how widely used (lower first); label: shown beside each size; words: what search knows it by.
const families = {
    iso:     { label: "ISO Metric",          system: "metric", rank: 0, words: "metric iso m coarse" },
    isofine: { label: "ISO Metric Fine",     system: "metric", rank: 2, words: "metric iso m fine mf" },
    unc:     { label: "UNC",                 system: "inch",   rank: 0, words: "unc unified coarse sae inch standard" },
    unf:     { label: "UNF",                 system: "inch",   rank: 1, words: "unf unified fine sae inch standard" },
    unef:    { label: "UNEF",                system: "inch",   rank: 4, words: "unef unified extra fine inch" },
    uns:     { label: "UNS",                 system: "inch",   rank: 4, words: "uns unified special sae inch standard" },
    un8:     { label: "8-UN",                system: "inch",   rank: 6, words: "un 8un 8-un constant pitch unified inch" },
    un12:    { label: "12-UN",               system: "inch",   rank: 6, words: "un 12un 12-un constant pitch unified inch" },
    un16:    { label: "16-UN",               system: "inch",   rank: 6, words: "un 16un 16-un constant pitch unified inch" },
    bsw:     { label: "BSW",                 system: "inch",   rank: 5, words: "bsw whitworth british standard inch" },
    bsf:     { label: "BSF",                 system: "inch",   rank: 6, words: "bsf british standard fine whitworth inch" },
    ba:      { label: "BA",                  system: "metric", rank: 7, words: "ba british association" },
    acme:    { label: "ACME",                system: "inch",   rank: 5.5, words: "acme lead screw power inch" },
    stub:    { label: "Stub ACME",           system: "inch",   rank: 6.5, words: "stub acme lead screw power inch" },
    tr:      { label: "Trapezoidal",         system: "metric", rank: 3, words: "tr trapezoidal trapezoid lead screw power metric din 103 iso 2904" },
    buttress:{ label: "Buttress",            system: "metric", rank: 7, words: "s buttress saw tooth sawtooth din 513 metric" },
    npt:     { label: "NPT",                 system: "inch",   rank: 0, pipe: true, words: "npt pipe taper tapered national american" },
    nptf:    { label: "NPTF Dryseal",        system: "inch",   rank: 4, pipe: true, words: "nptf dryseal dry seal pipe taper tapered american" },
    npsm:    { label: "NPSM",                system: "inch",   rank: 5, pipe: true, words: "npsm nps straight parallel pipe american mechanical" },
    npsc:    { label: "NPSC",                system: "inch",   rank: 5, pipe: true, words: "npsc nps straight parallel pipe american coupling" },
    npsh:    { label: "NPSH",                system: "inch",   rank: 6, pipe: true, words: "npsh nps straight parallel hose coupling american" },
    ght:     { label: "Garden Hose (GHT)",   system: "inch",   rank: 4, pipe: true, words: "ght garden hose ghs nh nhr spigot faucet tap american" },
    nh:      { label: "Fire Hose (NST)",     system: "inch",   rank: 7, pipe: true, words: "nst nh fire hose hydrant nfpa 1963 american" },
    jic:     { label: "JIC 37\u00b0 Flare",  system: "inch",   rank: 5, words: "jic 37 flare hydraulic sae j514 an dash tube fitting" },
    orb:     { label: "SAE O-Ring Boss",     system: "inch",   rank: 5, words: "orb o-ring oring boss port sae j1926 j514 hydraulic dash fitting" },
    orfs:    { label: "O-Ring Face Seal",    system: "inch",   rank: 6, words: "orfs o-ring oring face seal sae j1453 hydraulic dash tube fitting" },
    flare45: { label: "SAE 45\u00b0 Flare",  system: "inch",   rank: 6, words: "sae 45 flare j512 refrigeration gas tube fitting" },
    flareinv:{ label: "Inverted Flare",      system: "inch",   rank: 6, words: "inverted flare double brake line sae j512 tube fitting" },
    iso6149: { label: "ISO 6149 Port",       system: "metric", rank: 5, words: "iso 6149 metric o-ring oring port boss hydraulic fitting" },
    din2353: { label: "DIN 2353 24\u00b0",   system: "metric", rank: 5, words: "din 2353 iso 8434 24 cone compression bite ermeto hydraulic tube fitting l s ll" },
    bspt:    { label: "BSPT  R / Rc",        system: "inch",   rank: 0, pipe: true, words: "bspt r rc pt iso 7 jis b0203 en 10226 gost 6211 british pipe taper tapered" },
    bspp:    { label: "BSPP  G / Rp",        system: "inch",   rank: 1, pipe: true, words: "bspp g rp pf ps iso 228 jis b0202 british pipe parallel straight" }
}

// ---- helpers ---------------------------------------------------------------------------------------

function fracValue(s) {                    // "1-1/8" -> 1.125, "3/4" -> 0.75, "#10" -> 0.190
    s = String(s)
    if (s[0] === "#")
        return 0.060 + 0.013 * parseInt(s.slice(1))
    let whole = 0, rest = s
    const dash = s.indexOf("-")
    if (dash > 0) { whole = parseFloat(s.slice(0, dash)); rest = s.slice(dash + 1) }
    if (rest.indexOf("/") > 0) {
        const p = rest.split("/")
        return whole + parseFloat(p[0]) / parseFloat(p[1])
    }
    return whole + parseFloat(rest)
}
function num(x) { return String(parseFloat(x.toFixed(4))) }
function tpiText(t) { return num(t) }

function make(t) {
    const f = families[t.fam]
    t.system = f.system
    t.pipe = !!f.pipe
    t.rank = f.rank
    t.family = f.label
    t.starts = t.starts || 1
    t.taper = t.taper || 0
    t.tpi = t.tpi || 0
    // Pitch diameter (where tooth and gap are equally wide), from the form's own depth unless given.
    if (!t.pd) t.pd = t.major - (t.fam === "stub" ? 0.3 : t.angle === 60 ? 0.649519 : t.angle === 55 ? 0.640327
                                 : t.angle <= 30 ? 0.5 : t.angle === 47.5 ? 0.6 : 0.75) * t.pitch
    t.key = t.fam + ":" + t.name
    t.words = (t.name + " " + f.words + " " + (t.extra || "")).toLowerCase()
    return t
}

function iso60(d, p) { return { holeMinor: d - 1.082532 * p, shaftMinor: d - 1.226869 * p } }
function whit(d, p) { return { holeMinor: d - 1.280654 * p, shaftMinor: d - 1.280654 * p } }

// ---- the catalogue ---------------------------------------------------------------------------------

function build() {
    const out = []
    for (const [d, p] of isoCoarse) {
        const m = iso60(d, p)
        out.push(make({ fam: "iso", name: "M" + num(d) + "x" + num(p), extra: "m" + num(d), major: d, pitch: p, angle: 60,
                        holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
    }
    for (const [d, ps] of isoFine)
        for (const p of ps) {
            const m = iso60(d, p)
            out.push(make({ fam: "isofine", name: "M" + num(d) + "x" + num(p), extra: "m" + num(d), major: d, pitch: p, angle: 60,
                            holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
        }
    const unified = (list, fam, label) => {
        for (const [s, t] of list) {
            const d = fracValue(s) * IN, p = IN / t, m = iso60(d, p)
            out.push(make({ fam: fam, name: s + "-" + tpiText(t) + " " + label, extra: s + " " + s.replace("#", "no") + " " + num(fracValue(s)),
                            major: d, pitch: p, tpi: t, angle: 60, holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
        }
    }
    unified(unc, "unc", "UNC")
    unified(unf, "unf", "UNF")
    unified(unef, "unef", "UNEF")
    for (const [s, t] of uns) {
        const d = fracValue(s) * IN, p = IN / t, m = iso60(d, p), shown = s[0] === "0" ? s.slice(1) : s
        out.push(make({ fam: "uns", name: shown + "-" + tpiText(t) + " UNS", extra: shown + " " + num(fracValue(s)),
                        major: d, pitch: p, tpi: t, angle: 60, holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
    }
    // constant-pitch UN series (ASME B1.1): the sizes not already UNC/UNF/UNEF at that pitch
    const taken = {}
    for (const t of out) if (t.tpi) taken[num(t.major) + "/" + t.tpi] = true
    const inchSizes = (from, to) => {
        const s = []
        for (let v = from; v <= to + 1e-9; v += v < 1 - 1e-9 ? 1 / 16 : v < 2 - 1e-9 ? 1 / 8 : 1 / 4) s.push(v)
        return s
    }
    const fracText = v => {
        const whole = Math.floor(v + 1e-9), f = v - whole
        if (f < 1e-9) return String(whole)
        let n = Math.round(f * 16), d = 16
        while (n % 2 === 0) { n /= 2; d /= 2 }
        return (whole ? whole + "-" : "") + n + "/" + d
    }
    for (const [tpi, fam, from] of [[8, "un8", 1], [12, "un12", 9 / 16], [16, "un16", 3 / 8]])
        for (const v of inchSizes(from, 4)) {
            const d = v * IN, p = IN / tpi, m = iso60(d, p)
            if (taken[num(d) + "/" + tpi]) continue
            const s = fracText(v)
            out.push(make({ fam: fam, name: s + "-" + tpi + " UN", extra: s + " " + num(v), major: d, pitch: p, tpi: tpi, angle: 60,
                            holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
        }
    for (const [list, fam, label] of [[bsw, "bsw", "BSW"], [bsf, "bsf", "BSF"]])
        for (const [s, t] of list) {
            const d = fracValue(s) * IN, p = IN / t, m = whit(d, p)
            out.push(make({ fam: fam, name: s + "-" + tpiText(t) + " " + label, extra: s + " " + num(fracValue(s)),
                            major: d, pitch: p, tpi: t, angle: 55, holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
        }
    for (const [n, d, p] of ba)
        out.push(make({ fam: "ba", name: n + "BA", extra: n + " ba", major: d, pitch: p, angle: 47.5,
                        holeMinor: d - 1.2 * p, shaftMinor: d - 1.2 * p }))
    for (const [list, fam, depth, label] of [[acme, "acme", 0.5, "ACME"], [acme, "stub", 0.3, "Stub ACME"]])
        for (const [s, t] of list) {
            const d = fracValue(s) * IN, p = IN / t
            out.push(make({ fam: fam, name: s + "-" + tpiText(t) + " " + label, extra: s + " " + num(fracValue(s)),
                            major: d, pitch: p, tpi: t, angle: 29, holeMinor: d - 2 * depth * p, shaftMinor: d - 2 * depth * p }))
        }
    for (const [d, p, starts] of trap) {
        const ac = p <= 1.5 ? 0.15 : p <= 5 ? 0.25 : 0.5
        const lead = starts > 1                    // a multi-start: P is the lead, the pitch is P / starts
        const pitch = lead ? p / starts : p
        const acs = pitch <= 1.5 ? 0.15 : pitch <= 5 ? 0.25 : 0.5
        out.push(make({ fam: "tr", name: "Tr" + d + "x" + p + (lead ? " (P" + num(pitch) + ")" : ""), extra: "tr" + d + " " + (lead ? "lead screw multi start " + starts + " start" : ""),
                        major: d, pitch: pitch, starts: starts, angle: 30,
                        holeMinor: d - pitch, shaftMinor: d - 2 * (0.5 * pitch + (lead ? acs : ac)) }))
    }
    for (const [d, p] of buttress)
        out.push(make({ fam: "buttress", name: "S" + d + "x" + p, extra: "s" + d, major: d, pitch: p, angle: 33,
                        holeMinor: d - 1.5 * p, shaftMinor: d - 1.735534 * p }))
    // pipe
    for (const [s, t, od, e1, l1] of npt) {
        const p = IN / t, h = 0.8 * p, major = (e1 + h / IN) * IN
        const common = { nominal: s, major: major, pd: major - h, pitch: p, tpi: t, angle: 60, gauge: l1 * IN, odPipe: od * IN,
                         holeMinor: major - 2 * h, shaftMinor: major - 2 * h, extra: s + " " + num(fracValue(s)) }
        out.push(make(Object.assign({ fam: "npt", name: s + "-" + tpiText(t) + " NPT", taper: 1 / 16 }, common)))
        out.push(make(Object.assign({ fam: "nptf", name: s + "-" + tpiText(t) + " NPTF", taper: 1 / 16 }, common)))
        out.push(make(Object.assign({ fam: "npsm", name: s + "-" + tpiText(t) + " NPSM", taper: 0 }, common)))
    }
    for (const [s, t, major, gauge] of bsp) {
        const p = IN / t, h = 0.640327 * p
        const common = { nominal: s, major: major, pitch: p, tpi: t, angle: 55, holeMinor: major - 2 * h, shaftMinor: major - 2 * h,
                         extra: s + " " + num(fracValue(s)) }
        if (gauge)
            out.push(make(Object.assign({ fam: "bspt", name: "R " + s + "-" + t + " (BSPT)", taper: 1 / 16, gauge: gauge }, common,
                                        { extra: common.extra + " r" + s + " rc" + s + " pt" + s })))
        out.push(make(Object.assign({ fam: "bspp", name: "G " + s + "-" + t + " (BSPP)", taper: 0 }, common, { extra: common.extra + " g" + s + " rp" + s + " pf" + s })))
    }
    // straight American pipe and hose
    for (const [s, t, od, e1] of npt) {
        const p = IN / t, h = 0.8 * p, major = (e1 + h / IN) * IN
        out.push(make({ fam: "npsc", name: s + "-" + tpiText(t) + " NPSC", nominal: s, major: major, pd: major - h, pitch: p, tpi: t, angle: 60,
                        holeMinor: major - 2 * h, shaftMinor: major - 2 * h, extra: s + " " + num(fracValue(s)) }))
    }
    const hose = (fam, s, t, pd, name, extra) => {
        const p = IN / t, h = 0.649519 * p, e = pd * IN
        out.push(make({ fam: fam, name: name, nominal: s, major: e + h, pd: e, pitch: p, tpi: t, angle: 60,
                        holeMinor: e - h, shaftMinor: e - h, extra: s + " " + num(fracValue(s)) + " " + extra }))
    }
    for (const [s, t, pd] of npsh) hose("npsh", s, t, pd, s + "-" + tpiText(t) + " NPSH", "")
    hose("ght", "3/4", 11.5, 1.0060, "3/4-11.5 GHT (garden hose)", "3/4-11.5 3/4-11.5nh")
    for (const [s, t, pd] of fireHose) hose("nh", s, t, pd, s + "-" + tpiText(t) + " NH (fire hose)", s + "-" + tpiText(t))
    // hydraulic fittings: the Unified or ISO metric thread under the fitting's name
    const fitting = (fam, name, size, t, extra) => {
        const d = fracValue(size) * IN, p = IN / t, m = iso60(d, p)
        out.push(make({ fam: fam, name: name, major: d, pitch: p, tpi: t, angle: 60, holeMinor: m.holeMinor, shaftMinor: m.shaftMinor,
                        extra: size + " " + size + "-" + t + " " + num(fracValue(size)) + " " + extra }))
    }
    for (const [dash, s, t] of jic) {
        const tube = dash / 16, tt = num(tube)
        fitting("jic", "-" + dash + " JIC  " + s + "-" + t, s, t, "-" + dash + " " + dash + " tube " + tt)
        fitting("orb", "-" + dash + " ORB  " + s + "-" + t, s, t, "-" + dash + " " + dash + " tube " + tt)
    }
    for (const [dash, s, t] of orfs) fitting("orfs", "-" + dash + " ORFS  " + s + "-" + t, s, t, "-" + dash + " " + dash + " tube " + num(dash / 16))
    for (const [tube, s, t] of flare45) fitting("flare45", tube + " tube 45\u00b0 flare  " + s + "-" + t, s, t, "tube " + tube)
    for (const [tube, s, t] of flareInv) fitting("flareinv", tube + " tube inverted flare  " + s + "-" + t, s, t, "tube " + tube)
    for (const [d, p] of iso6149) {
        const m = iso60(d, p)
        out.push(make({ fam: "iso6149", name: "M" + d + "x" + num(p) + " ISO 6149", extra: "m" + d + " m" + d + "x" + num(p), major: d, pitch: p, angle: 60,
                        holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
    }
    for (const [series, d, p] of din2353) {
        const m = iso60(d, p)
        out.push(make({ fam: "din2353", name: series + "  M" + d + "x" + num(p), extra: series.toLowerCase() + " m" + d + " m" + d + "x" + num(p), major: d, pitch: p, angle: 60,
                        holeMinor: m.holeMinor, shaftMinor: m.shaftMinor }))
    }
    for (let i = 0; i < out.length; ++i) {
        const t = out[i]
        t.order = i
        // Shown as size - pitch, its standard last, in one of three groups (owner, 2026-12-05); the key keeps the
        // name it was made with, so threads in saved designs are found again; search still knows the old name.
        t.standard = t.family
        t.group = groupNames[t.fam] || (t.system === "metric" ? "Metric" : "SAE")
        t.family = t.group
        t.name = shownName(t)
        t.words += " " + t.name.toLowerCase() + " " + t.group.toLowerCase()
        t.sizeMm = t.pipe && t.nominal ? fracValue(t.nominal) * IN : t.major
    }
    return out
}

// ---- the three groups and the names shown (owner, 2026-12-05) ----------------------------------------------
// SAE: every inch thread (Unified, pipe, British, ACME, hose); Metric: every metric one; Hydraulic: the fittings.
// Names read size - pitch then the standard ("5/8 - 28 UNS", "M10 - 1.5 ISO"); each group goes from the smallest
// size to the biggest, one size's threads from the coarsest to the finest.
const groupOrder = ["SAE", "Metric", "Hydraulic"]
const groupNames = { jic: "Hydraulic", orb: "Hydraulic", orfs: "Hydraulic", flare45: "Hydraulic", flareinv: "Hydraulic",
                     iso6149: "Hydraulic", din2353: "Hydraulic" }
const shortStandard = { iso: "ISO", isofine: "ISO Fine", unc: "UNC", unf: "UNF", unef: "UNEF", uns: "UNS", un8: "UN", un12: "UN",
                        un16: "UN", bsw: "BSW", bsf: "BSF", ba: "BA", acme: "ACME", stub: "Stub ACME", tr: "Trapezoidal",
                        buttress: "Buttress", npt: "NPT", nptf: "NPTF", npsm: "NPSM", npsc: "NPSC", npsh: "NPSH", ght: "GHT",
                        nh: "NH", jic: "JIC", orb: "ORB", orfs: "ORFS", flare45: "45\u00b0 Flare", flareinv: "Inverted Flare",
                        iso6149: "ISO 6149", din2353: "DIN 2353", bspt: "BSPT", bspp: "BSPP" }
function shownName(t) {
    const pitch = t.tpi ? tpiText(t.tpi) : num(t.pitch), std = shortStandard[t.fam] || t.standard
    let m
    if (t.fam === "iso" || t.fam === "isofine" || t.fam === "iso6149")
        return "M" + num(t.major) + " - " + pitch + " " + std
    if (t.fam === "din2353")
        return "M" + num(t.major) + " - " + pitch + " " + std + " (" + t.name.split(" ")[0] + ")"
    if (t.fam === "ba")
        return t.name.replace("BA", "") + " - " + pitch + " BA"
    if (t.fam === "tr") {
        const p = t.starts > 1 ? num(t.pitch * t.starts) + " (P" + num(t.pitch) + ")" : pitch
        return "Tr" + num(t.major) + " - " + p + " " + std
    }
    if (t.fam === "buttress")
        return "S" + num(t.major) + " - " + pitch + " " + std
    if (t.pipe && t.nominal)
        return t.nominal + " - " + pitch + " " + std
    if (t.fam === "jic" || t.fam === "orb" || t.fam === "orfs") {
        m = /^(-\d+) \w+\s+(\S+)-[\d.]+$/.exec(t.name)
        return m ? m[2] + " - " + pitch + " " + std + " " + m[1] : t.name
    }
    if (t.fam === "flare45" || t.fam === "flareinv") {
        m = /^(\S+) tube .*?\s+(\S+)-[\d.]+$/.exec(t.name)
        return m ? m[2] + " - " + pitch + " " + std + " (" + m[1] + " tube)" : t.name
    }
    m = /^(.*)-[\d.]+ [\w ]+$/.exec(t.name)        // Unified, UN, UNS, BSW, BSF, ACME: "1-1/8-7 UNC"
    return m ? m[1] + " - " + pitch + " " + std : t.name
}

const all = build()

// The drop-down's rows (owner, 2026-12-05): SAE, then Metric, then Hydraulic, a line between; each smallest to
// biggest, one size coarsest to finest. A kind or a search narrows it.
function listed(query, kind) {
    const rows = []
    for (const g of groupOrder) {
        const list = all.filter(t => t.group === g && inKind(t, kind) && (!query || matches(t, query)))
        list.sort((a, b) => a.sizeMm - b.sizeMm || b.pitch * b.starts - a.pitch * a.starts || a.order - b.order)
        if (!list.length) continue
        if (rows.length) rows.push({ sep: true, group: g })
        for (const t of list) rows.push(t)
    }
    return rows
}

// ---- where we are: pipe threads by country ---------------------------------------------------------
// The countries whose pipe fittings are NPT (owner, 2026-11-20: "if in US, do the NPT threads"); the rest of
// the world uses ISO 7 / ISO 228, which are the British pipe threads under their ISO, EN, JIS and GOST names.
const nptCountries = ["US", "CA", "MX", "PR", "PH", "GU", "VI", "AS", "MP", "UM"]
function pipeFamiliesFor(country) {
    return nptCountries.indexOf(String(country || "").toUpperCase()) >= 0 ? ["npt", "nptf", "npsm", "npsc", "npsh", "ght", "nh"] : ["bspt", "bspp"]
}

// ---- the list as the drop-down shows it ------------------------------------------------------------
// diameterMm: the hole's (or shaft's) diameter, 0 for none; metric: the user's units; country: ISO code.
// Groups, each sorted most-used first then closest:
//   0  within the tolerance (0.010 in, or 0.25 mm), the user's units: their system's threads + their country's pipe threads
//   1  within the tolerance, everything else (the other units, other countries' pipe threads)
//   2  every other thread
const tolInch = 0.010 * IN, tolMm = 0.25
// Pipe threads go by their nominal size (owner, 2026-11-20: 1/2, 3/4, 1/4 must bring up the NPT and British
// pipe threads, straight and taper), though a 1/2 pipe thread is 0.84 in across: either one is near.
// The size a picked round is matched by: the major; a hole Inset (ThreadTool's holeStyle), the hole's minor, its tap drill.
function sizeOf(t, byMinor) { return byMinor && t.holeMinor > 0 ? t.holeMinor : t.major }
function near(t, diameterMm, metric, byMinor) {
    if (!(diameterMm > 0)) return false
    if (t.pipe && Math.abs(fracValue(t.nominal) * IN - diameterMm) < 0.01) return true
    return Math.abs(sizeOf(t, byMinor) - diameterMm) <= (metric ? tolMm : tolInch) + 1e-9
}
function mine(t, metric, pipes) {
    return t.pipe ? pipes.indexOf(t.fam) >= 0 : (t.system === "metric") === !!metric
}
function groupOf(t, diameterMm, metric, pipes, byMinor) {
    if (near(t, diameterMm, metric, byMinor)) return mine(t, metric, pipes) ? 0 : 1
    return 2
}

// The words a search can be: "1/4", "0.25", "6mm", "M6", "1/4-20", "npt 1/2", "acme", "tr8", "g1/2" ...
// A plain number (with or without a unit) matches by size: the major diameter in that unit, or a pipe's
// nominal size. Any other word matches the start of a word of the thread's name or family names.
function numberOf(token) {
    const m = /^(\d+(?:\.\d*)?|\.\d+)(?:\/(\d+))?(mm|in|"|inch|inches)?$/.exec(token)
    const m2 = /^(\d+)-(\d+)\/(\d+)(in|"|inch)?$/.exec(token)
    if (m2) return { value: parseInt(m2[1]) + parseInt(m2[2]) / parseInt(m2[3]), unit: "in" }
    if (!m) return null
    let v = parseFloat(m[1])
    if (m[2] !== undefined) v /= parseFloat(m[2])
    const unit = m[3] === "mm" ? "mm" : m[3] ? "in" : (m[2] !== undefined ? "in" : "")
    return { value: v, unit: unit }
}
function wordMatch(words, token) {
    let at = words.indexOf(token)
    while (at >= 0) {
        const before = at === 0 ? " " : words[at - 1], after = words[at + token.length] || " "
        const startOk = before === " " || before === "(" || before === "-" && /^\d/.test(token) === false
        const endOk = !/\d/.test(token[token.length - 1]) || !/[\d./]/.test(after)
        if (startOk && endOk) return true
        at = words.indexOf(token, at + 1)
    }
    return false
}
function matches(t, query) {
    const tokens = String(query || "").toLowerCase().replace(/×/g, "x").replace(/["″]/g, " in").replace(/\s+in\b/g, "in")
        .split(/\s+/).filter(s => s)
    for (const token of tokens) {
        const n = numberOf(token)
        if (n) {
            const sizeIn = t.pipe ? fracValue(t.nominal) : t.major / IN
            const okIn = n.unit !== "mm" && (Math.abs(sizeIn - n.value) < 0.0015 || !t.pipe && Math.abs(t.major / IN - n.value) < 0.0015)
            const okMm = n.unit !== "in" && Math.abs(t.major - n.value) < 0.005
            const okTpi = n.unit === "" && Number.isInteger(n.value) && t.tpi === n.value
            if (!(okIn || okMm || okTpi || wordMatch(t.words, token))) return false
        } else if (!wordMatch(t.words, token))
            return false
    }
    return true
}

// The rows the drop-down shows: [{ sep: true } | thread ...], and the default pick (the first thread).
// Thread kinds (owner, 2026-11-20): a kind narrows the list to its families. Standard: every thread.
// Hydraulic: the fittings, BSPP and NPT / NPTF (as hydraulics use them). The coarse kinds (3D printing, wood
// screw, sheet metal) join this list in phase 5.
const kinds = [{ id: "standard", label: "Standard" }, { id: "hydraulic", label: "Hydraulic" }]
const kindFamilies = { hydraulic: ["jic", "orb", "orfs", "flare45", "flareinv", "iso6149", "din2353", "npt", "nptf", "bspp"] }
function inKind(t, kind) { return !kindFamilies[kind] || kindFamilies[kind].indexOf(t.fam) >= 0 }

function listFor(diameterMm, metric, country, query, kind, byMinor) {
    const pipes = pipeFamiliesFor(country)
    // a search that is just a size ("1/2", "3/4in", "6mm") orders round that size, as a typed diameter does
    // (over the diameter typed in the box: the search is what was asked last)
    if (query) {
        const words = String(query).toLowerCase().trim().split(/\s+/)
        const n = words.length === 1 ? numberOf(words[0]) : null
        if (n && n.unit !== "") { diameterMm = n.value * (n.unit === "mm" ? 1 : IN); metric = n.unit === "mm" }
        else if (n && /\//.test(words[0])) { diameterMm = n.value * IN; metric = false }
    }
    const groups = [[], [], []]
    for (const t of all)
        if (inKind(t, kind) && (!query || matches(t, query)))
            groups[groupOf(t, diameterMm, metric, pipes, byMinor)].push(t)
    const mineFirst = (a, b) => (mine(b, metric, pipes) - mine(a, metric, pipes))
    // the threads that are that size first; pipe threads only named by it (their nominal) after them
    const tol = metric ? tolMm : tolInch
    const sized = t => Math.abs(sizeOf(t, byMinor) - diameterMm) <= tol + 1e-9 ? 0 : 1
    const nearOrder = (a, b) => sized(a) - sized(b) || a.rank - b.rank || Math.abs(sizeOf(a, byMinor) - diameterMm) - Math.abs(sizeOf(b, byMinor) - diameterMm) || a.order - b.order
    groups[0].sort(nearOrder)
    groups[1].sort(nearOrder)
    groups[2].sort((a, b) => mineFirst(a, b) || a.rank - b.rank || a.order - b.order)
    const rows = []
    for (let g = 0; g < 3; ++g) {
        if (!groups[g].length) continue
        if (rows.length) rows.push({ sep: true, group: g })
        for (const t of groups[g]) rows.push(Object.assign({ group: g }, t))
    }
    return rows
}

// ---- a thread Fit Curved Surfaces found on a mesh: the closest in the catalogue ------------------------------
// (owner, 2026-12-05: every table, tapered pipe threads too; tagged with the closest; its shape stays as fitted.)
// `m`: what Fit measured: major and minor (mm, on the diameter), lead (mm), starts, taper (on the diameter per mm
// along, 0 if straight), internal. The closest by pitch first (a thread that doesn't screw on is no match), then
// by the major. `custom` (owner: "leave it tagged as custom"): more than one start, or nothing in the catalogue
// close enough that the one would screw onto the other.
function closestTo(m) {
    const starts = Math.max(1, m.starts || 1), pitch = m.lead / starts
    let best = null, bestScore = Infinity
    for (const t of all) {
        if (t.starts !== 1 && t.starts !== starts) continue
        const dPitch = Math.abs(t.pitch - pitch) / t.pitch, dMajor = Math.abs(t.major - m.major) / t.major
        const dTaper = Math.abs((t.taper || 0) - (m.taper || 0)) * 16       // 1:16 against straight: a whole point
        const score = 8 * dPitch + dMajor + dTaper + t.rank * 1e-4          // a tie: the more widely used
        if (score < bestScore) { bestScore = score; best = t }
    }
    if (!best) return null
    const dPitch = Math.abs(best.pitch - pitch), dMajor = Math.abs(best.major - m.major)
    // Close enough to screw together: pitch within 1.5 % (over a 10-turn engagement, about a sixth of a turn), the
    // major within 3 % (a printed thread's clearance; the minor is set by the form and the fit, not checked).
    const why = []
    if (starts > 1) why.push(starts + " starts")
    if (dPitch > 0.015 * best.pitch) why.push("pitch " + pitch.toFixed(4) + " mm, closest " + best.pitch.toFixed(4))
    if (dMajor > 0.03 * best.major) why.push("major " + m.major.toFixed(3) + " mm, closest " + best.major.toFixed(3))
    if (Math.abs((best.taper || 0) - (m.taper || 0)) > 1 / 64) why.push(m.taper ? "tapered" : "straight, closest is tapered")
    return { key: best.key, name: best.name, family: best.family, custom: why.length > 0, why: why.join(", "),
             pitchOff: pitch - best.pitch, majorOff: m.major - best.major }
}

// ---- a thread Fit measured, as the Thread tool makes it (owner, 2026-12-09: "Tool tooth, measured size") -----------
// The closest standard's form (angle, depth rules) and pitch, at the measured major and minor: Fit cuts its threads
// with this tooth (Document's fitThreadsCut runs this very function), and the Thread tool opens such a thread on it,
// tagged custom, until another size is picked. The pitch is the standard's when the measured one is within 1.5 % of it
// (closestTo's "screws on"), else the measured one. Basic size, no class of fit: the measured sizes are as made.
// Null when nothing in the catalogue is near, or either is tapered (cut straight only, as cutFor).
function measuredThread(m, shaft) {
    const c = m && m.major > 0 && m.minor > 0 && m.lead > 0 ? closestTo(m) : null
    const s = c ? byKey(c.key) : null
    if (!s || (s.taper || 0) || (m.taper || 0))
        return null
    const starts = Math.max(1, m.starts || 1), measuredPitch = m.lead / starts
    const pitch = Math.abs(measuredPitch - s.pitch) <= 0.015 * s.pitch ? s.pitch : measuredPitch
    // The form's depths below the major, in proportion to the pitch (each family's are so many pitches).
    const below = v => m.major - (s.major - v) * pitch / s.pitch
    const t = Object.assign({}, s, { fam: "", custom: true, closest: c.key, starts: starts, pitch: pitch, major: m.major,
                                     pd: below(s.pd),
                                     holeMinor: shaft ? below(s.holeMinor) : m.minor,
                                     shaftMinor: shaft ? m.minor : below(s.shaftMinor) })
    const mm = v => (Math.round(v * 1000) / 1000).toString()
    // The key holds the measurement itself (byKey makes the thread again from it): a file saved with it opens to it.
    t.key = ["measured", shaft ? "shaft" : "hole", m.major, m.minor, m.lead, starts].join(":")
    t.name = "Custom " + mm(m.major) + " x " + mm(pitch) + " mm (closest " + s.name + ")"
    return t
}

function everything() { return all }
function byKey(key) {
    if (typeof key === "string" && key.startsWith("measured:")) {   // measuredThread's: the measurement in the key
        const f = key.split(":")
        return f.length === 6 ? measuredThread({ major: +f[2], minor: +f[3], lead: +f[4], starts: +f[5] }, f[1] === "shaft") : null
    }
    for (const t of all) if (t.key === key) return t
    return null
}

// ---- the cut: what Document's Thread step takes away ----------------------------------------------------
// Hole/Thread phase 2 (owner, 2026-11-20). A hole is first made the thread's minor diameter (the drill size), a
// shaft its major; then one pitch of the gap between the teeth is swept round: the flanks at the form's angle,
// tooth and gap equally wide at the pitch diameter, the gap carried a little into the open air past the face so
// the cut never just touches it. x is the distance from the axis, y along it (mm). Straight for now: tapered pipe
// threads are cut straight at their gauge size until phase 3 tapers them.
// `loose` (mm, on the diameter; 3D printing, owner 2026-11-20): the whole thread made that much bigger in a hole,
// that much smaller on a shaft, so printed parts fit whatever the printer's calibration.
// `fit`: the class of fit's id (fitsFor), built at the middle of its tolerance band; the 3D printing `loose` on top.
function cutFor(t, shaft, loose, fit) {
    const shift = (shaft ? -1 : 1) * (loose || 0) / 2
    const f = fitOf(t, shaft, fit), dp = f.pd / 2, dc = f.crest / 2      // on the radius
    const p = t.pitch, tanA = Math.tan(t.angle / 2 * Math.PI / 180), rp = t.pd / 2 + dp + shift
    const width = r => {
        const w = shaft ? p / 2 + 2 * (r - rp) * tanA : p / 2 - 2 * (r - rp) * tanA
        return Math.max(0.02 * p, Math.min(0.94 * p, w))
    }
    const rIn = (shaft ? t.shaftMinor / 2 + dp : t.holeMinor / 2 + dc - 0.1 * p) + shift
    const rOut = (shaft ? t.major / 2 + dc + 0.05 * p : t.major / 2 + dp) + shift
    const a = width(rIn) / 2, b = width(rOut) / 2
    // Past the face the gap runs straight on, half a pitch further into the open air: its end then sits well clear
    // of the wall. Ended just past it (0.05-0.1 pitch), the Boolean often missed the crossing and cut nothing, and
    // each miss cost a retry (owner, 2026-11-20: "need it to run FAST").
    const clear = 0.5 * p
    const profile = shaft ? [[rIn, -a], [rOut, -b], [rOut + clear, -b], [rOut + clear, b], [rOut, b], [rIn, a]]
                          : [[Math.max(rIn - clear, rIn / 2), -a], [rIn, -a], [rOut, -b], [rOut, b], [rIn, a], [Math.max(rIn - clear, rIn / 2), a]]
    return { radiusTo: (shaft ? t.major / 2 + dc : t.holeMinor / 2 + dc) + shift, pitch: p, starts: t.starts || 1, left: false,
             profile: profile, name: t.name, fitLabel: f.label }
}

// ---- tap drills (owner, 2026-12-10: CNC holes are drilled to it; the Thread tool's Tap Drill box defaults to it) ------
// Standard twist drill sizes, in inches (ASME B94.11M): number drills #1..#80, letters A..Z; fractional ones by 1/64.
const numberDrills = [0.2280, 0.2210, 0.2130, 0.2090, 0.2055, 0.2040, 0.2010, 0.1990, 0.1960, 0.1935, 0.1910, 0.1890, 0.1850,
    0.1820, 0.1800, 0.1770, 0.1730, 0.1695, 0.1660, 0.1610, 0.1590, 0.1570, 0.1540, 0.1520, 0.1495, 0.1470, 0.1440, 0.1405,
    0.1360, 0.1285, 0.1200, 0.1160, 0.1130, 0.1110, 0.1100, 0.1065, 0.1040, 0.1015, 0.0995, 0.0980, 0.0960, 0.0935, 0.0890,
    0.0860, 0.0820, 0.0810, 0.0785, 0.0760, 0.0730, 0.0700, 0.0670, 0.0635, 0.0595, 0.0550, 0.0520, 0.0465, 0.0430, 0.0420,
    0.0410, 0.0400, 0.0390, 0.0380, 0.0370, 0.0360, 0.0350, 0.0330, 0.0320, 0.0310, 0.0292, 0.0280, 0.0260, 0.0250, 0.0240,
    0.0225, 0.0210, 0.0200, 0.0180, 0.0160, 0.0145, 0.0135]
const letterDrills = [0.234, 0.238, 0.242, 0.246, 0.250, 0.257, 0.261, 0.266, 0.272, 0.277, 0.281, 0.290, 0.295, 0.302, 0.316,
    0.323, 0.332, 0.339, 0.348, 0.358, 0.368, 0.377, 0.386, 0.397, 0.404, 0.413]
function inchDrills() {
    const out = []
    numberDrills.forEach((d, i) => out.push({ inch: d, label: "#" + (i + 1) }))
    letterDrills.forEach((d, i) => out.push({ inch: d, label: String.fromCharCode(65 + i) }))
    for (let n = 1; n <= 64 * 8; ++n) {     // 1/64 .. 8 in, labelled as the charts do ("1-7/64")
        const whole = Math.floor(n / 64)
        let a = n % 64, b = 64
        while (a > 0 && a % 2 === 0) { a /= 2; b /= 2 }
        out.push({ inch: n / 64, label: a === 0 ? whole + "" : (whole ? whole + "-" : "") + a + "/" + b })
    }
    return out
}
// The thread's standard tap drill: { mm, label, rule }. Unified: the standard drill nearest major - 0.974 / TPI (about
// 75 % thread, the tap charts' rule: 1/4-20 #7, 1/2-13 27/64, 3/8-24 Q); ISO metric: major - pitch (ISO 2306's rule,
// M10 8.5); other forms: the hole's minor (what Fusion's cosmetic thread sizes a hole to).
function tapDrill(t) {
    if (!t)
        return { mm: 0, label: "", rule: "" }
    if (unifiedFams[t.fam] && t.tpi > 0 && !t.taper) {
        const want = t.major / IN - 0.974 / t.tpi
        let best = null
        for (const d of inchDrills())
            if (!best || Math.abs(d.inch - want) < Math.abs(best.inch - want))
                best = d
        return { mm: best.inch * IN, label: best.label, rule: "nearest drill to 75 % thread" }
    }
    if (metricFams[t.fam] && !t.taper)
        return { mm: t.major - t.pitch, label: "", rule: "major - pitch" }
    return { mm: t.holeMinor > 0 ? t.holeMinor : t.major - t.pitch, label: "", rule: "the hole's minor" }
}

// ---- classes of fit (owner, 2026-11-20: "follow those established guidelines for tolerances and fitment, THEN our
// 3D printing toggle is extra clearance on top") -----------------------------------------------------------------
// Unified (ASME B1.1, formulas of its section 5): pitch diameter tolerance of 2A, T = 0.0015 D^(1/3) + 0.0015 LE^(1/2)
// + 0.015 P^(2/3) in, LE taken as 5P (what matches the published limits: #10-24, 1/4-20, 3/8-16 to 0.0001 in); 1A 1.5 T, 3A 0.75 T, 1B 1.95 T, 2B 1.3 T, 3B 0.975 T; allowance
// (1A, 2A) 0.3 T; major tolerance (external) 0.090 P^(2/3) for 1A, 0.060 for 2A/3A; minor tolerance (internal)
// 0.05 P^(2/3) + 0.03 P/D - 0.002, kept between 0.120 P and 0.25 P - 0.40 P^2 (2B's rule, used for 1B and 3B too).
// ISO metric (ISO 965-1, µm, P and d in mm): Td2(6) = 90 P^0.4 d^0.1 (d its size range's geometric mean: 0.99, 1.4, 2.8, 5.6, 11.2, 22.4, 45, 90, 180, 355, 600); grades
// 3..9 x 0.5, 0.63, 0.8, 1, 1.25, 1.6, 2; TD2 = 1.32 Td2(6) x grade; Td(6) = 180 P^(2/3) - 3.15 P^(-1/2) (4: x0.63,
// 8: x1.6); TD1(6) = 230 P^0.7 (P >= 1) or 433 P - 190 P^1.22, x grade; es e -(50 + 11P), f -(30 + 11P),
// g -(15 + 11P), h 0; EI G +(15 + 11P), H 0.
// Other families (Whitworth, BA, ACME, Stub ACME, Trapezoidal, Buttress, pipe and hose) have their classes in tables
// not here yet: cut at the basic size.
const unifiedFams = { unc: 1, unf: 1, unef: 1, un8: 1, un12: 1, un16: 1, jic: 1, orb: 1, orfs: 1, flare45: 1, flareinv: 1 }
const metricFams = { iso: 1, isofine: 1, iso6149: 1, din2353: 1 }
function fitKind(t) { return !t ? "" : unifiedFams[t.fam] ? "unified" : metricFams[t.fam] ? "metric" : "" }
function fitsFor(t) {
    const k = fitKind(t)
    if (k === "unified")
        return [{ id: "1", label: "1A/1B", note: "loose" }, { id: "2", label: "2A/2B", note: "standard" }, { id: "3", label: "3A/3B", note: "tight" }]
    if (k === "metric")
        return [{ id: "4H/4h", label: "4H/4h", note: "fine" }, { id: "6H/6g", label: "6H/6g", note: "standard" },
                { id: "7H/8g", label: "7H/8g", note: "coarse" }, { id: "6G/6e", label: "6G/6e", note: "extra gap" }]
    return []
}
function defaultFit(t) { const k = fitKind(t); return k === "unified" ? "2" : k === "metric" ? "6H/6g" : "" }
// The class's middle of the band, as changes to the basic diameters (mm, signed): `pd` the pitch diameter, `crest`
// the shaft's major or the hole's minor. { pd: 0, crest: 0, label: "basic" } when the family has no classes here.
function fitOf(t, shaft, id) {
    const k = fitKind(t)
    if (!k || !fitsFor(t).some(f => f.id === id))
        return { pd: 0, crest: 0, label: k ? "" : "basic" }
    if (k === "unified") {
        const D = t.major / IN, P = t.pitch / IN, c23 = Math.cbrt(P * P)
        const T = 0.0015 * Math.cbrt(D) + 0.0015 * Math.sqrt(5 * P) + 0.015 * c23
        if (shaft) {
            const es = id === "3" ? 0 : -0.3 * T
            const Td2 = (id === "1" ? 1.5 : id === "2" ? 1 : 0.75) * T, Td = (id === "1" ? 0.090 : 0.060) * c23
            return { pd: (es - Td2 / 2) * IN, crest: (es - Td / 2) * IN, label: id + "A" }
        }
        const TD2 = (id === "1" ? 1.95 : id === "2" ? 1.3 : 0.975) * T
        const lo = 0.12 * P, hi = Math.max(lo, 0.25 * P - 0.4 * P * P)
        const TD1 = Math.max(lo, Math.min(hi, 0.05 * c23 + 0.03 * P / D - 0.002))
        return { pd: TD2 / 2 * IN, crest: TD1 / 2 * IN, label: id + "B" }
    }
    const P = t.pitch, d = t.major, [hole, bolt] = id.split("/")
    const grade = { 3: 0.5, 4: 0.63, 5: 0.8, 6: 1, 7: 1.25, 8: 1.6, 9: 2 }
    const ranges = [0.99, 1.4, 2.8, 5.6, 11.2, 22.4, 45, 90, 180, 355, 600]
    let dm = d
    for (let i = 0; i + 1 < ranges.length; ++i) if (d > ranges[i] && d <= ranges[i + 1]) dm = Math.sqrt(ranges[i] * ranges[i + 1])
    const Td2six = 90 * Math.pow(P, 0.4) * Math.pow(dm, 0.1)
    if (shaft) {
        const pos = bolt[1], es = pos === "e" ? -(50 + 11 * P) : pos === "f" ? -(30 + 11 * P) : pos === "g" ? -(15 + 11 * P) : 0
        const Td2 = Td2six * grade[bolt[0]]
        const Td = (180 * Math.pow(P, 2 / 3) - 3.15 / Math.sqrt(P)) * (bolt[0] === "4" ? 0.63 : bolt[0] === "8" ? 1.6 : 1)
        return { pd: (es - Td2 / 2) / 1000, crest: (es - Td / 2) / 1000, label: bolt }
    }
    const EI = hole[1] === "G" ? 15 + 11 * P : 0, g = grade[hole[0]]
    const TD2 = 1.32 * Td2six * g, TD1 = (P >= 1 ? 230 * Math.pow(P, 0.7) : 433 * P - 190 * Math.pow(P, 1.22)) * g
    return { pd: (EI + TD2 / 2) / 1000, crest: (EI + TD1 / 2) / 1000, label: hole }
}

// ---- clearance holes (owner, 2026-11-21: "a industry accepted standard to be the default", the normal / medium
// fit) -------------------------------------------------------------------------------------------------------------
// ASME B18.2.8 normal fit, the hole's nominal (smallest) diameter in inches, keyed by the screw's size in inches;
// metric: the medium fit's nominal drill in mm (as ASME B18.2.8's metric table and ISO 273's medium series give it).
// Taken from AmesWeb's reproduction of ASME B18.2.8-1999 (amesweb.info Clearance-Hole-Chart and
// Metric-Clearance-Hole-Chart pages); one source, not the standard itself.
const clearInch = [[0.060, 0.076], [0.073, 0.089], [0.086, 0.102], [0.099, 0.116], [0.112, 0.128], [0.125, 0.156], [0.138, 0.170],
                   [0.164, 0.196], [0.190, 0.221], [0.250, 0.281], [0.3125, 0.344], [0.375, 0.406], [0.4375, 0.469], [0.500, 0.562],
                   [0.625, 0.688], [0.750, 0.812], [0.875, 0.938], [1.000, 1.094], [1.125, 1.219], [1.250, 1.344], [1.375, 1.500],
                   [1.500, 1.625]]
const clearMetric = [[1.6, 1.8], [2, 2.4], [2.5, 2.9], [3, 3.4], [4, 4.5], [5, 5.5], [6, 6.6], [8, 9], [10, 11], [12, 13.5], [14, 15.5],
                     [16, 17.5], [20, 22], [24, 26], [30, 33], [36, 39], [42, 45], [48, 52], [56, 62], [64, 70]]
// The clearance bore's extra over the screw's size (mm) for thread `t`: the table's own row, else read in a straight
// line between the two rows either side (past the ends, the end row's extra in proportion to the size).
function clearExtra(t) {
    if (!t)
        return 0
    const inch = t.system !== "metric"
    const rows = (inch ? clearInch : clearMetric).map(r => inch ? [r[0] * IN, r[1] * IN] : r)
    const d = t.major
    const hit = rows.find(r => Math.abs(r[0] - d) < (inch ? 0.02 : 0.01))
    if (hit)
        return hit[1] - hit[0]
    const below = rows.filter(r => r[0] < d), above = rows.filter(r => r[0] > d)
    if (!below.length)
        return (above[0][1] - above[0][0]) * d / above[0][0]
    if (!above.length) {
        const r = below[below.length - 1]
        return (r[1] - r[0]) * d / r[0]
    }
    const lo = below[below.length - 1], hi = above[0], f = (d - lo[0]) / (hi[0] - lo[0])
    return (lo[1] - lo[0]) + f * ((hi[1] - hi[0]) - (lo[1] - lo[0]))
}

// ---- screw heads (owner, 2026-11-21: a counterbore "for socket head cap screws" and a countersink matching "the
// angle and size" of countersunk screw heads) ---------------------------------------------------------------------
// Inch, ASME B18.3: socket head cap screw counterbore diameter (the standard's drill and counterbore table) and head
// height (= the screw's size), and the flat socket head's head diameter (theoretical sharp, max), 82°.
// Keyed by the screw's size in inches.
const headsInch = [[0.060, 0.125, 0.138], [0.073, 0.156, 0.168], [0.086, 0.188, 0.197], [0.099, 0.219, 0.226], [0.112, 0.219, 0.255],
                   [0.125, 0.250, 0.281], [0.138, 0.281, 0.307], [0.164, 0.312, 0.359], [0.190, 0.375, 0.411], [0.250, 0.438, 0.531],
                   [0.3125, 0.531, 0.656], [0.375, 0.625, 0.781], [0.4375, 0.719, 0.844], [0.500, 0.812, 0.938], [0.625, 1.000, 1.188],
                   [0.750, 1.188, 1.438], [0.875, 1.375, 1.688], [1.000, 1.625, 1.938], [1.250, 2.000, 0], [1.500, 2.375, 0]]
// Metric: ISO 4762 counterbore diameter (medium series) and DIN 974-1's depth (not used: 0.4 mm below), and the
// ISO 10642 countersunk head's diameter (theoretical max), 90°. Keyed by the screw's size in mm.
const headsMetric = [[2, 4.4, 2.3, 0], [2.5, 5.5, 2.8, 0], [3, 6.5, 3.4, 6.72], [4, 8, 4.4, 8.96], [5, 10, 5.4, 11.2], [6, 11, 6.4, 13.44],
                     [8, 15, 8.6, 17.92], [10, 18, 10.6, 22.4], [12, 20, 12.6, 26.88], [14, 24, 14.6, 30.8], [16, 26, 16.6, 33.6],
                     [20, 33, 20.6, 40.32], [24, 40, 24.8, 0], [30, 48, 30.8, 0], [36, 57, 36.8, 0]]
// For thread `t`: { cbore: {dia, depth}, csink: {dia, angle}, standard } in mm and degrees: from the tables for
// the screw threads (Unified, ISO metric), else worked out from the size (1.5 x across + a clearance, as deep as
// it's across; a 2 x across head at the family's angle).
// How far below the surface the screw's head sits (owner, 2026-11-21: "just barely below the surface", "less than
// .01 inch below"): the largest head the standard allows (its max head height; a countersunk head's theoretical
// sharp diameter) 0.005 in down for inch screws, 0.1 mm (0.004 in) for metric. A countersink is made wider at the top
// by that depth over its slope, so the head's cone seats that much lower.
const headBelowInch = 0.005 * IN, headBelowMetric = 0.1
function headsFor(t) {
    if (!t)
        return null
    const inch = t.system !== "metric"
    const screw = ["unc", "unf", "unef", "un8", "un12", "un16"].indexOf(t.fam) >= 0 ? "inch" : ["iso", "isofine"].indexOf(t.fam) >= 0 ? "metric" : ""
    const d = t.major
    const out = { cbore: null, csink: null, standard: false }
    if (screw === "inch") {
        const row = headsInch.find(r => Math.abs(r[0] * IN - d) < 0.02)
        if (row) {
            out.cbore = { dia: row[1] * IN, depth: row[0] * IN + headBelowInch }
            if (row[2])
                out.csink = { dia: row[2] * IN + 2 * headBelowInch * Math.tan(41 * Math.PI / 180), angle: 82 }
            out.standard = true
        }
    } else if (screw === "metric") {
        const row = headsMetric.find(r => Math.abs(r[0] - d) < 0.01)
        if (row) {
            out.cbore = { dia: row[1], depth: row[0] + headBelowMetric }    // ISO 4762's head height (max) = the size
            if (row[3])
                out.csink = { dia: row[3] + 2 * headBelowMetric, angle: 90 }
            out.standard = true
        }
    }
    if (!out.cbore)
        out.cbore = inch ? { dia: (Math.ceil((1.5 * d / IN + 1 / 16) * 64) / 64) * IN, depth: d + headBelowInch } : { dia: Math.ceil(1.6 * d + 1), depth: d + headBelowMetric }
    if (!out.csink)
        out.csink = inch ? { dia: 2 * d + 2 * headBelowInch * Math.tan(41 * Math.PI / 180), angle: 82 } : { dia: 2 * d + 2 * headBelowMetric, angle: 90 }
    return out
}
